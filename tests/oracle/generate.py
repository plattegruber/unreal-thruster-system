"""Writes cases.txt: thruster layouts, requests and the right answers, worked out with SciPy.

    pip install scipy
    python generate.py > cases.txt

Nothing here is shared with the library. Least-squares problems go through SciPy's NNLS and
are then polished by solving the final set of equations exactly; linear programs go to HiGHS.
The tests only read cases.txt, so they need no Python.

File format, one item per line, whitespace-separated:
    case <thrusters> <priority 0..2>
    <px py pz dx dy dz cap>          per thruster; the centre of mass is the origin
    request <fx fy fz tx ty tz>
    achieved <fx fy fz tx ty tz>
    thrust <one per thruster>        least sum of thrust^2 / cap for `achieved`
    fuel <newtons>                   least sum of thrust for `achieved`
    authority <largest s with s * request attainable>
"""

import sys

import numpy as np
from scipy.optimize import linprog, nnls

rng = np.random.default_rng(20240607)


def columns(position, direction):
    d = direction / np.linalg.norm(direction, axis=1, keepdims=True)
    return np.vstack([d.T, np.cross(position, d).T])


def bounded(m, y, exact_rows=0):
    """Minimise |m u - y| over 0 <= u <= 1, with the last `exact_rows` rows held exactly.

    Lawson-Hanson only knows u >= 0, so add v >= 0 with u + v == 1. Those rows, and the
    exact ones, get a weight and are repeated with the error added until there is none.
    (SciPy's own bounded solver, BVLS, gives up at degenerate points.)"""
    n = m.shape[1]
    held = len(y) - exact_rows
    row_size = np.linalg.norm(m[held:], axis=1) + 1e-300
    weight = np.r_[np.ones(held), 1000 / row_size, np.full(n, 1000.0)]
    big = np.block([[m, np.zeros((len(y), n))], [np.eye(n), np.eye(n)]]) * weight[:, None]
    want = np.r_[y, np.ones(n)]
    aim = want.copy()
    for _ in range(200):
        x, _ = nnls(big, aim * weight, maxiter=100000)
        slip = np.where(np.arange(len(want)) >= held, want - big @ x / weight, 0)
        aim += slip
        if np.abs(slip).max() < 1e-14:
            break
    return x[:n]


def span(m):
    """An orthonormal basis for the columns of m."""
    if m.shape[1] == 0:
        return np.zeros((m.shape[0], 0))
    u, s, _ = np.linalg.svd(m, full_matrices=False)
    return u[:, s > 1e-9 * max(s.max(), 1e-300)]


def closest_holding(a, b, cap, hold, value):
    """The point of {a u : 0 <= u <= cap, hold u == value} closest to b.

    The first answer tells which thrusters end up at a bound. With those fixed the exact
    answer is a projection, and it can be checked."""
    a, hold = a * cap, hold * cap
    u = bounded(np.vstack([a, hold]), np.r_[b, value], len(value))
    for near in (1e-9, 1e-8, 1e-7, 1e-6, 1e-5):
        free = (u > near) & (u < 1 - near)
        fixed = np.where(u > 0.5, 1.0, 0.0) * ~free
        # Start from thrusts that hold the value, then move only where that stays true.
        start = fixed.copy()
        rest = value - hold @ fixed
        if hold.shape[0]:
            start[free] = np.linalg.pinv(hold[:, free], rcond=1e-9) @ rest
            if np.abs(hold @ start - value).max() > 1e-13:
                continue
            _, s, vt = np.linalg.svd(hold[:, free])
            allowed = vt[(s > 1e-9 * s.max(initial=0)).sum():].T
        else:
            allowed = np.eye(free.sum())
        q = span(a[:, free] @ allowed)
        point = a @ start + q @ (q.T @ (b - a @ start))
        if np.abs(point - a @ u).max() > 1e-5:
            continue
        # Nothing at a bound may want to leave it: b - point + hold' m must push it in.
        left = b - point
        m = -np.linalg.pinv(hold[:, free].T, rcond=1e-9) @ (a[:, free].T @ left)
        pull = a.T @ left + hold.T @ m
        size = np.linalg.norm(left) + 1e-5
        if (np.abs(pull[free]) > 1e-8 * size).any():
            continue
        # The multipliers are only unique if the free thrusters pin them down.
        unique = np.linalg.matrix_rank(hold[:, free], tol=1e-9) == hold.shape[0]
        wrong = (fixed == 0) & ~free & (pull > 1e-8 * size)
        wrong |= (fixed == 1) & (pull < -1e-8 * size)
        if unique and wrong.any():
            continue
        return point
    raise AssertionError("closest: could not polish")


def closest(a, b, cap):
    """The point of {a u : 0 <= u <= cap} closest to b."""
    return closest_holding(a, b, cap, np.zeros((0, len(cap))), np.zeros(0))


def least_effort(a, w, cap):
    """Minimise sum(u^2 / cap) such that a u == w, 0 <= u <= cap."""
    root = np.sqrt(cap)
    n = len(cap)
    x0 = root * bounded(np.vstack([np.diag(root), a * cap]), np.r_[np.zeros(n), w], len(w))
    # Polish: given which thrusters are at a bound, the rest is linear algebra.
    for near in (1e-9, 1e-8, 1e-7, 1e-6, 1e-5):
        x = x0.copy()
        free = (x > near * root) & (x < root * (1 - near))
        x[~free] = np.where(x > 0.5 * root, root, 0.0)[~free]
        rest = w - a[:, ~free] @ (root[~free] * x[~free])
        x[free] = np.linalg.pinv(a[:, free] * root[free], rcond=1e-12) @ rest
        if (np.abs(a @ (root * x) - w).max() < 1e-10
                and (x >= -1e-9).all() and (x <= root + 1e-9).all()):
            return root * x
    raise AssertionError("could not polish")


def largest_scale(a, w, cap):
    n = len(cap)
    r = linprog(np.r_[np.zeros(n), -1.0], A_eq=np.c_[a * cap, -w], b_eq=np.zeros(6),
                bounds=[(0, 1)] * n + [(0, None)], method="highs",
                options={"primal_feasibility_tolerance": 1e-10,
                         "dual_feasibility_tolerance": 1e-10})
    assert r.status == 0, r.message
    return r.x[-1]


def least_fuel(a, w, cap):
    r = linprog(cap, A_eq=a * cap, b_eq=w, bounds=[(0, 1)] * len(cap), method="highs",
                options={"primal_feasibility_tolerance": 1e-10,
                         "dual_feasibility_tolerance": 1e-10})
    assert r.status == 0, r.message
    return r.fun


def layout(kind, n):
    if kind == "scattered":
        return (rng.uniform(-1, 1, (n, 3)).round(3), rng.normal(size=(n, 3)).round(3),
                rng.uniform(0.2, 1, n).round(3))
    if kind == "mirrored":
        position, direction = [], []
        for _ in range((n + 3) // 4):
            p = rng.uniform(0.2, 1, 3).round(2) * [1, 1, rng.choice([-1, 1])]
            d = np.zeros(3)
            d[rng.integers(3)] = rng.choice([-1, 1])
            for x in (1, -1):
                for y in (1, -1):
                    position.append(p * [x, y, 1])
                    direction.append(d * [x, y, 1])
        return np.array(position)[:n], np.array(direction)[:n], np.ones(n)
    # A tug: strong engine a little off centre, weak jets in opposed pairs.
    position = [[0.01, 0, -1.0]]
    direction = [[0.0, 0, 1]]
    while len(position) < n:
        p = rng.uniform(-1, 1, 3).round(2)
        d = np.zeros(3)
        d[rng.integers(3)] = 1
        position += [p, p]
        direction += [d, -d]
    cap = np.full(len(position), 0.02)
    cap[0] = 1
    return np.array(position)[:n], np.array(direction)[:n], cap[:n]


def show(name, values):
    print(name, *(f"{float(v):.17g}" for v in values))


for number in range(150):
    kind = ["scattered", "mirrored", "tug"][number % 3]
    n = int(rng.integers(7, 25))
    position, direction, cap = layout(kind, n)
    n = len(cap)
    priority = number // 3 % 3
    b = columns(position, direction)
    size = np.linalg.norm(position, axis=1).max()
    # The library measures distance with torque over the size of the ship.
    a = b / np.r_[1, 1, 1, size, size, size][:, None]

    if number % 5 < 2:  # attainable
        request = a @ (cap * rng.uniform(0, 1, n) * rng.choice([0, 1], n))
    else:
        request = np.concatenate([rng.normal(size=3) * cap.sum() * rng.choice([0.05, 0.3, 2]),
                                  rng.normal(size=3) * cap.sum() * rng.choice([0.02, 0.1, 1])])
    force, torque = slice(0, 3), slice(3, 6)

    full = closest(a, request, cap)
    if np.abs(full - request).max() < 1e-12:
        achieved = request
    elif priority == 2:
        # Drop what no thrust could produce, then scale the rest.
        u, _ = nnls(a, request, maxiter=10000)
        possible = a @ u
        achieved = possible * min(1.0, largest_scale(a, possible, cap))
    else:
        first, second = (torque, force) if priority == 0 else (force, torque)
        held = closest(a[first], request[first], cap)
        rest = closest_holding(a[second], request[second], cap, a[first], held)
        achieved = np.zeros(6)
        achieved[first], achieved[second] = held, rest

    thrust = least_effort(a, achieved, cap)
    unit = np.r_[1, 1, 1, size, size, size]
    print("case", n, priority)
    for p, d, c in zip(position, direction, cap):
        print(*(f"{float(v):.6g}" for v in (*p, *d, c)))
    show("request", request * unit)
    show("achieved", achieved * unit)
    show("thrust", thrust)
    show("fuel", [least_fuel(a, achieved, cap)])
    show("authority", [largest_scale(a, request, cap)])
    print(number, kind, n, priority, file=sys.stderr)
