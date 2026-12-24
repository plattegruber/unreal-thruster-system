#include "attainable.h"

#include <cmath>

#include "linear_program.h"

namespace jetselect::detail {
namespace {

double largest_entry(const Vec6& v) {
    double result = 0;
    for (const double entry : v) result = larger(result, std::abs(entry));
    return result;
}

// The layout with one half of every wrench blanked out.
Layout only_half(const Layout& layout, std::size_t first) {
    Layout half = layout;
    half.dropped_count = 0;
    for (std::size_t i = 0; i < half.count; ++i) {
        for (std::size_t r = 0; r < 6; ++r) {
            if (r < first || r >= first + 3) half.column[i][r] = 0;
        }
    }
    return half;
}

// Force of one thruster at its cap, in scaled units.
Vec3 full_push(const Layout& layout, std::size_t i) {
    const Vec6& a = layout.column[i];
    return Vec3{a[0], a[1], a[2]} * layout.cap[i];
}

// Grows `basis` (orthonormal, `rank` long) by `v` if v is not already in its span.
void extend_basis(Mat6& basis, int& rank, Vec6 v) {
    for (int pass = 0; pass < 2; ++pass) {
        for (std::size_t k = 0; k < static_cast<std::size_t>(rank); ++k) {
            const double along = dot6(basis[k], v);
            for (std::size_t r = 0; r < 6; ++r) v[r] -= along * basis[k][r];
        }
    }
    const double size = std::sqrt(dot6(v, v));
    if (rank == 6 || size < 1e-6) return;
    for (std::size_t r = 0; r < 6; ++r) basis[static_cast<std::size_t>(rank)][r] = v[r] / size;
    ++rank;
}

// Largest s with A x = committed + s * direction. Rows not in play must be zero throughout.
double solve_ray(LinearProgram& lp, const Vec6& committed, Vec6 direction, Caps* use) {
    // Measure the direction in units of what each row can do at most, so that s is of order
    // one however weak the thrusters along this direction are.
    double size = 0;
    for (std::size_t r = 0; r < 6; ++r) {
        double row = 0;
        for (std::size_t i = 0; i < lp.count; ++i) row = larger(row, std::abs(lp.column[i][r]));
        if (row > 0) {
            size = larger(size, std::abs(direction[r]) / row);
        } else if (direction[r] != 0) {
            // Nothing acts on this row at all. The simplex would find out; save it the work.
            size = infinity;
        }
    }
    const bool hopeless = size == infinity;
    const std::size_t scale = lp.count++;
    lp.target = committed;
    lp.upper[scale] = hopeless ? 0 : infinity;
    lp.cost[scale] = -1;
    lp.column[scale] = {};
    if (!hopeless) {
        for (std::size_t r = 0; r < 6; ++r) lp.column[scale][r] = -direction[r] / size;
    }

    LinearResult found;
    solve_linear(lp, found);
    if (!found.feasible) return -1;
    if (use) {
        for (std::size_t i = 0; i < scale; ++i) (*use)[i] = found.x[i];
    }
    const double s = found.x[scale];
    return s > 1e-9 ? s / size : 0;
}

}  // namespace

double attainable_scale(const Layout& layout, const Caps& caps, const Vec6& committed,
                        const Vec6& direction, Caps* use) {
    if (use) *use = {};

    // Parts nothing can act on: ignore them if they are rounding noise, else give up.
    Vec6 wanted = direction, base = committed;
    const double lost = remove_dropped(layout, wanted);
    remove_dropped(layout, base);
    const bool possible = largest_entry(direction) > 0 && lost <= 1e-6 * largest_entry(direction);

    LinearProgram lp;
    lp.count = layout.count;
    for (std::size_t i = 0; i < layout.count; ++i) {
        const Vec6& a = layout.column[i];
        for (std::size_t r = 0; r < 6; ++r) lp.column[i][r] = a[r] * caps[i];
        lp.upper[i] = caps[i] > 0 && !layout.stuck[i] ? 1 : 0;
        if (layout.stuck[i]) {
            for (std::size_t r = 0; r < 6; ++r) base[r] -= lp.column[i][r];
        }
    }
    return solve_ray(lp, base, possible ? wanted : Vec6{}, use);
}

double attainable_scale(const Layout& layout, const Wrench& committed, const Wrench& direction,
                        Rest rest, Caps* use) {
    if (use) *use = {};
    const Vec6 base = layout.to_scaled(committed);
    const Vec6 wanted = layout.to_scaled(direction);
    if (!(largest_entry(wanted) > 0)) return 0;

    if (rest == Rest::Free && (direction.force == Vec3{} || direction.torque == Vec3{})) {
        // The half that matters stands on its own.
        const std::size_t first = direction.force == Vec3{} ? torque_rows : force_rows;
        const Layout half = only_half(layout, first);
        Vec6 half_base{};
        for (std::size_t r = first; r < first + 3; ++r) half_base[r] = base[r];
        return attainable_scale(half, half.cap, half_base, wanted, use);
    }
    return attainable_scale(layout, layout.cap, base, wanted, use);
}

Caps equal_caps(const Layout& layout) {
    Caps caps{};
    for (std::size_t i = 0; i < layout.count; ++i) {
        caps[i] = layout.cap[i] > 0 && !layout.stuck[i] ? 1 : 0;
    }
    return caps;
}

// A thruster helps with pushing both ways only if the others can cancel it, so this is the
// rank of those that take part in some combination adding up to nothing.
int controllable_directions(const Layout& layout, const Caps& caps, Mat6& basis, int enough) {
    std::array<bool, max_thrusters> cancels{};
    basis = {};
    int rank = 0;
    for (std::size_t i = 0; i < layout.count && rank < enough; ++i) {
        if (cancels[i] || caps[i] <= 0) continue;
        Caps others = caps;
        others[i] = 0;
        Vec6 opposite = layout.column[i];
        for (double& entry : opposite) entry = -entry;
        Caps use{};
        if (!(attainable_scale(layout, others, Vec6{}, opposite, &use) > 0)) continue;
        cancels[i] = true;
        extend_basis(basis, rank, layout.column[i]);
        for (std::size_t j = 0; j < layout.count; ++j) {
            if (use[j] <= 1e-9 || cancels[j]) continue;
            cancels[j] = true;
            extend_basis(basis, rank, layout.column[j]);
        }
    }
    return rank;
}

namespace {

// `first` is the first row of the half in question.
Reach reach_of_half(const Layout& layout, std::size_t first, Rest rest) {
    const Layout half = rest == Rest::Free ? only_half(layout, first) : layout;
    Mat6 basis{};
    int rank = controllable_directions(half, equal_caps(half), basis);

    // Complete the basis. A pure force or torque is within reach if it is square to every
    // direction that is not, and of those only this half matters.
    const int reached = rank;
    for (std::size_t r = 0; r < 6; ++r) {
        Vec6 unit{};
        unit[r] = 1;
        extend_basis(basis, rank, unit);
    }
    Mat6 blocked{};
    int blocked_rank = 0;
    for (int k = reached; k < rank; ++k) {
        Vec6 part{};
        for (std::size_t r = first; r < first + 3; ++r) {
            part[r] = basis[static_cast<std::size_t>(k)][r];
        }
        extend_basis(blocked, blocked_rank, part);
    }

    Reach reach;
    reach.rank = 3 - blocked_rank;
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            double entry = r == c ? 1 : 0;
            for (std::size_t k = 0; k < static_cast<std::size_t>(blocked_rank); ++k) {
                entry -= blocked[k][first + r] * blocked[k][first + c];
            }
            reach.keep.m[r * 3 + c] = entry;
        }
    }
    return reach;
}

}  // namespace

Reach torque_reach(const Layout& layout, Rest rest) {
    return reach_of_half(layout, torque_rows, rest);
}

Reach force_reach(const Layout& layout) {
    return reach_of_half(layout, force_rows, Rest::Zero);
}

Vec3 strongest_push(const Layout& layout, Vec3 way, Vec3 torque) {
    LinearProgram lp;
    lp.count = layout.count;
    const Vec6 held = layout.to_scaled({.force = {}, .torque = torque});
    for (std::size_t r = torque_rows; r < 6; ++r) lp.target[r] = held[r];
    for (std::size_t i = 0; i < layout.count; ++i) {
        for (std::size_t r = torque_rows; r < 6; ++r) {
            const double part = layout.column[i][r] * layout.cap[i];
            if (layout.stuck[i]) lp.target[r] -= part;
            else lp.column[i][r] = part;
        }
        lp.upper[i] = layout.cap[i] > 0 && !layout.stuck[i] ? 1 : 0;
        lp.cost[i] = -dot(full_push(layout, i), way);
    }
    LinearResult found;
    solve_linear(lp, found);
    if (!found.feasible) return {};
    Vec3 force{};
    for (std::size_t i = 0; i < layout.count; ++i) {
        force = force + full_push(layout, i) * (layout.stuck[i] ? 1 : found.x[i]);
    }
    return force * layout.force_scale;
}

Vec3 strongest_push(const Layout& layout) {
    // The furthest corner of a convex shape is not always found from one start, so climb from
    // the few directions in which most thrust is available, balanced or not.
    std::array<Vec3, 4> starts{};
    std::array<double, 4> promise{};
    for (std::size_t j = 0; j < layout.count; ++j) {
        if (layout.cap[j] <= 0) continue;
        const Vec3 way = normalized(full_push(layout, j));
        double total = 0;
        for (std::size_t i = 0; i < layout.count; ++i) total += larger(0, dot(full_push(layout, i), way));
        std::size_t place = starts.size();
        for (std::size_t k = 0; k < starts.size(); ++k) {
            if (promise[k] > 0 && dot(starts[k], way) > 0.95) {
                place = total > promise[k] ? k : starts.size();
                break;
            }
            if (total > promise[k] && place == starts.size()) place = k;
        }
        if (place < starts.size()) {
            starts[place] = way;
            promise[place] = total;
        }
    }

    Vec3 best{};
    for (std::size_t tried = 0; tried < starts.size(); ++tried) {
        std::size_t k = 0;
        for (std::size_t j = 1; j < starts.size(); ++j) {
            if (promise[j] > promise[k]) k = j;
        }
        if (promise[k] * layout.force_scale <= length(best)) break;
        promise[k] = 0;
        Vec3 way = starts[k], last{};
        for (int climb = 0; climb < 4; ++climb) {
            const Vec3 force = strongest_push(layout, way, {});
            const bool climbing = length(force) > length(last) * (1 + 1e-6);
            last = force;
            const Vec3 next = normalized(force);
            if (!climbing || next == Vec3{} || dot(next, way) > 1 - 1e-6) break;
            way = next;
        }
        if (length(last) > length(best) * (1 + 1e-6)) best = last;
    }
    return best;
}

double fastest_turn(const Ship& ship, const Layout& layout, Vec3 axis, double angle) {
    const Vec3 momentum = ship.body.inertia * axis;
    const Vec3 gyroscopic = cross(axis, momentum);
    const auto acceleration = [&](double rate_squared, double sign) {
        return attainable_scale(layout, {.force = {}, .torque = gyroscopic * rate_squared},
                                {.force = {}, .torque = momentum * sign});
    };
    // Radians covered per unit of rate squared while speeding up and slowing down again, and
    // the matching share for time.
    const auto angle_per_rate_squared = [&](double rate_squared) {
        const double speed_up = acceleration(rate_squared, 1);
        const double slow_down = acceleration(rate_squared, -1);
        if (!(speed_up > 0 && slow_down > 0)) return infinity;
        return 0.5 / speed_up + 0.5 / slow_down;
    };

    const double at_rest = angle_per_rate_squared(0);
    if (at_rest == infinity) return infinity;
    const double simple = 2 * std::sqrt(angle * at_rest);
    if (length(gyroscopic) <= 1e-9 * length(momentum)) return simple;

    // Off a principal axis part of the torque is spent on holding the axis, more so the
    // faster the turn. Follow the rate up in steps until the angle is covered.
    const double full_range = angle / at_rest;
    double step = full_range / 32;
    double covered = 0, time = 0, rate_squared = 0, before = at_rest;
    for (int i = 0; i < 200; ++i) {
        const double after = angle_per_rate_squared(rate_squared + step);
        if (after > 1.5 * before) {
            // Close to the fastest rate the ship can hold. Creep up on it, then coast.
            if (before > 20 * at_rest || step < 1e-9 * full_range) break;
            step /= 2;
            continue;
        }
        const double mean = 0.5 * (before + after);
        const double part = smaller(1, (angle - covered) / (mean * step));
        const double next = rate_squared + part * step;
        time += 2 * mean * (std::sqrt(next) - std::sqrt(rate_squared));
        if (part < 1) return time;
        covered += mean * step;
        rate_squared = next;
        before = after;
    }
    return rate_squared > 0 ? time + (angle - covered) / std::sqrt(rate_squared) : infinity;
}

}  // namespace jetselect::detail
