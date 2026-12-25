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
    half.dropped_count = half.one_way_count = 0;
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

// Gives what the columns of each movable thruster leave of its cap to those of them that are
// in use, or to all. Returns false if that would not help anyone.
bool share_out(const Layout& layout, const LinearResult& found, bool to_all, LinearProgram& lp) {
    bool helps = false;
    for (std::size_t i = 0; i < layout.count; i += layout.ways[i]) {
        const std::size_t ways = layout.ways[i];
        if (ways < 2) continue;
        double left = 1;
        std::size_t takers = 0;
        bool wants_more = false;
        for (std::size_t k = i; k < i + ways; ++k) {
            if (lp.upper[k] <= 0) continue;
            left -= found.x[k];
            if (to_all || found.x[k] > 1e-9) ++takers;
            wants_more = wants_more || found.x[k] > lp.upper[k] - 1e-9;
        }
        if (takers == 0 || (!to_all && (!wants_more || left < 1e-3))) continue;
        helps = true;
        for (std::size_t k = i; k < i + ways; ++k) {
            const bool takes = to_all || found.x[k] > 1e-9;
            lp.upper[k] = found.x[k] + (takes ? larger(0, left) / static_cast<double>(takers) : 0);
        }
    }
    return helps;
}

// Solves an LP whose first columns are those of `layout` at full cap, so that x is a share of
// the cap. Columns of the same thruster start with equal parts of it, and then pass on what they
// do not need. Whatever comes out is possible, but perhaps not quite the best.
void solve_shared(const Layout& layout, LinearProgram& lp, LinearResult& found) {
    solve_linear(lp, found);
    if (!layout.shared) return;
    for (int round = 0; round < 3 && found.feasible; ++round) {
        if (!share_out(layout, found, false, lp)) return;
        LinearResult better;
        solve_linear(lp, better);
        better.iterations += found.iterations;
        if (!better.feasible) return;
        found = better;
    }
}

// Cap shares to start with.
double first_share(const Layout& layout, std::size_t i) {
    return 1.0 / static_cast<double>(layout.ways[i]);
}

// Largest s with A x = committed + s * direction. Rows not in play must be zero throughout.
//
// If that is next to nothing, directions a millionth to any side will do as well. A ship without
// a thruster to spare can go exactly one way, which rounding error would have it miss.
double solve_ray(const Layout& layout, LinearProgram& lp, const Vec6& committed, Vec6 direction,
                 Caps* use) {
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
    const std::size_t thrusters = lp.count, scale = lp.count++;
    lp.target = committed;
    lp.upper[scale] = hopeless ? 0 : infinity;
    lp.cost[scale] = -1;
    lp.column[scale] = {};
    if (!hopeless) {
        const double length = std::sqrt(dot6(direction, direction)) / size;
        const double tilt = 1e-6 * length;
        for (std::size_t r = 0; r < 6; ++r) {
            const double entry = -direction[r] / size;
            lp.column[scale][r] = std::abs(entry) > tilt ? entry : 0;
        }
        // Thrusters that would add less than a ten-millionth of their thrust stay off.
        Vec6 in_play{};
        for (std::size_t i = 0; i < thrusters; ++i) {
            const Vec6& a = lp.column[i];
            lp.cost[i] = lp.upper[i] > 0 ? 1e-7 / length * std::sqrt(dot6(a, a)) : 0;
            for (std::size_t r = 0; r < 6; ++r) in_play[r] += std::abs(a[r]);
        }
        for (std::size_t r = 0; r < 6; ++r) {
            for (const double side : {1.0, -1.0}) {
                if (!(in_play[r] > 0)) continue;
                const std::size_t i = lp.count++;
                lp.column[i] = lp.column[scale];
                lp.column[i][r] += side * tilt;
                lp.upper[i] = infinity;
                lp.cost[i] = -0.999;
            }
        }
    }

    LinearResult found;
    solve_shared(layout, lp, found);
    if (!found.feasible && layout.shared && largest_entry(committed) > 0) {
        // Perhaps the caps are only shared out the wrong way for what is committed.
        LinearProgram first = lp;
        first.target = {};
        for (std::size_t r = 0; r < 6; ++r) first.column[scale][r] = -committed[r];
        first.upper[scale] = 1;
        first.count = scale + 1;
        solve_shared(layout, first, found);
        if (!found.feasible || found.x[scale] < 1 - 1e-9) return -1;
        share_out(layout, found, true, lp);
        solve_shared(layout, lp, found);
    }
    if (!found.feasible) return -1;
    double s = 0;
    for (std::size_t i = scale; i < lp.count; ++i) s += found.x[i];
    if (s > found.x[scale]) {
        LinearProgram straight = lp;
        straight.count = scale + 1;
        LinearResult exact;
        solve_shared(layout, straight, exact);
        if (exact.feasible && exact.x[scale] > 0.5 * s) {
            found = exact;
            s = exact.x[scale];
        }
    }
    if (use) {
        for (std::size_t i = 0; i < thrusters; ++i) (*use)[i] = found.x[i];
    }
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
        lp.upper[i] = caps[i] > 0 && !layout.stuck[i] ? first_share(layout, i) : 0;
        if (layout.stuck[i]) {
            for (std::size_t r = 0; r < 6; ++r) base[r] -= lp.column[i][r];
        }
    }
    return solve_ray(layout, lp, base, possible ? wanted : Vec6{}, use);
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

int controllable_directions(const Layout& layout, Mat6& basis) {
    basis = {};
    int rank = 0;
    for (std::size_t i = 0; i < layout.count; ++i) {
        if (layout.balanced[i]) extend_basis(basis, rank, layout.column[i]);
    }
    return rank;
}

namespace {

// `first` is the first row of the half in question.
Reach reach_of_half(const Layout& layout, std::size_t first, Rest rest) {
    Mat6 basis{};
    int rank = 0;
    if (rest == Rest::Free) {
        Layout half = only_half(layout, first);
        find_balanced(half);
        rank = controllable_directions(half, basis);
    } else {
        rank = controllable_directions(layout, basis);
    }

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
    // A trace of torque that the ship has no control over must not stand in the way.
    Vec6 held = layout.to_scaled({.force = {}, .torque = torque});
    Vec6 possible = held;
    if (remove_dropped(layout, possible) <= 1e-6 * larger(1, largest_entry(held))) held = possible;
    for (std::size_t r = torque_rows; r < 6; ++r) lp.target[r] = held[r];
    for (std::size_t i = 0; i < layout.count; ++i) {
        for (std::size_t r = torque_rows; r < 6; ++r) {
            const double part = layout.column[i][r] * layout.cap[i];
            if (layout.stuck[i]) lp.target[r] -= part;
            else lp.column[i][r] = part;
        }
        lp.upper[i] = layout.cap[i] > 0 && !layout.stuck[i] ? first_share(layout, i) : 0;
        // Thrusters that push all but square to the way are not worth running. Rounding may make
        // them seem to help a trace, and at full thrust they would turn the push aside by a lot.
        const Vec3 push = full_push(layout, i);
        lp.cost[i] = 0.01 * length(push) - dot(push, way);
    }
    LinearResult found;
    solve_shared(layout, lp, found);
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
        for (std::size_t i = 0; i < layout.count; i += layout.ways[i]) {
            double most = 0;  // one thruster cannot push every way at once
            for (std::size_t k = i; k < i + layout.ways[i]; ++k) {
                most = larger(most, dot(full_push(layout, k), way));
            }
            total += most;
        }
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
