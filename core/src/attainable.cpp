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

// Largest s with A x = committed + s * direction. Rows not in play must be zero throughout.
double solve_ray(LinearProgram& lp, const Vec6& committed, Vec6 direction,
                 std::array<double, max_thrusters>* use) {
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

double attainable_scale(const Layout& layout, const std::array<double, max_thrusters>& caps,
                        const Vec6& committed, const Vec6& direction,
                        std::array<double, max_thrusters>* use) {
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
                        Rest rest) {
    const Vec6 base = layout.to_scaled(committed);
    const Vec6 wanted = layout.to_scaled(direction);
    const double size = largest_entry(wanted);
    if (!(size > 0)) return 0;

    if (rest == Rest::Free && (direction.force == Vec3{} || direction.torque == Vec3{})) {
        // Blank out the half that does not matter. The other half stands on its own.
        const std::size_t first = direction.force == Vec3{} ? torque_rows : force_rows;
        Layout half = layout;
        half.dropped_count = 0;
        Vec6 half_base{}, half_wanted{};
        for (std::size_t r = first; r < first + 3; ++r) {
            half_base[r] = base[r];
            half_wanted[r] = wanted[r];
        }
        for (std::size_t i = 0; i < half.count; ++i) {
            for (std::size_t r = 0; r < 6; ++r) {
                if (r < first || r >= first + 3) half.column[i][r] = 0;
            }
        }
        return attainable_scale(half, half.cap, half_base, half_wanted);
    }
    return attainable_scale(layout, layout.cap, base, wanted);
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
