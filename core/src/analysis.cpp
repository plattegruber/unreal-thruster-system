#include "jetselect/analysis.h"

#include <cmath>
#include <limits>

#include "attainable.h"
#include "jetselect/validate.h"
#include "layout.h"

namespace jetselect {
namespace detail {
namespace {

constexpr double not_a_number = std::numeric_limits<double>::quiet_NaN();

Wrench along_axis(std::size_t row, double size) {
    Vec3 v;
    (row % 3 == 0 ? v.x : row % 3 == 1 ? v.y : v.z) = size;
    return row < torque_rows ? Wrench{.force = v, .torque = {}} : Wrench{.force = {}, .torque = v};
}

Vec6 unit_vector(std::size_t row, double sign) {
    Vec6 v{};
    v[row] = sign;
    return v;
}

using Marks = std::array<bool, max_thrusters>;

// Whether a pure push along `direction` is possible with thrusters of any strength. Unmarks those
// that it does not take.
bool can_push(const Layout& layout, const Vec6& direction, Marks& needed) {
    Caps use{};
    if (!(attainable_scale(layout, equal_caps(layout), Vec6{}, direction, &use) > 0)) return false;
    for (std::size_t i = 0; i < layout.count; ++i) needed[i] = needed[i] && use[i] > 1e-9;
    return true;
}

}  // namespace
}  // namespace detail

LayoutReport analyze(const Ship& ship) {
    using namespace detail;

    LayoutReport report;
    if (!validate(ship).ok()) {
        report.status = Status::InvalidInput;
        return report;
    }
    const Layout layout = make_layout(ship);
    Mat6 basis;
    report.controllable_axes = controllable_directions(layout, basis);

    struct Push {
        Vec6 direction{};
        bool possible = false;
        Marks needed{};  // the thrusters that may be essential to it
    };
    std::array<Push, 12> pushes{};
    std::size_t pushes_count = 0;

    for (std::size_t row = 0; row < 6; ++row) {
        const std::size_t axis = row % 3;
        const bool is_force = row < torque_rows;
        for (const double sign : {1.0, -1.0}) {
            const auto best = [&](const Wrench& direction) {
                return larger(0, attainable_scale(layout, Wrench{}, direction));
            };
            const double push = best(along_axis(row, sign));
            double acceleration = push / ship.body.mass;
            if (!is_force) {
                // Turning about this axis alone may take torque about the others too.
                const Vec3 turn = along_axis(row, sign).torque;
                acceleration = best({.force = {}, .torque = ship.body.inertia * turn});
            }
            AxisPair& strength = is_force ? report.force[axis] : report.torque[axis];
            AxisPair& response = is_force ? report.linear_acceleration[axis]
                                          : report.angular_acceleration[axis];
            (sign > 0 ? strength.positive : strength.negative) = push;
            (sign > 0 ? response.positive : response.negative) = acceleration;
            if (!(push > 0)) {
                report.issues.push_back(
                    {.kind = is_force ? LayoutIssueKind::NoForce : LayoutIssueKind::NoTorque,
                     .axis = static_cast<int>(axis),
                     .positive = sign > 0});
            }
            Push& p = pushes[pushes_count++];
            p.direction = unit_vector(row, sign);
            p.needed.fill(true);
            p.possible = can_push(layout, p.direction, p.needed);
        }
    }

    // A thruster is critical if losing it takes away a push along some axis, or a whole
    // direction of control that lies between the axes.
    Ship damaged = ship;
    for (std::size_t i = 0; i < layout.count; ++i) {
        if (!(layout.cap[i] > 0) || layout.stuck[i]) continue;
        damaged.thrusters[i].availability = Availability::Disabled;
        const Layout without = make_layout(damaged);
        damaged.thrusters[i].availability = ship.thrusters[i].availability;
        bool critical = controllable_directions(without, basis) < report.controllable_axes;
        for (Push& p : pushes) {
            if (critical) break;
            if (p.possible && p.needed[i]) critical = !can_push(without, p.direction, p.needed);
        }
        if (critical) {
            report.issues.push_back({.kind = LayoutIssueKind::CriticalThruster, .thruster = i});
        }
    }
    return report;
}

Authority authority(const Ship& ship, const Wrench& direction) {
    Authority result;
    if (!validate(ship).ok() || !is_finite(direction) || direction == Wrench{}) {
        result.status = Status::InvalidInput;
        return result;
    }
    result.scale =
        detail::larger(0, detail::attainable_scale(detail::make_layout(ship), {}, direction));
    if (!(result.scale > 0)) result.status = Status::Underactuated;
    return result;
}

double estimate_turn_time(const Ship& ship, Vec3 axis, double angle) {
    axis = normalized(axis);
    if (!validate(ship).ok() || !is_finite(angle) || axis == Vec3{}) return detail::not_a_number;
    if (angle == 0) return 0;
    return detail::fastest_turn(ship, detail::make_layout(ship), angle > 0 ? axis : -axis,
                                std::abs(angle));
}

double estimate_velocity_change_time(const Ship& ship, Vec3 delta_v) {
    if (!validate(ship).ok() || !is_finite(delta_v)) return detail::not_a_number;
    const double size = length(delta_v);
    if (size == 0) return 0;
    const Authority push = authority(ship, {.force = normalized(delta_v), .torque = {}});
    return push.scale > 0 ? size * ship.body.mass / push.scale : infinity;
}

}  // namespace jetselect
