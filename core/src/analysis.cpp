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

// Marks the thrusters without which a pure push along `direction` is impossible.
void mark_critical(const Layout& layout, const Caps& caps, const Vec6& direction,
                   std::array<bool, max_thrusters>& critical) {
    Caps use{};
    if (!(attainable_scale(layout, caps, Vec6{}, direction, &use) > 0)) return;
    // Only a thruster used by every solution can be essential.
    std::array<bool, max_thrusters> suspect{};
    for (std::size_t i = 0; i < layout.count; ++i) suspect[i] = use[i] > 1e-9;
    for (std::size_t i = 0; i < layout.count; ++i) {
        if (!suspect[i] || critical[i]) continue;
        Caps without = caps;
        without[i] = 0;
        if (!(attainable_scale(layout, without, Vec6{}, direction, &use) > 0)) {
            critical[i] = true;
            continue;
        }
        for (std::size_t j = 0; j < layout.count; ++j) {
            suspect[j] = suspect[j] && use[j] > 1e-9;
        }
    }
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
    const Caps caps = equal_caps(layout);
    std::array<bool, max_thrusters> critical{};

    Mat6 basis;
    report.controllable_axes = controllable_directions(layout, caps, basis);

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
            mark_critical(layout, caps, unit_vector(row, sign), critical);
        }
    }

    // A thruster is critical if losing it takes away a push along some axis, or a whole
    // direction of control that lies between the axes.
    for (std::size_t i = 0; i < layout.count; ++i) {
        if (!critical[i] && caps[i] > 0 && report.controllable_axes > 0) {
            Caps without = caps;
            without[i] = 0;
            critical[i] = controllable_directions(layout, without, basis,
                                                  report.controllable_axes) <
                          report.controllable_axes;
        }
        if (critical[i]) {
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
