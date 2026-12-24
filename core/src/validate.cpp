#include "jetselect/validate.h"

#include <cmath>

namespace jetselect {
namespace {

// Loose enough for vectors that went through single precision in the host.
constexpr double unit_tolerance = 1e-5;

bool is_unit(Vec3 v) { return is_finite(v) && std::abs(length(v) - 1.0) <= unit_tolerance; }

bool is_unit(const Quat& q) {
    const double norm_squared = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    return std::abs(norm_squared - 1.0) <= 2 * unit_tolerance;
}

bool is_nan(double value) { return !is_finite(value) && value != infinity && value != -infinity; }

// Limits may be infinite, but not NaN, zero or negative.
bool is_positive_limit(double value) { return !is_nan(value) && value > 0; }

void add(Validation& result, Problem problem, std::size_t thruster = not_a_thruster) {
    result.problems.push_back({problem, thruster});
}

void validate_body(const MassProperties& body, Validation& result) {
    if (!is_finite(body.mass) || !is_finite(body.center_of_mass) || !is_finite(body.inertia)) {
        add(result, Problem::NotFinite);
        return;
    }
    if (body.mass <= 0) add(result, Problem::MassNotPositive);

    // Scale to order one first, so that huge ships do not overflow the determinant.
    const Mat3& j = body.inertia;
    double largest = 0;
    for (const double entry : j.m) largest = std::fmax(largest, std::abs(entry));
    if (largest <= 0) {
        add(result, Problem::InertiaNotPositiveDefinite);
        return;
    }
    const double xx = j(0, 0) / largest, yy = j(1, 1) / largest, zz = j(2, 2) / largest;
    const double xy = j(0, 1) / largest, xz = j(0, 2) / largest, yz = j(1, 2) / largest;
    if (std::abs(xy - j(1, 0) / largest) > unit_tolerance ||
        std::abs(xz - j(2, 0) / largest) > unit_tolerance ||
        std::abs(yz - j(2, 1) / largest) > unit_tolerance) {
        add(result, Problem::InertiaNotSymmetric);
        return;
    }
    const double minor = xx * yy - xy * xy;
    const double determinant =
        xx * (yy * zz - yz * yz) - xy * (xy * zz - yz * xz) + xz * (xy * yz - yy * xz);
    if (!(xx > 0 && minor > 0 && determinant > 0)) {
        add(result, Problem::InertiaNotPositiveDefinite);
    }
}

void validate_gimbal(const Thruster& t, std::size_t i, Validation& result) {
    const Gimbal& g = t.gimbal;
    if (g.kind == GimbalKind::Fixed) return;

    if (!is_positive_limit(g.max_rate)) add(result, Problem::GimbalRateNotPositive, i);

    const bool finite = is_finite(g.min_angle) && is_finite(g.max_angle);
    if (g.kind == GimbalKind::Cone) {
        if (!finite || g.max_angle < 0 || g.max_angle > pi / 2 + unit_tolerance) {
            add(result, Problem::GimbalRangeInvalid, i);
        }
        return;
    }
    if (!is_unit(g.axis) || length(cross(g.axis, t.direction)) <= unit_tolerance) {
        add(result, Problem::GimbalAxisInvalid, i);
    }
    if (!finite || g.min_angle > 0 || g.max_angle < 0 ||
        g.max_angle - g.min_angle > pi + unit_tolerance) {
        add(result, Problem::GimbalRangeInvalid, i);
    }
}

void validate_thruster(const Thruster& t, std::size_t i, Validation& result) {
    const bool throttles = t.throttling != Throttling::OnOff;
    if (!is_finite(t.position)) add(result, Problem::NotFinite, i);
    if (!is_unit(t.direction)) add(result, Problem::DirectionNotUnit, i);
    if (!is_finite(t.max_thrust)) {
        add(result, Problem::MaxThrustNotSet, i);
    } else if (t.max_thrust < 0) {
        add(result, Problem::MaxThrustNegative, i);
    } else if (throttles && !(t.min_thrust >= 0 && t.min_thrust <= t.max_thrust)) {
        add(result, Problem::MinThrustOutOfRange, i);
    }
    if (throttles && !is_positive_limit(t.max_throttle_rate)) {
        add(result, Problem::ThrottleRateNotPositive, i);
    }
    if (!is_finite(t.exhaust_velocity)) {
        add(result, Problem::NotFinite, i);
    } else if (t.exhaust_velocity < 0) {
        add(result, Problem::ExhaustVelocityNegative, i);
    }
    validate_gimbal(t, i, result);
}

bool is_finite_target(const TargetPoint& p) {
    return is_finite(p.position) && is_finite(p.velocity) && is_finite(p.acceleration);
}

}  // namespace

Validation validate(const Ship& ship) {
    Validation result;
    validate_body(ship.body, result);
    const double margin = ship.settings.authority_margin;
    if (!is_finite(margin) || margin <= 0 || margin > 1) {
        add(result, Problem::AuthorityMarginOutOfRange);
    }
    if (ship.thrusters.overflowed()) add(result, Problem::TooManyThrusters);
    for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
        validate_thruster(ship.thrusters[i], i, result);
    }
    return result;
}

Validation validate(const BodyState& state) {
    Validation result;
    if (!is_finite(state.position) || !is_finite(state.velocity) ||
        !is_finite(state.angular_velocity) || !is_finite(state.orientation)) {
        add(result, Problem::NotFinite);
    } else if (!is_unit(state.orientation)) {
        add(result, Problem::OrientationNotUnit);
    }
    return result;
}

Validation validate(const Command& command) {
    Validation result;

    const Attitude& a = command.attitude;
    if (!is_finite(a.target_rate) || !is_finite(a.raw_torque) || !is_finite(a.body_axis) ||
        !is_finite(a.toward) || !is_finite(a.target_orientation)) {
        add(result, Problem::NotFinite);
    } else if (a.mode == AttitudeMode::Orientation && !is_unit(a.target_orientation)) {
        add(result, Problem::OrientationNotUnit);
    } else if (a.mode == AttitudeMode::Point &&
               (normalized(a.body_axis) == Vec3{} || normalized(a.toward) == Vec3{})) {
        add(result, Problem::PointAxisZero);
    }
    if (!is_positive_limit(a.max_rate) || !is_positive_limit(a.tolerance)) {
        add(result, Problem::LimitNotPositive);
    }
    if (a.serve_translation && (a.mode == AttitudeMode::Rate || a.mode == AttitudeMode::Torque)) {
        add(result, Problem::AutomaticNeedsHeading);
    }

    const Translation& t = command.translation;
    if (!is_finite_target(t.target) || !is_finite(t.raw_force) ||
        (t.control_point && !is_finite(*t.control_point))) {
        add(result, Problem::NotFinite);
    }
    if (!is_positive_limit(t.max_speed) || !is_positive_limit(t.position_tolerance) ||
        !is_positive_limit(t.velocity_tolerance)) {
        add(result, Problem::LimitNotPositive);
    }
    return result;
}

const char* describe(Problem problem) {
    switch (problem) {
        case Problem::NotFinite: return "a value is NaN or infinite";
        case Problem::MassNotPositive: return "mass must be greater than zero";
        case Problem::InertiaNotSymmetric: return "inertia tensor is not symmetric";
        case Problem::InertiaNotPositiveDefinite:
            return "inertia tensor is not positive definite (is it set?)";
        case Problem::AuthorityMarginOutOfRange: return "authority_margin must be in (0, 1]";
        case Problem::TooManyThrusters: return "more thrusters than JETSELECT_MAX_THRUSTERS";
        case Problem::DirectionNotUnit: return "thruster direction is not a unit vector";
        case Problem::MaxThrustNotSet: return "max_thrust is not set";
        case Problem::MaxThrustNegative: return "max_thrust is negative";
        case Problem::MinThrustOutOfRange: return "min_thrust must be between 0 and max_thrust";
        case Problem::ThrottleRateNotPositive:
            return "max_throttle_rate must be greater than zero (infinity for instant)";
        case Problem::ExhaustVelocityNegative: return "exhaust_velocity is negative";
        case Problem::GimbalAxisInvalid:
            return "hinge axis must be a unit vector, not parallel to the thrust direction";
        case Problem::GimbalRangeInvalid:
            return "gimbal range must include 0 and span at most 180 degrees";
        case Problem::GimbalRateNotPositive:
            return "gimbal max_rate must be greater than zero (infinity for instant)";
        case Problem::OrientationNotUnit: return "orientation is not a unit quaternion";
        case Problem::PointAxisZero: return "body_axis and toward must have a direction";
        case Problem::LimitNotPositive: return "limits and tolerances must be greater than zero";
        case Problem::AutomaticNeedsHeading:
            return "automatic attitude needs free, hold, orientation or point";
    }
    return "unknown problem";
}

}  // namespace jetselect
