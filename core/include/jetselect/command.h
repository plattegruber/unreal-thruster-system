// What the ship should do: one rotation goal and one translation goal.
//
// Goals are in the reference frame. Things on the hull (body_axis, control_point) and
// raw forces and torques are in the body frame.
#pragma once

#include <cstdint>
#include <optional>

#include "jetselect/math.h"
#include "jetselect/state.h"

namespace jetselect {

// ---- Rotation ---------------------------------------------------------------------

struct RateGoal {
    Vec3 angular_velocity{};  // rad/s
};
struct OrientationGoal {
    Quat orientation{};
    Vec3 angular_velocity{};        // rad/s, of the target orientation itself
    double max_rate = infinity;   // rad/s
    double tolerance = 1_deg;     // rad, for reporting arrival
};
struct PointGoal {
    Vec3 body_axis{};               // which axis of the ship to aim, body frame
    Vec3 toward{};                  // where to aim it; any non-zero length
    double max_rate = infinity;   // rad/s
    double tolerance = 1_deg;     // rad, for reporting arrival
};
struct TorqueGoal {
    Vec3 torque{};  // N·m, body frame
};
struct AutomaticGoal;

enum class AttitudeMode : std::uint8_t { Free, Hold, Rate, Orientation, Point, Torque };

struct Attitude {
    AttitudeMode mode = AttitudeMode::Free;
    bool serve_translation = false;
    Quat target_orientation{};
    Vec3 target_rate{};
    Vec3 body_axis{};
    Vec3 toward{};
    Vec3 raw_torque{};
    double max_rate = infinity;
    double tolerance = 1_deg;

    // Ask for no torque. An existing spin continues.
    static constexpr Attitude free() { return {}; }

    // Stop rotating.
    static constexpr Attitude hold() {
        Attitude a;
        a.mode = AttitudeMode::Hold;
        return a;
    }
    // Spin at a given rate.
    static constexpr Attitude rate(const RateGoal& goal) {
        Attitude a;
        a.mode = AttitudeMode::Rate;
        a.target_rate = goal.angular_velocity;
        return a;
    }
    // Take up a full orientation, roll included.
    static constexpr Attitude orientation(const OrientationGoal& goal) {
        Attitude a;
        a.mode = AttitudeMode::Orientation;
        a.target_orientation = goal.orientation;
        a.target_rate = goal.angular_velocity;
        a.max_rate = goal.max_rate;
        a.tolerance = goal.tolerance;
        return a;
    }
    // Aim one axis of the ship somewhere. Roll about that axis is left free.
    static constexpr Attitude point(const PointGoal& goal) {
        Attitude a;
        a.mode = AttitudeMode::Point;
        a.body_axis = goal.body_axis;
        a.toward = goal.toward;
        a.max_rate = goal.max_rate;
        a.tolerance = goal.tolerance;
        return a;
    }
    // Ask for a torque directly.
    static constexpr Attitude torque(const TorqueGoal& goal) {
        Attitude a;
        a.mode = AttitudeMode::Torque;
        a.raw_torque = goal.torque;
        return a;
    }
    // Let the library turn the ship whenever that serves the translation goal, for
    // example to aim a main engine, and otherwise follow `preferred`.
    static constexpr Attitude automatic();
    static constexpr Attitude automatic(const AutomaticGoal& goal);

    constexpr bool operator==(const Attitude&) const = default;
};

struct AutomaticGoal {
    Attitude preferred = Attitude::hold();  // free, hold, orientation or point
};

constexpr Attitude Attitude::automatic(const AutomaticGoal& goal) {
    Attitude a = goal.preferred;
    a.serve_translation = true;
    return a;
}
constexpr Attitude Attitude::automatic() { return automatic(AutomaticGoal{}); }

// ---- Translation ------------------------------------------------------------------

// `control_point` is the point on the ship that the goal applies to, in the body frame.
// Leave it empty to use the centre of mass.

struct VelocityGoal {
    Vec3 velocity{};  // m/s
    std::optional<Vec3> control_point = std::nullopt;
    double velocity_tolerance = 0.01;  // m/s, for reporting arrival
};
struct MatchGoal {
    TargetPoint target{};
    std::optional<Vec3> control_point = std::nullopt;
    double velocity_tolerance = 0.01;  // m/s, for reporting arrival
};
struct GoToGoal {
    TargetPoint target{};
    std::optional<Vec3> control_point = std::nullopt;
    double max_speed = infinity;       // m/s, relative to the target
    double position_tolerance = 0.1;   // m, for reporting arrival
    double velocity_tolerance = 0.01;  // m/s, for reporting arrival
    // Fly through the target at the target's velocity instead of stopping there. The target
    // stands still, and the velocity is only aimed for: arrival is about the position alone.
    bool pass_through = false;
};
struct ForceGoal {
    Vec3 force{};  // N, body frame
};

enum class TranslationMode : std::uint8_t { Free, Velocity, Match, GoTo, Force };

struct Translation {
    TranslationMode mode = TranslationMode::Free;
    TargetPoint target{};
    std::optional<Vec3> control_point = std::nullopt;
    Vec3 raw_force{};
    double max_speed = infinity;
    double position_tolerance = 0.1;
    double velocity_tolerance = 0.01;
    bool pass_through = false;

    // Ask for no force. Existing motion continues.
    static constexpr Translation free() { return {}; }

    // Travel at a given velocity.
    static constexpr Translation velocity(const VelocityGoal& goal) {
        Translation t;
        t.mode = TranslationMode::Velocity;
        t.target.velocity = goal.velocity;
        t.control_point = goal.control_point;
        t.velocity_tolerance = goal.velocity_tolerance;
        return t;
    }
    // Match the velocity of a moving point, wherever it is.
    static constexpr Translation match(const MatchGoal& goal) {
        Translation t;
        t.mode = TranslationMode::Match;
        t.target = goal.target;
        t.control_point = goal.control_point;
        t.velocity_tolerance = goal.velocity_tolerance;
        return t;
    }
    // Travel to a point that may be moving and finish at rest relative to it. Decides
    // for itself when to start braking.
    static constexpr Translation go_to(const GoToGoal& goal) {
        Translation t;
        t.mode = TranslationMode::GoTo;
        t.target = goal.target;
        t.control_point = goal.control_point;
        t.max_speed = goal.max_speed;
        t.position_tolerance = goal.position_tolerance;
        t.velocity_tolerance = goal.velocity_tolerance;
        t.pass_through = goal.pass_through;
        return t;
    }
    // Ask for a force directly.
    static constexpr Translation force(const ForceGoal& goal) {
        Translation t;
        t.mode = TranslationMode::Force;
        t.raw_force = goal.force;
        return t;
    }

    constexpr bool operator==(const Translation&) const = default;
};

struct Command {
    Attitude attitude = Attitude::free();
    Translation translation = Translation::free();

    constexpr bool operator==(const Command&) const = default;
};

}  // namespace jetselect
