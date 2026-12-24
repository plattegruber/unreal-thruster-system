// Questions about what a ship can do. Meant for design time and occasional use, not for
// every tick. Movable thrusters are assumed to sit at their nominal direction.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "jetselect/result.h"
#include "jetselect/ship.h"

namespace jetselect {

struct AxisPair {
    double positive = 0;
    double negative = 0;  // a magnitude, so also zero or more

    constexpr bool operator==(const AxisPair&) const = default;
};

enum class LayoutIssueKind : std::uint8_t {
    NoForce,                 // cannot push this way without also turning
    NoTorque,                // cannot turn this way without also pushing
    CriticalThruster,        // losing this thruster loses control of some axis
};

struct LayoutIssue {
    LayoutIssueKind kind = LayoutIssueKind::NoForce;
    int axis = 0;            // 0, 1, 2 for body x, y, z; NoForce and NoTorque only
    bool positive = true;    // which way along the axis; NoForce and NoTorque only
    std::size_t thruster = 0;  // CriticalThruster only

    constexpr bool operator==(const LayoutIssue&) const = default;
};

struct LayoutReport {
    Status status = Status::Ok;
    int controllable_axes = 0;  // 0 to 6; 6 means full control

    // Indexed by body axis. The largest pure force (no torque) and pure torque (no force).
    std::array<AxisPair, 3> force{};                 // N
    std::array<AxisPair, 3> torque{};                // N·m
    std::array<AxisPair, 3> linear_acceleration{};   // m/s²
    std::array<AxisPair, 3> angular_acceleration{};  // rad/s²

    StaticVector<LayoutIssue, max_thrusters + 12> issues{};

    constexpr bool operator==(const LayoutReport&) const = default;
};
JETSELECT_API LayoutReport analyze(const Ship& ship);

struct Authority {
    Status status = Status::Ok;
    double scale = 0;  // the largest s for which s * direction is attainable

    constexpr bool operator==(const Authority&) const = default;
};
// How far the ship can push along one particular mix of force and torque.
JETSELECT_API Authority authority(const Ship& ship, const Wrench& direction);

// Seconds to turn by `angle` radians about a body axis, from rest to rest.
// Infinity if the ship cannot; NaN if the input is invalid or, for now, always.
JETSELECT_API double estimate_turn_time(const Ship& ship, Vec3 axis, double angle);

// Seconds to change velocity by `delta_v` (m/s, body frame) without turning.
// Infinity if the ship cannot; NaN if the input is invalid or, for now, always.
JETSELECT_API double estimate_velocity_change_time(const Ship& ship, Vec3 delta_v);

}  // namespace jetselect
