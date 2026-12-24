// Describing a ship: its mass and its thrusters. All vectors are in the body frame.
#pragma once

#include <cstdint>
#include <limits>

#include "jetselect/math.h"
#include "jetselect/static_vector.h"

namespace jetselect {

struct MassProperties {
    double mass = 0;        // kg
    Vec3 center_of_mass{};    // m
    Mat3 inertia{};           // kg·m², about the centre of mass, full tensor

    constexpr bool operator==(const MassProperties&) const = default;
};

enum class GimbalKind : std::uint8_t { Fixed, Hinge, Cone };

// How far, and how fast, a thruster can swivel away from Thruster::direction.
// Prefer the factories to filling this in by hand.
struct Gimbal {
    GimbalKind kind = GimbalKind::Fixed;
    Vec3 axis{};             // Hinge only: unit rotation axis
    double min_angle = 0;  // rad; Hinge only, at most 0
    double max_angle = 0;  // rad; for Cone this is the half-angle
    double max_rate = 0;   // rad/s; infinity means it snaps instantly

    static constexpr Gimbal fixed() { return {}; }

    // Swings about one axis. The range must contain 0 and span at most 180 degrees.
    static constexpr Gimbal hinge(Vec3 axis, double min_angle, double max_angle,
                                  double max_rate) {
        return {GimbalKind::Hinge, axis, min_angle, max_angle, max_rate};
    }
    // Tilts any way, up to `half_angle` (at most 90 degrees) from its nominal direction.
    static constexpr Gimbal cone(double half_angle, double max_rate) {
        return {GimbalKind::Cone, {}, 0, half_angle, max_rate};
    }

    constexpr bool operator==(const Gimbal&) const = default;
};

enum class Throttling : std::uint8_t {
    Continuous,  // any thrust from min_thrust to max_thrust, or off
    OnOff,       // full thrust or nothing, averaged over time by pulsing
};

enum class Availability : std::uint8_t {
    Nominal,
    Disabled,  // failed or switched off: always outputs zero
    StuckOn,   // cannot be shut down: always outputs max_thrust, others compensate
};

struct Thruster {
    // Where the force acts, m.
    Vec3 position{};
    // Direction of the force on the ship, unit length. Exhaust leaves the other way.
    Vec3 direction{};
    // Hard cap, N. Must be set: the default is deliberately invalid.
    double max_thrust = std::numeric_limits<double>::quiet_NaN();
    // Lowest thrust it can sustain while firing, N.
    double min_thrust = 0;  // ignored for on/off thrusters
    Throttling throttling = Throttling::Continuous;
    // Fraction of max_thrust per second; infinity means it responds instantly. Ignored for
    // on/off thrusters.
    double max_throttle_rate = infinity;
    Gimbal gimbal = Gimbal::fixed();
    // m/s. If set, outputs include propellant flow. Specific impulse x 9.80665.
    double exhaust_velocity = 0;
    Availability availability = Availability::Nominal;

    constexpr bool operator==(const Thruster&) const = default;
};

// What gives way when the thrusters cannot deliver everything that was asked for.
enum class Priority : std::uint8_t {
    TorqueFirst,  // keep pointing correctly, reduce acceleration
    ForceFirst,   // keep accelerating correctly, reduce turning
    Balanced,     // scale both down together
};

// How to choose when several thruster combinations give the same result.
enum class Objective : std::uint8_t {
    Smooth,       // spread the load; outputs vary continuously
    MinimumFuel,  // fewest newtons in total; fewer thrusters fire, and they switch abruptly
};

struct Settings {
    Priority priority = Priority::TorqueFirst;
    Objective objective = Objective::Smooth;
    // Fraction of the true braking authority to plan with, in (0, 1]. Lower brakes earlier.
    double authority_margin = 0.8;

    constexpr bool operator==(const Settings&) const = default;
};

// A plain value. Fuel burn, damage and changed caps are edits made between ticks.
// To take a thruster out of service set its availability; removing it renumbers the rest.
struct Ship {
    MassProperties body{};
    StaticVector<Thruster> thrusters{};
    Settings settings{};

    constexpr bool operator==(const Ship&) const = default;
};

}  // namespace jetselect
