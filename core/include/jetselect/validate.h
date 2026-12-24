// Checking inputs. step() runs these itself; call them directly to find out what is wrong.
#pragma once

#include <cstddef>
#include <cstdint>

#include "jetselect/command.h"
#include "jetselect/ship.h"
#include "jetselect/state.h"

namespace jetselect {

enum class Problem : std::uint8_t {
    NotFinite,                 // NaN or infinity where a number is needed
    MassNotPositive,
    InertiaNotSymmetric,
    InertiaNotPositiveDefinite,
    AuthorityMarginOutOfRange,
    TooManyThrusters,          // more than max_thrusters were supplied
    DirectionNotUnit,
    MaxThrustNotSet,           // left at its default, or NaN or infinite
    MaxThrustNegative,
    MinThrustOutOfRange,       // must be in [0, max_thrust]
    ThrottleRateNotPositive,
    ExhaustVelocityNegative,
    GimbalAxisInvalid,         // hinge axis must be unit and not parallel to the thrust
    GimbalRangeInvalid,
    GimbalRateNotPositive,
    OrientationNotUnit,
    PointAxisZero,             // body_axis or toward has no direction
    LimitNotPositive,          // a speed limit, rate limit or tolerance
    AutomaticNeedsHeading,     // automatic() cannot be combined with rate() or torque()
};

inline constexpr std::size_t not_a_thruster = static_cast<std::size_t>(-1);

struct ProblemReport {
    Problem problem = Problem::NotFinite;
    std::size_t thruster = not_a_thruster;  // index into Ship::thrusters, if it is about one

    constexpr bool operator==(const ProblemReport&) const = default;
};

struct Validation {
    StaticVector<ProblemReport, 32> problems{};  // the first 32; empty means valid

    constexpr bool ok() const { return problems.empty(); }
    constexpr bool operator==(const Validation&) const = default;
};

JETSELECT_API Validation validate(const Ship& ship);
JETSELECT_API Validation validate(const BodyState& state);
JETSELECT_API Validation validate(const Command& command);

// A short English description, for logs and editor messages.
JETSELECT_API const char* describe(Problem problem);

}  // namespace jetselect
