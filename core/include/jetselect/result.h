// What comes back from a step.
#pragma once

#include <array>
#include <cstdint>

#include "jetselect/config.h"
#include "jetselect/math.h"
#include "jetselect/static_vector.h"

namespace jetselect {

// How flying through a point is coming along; part of Memory.
enum class Passing : std::uint8_t {
    No,
    Matching,   // the target turned out to be moving, so match it instead
    Steering,   // to arrive with the velocity asked for
    Hitting,    // the same, but with whatever velocity it takes
    Following,  // burns to catch up with a marker that will go through the point on time
    Missed,     // too far off; go straight back to the point
    Done,       // gone through; carry on at the velocity asked for
};

// Everything the library carries from one tick to the next. Start with Memory{}, pass
// in the one you got back last time, and treat the contents as private.
//
// Trivially copyable, so saving, replaying and rolling back are plain copies.
struct Memory {
    std::uint64_t steps = 0;
    std::uint32_t thruster_count = 0;                     // warm start is dropped if this changes
    std::array<double, max_thrusters> thrust{};           // N, last output
    std::array<Vec3, max_thrusters> gimbal{};             // rad, current deflection
    std::array<double, max_thrusters> pulse_remainder{};  // N·s owed, mostly by on/off thrusters
    std::array<std::int8_t, max_thrusters> bound{};       // solver working set: -1, 0, +1
    Vec3 turn_axis{};                                       // steadies turns close to 180 degrees
    bool turning_to_burn = false;
    Vec3 burn_direction{};                                  // where to push, reference frame
    Vec3 aim{};                                             // last direction to point in, and
    Vec3 aim_rate{};                                        // how fast it turns, rad/s
    bool attitude_arrived = false;                          // keep arrival from flickering
    bool translation_arrived = false;
    Passing passing = Passing::No;                          // for GoToGoal::pass_through
    Vec3 pass_point{};                                      // m, the target it was planned for
    Vec3 pass_velocity{};                                   // m/s, of the marker
    double pass_time = 0;                                   // s, until it is due there

    constexpr bool operator==(const Memory&) const = default;
};

enum class Status : std::uint8_t {
    Ok,              // the request was delivered in full, on/off thrusters taken on average
    Saturated,       // thrusters are at their limits or still swinging round; see the fractions
    Underactuated,   // this layout cannot produce part of the request at any thrust
    IterationLimit,  // the solver stopped early; the output is valid but not optimal
    InvalidInput,    // see validate(); all thrusters are commanded off
};
constexpr const char* describe(Status status) {
    switch (status) {
        case Status::Ok: return "ok";
        case Status::Saturated: return "saturated";
        case Status::Underactuated: return "underactuated";
        case Status::IterationLimit: return "iteration limit";
        case Status::InvalidInput: return "invalid input";
    }
    return "unknown";
}

// One per thruster, in the order of Ship::thrusters.
struct ThrusterOutput {
    Vec3 force{};           // N, body frame; apply it at Thruster::position
    double thrust = 0;    // N, never above max_thrust
    double throttle = 0;  // thrust / max_thrust, 0 to 1
    Vec3 direction{};       // where the force points now, gimbal included, body frame
    Vec3 gimbal{};          // rad, deflection from nominal as a rotation vector, body frame
    double mass_flow = 0; // kg/s, if exhaust_velocity is set
    bool at_limit = false;

    constexpr bool operator==(const ThrusterOutput&) const = default;
};

// How a goal is coming along. Units are rad and rad/s for attitude, m and m/s for
// translation. Goals that only concern velocity leave `error` at zero.
struct GoalProgress {
    double error = 0;
    double rate_error = 0;
    double time_to_go = infinity;  // s, an estimate; infinity if unknown or unreachable
    bool arrived = false;

    constexpr bool operator==(const GoalProgress&) const = default;
};

struct Report {
    Status status = Status::Ok;
    Wrench requested{};            // what the goals called for
    Wrench achieved{};             // what the thrusters will actually produce this tick
    double torque_fraction = 0;  // share of the requested torque delivered, 0 to 1
    double force_fraction = 0;   // share of the requested force delivered, 0 to 1
                                 // (both count on/off thrusters at their average)
    GoalProgress attitude{};
    GoalProgress translation{};
    double propellant_flow = 0;  // kg/s, all thrusters
    int solver_iterations = 0;

    constexpr bool operator==(const Report&) const = default;
};

struct StepResult {
    StaticVector<ThrusterOutput> thrusters{};
    Report report{};
    Memory memory{};  // pass this to the next step

    constexpr bool operator==(const StepResult&) const = default;
};

struct ControlResult {
    Status status = Status::Ok;
    Wrench desired{};
    GoalProgress attitude{};
    GoalProgress translation{};
    Memory memory{};

    constexpr bool operator==(const ControlResult&) const = default;
};

struct Allocation {
    StaticVector<ThrusterOutput> thrusters{};
    Status status = Status::Ok;
    Wrench achieved{};
    double torque_fraction = 0;
    double force_fraction = 0;
    double propellant_flow = 0;
    int solver_iterations = 0;
    Memory memory{};

    constexpr bool operator==(const Allocation&) const = default;
};

}  // namespace jetselect
