// A reference rigid-body simulator that flies a ship with the library in the loop.
//
// It borrows the public types and their basic arithmetic, but not the library's dynamics:
// forces come from ThrusterOutput::force applied at Thruster::position, as a host engine
// would do it. sim::run() is the one to use in closed-loop tests; it fails the running
// Catch2 test by itself when an output breaks one of the rules in broken_rules().
#pragma once

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "jetselect/jetselect.h"

namespace sim {

// ---- Rigid body -------------------------------------------------------------------

// Motion of the centre of mass, in the reference frame.
struct Body {
    jetselect::Vec3 position{};
    jetselect::Quat orientation{};  // body to reference
    jetselect::Vec3 velocity{};
    jetselect::Vec3 angular_velocity{};
};

// Constant for one call of advance().
struct Loads {
    jetselect::Vec3 force{};         // N, body frame, turns with the ship
    jetselect::Vec3 torque{};        // N·m, body frame, about the centre of mass
    jetselect::Vec3 acceleration{};  // m/s², reference frame, such as uniform gravity
};

// Fourth-order Runge-Kutta. `substeps` of 0 picks enough to turn at most 0.02 rad in each.
void advance(Body& body, const jetselect::MassProperties& mass, const Loads& loads, double dt,
             int substeps = 0);

// Between a state about the centre of mass and one about the origin of the body frame.
jetselect::BodyState to_state(const Body& body, jetselect::Vec3 center_of_mass);
Body from_state(const jetselect::BodyState& state, jetselect::Vec3 center_of_mass);

// Sum of point forces: r x F about the centre of mass, body frame.
jetselect::Wrench sum_of_forces(const jetselect::Ship& ship, const jetselect::StepResult& result);

double kinetic_energy(const Body& body, const jetselect::MassProperties& mass);
// About the centre of mass, in the reference frame.
jetselect::Vec3 angular_momentum(const Body& body, const jetselect::MassProperties& mass);

// What Unreal keeps in single precision: velocity (in cm/s), angular velocity, orientation.
Body stored_as_float(const Body& body);
jetselect::Mat3 stored_as_float(const jetselect::Mat3& inertia);

// ---- Targets ----------------------------------------------------------------------

// Something to fly to. Its centre of mass accelerates steadily and it spins at a constant
// rate, so its state at any time is exact. For a tumbling target, advance() a Body instead.
struct Target {
    jetselect::BodyState start{};
    jetselect::Vec3 center_of_mass{};  // its body frame
    jetselect::Vec3 acceleration{};    // m/s², reference frame

    jetselect::BodyState at(double time) const;
};

// ---- Closed loop ------------------------------------------------------------------

// Rules every tick must obey whatever the goal is. Returns one line per broken rule.
// `previous` is null on the first tick, when thrusters start off and undeflected.
// `previous_ship` is the ship as it was on that tick.
std::vector<std::string> broken_rules(const jetselect::Ship& ship,
                                      const jetselect::StepResult& result, double dt,
                                      const jetselect::StepResult* previous = nullptr,
                                      const jetselect::Ship* previous_ship = nullptr);

using CommandFunction = std::function<jetselect::Command(
    double time, const jetselect::BodyState& state, const jetselect::StepResult& previous)>;

using StepFunction = std::function<jetselect::StepResult(
    const jetselect::Ship&, const jetselect::BodyState&, const jetselect::Command&,
    const jetselect::Memory&, double dt)>;

struct Options {
    jetselect::Vec3 acceleration{};        // m/s², reference frame, unknown to the library
    jetselect::Vec3 disturbance_torque{};  // N·m, body frame, unknown to the library
    // The real mass and inertia, if the library is to be given wrong ones.
    std::optional<jetselect::MassProperties> true_body{};
    bool float_storage = false;    // round the simulated state every tick, as Unreal does
    int lag_ticks = 0;             // the library and the command see a state this old
    bool burn_propellant = false;  // mass and inertia shrink as propellant leaves
    // Edits to the ship before each tick: damage, changed caps, docked cargo. The hull keeps
    // its motion when the centre of mass moves.
    std::function<void(double time, jetselect::Ship&)> edit_ship{};
    double rate_tolerance = 1e-3;  // rad/s, to settle on goals that are only a turn rate
    int substeps = 0;              // per tick, see advance()
    StepFunction step = jetselect::step;
};

// How one goal went, measured on the true state rather than taken from the report. Assumes
// the same kind of goal throughout; with waypoints, look at the samples instead.
// Units are rad and rad/s, or m and m/s.
struct Track {
    double initial_error = 0, peak_error = 0, final_error = 0;
    double initial_rate_error = 0, peak_rate_error = 0, final_rate_error = 0;
    // Furthest past the goal, and furthest sideways, relative to the direction in which the
    // error first pointed. For velocity and turn rate goals these are about the rate error.
    // Both stay zero when the run starts at the goal; peak_error says it all there.
    double overshoot = 0;
    double sideways = 0;
    // When it came within the command's tolerances for good. For attitudes only the angle
    // counts. Infinity if it was not there at the end.
    double settled_at = jetselect::infinity;
    // When the library first said so.
    double reported_arrival_at = jetselect::infinity;
};

// Taken at the start of every tick, plus one at the very end.
struct Sample {
    double time = 0;
    jetselect::BodyState state{};      // the true one
    jetselect::Vec3 attitude_error{};  // rotation vector to the goal, reference frame
    jetselect::Vec3 rate_error{};      // goal minus actual
    jetselect::Vec3 position_error{};
    jetselect::Vec3 velocity_error{};
    jetselect::Report report{};  // of the tick that starts here; the last one repeats
    double total_thrust = 0;     // N, sum over thrusters
};

struct Run {
    Track attitude{};
    Track translation{};
    double impulse = 0;     // N·s, summed over thrusters
    double propellant = 0;  // kg, from thrusters with an exhaust velocity
    double peak_angular_speed = 0;
    int peak_iterations = 0;
    Body body{};               // at the end
    jetselect::Ship ship{};      // at the end, as the library knew it
    jetselect::StepResult last{};
    std::vector<Sample> samples{};
    std::vector<std::string> broken_rules{};  // the first few; run() has already failed the test
};

Run run(const jetselect::Ship& ship, const jetselect::BodyState& initial,
        const CommandFunction& command, double dt, double duration, const Options& options = {});

}  // namespace sim
