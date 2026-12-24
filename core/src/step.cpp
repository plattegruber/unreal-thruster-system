// Stubs. Inputs are checked for real; nothing is computed yet, so every thruster is off.
#include "jetselect/step.h"

#include "jetselect/validate.h"

namespace jetselect {
namespace {

bool is_valid_dt(double dt) { return is_finite(dt) && dt > 0; }

StaticVector<ThrusterOutput> all_off(const Ship& ship) {
    StaticVector<ThrusterOutput> outputs;
    outputs.resize(ship.thrusters.size());
    return outputs;
}

}  // namespace

ControlResult control(const Ship& ship, const BodyState& state, const Command& command,
                      const Memory& memory, double dt) {
    ControlResult result;
    result.memory = memory;
    const bool valid = is_valid_dt(dt) && validate(ship).ok() && validate(state).ok() &&
                       validate(command).ok();
    result.status = valid ? Status::NotImplemented : Status::InvalidInput;
    return result;
}

Allocation allocate(const Ship& ship, const Wrench& desired, const Memory& memory, double dt) {
    Allocation result;
    result.memory = memory;
    result.thrusters = all_off(ship);
    const bool valid = is_valid_dt(dt) && is_finite(desired) && validate(ship).ok();
    result.status = valid ? Status::NotImplemented : Status::InvalidInput;
    return result;
}

StepResult step(const Ship& ship, const BodyState& state, const Command& command,
                const Memory& memory, double dt) {
    const ControlResult wanted = control(ship, state, command, memory, dt);

    StepResult result;
    result.report.status = wanted.status;
    result.report.attitude = wanted.attitude;
    result.report.translation = wanted.translation;
    if (wanted.status == Status::InvalidInput) {
        result.thrusters = all_off(ship);
        result.memory = memory;
        return result;
    }

    const Allocation got = allocate(ship, wanted.desired, wanted.memory, dt);
    result.thrusters = got.thrusters;
    result.memory = got.memory;
    result.report.status = got.status;
    result.report.requested = wanted.desired;
    result.report.achieved = got.achieved;
    result.report.torque_fraction = got.torque_fraction;
    result.report.force_fraction = got.force_fraction;
    result.report.propellant_flow = got.propellant_flow;
    result.report.solver_iterations = got.solver_iterations;
    return result;
}

}  // namespace jetselect
