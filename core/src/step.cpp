#include "jetselect/step.h"

namespace jetselect {

StepResult step(const Ship& ship, const BodyState& state, const Command& command,
                const Memory& memory, double dt) {
    const ControlResult wanted = control(ship, state, command, memory, dt);

    StepResult result;
    result.report.status = wanted.status;
    result.report.attitude = wanted.attitude;
    result.report.translation = wanted.translation;
    if (wanted.status == Status::InvalidInput) {
        result.thrusters.resize(ship.thrusters.size());  // all off
        result.memory = wanted.memory;
        return result;
    }

    const Allocation got = allocate(ship, wanted.desired, wanted.memory, dt);
    result.thrusters = got.thrusters;
    result.memory = got.memory;
    if (wanted.status == Status::Ok) result.report.status = got.status;
    result.report.requested = wanted.desired;
    result.report.achieved = got.achieved;
    result.report.torque_fraction = got.torque_fraction;
    result.report.force_fraction = got.force_fraction;
    result.report.propellant_flow = got.propellant_flow;
    result.report.solver_iterations = got.solver_iterations;
    return result;
}

}  // namespace jetselect
