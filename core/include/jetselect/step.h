// The three functions at the heart of the library. All are pure: same inputs, same
// outputs, nothing remembered except what is in Memory.
#pragma once

#include "jetselect/command.h"
#include "jetselect/result.h"
#include "jetselect/ship.h"
#include "jetselect/state.h"

namespace jetselect {

// One tick: from where the ship is and what it should do, to a force for each thruster.
// Call it every physics step with that step's length `dt` in seconds.
JETSELECT_API StepResult step(const Ship& ship, const BodyState& state, const Command& command,
                              const Memory& memory, double dt);

// The first half of step(): the force and torque the goals call for right now.
JETSELECT_API ControlResult control(const Ship& ship, const BodyState& state,
                                    const Command& command, const Memory& memory, double dt);

// The second half of step(): the thrusts that best produce a force and torque.
JETSELECT_API Allocation allocate(const Ship& ship, const Wrench& desired, const Memory& memory,
                                  double dt);

}  // namespace jetselect
