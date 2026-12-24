// A convenience for callers who would rather not carry Memory themselves.
#pragma once

#include "jetselect/step.h"

namespace jetselect {

// Holds a ship and its Memory, and does nothing that step() does not.
class Autopilot {
public:
    explicit Autopilot(const Ship& ship) : ship_(ship) {}

    // The result stays valid until the next call.
    const StepResult& step(const BodyState& state, const Command& command, double dt) {
        result_ = jetselect::step(ship_, state, command, memory_, dt);
        memory_ = result_.memory;
        return result_;
    }

    // Edit freely between steps, for example to burn fuel or disable a thruster.
    Ship& ship() { return ship_; }
    const Ship& ship() const { return ship_; }

    Memory snapshot() const { return memory_; }
    void restore(const Memory& memory) { memory_ = memory; }

private:
    Ship ship_;
    Memory memory_{};
    StepResult result_;
};

}  // namespace jetselect
