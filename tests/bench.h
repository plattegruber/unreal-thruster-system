// Asks the allocator for one thing after another, without a ship flying.
#pragma once

#include <catch2/catch_test_macros.hpp>

#include "sim.h"

namespace test {

using namespace jetselect;

inline StepResult as_step(const Wrench& requested, const Allocation& a) {
    StepResult s;
    s.thrusters = a.thrusters;
    s.report.status = a.status;
    s.report.requested = requested;
    s.report.achieved = a.achieved;
    s.report.torque_fraction = a.torque_fraction;
    s.report.force_fraction = a.force_fraction;
    s.report.propellant_flow = a.propellant_flow;
    s.memory = a.memory;
    return s;
}

// Passes the memory on, and checks the rules of the hardware every time.
struct Bench {
    Ship ship{};
    Memory memory{};
    StepResult last{};
    Ship last_ship{};
    bool started = false;

    Allocation ask(const Wrench& wanted, double dt = 0.02) {
        const Allocation a = allocate(ship, wanted, memory, dt);
        const StepResult now = as_step(wanted, a);
        const auto broken = sim::broken_rules(ship, now, dt, started ? &last : nullptr,
                                              started ? &last_ship : nullptr);
        CAPTURE(broken);
        CHECK(broken.empty());
        memory = a.memory;
        last = now;
        last_ship = ship;
        started = true;
        return a;
    }
    Allocation ask_for(const Wrench& wanted, int ticks, double dt = 0.02) {
        Allocation a;
        for (int i = 0; i < ticks; ++i) a = ask(wanted, dt);
        return a;
    }
};

}  // namespace test
