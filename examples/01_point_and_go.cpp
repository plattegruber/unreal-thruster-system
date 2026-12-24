// "Point this way and go this fast."
#include <cstdio>

#include "example_ship.h"

namespace js = jetselect;

int main() {
    const js::Ship ship = make_tug();

    const js::Command command{
        .attitude = js::Attitude::point({.body_axis = {0, 0, 1}, .toward = {1, 0, 0}}),
        .translation = js::Translation::velocity({.velocity = {0, 7.5, 0}}),
    };

    const js::BodyState state{};  // your physics engine fills this in every tick
    js::Memory memory{};
    const double dt = 1.0 / 60.0;

    for (int tick = 0; tick < 3; ++tick) {
        const js::StepResult result = js::step(ship, state, command, memory, dt);
        memory = result.memory;

        for (std::size_t i = 0; i < result.thrusters.size(); ++i) {
            // apply_force(ship.thrusters[i].position, result.thrusters[i].force);
            // set_plume(i, result.thrusters[i].throttle);
        }
        std::printf("tick %d: %zu thrusters, status: %s\n", tick, result.thrusters.size(),
                    js::describe(result.report.status));
    }
}
