// "Point this way and go this fast." The ship may turn to use its main engine first.
#include <cstdio>

#include "example_ship.h"

namespace js = jetselect;

int main() {
    const js::Ship ship = make_tug();

    const js::Command command{
        .attitude = js::Attitude::automatic(
            {.preferred = js::Attitude::point({.body_axis = {0, 0, 1}, .toward = {1, 0, 0}})}),
        .translation = js::Translation::velocity({.velocity = {0, 7.5, 0}}),
    };

    js::BodyState state{};  // your physics engine keeps this
    js::Memory memory{};
    const double dt = 1.0 / 60.0;

    std::printf(" time   angle left   speed error   status\n");
    for (int tick = 0; tick <= 60 * 120; ++tick) {
        const js::StepResult result = js::step(ship, state, command, memory, dt);
        memory = result.memory;

        // Here you would push at ship.thrusters[i].position with result.thrusters[i].force, and
        // set the plume from result.thrusters[i].throttle.
        move(state, ship, result, dt);

        const js::Report& report = result.report;
        const bool there = report.attitude.arrived && report.translation.arrived;
        if (tick % 600 == 0 || there) {
            std::printf("%4.0f s %8.2f deg %9.3f m/s   %s\n", tick * dt,
                        report.attitude.error / js::pi * 180, report.translation.rate_error,
                        js::describe(report.status));
        }
        if (there) return 0;
    }
    return 1;
}
