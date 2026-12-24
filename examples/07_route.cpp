// Fly a route. Waypoints with a velocity are passed through, the others are stops.
#include <cstdio>

#include "example_ship.h"

namespace js = jetselect;

int main() {
    js::guidance::Route route;
    route.waypoints.push_back({.target = {.position = {0, 0, 60}, .velocity = {0, 1.5, 1.5}}});
    route.waypoints.push_back({.target = {.position = {0, 60, 90}, .velocity = {0, 2, 0}}});
    route.waypoints.push_back({.target = {.position = {40, 100, 90}}});

    js::Autopilot pilot{make_tug()};
    js::BodyState state{};
    js::GoalProgress progress{};
    js::guidance::RouteMemory memory{};
    const double dt = 1.0 / 60.0;

    for (int tick = 0; tick <= 60 * 400; ++tick) {
        const js::guidance::RouteStep next = js::guidance::follow(route, progress, memory);
        if (next.memory.current != memory.current || next.finished) {
            std::printf("%4.0f s at (%5.1f, %5.1f, %5.1f), %.1f m/s\n", tick * dt,
                        state.position.x, state.position.y, state.position.z,
                        js::length(state.velocity));
        }
        if (next.finished) return 0;
        memory = next.memory;

        const js::Command command{.attitude = js::Attitude::hold(),
                                  .translation = next.translation};
        const js::StepResult& result = pilot.step(state, command, dt);
        progress = result.report.translation;
        move(state, pilot.ship(), result, dt);
    }
    return 1;
}
