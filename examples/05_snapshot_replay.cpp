// Memory is a plain value, so saving, rewinding and replaying are ordinary copies.
#include <cstdio>

#include "example_ship.h"

namespace js = jetselect;

int main() {
    const js::Command command{
        .attitude = js::Attitude::orientation(
            {.orientation = js::Quat::from_axis_angle({1, 2, 3}, 2)}),
        .translation = js::Translation::go_to({.target = {.position = {30, 0, 0}}}),
    };
    const double dt = 1.0 / 60.0;

    js::Autopilot pilot{make_tug()};
    js::BodyState state{};
    const auto fly = [&](double seconds) {
        for (int i = 0; i < seconds / dt; ++i) {
            move(state, pilot.ship(), pilot.step(state, command, dt), dt);
        }
    };

    fly(10);
    const js::BodyState saved_state = state;
    const js::Memory saved_memory = pilot.snapshot();

    fly(20);
    const js::BodyState first = state;

    state = saved_state;
    pilot.restore(saved_memory);
    fly(20);

    std::printf("after 30 s at (%.3f, %.3f, %.3f), and again at (%.3f, %.3f, %.3f)\n",
                first.position.x, first.position.y, first.position.z, state.position.x,
                state.position.y, state.position.z);
    std::printf("the replay is identical to the last bit: %s\n", first == state ? "yes" : "no");
    return first == state ? 0 : 1;
}
