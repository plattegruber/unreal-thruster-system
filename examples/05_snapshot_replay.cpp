// Memory is a plain value, so saving, rewinding and replaying are ordinary copies.
#include <cstdio>

#include "example_ship.h"

namespace js = jetselect;

int main() {
    js::Autopilot pilot{make_tug()};
    const js::BodyState state{};
    const js::Command command{.attitude = js::Attitude::hold()};
    const double dt = 1.0 / 60.0;

    pilot.step(state, command, dt);
    const js::Memory saved = pilot.snapshot();

    const js::StepResult first = pilot.step(state, command, dt);
    pilot.restore(saved);
    const js::StepResult again = pilot.step(state, command, dt);

    std::printf("replay is identical: %s\n", first == again ? "yes" : "no");
    return first == again ? 0 : 1;
}
