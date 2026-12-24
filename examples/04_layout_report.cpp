// "What can this ship actually do?"
#include <cstdio>

#include "example_ship.h"

namespace js = jetselect;

int main() {
    js::Ship ship = make_tug();

    const js::LayoutReport layout = js::analyze(ship);
    std::printf("status: %s, controllable axes: %d of 6\n", js::describe(layout.status),
                layout.controllable_axes);
    const char* axes = "xyz";
    for (std::size_t i = 0; i < 3; ++i) {
        std::printf("  %c: force +%.0f/-%.0f N, torque +%.0f/-%.0f N m\n", axes[i],
                    layout.force[i].positive, layout.force[i].negative, layout.torque[i].positive,
                    layout.torque[i].negative);
    }
    std::printf("time to flip end over end: %.1f s\n",
                js::estimate_turn_time(ship, {0, 1, 0}, js::pi));

    // Mistakes are reported, not guessed at.
    ship.thrusters.push_back({.position = {0, 0, 0}, .direction = {0, 0, 2}});
    for (const js::ProblemReport& p : js::validate(ship).problems) {
        std::printf("thruster %zu: %s\n", p.thruster, js::describe(p.problem));
    }
}
