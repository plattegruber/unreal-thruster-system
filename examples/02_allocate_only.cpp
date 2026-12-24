// Bring your own controller: ask for a force and torque, get thruster forces back.
#include <cstdio>

#include "example_ship.h"

namespace js = jetselect;

int main() {
    js::Ship ship = make_tug();
    ship.settings.objective = js::Objective::MinimumFuel;
    const js::Wrench desired{.force = {0, 200, 0}, .torque = {0, 0, 500}};

    for (const bool damaged : {false, true}) {
        if (damaged) ship.thrusters[5].availability = js::Availability::Disabled;
        const js::Allocation out = js::allocate(ship, desired, js::Memory{}, 1.0 / 60.0);

        std::printf("%s: %s, %.0f%% of the torque and %.0f%% of the force\n",
                    damaged ? "without thruster 5" : "all thrusters", js::describe(out.status),
                    100 * out.torque_fraction, 100 * out.force_fraction);
        for (std::size_t i = 0; i < out.thrusters.size(); ++i) {
            if (out.thrusters[i].thrust > 0.01) {
                std::printf("  thruster %2zu: %5.1f N\n", i, out.thrusters[i].thrust);
            }
        }
        std::printf("  force (%.1f, %.1f, %.1f) N, torque (%.1f, %.1f, %.1f) N m\n",
                    out.achieved.force.x, out.achieved.force.y, out.achieved.force.z,
                    out.achieved.torque.x, out.achieved.torque.y, out.achieved.torque.z);
    }
}
