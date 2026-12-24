// Bring your own controller: ask for a force and torque, get thruster forces back.
#include <cstdio>

#include "example_ship.h"

namespace js = jetselect;

int main() {
    js::Ship ship = make_tug();
    ship.settings.objective = js::Objective::MinimumFuel;
    ship.thrusters[3].availability = js::Availability::Disabled;  // battle damage

    const js::Wrench desired{.force = {0, 200, 0}, .torque = {0, 0, 500}};
    const js::Allocation out = js::allocate(ship, desired, js::Memory{}, 1.0 / 60.0);

    std::printf("status: %s, delivered %.0f%% of the torque and %.0f%% of the force\n",
                js::describe(out.status), 100 * out.torque_fraction, 100 * out.force_fraction);
}
