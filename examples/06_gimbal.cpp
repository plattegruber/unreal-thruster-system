// Thrusters that swivel. The library picks the angles and respects how fast they can move.
#include <cstdio>

#include "example_ship.h"

namespace js = jetselect;
using namespace js::literals;

int main() {
    js::Ship ship = make_tug();
    ship.thrusters[0].gimbal = js::Gimbal::cone(8_deg, 20_deg);  // main engine, any direction
    ship.thrusters.push_back({
        .position = {0, 3, 0},
        .direction = {0, 0, 1},
        .max_thrust = 20'000,
        .gimbal = js::Gimbal::hinge({1, 0, 0}, -90_deg, 90_deg, 45_deg),  // swinging nacelle
    });

    // One big engine, so let the library turn the ship when it needs to brake.
    const js::Command command{
        .attitude = js::Attitude::automatic(),
        .translation = js::Translation::go_to({.target = {.position = {0, 0, 10'000}}}),
    };
    const js::StepResult result = js::step(ship, js::BodyState{}, command, js::Memory{}, 1.0 / 60.0);

    // `gimbal` is a rotation from the nominal direction: use it to turn the nozzle mesh.
    const js::Quat nozzle = js::Quat::from_rotation_vector(result.thrusters[0].gimbal);
    std::printf("main engine: %.0f N, nozzle turned (%.3f, %.3f, %.3f, %.3f), status: %s\n",
                result.thrusters[0].thrust, nozzle.w, nozzle.x, nozzle.y, nozzle.z,
                js::describe(result.report.status));
}
