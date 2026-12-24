// Thrusters that swivel. The library picks the angles and respects how fast they can move.
#include <cstdio>

#include "example_ship.h"

namespace js = jetselect;
using namespace js::literals;

int main() {
    js::Ship ship = make_tug();
    ship.thrusters[0].gimbal = js::Gimbal::cone(8_deg, 20_deg);  // main engine, any direction
    ship.thrusters[0].exhaust_velocity = 3400;

    // One big engine, so let the library turn the ship when it needs to brake.
    const js::Command command{
        .attitude = js::Attitude::automatic(),
        .translation = js::Translation::go_to({.target = {.position = {2'000, 0, 10'000}}}),
    };
    const double dt = 1.0 / 60.0;
    js::BodyState state{};
    js::Memory memory{};
    double propellant = 0;

    std::printf(" time   distance     speed    engine   nozzle\n");
    for (int tick = 0; tick <= 60 * 200; ++tick) {
        const js::StepResult result = js::step(ship, state, command, memory, dt);
        memory = result.memory;
        move(state, ship, result, dt);
        propellant += result.report.propellant_flow * dt;
        ship.body.mass -= result.report.propellant_flow * dt;

        // `gimbal` is a rotation from the nominal direction. To turn the nozzle mesh, use
        // Quat::from_rotation_vector(engine.gimbal).
        const js::ThrusterOutput& engine = result.thrusters[0];
        const js::GoalProgress& trip = result.report.translation;
        if (tick % 600 == 0 || trip.arrived) {
            std::printf("%4.0f s %7.0f m %7.1f m/s %6.0f kN %5.1f deg\n", tick * dt, trip.error,
                        trip.rate_error, engine.thrust / 1000,
                        js::length(engine.gimbal) / js::pi * 180);
        }
        if (trip.arrived) {
            std::printf("arrived, %.0f kg of propellant used\n", propellant);
            return 0;
        }
    }
    return 1;
}
