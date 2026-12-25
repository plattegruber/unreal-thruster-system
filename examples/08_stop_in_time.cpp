// Cruise, ask at every tick how far a stop would take, and order it when it is time. A game can use
// the same number to warn the player, or to draw where braking has to begin.
#include <cstdio>

#include "example_ship.h"

namespace js = jetselect;

int main() {
    const js::Vec3 course{0, 0, 1}, station{0, 0, 5'000};
    const double cruise = 100, dt = 1.0 / 60.0;

    // Nose on the course, but it may turn round to brake with its main engine.
    const js::Attitude attitude = js::Attitude::automatic(
        {.preferred = js::Attitude::point({.body_axis = {0, 0, 1}, .toward = course})});
    js::Command order{attitude, js::Translation::velocity({.velocity = course * cruise})};

    js::Autopilot pilot{make_tug()};
    js::BodyState state{.velocity = course * cruise};
    bool stopping = false;

    for (int tick = 0; tick <= 60 * 120; ++tick) {
        const double left = js::length(station - state.position);
        const js::StoppingEstimate stop = js::estimate_stop(pilot.ship(), state, attitude);
        if (!stopping && left < 1.05 * stop.distance) {
            std::printf("%4.1f s: %4.0f m to go, a stop takes %4.0f m. Stop there.\n", tick * dt,
                        left, stop.distance);
            order.translation = js::Translation::go_to(
                {.target = {.position = station}, .max_speed = cruise});
            stopping = true;
        }
        const js::StepResult& result = pilot.step(state, order, dt);
        if (stopping && result.report.translation.arrived) {
            std::printf("%4.1f s: stopped %.2f m from the station\n", tick * dt, left);
            return 0;
        }
        move(state, pilot.ship(), result, dt);
    }
    return 1;
}
