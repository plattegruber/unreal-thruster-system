// "Bring my docking port to the station's port and match its motion."
// Nobody says when to brake: go_to works that out from what the ship can do.
#include <cstdio>

#include "example_ship.h"

namespace js = jetselect;

int main() {
    const js::Vec3 my_port{0, 0, 5};
    const js::Vec3 station_port{0, 40, 0};

    // Both ships are described in a frame that drifts along with the formation.
    const js::BodyState station{.position = {500, 0, 0}, .angular_velocity = {0, 0, 0.01}};
    const js::BodyState tug{};

    js::Autopilot pilot{make_tug()};
    for (int tick = 0; tick < 3; ++tick) {
        // Recomputed every tick, because the station is turning.
        const js::TargetPoint port = js::guidance::point_on(station, station_port);
        const js::Command command{
            .attitude = js::guidance::point_at(tug, {0, 0, 1}, port.position),
            .translation = js::Translation::go_to(
                {.target = port, .control_point = my_port, .max_speed = 20}),
        };

        const js::StepResult& result = pilot.step(tug, command, 1.0 / 60.0);
        std::printf("port at (%.1f, %.1f, %.1f) moving (%.2f, %.2f, %.2f), arrived: %s, status: %s\n",
                    port.position.x, port.position.y, port.position.z, port.velocity.x,
                    port.velocity.y, port.velocity.z,
                    result.report.translation.arrived ? "yes" : "no",
                    js::describe(result.report.status));
    }
}
