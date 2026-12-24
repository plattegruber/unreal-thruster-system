// "Bring my docking port to the station's port and match its motion."
// Nobody says when to brake: go_to works that out from what the ship can do.
#include <cstdio>

#include "example_ship.h"

namespace js = jetselect;

int main() {
    const js::Vec3 my_port{0, 0, 5};
    const js::Vec3 station_port{0, 40, 0};
    const double dt = 1.0 / 60.0;

    // Both ships are described in a frame that drifts along with the formation.
    js::BodyState station{.position = {100, 0, 0}, .angular_velocity = {0, 0, 0.01}};
    js::BodyState tug{};
    // Nose towards the station: our +z is its -y.
    const js::Quat facing = js::Quat::from_axis_angle({1, 0, 0}, js::pi / 2);

    js::Autopilot pilot{make_tug()};
    bool lined_up = false;  // go to a point 20 m out first, then in
    std::printf(" time   port to port   speed   to go\n");
    for (int tick = 0; tick <= 60 * 300; ++tick) {
        // Recomputed every tick, because the station is turning.
        const js::Vec3 aim = lined_up ? station_port : station_port + js::Vec3{0, 20, 0};
        const js::Command command{
            .attitude = js::Attitude::orientation({.orientation = station.orientation * facing,
                                                   .angular_velocity = station.angular_velocity}),
            .translation =
                js::Translation::go_to({.target = js::guidance::point_on(station, aim),
                                        .control_point = my_port,
                                        .max_speed = lined_up ? 0.5 : js::infinity}),
        };
        const js::StepResult& result = pilot.step(tug, command, dt);
        const js::Report& report = result.report;

        const js::TargetPoint port = js::guidance::point_on(station, station_port);
        const js::TargetPoint mine = js::guidance::point_on(tug, my_port);
        const bool arrived = report.translation.arrived && report.attitude.arrived;
        if (tick % 1200 == 0 || (lined_up && arrived)) {
            std::printf("%4.0f s %10.2f m %7.2f m/s %5.0f s\n", tick * dt,
                        js::length(port.position - mine.position),
                        js::length(port.velocity - mine.velocity), report.translation.time_to_go);
        }
        if (lined_up && arrived) {
            std::printf("docked\n");
            return 0;
        }
        lined_up = lined_up || arrived;

        move(tug, pilot.ship(), result, dt);
        station.orientation =
            js::Quat::from_rotation_vector(station.angular_velocity * dt) * station.orientation;
    }
    return 1;
}
