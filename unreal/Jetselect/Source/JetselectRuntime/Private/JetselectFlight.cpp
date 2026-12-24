#include "JetselectFlight.h"

namespace jetselect_unreal {

jetselect::Wrench fly(FlightMemory& flight, const jetselect::Ship& ship, const BodyReading& self,
                      const FlightOrder& order, const Targets& targets, const Frame& frame,
                      double dt) {
    flight.ship = ship;
    flight.ship.body = self.mass;

    const jetselect::Vec3 center = self.mass.center_of_mass;
    const jetselect::Vec3 velocity =
        jetselect::guidance::point_on(self.state, center, center).velocity;
    if (!follows_target(order.translation) || targets.translation) {
        flight.velocity_when_lost.reset();
    } else if (!flight.velocity_when_lost) {
        flight.velocity_when_lost = velocity;
    }
    const jetselect::Command command = make_command(order, self.state, targets, frame,
                                                    flight.velocity_when_lost.value_or(velocity));
    flight.result = jetselect::step(flight.ship, relative_to(frame, self.state), command,
                                    flight.memory, dt);
    flight.memory = flight.result.memory;
    return net_wrench(flight.ship, flight.result);
}

}  // namespace jetselect_unreal
