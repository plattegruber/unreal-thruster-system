#include "JetselectFlight.h"

namespace jetselect_unreal {

jetselect::Wrench fly(FlightMemory& flight, const jetselect::Ship& ship, const BodyReading& self,
                      const FlightOrder& order, const Targets& targets, const Frame& frame,
                      double dt) {
    flight.ship = ship;
    flight.ship.body = self.mass;
    flight.result =
        jetselect::step(flight.ship, relative_to(frame, self.state),
                        make_command(order, self.state, targets, frame), flight.memory, dt);
    flight.memory = flight.result.memory;
    return net_wrench(flight.ship, flight.result);
}

}  // namespace jetselect_unreal
