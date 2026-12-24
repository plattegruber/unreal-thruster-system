// One physics step of flight: read the body, decide, and push it. Engine-free: `Body` only needs
// the accessors of Chaos's FRigidBodyHandle_Internal, so the tests can put a stand-in here.
#pragma once

#include "JetselectOrder.h"
#include "JetselectUnits.h"

namespace jetselect_unreal {

struct BodyReading {
    jetselect::MassProperties mass{};
    jetselect::BodyState state{};
};

// Chaos gives the position of the body's origin but the velocity of its centre of mass.
template <class Body>
BodyReading read_body(const Body& body) {
    using namespace jetselect;
    BodyReading reading;
    reading.mass.mass = static_cast<double>(body.M());
    reading.mass.center_of_mass = metres(body.CenterOfMass());
    reading.mass.inertia = inertia(body.I(), body.RotationOfMass());
    const Quat orientation = rotation(body.R());
    const Vec3 center = metres(body.X()) + rotate(orientation, reading.mass.center_of_mass);
    reading.state = BodyState::from_center_of_mass(center, metres(body.V()), orientation,
                                                   plain(body.W()), reading.mass);
    return reading;
}

// Pushes at the centre of mass. The sum over all thrusters is the same, to the last few digits,
// as applying each force at its own thruster.
template <class Vector, class Body>
void push_body(Body& body, const jetselect::Quat& orientation, const jetselect::Wrench& net) {
    body.AddForce(unreal_force<Vector>(rotate(orientation, net.force)));
    body.AddTorque(unreal_torque<Vector>(rotate(orientation, net.torque)));
}

// What the physics thread keeps between steps. Large, so it lives in the callback object and
// not on a worker thread's stack.
struct FlightMemory {
    jetselect::Memory memory{};
    jetselect::Ship ship{};
    jetselect::StepResult result{};
    // World velocity when the target went missing. Kept, or the ship would drift with every nudge.
    std::optional<jetselect::Vec3> velocity_when_lost = std::nullopt;

    void forget() {
        memory = jetselect::Memory{};
        velocity_when_lost.reset();
    }
};

// Flies one step and returns the force and torque to apply, body frame.
jetselect::Wrench fly(FlightMemory& flight, const jetselect::Ship& ship, const BodyReading& self,
                      const FlightOrder& order, const Targets& targets, const Frame& frame,
                      double dt);

}  // namespace jetselect_unreal
