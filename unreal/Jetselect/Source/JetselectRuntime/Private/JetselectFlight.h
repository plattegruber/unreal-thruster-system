// One physics step of flight: read the body, decide, and push it. Engine-free: `Body` only needs
// the accessors of Chaos's FRigidBodyHandle_Internal, so the tests can put a stand-in here.
#pragma once

#include <optional>

#include "JetselectOrder.h"
#include "JetselectUnits.h"

namespace jetselect_unreal {

struct BodyReading {
    jetselect::MassProperties mass{};
    jetselect::BodyState state{};
};

// m, from the body's origin to its centre of mass, in the world. Chaos turns it by the rotation as
// stored, which single precision leaves a little off unit length. With the origin kilometres away,
// taking out that error would move the ship at every step.
template <class Body>
jetselect::Vec3 arm_of_center(const Body& body) {
    const auto q = body.R();
    return rotate(jetselect::Quat{static_cast<double>(q.W), static_cast<double>(q.X),
                                  static_cast<double>(q.Y), static_cast<double>(q.Z)},
                  metres(body.CenterOfMass()));
}

// Chaos gives the position of the body's origin but the velocity of its centre of mass.
template <class Body>
BodyReading read_body(const Body& body) {
    using namespace jetselect;
    BodyReading reading;
    reading.mass.mass = static_cast<double>(body.M());
    reading.mass.center_of_mass = metres(body.CenterOfMass());
    reading.mass.inertia = inertia(body.I(), body.RotationOfMass());
    const Quat orientation = rotation(body.R());
    reading.state = BodyState::from_center_of_mass(metres(body.X()) + arm_of_center(body),
                                                   metres(body.V()), orientation, plain(body.W()),
                                                   reading.mass);
    return reading;
}

// What accelerates the ship besides its thrusters in this step, m/s^2. The forces that the game
// has put on the body are there to read. Gravity of Unreal's own is not, so for that take the word
// of the order.
template <class Body>
jetselect::Vec3 outside_push(const Body& body, const FlightOrder& order) {
    const jetselect::Vec3 pushed = metres(body.Acceleration());
    return pushed == jetselect::Vec3{} ? order.external_acceleration : pushed;
}

// The part of that which the order does not mention pulls on what the ship flies to as well, m/s
// in this step. Something that the game moves is seen at the speed it has during the step, all of
// this included, but the ship's speed is read before it. Without this the ship would chase the
// difference.
template <class Body>
jetselect::Vec3 shared_fall(const Body& body, const FlightOrder& order, double dt) {
    return (outside_push(body, order) - order.external_acceleration) * dt;
}

// Pushes at the centre of mass. The sum over all thrusters is the same, to the last few digits,
// as applying each force at its own thruster.
template <class Vector, class Body>
void push_body(Body& body, const jetselect::Quat& orientation, const jetselect::Wrench& net) {
    body.AddForce(unreal_force<Vector>(rotate(orientation, net.force)));
    body.AddTorque(unreal_torque<Vector>(rotate(orientation, net.torque)));
}

// Chaos works in double precision within a step, but keeps velocity, spin and rotation in single
// precision from one step to the next. What is rounded off is more than a big ship adds in a
// step: at 60 steps a second and 1 km/s, any push below 2 mm/s^2 is lost, and turns slower than
// about a degree in an hour do not happen at all. So remember the motion in full, and give back at
// every step what the last one lost.
struct Motion {
    jetselect::Vec3 velocity{};  // of the centre of mass, m/s
    jetselect::Vec3 spin{};      // rad/s
    jetselect::Quat orientation{};
};

Motion motion_of(const BodyReading& reading);
// The same body with its centre of mass where it was, but moving like this.
BodyReading with_motion(const BodyReading& reading, const Motion& motion);

// The motion after a step of Chaos, and by how much it changed.
struct Expectation {
    Motion motion{};
    double velocity_change = 0;
    double spin_change = 0;
};
Expectation after_step(const Motion& now, const jetselect::MassProperties& mass,
                       const jetselect::Wrench& net, jetselect::Vec3 external_acceleration,
                       double dt);

// What was expected, where `read` is that to within rounding. Otherwise something else moved the
// body, and `read` it is.
Motion recall(const Expectation& expected, const Motion& read);

// The wrench, in the body frame, that turns the one motion into the other within a step.
jetselect::Wrench make_up_for(const Motion& read, const Motion& real,
                              const jetselect::MassProperties& mass, double dt);

// Another body's real spin. With one so slow that the rotation, in single precision, stands still
// or creeps, Chaos goes on reporting a spin. Far from the centre of mass that makes a lot of
// speed that is not there. So compare with how it has really turned.
class SpinWatch {
public:
    // Call at every step, before it is simulated, with what is read from the body.
    jetselect::Vec3 see(const void* body, const jetselect::Quat& orientation, jetselect::Vec3 spin,
                        double dt);

private:
    const void* body_ = nullptr;
    jetselect::Quat last_{};
    double last_dt_ = 0;
    jetselect::Vec3 error_{};  // of the reported spin, averaged
    int steps_ = 0;
};

// What the physics thread keeps between steps. Large, so it lives in the callback object and
// not on a worker thread's stack.
struct FlightMemory {
    std::optional<Expectation> expected = std::nullopt;
    jetselect::Memory memory{};
    jetselect::Ship ship{};
    jetselect::StepResult result{};
    // World velocity when the target went missing. Kept, or the ship would drift with every nudge.
    std::optional<jetselect::Vec3> velocity_when_lost = std::nullopt;

    void forget() {
        memory = jetselect::Memory{};
        velocity_when_lost.reset();
        expected.reset();
    }
};

// Flies one step and returns the force and torque to apply, body frame.
jetselect::Wrench fly(FlightMemory& flight, const jetselect::Ship& ship, const BodyReading& self,
                      const FlightOrder& order, const Targets& targets, const Frame& frame,
                      double dt);

// How far the ship would travel, seen from the frame, if it were told now to stop there. It would
// have the attitude that it has been ordered to have.
jetselect::StoppingEstimate stopping_estimate(const jetselect::Ship& ship, const BodyReading& self,
                                              const FlightOrder& order, const Targets& targets,
                                              const Frame& frame);

// The same as fly(), from reading the body to pushing it. Without `apply` it only works out the push.
template <class Vector, class Quaternion, class Body>
void fly_body(FlightMemory& flight, Body& body, const jetselect::Ship& ship,
              const FlightOrder& order, const Targets& targets, const Frame& frame, double dt,
              bool apply) {
    using namespace jetselect;
    const BodyReading reading = read_body(body);
    const Motion read = motion_of(reading);
    const Vec3 outside = outside_push(body, order);
    const Motion now = apply && flight.expected ? recall(*flight.expected, read) : read;
    const Wrench net =
        fly(flight, ship, with_motion(reading, now), order, targets, frame, dt);
    flight.expected.reset();
    if (!apply) return;

    if (now.orientation != read.orientation) {
        // A last digit of a turn. The body turns about its origin, so move that too.
        const Vec3 center = metres(body.X()) + arm_of_center(body);
        body.SetR(unreal_rotation<Quaternion>(now.orientation));
        body.SetX(centimetres<Vector>(center - arm_of_center(body)));
    }
    const Wrench lost = make_up_for(read, now, reading.mass, dt);
    // Also keeps the body awake, which is why it happens even when the push is zero.
    push_body<Vector>(body, now.orientation,
                      {.force = net.force + lost.force, .torque = net.torque + lost.torque});
    flight.expected = after_step(now, reading.mass, net, outside, dt);
}

}  // namespace jetselect_unreal
