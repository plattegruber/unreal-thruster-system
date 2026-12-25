#include "JetselectFlight.h"

#include <cmath>
#include <limits>

namespace jetselect_unreal {
namespace {

using namespace jetselect;

// True if `read` is what single precision leaves of `expected`. The mass and inertia are rounded
// as well, so allow for a little of the change.
bool is_rounded(double read, double expected, double change) {
    const float stored = std::abs(static_cast<float>(read));
    const double last_digit = static_cast<double>(
        std::nextafter(stored, std::numeric_limits<float>::infinity()) - stored);
    return std::abs(read - expected) <= 0.75 * last_digit + 3e-7 * change;
}
bool is_rounded(Vec3 read, Vec3 expected, double change) {
    return is_rounded(read.x, expected.x, change) && is_rounded(read.y, expected.y, change) &&
           is_rounded(read.z, expected.z, change);
}

// rad. Twice what rounding all four numbers of a rotation can do, for both ends of a step.
constexpr double rounded_turn = 5e-7;

// x such that a * x = b.
Vec3 solve_inertia(const Mat3& a, Vec3 b) {
    const Vec3 x{a(0, 0), a(1, 0), a(2, 0)}, y{a(0, 1), a(1, 1), a(2, 1)},
        z{a(0, 2), a(1, 2), a(2, 2)};
    const double volume = dot(x, cross(y, z));
    return Vec3{dot(cross(y, z), b), dot(cross(z, x), b), dot(cross(x, y), b)} * (1 / volume);
}

}  // namespace

Motion motion_of(const BodyReading& reading) {
    const Vec3 center = reading.mass.center_of_mass;
    return {.velocity = guidance::point_on(reading.state, center, center).velocity,
            .spin = reading.state.angular_velocity,
            .orientation = reading.state.orientation};
}

BodyReading with_motion(const BodyReading& reading, const Motion& motion) {
    const Vec3 center = reading.mass.center_of_mass;
    BodyReading other = reading;
    other.state = BodyState::from_center_of_mass(
        reading.state.position + rotate(reading.state.orientation, center), motion.velocity,
        motion.orientation, motion.spin, reading.mass);
    return other;
}

Expectation after_step(const Motion& now, const MassProperties& mass, const Wrench& net,
                       Vec3 external_acceleration, double dt) {
    const Quat& q = now.orientation;
    const Vec3 spin = rotate(conjugate(q), now.spin);
    const Vec3 free_torque = net.torque - cross(spin, mass.inertia * spin);
    const Vec3 gain = (rotate(q, net.force) * (1 / mass.mass) + external_acceleration) * dt;
    const Vec3 turn = rotate(q, solve_inertia(mass.inertia, free_torque)) * dt;
    Expectation next{.velocity_change = length(gain), .spin_change = length(turn)};
    next.motion.velocity = now.velocity + gain;
    next.motion.spin = now.spin + turn;
    next.motion.orientation = unit(Quat::from_rotation_vector(next.motion.spin * dt) * q);
    return next;
}

Motion recall(const Expectation& expected, const Motion& read) {
    Motion real = read;
    const Motion& e = expected.motion;
    // The rounding is done in centimetres.
    if (is_rounded(read.velocity * cm_per_m, e.velocity * cm_per_m,
                   expected.velocity_change * cm_per_m)) {
        real.velocity = e.velocity;
    }
    if (is_rounded(read.spin, e.spin, expected.spin_change)) real.spin = e.spin;
    const Vec3 off = rotation_vector(read.orientation * conjugate(e.orientation));
    if (length(off) <= rounded_turn) real.orientation = e.orientation;
    return real;
}

Wrench make_up_for(const Motion& read, const Motion& real, const MassProperties& mass, double dt) {
    const Quat to_body = conjugate(real.orientation);
    return {.force = rotate(to_body, real.velocity - read.velocity) * (mass.mass / dt),
            .torque = mass.inertia * rotate(to_body, real.spin - read.spin) * (1 / dt)};
}

Vec3 SpinWatch::see(const void* body, const Quat& orientation, Vec3 spin, double dt) {
    constexpr double averaging = 2.0;  // s
    if (body != body_) {
        *this = SpinWatch{};
        body_ = body;
    } else {
        // The spin after the last step is the one that made the turn during it.
        const Vec3 turn = rotation_vector(orientation * conjugate(last_));
        const Vec3 off = turn - spin * last_dt_;
        if (length(off) <= rounded_turn + 1e-3 * length(turn)) {
            const double share = std::fmax(last_dt_ / averaging, 1.0 / ++steps_);
            error_ = error_ + (off * (1 / last_dt_) - error_) * (share < 1 ? share : 1);
        } else {
            // Something else turned it.
            error_ = {};
            steps_ = 0;
        }
    }
    last_ = orientation;
    last_dt_ = dt;
    return spin + error_;
}

jetselect::Wrench fly(FlightMemory& flight, const jetselect::Ship& ship, const BodyReading& self,
                      const FlightOrder& order, const Targets& targets, const Frame& frame,
                      double dt) {
    flight.ship = ship;
    flight.ship.body = self.mass;

    const jetselect::Vec3 velocity = motion_of(self).velocity;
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

jetselect::StoppingEstimate stopping_estimate(const jetselect::Ship& ship, const BodyReading& self,
                                              const FlightOrder& order, const Targets& targets,
                                              const Frame& frame) {
    jetselect::Ship now = ship;
    now.body = self.mass;
    // The order to stop will replace the one for the travel. A ship flown by hand may turn for it.
    FlightOrder stop = order;
    stop.translation = TranslationOrder::GoToPlace;
    const jetselect::Command command = make_command(stop, self.state, targets, frame, {});
    return jetselect::estimate_stop(now, relative_to(frame, self.state), command.attitude);
}

}  // namespace jetselect_unreal
