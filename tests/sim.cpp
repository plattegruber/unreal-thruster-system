#include "sim.h"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <deque>

namespace sim {

using namespace jetselect;

// ---- Rigid body -------------------------------------------------------------------

namespace {

Mat3 rotation_matrix(const Quat& q) {
    const double s = 2 / (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return {{1 - s * (q.y * q.y + q.z * q.z), s * (q.x * q.y - q.w * q.z),
             s * (q.x * q.z + q.w * q.y), s * (q.x * q.y + q.w * q.z),
             1 - s * (q.x * q.x + q.z * q.z), s * (q.y * q.z - q.w * q.x),
             s * (q.x * q.z - q.w * q.y), s * (q.y * q.z + q.w * q.x),
             1 - s * (q.x * q.x + q.y * q.y)}};
}

Mat3 transposed(const Mat3& a) {
    return {{a.m[0], a.m[3], a.m[6], a.m[1], a.m[4], a.m[7], a.m[2], a.m[5], a.m[8]}};
}

Mat3 inverse(const Mat3& a) {
    const Vec3 r0{a.m[0], a.m[1], a.m[2]}, r1{a.m[3], a.m[4], a.m[5]}, r2{a.m[6], a.m[7], a.m[8]};
    const Vec3 c0 = cross(r1, r2), c1 = cross(r2, r0), c2 = cross(r0, r1);
    const double k = 1 / dot(r0, c0);
    return {{c0.x * k, c1.x * k, c2.x * k, c0.y * k, c1.y * k, c2.y * k, c0.z * k, c1.z * k,
             c2.z * k}};
}

Quat unit(const Quat& q) {
    const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return {q.w / n, q.x / n, q.y / n, q.z / n};
}

// Integrated state: like Body, but the angular velocity `w` is in the body frame.
struct Motion {
    Vec3 x, v, w;
    Quat q;
};

Motion plus(const Motion& a, const Motion& rate, double h) {
    return {a.x + h * rate.x, a.v + h * rate.v, a.w + h * rate.w,
            {a.q.w + h * rate.q.w, a.q.x + h * rate.q.x, a.q.y + h * rate.q.y,
             a.q.z + h * rate.q.z}};
}

Motion rate_of(const Motion& s, const MassProperties& mass, const Mat3& inverse_inertia,
               const Loads& loads) {
    Motion d;
    d.x = s.v;
    d.v = rotation_matrix(s.q) * loads.force * (1 / mass.mass) + loads.acceleration;
    d.w = inverse_inertia * (loads.torque - cross(s.w, mass.inertia * s.w));
    const Vec3 u{s.q.x, s.q.y, s.q.z};
    const Vec3 du = 0.5 * (s.q.w * s.w + cross(u, s.w));
    d.q = {-0.5 * dot(u, s.w), du.x, du.y, du.z};
    return d;
}

double to_float(double value) { return static_cast<double>(static_cast<float>(value)); }
Vec3 to_float(Vec3 v) { return {to_float(v.x), to_float(v.y), to_float(v.z)}; }

}  // namespace

void advance(Body& body, const MassProperties& mass, const Loads& loads, double dt,
             int substeps) {
    const Mat3 inverse_inertia = inverse(mass.inertia);
    Motion s{body.position, body.velocity,
             transposed(rotation_matrix(body.orientation)) * body.angular_velocity,
             unit(body.orientation)};
    if (substeps <= 0) {
        const double speed = length(s.w) + length(inverse_inertia * loads.torque) * dt;
        substeps = static_cast<int>(std::clamp(std::ceil(speed * dt / 0.02), 1.0, 1e5));
    }
    const double h = dt / substeps;
    for (int i = 0; i < substeps; ++i) {
        const Motion k1 = rate_of(s, mass, inverse_inertia, loads);
        const Motion k2 = rate_of(plus(s, k1, h / 2), mass, inverse_inertia, loads);
        const Motion k3 = rate_of(plus(s, k2, h / 2), mass, inverse_inertia, loads);
        const Motion k4 = rate_of(plus(s, k3, h), mass, inverse_inertia, loads);
        s = plus(plus(plus(plus(s, k1, h / 6), k2, h / 3), k3, h / 3), k4, h / 6);
        s.q = unit(s.q);
    }
    body = {s.x, s.q, s.v, rotation_matrix(s.q) * s.w};
}

BodyState to_state(const Body& body, Vec3 center_of_mass) {
    const Vec3 r = rotation_matrix(body.orientation) * center_of_mass;
    return {body.position - r, body.orientation, body.velocity - cross(body.angular_velocity, r),
            body.angular_velocity};
}

Body from_state(const BodyState& state, Vec3 center_of_mass) {
    const Vec3 r = rotation_matrix(state.orientation) * center_of_mass;
    return {state.position + r, state.orientation,
            state.velocity + cross(state.angular_velocity, r), state.angular_velocity};
}

namespace {

Wrench sum_about(const Ship& ship, const StepResult& result, Vec3 center) {
    Wrench total;
    for (std::size_t i = 0; i < result.thrusters.size() && i < ship.thrusters.size(); ++i) {
        const Vec3 force = result.thrusters[i].force;
        total.force = total.force + force;
        total.torque = total.torque + cross(ship.thrusters[i].position - center, force);
    }
    return total;
}

}  // namespace

Wrench sum_of_forces(const Ship& ship, const StepResult& result) {
    return sum_about(ship, result, ship.body.center_of_mass);
}

Vec3 angular_momentum(const Body& body, const MassProperties& mass) {
    const Mat3 r = rotation_matrix(body.orientation);
    return r * (mass.inertia * (transposed(r) * body.angular_velocity));
}

double kinetic_energy(const Body& body, const MassProperties& mass) {
    return 0.5 * mass.mass * dot(body.velocity, body.velocity) +
           0.5 * dot(body.angular_velocity, angular_momentum(body, mass));
}

Body stored_as_float(const Body& body) {
    const Quat& q = body.orientation;
    return {body.position,
            {to_float(q.w), to_float(q.x), to_float(q.y), to_float(q.z)},
            to_float(body.velocity * 100) * 0.01,
            to_float(body.angular_velocity)};
}

Mat3 stored_as_float(const Mat3& inertia) {
    Mat3 rounded;
    for (std::size_t i = 0; i < 9; ++i) rounded.m[i] = to_float(inertia.m[i]);
    return rounded;
}

BodyState Target::at(double time) const {
    Body body = from_state(start, center_of_mass);
    body.position = body.position + time * body.velocity + 0.5 * time * time * acceleration;
    body.velocity = body.velocity + time * acceleration;
    body.orientation =
        unit(Quat::from_rotation_vector(time * body.angular_velocity) * body.orientation);
    return to_state(body, center_of_mass);
}

// ---- Rules ------------------------------------------------------------------------

namespace {

constexpr double relative_tolerance = 1e-9;
constexpr double angle_tolerance = 1e-6;  // rad; directions may have been through floats

double angle_between(Vec3 a, Vec3 b) { return std::atan2(length(cross(a, b)), dot(a, b)); }

bool finite_output(const ThrusterOutput& o) {
    return is_finite(o.force) && is_finite(o.thrust) && is_finite(o.throttle) &&
           is_finite(o.direction) && is_finite(o.gimbal) && is_finite(o.mass_flow);
}

struct Rules {
    std::vector<std::string> broken;

    void require(bool ok, const std::string& rule) {
        if (!ok) broken.push_back(rule);
    }
};

void check_thrust(const Thruster& t, const ThrusterOutput& o, const std::string& name,
                  Rules& rules) {
    const double tolerance = relative_tolerance * t.max_thrust;
    rules.require(o.thrust >= 0 && o.thrust <= t.max_thrust, name + "thrust outside [0, max]");
    rules.require(length(o.force) <= t.max_thrust * (1 + relative_tolerance),
                  name + "force above max_thrust");
    rules.require(length(o.force - o.thrust * o.direction) <= tolerance,
                  name + "force is not thrust along direction");
    rules.require(std::abs(o.throttle * t.max_thrust - o.thrust) <= tolerance && o.throttle >= 0 &&
                      o.throttle <= 1,
                  name + "throttle does not match thrust");
    const double flow = t.exhaust_velocity > 0 ? o.thrust / t.exhaust_velocity : 0;
    rules.require(std::abs(o.mass_flow - flow) <= relative_tolerance * flow,
                  name + "mass flow does not match thrust");

    if (t.availability == Availability::Disabled) {
        rules.require(o.thrust <= 0, name + "disabled but firing");
    } else if (t.availability == Availability::StuckOn) {
        rules.require(o.thrust >= t.max_thrust - tolerance, name + "stuck on but not at maximum");
    } else if (t.max_throttle_rate < infinity) {
        // On its way up or down it may pass through thrusts it cannot sustain.
    } else if (t.throttling == Throttling::OnOff) {
        rules.require(o.thrust <= 0 || o.thrust >= t.max_thrust - tolerance,
                      name + "on/off thruster at part throttle");
    } else {
        rules.require(o.thrust <= 0 || o.thrust >= t.min_thrust - tolerance,
                      name + "firing below min_thrust");
    }
}

void check_direction(const Thruster& t, const ThrusterOutput& o, const std::string& name,
                     Rules& rules) {
    rules.require(std::abs(length(o.direction) - 1) <= 2e-5, name + "direction is not unit");
    const Mat3 turn = rotation_matrix(Quat::from_rotation_vector(o.gimbal));
    rules.require(angle_between(turn * t.direction, o.direction) <= angle_tolerance,
                  name + "gimbal angle does not match direction");

    const double deflection = angle_between(t.direction, o.direction);
    const Gimbal& g = t.gimbal;
    if (g.kind == GimbalKind::Fixed) {
        rules.require(deflection <= angle_tolerance, name + "fixed thruster has swivelled");
    } else if (g.kind == GimbalKind::Cone) {
        rules.require(deflection <= g.max_angle + angle_tolerance, name + "outside gimbal cone");
    } else {
        const Vec3 axis = normalized(g.axis);
        const double angle = dot(o.gimbal, axis);
        rules.require(length(o.gimbal - angle * axis) <= angle_tolerance,
                      name + "gimbal turned off its hinge axis");
        rules.require(angle >= g.min_angle - angle_tolerance &&
                          angle <= g.max_angle + angle_tolerance,
                      name + "outside hinge range");
    }
}

// Host edits may cut a thruster off or lower its cap; those changes are not rate limited.
void check_rates(const Thruster& t, const ThrusterOutput& o, const ThrusterOutput* previous,
                 bool was_disabled, double dt, const std::string& name, Rules& rules) {
    const double before = previous ? previous->thrust : 0;
    if (t.max_throttle_rate < infinity && t.availability == Availability::Nominal &&
        t.throttling == Throttling::Continuous) {
        const double change = t.max_throttle_rate * dt * t.max_thrust;
        const double tolerance = relative_tolerance * t.max_thrust;
        // Lighting up may jump to min_thrust, and shutting down may drop from there.
        const double highest = std::max(before + change, t.min_thrust);
        const double lowest =
            before - change <= t.min_thrust ? 0 : std::min(before - change, t.max_thrust);
        rules.require(o.thrust <= highest + tolerance && o.thrust >= lowest - tolerance,
                      name + "throttle changed too fast");
    }

    const Gimbal& g = t.gimbal;
    if (g.kind == GimbalKind::Fixed || t.availability == Availability::Disabled || was_disabled) {
        return;
    }
    const double allowed = g.max_rate * dt + angle_tolerance;
    double turned = 0;
    if (g.kind == GimbalKind::Hinge) {
        turned = length(o.gimbal - (previous ? previous->gimbal : Vec3{}));
    } else {
        turned = angle_between(previous ? previous->direction : t.direction, o.direction);
    }
    rules.require(turned <= allowed, name + "gimbal turned too fast");
}

void check_report(const Ship& ship, const StepResult& result, Rules& rules) {
    const Report& r = result.report;
    const auto is_share = [](double f) { return f >= 0 && f <= 1; };
    rules.require(is_share(r.torque_fraction) && is_share(r.force_fraction),
                  "delivered fraction outside [0, 1]");
    rules.require(r.solver_iterations >= 0, "negative iteration count");
    for (const GoalProgress* p : {&r.attitude, &r.translation}) {
        rules.require(is_finite(p->error) && p->error >= 0 && is_finite(p->rate_error) &&
                          p->rate_error >= 0 && p->time_to_go >= 0,
                      "goal progress is negative or not a number");
    }

    const Wrench sum = sum_of_forces(ship, result);
    double forces = 0, torques = 0, flow = 0;
    for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
        const double force = length(result.thrusters[i].force);
        const double arm = length(ship.thrusters[i].position) + length(ship.body.center_of_mass);
        forces += force;
        torques += force * arm;
        flow += result.thrusters[i].mass_flow;
    }
    rules.require(length(sum.force - r.achieved.force) <= relative_tolerance * forces,
                  "achieved force is not the sum of the thruster forces");
    rules.require(length(sum.torque - r.achieved.torque) <= relative_tolerance * torques,
                  "achieved torque is not the sum of the thruster torques");
    rules.require(std::abs(flow - r.propellant_flow) <= relative_tolerance * flow,
                  "propellant flow is not the sum over thrusters");
}

}  // namespace

std::vector<std::string> broken_rules(const Ship& ship, const StepResult& result, double dt,
                                      const StepResult* previous, const Ship* previous_ship) {
    Rules rules;
    if (result.thrusters.size() != ship.thrusters.size()) {
        rules.require(false, "one output per thruster is missing");
        return rules.broken;
    }
    const Report& report = result.report;
    bool finite = is_finite(report.requested) && is_finite(report.achieved) &&
                  is_finite(report.propellant_flow) && is_finite(result.memory.turn_axis);
    for (const ThrusterOutput& o : result.thrusters) finite = finite && finite_output(o);
    for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
        finite = finite && is_finite(result.memory.thrust[i]) &&
                 is_finite(result.memory.gimbal[i]) && is_finite(result.memory.pulse_remainder[i]);
    }
    if (!finite) {
        rules.require(false, "output is not finite");
        return rules.broken;
    }
    if (report.status == Status::InvalidInput || report.status == Status::NotImplemented) {
        for (const ThrusterOutput& o : result.thrusters) {
            rules.require(o.force == Vec3{} && o.thrust <= 0, "firing without a valid request");
        }
        return rules.broken;
    }

    // After the list changes length there is nothing to compare with.
    if (previous && previous->thrusters.size() != ship.thrusters.size()) previous = nullptr;
    // A refused tick shows every thruster off, which says nothing about where gimbals are.
    const bool compare = !previous || (previous->report.status != Status::InvalidInput &&
                                       previous->report.status != Status::NotImplemented);
    for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
        const std::string name = "thruster " + std::to_string(i) + ": ";
        const Thruster& t = ship.thrusters[i];
        const ThrusterOutput& o = result.thrusters[i];
        check_thrust(t, o, name, rules);
        check_direction(t, o, name, rules);
        const bool was_disabled =
            previous && previous_ship && i < previous_ship->thrusters.size() &&
            previous_ship->thrusters[i].availability == Availability::Disabled;
        if (compare) {
            check_rates(t, o, previous ? &previous->thrusters[i] : nullptr, was_disabled, dt, name,
                        rules);
        }
    }
    check_report(ship, result, rules);
    return rules.broken;
}

// ---- Closed loop ------------------------------------------------------------------

namespace {

struct GoalError {
    bool active = false;
    bool rate_only = false;
    Vec3 error{}, rate_error{};
    double tolerance = 0, rate_tolerance = infinity;
};

GoalError attitude_error(const Body& body, const Attitude& goal, double rate_tolerance) {
    GoalError e;
    e.active = goal.mode != AttitudeMode::Free && goal.mode != AttitudeMode::Torque;
    if (!e.active) return e;
    e.tolerance = goal.tolerance;
    e.rate_error = goal.target_rate - body.angular_velocity;
    if (goal.mode == AttitudeMode::Orientation) {
        Quat q = unit(goal.target_orientation) * conjugate(unit(body.orientation));
        if (q.w < 0) q = {-q.w, -q.x, -q.y, -q.z};
        const Vec3 v{q.x, q.y, q.z};
        e.error = normalized(v) * (2 * std::atan2(length(v), q.w));
    } else if (goal.mode == AttitudeMode::Point) {
        const Vec3 axis = normalized(rotation_matrix(body.orientation) * goal.body_axis);
        const Vec3 toward = normalized(goal.toward);
        Vec3 turn = normalized(cross(axis, toward));
        if (turn == Vec3{}) {  // dead ahead or dead behind: any sideways axis will do
            turn = normalized(cross(axis, std::abs(axis.x) < 0.7 ? Vec3{1, 0, 0} : Vec3{0, 1, 0}));
        }
        e.error = turn * angle_between(axis, toward);
        e.rate_error = e.rate_error - dot(e.rate_error, axis) * axis;  // roll is free
    } else {
        e.rate_only = true;
        e.rate_tolerance = rate_tolerance;
    }
    return e;
}

GoalError translation_error(const Body& body, Vec3 center_of_mass, Vec3 known_center,
                            const Translation& goal) {
    GoalError e;
    e.active = goal.mode != TranslationMode::Free && goal.mode != TranslationMode::Force;
    if (!e.active) return e;
    const Vec3 r = rotation_matrix(body.orientation) *
                   (goal.control_point.value_or(known_center) - center_of_mass);
    e.rate_error = goal.target.velocity - (body.velocity + cross(body.angular_velocity, r));
    e.rate_tolerance = goal.velocity_tolerance;
    e.tolerance = goal.position_tolerance;
    e.rate_only = goal.mode != TranslationMode::GoTo;
    if (!e.rate_only) e.error = goal.target.position - (body.position + r);
    return e;
}

// Turns a series of errors into a Track.
struct Tracker {
    Track track{};
    bool started = false;
    bool has_direction = false;
    Vec3 direction{};

    void add(const GoalError& e, double time, double ambiguous_above) {
        if (!e.active) {
            track.settled_at = infinity;
            return;
        }
        const double error = length(e.error), rate = length(e.rate_error);
        if (!started) {
            track.initial_error = error;
            track.initial_rate_error = rate;
            started = true;
        }
        track.final_error = error;
        track.final_rate_error = rate;
        track.peak_error = std::max(track.peak_error, error);
        track.peak_rate_error = std::max(track.peak_rate_error, rate);

        const bool inside = (e.rate_only || error <= e.tolerance) && rate <= e.rate_tolerance;
        if (!inside) {
            track.settled_at = infinity;
        } else if (track.settled_at == infinity) {
            track.settled_at = time;
        }

        const Vec3 main = e.rate_only ? e.rate_error : e.error;
        const double size = length(main);
        // Half a turn away, both ways round are right. Wait until the ship has picked one.
        if (!has_direction && (e.rate_only || size < ambiguous_above)) {
            has_direction = true;
            const double small = e.rate_only ? e.rate_tolerance : e.tolerance;
            if (size > small) direction = normalized(main);
        }
        if (direction == Vec3{}) return;
        const double along = dot(main, direction);
        track.overshoot = std::max(track.overshoot, -along);
        track.sideways = std::max(track.sideways, length(main - along * direction));
    }
};

void burn(MassProperties& body, double propellant) {
    const double left = (body.mass - propellant) / body.mass;
    body.mass *= left;
    for (double& entry : body.inertia.m) entry *= left;
}

}  // namespace

Run run(const Ship& ship, const BodyState& initial, const CommandFunction& command, double dt,
        double duration, const Options& options) {
    constexpr std::size_t most_messages = 10;
    const int ticks = static_cast<int>(std::lround(duration / dt));

    Run out;
    out.ship = ship;
    MassProperties real = options.true_body.value_or(ship.body);
    out.body = from_state(initial, real.center_of_mass);
    if (options.float_storage) out.body = stored_as_float(out.body);

    Tracker attitude, translation;
    std::deque<BodyState> history;
    Ship previous_ship;
    out.samples.reserve(static_cast<std::size_t>(ticks) + 1);

    for (int i = 0; i <= ticks; ++i) {
        const double time = i * dt;
        if (i < ticks && options.edit_ship) options.edit_ship(time, out.ship);
        if (options.float_storage) {
            out.ship.body.inertia = stored_as_float(out.ship.body.inertia);
            real.inertia = stored_as_float(real.inertia);
        }
        if (!options.true_body) {
            if (!(real.center_of_mass == out.ship.body.center_of_mass)) {
                out.body = from_state(to_state(out.body, real.center_of_mass),
                                      out.ship.body.center_of_mass);
            }
            real = out.ship.body;
        }

        Sample sample;
        sample.time = time;
        sample.state = to_state(out.body, real.center_of_mass);
        history.push_back(sample.state);
        if (history.size() > static_cast<std::size_t>(options.lag_ticks) + 1) history.pop_front();
        const BodyState seen = history.front();

        const Command wanted = command(time, seen, out.last);
        const GoalError turn = attitude_error(out.body, wanted.attitude, options.rate_tolerance);
        const GoalError move = translation_error(out.body, real.center_of_mass,
                                                 out.ship.body.center_of_mass, wanted.translation);
        attitude.add(turn, time, 3.1);
        translation.add(move, time, infinity);
        sample.attitude_error = turn.error;
        sample.rate_error = turn.rate_error;
        sample.position_error = move.error;
        sample.velocity_error = move.rate_error;
        out.peak_angular_speed =
            std::max(out.peak_angular_speed, length(out.body.angular_velocity));
        if (i == ticks) {
            sample.report = out.last.report;
            out.samples.push_back(sample);
            break;
        }

        const StepResult result = options.step(out.ship, seen, wanted, out.last.memory, dt);
        for (const std::string& rule :
             broken_rules(out.ship, result, dt, i > 0 ? &out.last : nullptr, &previous_ship)) {
            if (out.broken_rules.size() == most_messages) break;
            out.broken_rules.push_back("t = " + std::to_string(time) + " s: " + rule);
        }

        double propellant = 0;
        for (std::size_t k = 0; k < result.thrusters.size() && k < out.ship.thrusters.size();
             ++k) {
            const double thrust = length(result.thrusters[k].force);
            const double exhaust_velocity = out.ship.thrusters[k].exhaust_velocity;
            sample.total_thrust += thrust;
            if (exhaust_velocity > 0) propellant += thrust / exhaust_velocity * dt;
        }
        out.impulse += sample.total_thrust * dt;
        out.propellant += propellant;
        out.peak_iterations = std::max(out.peak_iterations, result.report.solver_iterations);
        if (result.report.attitude.arrived && attitude.track.reported_arrival_at == infinity) {
            attitude.track.reported_arrival_at = time;
        }
        if (result.report.translation.arrived &&
            translation.track.reported_arrival_at == infinity) {
            translation.track.reported_arrival_at = time;
        }
        sample.report = result.report;
        out.samples.push_back(sample);

        const Wrench wrench = sum_about(out.ship, result, real.center_of_mass);
        advance(out.body, real,
                {wrench.force, wrench.torque + options.disturbance_torque, options.acceleration},
                dt, options.substeps);
        if (options.float_storage) out.body = stored_as_float(out.body);
        previous_ship = out.ship;
        if (options.burn_propellant) {
            burn(out.ship.body, propellant);
            burn(real, propellant);
        }
        out.last = result;
    }
    out.attitude = attitude.track;
    out.translation = translation.track;

    std::string messages;
    for (const std::string& rule : out.broken_rules) messages += rule + "\n";
    INFO(messages);
    CHECK(out.broken_rules.empty());
    return out;
}

}  // namespace sim
