// Tests of the reference simulator itself, against results known on paper. The library's
// controller is not involved, except where a test says so.
#include <array>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include <limits>

#include "sim.h"

using namespace jetselect;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

void check_close(Vec3 a, Vec3 b, double tolerance) {
    CAPTURE(a.x, a.y, a.z, b.x, b.y, b.z);
    CHECK(length(a - b) <= tolerance);
}

const MassProperties lopsided{.mass = 1000,
                              .center_of_mass = {0.5, -0.25, 1},
                              .inertia = Mat3::symmetric(900, 1500, 2000, -120, 80, 150)};

// Thrusters 0 and 1 push along x. Thrusters 2 to 5 turn about z without pushing.
Ship test_ship() {
    Ship ship;
    ship.body = {.mass = 100, .inertia = Mat3::diagonal(50, 80, 40)};
    ship.thrusters = {
        {.position = {-1, 0, 0}, .direction = {1, 0, 0}, .max_thrust = 500},
        {.position = {1, 0, 0}, .direction = {-1, 0, 0}, .max_thrust = 500},
        {.position = {2, 0, 0}, .direction = {0, 1, 0}, .max_thrust = 10},
        {.position = {-2, 0, 0}, .direction = {0, -1, 0}, .max_thrust = 10},
        {.position = {2, 0, 0}, .direction = {0, -1, 0}, .max_thrust = 10},
        {.position = {-2, 0, 0}, .direction = {0, 1, 0}, .max_thrust = 10},
    };
    for (Thruster& t : ship.thrusters) t.exhaust_velocity = 2000;
    return ship;
}

// A correct result for given thrusts, with everything at its nominal direction.
StepResult firing(const Ship& ship, std::initializer_list<double> thrusts) {
    StepResult result;
    for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
        const Thruster& t = ship.thrusters[i];
        ThrusterOutput o;
        o.thrust = i < thrusts.size() ? thrusts.begin()[i] : 0;
        o.direction = t.direction;
        o.force = o.thrust * t.direction;
        o.throttle = o.thrust / t.max_thrust;
        o.mass_flow = t.exhaust_velocity > 0 ? o.thrust / t.exhaust_velocity : 0;
        result.report.propellant_flow += o.mass_flow;
        result.thrusters.push_back(o);
    }
    result.report.achieved = sim::sum_of_forces(ship, result);
    return result;
}

StepResult coast(const Ship& ship, const BodyState&, const Command&, const Memory&, double) {
    return firing(ship, {});
}

Command free_command(double, const BodyState&, const StepResult&) { return {}; }

}  // namespace

// ---- Rigid body -------------------------------------------------------------------

TEST_CASE("sim: a tumbling asymmetric body keeps its energy and momentum") {
    const sim::Body start{.orientation = Quat::from_axis_angle({1, 2, 3}, 0.7),
                          .angular_velocity = {0.4, 1.1, -0.3}};
    const double energy = sim::kinetic_energy(start, lopsided);
    const Vec3 momentum = sim::angular_momentum(start, lopsided);

    constexpr int seconds = 20;
    std::array<sim::Body, seconds> exact;
    sim::Body body = start;
    for (sim::Body& e : exact) {
        sim::advance(body, lopsided, {}, 1, 1000);
        e = body;
    }
    CHECK(length(body.angular_velocity - start.angular_velocity) > 0.1);  // it does tumble

    // Peaks over the flight: at any one moment an error may happen to pass through zero.
    struct Errors {
        double energy = 0, momentum = 0, spin = 0, attitude = 0;
    };
    const auto errors = [&](int substeps) {
        Errors peak;
        sim::Body b = start;
        for (const sim::Body& e : exact) {
            sim::advance(b, lopsided, {}, 1, substeps);
            const Quat& q = b.orientation;
            const Quat& p = e.orientation;
            const auto raise = [](double& to, double value) { to = std::fmax(to, value); };
            raise(peak.energy, std::abs(sim::kinetic_energy(b, lopsided) / energy - 1));
            raise(peak.momentum,
                  length(sim::angular_momentum(b, lopsided) - momentum) / length(momentum));
            raise(peak.spin, length(b.angular_velocity - e.angular_velocity));
            raise(peak.attitude,
                  std::hypot(q.w - p.w, q.x - p.x, std::hypot(q.y - p.y, q.z - p.z)));
        }
        return peak;
    };
    const Errors coarse = errors(10), fine = errors(20);
    CAPTURE(coarse.energy, fine.energy, coarse.momentum, fine.momentum, coarse.spin, fine.spin,
            coarse.attitude, fine.attitude);
    CHECK(fine.energy < 1e-7);
    CHECK(fine.momentum < 1e-6);
    // Fourth order: half the step, a sixteenth of the error.
    CHECK_THAT(coarse.energy / fine.energy, WithinAbs(16, 3));
    CHECK_THAT(coarse.momentum / fine.momentum, WithinAbs(16, 3));
    CHECK_THAT(coarse.spin / fine.spin, WithinAbs(16, 3));
    CHECK_THAT(coarse.attitude / fine.attitude, WithinAbs(16, 3));

    // The automatic step size is good enough to forget about.
    sim::Body automatic = start;
    sim::advance(automatic, lopsided, {}, 20);
    CHECK_THAT(sim::kinetic_energy(automatic, lopsided), WithinRel(energy, 1e-8));
    check_close(automatic.angular_velocity, exact.back().angular_velocity, 1e-6);
}

TEST_CASE("sim: an axisymmetric body precesses at the textbook rate") {
    const MassProperties disc{.mass = 1, .inertia = Mat3::diagonal(2, 2, 3)};
    sim::Body body{.angular_velocity = {0.5, 0, 2}};
    const double nutation = (3.0 - 2.0) / 2.0 * 2.0;  // (Izz - Ixx) / Ixx * wz
    const double time = 5;
    sim::advance(body, disc, {}, time);
    const Vec3 w = rotate(conjugate(body.orientation), body.angular_velocity);
    check_close(w, {0.5 * std::cos(nutation * time), 0.5 * std::sin(nutation * time), 2}, 1e-7);
}

TEST_CASE("sim: a constant torque spins up a principal axis steadily") {
    const MassProperties mass{.mass = 1, .inertia = Mat3::diagonal(10, 20, 30)};
    sim::Body body;
    sim::advance(body, mass, {.torque = {0, 0, 6}}, 3);
    check_close(body.angular_velocity, {0, 0, 0.6}, 1e-12);
    check_close(rotate(body.orientation, {1, 0, 0}), {std::cos(0.9), std::sin(0.9), 0}, 1e-9);
}

TEST_CASE("sim: a spin axis off the principal axes costs exactly the gyroscopic torque") {
    // Cancelling w x Iw keeps the turn rate constant in the body and in space.
    const Vec3 w{0.3, -0.2, 0.5};
    sim::Body body{.angular_velocity = w};
    sim::advance(body, lopsided, {.torque = cross(w, lopsided.inertia * w)}, 4);
    check_close(body.angular_velocity, w, 1e-9);
}

TEST_CASE("sim: forces and gravity move the centre of mass") {
    sim::Body body{.position = {1, 2, 3},
                   .orientation = Quat::from_axis_angle({0, 0, 1}, 90_deg),
                   .velocity = {1, 0, 0}};
    sim::advance(body, lopsided, {.force = {500, 0, 0}, .acceleration = {0, 0, -2}}, 4);
    check_close(body.velocity, {1, 2, -8}, 1e-12);
    check_close(body.position, {5, 6, -13}, 1e-12);
}

TEST_CASE("sim: an off-centre force spins the ship by r x F") {
    Ship ship;
    ship.body = {.mass = 100, .center_of_mass = {1, 0, 0}, .inertia = Mat3::diagonal(5, 6, 8)};
    ship.thrusters = {{.position = {3, 0, 0}, .direction = {0, 1, 0}, .max_thrust = 4}};
    const Wrench wrench = sim::sum_of_forces(ship, firing(ship, {4}));
    check_close(wrench.force, {0, 4, 0}, 1e-15);
    check_close(wrench.torque, {0, 0, 8}, 1e-15);  // a 2 m arm about the centre of mass
    sim::Body body;
    sim::advance(body, ship.body, {.force = wrench.force, .torque = wrench.torque}, 0.5);
    check_close(body.angular_velocity, {0, 0, 0.5}, 1e-12);
}

TEST_CASE("sim: energy gained is the work done at the thruster") {
    // Ties together translation, rotation, the full inertia tensor and the lever arm.
    const Vec3 arm{2, -1, 0.5};  // from the centre of mass
    const Vec3 force{30, 80, -50};
    sim::Body body{.velocity = {0.1, 0, -0.2}, .angular_velocity = {0.2, -0.4, 0.3}};
    const auto power = [&] {
        const Vec3 r = rotate(body.orientation, arm);
        return dot(rotate(body.orientation, force),
                   body.velocity + cross(body.angular_velocity, r));
    };
    const double before = sim::kinetic_energy(body, lopsided);
    const double h = 0.01;
    double work = 0;
    for (int i = 0; i < 500; ++i) {  // Simpson's rule
        const double p0 = power();
        sim::advance(body, lopsided, {.force = force, .torque = cross(arm, force)}, h);
        const double p1 = power();
        sim::advance(body, lopsided, {.force = force, .torque = cross(arm, force)}, h);
        work += h / 3 * (p0 + 4 * p1 + power());
    }
    CHECK_THAT(sim::kinetic_energy(body, lopsided) - before, WithinRel(work, 1e-7));
}

TEST_CASE("sim: states convert between centre of mass and body origin") {
    const sim::Body body{.position = {10, 20, 30},
                         .orientation = Quat::from_axis_angle({3, 1, 2}, 1.2),
                         .velocity = {1, -2, 3},
                         .angular_velocity = {0.1, 0.2, -0.3}};
    const BodyState state = sim::to_state(body, lopsided.center_of_mass);
    const BodyState theirs = BodyState::from_center_of_mass(
        body.position, body.velocity, body.orientation, body.angular_velocity, lopsided);
    check_close(state.position, theirs.position, 1e-13);
    check_close(state.velocity, theirs.velocity, 1e-13);
    const sim::Body back = sim::from_state(state, lopsided.center_of_mass);
    check_close(back.position, body.position, 1e-13);
    check_close(back.velocity, body.velocity, 1e-13);
}

TEST_CASE("sim: a moving target agrees with the integrator and with its own velocity") {
    const sim::Target target{.start = {.position = {5, 0, 0},
                                       .orientation = Quat::from_axis_angle({0, 1, 1}, 0.4),
                                       .velocity = {0, 1, 0},
                                       .angular_velocity = {0.1, 0, 0.2}},
                             .center_of_mass = {1, 2, 3},
                             .acceleration = {0, 0, 0.5}};
    CHECK(target.at(0).position.x == 5);

    sim::Body body = sim::from_state(target.start, target.center_of_mass);
    const MassProperties ball{.mass = 1, .inertia = Mat3::diagonal(1, 1, 1)};
    sim::advance(body, ball, {.acceleration = target.acceleration}, 7);
    const BodyState flown = sim::to_state(body, target.center_of_mass);
    const BodyState exact = target.at(7);
    check_close(flown.position, exact.position, 1e-7);
    check_close(flown.velocity, exact.velocity, 1e-7);

    const Vec3 slope = (target.at(7 + 1e-4).position - target.at(7 - 1e-4).position) * 5e3;
    check_close(slope, exact.velocity, 1e-7);
}

// ---- The closed loop --------------------------------------------------------------

TEST_CASE("sim: a bang-bang slew takes the time it should") {
    // 40 N·m on 40 kg·m² is 1 rad/s². One radian takes 2 sqrt(angle / acceleration) = 2 s.
    const Ship ship = test_ship();
    int tick = 0;
    sim::Options options;
    options.step = [&](const Ship& s, const BodyState&, const Command&, const Memory&, double) {
        const bool speed_up = tick++ < 100;
        return speed_up ? firing(s, {0, 0, 10, 10}) : firing(s, {0, 0, 0, 0, 10, 10});
    };
    const Quat goal = Quat::from_axis_angle({0, 0, 1}, 1);
    const auto command = [&](double, const BodyState&, const StepResult&) {
        return Command{.attitude = Attitude::orientation({.orientation = goal})};
    };
    const sim::Run run = sim::run(ship, {}, command, 0.01, 2, options);
    CHECK(run.samples.size() == 201);
    CHECK_THAT(run.attitude.initial_error, WithinAbs(1, 1e-12));
    CHECK_THAT(run.attitude.final_error, WithinAbs(0, 1e-9));
    CHECK_THAT(run.attitude.final_rate_error, WithinAbs(0, 1e-12));
    CHECK_THAT(run.attitude.peak_rate_error, WithinAbs(1, 1e-12));
    CHECK_THAT(run.peak_angular_speed, WithinAbs(1, 1e-12));
    CHECK_THAT(run.samples[100].attitude_error.z, WithinAbs(0.5, 1e-9));
    CHECK(run.attitude.overshoot < 1e-9);
    CHECK(run.attitude.sideways < 1e-9);
    // The last degree takes sqrt(2 * angle / acceleration).
    CHECK_THAT(run.attitude.settled_at, WithinAbs(2 - std::sqrt(2 * 1_deg), 0.0101));
    CHECK_THAT(run.impulse, WithinRel(40.0, 1e-12));  // 20 N for 2 s
    CHECK_THAT(run.propellant, WithinRel(0.02, 1e-12));
    check_close(run.body.position, {}, 1e-12);
}

TEST_CASE("sim: overshoot of a lightly damped approach matches the formula") {
    const Ship ship = test_ship();
    const double frequency = 1, damping = 0.4;
    sim::Options options;
    options.step = [&](const Ship& s, const BodyState& state, const Command&, const Memory&,
                       double) {
        const double wanted = -s.body.mass * (frequency * frequency * state.position.x +
                                              2 * damping * frequency * state.velocity.x);
        return wanted > 0 ? firing(s, {wanted, 0}) : firing(s, {0, -wanted});
    };
    const auto command = [](double, const BodyState&, const StepResult&) {
        return Command{.translation = Translation::go_to({})};
    };
    const sim::Run run = sim::run(ship, {.position = {-3, 0, 0}}, command, 0.001, 20, options);
    const double expected = 3 * std::exp(-pi * damping / std::sqrt(1 - damping * damping));
    CHECK_THAT(run.translation.overshoot, WithinRel(expected, 0.005));
    CHECK_THAT(run.translation.initial_error, WithinRel(3.0, 1e-12));
    CHECK_THAT(run.translation.peak_error, WithinRel(3.0, 1e-12));
    CHECK(run.translation.sideways < 1e-12);
    // It passes through the goal long before it settles, and only settling counts.
    CHECK(run.translation.settled_at > 4);
    CHECK(run.translation.settled_at < 15);
    CHECK(run.translation.reported_arrival_at == infinity);
}

TEST_CASE("sim: forces and torques the library is not told about") {
    sim::Options options;
    options.step = coast;
    options.acceleration = {0, 0, 2};
    options.disturbance_torque = {0, 0, 4};
    const sim::Run run = sim::run(test_ship(), {}, free_command, 0.1, 1, options);
    check_close(run.body.velocity, {0, 0, 2}, 1e-12);
    check_close(run.body.angular_velocity, {0, 0, 0.1}, 1e-12);
    CHECK(run.attitude.settled_at == infinity);  // nothing was asked for
}

TEST_CASE("sim: the ship can weigh something other than the library thinks") {
    Ship ship = test_ship();
    sim::Options options;
    options.true_body = MassProperties{
        .mass = 200, .center_of_mass = {0, 1, 0}, .inertia = Mat3::diagonal(50, 80, 100)};
    options.step = [](const Ship& s, const BodyState&, const Command&, const Memory&, double) {
        CHECK(s.body.mass == 100);
        return firing(s, {500});
    };
    const sim::Run run = sim::run(ship, {}, free_command, 0.01, 0.01, options);
    // The force turns a little with the ship during the tick, hence not exact.
    CHECK_THAT(length(run.body.velocity), WithinRel(0.025, 1e-8));
    check_close(run.body.angular_velocity, {0, 0, 0.05}, 1e-12);  // -1 m arm x 500 N
}

TEST_CASE("sim: the library can be shown an old state") {
    sim::Options options;
    options.lag_ticks = 3;
    int tick = 0;
    options.step = [&](const Ship& s, const BodyState& state, const Command&, const Memory&,
                       double) {
        CHECK_THAT(state.position.x, WithinAbs(tick < 3 ? 0 : tick - 3, 1e-12));
        ++tick;
        return firing(s, {});
    };
    const sim::Run run =
        sim::run(test_ship(), {.velocity = {10, 0, 0}}, free_command, 0.1, 1, options);
    CHECK(tick == 10);
    CHECK_THAT(run.samples[7].state.position.x, WithinAbs(7, 1e-12));  // the truth is on time
}

TEST_CASE("sim: single precision storage loses small changes in velocity") {
    const float third = 1.0f / 3.0f;
    CHECK(sim::stored_as_float(Mat3::diagonal(1.0 / 3, 1, 2))(0, 0) == static_cast<double>(third));

    sim::Options options;
    options.step = coast;
    options.acceleration = {0.001, 0, 0};  // 1e-5 m/s per tick, against steps of 5e-4 m/s
    const BodyState start{.velocity = {7000, 0, 0}, .angular_velocity = {0, 0, 0.1}};
    const sim::Run exact = sim::run(test_ship(), start, free_command, 0.01, 1, options);
    CHECK_THAT(exact.body.velocity.x - 7000, WithinRel(0.001, 1e-6));
    options.float_storage = true;
    const sim::Run rounded = sim::run(test_ship(), start, free_command, 0.01, 1, options);
    CHECK_THAT(rounded.body.velocity.x, WithinAbs(7000, 1e-9));
    const Quat& q = rounded.body.orientation;
    CHECK(q.z == static_cast<double>(static_cast<float>(q.z)));
    CHECK(rounded.body.angular_velocity.z == static_cast<double>(0.1f));
}

TEST_CASE("sim: burning propellant follows the rocket equation") {
    sim::Options options;
    options.burn_propellant = true;
    options.step = [](const Ship& s, const BodyState&, const Command&, const Memory&, double) {
        return firing(s, {500});
    };
    const sim::Run run = sim::run(test_ship(), {}, free_command, 0.1, 200, options);
    CHECK_THAT(run.propellant, WithinRel(50.0, 1e-9));
    CHECK_THAT(run.ship.body.mass, WithinRel(50.0, 1e-9));
    CHECK_THAT(run.ship.body.inertia(0, 0), WithinRel(25.0, 1e-9));
    CHECK_THAT(run.body.velocity.x, WithinRel(2000 * std::log(2.0), 1e-3));
}

TEST_CASE("sim: the hull does not jump when the centre of mass moves") {
    sim::Options options;
    options.step = coast;
    options.edit_ship = [](double time, Ship& ship) {
        if (time > 0.45) ship.body.center_of_mass = {0, 3, 0};
    };
    const sim::Run run = sim::run(test_ship(), {.angular_velocity = {0, 0, 0.2}}, free_command,
                                  0.1, 1, options);
    for (std::size_t i = 1; i < run.samples.size(); ++i) {
        const Vec3 moved = run.samples[i].state.position - run.samples[i - 1].state.position;
        CHECK(length(moved) < 0.02 * 0.5);
    }
    check_close(run.body.velocity, {-0.6, 0, 0}, 0.1);  // now it circles the old centre
}

TEST_CASE("sim: goal errors are measured at the right point and in the right way") {
    sim::Options options;
    options.step = coast;
    const BodyState start{.velocity = {1, 0, 0}, .angular_velocity = {0, 0, 0.5}};

    SECTION("a control point on a spinning hull") {
        const auto command = [](double, const BodyState&, const StepResult&) {
            GoToGoal goal;
            goal.target.position = {2, 3, 0};
            goal.control_point = Vec3{2, 0, 0};
            return Command{.translation = Translation::go_to(goal)};
        };
        const sim::Run run = sim::run(test_ship(), start, command, 0.1, 0.1, options);
        check_close(run.samples[0].position_error, {0, 3, 0}, 1e-12);
        check_close(run.samples[0].velocity_error, {-1, -1, 0}, 1e-12);
    }
    SECTION("pointing ignores roll") {
        const auto command = [](double, const BodyState&, const StepResult&) {
            PointGoal goal;
            goal.body_axis = {0, 0, 2};
            goal.toward = {5, 0, 0};
            return Command{.attitude = Attitude::point(goal)};
        };
        const sim::Run run = sim::run(test_ship(), start, command, 0.1, 0.1, options);
        check_close(run.samples[0].attitude_error, {0, pi / 2, 0}, 1e-12);
        check_close(run.samples[0].rate_error, {}, 1e-12);
    }
    SECTION("velocity goals") {
        const auto command = [](double, const BodyState&, const StepResult&) {
            VelocityGoal goal;
            goal.velocity = {1, 0, 0};
            return Command{.attitude = Attitude::hold(),
                           .translation = Translation::velocity(goal)};
        };
        const sim::Run run = sim::run(test_ship(), start, command, 0.1, 0.1, options);
        CHECK(run.translation.settled_at == 0);
        CHECK(run.attitude.settled_at == infinity);
        CHECK_THAT(run.attitude.final_rate_error, WithinAbs(0.5, 1e-9));
    }
}

TEST_CASE("sim: a coasting ship flown by the library itself") {
    // Asking for nothing gives nothing, so this is exact whatever the controller is like.
    const sim::Run run = sim::run(test_ship(), {.velocity = {1, 2, 3}}, free_command, 0.1, 10);
    check_close(run.body.position, {10, 20, 30}, 1e-9);
    CHECK(run.impulse == 0);
}

// ---- The rules --------------------------------------------------------------------

namespace {

// 0 fixed, 1 slow throttle, 2 hinged, 3 cone, 4 on/off.
Ship varied_ship() {
    Ship ship;
    ship.body = {.mass = 100, .center_of_mass = {0, 0, 1}, .inertia = Mat3::diagonal(50, 80, 40)};
    ship.thrusters.resize(5);
    for (Thruster& t : ship.thrusters) {
        t.position = {1, 0, 0};
        t.direction = {0, 0, 1};
        t.max_thrust = 100;
        t.exhaust_velocity = 1000;
    }
    ship.thrusters[0].min_thrust = 20;
    ship.thrusters[1].max_throttle_rate = 1;
    ship.thrusters[2].gimbal = Gimbal::hinge({1, 0, 0}, -0.1, 0.2, 1);
    ship.thrusters[3].gimbal = Gimbal::cone(0.3, 1);
    ship.thrusters[4].throttling = Throttling::OnOff;
    return ship;
}

void swivel(const Ship& ship, StepResult& result, std::size_t i, Vec3 gimbal) {
    ThrusterOutput& o = result.thrusters[i];
    o.gimbal = gimbal;
    o.direction = rotate(Quat::from_rotation_vector(gimbal), ship.thrusters[i].direction);
    o.force = o.thrust * o.direction;
    result.report.achieved = sim::sum_of_forces(ship, result);
}

bool passes(const Ship& ship, const StepResult& result, const StepResult* previous = nullptr) {
    return sim::broken_rules(ship, result, 0.1, previous).empty();
}

}  // namespace

TEST_CASE("sim: the rules accept what is allowed") {
    const Ship ship = varied_ship();
    CHECK(passes(ship, firing(ship, {})));
    CHECK(passes(ship, firing(ship, {20, 10, 50, 50, 100})));

    StepResult first = firing(ship, {100, 0, 50, 50, 0});
    swivel(ship, first, 2, {0.1, 0, 0});
    swivel(ship, first, 3, {0, -0.1, 0});
    CHECK(passes(ship, first));
    StepResult second = firing(ship, {0, 10, 0, 50, 100});
    swivel(ship, second, 2, {0.2, 0, 0});
    swivel(ship, second, 3, {0, -0.2, 0});
    CHECK(passes(ship, second, &first));

    const StepResult steady = firing(ship, {0, 10});
    Ship damaged = ship;
    damaged.thrusters[1].max_thrust = 5;  // the cap wins over the throttle rate
    CHECK(passes(damaged, firing(damaged, {0, 5}), &steady));
    damaged.thrusters[1].availability = Availability::StuckOn;
    damaged.thrusters[1].max_thrust = 100;
    CHECK(passes(damaged, firing(damaged, {0, 100})));

    StepResult refused;
    refused.thrusters.resize(5);
    refused.report.status = Status::InvalidInput;
    CHECK(passes(ship, refused));
}

TEST_CASE("sim: the rules catch each kind of mistake") {
    const Ship ship = varied_ship();
    const StepResult good = firing(ship, {50, 10, 50, 50, 100});
    REQUIRE(passes(ship, good));
    StepResult bad = good;

    SECTION("not finite") {
        bad.thrusters[0].force.x = std::numeric_limits<double>::quiet_NaN();
    }
    SECTION("memory not finite") { bad.memory.pulse_remainder[4] = infinity; }
    SECTION("missing output") { bad.thrusters.resize(4); }
    SECTION("above the cap") { bad = firing(ship, {101}); }
    SECTION("pulling") { bad = firing(ship, {-1}); }
    SECTION("force differs from thrust") {
        bad.thrusters[0].force.z = 51;
        bad.report.achieved = sim::sum_of_forces(ship, bad);
    }
    SECTION("throttle") { bad.thrusters[0].throttle = 0.6; }
    SECTION("mass flow") { bad.thrusters[0].mass_flow = 0.06; }
    SECTION("total flow") { bad.report.propellant_flow *= 1.01; }
    SECTION("below minimum") { bad = firing(ship, {10}); }
    SECTION("on/off at half") { bad = firing(ship, {0, 0, 0, 0, 50}); }
    SECTION("achieved force") { bad.report.achieved.force.x += 1e-3; }
    SECTION("achieved torque") { bad.report.achieved.torque.y += 1e-3; }
    SECTION("fraction") { bad.report.force_fraction = 1.1; }
    SECTION("throttle too fast") { bad = firing(ship, {0, 11}); }
    SECTION("fixed one swivels") { swivel(ship, bad, 0, {0.01, 0, 0}); }
    SECTION("hinge too far") { swivel(ship, bad, 2, {-0.11, 0, 0}); }
    SECTION("hinge about the wrong axis") { swivel(ship, bad, 2, {0, 0.05, 0}); }
    SECTION("cone too fast") { swivel(ship, bad, 3, {0.11, 0, 0}); }
    SECTION("gimbal does not match direction") { bad.thrusters[3].gimbal = {0.05, 0, 0}; }
    SECTION("refused but firing") { bad.report.status = Status::InvalidInput; }

    CHECK_FALSE(passes(ship, bad));
}

TEST_CASE("sim: the rules catch mistakes that take two ticks or a damaged ship") {
    Ship ship = varied_ship();
    StepResult first = firing(ship, {0, 50, 50, 50, 0});
    swivel(ship, first, 2, {0.1, 0, 0});
    swivel(ship, first, 3, {0.29, 0, 0});

    StepResult second = first;
    CHECK(passes(ship, second, &first));
    swivel(ship, second, 2, {-0.05, 0, 0});  // in range, but too far in one tick
    CHECK_FALSE(passes(ship, second, &first));
    second = first;
    swivel(ship, second, 3, {0.35, 0, 0});  // slow enough, but outside the cone
    CHECK_FALSE(passes(ship, second, &first));
    second = firing(ship, {0, 39, 50, 50, 0});
    swivel(ship, second, 2, {0.1, 0, 0});
    swivel(ship, second, 3, {0.29, 0, 0});
    CHECK_FALSE(passes(ship, second, &first));

    ship.thrusters[0].availability = Availability::Disabled;
    CHECK_FALSE(passes(ship, firing(ship, {50})));
    ship.thrusters[0].availability = Availability::StuckOn;
    CHECK_FALSE(passes(ship, firing(ship, {50})));
    CHECK(passes(ship, firing(ship, {100})));
}

TEST_CASE("sim: a broken rule during a run fails the test", "[!shouldfail]") {
    sim::Options options;
    options.step = [](const Ship& s, const BodyState&, const Command&, const Memory&, double) {
        return firing(s, {501});
    };
    sim::run(test_ship(), {}, free_command, 0.1, 0.1, options);
}
