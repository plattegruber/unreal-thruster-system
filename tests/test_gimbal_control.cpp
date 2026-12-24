// Closed loops with engines on gimbals.
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/generators/catch_generators_range.hpp>
#include <string>

#include "control_ships.h"

using namespace test;
using namespace jetselect::literals;

namespace {

Attitude turn_to(Vec3 axis, double angle) {
    return Attitude::orientation({.orientation = Quat::from_axis_angle(normalized(axis), angle)});
}

Ship gimbaled_rocket(double rate) {
    Ship ship = rocket();
    ship.thrusters[0].gimbal = Gimbal::cone(6_deg, rate);
    return ship;
}

// Four engines that push along +z, on wide mounts.
Ship nacelles(const Gimbal& gimbal) {
    Ship ship{.body = {.mass = 4000, .inertia = Mat3::diagonal(20'000, 24'000, 30'000)}};
    for (const double x : {-3.0, 3.0}) {
        for (const double y : {-2.0, 2.0}) {
            ship.thrusters.push_back({.position = {x, y, 0},
                                      .direction = {0, 0, 1},
                                      .max_thrust = 20'000,
                                      .gimbal = gimbal});
        }
    }
    return ship;
}

// The same with small fixed jets all round.
Ship nacelles_and_jets(const Gimbal& gimbal) {
    Ship ship = nacelles(gimbal);
    const Ship jets = box_ship(ship.body.mass, {2, 2, 2}, 200, ship.body.inertia);
    for (const Thruster& t : jets.thrusters) ship.thrusters.push_back(t);
    return ship;
}

Translation trip_to(Vec3 position) {
    return Translation::go_to({.target = {.position = position}});
}

int lost(const sim::Run& run) {
    return lost_arrivals(run, &Report::attitude) + lost_arrivals(run, &Report::translation);
}

}  // namespace

TEST_CASE("gimbal flight: a main engine on a gimbal leaves turns to the jets") {
    const Command command{.attitude = turn_to({1, 2, 3}, 2.5)};
    const sim::Run fixed = sim::run(rocket(), {}, always(command), 0.02, 30);
    for (const double rate : {0.3, infinity}) {
        INFO("rate " << rate);
        const sim::Run run = sim::run(gimbaled_rocket(rate), {}, always(command), 0.02, 30);
        CHECK(run.attitude.settled_at < 1.01 * fixed.attitude.settled_at);
        CHECK(late_error(run, &sim::Sample::attitude_error) < 1e-9);
        CHECK(lost(run) == 0);
        CHECK(run.last.thrusters[0].thrust < 1e-6);
    }
}

TEST_CASE("gimbal flight: turning to burn with a main engine on a gimbal") {
    const double rate = GENERATE(0.3, infinity);
    const double dt = GENERATE(0.01, 0.04);
    INFO("rate " << rate << ", dt " << dt);
    const Command command{.attitude = Attitude::automatic(),
                          .translation = trip_to({300, 200, -1000})};
    const sim::Run run = sim::run(gimbaled_rocket(rate), {}, always(command), dt, 60);
    CHECK(run.translation.settled_at < 45);
    CHECK(run.translation.overshoot < 0.05);
    CHECK(late_error(run, &sim::Sample::position_error) < 0.05);
    CHECK(lost(run) == 0);
}

TEST_CASE("gimbal flight: with nothing but one gimbaled engine") {
    // Steering takes thrust, so the ship pushes itself along as it turns, and nothing turns it
    // about the line of thrust.
    Ship ship = gimbaled_rocket(0.3);
    ship.thrusters.resize(1);

    SECTION("it points its nose anywhere") {
        const Vec3 toward = GENERATE(Vec3{1, 2, -1}, Vec3{0, 1, 0.1}, Vec3{0, 0, -1});
        const Command command{
            .attitude = Attitude::point({.body_axis = {0, 0, 1}, .toward = toward})};
        const sim::Run run = sim::run(ship, {}, always(command), 0.02, 30);
        CHECK(run.attitude.settled_at < 12);
        CHECK(run.attitude.overshoot < 1e-3);
        CHECK(late_error(run, &sim::Sample::attitude_error) < 1e-6);
        CHECK(lost(run) == 0);
        CHECK(run.last.thrusters[0].thrust < 1);  // and shuts down
    }
    SECTION("it does the part of a turn that it can") {
        const Command command{.attitude = turn_to({0, 1, 1}, 1)};
        const sim::Run run = sim::run(ship, {}, always(command), 0.02, 40);
        const sim::Sample& last = run.samples.back();
        const Vec3 left = rotate(conjugate(last.state.orientation), last.attitude_error);
        CHECK(std::abs(left.x) < 2e-3);
        CHECK(std::abs(left.y) < 2e-3);
        CHECK(std::abs(left.z) > 0.5);
        CHECK(length(last.state.angular_velocity) < 2e-3);
        CHECK_FALSE(last.report.attitude.arrived);
        CHECK(last.report.attitude.time_to_go == infinity);
        CHECK(last.report.status == Status::Underactuated);
    }
    SECTION("it stops turning") {
        const BodyState start{.angular_velocity = {0.1, 0.2, 0}};
        const Command command{.attitude = Attitude::hold()};
        const sim::Run run = sim::run(ship, start, always(command), 0.02, 20);
        CHECK(length(run.samples.back().state.angular_velocity) < 1e-3);
    }
}

TEST_CASE("gimbal flight: tilting nacelles alone turn a ship every way") {
    const double range = GENERATE(30_deg, 90_deg);
    const bool cone = GENERATE(false, true);
    const double rate = GENERATE(1.0, infinity);
    INFO("range " << range << ", cone " << cone << ", rate " << rate);
    const Ship ship =
        nacelles(cone ? Gimbal::cone(range, rate) : Gimbal::hinge({0, 1, 0}, -range, range, rate));
    const auto turn = [&](const Attitude& goal, double within) {
        const sim::Run run = sim::run(ship, {}, always({.attitude = goal}), 0.04, 24);
        CHECK(run.attitude.settled_at < within);
        CHECK(run.attitude.overshoot < 0.1);
        CHECK(late_error(run, &sim::Sample::attitude_error) < 0.02);
    };
    turn(turn_to({0, 1, 0}, 90_deg), 4);
    turn(turn_to({1, 2, 3}, 2.5), 15);
}

TEST_CASE("gimbal flight: nacelles that tilt every way travel without other jets") {
    const bool wide = GENERATE(false, true);
    INFO("wide " << wide);
    const Ship ship = nacelles(wide ? Gimbal::cone(90_deg, infinity) : Gimbal::cone(30_deg, 1));
    const Command command{.attitude = Attitude::automatic(),
                          .translation = trip_to({300, 200, -1000})};
    const sim::Run run = sim::run(ship, {}, always(command), 0.04, 50);
    CHECK(run.translation.settled_at < 30);
    CHECK(run.translation.overshoot < 0.05);
    CHECK(lost(run) == 0);
}

TEST_CASE("gimbal flight: a ship that only turns by pushing stays near its target") {
    // It cannot stop there, see docs/api.md. But it must not fly off either.
    Ship ship = gimbaled_rocket(0.3);
    ship.thrusters.resize(1);
    const Command command{.attitude = Attitude::automatic(),
                          .translation = trip_to({300, 200, -1000})};
    const sim::Run run = sim::run(ship, {}, always(command), 0.04, 240);
    CHECK(late_error(run, &sim::Sample::position_error) < 300);
    CHECK_FALSE(run.last.report.translation.arrived);
}

TEST_CASE("gimbal flight: tilting nacelles with a few jets fly like any other ship") {
    const bool cone = GENERATE(false, true);
    const double rate = 1;
    INFO("cone " << cone);
    const Ship ship = nacelles_and_jets(cone ? Gimbal::cone(90_deg, rate)
                                             : Gimbal::hinge({0, 1, 0}, -90_deg, 90_deg, rate));
    const double dt = 0.04;
    SECTION("turn") {
        const sim::Run run =
            sim::run(ship, {}, always({.attitude = turn_to({1, 2, 3}, 2.5)}), dt, 25);
        CHECK(run.attitude.settled_at < 15);
        CHECK(late_error(run, &sim::Sample::attitude_error) < 1e-4);
        CHECK(lost(run) == 0);
    }
    SECTION("shift, keeping the attitude") {
        const Command command{.attitude = Attitude::hold(), .translation = trip_to({5, 3, 20})};
        const sim::Run run = sim::run(ship, {}, always(command), dt, 40);
        CHECK(run.translation.settled_at < 30);
        CHECK(run.translation.overshoot < 0.05);
        CHECK(late_error(run, &sim::Sample::position_error) < 1e-3);
        CHECK(lost(run) == 0);
    }
    SECTION("travel") {
        const Command command{.attitude = Attitude::automatic(),
                              .translation = trip_to({150, 100, -500})};
        const sim::Run run = sim::run(ship, {}, always(command), dt, 60);
        CHECK(run.translation.settled_at < 45);
        CHECK(run.translation.overshoot < 0.05);
        CHECK(late_error(run, &sim::Sample::position_error) < 1e-3);
        CHECK(lost(run) == 0);
    }
    SECTION("stop") {
        const Command command{.attitude = Attitude::hold(),
                              .translation = Translation::velocity({.velocity = {}})};
        const BodyState start{.velocity = {1, 2, 3}, .angular_velocity = {0.1, 0.2, -0.1}};
        const sim::Run run = sim::run(ship, start, always(command), dt, 50);
        CHECK(run.translation.settled_at < 35);
        CHECK(length(run.samples.back().state.angular_velocity) < 1e-6);
    }
}

TEST_CASE("gimbal flight: slow nozzles are in place before the ship has to brake") {
    // Trips after which the nozzles happened to point far from where braking needs them. The
    // ship used to fly hundreds of metres past its target.
    const unsigned seed = GENERATE(1u, 29u, 48u);
    INFO("seed " << seed);
    Random random(seed);
    const Vec3 direction = random.direction();
    const Vec3 target = direction * random.between(50, 1000);
    const Ship ship = nacelles_and_jets(Gimbal::cone(90_deg, 1));
    const Command command{.attitude = Attitude::automatic(), .translation = trip_to(target)};
    const sim::Run run = sim::run(ship, {}, always(command), 0.04, 50);
    CHECK(run.translation.settled_at < 45);
    CHECK(run.translation.overshoot < 0.05);
    CHECK(late_error(run, &sim::Sample::position_error) <
          command.translation.position_tolerance);
    CHECK(lost_arrivals(run, &Report::translation) == 0);
}

TEST_CASE("gimbal flight: random ships with some thrusters on gimbals", "[random]") {
    const std::uint64_t seed = GENERATE(range(43'000'000u, 43'000'014u));
    INFO("seed " << seed);
    Random random(seed);
    Ship ship = steerable_ship(random, random.below(2) == 0);
    const double turning = estimate_turn_time(ship, random.direction(), pi);
    for (Thruster& t : ship.thrusters) {
        if (random.below(2) == 0) continue;
        // Swings to the stop in a hundredth to a sixth of the time it takes to turn the ship.
        const double range = random.between(0.05, 1.5);
        const double rate =
            random.below(3) == 0 ? infinity : range / (turning * random.power_of_ten(-2, -0.8));
        const Vec3 hinge = normalized(cross(t.direction, random.direction()));
        t.gimbal = random.below(2) == 0
                       ? Gimbal::cone(range, rate)
                       : Gimbal::hinge(hinge, -range * random.between(0, 1), range, rate);
    }
    const Quat from = random.orientation(), to = random.orientation();
    const Quat change = conjugate(from) * to;
    const Vec3 axis = Vec3{change.x, change.y, change.z} * (change.w < 0 ? -1 : 1);
    const double angle = 2 * std::atan2(length(axis), std::abs(change.w));
    // At the nominal deflections, so the gimbals should only make it quicker.
    const double allowed = estimate_turn_time(ship, axis, angle);
    const double dt = allowed / random.power_of_ten(2, 2.5);
    const Command command{.attitude = Attitude::orientation({.orientation = to})};
    const sim::Run run = sim::run(ship, {.orientation = from}, always(command), dt, 3 * allowed);
    CHECK(run.attitude.settled_at < 1.5 * allowed);
    CHECK(late_error(run, &sim::Sample::attitude_error) < 1e-6);
    CHECK(lost(run) == 0);
}

TEST_CASE("gimbal flight: the size of the ship makes no difference") {
    const double length_scale = 300, mass_scale = 1e8, time_scale = 20;
    const Ship small = gimbaled_rocket(0.3);
    Ship large = scaled(small, length_scale, mass_scale, time_scale);
    large.thrusters[0].gimbal.max_rate = 0.3 / time_scale;
    const Vec3 goal{30, 20, -100};
    const auto fly = [](const Ship& ship, Vec3 to, double length, double time) {
        const Command command{
            .attitude = Attitude::automatic(),
            .translation = Translation::go_to({.target = {.position = to},
                                               .position_tolerance = 0.05 * length,
                                               .velocity_tolerance = 0.05 * length / time})};
        return sim::run(ship, {}, always(command), 0.04 * time, 60 * time);
    };
    const sim::Run a = fly(small, goal, 1, 1);
    const sim::Run b = fly(large, goal * length_scale, length_scale, time_scale);
    CHECK(a.translation.settled_at < 45);
    CHECK(std::abs(b.translation.settled_at / time_scale - a.translation.settled_at) < 0.1);
    double apart = 0;
    for (std::size_t i = 0; i < a.samples.size() && i < b.samples.size(); ++i) {
        apart = std::max(apart, length(a.samples[i].position_error -
                                       b.samples[i].position_error * (1 / length_scale)));
    }
    CHECK(apart < 1e-3 * length(goal));
}
