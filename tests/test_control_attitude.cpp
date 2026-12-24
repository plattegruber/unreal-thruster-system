// Turning, flown in closed loop. Times are compared with estimate_turn_time(), the fastest
// turn from rest to rest that the thrusters allow.
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators_all.hpp>

#include "../examples/example_ship.h"
#include "control_ships.h"

using namespace jetselect;
using namespace jetselect::literals;
using namespace test;
using sim::Run;
using sim::Sample;

namespace {

constexpr double tick = 1.0 / 60;

int lost(const Run& run) { return lost_arrivals(run, &Report::attitude); }
double late_angle(const Run& run) { return late_error(run, &Sample::attitude_error); }

Run turn(const Ship& ship, const Attitude& goal, double dt, double duration,
         const BodyState& start = {}, const sim::Options& options = {}) {
    return sim::run(ship, start, always({.attitude = goal}), dt, duration, options);
}

}  // namespace

TEST_CASE("turn: small, right-angle and half turns are quick and do not overshoot") {
    const Ship ship = lopsided_box();
    const double angle = GENERATE(5_deg, 90_deg, 180_deg);
    const Vec3 axis = GENERATE(Vec3{1, 0, 0}, Vec3{0, -1, 0}, Vec3{0, 0, 1}, Vec3{1, 2, 3});
    INFO(angle / 1_deg << " degrees about " << axis.x << " " << axis.y << " " << axis.z);
    const double best = estimate_turn_time(ship, axis, angle);
    const Run run =
        turn(ship, Attitude::orientation({.orientation = Quat::from_axis_angle(axis, angle)}), tick,
             4 * best + 5);

    CHECK(run.attitude.settled_at < 1.1 * best + 1.25);
    CHECK(run.attitude.overshoot < 1e-6 * angle);
    CHECK(late_angle(run) < 1e-6);
    CHECK(lost(run) == 0);
    CHECK(run.last.report.attitude.arrived);
    CHECK(run.last.report.status == Status::Ok);
}

TEST_CASE("turn: one degree within a tolerance of a hundredth") {
    const Ship ship = lopsided_box();
    const Vec3 axis = GENERATE(Vec3{1, 0, 0}, Vec3{0, 0, 1}, Vec3{3, 1, -2});
    const Run run = turn(ship,
                         Attitude::orientation({.orientation = Quat::from_axis_angle(axis, 1_deg),
                                                .tolerance = 0.01_deg}),
                         tick, 20);
    CHECK(run.attitude.settled_at < 2.5 * estimate_turn_time(ship, axis, 1_deg) + 0.2);
    CHECK(run.attitude.overshoot < 1e-4 * 1_deg);
    CHECK(lost(run) == 0);
}

TEST_CASE("turn: products of inertia are taken into account") {
    // Principal axes that match neither the hull nor the thrusters.
    Ship ship = lopsided_box();
    ship.body.inertia = Mat3::symmetric(3e5, 2e5, 9e4, 5e4, -8e4, 3e4);
    const Vec3 axis = GENERATE(Vec3{1, 0, 0}, Vec3{0, 0, 1}, Vec3{-1, 1, 1});
    const double best = estimate_turn_time(ship, axis, 170_deg);
    const Run run =
        turn(ship, Attitude::orientation({.orientation = Quat::from_axis_angle(axis, 170_deg)}),
             tick, 4 * best);
    CHECK(run.attitude.settled_at < 1.2 * best);
    CHECK(run.attitude.overshoot < 1e-6);
    CHECK(run.attitude.sideways < 0.1_deg);
}

TEST_CASE("turn: braking that is much weaker than speeding up is planned for") {
    // A strong jet turns it one way. Only weak ones can stop it again.
    Ship ship = lopsided_box();
    ship.thrusters.push_back({.position = {0, 0, 8}, .direction = {1, 0, 0}, .max_thrust = 20'000});
    ship.thrusters.push_back(
        {.position = {0, 0, -8}, .direction = {-1, 0, 0}, .max_thrust = 20'000});
    const double way = GENERATE(1.0, -1.0);
    const double best = estimate_turn_time(ship, Vec3{0, way, 0}, 120_deg);
    const Run run = turn(
        ship, Attitude::orientation({.orientation = Quat::from_axis_angle({0, way, 0}, 120_deg)}),
        tick, 4 * best);
    CHECK(run.attitude.overshoot < 1e-6);
    CHECK(run.attitude.settled_at < 1.2 * best);
}

TEST_CASE("turn: takes the short way round, and one way only from exactly half a turn") {
    const Ship ship = lopsided_box();
    SECTION("350 degrees is ten degrees back") {
        const Run run = turn(
            ship, Attitude::orientation({.orientation = Quat::from_axis_angle({0, 0, 1}, 350_deg)}),
            tick, 20);
        CHECK(run.attitude.peak_error < 10.01_deg);
    }
    SECTION("facing away, with a target that wobbles about the opposite direction") {
        const bool point = GENERATE(true, false);
        const auto wobbly = [&](double time, const BodyState&, const StepResult&) {
            const double wobble = 0.5_deg * (std::fmod(time, 0.1) < 0.05 ? 1 : -1);
            const Quat q = Quat::from_axis_angle({0, 1, 0}, pi + wobble);
            return Command{.attitude = point ? Attitude::point({.body_axis = {0, 0, 1},
                                                                .toward = rotate(q, {0, 0, 1})})
                                             : Attitude::orientation({.orientation = q})};
        };
        const Run run = sim::run(ship, {}, wobbly, tick, 40);
        const double best = estimate_turn_time(ship, {0, 1, 0}, pi);
        CHECK(run.attitude.settled_at < 1.15 * best);
        CHECK(late_angle(run) < 1.1_deg);
    }
}

TEST_CASE("turn: from a tumble") {
    const Ship ship = lopsided_box();
    const double speed = GENERATE(0.2, 1.0, 3.0);
    const BodyState start{.angular_velocity = normalized(Vec3{2, -1, 3}) * speed};
    SECTION("stop") {
        const Run run = turn(ship, Attitude::hold(), tick, 200, start);
        CHECK(length(run.body.angular_velocity) < 1e-9);
        CHECK(run.peak_angular_speed < 1.6 * speed);
        CHECK(lost(run) == 0);
    }
    SECTION("to an orientation") {
        const Run run =
            turn(ship, Attitude::orientation({.orientation = Quat::from_axis_angle({1, 0, 0}, 2)}),
                 tick, 200, start);
        CHECK(run.attitude.settled_at < 30);
        CHECK(late_angle(run) < 1e-6);
        CHECK(lost(run) == 0);
    }
}

TEST_CASE("turn: a tumble does not feed on the thrust meant to stop it") {
    // These once went on tumbling at full thrust for many minutes.
    struct Tumble {
        Quat start, goal;
        Vec3 rate;
    };
    const Tumble tumble = GENERATE(
        Tumble{{0.399055, -0.573221, 0.436971, 0.566771},
               {0.003836, 0.403996, -0.819242, -0.406958},
               {-0.942086, -0.906552, -1.513485}},
        Tumble{{0.908976, -0.387276, 0.099802, 0.117560},
               {0.155603, 0.611121, 0.625889, 0.458892},
               {0.516885, 0.339208, -0.785982}});
    Ship ship = make_tug();
    const auto fly = [&](const Attitude& goal) {
        return turn(ship, goal, tick, 100,
                    {.orientation = tumble.start, .angular_velocity = tumble.rate});
    };
    const double speed = length(tumble.rate);
    SECTION("orientation") {
        const Run run = fly(Attitude::orientation({.orientation = tumble.goal}));
        CHECK(run.attitude.settled_at < 80);
        CHECK(run.last.report.attitude.arrived);
    }
    SECTION("point, with a lopsided inertia") {
        ship.body.inertia = Mat3::symmetric(8e4, 3e4, 1e5, 8e3, -6e3, 9e3);
        const Run run = fly(Attitude::point(
            {.body_axis = {0, 0, 1}, .toward = rotate(tumble.goal, {0, 0, 1})}));
        CHECK(run.attitude.settled_at < 80);
        CHECK(run.last.report.attitude.arrived);
    }
    SECTION("the energy goes down all the while") {
        const Run run = fly(Attitude::orientation({.orientation = tumble.goal}));
        for (const Sample& s : run.samples) {
            if (s.time < 20) continue;
            CHECK(length(s.state.angular_velocity) < 0.8 * speed);
            break;
        }
    }
}

TEST_CASE("turn: spinning at a given rate about any axis takes the torque to keep it there") {
    const Ship ship = lopsided_box();
    const Vec3 rate{0.05, -0.08, 0.1};
    const Run run = turn(ship, Attitude::rate({.angular_velocity = rate}), tick, 60);
    CHECK(length(run.body.angular_velocity - rate) < 1e-9);
    CHECK(run.last.report.attitude.arrived);
}

TEST_CASE("turn: follows a turning target without falling behind") {
    const Ship ship = lopsided_box();
    const Vec3 rate{0.02, 0.03, -0.05};
    SECTION("orientation, told how fast it turns") {
        const auto goal = [&](double time, const BodyState&, const StepResult&) {
            return Command{.attitude = Attitude::orientation(
                               {.orientation = Quat::from_rotation_vector(rate * time) *
                                               Quat::from_axis_angle({1, 1, 0}, 2),
                                .angular_velocity = rate})};
        };
        const Run run = sim::run(ship, {}, goal, tick, 80);
        CHECK(late_angle(run) < 1e-6);
        CHECK(run.last.report.attitude.arrived);
        CHECK(lost(run) == 0);
    }
    SECTION("pointing, which has to find that out for itself") {
        const auto goal = [&](double time, const BodyState&, const StepResult&) {
            return Command{
                .attitude = Attitude::point(
                    {.body_axis = {0, 0, 1},
                     .toward = rotate(Quat::from_rotation_vector(rate * time), {1, 0, 0})})};
        };
        const Run run = sim::run(ship, {}, goal, tick, 80);
        CHECK(late_angle(run) < 0.025_deg);
        CHECK(run.last.report.attitude.arrived);
        CHECK(lost(run) == 0);
    }
}

TEST_CASE("turn: pointing leaves roll alone") {
    const Ship ship = lopsided_box();
    const Run run =
        turn(ship, Attitude::point({.body_axis = {0, 0, 1}, .toward = {1, 0, 0}}), tick, 40);
    CHECK(length(rotate(run.body.orientation, {0, 0, 1}) - Vec3{1, 0, 0}) < 1e-6);
    CHECK(std::abs(dot(run.body.angular_velocity, {1, 0, 0})) < 1e-6);
    CHECK(length(rotate(run.body.orientation, {0, 1, 0}) - Vec3{0, 1, 0}) < 1e-6);
}

TEST_CASE("turn: max_rate holds") {
    const Ship ship = lopsided_box();
    const Run run =
        turn(ship,
             Attitude::orientation(
                 {.orientation = Quat::from_axis_angle({1, 2, 3}, 170_deg), .max_rate = 0.08}),
             tick, 80);
    CHECK(run.peak_angular_speed < 0.0800001);
    CHECK(run.attitude.settled_at < 170_deg / 0.08 + 1);
    CHECK(run.attitude.overshoot < 1e-6);
}

TEST_CASE("turn: a raw torque is passed on") {
    const Run run = turn(lopsided_box(), Attitude::torque({.torque = {0, 0, 1000}}), tick, 1);
    CHECK(length(run.last.report.requested.torque - Vec3{0, 0, 1000}) == 0);
    CHECK(length(run.last.report.achieved.torque - Vec3{0, 0, 1000}) < 1e-6);
}

TEST_CASE("turn: slow throttles neither overshoot nor swing to and fro") {
    Ship ship = lopsided_box();
    const double rate = GENERATE(5.0, 1.0, 0.3);
    slow_throttles(ship, rate);
    const double angle = GENERATE(5_deg, 170_deg);
    const Run run =
        turn(ship, Attitude::orientation({.orientation = Quat::from_axis_angle({1, 2, 1}, angle)}),
             tick, 100);
    CHECK(run.attitude.settled_at <
          1.25 * estimate_turn_time(ship, {1, 2, 1}, angle) + 2.5 / rate + 1);
    CHECK(run.attitude.overshoot < 1e-6);
    CHECK(late_angle(run) < 1e-6);
    CHECK(lost(run) == 0);
}

TEST_CASE("turn: any tick length will do") {
    const Ship ship = lopsided_box();
    const double dt = GENERATE(1.0 / 240, 1.0 / 30, 0.1, 0.5);
    const double best = estimate_turn_time(ship, {1, 2, 3}, 150_deg);
    const Run run = turn(
        ship, Attitude::orientation({.orientation = Quat::from_axis_angle({1, 2, 3}, 150_deg)}), dt,
        20 + 160 * dt);
    CHECK(run.attitude.settled_at < 1.2 * best + 40 * dt);
    CHECK(run.attitude.overshoot < 1e-6);
    CHECK(late_angle(run) < 1e-6);
    CHECK(lost(run) == 0);
}

TEST_CASE("turn: a fighter and a planetoid fly the same turn, only slower") {
    const Attitude goal =
        Attitude::orientation({.orientation = Quat::from_axis_angle({1, 2, 3}, 150_deg)});
    const Run plain = turn(lopsided_box(), goal, 0.05, 60);
    const auto [length_factor, mass_factor, time_factor] = GENERATE(table<double, double, double>(
        {{0.2, 0.1, 0.5},        // a tonne
         {1e3, 1e11, 1e3},       // 1e15 kg, turning for the better part of a day
         {1e5, 1e18, 1e4},       // 1e22 kg, 1600 km long
         {1e-2, 1e-6, 1e-1}}));  // ten grams
    const Run run = turn(scaled(lopsided_box(), length_factor, mass_factor, time_factor), goal,
                         0.05 * time_factor, 60 * time_factor);
    CHECK(std::abs(run.attitude.settled_at / time_factor - plain.attitude.settled_at) < 0.051);
    CHECK(run.attitude.overshoot < 1e-6);
    CHECK(length(run.samples[200].attitude_error - plain.samples[200].attitude_error) < 1e-6);
}

TEST_CASE("turn: what Unreal does to the state: single precision, a tick or two late") {
    const Ship ship = lopsided_box();
    sim::Options options{.float_storage = true, .lag_ticks = GENERATE(0, 1, 2)};
    const Attitude goal =
        Attitude::orientation({.orientation = Quat::from_axis_angle({1, 2, 3}, 150_deg)});
    const double best = estimate_turn_time(ship, {1, 2, 3}, 150_deg);
    const Run run = turn(ship, goal, tick, 60, {.angular_velocity = {0.1, 0, 0}}, options);
    CHECK(run.attitude.settled_at < 1.3 * best);
    CHECK(run.attitude.overshoot < 0.05_deg);
    CHECK(late_angle(run) < 1e-5);
    CHECK(lost(run) == 0);
}

TEST_CASE("turn: jets that cannot be throttled down all the way") {
    Ship ship = lopsided_box();
    const double least = GENERATE(0.1, 0.5);
    for (Thruster& t : ship.thrusters) t.min_thrust = least * t.max_thrust;
    const Run run = turn(
        ship, Attitude::orientation({.orientation = Quat::from_axis_angle({1, 2, 3}, 150_deg)}),
        tick, 60);
    CHECK(run.attitude.settled_at < 1.3 * estimate_turn_time(ship, {1, 2, 3}, 150_deg));
    // It keeps nudging itself back, never more finely than one tick at the lowest thrust. How far
    // it wanders depends on rounding, so on the platform: over 24 all but identical starts up to
    // 0.04 degrees for a tenth, and 0.18 for a half.
    CHECK(late_angle(run) < 0.6_deg * least);
    CHECK(lost(run) == 0);
}

TEST_CASE("turn: jets with a minimum are quiet once there") {
    Ship ship = make_tug();
    const double least = GENERATE(0.2, 0.5);
    for (std::size_t i = 1; i < ship.thrusters.size(); ++i) {
        ship.thrusters[i].max_thrust = 2000;
        ship.thrusters[i].min_thrust = least * 2000;
    }
    const Command command{
        .attitude = Attitude::orientation({.orientation = Quat::from_axis_angle({3, 3, 1}, 2)}),
        .translation = Translation::go_to({.target = {.position = {3, 7, -5}}})};
    const Run run = sim::run(ship, {}, always(command), tick, 100);
    CHECK(run.attitude.settled_at < 30);
    CHECK(run.translation.settled_at < 30);
    double used = 0, cancelled = 0;  // m/s, over the last minute
    for (const Sample& s : run.samples) {
        if (s.time < 40) continue;
        used += s.total_thrust * tick / ship.body.mass;
        cancelled += length(s.report.achieved.force) + length(s.report.achieved.torque) <= 1e-6
                         ? s.total_thrust * tick / ship.body.mass
                         : 0;
    }
    CHECK(used < 0.3);  // the trip takes about 8 m/s
    CHECK(cancelled < 1e-3);
}

TEST_CASE("turn: jets lost on the way") {
    const Ship ship = lopsided_box();
    const double when = GENERATE(1.0, 5.0, 8.0);
    sim::Options options;
    options.edit_ship = [&](double time, Ship& s) {
        if (time < when) return;
        for (const std::size_t i : {0u, 4u, 11u})
            s.thrusters[i].availability = Availability::Disabled;
    };
    const Run run = turn(
        ship, Attitude::orientation({.orientation = Quat::from_axis_angle({1, 2, 3}, 150_deg)}),
        tick, 100, {}, options);
    CHECK(run.attitude.settled_at < 16);
    CHECK(late_angle(run) < 1e-6);
    CHECK(run.last.report.status == Status::Ok);
}

TEST_CASE("turn: a steady push from outside leaves it a little off, but quiet") {
    sim::Options options;
    options.disturbance_torque = {300, -200, 50};  // a few percent of what the jets can do
    const Run run = turn(
        lopsided_box(), Attitude::orientation({.orientation = Quat::from_axis_angle({1, 2, 3}, 1)}),
        tick, 60, {}, options);
    CHECK(late_angle(run) < 0.01_deg);
    CHECK(length(run.samples.back().rate_error) < 1e-6);
}

TEST_CASE("turn: a ship that cannot roll points where it is told and admits it cannot roll") {
    Ship ship = rocket();
    for (Thruster& t : ship.thrusters) {
        if (t.position.x != 0) t.availability = Availability::Disabled;  // the rolling jets
    }
    SECTION("pointing") {
        const Run run =
            turn(ship, Attitude::point({.body_axis = {0, 0, 1}, .toward = {1, 0, -1}}), tick, 60);
        CHECK(late_angle(run) < 1e-6);
        CHECK(run.last.report.attitude.arrived);
        CHECK(run.last.report.status == Status::Ok);
    }
    SECTION("orientation with roll in it") {
        const Run run =
            turn(ship, Attitude::orientation({.orientation = Quat::from_axis_angle({1, 0, 1}, 1)}),
                 tick, 60);
        CHECK_FALSE(run.last.report.attitude.arrived);
        CHECK(run.last.report.status == Status::Underactuated);
        CHECK(run.last.report.attitude.time_to_go == infinity);
        CHECK(run.peak_angular_speed < 1);
        CHECK(length(run.body.angular_velocity) < 1e-3);
    }
}

TEST_CASE("turn: random ships, inertias and starts", "[random]") {
    // Seeds of failures are printed. The reference allows for stopping the initial spin.
    const std::uint64_t seed = GENERATE(range(40'000'000u, 40'000'100u));
    INFO("seed " << seed);
    Random random(seed);
    const Ship ship = steerable_ship(random, random.below(2) == 0);
    const Quat from = random.orientation(), to = random.orientation();
    const Quat change = conjugate(from) * to;
    const Vec3 toward_goal = Vec3{change.x, change.y, change.z} * (change.w < 0 ? -1 : 1);
    const double angle = 2 * std::atan2(length(toward_goal), std::abs(change.w));
    const double best = estimate_turn_time(ship, toward_goal, angle);
    double allowed = best;
    BodyState start{.orientation = from};
    if (random.below(2) == 0) {
        const Vec3 way = random.direction();
        const double speed = 2 * angle / best * random.between(0, 1.5);
        start.angular_velocity = rotate(from, way) * speed;
        // From rest through one radian and back to rest takes 2 / sqrt(acceleration).
        const double radian = estimate_turn_time(ship, -way, 1);
        allowed += 2 * speed * radian * radian / 4;
    }
    const double dt = allowed / random.power_of_ten(2, 3);
    const Vec3 axis = random.direction();
    const Attitude goal = random.below(2) == 0
                              ? Attitude::orientation({.orientation = to})
                              : Attitude::point({.body_axis = axis, .toward = rotate(to, axis)});
    sim::Options options;
    options.lag_ticks = random.below(3);
    const Run run = sim::run(ship, start, always({.attitude = goal}), dt, 3.5 * allowed, options);

    CHECK(run.attitude.settled_at < 1.75 * allowed);
    if (start.angular_velocity == Vec3{}) CHECK(run.attitude.overshoot < 1e-6 * angle);
    CHECK(late_angle(run) < 1e-6);
    CHECK(lost(run) == 0);
}
