// Travelling with the attitude under separate command, flown in closed loop.
#include <catch2/catch_approx.hpp>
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

int lost(const Run& run) { return lost_arrivals(run, &Report::translation); }
double late_distance(const Run& run) { return late_error(run, &Sample::position_error); }
double late_speed(const Run& run) { return late_error(run, &Sample::velocity_error); }

// 0.4 m/s² along the axes, and about 5 seconds for a quarter turn.
Ship box() { return box_ship(5'000, {2, 2, 3}, 500, Mat3::diagonal(2.5e4, 2e4, 1.5e4)); }

// From rest to rest at full thrust, half the way speeding up.
double fastest_trip(const Ship& ship, Vec3 way) {
    const double push = authority(ship, {.force = normalized(way) * ship.body.mass}).scale;
    return 2 * std::sqrt(length(way) / push);
}

Command stop_at(Vec3 place) {
    return {.attitude = Attitude::hold(),
            .translation = Translation::go_to({.target = {.position = place}})};
}

}  // namespace

TEST_CASE("travel: to a fixed point and stop there") {
    const Ship ship = box();
    const Vec3 way =
        GENERATE(Vec3{0, 0, 200}, Vec3{-30, 0, 0}, Vec3{40, -70, 110}, Vec3{0, 0.5, 0});
    const double best = fastest_trip(ship, way);
    const Run run =
        sim::run(ship, {},
                 always({.attitude = Attitude::hold(),
                         .translation = Translation::go_to({.target = {.position = way}})}),
                 tick, 2.5 * best + 5);
    CHECK(run.translation.settled_at < 1.1 * best + 2);
    CHECK(run.translation.overshoot < 1e-6);
    CHECK(run.translation.sideways < 1e-6);
    CHECK(run.last.report.translation.arrived);
    CHECK(lost(run) == 0);
    CHECK(run.last.report.status == Status::Ok);
}

TEST_CASE("travel: priority decides how much is kept back for turning, not whether it arrives") {
    Ship ship = box();
    ship.settings.priority =
        GENERATE(Priority::TorqueFirst, Priority::ForceFirst, Priority::Balanced);
    const Command command{
        .attitude = Attitude::orientation({.orientation = Quat::from_axis_angle({1, 2, 3}, 2)}),
        .translation = Translation::go_to({.target = {.position = {40, -70, 110}}})};
    const Run run = sim::run(ship, {}, always(command), tick, 80);
    CHECK(run.translation.overshoot < 1e-6);
    CHECK(late_distance(run) < 1e-6);
    CHECK(late_error(run, &Sample::attitude_error) < 1e-6);
    CHECK(run.translation.settled_at < 1.2 * fastest_trip(ship, {40, -70, 110}));
    CHECK(run.attitude.settled_at < 2.5 * estimate_turn_time(ship, {1, 2, 3}, 2));
    CHECK(lost(run) == 0);
}

TEST_CASE("travel: a hair along the nose does not keep the side jets from pushing") {
    // Nothing on this freighter pushes it backwards. Now and then during the turn to its heading
    // the way asked for is a hair out of reach, and it used to wait for minutes then.
    const Ship hull = stone_hull(300, 40, 120, 0.5);
    Ship ship{.body = hull.body, .settings = {.priority = Priority::ForceFirst}};
    for (std::size_t i = 0; i < hull.thrusters.size(); ++i) {
        const Thruster& jet = hull.thrusters[i];
        if (i == 0 || jet.direction.z == 0) ship.thrusters.push_back(jet);
    }
    Random random(GENERATE(48u, 99u, 231u));
    const double speed = random.between(1, 30);
    const Vec3 start = random.direction() * speed;
    const double more = random.between(0.5, 20);
    const Vec3 change = random.direction() * more;
    const Attitude heading = Attitude::orientation({.orientation = random.orientation()});
    const BodyState before{.orientation = random.orientation(), .velocity = start};
    const Command command{
        .attitude = Attitude::automatic({.preferred = heading}),
        .translation =
            Translation::velocity({.velocity = start + change, .velocity_tolerance = 0.02})};
    // Turn to the burn and back, with a turn to spare.
    const double plan = 3 * estimate_turn_time(ship, {1, 0, 0}, pi) + length(change) / 0.5;
    const Run run = sim::run(ship, before, always(command), 0.1, 2 * plan);
    CHECK(run.attitude.settled_at < 0.8 * plan);
    CHECK(run.translation.settled_at < 0.8 * plan);
}

TEST_CASE("travel: jets with a minimum do not fight each other to keep up with a gentle target") {
    // Station keeping beside something that turns or speeds up slowly calls for less than the jets
    // can give. They have to fire now and then, not all the time against each other.
    const bool freighter = GENERATE(false, true);
    const double least = GENERATE(0.02, 0.1);   // of a jet's thrust
    const double needed = GENERATE(0.01, 0.03);  // of what the side jets can do
    CAPTURE(freighter, least, needed);
    Ship ship = freighter ? stone_hull(300, 40, 120, 0.5) : make_tug();
    for (std::size_t i = 1; i < ship.thrusters.size(); ++i) {
        ship.thrusters[i].min_thrust = least * ship.thrusters[i].max_thrust;
    }
    const Vec3 speeding_up =
        normalized(Vec3{1, 0.4, 0.1}) *
        (needed * authority(ship, {.force = {ship.body.mass, 0, 0}}).scale);
    const auto keep_up = [&](double time, const BodyState&, const StepResult&) {
        const TargetPoint target{.position = speeding_up * (time * time / 2),
                                 .velocity = speeding_up * time,
                                 .acceleration = speeding_up};
        return Command{.attitude = Attitude::hold(),
                       .translation = Translation::go_to({.target = target})};
    };
    const double time = freighter ? 150 : 30;
    const Run run = sim::run(ship, {}, keep_up, freighter ? 0.1 : tick, time);
    CHECK(run.impulse < 6 * ship.body.mass * length(speeding_up) * time);
    CHECK(run.last.report.translation.arrived);
    CHECK(run.translation.peak_error < 0.1);
}

TEST_CASE("travel: does not count on an engine to brake more gently than it can") {
    // Only a fraction of the main engine's thrust is of use here: the jets have to balance it.
    Ship ship = make_tug();
    ship.thrusters[0].min_thrust = GENERATE(0.02, 0.1, 0.4) * ship.thrusters[0].max_thrust;
    const double distance = GENERATE(30.0, 300.0);
    const Vec3 way = normalized(Vec3{0.3, 0.35, -1}) * distance;
    const Run run =
        sim::run(ship, {},
                 always({.attitude = Attitude::hold(),
                         .translation = Translation::go_to({.target = {.position = way}})}),
                 tick, 0.5 * distance + 60);
    CHECK(run.translation.overshoot < 0.1);
    CHECK(run.translation.settled_at < 0.4 * distance + 40);
    CHECK(run.last.report.translation.arrived);
}

TEST_CASE("travel: time_to_go allows for drifting sideways") {
    const Ship ship = make_tug();
    const BodyState start{.velocity = {GENERATE(0.0, 2.0, 5.0, 10.0), 0, 0}};
    const Run run =
        sim::run(ship, start,
                 always({.attitude = Attitude::hold(),
                         .translation = Translation::go_to({.target = {.position = {0, 0, 100}}})}),
                 tick, 450);
    const double said = run.samples[0].report.translation.time_to_go;
    CHECK(said > 0.8 * run.translation.reported_arrival_at);
    CHECK(said < 1.2 * run.translation.reported_arrival_at);
}

TEST_CASE("travel: starting off fast and in the wrong direction") {
    const Ship ship = box();
    const Vec3 velocity = GENERATE(Vec3{0, 0, -8}, Vec3{5, 5, 0}, Vec3{0, 0, 9});
    const Run run =
        sim::run(ship, {.velocity = velocity},
                 always({.attitude = Attitude::hold(),
                         .translation = Translation::go_to({.target = {.position = {0, 0, 60}}})}),
                 tick, 150);
    CHECK(run.translation.settled_at < 65);
    CHECK(late_distance(run) < 1e-6);
    CHECK(lost(run) == 0);
}

TEST_CASE("travel: braking that is much weaker than speeding up is planned for") {
    // Four engines push forward. Only the small jets can slow it down.
    Ship ship = box();
    for (const double x : {-1.0, 1.0}) {
        for (const double y : {-1.0, 1.0}) {
            ship.thrusters.push_back(
                {.position = {x, y, -3}, .direction = {0, 0, 1}, .max_thrust = 10'000});
        }
    }
    const Run run =
        sim::run(ship, {},
                 always({.attitude = Attitude::hold(),
                         .translation = Translation::go_to({.target = {.position = {0, 0, 300}}})}),
                 tick, 100);
    // Nearly all of the way is spent braking at 0.4 m/s².
    CHECK(run.translation.settled_at < 1.3 * std::sqrt(2 * 300 / 0.4));
    CHECK(run.translation.overshoot < 1e-6);
}

TEST_CASE("travel: max_speed is relative to the target") {
    const Ship ship = box();
    const Vec3 drift{30, 0, 0};
    const auto goal = [&](double time, const BodyState&, const StepResult&) {
        return Command{
            .attitude = Attitude::hold(),
            .translation = Translation::go_to(
                {.target = {.position = Vec3{0, 100, 50} + drift * time, .velocity = drift},
                 .max_speed = 4})};
    };
    const Run run = sim::run(ship, {.velocity = drift}, goal, tick, 80);
    double fastest = 0;
    for (const Sample& s : run.samples)
        fastest = std::max(fastest, length(s.state.velocity - drift));
    CHECK(fastest < 4.0001);
    CHECK(run.translation.settled_at < length(Vec3{0, 100, 50}) / 4 + 13);
    CHECK(run.translation.overshoot < 1e-6);
}

TEST_CASE("travel: to a target that moves or speeds up") {
    const Ship ship = box();
    const sim::Target target{.start = {.position = {50, 30, 0}, .velocity = {0, 12, -3}},
                             .acceleration = GENERATE(Vec3{}, Vec3{0.05, 0, 0.05})};
    const auto goal = [&](double time, const BodyState&, const StepResult&) {
        const BodyState t = target.at(time);
        return Command{
            .attitude = Attitude::hold(),
            .translation = Translation::go_to({.target = {.position = t.position,
                                                          .velocity = t.velocity,
                                                          .acceleration = target.acceleration}})};
    };
    const Run run = sim::run(ship, {}, goal, tick, 200);
    CHECK(run.translation.settled_at < 95);
    CHECK(late_distance(run) < 1e-6);
    CHECK(run.last.report.translation.arrived);
    CHECK(lost(run) == 0);
}

TEST_CASE("travel: a point on the hull goes to the target while the ship turns") {
    const Ship ship = box();
    const Vec3 port{1, -2, 5};
    const Command command{
        .attitude =
            Attitude::orientation({.orientation = Quat::from_axis_angle({1, 0, 1}, 170_deg)}),
        .translation =
            Translation::go_to({.target = {.position = {40, 10, -20}}, .control_point = port})};
    const Run run = sim::run(ship, {}, always(command), tick, 60);
    const Vec3 there =
        run.last.report.translation.arrived
            ? run.samples.back().state.position + rotate(run.samples.back().state.orientation, port)
            : Vec3{};
    CHECK(length(there - Vec3{40, 10, -20}) < 1e-6);
    CHECK(run.translation.settled_at < 27);
    CHECK(lost(run) == 0);
}

TEST_CASE("travel: a steady spin about a point far off the centre of mass") {
    // The hull has to go round in circles to keep that point where it is.
    const Ship ship = box();
    const Vec3 rate{0, 0, 0.15};
    const Command command{.attitude = Attitude::rate({.angular_velocity = rate}),
                          .translation = Translation::go_to(
                              {.target = {.position = {5, 0, 0}}, .control_point = Vec3{6, 0, 0}})};
    const Run run = sim::run(ship, {}, always(command), tick, 80);
    CHECK(late_distance(run) < 1e-6);
    CHECK(run.last.report.translation.arrived);
    CHECK(lost(run) == 0);
}

TEST_CASE("travel: the docking example") {
    const Ship tug = make_tug();
    const Vec3 my_port{0, 0, 5}, station_port{0, 40, 0};
    const double spin = GENERATE(0.0, 0.01);
    const sim::Target station{.start = {.position = {150, 0, 0}, .angular_velocity = {0, 0, spin}}};
    const auto goal = [&](double time, const BodyState& self, const StepResult&) {
        const TargetPoint port = guidance::point_on(station.at(time), station_port);
        return Command{.attitude = guidance::point_at(self, {0, 0, 1}, station.at(time).position),
                       .translation = Translation::go_to(
                           {.target = port, .control_point = my_port, .max_speed = 20})};
    };
    const Run run = sim::run(tug, {}, goal, tick, 150);
    CHECK(run.translation.settled_at < 80);
    CHECK(run.translation.overshoot < 1e-6);
    CHECK(late_distance(run) < 1e-6);
    CHECK(late_speed(run) < 1e-6);
    CHECK(run.last.report.translation.arrived);
    CHECK(run.last.report.attitude.arrived);
    CHECK(lost(run) == 0);
}

TEST_CASE("travel: a new velocity is reached along a straight line") {
    const Ship ship = box();
    const Vec3 velocity{3, -2, 8};
    const Run run = sim::run(ship, {},
                             always({.attitude = Attitude::hold(),
                                     .translation = Translation::velocity({.velocity = velocity})}),
                             tick, 60);
    CHECK(run.translation.settled_at < 1.05 * estimate_velocity_change_time(ship, velocity) + 0.5);
    CHECK(run.translation.sideways < 1e-6);
    CHECK(run.translation.overshoot < 1e-6);
    CHECK(late_speed(run) < 1e-9);
    CHECK(lost(run) == 0);
}

TEST_CASE("travel: matching the velocity of something that speeds up") {
    const Vec3 push{0.1, 0, -0.05};
    const auto goal = [&](double time, const BodyState&, const StepResult&) {
        return Command{
            .attitude = Attitude::hold(),
            .translation = Translation::match(
                {.target = {.velocity = Vec3{1, 2, 3} + push * time, .acceleration = push}})};
    };
    const Run run = sim::run(box(), {}, goal, tick, 60);
    CHECK(run.translation.settled_at < 8);
    CHECK(late_speed(run) < 1e-9);
    CHECK(lost(run) == 0);
}

TEST_CASE("travel: a raw force is passed on") {
    const Run run = sim::run(
        box(), {}, always({.translation = Translation::force({.force = {0, 500, 0}})}), tick, 1);
    CHECK(length(run.last.report.requested.force - Vec3{0, 500, 0}) == 0);
    CHECK(length(run.last.report.achieved.force - Vec3{0, 500, 0}) < 1e-6);
    CHECK(length(run.last.report.achieved.torque) < 1e-6);
}

TEST_CASE("travel: slow throttles do not overshoot") {
    Ship ship = box();
    const double rate = GENERATE(2.0, 0.5, 0.2);
    slow_throttles(ship, rate);
    const Vec3 way{0, 30, 100};
    const Run run =
        sim::run(ship, {},
                 always({.attitude = Attitude::hold(),
                         .translation = Translation::go_to({.target = {.position = way}})}),
                 tick, 200);
    CHECK(run.translation.overshoot < 1e-6);
    CHECK(run.translation.settled_at < 1.2 * fastest_trip(ship, way) + 4 / rate);
    CHECK(lost(run) == 0);
}

TEST_CASE("travel: any tick length will do") {
    const Ship ship = box();
    const double dt = GENERATE(1.0 / 240, 1.0 / 30, 0.1, 0.5);
    const Vec3 way{40, -70, 110};
    const Run run =
        sim::run(ship, {},
                 always({.attitude = Attitude::hold(),
                         .translation = Translation::go_to({.target = {.position = way}})}),
                 dt, 60 + 80 * dt);
    CHECK(run.translation.settled_at < 1.2 * fastest_trip(ship, way) + 50 * dt);
    CHECK(run.translation.overshoot < 1e-6);
    CHECK(lost(run) == 0);
}

TEST_CASE("travel: a gram and a planetoid fly the same trip") {
    const auto command = [](double size, double time) {
        return Command{
            .attitude = Attitude::orientation({.orientation = Quat::from_axis_angle({1, 2, 3}, 2)}),
            .translation = Translation::go_to({.target = {.position = Vec3{40, -70, 110} * size},
                                               .control_point = Vec3{1, 1, 5} * size,
                                               .position_tolerance = 0.1 * size,
                                               .velocity_tolerance = 0.01 * size / time})};
    };
    const Run plain = sim::run(box(), {}, always(command(1, 1)), 0.05, 80);
    const auto [size, mass, time] = GENERATE(
        table<double, double, double>({{1e-2, 2e-7, 0.1}, {1e4, 2e11, 1e3}, {1e6, 1e18, 1e4}}));
    const Run run = sim::run(scaled(box(), size, mass, time), {}, always(command(size, time)),
                             0.05 * time, 80 * time);
    CHECK(std::abs(run.translation.settled_at / time - plain.translation.settled_at) < 0.051);
    CHECK(run.translation.overshoot <= plain.translation.overshoot * size + 1e-3 * size);
    CHECK(length(run.samples[300].position_error * (1 / size) - plain.samples[300].position_error) <
          1e-5);
}

TEST_CASE("travel: what Unreal does to the state: single precision, a tick or two late") {
    const sim::Options options{.float_storage = true, .lag_ticks = GENERATE(0, 1, 2)};
    const Command command{
        .attitude = Attitude::orientation({.orientation = Quat::from_axis_angle({1, 2, 3}, 2)}),
        .translation = Translation::go_to(
            {.target = {.position = {40, -70, 110}}, .control_point = Vec3{0, 0, 3}})};
    const Run run = sim::run(box(), {}, always(command), tick, 80, options);
    CHECK(run.translation.settled_at < 1.2 * fastest_trip(box(), {40, -70, 110}));
    CHECK(late_distance(run) < 1e-4);
    CHECK(lost(run) == 0);
}

TEST_CASE("travel: jets lost on the way") {
    const Ship ship = box();
    const double when = GENERATE(3.0, 15.0, 25.0);
    sim::Options options;
    options.edit_ship = [&](double time, Ship& s) {
        if (time < when) return;
        for (const std::size_t i : {1u, 8u, 15u})
            s.thrusters[i].availability = Availability::Disabled;
    };
    const Vec3 way{40, -70, 110};
    const Run run =
        sim::run(ship, {},
                 always({.attitude = Attitude::hold(),
                         .translation = Translation::go_to({.target = {.position = way}})}),
                 tick, 150, options);
    CHECK(run.translation.settled_at < 1.3 * fastest_trip(ship, way));
    CHECK(late_distance(run) < 1e-6);
    CHECK(late_error(run, &Sample::attitude_error) < 1e-6);
}

TEST_CASE("travel: a centre of mass far off the middle") {
    Ship ship = box();
    ship.body.center_of_mass = {1, -0.8, 1.5};
    const Vec3 way{40, -70, 110};
    const Run run =
        sim::run(ship, {},
                 always({.attitude = Attitude::hold(),
                         .translation = Translation::go_to({.target = {.position = way}})}),
                 tick, 150);
    CHECK(run.translation.settled_at < 1.2 * fastest_trip(ship, way));
    CHECK(run.translation.overshoot < 1e-6);
    CHECK(late_error(run, &Sample::attitude_error) < 1e-6);
}

TEST_CASE("travel: a mass that is not what the library was told") {
    const double factor = GENERATE(0.7, 1.15, 1.4);
    MassProperties real = box().body;
    real.mass *= factor;
    for (double& m : real.inertia.m) m *= factor;
    const Run run = sim::run(
        box(), {},
        always({.attitude = Attitude::hold(),
                .translation = Translation::go_to({.target = {.position = {40, -70, 110}}})}),
        tick, 150, {.true_body = real});
    // Up to 1 / Settings::authority_margin too heavy it still stops in time. Beyond that it goes
    // past a little and comes back.
    CHECK(run.translation.overshoot < (factor < 1.2 ? 1e-6 : 5));
    CHECK(run.translation.settled_at < 50);
    CHECK(lost(run) == 0);
}

TEST_CASE("travel: a push from outside that nobody mentioned") {
    sim::Options options;
    options.acceleration = {0.01, 0, -0.01};
    const Run run = sim::run(
        box(), {},
        always({.attitude = Attitude::hold(),
                .translation = Translation::go_to({.target = {.position = {40, -70, 110}}})}),
        tick, 100, options);
    // It ends up a little off, at rest.
    CHECK(late_distance(run) < 0.01);
    CHECK(late_speed(run) < 1e-6);
    CHECK(run.last.report.translation.arrived);
}

TEST_CASE("travel: a target that speeds up faster than the ship can is reported") {
    const Ship ship = box();
    const Vec3 away{0, 0, GENERATE(0.3, 1.0)};  // m/s². The ship has 0.4 m/s².
    const bool go = GENERATE(true, false);
    const auto goal = [&](double time, const BodyState&, const StepResult&) {
        const TargetPoint target{.position = Vec3{0, 0, 20} + away * (time * time / 2),
                                 .velocity = away * time,
                                 .acceleration = away};
        return Command{.attitude = Attitude::hold(),
                       .translation = go ? Translation::go_to({.target = target})
                                         : Translation::match({.target = target})};
    };
    const Run run = sim::run(ship, {}, goal, tick, 60);
    const bool can_follow = length(away) < 0.4;
    CHECK(run.last.report.translation.arrived == can_follow);
    CHECK(run.last.report.status == (can_follow ? Status::Ok : Status::Saturated));
    CHECK(std::isfinite(run.last.report.translation.time_to_go) == can_follow);
}

TEST_CASE("travel: what the ship cannot do it admits, and does the rest") {
    const Ship ship = rocket();  // no way to brake or go back along z
    SECTION("sideways works") {
        const Run run = sim::run(
            ship, {},
            always({.attitude = Attitude::hold(),
                    .translation = Translation::go_to({.target = {.position = {20, -10, 0}}})}),
            tick, 100);
        CHECK(late_distance(run) < 1e-6);
        CHECK(run.last.report.status == Status::Ok);
    }
    SECTION("forward it could not stop") {
        const Run run = sim::run(
            ship, {},
            always({.attitude = Attitude::hold(),
                    .translation = Translation::go_to({.target = {.position = {0, 0, 50}}})}),
            tick, 60);
        CHECK(late_speed(run) < 1e-6);
        CHECK_FALSE(run.last.report.translation.arrived);
        CHECK(run.last.report.status == Status::Underactuated);
        CHECK(run.last.report.translation.time_to_go == infinity);
    }
    SECTION("no thrusters at all") {
        Ship hulk = ship;
        hulk.thrusters.clear();
        const Run run = sim::run(
            hulk, {},
            always({.attitude =
                        Attitude::orientation({.orientation = Quat::from_axis_angle({1, 0, 0}, 1)}),
                    .translation = Translation::go_to({.target = {.position = {0, 0, 50}}})}),
            tick, 1);
        CHECK(run.last.report.status == Status::Underactuated);
    }
}

// The spin carries them a long way round before it stops. They must count on what they can do in
// the attitude they end up in, not in the one they have now.
TEST_CASE("travel: rounding errors in the thrusters' directions neither stop it nor cost fuel") {
    for (unsigned seed = 0; seed < 5; ++seed) {
        CAPTURE(seed);
        Random random(seed);
        const Quat angle = random.orientation();
        const Priority priority = static_cast<Priority>(seed % 3);

        // Nothing pushes back along x. The ship goes the rest of the way all the same.
        Ship ship = built_at_an_angle(angle, true);
        ship.settings.priority = priority;
        Run run = sim::run(ship, {}, always(stop_at({200, 20, 5})), 0.05, 100);
        CHECK(std::abs(run.body.position.x) < 1e-3);
        CHECK(std::abs(run.body.position.y - 20) < 1e-3);
        CHECK(std::abs(run.body.position.z - 5) < 1e-3);

        // Nor can it stop this. It must not burn everything it has for a crooked jet's 1e-5 N.
        Ship exact = built_at_an_angle(angle, false);
        exact.settings.priority = priority;
        const auto stop = always({.attitude = Attitude::hold(),
                                  .translation = Translation::velocity({})});
        const BodyState coasting{.velocity = {20, 0.5, 0}};
        const double needed = sim::run(exact, coasting, stop, 0.05, 60).impulse;
        run = sim::run(ship, coasting, stop, 0.05, 60);
        CHECK(length(Vec3{0, run.body.velocity.y, run.body.velocity.z}) < 1e-6);
        CHECK(run.impulse < 1.5 * needed);

        // With jets to brake, it can do everything.
        ship = built_at_an_angle(angle, true, true);
        ship.settings.priority = priority;
        exact = built_at_an_angle(angle, false, true);
        exact.settings.priority = priority;
        const auto there = always(stop_at({0, 20, 5}));
        CHECK(sim::run(ship, {}, there, 0.05, 100).impulse <
              1.2 * sim::run(exact, {}, there, 0.05, 100).impulse);
    }
}

TEST_CASE("travel: a hull point that a long turn brings to its place is not there yet") {
    // The middle of the ship hardly has to move, or not at all.
    struct Case {
        Ship ship;
        double bow, dt, tolerance;
    };
    const double mass = 2.5e14, across = mass * 3.4e7;
    const Case cases[] = {
        {box_ship(4e5, {20, 4, 4}, 2e4, Mat3::diagonal(4e6, 5e7, 5e7)), 20, tick, 0.05},
        {box_ship(mass, {1e4, 2e3, 2e3}, 1.2e12, Mat3::diagonal(across / 10, across, across)), 1e4,
         0.5, 1}};
    for (const auto& [ship, bow, dt, tolerance] : cases) {
        for (const double off : {0.0, 0.005}) {
            CAPTURE(bow, off);
            const Quat turned = Quat::from_axis_angle({0, 0, 1}, pi / 2);
            const Command dock{
                .attitude = Attitude::orientation({.orientation = turned, .tolerance = 2e-4}),
                .translation = Translation::go_to({.target = {.position = {bow * off, bow, 0}},
                                                   .control_point = Vec3{bow, 0, 0},
                                                   .position_tolerance = tolerance,
                                                   .velocity_tolerance = 0.02})};
            const double allowed = 3600 * dt;
            const Run run = sim::run(ship, {}, always(dock), dt, allowed);
            const double there = run.translation.reported_arrival_at;
            REQUIRE(there < allowed);
            int gave_up = 0, too_soon = 0;
            for (const Sample& sample : run.samples) {
                const double left = there - sample.time;
                if (left <= 0) break;
                gave_up += sample.report.status == Status::Underactuated;
                too_soon += sample.report.translation.time_to_go < 0.5 * left - 5 * dt;
            }
            CHECK(gave_up == 0);
            CHECK(too_soon == 0);
        }
    }
}

TEST_CASE("travel: time_to_go counts on the end of a turn being gentle") {
    const double mass = 4e5;
    const Ship ship = box_ship(mass, {20, 4, 4}, 2e4, Mat3::diagonal(4e6, 5e7, 5e7));
    const Vec3 bow{20, 0, 0};
    const Quat turned = Quat::from_axis_angle({0, 0, 1}, pi / 2);
    const Run run = sim::run(
        ship, {},
        always({.attitude = Attitude::orientation({.orientation = turned, .tolerance = 2e-4}),
                .translation = Translation::go_to({.target = {.position = rotate(turned, bow)},
                                                   .control_point = bow,
                                                   .position_tolerance = 0.05,
                                                   .velocity_tolerance = 0.02})}),
        tick, 60);
    const double turn_done = run.attitude.reported_arrival_at;
    const double there = run.translation.reported_arrival_at;
    REQUIRE(there < 60);
    double worst_turn = 0, worst_trip = 0;
    for (const Sample& s : run.samples) {
        if (s.time < turn_done) {
            worst_turn = std::fmax(
                worst_turn, std::abs(s.report.attitude.time_to_go - (turn_done - s.time)));
        }
        if (s.time < there) {
            worst_trip = std::fmax(
                worst_trip, std::abs(s.report.translation.time_to_go - (there - s.time)));
        }
    }
    CHECK(worst_turn < 0.02 * turn_done);
    CHECK(worst_trip < 0.05 * there);
}

TEST_CASE("travel: a looser tolerance does not make a big ship much later") {
    // 10 km and 1 mm/s². Closing in ever more gently would take hours.
    const double length = 1e4, width = 2e3, mass = 2700 * length * width * width;
    const double across = mass * (length * length + width * width) / 12;
    const Ship ship = box_ship(mass, {length / 2, width / 2, width / 2}, mass * 1e-3 / 4,
                               Mat3::diagonal(mass * width * width / 6, across, across));
    const auto fly = [&](double tolerance) {
        return sim::run(ship, {},
                        always({.attitude = Attitude::hold(),
                                .translation =
                                    Translation::go_to({.target = {.position = {0, 0, 2e4}},
                                                        .position_tolerance = tolerance})}),
                        2, 16'000);
    };
    const double strict = fly(0.1).translation.reported_arrival_at;
    const Run loose = fly(GENERATE(10.0, 1000.0));
    const double there = loose.translation.reported_arrival_at;
    CHECK(there < 1.15 * strict);
    CHECK(loose.translation.overshoot < 1e-6);
    CHECK(loose.samples[1].report.translation.time_to_go == Catch::Approx(there).epsilon(0.05));
}

TEST_CASE("travel: random ships that are told to stop spinning", "[random]") {
    // The single ones used to shoot far past the target.
    const std::uint64_t seed =
        GENERATE(range(41'100'000u, 41'100'020u), 41'100'105u, 41'100'181u, 41'100'419u,
                 41'100'500u, 41'100'581u, 41'100'643u, 41'100'782u, 41'100'831u);
    INFO("seed " << seed);
    Random random(seed);
    Ship ship = steerable_ship(random, true);
    ship.settings.priority = Priority::Balanced;
    const double push = of_axes(analyze(ship).linear_acceleration).strongest;
    const double turning = estimate_turn_time(ship, random.direction(), pi);
    const double distance = push * turning * turning * random.power_of_ten(-1, 0.5);
    const BodyState start{.orientation = random.orientation(),
                          .angular_velocity = random.vector(1, 3) * (pi / turning)};
    const Command command{
        .attitude = Attitude::hold(),
        .translation = Translation::go_to({.target = {.position = random.direction() * distance},
                                           .position_tolerance = 1e-3 * distance,
                                           .velocity_tolerance = 1e-3 * distance / turning})};
    const double weakest = of_axes(analyze(ship).linear_acceleration).weakest;
    const double allowed = 6 * turning + 3 * std::sqrt(2 * distance / weakest);
    const Run run = sim::run(ship, start, always(command), turning / 100, allowed);
    CHECK(run.translation.settled_at < allowed);
    CHECK(run.translation.overshoot < 0.5 * distance);
    CHECK(lost(run) == 0);
}

TEST_CASE("travel: random ships and trips", "[random]") {
    const std::uint64_t seed = GENERATE(range(41'000'000u, 41'000'100u));
    INFO("seed " << seed);
    Random random(seed);
    const Ship ship = steerable_ship(random, random.below(3) == 0);
    const double size = size_of(ship);
    const double push = of_axes(analyze(ship).linear_acceleration).weakest;
    const double turning = estimate_turn_time(ship, random.direction(), pi);
    const double distance = size * random.power_of_ten(-0.5, 3);
    // The weakest axis at full thrust, and time for a turn. A diagonal may be weaker still.
    const double allowed = 2 * std::sqrt(2 * distance / push) + turning;
    const double speed = distance / allowed;
    const Vec3 drift = random.below(2) == 0 ? Vec3{} : random.vector(0, 5) * speed;
    BodyState start{.orientation = random.orientation(), .velocity = drift};
    const bool at_rest = random.below(2) == 0;
    if (!at_rest) start.velocity = drift + random.vector(0, 2) * speed;
    const Vec3 goal = random.direction() * distance;
    const Attitude attitude = random.below(2) == 0
                                  ? Attitude::hold()
                                  : Attitude::orientation({.orientation = random.orientation()});
    const Vec3 port = ship.body.center_of_mass + random.vector(0, 1) * size;
    sim::Options options;
    // A late state and a current target would disagree about where a moving target is.
    if (drift == Vec3{}) options.lag_ticks = random.below(3);
    const auto command = [&](double time, const BodyState&, const StepResult&) {
        return Command{.attitude = attitude,
                       .translation = Translation::go_to(
                           {.target = {.position = goal + drift * time, .velocity = drift},
                            .control_point = port,
                            .position_tolerance = 1e-3 * std::min(distance, size),
                            .velocity_tolerance = 1e-3 * speed})};
    };
    const double dt =
        std::max(std::min(turning / 100, allowed / random.power_of_ten(2, 3)), allowed / 1000);
    const Run run = sim::run(ship, start, command, dt, 2.5 * allowed, options);
    CHECK(run.translation.settled_at < 1.25 * allowed);
    CHECK(late_distance(run) < 1e-5 * distance);
    CHECK(lost(run) == 0);
    if (at_rest && attitude.mode == AttitudeMode::Hold)
        CHECK(run.translation.overshoot < 1e-6 * distance);
}

TEST_CASE("travel: a little drift does not keep strong engines from braking") {
    // The nose stays ahead. Two strong engines on it brake, and small jets take out the drift.
    Ship ship = make_tug();
    for (const double side : {-1.5, 1.5}) {
        ship.thrusters.push_back(
            {.position = {side, 0, 5}, .direction = {0, 0, -1}, .max_thrust = 60'000});
    }
    const Attitude ahead = Attitude::point({.body_axis = {0, 0, 1}, .toward = {0, 0, 1}});
    const double stop = estimate_stop(ship, {.velocity = {0, 0, 100}}, ahead).distance;
    SECTION("to a point a little to the side") {
        const double aside = GENERATE(0.01, 0.03, 0.1);
        const double distance = 1.6 * stop;
        const Command order{.attitude = ahead,
                            .translation = Translation::go_to(
                                {.target = {.position = {aside * distance, 0, distance}},
                                 .max_speed = 100})};
        const Run run = sim::run(ship, {.velocity = {0, 0, 100}}, always(order), tick, 150);
        CHECK(run.translation.overshoot < 1);
        CHECK(run.last.report.translation.arrived);
    }
    SECTION("just to stop") {
        const Run run = sim::run(
            ship, {.velocity = {5, 0, 100}},
            always({.attitude = ahead, .translation = Translation::velocity({})}), tick, 60);
        CHECK(run.body.position.z < 1.2 * stop);
    }
}
