// Attitude::automatic(): the ship turns its main engine to wherever it is needed.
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
constexpr Vec3 nose{0, 0, 1};

int lost(const Run& run) { return lost_arrivals(run, &Report::translation); }
double late_distance(const Run& run) { return late_error(run, &Sample::position_error); }
double late_speed(const Run& run) { return late_error(run, &Sample::velocity_error); }

Command go(Vec3 to, const Attitude& preferred = Attitude::hold(), double position_tolerance = 0.1,
           double velocity_tolerance = 0.01) {
    return {.attitude = Attitude::automatic({.preferred = preferred}),
            .translation = Translation::go_to({.target = {.position = to},
                                               .position_tolerance = position_tolerance,
                                               .velocity_tolerance = velocity_tolerance})};
}

// How often the hull turned round: changes between facing along `way` and against it.
int flips(const Run& run, Vec3 way) {
    int count = 0;
    double side = 0;
    for (const Sample& s : run.samples) {
        const double facing = dot(rotate(s.state.orientation, nose), normalized(way));
        if (std::abs(facing) < 0.7) continue;
        if (side * facing < 0) ++count;
        side = facing;
    }
    return count;
}

// Turn, speed up, turn round, slow down.
double simple_plan(const Ship& ship, double distance, double push) {
    return 2 * estimate_turn_time(ship, {1, 0, 0}, pi) + 2 * std::sqrt(distance / push);
}

}  // namespace

TEST_CASE("automatic: a long trip is flip and burn, and ends in the preferred attitude") {
    const Ship ship = GENERATE(0, 1) == 0 ? make_tug() : rocket();
    const Vec3 way{-2000, 1000, 500};
    const Quat preferred = Quat::from_axis_angle({1, 1, 0}, 1);
    const Run run = sim::run(
        ship, {}, always(go(way, Attitude::orientation({.orientation = preferred}))), tick, 150);
    const double push = analyze(ship).linear_acceleration[2].positive;
    CHECK(run.translation.settled_at < 1.15 * simple_plan(ship, length(way), push));
    CHECK(flips(run, way) <= 2);
    CHECK(run.translation.overshoot < 4);
    CHECK(late_distance(run) < 0.1);
    CHECK(late_error(run, &Sample::attitude_error) < 1e-6);
    CHECK(run.last.report.translation.arrived);
    CHECK(run.last.report.attitude.arrived);
    CHECK(run.last.report.status == Status::Ok);
    CHECK(lost(run) == 0);
}

TEST_CASE("automatic: straight ahead takes one flip") {
    const Run run = sim::run(rocket(), {}, always(go({0, 0, 1000})), tick, 100);
    CHECK(flips(run, {0, 0, 1}) == 1);
    CHECK(run.translation.settled_at < 25);
    CHECK(run.translation.overshoot < 0.01);
    CHECK(lost(run) == 0);
}

TEST_CASE("automatic: a ship with only its main engine to push it gets there from anywhere") {
    const Vec3 way = GENERATE(Vec3{0, 0, -300}, Vec3{300, 0, 0}, Vec3{300, -200, 500});
    const Vec3 velocity = GENERATE(Vec3{}, Vec3{20, 0, -30});
    const Run run = sim::run(rocket(), {.velocity = velocity}, always(go(way)), tick, 200);
    CHECK(run.translation.settled_at < 100);
    CHECK(late_distance(run) < 0.1);
    CHECK(late_speed(run) < 0.01);
    CHECK(length(run.body.angular_velocity) < 1e-6);
    CHECK(lost(run) == 0);
}

TEST_CASE("automatic: reversing on the main engine") {
    const Ship ship = GENERATE(0, 1) == 0 ? make_tug() : rocket();
    const Command command{.attitude = Attitude::automatic(),
                          .translation = Translation::velocity({.velocity = {0, 0, -80}})};
    const Run run = sim::run(ship, {.velocity = {0, 0, 80}}, always(command), tick, 60);
    const double push = analyze(ship).linear_acceleration[2].positive;
    CHECK(flips(run, {0, 0, 1}) == 1);
    CHECK(run.translation.settled_at <
          1.05 * (estimate_turn_time(ship, {1, 0, 0}, pi) + 160 / push));
    CHECK(run.translation.overshoot < 0.1);
    CHECK(late_speed(run) < 1e-6);
    CHECK(lost(run) == 0);
}

TEST_CASE("automatic: does not turn for what the jets do faster") {
    const Ship tug = make_tug();
    SECTION("a short hop") {
        const Run run =
            sim::run(tug, {}, always(go({1, 0, 0}, Attitude::orientation({}))), tick, 40);
        CHECK(run.attitude.peak_error < 1e-6);
        CHECK(late_distance(run) < 1e-6);
    }
    SECTION("a nudge") {
        const Command command{.attitude = Attitude::automatic(),
                              .translation = Translation::velocity({.velocity = {0.1, 0, -0.1}})};
        const Run run = sim::run(tug, {}, always(command), tick, 40);
        CHECK(run.peak_angular_speed < 1e-6);
        CHECK(late_speed(run) < 1e-6);
    }
}

TEST_CASE("automatic: once there it stays quiet") {
    const Ship ship = GENERATE(0, 1) == 0 ? make_tug() : rocket();
    const Run run = sim::run(ship, {}, always(go({200, 0, 0})), tick, 200,
                             {.float_storage = true, .lag_ticks = 1});
    REQUIRE(run.translation.settled_at < 70);
    bool turned = false;
    for (const Sample& s : run.samples) {
        if (s.time > run.translation.settled_at + 30)
            turned = turned || length(s.state.angular_velocity) > 1e-3;
    }
    CHECK_FALSE(turned);
    CHECK(lost(run) == 0);
}

TEST_CASE("automatic: max_speed also holds on the main engine") {
    const Ship ship = make_tug();
    const Run run = sim::run(ship, {},
                             always({.attitude = Attitude::automatic(),
                                     .translation = Translation::go_to(
                                         {.target = {.position = {1500, 0, 0}}, .max_speed = 25})}),
                             tick, 120);
    double fastest = 0;
    for (const Sample& s : run.samples) fastest = std::max(fastest, length(s.state.velocity));
    CHECK(fastest < 25.01);
    CHECK(run.translation.settled_at < 1500 / 25 + 17);
    CHECK(run.translation.overshoot < 0.1);
}

TEST_CASE("automatic: max_rate holds for every turn") {
    const auto preferred = [](double max_rate) {
        return GENERATE(0, 1) == 0
                   ? Attitude::point({.body_axis = nose, .toward = nose, .max_rate = max_rate})
                   : Attitude::orientation({.orientation = {}, .max_rate = max_rate});
    };
    const Run run = sim::run(make_tug(), {}, always(go({0, 2000, 0}, preferred(5_deg))), tick, 150);
    CHECK(run.peak_angular_speed < 5.001_deg);
    CHECK(run.translation.settled_at < 90);
    CHECK(run.translation.overshoot < 0.1);
}

TEST_CASE("automatic: a new velocity with an engine that cannot run gently") {
    Ship ship = make_tug();
    ship.thrusters[0].min_thrust = GENERATE(0.05, 0.2) * ship.thrusters[0].max_thrust;
    const Run run = sim::run(
        ship, {},
        always({.attitude = Attitude::automatic(),
                .translation = Translation::velocity({.velocity = {3, 3.5, 10}})}),
        tick, 60);
    CHECK(run.translation.settled_at < 10);
    CHECK(run.last.report.translation.arrived);
    CHECK(late_speed(run) < 1e-6);
}

TEST_CASE("automatic: reaches the speed and the heading with an engine that cannot run gently") {
    // Only the engine pushes along the ship, so what one tick of it does at least may be left.
    const double engine = GENERATE(20'000.0, 300'000.0);
    Ship ship = rocket(10'000, engine);
    ship.thrusters[0].min_thrust = 0.3 * engine;
    const double finest = 0.3 * engine / ship.body.mass * tick;
    const double turn = estimate_turn_time(ship, {1, 0, 0}, pi);
    Random random(77);
    for (int i = 0; i < 4; ++i) {
        CAPTURE(engine, i);
        const Vec3 velocity = random.vector(5, 15);
        const Attitude heading = Attitude::point({.body_axis = nose, .toward = random.direction()});
        const Command command{
            .attitude = Attitude::automatic({.preferred = heading}),
            .translation = Translation::velocity({.velocity = velocity})};
        const Run run = sim::run(ship, {.velocity = random.vector(0, 5)}, always(command), tick,
                                 4 * turn + 15);
        CHECK(run.last.report.attitude.arrived);
        CHECK(late_speed(run) < std::max(finest, 0.01));
    }
}

TEST_CASE("automatic: chases a target that keeps speeding up") {
    const Ship ship = GENERATE(0, 1) == 0 ? make_tug() : rocket();
    const Vec3 push = Vec3{1, 1, 0} * GENERATE(1.5, 5.0);
    const auto goal = [&](double time, const BodyState&, const StepResult&) {
        return Command{.attitude = Attitude::automatic(),
                       .translation = Translation::go_to(
                           {.target = {.position = Vec3{100, -300, 200} + push * (time * time / 2),
                                       .velocity = push * time,
                                       .acceleration = push}})};
    };
    const Run run = sim::run(ship, {}, goal, tick, 150);
    CHECK(run.translation.settled_at < 80);
    CHECK(late_distance(run) < 1e-6);
    CHECK(run.last.report.translation.arrived);
    CHECK(lost(run) == 0);
}

TEST_CASE("automatic: a target that speeds up slowly is caught and kept up with") {
    // The jets alone manage 0.07 m/s², so the engine has to stay turned to it, whatever attitude
    // was asked for.
    const double push = GENERATE(0.2, 0.5);
    const unsigned seed = GENERATE(0u, 1u);
    CAPTURE(push, seed);
    Random random(seed);
    const Vec3 speeding_up = random.direction() * push;
    const Vec3 start = random.direction() * random.between(20, 400);
    const bool go = GENERATE(true, false);
    const Attitude heading = seed % 2 == 0
                                 ? Attitude::orientation({.orientation = random.orientation()})
                                 : Attitude::hold();
    const auto goal = [&](double time, const BodyState&, const StepResult&) {
        const TargetPoint target{.position = start + speeding_up * (time * time / 2),
                                 .velocity = speeding_up * time,
                                 .acceleration = speeding_up};
        return Command{.attitude = Attitude::automatic({heading}),
                       .translation = go ? Translation::go_to({.target = target})
                                         : Translation::match({.target = target})};
    };
    const Run run = sim::run(make_tug(), {}, goal, 1.0 / 20, 150);
    CHECK(run.translation.settled_at < 100);
    CHECK(late_speed(run) < 1e-3);
    if (go) CHECK(late_distance(run) < 1e-3);
    CHECK(run.last.report.translation.arrived);
    // It may be there for a moment before it has finished turning.
    CHECK(lost(run) <= 1);
}

TEST_CASE("automatic: brings a point on the hull to the target") {
    const Vec3 point{0, 0, 5};
    Command command = go({0, 0, 500});
    SECTION("in the attitude asked for") {
        const Quat preferred = Quat::from_axis_angle({0, 1, 0}, 30_deg);
        command = go({0, 0, 500}, Attitude::orientation({.orientation = preferred}));
    }
    SECTION("facing a given way") {
        command = go({0, 0, 500}, Attitude::point({.body_axis = nose, .toward = {1, 1, 0}}));
    }
    SECTION("in any attitude, on a short trip") {
        const unsigned seed = GENERATE(7u, 8u);
        CAPTURE(seed);
        Random random(seed);
        command = go(random.direction() * random.between(20, 60));
    }
    // The point goes round with the hull, so the trip is not over before the last turn is.
    const auto done = [](const Run& run) {
        return std::max(run.translation.settled_at, run.attitude.settled_at);
    };
    const double without = done(sim::run(make_tug(), {}, always(command), tick, 50));
    command.translation.control_point = point;
    const Run run = sim::run(make_tug(), {}, always(command), tick, 50);
    CHECK(done(run) < 1.2 * without + 2);
    CHECK(run.last.report.translation.arrived);
    CHECK(run.last.report.attitude.arrived);
    CHECK(lost(run) == 0);
}

TEST_CASE("automatic: a point beside the long axis does not keep the ship turning round") {
    // Turning swings the point about, and nothing but the engine pushes along the ship.
    const Ship ship = rocket(10'000, 20'000);
    const double turn = estimate_turn_time(ship, {1, 0, 0}, pi);
    const double speed = 0.6 * turn;
    Random random(4);
    for (int i = 0; i < 5; ++i) {
        CAPTURE(i);
        const Vec3 course = random.direction();
        const Command command{
            .attitude = Attitude::automatic(
                {.preferred = Attitude::point({.body_axis = nose, .toward = course})}),
            .translation = Translation::match({.target = {.velocity = course * speed},
                                               .control_point = Vec3{3, 0, -3},
                                               .velocity_tolerance = 0.001 * speed})};
        const Quat start = random.orientation();
        const Run run = sim::run(
            ship, {.orientation = start, .velocity = rotate(start, nose) * speed}, always(command),
            tick, 5 * turn);
        CHECK(run.last.report.attitude.arrived);
        CHECK(run.last.report.translation.arrived);
    }
}

TEST_CASE("automatic: a point on the hull gets there about as soon as the centre of mass would") {
    // Only the engine pushes along the ship, and each turn swings the point about by more than what
    // is left to go.
    const Ship ship = rocket(10'000, 20'000);
    const double turn = estimate_turn_time(ship, {1, 0, 0}, pi);
    const Vec3 point = GENERATE(Vec3{2, 0, 6}, Vec3{0, -3, -4});
    const bool any_heading = GENERATE(false, true);
    CAPTURE(point, any_heading);
    Random random(5);
    for (int i = 0; i < 4; ++i) {
        CAPTURE(i);
        const Vec3 place = random.vector(3, 40), facing = random.direction();
        const BodyState start{.orientation = random.orientation(),
                              .velocity = random.vector(0, 3)};
        const Attitude wish = any_heading
                                  ? Attitude::hold()
                                  : Attitude::point({.body_axis = nose, .toward = facing});
        Command command = go(place, wish, 0.2, 0.02);
        const auto done = [&](double time) {
            const Run run = sim::run(ship, start, always(command), 0.1, time);
            CHECK(run.last.report.translation.arrived);
            CHECK(run.last.report.attitude.arrived);
            return std::max(run.translation.settled_at, run.attitude.settled_at);
        };
        const double without = done(6 * turn);
        command.translation.control_point = point;
        CHECK(done(without + 3 * turn) < without + 2 * turn);
    }
}

// A port on the rim of a station that turns about x, and the way out from there.
struct Port {
    TargetPoint target{};
    Vec3 out{};
};
Port port_at(double time, double radius, double rate) {
    const double turned = rate * time;
    const Vec3 out{0, std::sin(turned), -std::cos(turned)};
    const Vec3 along{0, std::cos(turned), std::sin(turned)};
    return {{.position = out * radius,
             .velocity = along * (radius * rate),
             .acceleration = out * (-radius * rate * rate)},
            out};
}

TEST_CASE("automatic: brings a port on its side to a station that turns slowly") {
    const double rate = GENERATE(1.5_deg, 2.3_deg);
    const int seed = GENERATE(101, 103, 108);
    CAPTURE(rate / 1_deg, seed);
    Random random(static_cast<unsigned>(seed));
    const BodyState start{
        .position = Vec3{0, 0, -15 - 10 * random.between(2, 6)} + random.direction() * 10,
        .orientation = random.orientation()};
    const auto goal = [&](double time, const BodyState&, const StepResult&) {
        const Port port = port_at(time, 15, rate);
        return Command{.attitude = Attitude::automatic(
                           {.preferred = Attitude::point({.body_axis = {1, 0, 0},
                                                          .toward = -port.out})}),
                       .translation = Translation::go_to({.target = port.target,
                                                          .control_point = Vec3{2, 0, 3}})};
    };
    const Run run = sim::run(make_tug(), start, goal, 1.0 / 30, 100);
    CHECK(run.last.report.translation.arrived);
    CHECK(run.last.report.attitude.arrived);
    CHECK(late_distance(run) < 0.01);
    CHECK(lost(run) == 0);
}

TEST_CASE("automatic: keeps a port on its bow at a turning station, leaning on its engine") {
    // Without fore and aft jets the engine has to stay turned to the middle of the station.
    const Ship ship = rocket(10'000, 20'000);
    const double turn = estimate_turn_time(ship, {1, 0, 0}, pi);
    const double rate = 0.1 * pi / turn;
    const int seed = GENERATE(0, 1);
    CAPTURE(seed);
    Random random(static_cast<unsigned>(seed));
    const BodyState start{.position = Vec3{0, 0, -20} + random.direction() * random.between(20, 60),
                          .orientation = random.orientation()};
    const auto goal = [&](double time, const BodyState&, const StepResult&) {
        return Command{.attitude = Attitude::automatic(),
                       .translation = Translation::go_to({.target = port_at(time, 10, rate).target,
                                                          .control_point = Vec3{1, 0, 6}})};
    };
    const Run run = sim::run(ship, start, goal, 0.1, 15 * turn);
    CHECK(run.last.report.translation.arrived);
    CHECK(late_distance(run) < 0.05);
    CHECK(lost(run) == 0);
}

TEST_CASE("automatic: brakes in time, also with an engine that cannot run gently") {
    const double least = GENERATE(0.1, 0.3, 0.5);
    const unsigned seed = GENERATE(3u, 7u);
    CAPTURE(least, seed);
    Random random(seed);
    Ship ship = make_tug();
    ship.thrusters[0].min_thrust = least * ship.thrusters[0].max_thrust;
    const Vec3 way = random.direction() * random.power_of_ten(2, 3.4);
    BodyState start{.orientation = random.orientation()};
    start.velocity = random.vector(0, 2);
    const double dt = 1.0 / 30;
    const double one_tick = least * 33 * dt;  // m/s, the smallest burn there is
    const Run run = sim::run(ship, start,
                             always(go(way, Attitude::hold(), 0.5, 0.02 + 1.5 * one_tick)), dt,
                             90);
    CHECK(run.translation.overshoot < 0.01 * length(way) + 1);
    CHECK(run.last.report.translation.arrived);
}

TEST_CASE("automatic: slow steering jets do not leave the ship turning round for ever") {
    // Only the engines push along the ship. If they helped the jets with the last turn, that would
    // leave a speed which takes another two turns to lose.
    Ship ship = rocket(10'000, 10'000);
    ship.thrusters[0].position.x = -1;
    Thruster twin = ship.thrusters[0];
    twin.position.x = 1;
    ship.thrusters.push_back(twin);
    slow_throttles(ship, GENERATE(1.0, 3.0));
    const double turn = estimate_turn_time(ship, {1, 0, 0}, pi);
    const int seed = GENERATE(0, 1, 2);
    CAPTURE(seed, ship.thrusters[0].max_throttle_rate);
    Random random(static_cast<unsigned>(seed));
    const Vec3 heading = random.direction();
    const Command stop{.attitude = Attitude::automatic({.preferred = Attitude::point(
                                                            {.body_axis = nose, .toward = heading})}),
                       .translation = Translation::velocity({})};
    const BodyState start{.orientation = random.orientation(), .velocity = random.vector(5, 20)};
    const Run run = sim::run(ship, start, always(stop), tick, 4.5 * turn);
    CHECK(run.last.report.translation.arrived);
    CHECK(run.last.report.attitude.arrived);
    CHECK(lost(run) == 0);
}

TEST_CASE("automatic: the main engine fails on the way") {
    const double when = GENERATE(3.0, 20.0);
    sim::Options options;
    options.edit_ship = [&](double time, Ship& s) {
        if (time > when) s.thrusters[0].availability = Availability::Disabled;
    };
    const Run run = sim::run(make_tug(), {}, always(go({300, -200, 500})), 0.05, 1000, options);
    // It is moving fast by then, so the small jets take minutes to bring it back: first to stop,
    // far past the target, and then to return.
    const auto failed = std::find_if(run.samples.begin(), run.samples.end(),
                                     [&](const Sample& s) { return s.time > when; });
    REQUIRE(failed != run.samples.end());
    const double push = of_axes(analyze(run.ship).linear_acceleration).weakest;
    const double stopping = length(failed->velocity_error) / push;
    const double past = push * stopping * stopping / 2 + length(failed->position_error);
    CHECK(run.translation.settled_at < when + stopping + 2 * std::sqrt(past / push));
    CHECK(late_distance(run) < 1e-6);
    CHECK(run.last.report.translation.arrived);
}

TEST_CASE("automatic: a jet fails on the way") {
    const double when = GENERATE(3.0, 9.0, 15.0, 20.0);
    sim::Options options;
    options.edit_ship = [&](double time, Ship& s) {
        if (time > when) s.thrusters[4].availability = Availability::Disabled;
    };
    const Run run = sim::run(rocket(), {}, always(go({300, -200, 500})), tick, 200, options);
    CHECK(run.translation.settled_at < 100);
    CHECK(late_distance(run) < 0.1);
    CHECK(lost(run) == 0);
}

TEST_CASE("automatic: a main engine that misses the centre of mass") {
    Ship ship = rocket();
    ship.thrusters[0].position.x = GENERATE(0.005, 0.015);
    const Run run = sim::run(ship, {}, always(go({300, -200, 500})), tick, 200);
    CHECK(run.translation.settled_at < 100);
    CHECK(late_distance(run) < 0.1);
    CHECK(run.peak_angular_speed < 1);
    CHECK(lost(run) == 0);
}

TEST_CASE("automatic: from a tumble") {
    const Run run = sim::run(rocket(), {.angular_velocity = {0.5, -0.3, 1}},
                             always(go({300, -200, 500})), tick, 250);
    CHECK(run.translation.settled_at < 150);
    CHECK(late_distance(run) < 0.1);
    CHECK(lost(run) == 0);
}

TEST_CASE("automatic: engines that take seconds to respond") {
    Ship ship = rocket();
    const double rate = GENERATE(2.0, 0.5, 0.2);
    slow_throttles(ship, rate);
    const Run run = sim::run(ship, {}, always(go({300, -200, 500})), tick, 200);
    CHECK(run.translation.settled_at < 100);
    CHECK(run.translation.overshoot < 0.1);
    CHECK(lost(run) == 0);
}

TEST_CASE("automatic: an engine that cannot be throttled down all the way") {
    // It can only stop to within one tick at its lowest thrust, so the tolerances have to allow
    // for that: here 0.025 and 0.05 m/s.
    Ship ship = rocket();
    ship.thrusters[0].min_thrust = GENERATE(0.05, 0.1) * ship.thrusters[0].max_thrust;
    const Run run =
        sim::run(ship, {}, always(go({300, -200, 500}, Attitude::hold(), 2, 0.6)), tick, 100);
    CHECK(run.translation.settled_at < 70);
    CHECK(run.last.report.translation.arrived);
}

TEST_CASE("automatic: any tick length will do") {
    const double dt = GENERATE(1.0 / 240, 1.0 / 30, 0.1, 0.5);
    const Run run = sim::run(rocket(), {}, always(go({300, -200, 500})), dt, 150);
    CHECK(run.translation.settled_at < 60 + 100 * dt);
    CHECK(late_distance(run) < 0.1);
    CHECK(lost(run) == 0);
}

TEST_CASE("automatic: a gram and a planetoid fly the same trip") {
    const Run plain = sim::run(make_tug(), {}, always(go({300, -200, 500})), 0.05, 60);
    const auto [size, mass, time] = GENERATE(
        table<double, double, double>({{1e-2, 1e-7, 0.1}, {1e4, 1e11, 1e3}, {1e5, 1e18, 1e4}}));
    const Run run = sim::run(
        scaled(make_tug(), size, mass, time), {},
        always(go(Vec3{300, -200, 500} * size, Attitude::hold(), 0.1 * size, 0.01 * size / time)),
        0.05 * time, 60 * time);
    CHECK(std::abs(run.translation.settled_at / time - plain.translation.settled_at) < 0.051);
    CHECK(length(run.samples[300].position_error * (1 / size) - plain.samples[300].position_error) <
          1e-3);
}

TEST_CASE("automatic: a ship that cannot roll does not need to") {
    Ship ship = rocket();
    for (Thruster& t : ship.thrusters) {
        if (t.position.x != 0) t.availability = Availability::Disabled;
    }
    const Run run = sim::run(ship, {}, always(go({300, -200, 500})), tick, 150);
    CHECK(run.translation.settled_at < 100);
    CHECK(late_distance(run) < 0.1);
    CHECK(lost(run) == 0);
}

TEST_CASE("automatic: says so when it cannot get there") {
    Ship ship = rocket();
    ship.thrusters.resize(1);  // cannot turn at all
    const Run run = sim::run(ship, {}, always(go({300, 0, 0})), tick, 10);
    CHECK(run.last.report.status == Status::Underactuated);
    CHECK_FALSE(run.last.report.translation.arrived);
    CHECK(run.last.report.translation.time_to_go == infinity);
    CHECK(length(run.body.velocity) < 1e-6);
}

TEST_CASE("automatic: random ships with all kinds of thrust", "[random]") {
    const std::uint64_t seed = GENERATE(range(42'000'000u, 42'000'040u));
    INFO("seed " << seed);
    Random random(seed);
    const Ship ship = steerable_ship(random, random.below(4) > 0);
    const double push = of_axes(analyze(ship).linear_acceleration).strongest;
    const double turning = estimate_turn_time(ship, random.direction(), pi);
    const double distance = size_of(ship) * random.power_of_ten(-0.5, 3);
    const double allowed = 2 * std::sqrt(2 * distance / push) + 2 * turning;
    const Vec3 axis = random.direction();
    const Attitude choices[] = {Attitude::hold(),
                                Attitude::orientation({.orientation = random.orientation()}),
                                Attitude::point({.body_axis = axis, .toward = random.direction()})};
    BodyState start{.orientation = random.orientation()};
    if (random.below(2) == 0) start.velocity = random.vector(0, 2) * (distance / allowed);
    sim::Options options;
    options.lag_ticks = random.below(3);
    const Attitude& preferred = choices[random.below(3)];
    const Command command = go(random.direction() * distance, preferred,
                               1e-3 * std::min(distance, size_of(ship)), 1e-3 * distance / allowed);
    const Run run = sim::run(ship, start, always(command), allowed / 700, 2.5 * allowed, options);
    CHECK(run.translation.settled_at < 1.5 * allowed);
    CHECK(late_distance(run) < 1e-3 * distance);
    CHECK(lost(run) == 0);
    CHECK(run.last.report.translation.arrived);
}

// Between burns nothing says which way to face, so such a ship brakes in whatever attitude it
// happens to stop in. Weak jets need a good part of the trip for that.
TEST_CASE("automatic: random ships that may face any way", "[random]") {
    // The last two once went back and forth for ever: they flipped about a slower axis than
    // planned.
    const std::uint64_t seed = GENERATE(range(44'000'000u, 44'000'020u), 44'010'389u, 44'015'763u);
    INFO("seed " << seed);
    Random random(seed);
    Ship ship = steerable_ship(random, random.below(2) == 0);
    ship.settings.priority = Priority::Balanced;  // half the torque for turning
    const double push = of_axes(analyze(ship).linear_acceleration).strongest;
    const double turning = estimate_turn_time(ship, random.direction(), pi);
    const double distance = push * turning * turning * random.power_of_ten(-2, 0.5);
    const double allowed = 2 * std::sqrt(2 * distance / push) + 2 * turning;
    BodyState start{.orientation = random.orientation()};
    start.velocity = random.vector(0, 2) * (distance / allowed);
    const Command command = go(random.direction() * distance, Attitude::free(), 1e-3 * distance,
                               1e-3 * distance / allowed);
    const Run run = sim::run(ship, start, always(command), allowed / 700, 3 * allowed);
    CHECK(run.translation.settled_at < 2 * allowed);
    CHECK(run.translation.overshoot < distance);
    CHECK(late_distance(run) < 1e-3 * distance);
    CHECK(lost(run) == 0);
}

TEST_CASE("automatic: time_to_go counts on the last turn being a slow one") {
    // A 10 km hull brings its bow to a point. That is only there once the ship has turned back,
    // which with ForceFirst takes a quarter of the torque.
    const double length = 1e4, width = 2e3, mass = 2700 * length * width * width;
    const double across = mass * (length * length + width * width) / 12;
    Ship ship = box_ship(mass, {width / 2, width / 2, length / 2}, mass * 3e-4 / 4,
                         Mat3::diagonal(across, across, mass * width * width / 6));
    ship.thrusters.push_back(
        {.position = {0, 0, -length / 2}, .direction = {0, 0, 1}, .max_thrust = mass * 5e-3});
    ship.settings.priority = GENERATE(Priority::TorqueFirst, Priority::ForceFirst);
    CAPTURE(static_cast<int>(ship.settings.priority));

    BodyState start{};
    start.velocity = {0, 0, 20};
    const Command command{
        .attitude = Attitude::automatic({.preferred = Attitude::orientation({})}),
        .translation = Translation::go_to({.target = {.position = {0, 0, 3e5}},
                                           .control_point = Vec3{0, 0, length / 2},
                                           .max_speed = 20,
                                           .position_tolerance = 10,
                                           .velocity_tolerance = 0.02})};
    const Run run = sim::run(ship, start, always(command), 10, 40'000);
    const double there = run.translation.reported_arrival_at;
    REQUIRE(there < 40'000);
    double worst = 0;
    for (const Sample& s : run.samples) {
        if (s.time >= there) break;
        worst = std::fmax(
            worst, std::abs(s.report.translation.time_to_go - (there - s.time)) / there);
    }
    CHECK(worst < 0.15);
}

TEST_CASE("automatic: random ships that depend on their main engine", "[random]") {
    const std::uint64_t seed = GENERATE(range(43'000'000u, 43'000'040u));
    INFO("seed " << seed);
    Random random(seed);
    const double mass = random.power_of_ten(3, 8);
    const double half_length = std::cbrt(mass / 100) * random.between(0.3, 1.5);
    const double push = random.power_of_ten(-1, 1.3);
    const double radius = half_length * random.between(0.2, 1);
    const double jet = mass * push * random.power_of_ten(-2.5, -1);
    Ship ship = rocket(mass, mass * push, jet, radius, half_length);
    const bool rolls = random.below(3) > 0;
    if (!rolls) {
        for (Thruster& t : ship.thrusters) {
            if (t.position.x != 0) t.availability = Availability::Disabled;
        }
    }
    ship.settings.priority = static_cast<Priority>(random.below(3));
    const double turning = estimate_turn_time(ship, {1, 0, 0}, pi);
    const double distance = random.power_of_ten(-0.5, 2) * push * turning * turning / 4;
    BodyState start{};
    if (random.below(2) == 0) start.velocity = random.vector(0, 1) * (push * turning);
    const double plan =
        2 * turning + 2 * std::sqrt(distance / push) + length(start.velocity) / push;
    const Attitude preferred =
        random.below(2) == 0 ? Attitude::hold()
                             : Attitude::point({.body_axis = nose, .toward = random.direction()});
    sim::Options options;
    options.lag_ticks = random.below(3);
    const double dt = std::min(turning / 200, plan / 400);
    const Run run = sim::run(ship, start,
                             always(go(random.direction() * distance, preferred, 1e-3 * distance,
                                       1e-3 * distance / plan)),
                             dt, 2.5 * plan, options);
    CHECK(run.translation.settled_at < 1.5 * plan);
    CHECK(lost(run) == 0);
    CHECK(run.last.report.translation.arrived);
}

TEST_CASE("automatic: the time to go counts the roll that comes after the burn") {
    const Quat rolled = Quat::from_axis_angle({0, 0, 1}, pi);
    const Command order = go({300, -200, 500}, Attitude::orientation({.orientation = rolled}));
    const Run run = sim::run(make_tug(), {}, always(order), tick, 60);
    REQUIRE(run.last.report.attitude.arrived);
    // Just before the burn ends, with all of the roll to come.
    const double when = run.translation.reported_arrival_at - 1;
    const auto sample = std::find_if(run.samples.begin(), run.samples.end(),
                                     [&](const Sample& each) { return each.time > when; });
    REQUIRE(sample != run.samples.end());
    const double left = run.attitude.reported_arrival_at - sample->time;
    CHECK(sample->report.attitude.time_to_go == Catch::Approx(left).epsilon(0.1));
}
