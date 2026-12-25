// "If I order a stop now, how far will I travel?" Every answer is put to the test in flight: a
// go_to() a little farther ahead stops in time, and one at 0.78 of the distance flies past.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators_all.hpp>
#include <cmath>
#include <limits>
#include <vector>

#include "../examples/example_ship.h"
#include "control_ships.h"

using namespace jetselect;
using namespace jetselect::literals;
using namespace test;

namespace {

constexpr Vec3 ahead{0, 0, 1};

Attitude aim(Vec3 way) { return Attitude::point({.body_axis = ahead, .toward = way}); }

struct Stop {
    Ship ship{};
    BodyState start{};
    Attitude attitude{};
    Vec3 target_velocity{};
};

constexpr double tolerance = 0.005;  // of the distance

// Whether a go_to() at this distance on the line of travel flies past the point.
bool flies_past(const Stop& s, const StoppingEstimate& estimate, double distance) {
    const double dt = std::fmin(std::fmax(1.0 / 60, estimate.time / 600), estimate.time / 300);
    const double close = tolerance * estimate.distance;
    sim::Body body = sim::from_state(s.start, s.ship.body.center_of_mass);
    const Vec3 velocity = body.velocity - s.target_velocity;
    const double speed = length(velocity);
    const Vec3 course = normalized(velocity), place = body.position + course * distance;
    Memory memory;
    for (int tick = 0; tick * dt < 8 * estimate.time; ++tick) {
        const Vec3 point = place + s.target_velocity * (tick * dt);
        if (dot(body.position - point, course) > close) return true;
        const Command command{
            .attitude = s.attitude,
            .translation = Translation::go_to(
                {.target = {.position = point, .velocity = s.target_velocity},
                 .max_speed = speed,
                 .position_tolerance = close,
                 .velocity_tolerance = 0.001 * speed})};
        const StepResult r = step(s.ship, sim::to_state(body, s.ship.body.center_of_mass), command,
                                  memory, dt);
        memory = r.memory;
        if (r.report.translation.arrived) return false;
        const Wrench w = sim::sum_of_forces(s.ship, r);
        sim::advance(body, s.ship.body, {.force = w.force, .torque = w.torque}, dt);
    }
    FAIL_CHECK("neither stopped nor flew past");
    return true;
}

void check_in_flight(const Stop& s) {
    const StoppingEstimate estimate = estimate_stop(s.ship, s.start, s.attitude, s.target_velocity);
    CAPTURE(estimate.distance, estimate.time);
    REQUIRE(estimate.status == Status::Ok);
    REQUIRE(estimate.distance > 0);
    CHECK_FALSE(flies_past(s, estimate, 1.01 * estimate.distance));
    if (s.attitude.serve_translation) {  // more room must not lead to a worse choice
        CHECK_FALSE(flies_past(s, estimate, 1.3 * estimate.distance));
    }
    // Nor may it ask for far too much. A ship that has to turn to its engine is told late here, so
    // its jets brake during the turn as well, which the estimate does not count on.
    const double too_little = s.attitude.serve_translation ? 0.55 : 0.78;
    CHECK(flies_past(s, estimate, too_little * estimate.distance));
}

struct Flier {
    const char* name;
    Ship ship{};
    double cruise = 0;    // m/s
    double spinning = 0;  // rad/s
};
Flier flier(int which) {
    if (which == 0) return {"tug", make_tug(), 100, 0.1};
    if (which == 1) return {"30 km", stone_hull(), 20, 1e-4};
    return {"100 km", stone_hull(100e3, 10e3, 6 * 3600.0, 0.02), 50, 5e-5};
}

}  // namespace

TEST_CASE("stopping: the distance holds in flight") {
    const Flier f = flier(GENERATE(0, 1, 2));
    const bool automatic = GENERATE(false, true);
    CAPTURE(f.name, automatic);
    const Quat sideways = Quat::from_axis_angle({1, 0, 0}, pi / 2);
    const Quat backwards = Quat::from_axis_angle({1, 0, 0}, pi);
    const Vec3 v = ahead * f.cruise;
    Stop s{.ship = f.ship, .start = {.velocity = v}, .attitude = aim(ahead)};

    SECTION("nose on course") {}
    SECTION("slowly") { s.start.velocity = v * 0.1; }
    SECTION("sideways") {
        s.start.orientation = sideways;
        s.attitude = aim({0, -1, 0});
    }
    SECTION("backwards") {
        s.start.orientation = backwards;
        s.attitude = aim(-ahead);
    }
    SECTION("to be turned round") { s.attitude = aim(-ahead); }
    SECTION("turning already") { s.start.angular_velocity = Vec3{1, 0, 0} * f.spinning; }
    SECTION("turning about every axis") {
        s.start.angular_velocity = Vec3{1, -0.7, 1} * f.spinning;
    }
    SECTION("a point that moves") { s.target_velocity = Vec3{0.3, -0.4, 0.6} * f.cruise; }
    if (automatic) s.attitude = Attitude::automatic({.preferred = s.attitude});
    check_in_flight(s);
}

TEST_CASE("stopping: in time with the engine nearly lined up already") {
    // Waiting for the last few degrees costs room, burning at an angle pushes the ship aside.
    const double off = GENERATE(2.0, 5.0, 10.0, 15.0, 25.0);  // degrees
    const double room = GENERATE(1.1, 1.3, 2.0);
    CAPTURE(off, room);
    const Stop s{.ship = make_tug(),
                 .start = {.orientation = Quat::from_axis_angle({1, 0, 0}, pi - off * pi / 180),
                           .velocity = ahead * 20},
                 .attitude = Attitude::automatic({.preferred = Attitude::hold()})};
    const StoppingEstimate estimate = estimate_stop(s.ship, s.start, s.attitude);
    CHECK_FALSE(flies_past(s, estimate, room * estimate.distance));
}

TEST_CASE("stopping: rounded thruster directions do not turn the push aside") {
    // The jets of a big hull that push it forwards are mounted square to it but for rounding.
    const bool longest = GENERATE(true, false);
    CAPTURE(longest);
    const Ship exact =
        longest ? stone_hull(100e3, 10e3, 6 * 3600.0, 0.003) : stone_hull(20e3, 4e3, 3600, 0.01);
    Random random(1);
    const Stop s{.ship = through_single_precision(exact, random.orientation()),
                 .start = {.velocity = ahead * (longest ? 9.8 : 20)},
                 .attitude = Attitude::automatic({.preferred = aim(ahead)})};
    const StoppingEstimate estimate = estimate_stop(s.ship, s.start, s.attitude);
    CHECK_FALSE(flies_past(s, estimate, (longest ? 1.4 : 1.2) * estimate.distance));
}

TEST_CASE("stopping: a slow ship that is turning needs its jets for that first") {
    const Ship ship = stone_hull();
    const double part = GENERATE(0.5, 1.0);
    const double angle = GENERATE(0.0, 60.0, 120.0, 150.0, 180.0, 270.0);  // degrees
    CAPTURE(part, angle);
    const double rate = part * pi / estimate_turn_time(ship, {1, 0, 0}, pi);
    const Stop s{.ship = ship,
                 .start = {.orientation = Quat::from_axis_angle({1, 0, 0}, angle * pi / 180),
                           .velocity = ahead * 3,
                           .angular_velocity = {rate, 0, 0}},
                 .attitude = Attitude::automatic({.preferred = Attitude::hold()})};
    const StoppingEstimate estimate = estimate_stop(s.ship, s.start, s.attitude);
    CHECK_FALSE(flies_past(s, estimate, 1.1 * estimate.distance));
}

TEST_CASE("stopping: turning to the preferred heading takes the engine past the way to brake") {
    // The ship starts to turn to its heading, and has to pick the moment to turn for the burn
    // while it swings across that direction.
    const Vec3 heading =
        GENERATE(Vec3{-0.985, -0.111, -0.129}, Vec3{-0.488, -0.861, -0.139}, Vec3{0, 1, 0});
    CAPTURE(heading);
    const Stop s{.ship = make_tug(),
                 .start = {.orientation = {0.827072, -0.257802, 0.417815, -0.273715},
                           .velocity = {-77.23, 5.03, -201.79}},
                 .attitude = Attitude::automatic({.preferred = aim(heading)})};
    const StoppingEstimate estimate = estimate_stop(s.ship, s.start, s.attitude);
    CHECK_FALSE(flies_past(s, estimate, 2821));
}

TEST_CASE("stopping: a spinning ship gets no odd answer as its nose passes the way to brake") {
    const Ship tug = make_tug();
    const double turn = estimate_turn_time(tug, {1, 0, 0}, pi);
    const double speed = GENERATE(30.0, 100.0);
    const double spin = GENERATE(2.0, 3.0, 4.0, 5.0) / turn;
    CAPTURE(speed, spin);
    double least = infinity, most = 0;
    for (int i = -100; i <= 100; ++i) {
        const BodyState state{.orientation = Quat::from_axis_angle({1, 0, 0}, pi + i * 0.01_deg),
                              .velocity = ahead * speed,
                              .angular_velocity = {spin, 0, 0}};
        const double distance = estimate_stop(tug, state, Attitude::automatic()).distance;
        least = std::fmin(least, distance);
        most = std::fmax(most, distance);
    }
    CAPTURE(least, most);
    CHECK(most < 1.5 * least);
}

TEST_CASE("stopping: the distance holds with other kinds of thruster") {
    Ship ship = make_tug();
    const double speed = GENERATE(10.0, 100.0);
    const bool automatic = GENERATE(false, true);
    CAPTURE(speed, automatic);
    SECTION("on/off jets") {
        for (Thruster& t : ship.thrusters) {
            if (t.max_thrust < 1000) t.throttling = Throttling::OnOff;
        }
    }
    SECTION("a swivelling engine") { ship.thrusters[0].gimbal = Gimbal::cone(8_deg, 20_deg); }
    SECTION("an engine that is slow to throttle") { ship.thrusters[0].max_throttle_rate = 0.2; }
    SECTION("an engine with a minimum") {
        ship.thrusters[0].min_thrust = 0.3 * ship.thrusters[0].max_thrust;
    }
    const Attitude nose = aim(ahead);
    check_in_flight({.ship = ship,
                     .start = {.velocity = ahead * speed},
                     .attitude = automatic ? Attitude::automatic({.preferred = nose}) : nose});
}

TEST_CASE("stopping: swivelling pods brake a ship that keeps its nose ahead") {
    Ship ship = make_tug();
    for (const double side : {-1.0, 1.0}) {
        ship.thrusters.push_back({.position = {3 * side, 0, 0},
                                  .direction = {0, 1, 0},
                                  .max_thrust = 20'000,
                                  .gimbal = Gimbal::hinge({1, 0, 0}, -90_deg, 90_deg, 30_deg)});
    }
    const Stop s{.ship = ship, .start = {.velocity = ahead * 100}, .attitude = aim(ahead)};
    check_in_flight(s);
    // The small jets alone would take 77 km.
    CHECK(estimate_stop(s.ship, s.start, s.attitude).distance < 3000);
}

TEST_CASE("stopping: only a ship that may turn counts on its engine") {
    const BodyState cruising{.velocity = ahead * 100};
    const double held = estimate_stop(make_tug(), cruising, aim(ahead)).distance;
    const Attitude free_to_turn = Attitude::automatic({.preferred = aim(ahead)});
    const double automatic = estimate_stop(make_tug(), cruising, free_to_turn).distance;
    // By hand: v²/2a with the two jets that push back.
    const double by_hand = 100.0 * 100 / (2 * 2 * 440.0 / 12'000);
    CHECK(held > by_hand);
    CHECK(held < 1.25 * by_hand);
    CHECK(automatic < 0.03 * held);
    CHECK(automatic > 100 * 0.5 * estimate_turn_time(make_tug(), {1, 0, 0}, pi));
}

TEST_CASE("stopping: the same ship at another size stops at the same number of lengths") {
    const Attitude attitude = Attitude::automatic({.preferred = aim(ahead)});
    const BodyState state{.velocity = {5, 0, 100}, .angular_velocity = {0.05, 0.01, 0}};
    const StoppingEstimate plain = estimate_stop(make_tug(), state, attitude);
    for (const double size : {1e-3, 1e4}) {
        CAPTURE(size);
        Ship ship = make_tug();
        ship.body.mass *= size * size * size;
        for (double& entry : ship.body.inertia.m) entry *= std::pow(size, 5);
        for (Thruster& t : ship.thrusters) {
            t.position = t.position * size;
            t.max_thrust *= std::pow(size, 4);
        }
        BodyState start = state;
        start.velocity = start.velocity * size;
        const StoppingEstimate e = estimate_stop(ship, start, attitude);
        CHECK(e.distance == Catch::Approx(plain.distance * size).epsilon(1e-6));
        CHECK(e.time == Catch::Approx(plain.time).epsilon(1e-6));
    }
}

TEST_CASE("stopping: it is the point's velocity that counts, and the centre of mass") {
    const Vec3 along{20, -30, 40};
    Ship ship = make_tug();
    const Attitude attitude = Attitude::automatic();
    const BodyState still{.velocity = ahead * 100};
    BodyState carried = still;
    carried.velocity = carried.velocity + along;
    CHECK(estimate_stop(ship, carried, attitude, along).distance ==
          Catch::Approx(estimate_stop(ship, still, attitude).distance).epsilon(1e-9));

    CHECK(estimate_stop(ship, {.velocity = along}, attitude, along) == StoppingEstimate{});
    CHECK(estimate_stop(ship, {}, attitude) == StoppingEstimate{});
}

TEST_CASE("stopping: a ship that cannot stop takes for ever") {
    Ship ship = make_tug();
    ship.thrusters.resize(1);  // only the main engine, which cannot even turn it
    for (const Attitude& attitude : {aim(ahead), Attitude::automatic(), Attitude::free()}) {
        const StoppingEstimate e = estimate_stop(ship, {.velocity = ahead}, attitude);
        CHECK(e.status == Status::Underactuated);
        CHECK(e.distance == infinity);
        CHECK(e.time == infinity);
    }
    ship.thrusters.clear();
    CHECK(estimate_stop(ship, {.velocity = ahead}, Attitude::automatic()).distance == infinity);
}

TEST_CASE("stopping: invalid input gives no number") {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto refused = [](const StoppingEstimate& e) {
        return e.status == Status::InvalidInput && std::isnan(e.distance) && std::isnan(e.time);
    };
    Ship broken = make_tug();
    broken.body.mass = -1;
    const BodyState moving{.velocity = ahead};
    CHECK(refused(estimate_stop(broken, moving, Attitude::hold())));
    CHECK(refused(estimate_stop(make_tug(), {.velocity = {nan, 0, 0}}, Attitude::hold())));
    CHECK(refused(estimate_stop(make_tug(), moving, aim({}))));
    CHECK(refused(estimate_stop(make_tug(), moving, Attitude::hold(), {0, infinity, 0})));
}

TEST_CASE("stopping: any ship in any motion gets an answer") {
    for (int i = 0; i < 400; ++i) {
        INFO("ship " << i);
        Random random(41'000'000u + static_cast<unsigned>(i));
        const Ship ship = i % 2 == 0 ? steerable_ship(random, true) : any_ship(random);
        const BodyState state{.orientation = random.orientation(),
                              .velocity = random.direction() * random.power_of_ten(-6, 5),
                              .angular_velocity = random.direction() * random.power_of_ten(-8, 2)};
        for (const Attitude& preferred :
             {Attitude::free(), Attitude::hold(), aim(random.direction()),
              Attitude::orientation({.orientation = random.orientation()}),
              Attitude::rate({.angular_velocity = random.direction()})}) {
            for (const bool automatic : {false, true}) {
                if (automatic && preferred.mode == AttitudeMode::Rate) continue;  // not allowed
                const Attitude a =
                    automatic ? Attitude::automatic({.preferred = preferred}) : preferred;
                const StoppingEstimate e = estimate_stop(ship, state, a);
                const bool stops = e.status == Status::Ok && is_finite(e.distance) &&
                                   is_finite(e.time) && e.distance > 0 && e.time > 0;
                const bool never = e.status == Status::Underactuated && e.distance == infinity;
                CHECK((stops || never));
                CHECK(e == estimate_stop(ship, state, a));
            }
        }
    }
}

TEST_CASE("stopping: a hull whose jets both brake and steer stops in time") {
    // Balanced, with a main engine and jets half as strong fore and aft. The jets are part of the
    // strongest push, and steering takes them away from it.
    const double length = 5000, width = 1500, mass = 2700 * length * width * width * 0.3;
    const double across = mass * (length * length + width * width) / 12;
    Ship ship{.body = {.mass = mass,
                       .inertia = Mat3::diagonal(mass * width * width / 6, across, across)}};
    ship.thrusters.push_back(
        {.position = {-length / 2, 0, 0}, .direction = {1, 0, 0}, .max_thrust = mass * 0.05});
    const double jet = mass * 0.05 / 8, side_jet = across * pi / (800.0 * 800 * 0.4 * length);
    for (const double x : {-1.0, 1.0}) {
        for (const double y : {-1.0, 1.0}) {
            for (const double z : {-1.0, 1.0}) {
                const Vec3 corner{x * 0.4 * length, y * width / 2, z * width / 2};
                ship.thrusters.push_back(
                    {.position = corner, .direction = {-x, 0, 0}, .max_thrust = jet});
                ship.thrusters.push_back(
                    {.position = corner, .direction = {0, y, 0}, .max_thrust = side_jet});
                ship.thrusters.push_back(
                    {.position = corner, .direction = {0, 0, z}, .max_thrust = side_jet});
            }
        }
    }
    const Stop s{.ship = ship,
                 .start = {.velocity = {GENERATE(30.0, 40.0, 60.0), 0, 0}},
                 .attitude = Attitude::automatic()};
    const StoppingEstimate estimate = estimate_stop(s.ship, s.start, s.attitude);
    for (const double more : {1.01, 1.1, 1.2, 1.5}) {
        CAPTURE(more);
        CHECK_FALSE(flies_past(s, estimate, more * estimate.distance));
    }
}

TEST_CASE("stopping: a point on the bow comes to rest in time as well") {
    const double spin = GENERATE(2e-5, 5e-5);
    const Ship ship = stone_hull();
    const Vec3 bow = ahead * 15e3;
    const Attitude attitude = Attitude::automatic({.preferred = aim(ahead)});
    const BodyState start{.velocity = ahead * 30, .angular_velocity = Vec3{1, 0.5, 0} * spin};
    const double distance = 2 * estimate_stop(ship, start, attitude).distance;
    const Command order{.attitude = attitude,
                        .translation =
                            Translation::go_to({.target = {.position = ahead * distance + bow},
                                                .control_point = bow,
                                                .max_speed = 30,
                                                .position_tolerance = 10,
                                                .velocity_tolerance = 0.02})};
    const sim::Run run = sim::run(ship, start, always(order), 10, 10 * 3600);
    double furthest = 0;
    for (const sim::Sample& sample : run.samples) {
        furthest = std::fmax(furthest, sample.state.position.z);
    }
    CHECK(furthest < distance + 100);
    CHECK(run.last.report.translation.arrived);
}
