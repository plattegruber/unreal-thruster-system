// The way a ship is flown from the bridge: "come to this heading", "slow down", "stop at that
// point", one order after another, each to a ship that is already moving.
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

constexpr Vec3 nose{0, 0, 1};

struct Case {
    Ship ship{};
    double cruise = 0;  // m/s
    double tick = 0;    // s
    double turn = 0;    // s, half a turn, from rest to rest
    double push = 0;    // m/s², of the engine
};
Case tug_or_hull(bool hull) {
    Case c = hull ? Case{.ship = stone_hull(), .cruise = 20, .tick = 10}
                  : Case{.ship = make_tug(), .cruise = 100, .tick = 1.0 / 30};
    c.turn = estimate_turn_time(c.ship, {1, 0, 0}, pi);
    c.push = c.ship.thrusters[0].max_thrust / c.ship.body.mass;
    return c;
}

BodyState cruising(Vec3 course, double speed) {
    return {.orientation = Quat::from_rotation_vector(normalized(cross(nose, course)) *
                                                      std::acos(dot(nose, course))),
            .velocity = course * speed};
}

Attitude along(Vec3 course) { return Attitude::point({.body_axis = nose, .toward = course}); }

Command stop_at(Vec3 place, Vec3 course, double max_speed, double tolerance) {
    return {.attitude = Attitude::automatic({.preferred = along(course)}),
            .translation = Translation::go_to({.target = {.position = place},
                                               .max_speed = max_speed,
                                               .position_tolerance = tolerance,
                                               .velocity_tolerance = 1e-3 * max_speed})};
}

double braking_distance(const Case& c) {
    return c.cruise * (c.cruise / (2 * 0.8 * c.push) + 1.3 * c.turn);
}

}  // namespace

TEST_CASE("orders: a heading and a speed at once do not fire the engine the wrong way") {
    const bool hull = GENERATE(false, true);
    const Case c = tug_or_hull(hull);
    const double angle = GENERATE(20_deg, 60_deg, 135_deg);
    const bool automatic = GENERATE(false, true);
    CAPTURE(hull, angle, automatic);
    const Vec3 course{0, std::sin(angle), std::cos(angle)};
    const Command command{
        .attitude = automatic ? Attitude::automatic({.preferred = along(course)}) : along(course),
        .translation = Translation::velocity(
            {.velocity = course * c.cruise, .velocity_tolerance = 0.01 * c.cruise})};
    const Run run =
        sim::run(c.ship, {}, always(command), c.tick, 3 * c.turn + 2 * c.cruise / c.push);

    CHECK(run.translation.settled_at < 1.3 * c.turn + 1.3 * c.cruise / c.push);
    CHECK(run.translation.peak_rate_error < 1.05 * c.cruise);
    CHECK(run.last.report.attitude.arrived);
    CHECK(run.last.report.translation.arrived);
}

TEST_CASE("orders: a cruising ship told to stop at a point starts to turn in time") {
    const bool hull = GENERATE(false, true);
    const Case c = tug_or_hull(hull);
    const double off_course = GENERATE(0.0, 0.1, 0.8);  // rad
    const double room = GENERATE(1.6, 4.0);
    CAPTURE(hull, off_course, room);
    const double distance = room * braking_distance(c);
    const Vec3 way{std::sin(off_course), 0, std::cos(off_course)};
    const Vec3 place = way * distance;
    double told = 0;
    bool first = true, early = false;
    const auto command = [&](double time, const BodyState& state, const StepResult& previous) {
        if (time > 0 && first) {
            told = previous.report.translation.time_to_go;
            first = false;
        }
        // With nothing else to do it has no business flying tail first for hours.
        const double left = length(place - state.position);
        early = early || (off_course == 0 && left > 2 * braking_distance(c) &&
                          rotate(state.orientation, nose).z < 0.9);
        return stop_at(place, way, c.cruise, 1e-4 * distance);
    };
    const double shortest = distance / c.cruise + c.cruise / (2 * c.push);
    const Run run =
        sim::run(c.ship, cruising(nose, c.cruise), command, c.tick, shortest + 1.5 * c.turn);

    double past = 0;
    for (const Sample& s : run.samples) {
        past = std::fmax(past, dot(s.state.position - place, way));
    }
    CHECK(past < 1e-4 * distance);
    CHECK_FALSE(early);
    CHECK(run.translation.settled_at < shortest + 0.7 * c.turn);
    CHECK(told == Catch::Approx(run.translation.settled_at).epsilon(0.15));
    CHECK(run.last.report.translation.arrived);
    CHECK(lost_arrivals(run, &Report::translation) == 0);
}

TEST_CASE("orders: a new order may come half-way through the last") {
    for (unsigned seed = 0; seed < 8; ++seed) {
        CAPTURE(seed);
        Random random(seed);
        const Case c = tug_or_hull(seed % 2 == 1);
        Ship ship = c.ship;
        ship.settings.priority = static_cast<Priority>(random.below(3));
        // Three orders that no one waits for, then one to stop.
        double from[4] = {};  // s
        Command orders[3];
        for (int i = 0; i < 3; ++i) {
            from[i + 1] = from[i] + c.turn * random.between(0.2, 1.5);
            const Vec3 course = random.direction();
            orders[i] = {.attitude = Attitude::automatic({.preferred = along(course)}),
                         .translation = Translation::velocity(
                             {.velocity = course * (c.cruise * random.between(0.2, 1)),
                              .velocity_tolerance = 0.01 * c.cruise})};
        }
        const double distance = 2 * braking_distance(c);
        Vec3 course{}, place{};
        double past = -distance;
        const auto command = [&](double time, const BodyState& state, const StepResult&) {
            for (int i = 0; i < 3; ++i) {
                if (time < from[i + 1]) return orders[i];
            }
            if (course == Vec3{}) {
                course = normalized(state.velocity);
                place = state.position + course * distance;
            }
            past = std::fmax(past, dot(state.position - place, course));
            return stop_at(place, course, c.cruise, 1e-4 * distance);
        };
        const Run run =
            sim::run(ship, {}, command, c.tick, from[3] + 3 * c.turn + 2 * distance / c.cruise);
        CHECK(past < 1e-4 * distance);
        CHECK(length(run.samples.back().state.position - place) < 1e-4 * distance);
        CHECK(run.last.report.translation.arrived);
        CHECK(run.last.report.attitude.arrived);
    }
}

TEST_CASE("orders: a stop far ahead is not mistaken for the speed that was just reached") {
    // Tail first, so the main engine could brake right away.
    const bool automatic = GENERATE(false, true);
    const double cruise = GENERATE(20.0, 100.0);
    CAPTURE(automatic, cruise);
    const Ship ship = make_tug();
    const double dt = 1.0 / 60;
    BodyState state = cruising({0, 0, 1}, cruise);
    state.orientation = Quat::from_axis_angle({1, 0, 0}, pi);
    const Attitude attitude = automatic ? Attitude::automatic() : Attitude::hold();
    const Command cruise_on{attitude, Translation::velocity({.velocity = state.velocity})};
    Memory memory;
    for (int i = 0; i < 30; ++i) memory = step(ship, state, cruise_on, memory, dt).memory;

    const double distance = 60 * cruise;
    const Command stop{attitude, Translation::go_to({.target = {.position = {0, 0, distance}},
                                                     .max_speed = cruise})};
    const StepResult first = step(ship, state, stop, memory, dt);
    const StepResult fresh = step(ship, state, stop, {}, dt);
    CHECK(first.report.status == Status::Ok);
    CHECK_FALSE(first.report.translation.arrived);
    CHECK(first.thrusters[0].throttle == 0);
    CHECK(first.report.translation.time_to_go > 55);
    CHECK(first.report.translation.time_to_go ==
          Catch::Approx(fresh.report.translation.time_to_go));
}

TEST_CASE("orders: with room ahead, a stop ordered in mid-turn waits until the engine points back") {
    // A freighter of 196 m whose jets only push sideways. It turns at more than its usual rate.
    const double mass = 2.47e8, half = 98;
    Ship ship{.body = {.mass = mass, .inertia = Mat3::diagonal(8.37e11, 9.38e11, 2.01e11)}};
    ship.thrusters.push_back(
        {.position = {0, 0, -half}, .direction = {0, 0, 1}, .max_thrust = 3.61e8});
    const auto jet = [&](Vec3 position, Vec3 direction) {
        ship.thrusters.push_back(
            {.position = position, .direction = direction, .max_thrust = 2.79e6});
    };
    for (const double end : {-half, half}) {
        for (const double way : {-1.0, 1.0}) {
            for (const double side : {-1.0, 1.0}) {
                jet({side * 43, 0, end}, {way, 0, 0});
                jet({side * 43, 0, end}, {0, way, 0});
                jet({0, side * 24.5, end}, {0, way, 0});
            }
        }
    }
    const Vec3 velocity{-20.13, 29.62, 18.62};
    const double cruise = length(velocity), distance = 5760;
    const BodyState start{
        .orientation = {-0.156184, -0.826146, 0.524814, -0.132890},
        .velocity = velocity,
        .angular_velocity = {-0.00224, 0.05304, -0.03595}};
    const Quat heading{-0.612296, 0.636972, 0.356128, -0.304193};
    const Attitude attitude = Attitude::automatic(
        {.preferred = Attitude::orientation({.orientation = heading})});
    const StoppingEstimate estimate = estimate_stop(ship, start, attitude);
    REQUIRE(estimate.distance < distance / 1.4);

    const Command stop{
        attitude, Translation::go_to({.target = {.position = velocity * (distance / cruise)},
                                      .max_speed = cruise,
                                      .position_tolerance = 0.2,
                                      .velocity_tolerance = 0.04})};
    const double planned = estimate.time + (distance - estimate.distance) / cruise;
    const Run run = sim::run(ship, start, always(stop), 0.2, 2 * planned);
    double most_crooked = 0;
    for (const Sample& s : run.samples) {
        const double burn = length(s.report.achieved.force) / mass;
        if (burn < 0.7 || length(s.state.velocity) < 0.5 * cruise) continue;
        const double facing = -dot(rotate(s.state.orientation, nose), velocity) / cruise;
        most_crooked = std::max(most_crooked, std::acos(std::min(facing, 1.0)));
    }
    CHECK(most_crooked < 0.35);
    CHECK(run.translation.reported_arrival_at < 1.35 * planned);
}
