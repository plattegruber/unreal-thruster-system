// Flying through points without stopping, flown in closed loop.
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/generators/catch_generators_range.hpp>

#include "../examples/example_ship.h"
#include "control_ships.h"

using namespace test;
using namespace jetselect::literals;

namespace {

constexpr double tick = 1.0 / 60;

// 0.4 m/s² along the axes, and about 5 seconds for a quarter turn.
Ship box() { return box_ship(5'000, {2, 2, 3}, 500, Mat3::diagonal(2.5e4, 2e4, 1.5e4)); }

Command through(Vec3 position, Vec3 velocity, double max_speed = infinity) {
    return {
        .attitude = Attitude::hold(),
        .translation = Translation::go_to({.target = {.position = position, .velocity = velocity},
                                           .max_speed = max_speed,
                                           .pass_through = true})};
}

struct Pass {
    double time = infinity;  // when it was reported
    double miss = infinity;  // m, closest approach of the controlled point, between ticks too
    Vec3 velocity{};         // of that point at the time
    double fastest = 0;      // m/s, on the way
};
Pass pass_of(const sim::Run& run, const Command& command) {
    Pass pass;
    const Vec3 arm = command.translation.control_point.value_or(run.ship.body.center_of_mass);
    for (const sim::Sample& s : run.samples) {
        const Vec3 offset = rotate(s.state.orientation, arm);
        const Vec3 velocity = s.state.velocity + cross(s.state.angular_velocity, offset);
        const Vec3 left = command.translation.target.position - s.state.position - offset;
        const Vec3 way = normalized(velocity);
        const double along = dot(left, way);
        const bool between = std::abs(along) <= 0.51 * tick * length(velocity);
        const double miss = between ? length(left - way * along) : length(left);
        if (miss < pass.miss) {
            pass.miss = miss;
            pass.velocity = velocity;
        }
        pass.fastest = std::max(pass.fastest, length(velocity));
        if (s.report.translation.arrived) pass.time = std::min(pass.time, s.time);
    }
    return pass;
}

}  // namespace

TEST_CASE("passing: through the point at the velocity asked for") {
    const Vec3 velocity = GENERATE(Vec3{0, 0, 5}, Vec3{3, 0, 3}, Vec3{0, -4, 1});
    const Command command = through({10, -20, 100}, velocity);
    const sim::Run run = sim::run(box(), {}, always(command), tick, 90);
    const Pass pass = pass_of(run, command);
    CHECK(pass.time < 60);
    CHECK(pass.miss < 0.1);
    CHECK(length(pass.velocity - velocity) < 0.2);
    // Then it carries on that way until told otherwise.
    CHECK(length(run.body.velocity - velocity) < 1e-3);
    CHECK(run.last.report.translation.arrived);
    CHECK(lost_arrivals(run, &Report::translation) == 0);
}

TEST_CASE("passing: at speed it need not slow down") {
    // A long straight line at 40 m/s, and a point 5 m to one side of it.
    const Command command = through({5, 0, 2'000}, {0, 0, 40});
    const sim::Run run = sim::run(box(), {.velocity = {0, 0, 40}}, always(command), tick, 60);
    const Pass pass = pass_of(run, command);
    CHECK(pass.time < 51);
    CHECK(pass.miss < 0.1);
    CHECK(length(pass.velocity - Vec3{0, 0, 40}) < 0.2);
}

TEST_CASE("passing: goes through the point even if the velocity is out of the question") {
    // It would take 1250 m to get to 1000 m/s.
    const Command command = through({0, 0, 50}, {0, 0, 1'000});
    const Pass pass = pass_of(sim::run(box(), {}, always(command), tick, 40), command);
    CHECK(pass.time < 20);
    CHECK(pass.miss < 0.1);
}

TEST_CASE("passing: max_speed holds") {
    const Command command = through({30, 0, 200}, {0, 0, 4}, 4);
    const Pass pass = pass_of(sim::run(box(), {}, always(command), tick, 120), command);
    CHECK(pass.time < 80);
    CHECK(pass.miss < 0.1);
    CHECK(pass.fastest < 4.1);
}

TEST_CASE("passing: with a point on the hull while the ship turns") {
    Command command = through({0, 40, 100}, {0, 3, 3});
    command.translation.control_point = Vec3{1, -2, 5};
    command.attitude =
        Attitude::orientation({.orientation = Quat::from_axis_angle({1, 1, 0}, 100_deg)});
    const Pass pass = pass_of(sim::run(box(), {}, always(command), tick, 90), command);
    CHECK(pass.time < 60);
    CHECK(pass.miss < 0.1);
    CHECK(length(pass.velocity - Vec3{0, 3, 3}) < 0.3);
}

TEST_CASE("passing: old states, single precision, slow throttles and a wrong mass") {
    const int kind = GENERATE(0, 1, 2);
    INFO("kind " << kind);
    Ship ship = box();
    sim::Options options;
    if (kind == 0) {
        options.float_storage = true;
        options.lag_ticks = 2;
    }
    if (kind == 1) slow_throttles(ship, 1);
    if (kind == 2) {
        options.true_body = ship.body;
        options.true_body->mass *= 1.3;
    }
    const Command command = through({10, -20, 100}, {0, 3, 4});
    const Pass pass = pass_of(sim::run(ship, {}, always(command), tick, 90, options), command);
    CHECK(pass.time < 70);
    // The library can only go by the state it is given.
    CHECK(pass.miss < 0.1 + options.lag_ticks * tick * 6);
}

TEST_CASE("passing: with a main engine that has to be turned") {
    // Far enough for the engine to pay off, and then the jets see to the last bit.
    Command command = through({200, 0, 1'500}, {8, 0, 0});
    command.attitude = Attitude::automatic();
    const sim::Run run = sim::run(make_tug(), {}, always(command), tick, 120);
    const Pass pass = pass_of(run, command);
    CHECK(pass.time < 90);
    CHECK(pass.miss < 0.1);
    CHECK(length(pass.velocity - Vec3{8, 0, 0}) < 0.5);
}

TEST_CASE("passing: a target that moves is matched instead") {
    const sim::Target target{.start = {.position = {20, 0, 60}, .velocity = {1, 0, 0}}};
    const auto goal = [&](double time, const BodyState&, const StepResult&) {
        return through(target.at(time).position, {1, 0, 0});
    };
    const sim::Run run = sim::run(box(), {}, goal, tick, 90);
    CHECK(run.translation.settled_at < 60);
    CHECK(late_error(run, &sim::Sample::position_error) < 1e-6);
    CHECK(run.last.report.translation.arrived);
}

TEST_CASE("passing: a route along points of a turning station") {
    // The corridor turns with the station, so every point of it moves.
    const sim::Target station{.start = {.angular_velocity = {0, 0, 0.01}}};
    guidance::RouteMemory memory;
    double finished = infinity;
    const auto goal = [&](double time, const BodyState&, const StepResult& previous) {
        guidance::Route route;
        for (const double y : {90.0, 60.0, 45.0}) {
            route.waypoints.push_back({.target = guidance::point_on(station.at(time), {0, y, 0})});
        }
        const auto next = guidance::follow(route, previous.report.translation, memory);
        memory = next.memory;
        if (next.finished) finished = std::min(finished, time);
        return Command{.attitude = Attitude::hold(), .translation = next.translation};
    };
    const sim::Run run = sim::run(box(), {.position = {0, 150, 0}}, goal, tick, 150);
    CHECK(finished < 110);
    CHECK(late_error(run, &sim::Sample::position_error) < 0.01);
}

TEST_CASE("passing: random ships on random routes", "[random]") {
    const int seed = GENERATE(range(0, 16));
    INFO("seed " << seed);
    Random random(static_cast<unsigned>(seed) + 4000);
    const bool engine = seed % 2 == 1;
    const Ship ship = steerable_ship(random, engine);
    double turn = 0;
    for (const Vec3 axis : {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}}) {
        turn = std::max(turn, estimate_turn_time(ship, axis, pi));
    }
    const double push = of_axes(analyze(ship).linear_acceleration).weakest;
    // Legs that take from about half as long as a half turn to ten times that.
    const double leg_time = turn * random.power_of_ten(-0.3, 1);
    const double leg = push * leg_time * leg_time / 4;
    const double dt = std::min(turn, leg_time) / 400;
    guidance::Route route;
    Vec3 position{};
    for (int i = 0; i < 3; ++i) {
        position = position + random.direction() * (leg * random.between(0.5, 1.5));
        const double speed = i < 2 ? std::sqrt(push * leg) * random.power_of_ten(-1, 0.3) : 0;
        route.waypoints.push_back(
            {.target = {.position = position, .velocity = random.direction() * speed},
             .position_tolerance = 0.01 * leg,
             .velocity_tolerance = 0.01 * std::sqrt(push * leg)});
    }
    guidance::RouteMemory memory;
    double finished = infinity;
    const double patience = 30 * leg_time + 15 * turn;
    const auto goal = [&](double time, const BodyState&, const StepResult& previous) {
        const auto next = guidance::follow(route, previous.report.translation, memory);
        memory = next.memory;
        if (next.finished) finished = std::min(finished, time);
        return Command{.attitude = engine ? Attitude::automatic() : Attitude::hold(),
                       .translation = next.translation};
    };
    // Stop simulating once it is there.
    BodyState state{};
    Memory carried;
    StepResult last;
    sim::Body body = sim::from_state(state, ship.body.center_of_mass);
    for (double time = 0; time < patience && finished == infinity; time += dt) {
        state = sim::to_state(body, ship.body.center_of_mass);
        last = step(ship, state, goal(time, state, last), carried, dt);
        carried = last.memory;
        const Wrench w = sim::sum_of_forces(ship, last);
        sim::advance(body, ship.body, {.force = w.force, .torque = w.torque}, dt);
    }
    CHECK(finished < infinity);
}
