// Whole flights with ships as someone would build them, start to finish.
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "../examples/example_ship.h"
#include "control_ships.h"

using namespace jetselect;
using namespace jetselect::literals;
using namespace test;
using sim::Run;
using sim::Sample;

namespace {

constexpr double tick = 1.0 / 60;

// What Unreal does to a ship: single precision and burning fuel.
sim::Options as_in_unreal() { return {.float_storage = true, .burn_propellant = true}; }

Ship fuelled(Ship ship) {
    ship.thrusters[0].exhaust_velocity = 3400;
    for (std::size_t i = 1; i < ship.thrusters.size(); ++i) {
        ship.thrusters[i].exhaust_velocity = 2200;
    }
    return ship;
}

// 100 km long, 2e12 kg. Four main engines give it a hundredth of a g; clusters at both ends turn
// it. Forward is +z.
Ship colossus() {
    const double mass = 2e12, across = mass * 1e10 / 12;
    Ship ship{.body = {.mass = mass, .inertia = Mat3::diagonal(across, across, mass * 5e7)}};
    for (const double x : {-5e3, 5e3}) {
        for (const double y : {-5e3, 5e3}) {
            ship.thrusters.push_back({.position = {x, y, -5e4},
                                      .direction = {0, 0, 1},
                                      .max_thrust = 5e10,
                                      .max_throttle_rate = 0.1});
        }
    }
    for (const double z : {-4.5e4, 4.5e4}) {
        for (const double side : {-1.0, 1.0}) {
            for (const Vec3 way :
                 {Vec3{0, 1, 0}, Vec3{0, -1, 0}, Vec3{-side, 0, 0}, Vec3{0, 0, side * z / 4.5e4}}) {
                ship.thrusters.push_back(
                    {.position = {side * 1e4, 0, z}, .direction = way, .max_thrust = 2e9});
            }
        }
    }
    return ship;
}

double speed(Vec3 velocity) { return length(velocity); }

// When and how a route was flown.
struct Leg {
    double time = infinity;  // when the next waypoint became the goal
    double miss = infinity;  // m, closest the ship came to this one
    Vec3 velocity{};         // when it did
};
struct Tour {
    Run run{};
    std::vector<Leg> legs{};
    double finished = infinity;
};

Tour fly(const Ship& ship, const guidance::Route& route, const Attitude& attitude, double duration,
         const sim::Options& options = {}) {
    Tour tour;
    tour.legs.resize(route.waypoints.size());
    guidance::RouteMemory memory;
    tour.run = sim::run(
        ship, {},
        [&](double time, const BodyState&, const StepResult& previous) {
            const std::size_t before = memory.current;
            const auto next = guidance::follow(route, previous.report.translation, memory);
            memory = next.memory;
            if (memory.current != before) tour.legs[before].time = time;
            if (next.finished) tour.finished = std::min(tour.finished, time);
            return Command{.attitude = attitude, .translation = next.translation};
        },
        tick, duration, options);
    for (const Sample& s : tour.run.samples) {
        for (std::size_t i = 0; i < tour.legs.size(); ++i) {
            // The path between two ticks is as good as straight.
            const Vec3 left = route.waypoints[i].target.position - s.state.position;
            const double along = dot(left, normalized(s.state.velocity));
            const double miss = std::abs(along) <= 0.5 * tick * speed(s.state.velocity)
                                    ? length(left - normalized(s.state.velocity) * along)
                                    : length(left);
            if (miss < tour.legs[i].miss) {
                tour.legs[i].miss = miss;
                tour.legs[i].velocity = s.state.velocity;
            }
        }
    }
    return tour;
}

}  // namespace

TEST_CASE("mission: a 12-tonne tug docks with a turning station") {
    // Half a kilometre out, tumbling slowly. First to a point in front of the port, then in at
    // walking pace, nose to the port and turning with the station all the while.
    const Ship ship = fuelled(make_tug());
    const Vec3 nose{0, 0, 5};
    const sim::Target station{.start = {.position = {300, -100, 400},
                                        .velocity = {0.5, 0, -0.2},
                                        .angular_velocity = {0, 0, 0.01}}};
    const Vec3 port{0, 40, 0};
    // Nose towards -y of the station.
    const Quat facing = Quat::from_axis_angle({1, 0, 0}, pi / 2);
    bool close = false;
    const auto goal = [&](double time, const BodyState&, const StepResult& previous) {
        const BodyState s = station.at(time);
        close = close || (previous.report.translation.arrived && previous.report.attitude.arrived);
        const Vec3 aim = close ? port : port + Vec3{0, 30, 0};
        return Command{.attitude = Attitude::orientation({.orientation = s.orientation * facing,
                                                          .angular_velocity = s.angular_velocity,
                                                          .tolerance = 0.5_deg}),
                       .translation = Translation::go_to({.target = guidance::point_on(s, aim),
                                                          .control_point = nose,
                                                          .max_speed = close ? 0.5 : infinity,
                                                          .position_tolerance = 0.05})};
    };
    const Run run =
        sim::run(ship, {.angular_velocity = {0.02, -0.03, 0.01}}, goal, tick, 400, as_in_unreal());
    REQUIRE(close);
    CHECK(run.last.report.translation.arrived);
    CHECK(run.last.report.attitude.arrived);
    CHECK(late_error(run, &Sample::position_error) < 0.01);
    CHECK(late_error(run, &Sample::velocity_error) < 0.002);
    CHECK(late_error(run, &Sample::attitude_error) < 0.1_deg);
    // The last 30 m: never through the port, never faster than told.
    double deepest = 0, fastest = 0;
    bool inside = false;
    for (const Sample& s : run.samples) {
        const BodyState at = station.at(s.time);
        const Vec3 tip = rotate(conjugate(at.orientation),
                                s.state.position + rotate(s.state.orientation, nose) - at.position);
        if (length(tip - port) < 29) inside = true;
        if (!inside) continue;
        deepest = std::max(deepest, port.y - tip.y);
        fastest = std::max(fastest, speed(s.velocity_error));
    }
    CHECK(deepest < 0.01);
    CHECK(fastest < 0.51);
    // About 26 m/s in all.
    CHECK(run.propellant < 160);
}

TEST_CASE("mission: holding formation with a leader that spins and speeds up") {
    const Ship ship = make_tug();
    const sim::Target leader{
        .start = {.position = {0, 0, 80}, .velocity = {3, 0, 0}, .angular_velocity = {0, 0.02, 0}},
        .acceleration = {0, 0.01, 0}};
    const Vec3 offset{0, 0, 60};
    const auto goal = [&](double time, const BodyState&, const StepResult&) {
        Command command = guidance::hold_station(leader.at(time), offset);
        command.translation.target.acceleration =
            command.translation.target.acceleration + leader.acceleration;
        return command;
    };
    const Run run = sim::run(ship, {}, goal, tick, 300, as_in_unreal());
    CHECK(run.translation.settled_at < 150);
    CHECK(late_error(run, &Sample::position_error) < 0.02);
    CHECK(late_error(run, &Sample::attitude_error) < 0.05_deg);
    CHECK(lost_arrivals(run, &Report::translation) == 0);
}

TEST_CASE("mission: a route with waypoints to pass through") {
    guidance::Route route;
    const auto add = [&](Vec3 position, Vec3 velocity) {
        route.waypoints.push_back({.target = {.position = position, .velocity = velocity}});
    };
    add({0, 0, 100}, {0, 3, 3});
    add({0, 100, 150}, {0, 5, 0});
    add({30, 220, 150}, {3, 4, 0});
    add({120, 250, 150}, {});

    SECTION("with jets all round") {
        const Ship ship = box_ship(5'000, {2, 2, 3}, 500, Mat3::diagonal(2.5e4, 2e4, 1.5e4));
        const Tour tour = fly(ship, route, Attitude::hold(), 220);
        CHECK(tour.finished < 150);
        for (std::size_t i = 0; i < 3; ++i) {
            CHECK(tour.legs[i].miss < 0.1);
            CHECK(speed(tour.legs[i].velocity - route.waypoints[i].target.velocity) < 0.5);
        }
        CHECK(late_error(tour.run, &Sample::position_error) < 1e-3);
    }
    SECTION("with a main engine that has to be turned") {
        const Tour tour = fly(make_tug(), route, Attitude::automatic(), 300);
        CHECK(tour.finished < 200);
        for (std::size_t i = 0; i < 3; ++i) CHECK(tour.legs[i].miss < 0.1);
        CHECK(late_error(tour.run, &Sample::position_error) < 0.1);
    }
}

TEST_CASE("mission: a 100-km ship turns round and moves") {
    // It weighs as much as a mountain and has all day.
    const Ship ship = colossus();
    const double dt = 1;
    SECTION("turning on the spot") {
        const Command command{
            .attitude = Attitude::orientation(
                {.orientation = Quat::from_axis_angle({0, 1, 0}, 90_deg), .tolerance = 0.1_deg}),
            .translation = Translation::go_to({.target = {}, .position_tolerance = 50})};
        const double best = estimate_turn_time(ship, {0, 1, 0}, 90_deg);
        const Run run = sim::run(ship, {}, always(command), dt, 3 * best, as_in_unreal());
        CHECK(run.attitude.settled_at < 1.3 * best);
        CHECK(run.attitude.overshoot < 1e-3);
        CHECK(run.translation.peak_error < 1);
    }
    SECTION("a thousand kilometres sideways, main engines first") {
        const Command command{
            .attitude = Attitude::automatic(),
            .translation = Translation::go_to({.target = {.position = {1e6, 0, 0}},
                                               .position_tolerance = 100,
                                               .velocity_tolerance = 0.5})};
        const Run run = sim::run(ship, {}, always(command), dt, 20'000, as_in_unreal());
        const double turns = estimate_turn_time(ship, {0, 1, 0}, 90_deg) +
                             estimate_turn_time(ship, {0, 1, 0}, 180_deg);
        CHECK(run.translation.settled_at < turns + 2 * std::sqrt(1e6 / 0.1));
        CHECK(run.translation.overshoot < 100);
        CHECK(run.last.report.translation.arrived);
        CHECK(lost_arrivals(run, &Report::translation) == 0);
    }
}

TEST_CASE("mission: a gimbaled main engine with small jets") {
    Ship ship = fuelled(make_tug());
    ship.thrusters[0].gimbal = Gimbal::cone(8_deg, 20_deg);
    ship.thrusters[0].max_throttle_rate = 2;
    // The tanks are not quite in line with the engine.
    ship.body.center_of_mass = {0.1, -0.05, 0.3};
    const Command command{
        .attitude = Attitude::automatic(
            {.preferred = Attitude::point({.body_axis = {0, 0, 1}, .toward = {1, 0, 0}})}),
        .translation = Translation::go_to({.target = {.position = {2'000, 500, -8'000}}})};
    const Run run = sim::run(ship, {}, always(command), tick, 120, as_in_unreal());
    CHECK(run.translation.settled_at < 80);
    CHECK(run.translation.overshoot < 1);
    CHECK(run.attitude.settled_at < 90);
    CHECK(late_error(run, &Sample::position_error) < 0.1);
    CHECK(lost_arrivals(run, &Report::translation) == 0);
    // The engine did the work, not the jets.
    CHECK(run.propellant > 0.9 * run.impulse / 3400);
    CHECK(run.propellant < 1.1 * run.impulse / 3400);
}

TEST_CASE("mission: on/off jets") {
    Ship ship = make_tug();
    for (std::size_t i = 1; i < ship.thrusters.size(); ++i) {
        ship.thrusters[i].throttling = Throttling::OnOff;
    }
    const Command command{
        .attitude =
            Attitude::automatic({.preferred = Attitude::orientation(
                                     {.orientation = Quat::from_axis_angle({1, 1, 0}, 60_deg)})}),
        .translation = Translation::go_to({.target = {.position = {0, 300, 1'000}}})};
    const Run run = sim::run(ship, {}, always(command), tick, 200, as_in_unreal());
    CHECK(run.translation.reported_arrival_at < 100);
    CHECK(late_error(run, &Sample::position_error) < 0.12);
    CHECK(late_error(run, &Sample::attitude_error) < 1.1_deg);
}

TEST_CASE("mission: engines fail on the way round a route") {
    // Losing a jet halfway takes some of the ship's strength. Losing the main engine for good
    // leaves it to the jets.
    guidance::Route route;
    route.waypoints.push_back({.target = {.position = {0, 0, 400}, .velocity = {0, 4, 4}}});
    route.waypoints.push_back({.target = {.position = {0, 300, 600}, .velocity = {0, 5, 0}}});
    route.waypoints.push_back({.target = {.position = {0, 500, 600}}});
    const bool main_engine = GENERATE(true, false);
    INFO("main engine fails: " << main_engine);
    sim::Options options;
    options.edit_ship = [&](double time, Ship& ship) {
        if (time < 30) return;
        ship.thrusters[main_engine ? 0 : 5].availability = Availability::Disabled;
    };
    const Tour tour = fly(make_tug(), route, Attitude::automatic(), 600, options);
    CHECK(tour.finished < 500);
    for (std::size_t i = 0; i < 2; ++i) CHECK(tour.legs[i].miss < 0.11);
    CHECK(late_error(tour.run, &Sample::position_error) < 0.1);
}

TEST_CASE("mission: hours of keeping station in fast-forward") {
    // Three hours at a fifth of a second per tick, next to a turning station, on/off jets and
    // throttled ones alike. Nothing may build up over time.
    const bool pulsed = GENERATE(false, true);
    INFO("on/off jets: " << pulsed);
    Ship ship = make_tug();
    const double dt = 0.2;
    if (pulsed) {
        for (std::size_t i = 1; i < ship.thrusters.size(); ++i) {
            ship.thrusters[i].throttling = Throttling::OnOff;
            ship.thrusters[i].max_thrust = 60;
        }
        ship.thrusters[0].availability = Availability::Disabled;
    }
    const BodyState station{.angular_velocity = {0, 0.001, 0}};
    const sim::Target path{.start = station};
    const auto goal = [&](double time, const BodyState&, const StepResult&) {
        Command c = guidance::hold_station(path.at(time), {50, 0, 0});
        c.translation.position_tolerance = 0.5;
        c.translation.velocity_tolerance = 0.02;
        return c;
    };
    const BodyState start{
        .position = {50, 0, 0}, .velocity = {0, 0, -0.05}, .angular_velocity = {0, 0.001, 0}};
    const Run run = sim::run(ship, start, goal, dt, 3 * 3600);
    double worst = 0, worst_turn = 0;
    for (const Sample& s : run.samples) {
        worst = std::max(worst, length(s.position_error));
        worst_turn = std::max(worst_turn, length(s.attitude_error));
    }
    CHECK(worst < 0.5);
    CHECK(worst_turn < 1_deg);
    CHECK(late_error(run, &Sample::position_error) < (pulsed ? 0.5 : 1e-6));
    // Keeping up with the circle takes m w² r = 0.6 N, or 6.5 kN s in all.
    CHECK(run.impulse < (pulsed ? 20'000 : 8'000));
}

TEST_CASE("mission: rewinding to a snapshot replays the same flight bit for bit") {
    Ship ship = make_tug();
    ship.thrusters[0].gimbal = Gimbal::cone(8_deg, 20_deg);
    ship.thrusters[1].throttling = Throttling::OnOff;
    ship.thrusters[2].throttling = Throttling::OnOff;
    const Command command{.attitude = Attitude::automatic(),
                          .translation = Translation::go_to(
                              {.target = {.position = {100, 200, -300}, .velocity = {1, 2, -3}},
                               .pass_through = true})};
    struct Moment {
        sim::Body body{};
        Memory memory{};
    };
    const auto fly_on = [&](Moment m, int ticks, std::vector<StepResult>& results) {
        for (int i = 0; i < ticks; ++i) {
            const BodyState state = sim::to_state(m.body, ship.body.center_of_mass);
            const StepResult r = step(ship, state, command, m.memory, tick);
            const Wrench w = sim::sum_of_forces(ship, r);
            sim::advance(m.body, ship.body, {.force = w.force, .torque = w.torque}, tick);
            m.memory = r.memory;
            results.push_back(r);
        }
        return m;
    };
    std::vector<StepResult> first, again;
    const Moment snapshot = fly_on({}, 700, first);
    first.clear();
    const Moment end = fly_on(snapshot, 1500, first);
    const Moment end_again = fly_on(snapshot, 1500, again);
    CHECK(first == again);
    CHECK(end.memory == end_again.memory);
    CHECK(end.body.position == end_again.body.position);
    CHECK(end.body.orientation == end_again.body.orientation);
}
