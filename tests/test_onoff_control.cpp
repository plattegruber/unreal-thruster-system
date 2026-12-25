// Closed loops with thrusters that are either off or at full thrust.
//
// One tick of an on/off jet is the smallest change of speed there is. The ship ends up drifting
// inside the tolerance rather than standing still, and the tolerances have to leave room for it.
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/generators/catch_generators_range.hpp>

#include "../examples/example_ship.h"
#include "control_ships.h"

using namespace test;
using namespace jetselect::literals;

namespace {

Ship on_off(Ship ship, std::size_t first = 0) {
    for (std::size_t i = first; i < ship.thrusters.size(); ++i) {
        ship.thrusters[i].throttling = Throttling::OnOff;
    }
    return ship;
}

Ship small_box() { return box_ship(1000, {1, 1, 1}, 100, Mat3::diagonal(700, 700, 700)); }

// Average thrust over the last fifth of a run, as a share of all there is.
double late_use(const sim::Run& run) {
    double sum = 0;
    const std::size_t first = run.samples.size() * 4 / 5;
    for (std::size_t i = first; i < run.samples.size(); ++i) sum += run.samples[i].total_thrust;
    return sum / (static_cast<double>(run.samples.size() - first) * total_cap(run.ship));
}

// The biggest change of turn rate, or speed, that one pulse of one thruster makes.
double turning_pulse(const Ship& ship, double dt) {
    double most = 0;
    for (const Thruster& t : ship.thrusters) {
        const Vec3 torque =
            cross(t.position - ship.body.center_of_mass, normalized(t.direction)) * t.max_thrust;
        // Along the torque, the inverse of the inertia is at least one over this.
        const Vec3 way = normalized(torque);
        double easiest = infinity;
        for (const Vec3 axis : {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, way}) {
            easiest = std::min(easiest, length(ship.body.inertia * axis));
        }
        most = std::max(most, length(torque) / easiest * dt);
    }
    return most;
}

double pushing_pulse(const Ship& ship, double dt) {
    double most = 0;
    for (const Thruster& t : ship.thrusters) most = std::max(most, t.max_thrust);
    return most * dt / ship.body.mass;
}

// How big a pulse is next to the turn rate from which the ship can still stop within `tolerance`
// about its weakest axis. Well below one, or the jets are too coarse. docs/api.md says so too.
double coarseness(const Ship& ship, double dt, double tolerance) {
    const double weakest = of_axes(analyze(ship).angular_acceleration).weakest;
    return turning_pulse(ship, dt) / std::sqrt(weakest * tolerance);
}

}  // namespace

TEST_CASE("on/off flight: turns end inside the tolerance and then the jets are quiet") {
    const int kind = GENERATE(0, 1, 2);
    const Ship smooth = kind == 0 ? small_box() : kind == 1 ? lopsided_box() : rocket();
    const Vec3 axis = GENERATE(Vec3{0, 1, 0}, Vec3{1, 2, 3});
    INFO("ship " << kind << ", axis " << axis.x << " " << axis.y << " " << axis.z);
    const Command command{.attitude = Attitude::orientation(
                              {.orientation = Quat::from_axis_angle(normalized(axis), 2)})};
    const sim::Run throttled = sim::run(smooth, {}, always(command), 0.02, 60);
    const sim::Run run = sim::run(on_off(smooth), {}, always(command), 0.02, 60);
    CHECK(run.attitude.settled_at < 1.2 * throttled.attitude.settled_at + 0.5);
    CHECK(late_error(run, &sim::Sample::attitude_error) < command.attitude.tolerance);
    CHECK(lost_arrivals(run, &Report::attitude) == 0);
    CHECK(late_use(run) < 1e-3);
}

TEST_CASE("on/off flight: travelling and stopping with nothing but on/off jets") {
    const bool lopsided = GENERATE(false, true);
    const Ship smooth = lopsided ? lopsided_box() : small_box();
    const Ship ship = on_off(smooth);
    INFO("lopsided " << lopsided);
    SECTION("travel") {
        const Command command{
            .attitude = Attitude::hold(),
            .translation = Translation::go_to({.target = {.position = {5, 3, 20}}})};
        const sim::Run run = sim::run(ship, {}, always(command), 0.02, 80);
        CHECK(run.translation.settled_at < 30);
        CHECK(run.translation.overshoot < command.translation.position_tolerance);
        CHECK(late_error(run, &sim::Sample::position_error) <
              command.translation.position_tolerance);
        CHECK(lost_arrivals(run, &Report::translation) == 0);
        CHECK(late_use(run) < 0.01);
    }
    SECTION("stop") {
        const Command command{.attitude = Attitude::hold(),
                              .translation = Translation::velocity({.velocity = {}})};
        const BodyState start{.velocity = {1, 2, 3}, .angular_velocity = {0.1, 0.2, -0.1}};
        const sim::Run run = sim::run(ship, start, always(command), 0.02, 60);
        CHECK(run.translation.settled_at < 25);
        // A pair of jets changes the turn rate of the smaller one by 5.7e-3 rad/s per tick, so it
        // may end up half of that off about each axis: sqrt(3) / 2 of it in all.
        CHECK(length(run.samples.back().state.angular_velocity) < (lopsided ? 2e-3 : 5e-3));
        CHECK(late_use(run) < 1e-3);
    }
}

TEST_CASE("on/off flight: doing nothing costs nothing") {
    const Ship ship = on_off(small_box());
    const Command command{.attitude = Attitude::orientation({}),
                          .translation = Translation::go_to({.target = {}})};
    // Slower than one pulse could correct, and well inside the tolerances.
    const BodyState start{.velocity = {1e-3, 0, 0}, .angular_velocity = {0, 1e-4, 0}};
    CHECK(sim::run(ship, start, always(command), 0.02, 20).impulse == 0);
}

TEST_CASE("on/off flight: a tug that has arrived hardly uses its jets") {
    Ship ship = make_tug();
    const double jet = GENERATE(440.0, 2000.0);
    for (std::size_t i = 1; i < ship.thrusters.size(); ++i) ship.thrusters[i].max_thrust = jet;
    ship = on_off(ship, 1);
    const bool automatic = GENERATE(false, true);
    INFO("jets of " << jet << " N, automatic " << automatic);
    const Attitude turned =
        Attitude::orientation({.orientation = Quat::from_axis_angle(normalized(Vec3{3, 3, 1}), 2)});
    const Command command{
        .attitude = automatic ? Attitude::automatic({.preferred = turned})
                              : Attitude::point({.body_axis = {1, 0, 0}, .toward = {0, 1, 1}}),
        .translation = Translation::go_to({.target = {.position = {3, 7, -5}}})};
    const double dt = 1.0 / 60;
    const sim::Run run = sim::run(ship, {}, always(command), dt, 140);
    CHECK(run.translation.settled_at < 50);
    double trip = 0, rest = 0;
    for (const sim::Sample& s : run.samples) (s.time < 50 ? trip : rest) += s.total_thrust;
    CHECK(rest < 0.03 * trip);  // over a minute and a half
}

TEST_CASE("on/off flight: a turn rate once reached stays reached") {
    Ship ship = on_off(make_tug(), 1);
    for (std::size_t i = 1; i < ship.thrusters.size(); ++i) {
        ship.thrusters[i].max_thrust = GENERATE(440.0, 1000.0);
    }
    const Command command{
        .attitude = Attitude::rate({.angular_velocity = {0, 0, 0.05}}),
        .translation = Translation::go_to({.target = {.position = {10, 5, 8}},
                                           .position_tolerance = 0.5,
                                           .velocity_tolerance = 0.01})};
    const sim::Run run = sim::run(ship, {}, always(command), 1.0 / 60, 200);
    CHECK(run.last.report.attitude.arrived);
    CHECK(lost_arrivals(run, &Report::attitude) == 0);
}

TEST_CASE("on/off flight: a steady push is made of pulses") {
    // The target speeds up, so the ship has to push all the time.
    const Ship ship = on_off(small_box());
    const Vec3 acceleration{0, 0, 0.05};
    const auto command = [&](double time, const BodyState&, const StepResult&) {
        return Command{.attitude = Attitude::hold(),
                       .translation = Translation::go_to(
                           {.target = {.position = acceleration * (0.5 * time * time),
                                       .velocity = acceleration * time,
                                       .acceleration = acceleration}})};
    };
    const sim::Run run = sim::run(ship, {}, command, 0.02, 60);
    CHECK(late_error(run, &sim::Sample::position_error) < 0.1);
    CHECK(late_error(run, &sim::Sample::velocity_error) < 0.02);
}

TEST_CASE("on/off flight: a throttled engine with on/off jets turns to burn") {
    const double dt = GENERATE(0.01, 0.02);
    INFO("dt " << dt);
    const Command command{
        .attitude = Attitude::automatic(),
        .translation = Translation::go_to({.target = {.position = {300, 200, -1000}}})};
    const sim::Run run = sim::run(on_off(rocket(), 1), {}, always(command), dt, 80);
    CHECK(run.translation.settled_at < 45);
    CHECK(run.translation.overshoot < command.translation.position_tolerance);
    CHECK(late_use(run) < 1e-3);
}

TEST_CASE("on/off flight: an engine too coarse for the job stays near the target") {
    // One tick of the engine makes 0.6 m/s, twelve times the velocity tolerance. The ship cannot
    // arrive, but it must neither leave nor keep the engine running.
    const Ship ship = on_off(rocket());
    const Command command{
        .attitude = Attitude::automatic(),
        .translation = Translation::go_to({.target = {.position = {300, 200, -1000}}})};
    const sim::Run run = sim::run(ship, {}, always(command), 0.02, 240);
    CHECK(late_error(run, &sim::Sample::position_error) < 20);
    CHECK(late_error(run, &sim::Sample::velocity_error) < 3 * pushing_pulse(ship, 0.02));
    CHECK(late_use(run) < 0.02);
}

TEST_CASE("on/off flight: random ships turn", "[random]") {
    const std::uint64_t seed = GENERATE(range(44'000'000u, 44'000'050u));
    INFO("seed " << seed);
    Random random(seed);
    const Quat from = random.orientation(), to = random.orientation();
    const Quat change = conjugate(from) * to;
    const Vec3 axis = Vec3{change.x, change.y, change.z} * (change.w < 0 ? -1 : 1);
    const double angle = 2 * std::atan2(length(axis), std::abs(change.w));
    const Command command{.attitude = Attitude::orientation({.orientation = to})};
    Ship ship;
    double allowed = 0, dt = 0;
    do {
        ship = on_off(steerable_ship(random, false));
        allowed = estimate_turn_time(ship, axis, angle);
        dt = allowed / random.power_of_ten(2, 3);
    } while (coarseness(ship, dt, command.attitude.tolerance) > 0.5);
    const sim::Run run = sim::run(ship, {.orientation = from}, always(command), dt, 4 * allowed);
    CHECK(run.attitude.settled_at < 1.75 * allowed);
    CHECK(late_error(run, &sim::Sample::attitude_error) < command.attitude.tolerance);
    CHECK(lost_arrivals(run, &Report::attitude) == 0);
    CHECK(late_use(run) < 0.02);
}

TEST_CASE("on/off flight: random ships travel", "[random]") {
    const std::uint64_t seed = GENERATE(range(45'000'000u, 45'000'030u));
    INFO("seed " << seed);
    Random random(seed);
    Ship ship;
    double push = 0, distance = 0, allowed = 0, dt = 0;
    do {
        ship = on_off(steerable_ship(random, false));
        push = of_axes(analyze(ship).linear_acceleration).weakest;
        distance = size_of(ship) * random.power_of_ten(0, 2);
        allowed = 2 * std::sqrt(2 * distance / push) +
                  estimate_turn_time(ship, random.direction(), pi);
        dt = allowed / 1000;
    } while (coarseness(ship, dt, 1_deg) > 0.5);
    // Room for the pulses, in speed and in how far they carry it.
    const double pulse = pushing_pulse(ship, dt);
    const double nearby =
        std::max(1e-3 * std::min(distance, size_of(ship)), 20 * pulse * pulse / push);
    const double slow = std::max(1e-3 * distance / allowed, 3 * pulse);
    const Command command{
        .attitude = Attitude::hold(),
        .translation =
            Translation::go_to({.target = {.position = random.direction() * distance},
                                .position_tolerance = nearby,
                                .velocity_tolerance = slow})};
    const BodyState start{.orientation = random.orientation()};
    const sim::Run run = sim::run(ship, start, always(command), dt, 2 * allowed);
    CHECK(run.translation.reported_arrival_at < 1.25 * allowed);
    CHECK(late_error(run, &sim::Sample::position_error) < 2 * nearby);
    CHECK(late_error(run, &sim::Sample::velocity_error) < 3 * slow);
}

TEST_CASE("on/off flight: a nose that is a little off does not hold up the engine") {
    // Small on/off jets have to make up for an engine that points aside, so the ship has to point
    // it better than the attitude tolerance asks for.
    const Ship ship = on_off(make_tug(), 1);
    const double off = GENERATE(0.2_deg, 0.45_deg);
    const Vec3 nose{0, 0, 1};
    const Command order{.attitude = Attitude::point({.body_axis = nose, .toward = nose}),
                        .translation = Translation::velocity(
                            {.velocity = nose * 175, .velocity_tolerance = 0.1})};
    const BodyState start{.orientation = Quat::from_axis_angle({1, 0, 0}, off)};
    const sim::Run run = sim::run(ship, start, always(order), 1.0 / 60, 30);
    const double at_best = 175 * ship.body.mass / ship.thrusters[0].max_thrust;
    CHECK(run.translation.reported_arrival_at < 1.4 * at_best);
}
