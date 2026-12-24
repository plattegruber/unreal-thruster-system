// Promises of the public API that hold whatever the solver and controller do inside.
#include <catch2/catch_test_macros.hpp>
#include <limits>
#include <type_traits>

#include "test_ship.h"

using namespace jetselect;

static_assert(std::is_trivially_copyable_v<Ship>);
static_assert(std::is_trivially_copyable_v<BodyState>);
static_assert(std::is_trivially_copyable_v<Command>);
static_assert(std::is_trivially_copyable_v<Memory>);
static_assert(std::is_trivially_copyable_v<StepResult>);
static_assert(std::is_trivially_copyable_v<guidance::RouteMemory>);

// Goals can be built at compile time.
static_assert(Attitude::hold().mode == AttitudeMode::Hold);
static_assert(Attitude::automatic().mode == AttitudeMode::Hold);
static_assert(Attitude::automatic().serve_translation);

static const double dt = 1.0 / 60.0;

static void check_within_caps(const Ship& ship, const StaticVector<ThrusterOutput>& outputs) {
    REQUIRE(outputs.size() == ship.thrusters.size());
    for (std::size_t i = 0; i < outputs.size(); ++i) {
        CHECK(is_finite(outputs[i].force));
        CHECK(outputs[i].thrust >= 0);
        CHECK(outputs[i].thrust <= ship.thrusters[i].max_thrust);
        CHECK(outputs[i].throttle >= 0);
        CHECK(outputs[i].throttle <= 1);
    }
}

static void check_all_off(const StaticVector<ThrusterOutput>& outputs) {
    for (const ThrusterOutput& o : outputs) {
        CHECK(o.thrust == 0);
        CHECK(o.force == Vec3{});
    }
}

TEST_CASE("factories carry every field across") {
    const Attitude a = Attitude::orientation({.orientation = {0, 1, 0, 0},
                                              .angular_velocity = {1, 2, 3},
                                              .max_rate = 4,
                                              .tolerance = 5});
    CHECK(a.mode == AttitudeMode::Orientation);
    CHECK(a.target_orientation == Quat{0, 1, 0, 0});
    CHECK(a.target_rate == Vec3{1, 2, 3});
    CHECK(a.max_rate == 4);
    CHECK(a.tolerance == 5);
    CHECK(Attitude::torque({.torque = {1, 2, 3}}).raw_torque == Vec3{1, 2, 3});
    CHECK(Attitude::rate({.angular_velocity = {1, 2, 3}}).target_rate == Vec3{1, 2, 3});

    const TargetPoint target{.position = {1, 2, 3}, .velocity = {4, 5, 6}, .acceleration = {7, 8, 9}};
    const Translation t = Translation::go_to({.target = target,
                                              .control_point = Vec3{1, 1, 1},
                                              .max_speed = 2,
                                              .position_tolerance = 3,
                                              .velocity_tolerance = 4,
                                              .pass_through = true});
    CHECK(t.mode == TranslationMode::GoTo);
    CHECK(t.pass_through);
    CHECK(t.target == target);
    CHECK(t.control_point == Vec3{1, 1, 1});
    CHECK(t.max_speed == 2);
    CHECK(t.position_tolerance == 3);
    CHECK(t.velocity_tolerance == 4);
    CHECK(Translation::match({.target = target}).target == target);
    CHECK_FALSE(Translation::match({.target = target}).control_point.has_value());
    CHECK(Translation::velocity({.velocity = {1, 0, 0}}).target.velocity == Vec3{1, 0, 0});
    CHECK(Translation::force({.force = {1, 0, 0}}).raw_force == Vec3{1, 0, 0});
}

TEST_CASE("step returns one in-range output per thruster") {
    const Ship ship = valid_ship();
    const Command command{.translation = Translation::velocity({.velocity = {0, 0, 1e6}})};
    const StepResult r = step(ship, {}, command, {}, dt);
    CHECK(r.report.status != Status::InvalidInput);
    check_within_caps(ship, r.thrusters);
}

TEST_CASE("allocate returns one in-range output per thruster") {
    const Ship ship = valid_ship();
    const Allocation r = allocate(ship, {.force = {0, 0, 1e9}, .torque = {0, 0, 1e9}}, {}, dt);
    CHECK(r.status != Status::InvalidInput);
    check_within_caps(ship, r.thrusters);
}

TEST_CASE("bad input switches everything off, says so, and leaves memory alone") {
    const Ship good = valid_ship();
    Memory memory;
    memory.steps = 7;
    const double bad = std::numeric_limits<double>::quiet_NaN();

    const auto check_rejected = [&](const Ship& ship, const BodyState& state,
                                    const Command& command, double step_length) {
        const StepResult r = step(ship, state, command, memory, step_length);
        CHECK(r.report.status == Status::InvalidInput);
        CHECK(r.thrusters.size() == ship.thrusters.size());
        CHECK(r.memory == memory);
        check_all_off(r.thrusters);
    };
    Ship broken = good;
    broken.thrusters[0].max_thrust = -1;
    check_rejected(broken, {}, {}, dt);
    check_rejected(good, {.position = {bad, 0, 0}}, {}, dt);
    check_rejected(good, {}, {.attitude = Attitude::torque({.torque = {bad, 0, 0}})}, dt);
    check_rejected(good, {}, {}, 0);
    check_rejected(good, {}, {}, bad);

    CHECK(allocate(good, {.force = {bad, 0, 0}}, memory, dt).status == Status::InvalidInput);
    CHECK(analyze(broken).status == Status::InvalidInput);
    CHECK(authority(good, {}).status == Status::InvalidInput);
}

TEST_CASE("the autopilot is step() with the memory carried for you") {
    const Ship ship = valid_ship();
    const Command command{.attitude = Attitude::hold()};
    Autopilot pilot{ship};
    Memory memory;
    for (int i = 0; i < 3; ++i) {
        const StepResult expected = step(ship, {}, command, memory, dt);
        memory = expected.memory;
        CHECK(pilot.step({}, command, dt) == expected);
    }
}

TEST_CASE("the autopilot can be rewound") {
    Autopilot pilot{valid_ship()};
    Memory marked;
    marked.steps = 42;
    marked.thrust[0] = 3;
    pilot.restore(marked);
    CHECK(pilot.snapshot() == marked);

    const StepResult first = pilot.step({}, {}, dt);
    pilot.restore(marked);
    CHECK(pilot.step({}, {}, dt) == first);
}
