#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "jetselect/jetselect.h"

using namespace jetselect;
using Catch::Matchers::WithinAbs;

static void check_near(Vec3 a, Vec3 b) {
    CHECK_THAT(a.x, WithinAbs(b.x, 1e-9));
    CHECK_THAT(a.y, WithinAbs(b.y, 1e-9));
    CHECK_THAT(a.z, WithinAbs(b.z, 1e-9));
}

// Rotated a quarter turn about z and spinning about z at 2 rad/s.
static const BodyState spinner{
    .position = {100, 0, 0},
    .orientation = Quat::from_axis_angle({0, 0, 1}, 90_deg),
    .velocity = {0, 0, 5},
    .angular_velocity = {0, 0, 2},
};

TEST_CASE("a point on a spinning body moves with it") {
    // Local (3,0,0) sits at (0,3,0) from the origin. w x r = (-6,0,0), w x (w x r) = (0,-12,0).
    const TargetPoint p = guidance::point_on(spinner, {3, 0, 0});
    check_near(p.position, {100, 3, 0});
    check_near(p.velocity, {-6, 0, 5});
    check_near(p.acceleration, {0, -12, 0});
}

TEST_CASE("the acceleration of a point is about the centre of mass") {
    const TargetPoint p = guidance::point_on(spinner, {3, 0, 0}, {1, 0, 0});
    check_near(p.velocity, {-6, 0, 5});
    check_near(p.acceleration, {0, -8, 0});
}

TEST_CASE("a state given at the centre of mass is moved to the body origin") {
    const MassProperties body{.mass = 1, .center_of_mass = {1, 0, 0}, .inertia = Mat3::diagonal(1, 1, 1)};
    const BodyState s = BodyState::from_center_of_mass({10, 0, 0}, {0, 0, 0}, spinner.orientation,
                                                       spinner.angular_velocity, body);
    check_near(s.position, {10, -1, 0});
    check_near(s.velocity, {2, 0, 0});
    // Going back to the centre of mass recovers what we started with.
    const TargetPoint com = guidance::point_on(s, body.center_of_mass, body.center_of_mass);
    check_near(com.position, {10, 0, 0});
    check_near(com.velocity, {0, 0, 0});
    check_near(com.acceleration, {0, 0, 0});
}

TEST_CASE("point_at aims from the ship to the place") {
    const Attitude a = guidance::point_at(spinner, {0, 0, 1}, {100, 7, 0});
    CHECK(a.mode == AttitudeMode::Point);
    CHECK(a.body_axis == Vec3{0, 0, 1});
    CHECK(a.toward == Vec3{0, 7, 0});
}

TEST_CASE("hold_station turns with the other body") {
    const Command c = guidance::hold_station(spinner, {3, 0, 0});
    CHECK(c.translation.mode == TranslationMode::GoTo);
    CHECK(c.translation.target == guidance::point_on(spinner, {3, 0, 0}));
    CHECK(c.attitude.mode == AttitudeMode::Orientation);
    CHECK(c.attitude.target_orientation == spinner.orientation);
    CHECK(c.attitude.target_rate == spinner.angular_velocity);
    CHECK(validate(c).ok());
}

TEST_CASE("a route advances on arrival and finishes at the end") {
    guidance::Route route;
    route.waypoints.push_back({.target = {.position = {1, 0, 0}}});
    route.waypoints.push_back({.target = {.position = {2, 0, 0}}, .max_speed = 3});
    const GoalProgress travelling{};
    const GoalProgress arrived{.arrived = true};

    // A stale "arrived" from an earlier goal must not skip the first waypoint.
    guidance::RouteStep r = guidance::follow(route, arrived, {});
    CHECK(r.translation.target.position == Vec3{1, 0, 0});

    r = guidance::follow(route, travelling, r.memory);
    CHECK(r.translation.target.position == Vec3{1, 0, 0});

    r = guidance::follow(route, arrived, r.memory);
    CHECK(r.translation.target.position == Vec3{2, 0, 0});
    CHECK(r.translation.max_speed == 3);
    CHECK_FALSE(r.finished);

    r = guidance::follow(route, arrived, r.memory);
    CHECK(r.finished);
    CHECK(r.translation.target.position == Vec3{2, 0, 0});  // keeps holding the last one
}

TEST_CASE("a route passes through waypoints that have a velocity, except the last") {
    guidance::Route route;
    route.waypoints.push_back({.target = {.position = {1, 0, 0}}});
    route.waypoints.push_back({.target = {.position = {2, 0, 0}, .velocity = {3, 0, 0}}});
    route.waypoints.push_back({.target = {.position = {3, 0, 0}, .velocity = {3, 0, 0}}});
    guidance::RouteStep r = guidance::follow(route, {}, {});
    CHECK_FALSE(r.translation.pass_through);
    r = guidance::follow(route, {.arrived = true}, r.memory);
    CHECK(r.translation.pass_through);
    r = guidance::follow(route, {.arrived = true}, r.memory);
    CHECK_FALSE(r.translation.pass_through);
}

TEST_CASE("an empty route is finished and asks for nothing") {
    const guidance::RouteStep r = guidance::follow({}, {}, {});
    CHECK(r.finished);
    CHECK(r.translation == Translation::free());
}
