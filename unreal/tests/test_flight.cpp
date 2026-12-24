#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <random>

#include "JetselectFlight.h"
#include "fake_chaos.h"

using namespace jetselect;
using namespace jetselect_unreal;
using Catch::Approx;

namespace {

bool close(Vec3 a, Vec3 b, double tolerance) { return length(a - b) <= tolerance; }

// 1000 kg, with its centre of mass away from the origin and inertia about tilted axes.
fake::Body make_body() {
    fake::Body body;
    body.mass = 1000;
    body.moments = {1500 * inertia_per_kg_m2, 2500 * inertia_per_kg_m2, 3000 * inertia_per_kg_m2};
    body.center = {40, -10, 5};
    body.mass_rotation = fake::FQuat(Quat::from_axis_angle({1, 1, 0}, 0.3));
    return body;
}

// Two thrusters each way along every axis, set apart so that they can also turn the ship.
Ship make_ship() {
    Ship ship;
    const Vec3 axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int i = 0; i < 3; ++i) {
        const Vec3 push = axes[i];
        const Vec3 arm = axes[(i + 1) % 3] * 3.0;
        for (const double side : {-1.0, 1.0}) {
            for (const double way : {-1.0, 1.0}) {
                ship.thrusters.push_back(
                    {.position = arm * side, .direction = push * way, .max_thrust = 2000});
            }
        }
    }
    return ship;
}

struct Flown {
    fake::Body body{};
    StepResult last{};
};

Flown fly_for(double seconds, fake::Body body, const FlightOrder& order,
              const Targets& start_targets = {}, const Frame& start_frame = {}) {
    const double dt = 1.0 / 60;
    const Ship ship = make_ship();
    FlightMemory flight;
    for (int i = 0; i * dt < seconds; ++i) {
        const double time = i * dt;
        Targets targets = start_targets;
        if (targets.attitude) targets.attitude->body = carried_forward(targets.attitude->body, time);
        if (targets.translation) {
            targets.translation->body = carried_forward(targets.translation->body, time);
        }
        Frame frame = start_frame;
        frame.position = frame.position + frame.velocity * time;

        const BodyReading self = read_body(body);
        const Wrench net = fly(flight, ship, self, order, targets, frame, dt);
        push_body<fake::DVector>(body, self.state.orientation, net);
        body.advance(dt);
    }
    return {body, flight.result};
}

}  // namespace

TEST_CASE("Reading a body moves its velocity from the centre of mass to the origin") {
    fake::Body body = make_body();
    body.position = {1000, 2000, 3000};
    body.orientation = fake::FQuat(Quat::from_axis_angle({0, 0, 1}, pi / 2));
    body.velocity = {500, 0, 0};
    body.spin = {0, 0, 2};
    const BodyReading reading = read_body(body);

    CHECK(reading.mass.mass == 1000);
    CHECK(close(reading.mass.center_of_mass, {0.4, -0.1, 0.05}, 1e-12));
    CHECK(close(reading.state.position, {10, 20, 30}, 1e-9));
    // The centre of mass is at (0.1, 0.4, 0.05) from the origin in the world, and moves at
    // w x r = (-0.8, 0.2, 0) relative to it.
    CHECK(close(reading.state.velocity, {5.8, -0.2, 0}, 1e-6));
    CHECK(close(reading.state.angular_velocity, {0, 0, 2}, 1e-9));

    Ship ship = make_ship();
    ship.body = reading.mass;
    CHECK(validate(ship).ok());
    CHECK(validate(reading.state).ok());
}

TEST_CASE("One push at the centre of mass equals a push at every thruster") {
    std::mt19937 random(7);
    std::uniform_real_distribution<double> number(-1, 1);
    const auto vector = [&] { return Vec3{number(random), number(random), number(random)}; };

    for (int trial = 0; trial < 100; ++trial) {
        const fake::Body start = make_body();
        const Quat orientation = Quat::from_axis_angle(vector(), 3 * number(random));
        Ship ship;
        ship.body = read_body(start).mass;
        StepResult result;
        for (int i = 0; i < 12; ++i) {
            ship.thrusters.push_back(
                {.position = vector() * 5.0, .direction = normalized(vector()), .max_thrust = 1000});
            result.thrusters.push_back({.force = vector() * 1000.0});
        }

        fake::Body together = start;
        push_body<fake::DVector>(together, orientation, net_wrench(ship, result));

        // What AddForceAtLocation does: the force, and its arm from the centre of mass crossed
        // with it, everything in cm.
        fake::Body separately = start;
        for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
            const Vec3 force =
                unreal_force<fake::DVector>(rotate(orientation, result.thrusters[i].force)).plain();
            const Vec3 arm = rotate(orientation, centimetres<fake::DVector>(
                                                     ship.thrusters[i].position -
                                                     ship.body.center_of_mass)
                                                     .plain());
            separately.AddForce(fake::DVector(force));
            separately.AddTorque(fake::DVector(cross(arm, force)));
        }
        together.advance(0.1);
        separately.advance(0.1);
        REQUIRE(close(together.velocity.plain(), separately.velocity.plain(), 1e-3));
        REQUIRE(close(together.spin.plain(), separately.spin.plain(), 1e-6));
    }
}

TEST_CASE("The ship turns to a rotation and stays there") {
    FlightOrder order;
    order.attitude = AttitudeOrder::Orientation;
    order.orientation = Quat::from_axis_angle({0.2, 1, 0.4}, 2.0);
    const Flown flown = fly_for(30, make_body(), order);
    const Quat reached = rotation(flown.body.orientation);
    CHECK(flown.last.report.status == Status::Ok);
    CHECK(flown.last.report.attitude.arrived);
    CHECK(close(rotate(reached, {1, 0, 0}), rotate(order.orientation, {1, 0, 0}), 0.02));
    CHECK(close(rotate(reached, {0, 0, 1}), rotate(order.orientation, {0, 0, 1}), 0.02));
    CHECK(length(flown.body.spin.plain()) < 0.01);
}

TEST_CASE("The ship aims at a place and holds its speed") {
    FlightOrder order;
    order.attitude = AttitudeOrder::PointAlong;
    order.body_axis = {0, 0, 1};
    order.aim = {1, 0, 0};
    order.translation = TranslationOrder::Velocity;
    order.velocity = {0, 7.5, 0};
    const Flown flown = fly_for(30, make_body(), order);
    CHECK(close(rotate(rotation(flown.body.orientation), {0, 0, 1}), {1, 0, 0}, 0.02));
    CHECK(close(flown.body.velocity.plain(), {0, 750, 0}, 2));  // cm/s
}

TEST_CASE("The ship goes to a place in centimetres and stops") {
    FlightOrder order;
    order.attitude = AttitudeOrder::Hold;
    order.translation = TranslationOrder::GoToPlace;
    order.place.position = metres(fake::DVector{5000, -3000, 1000});
    const Flown flown = fly_for(60, make_body(), order);
    const BodyReading end = read_body(flown.body);
    const Vec3 center =
        end.state.position + rotate(end.state.orientation, end.mass.center_of_mass);
    CHECK(close(center, {50, -30, 10}, 0.1));
    CHECK(length(flown.body.velocity.plain()) < 2);
    CHECK(flown.last.report.translation.arrived);
}

TEST_CASE("The ship keeps station with a spinning, moving target") {
    Target station;
    station.body.position = {30, 0, 0};
    station.body.velocity = {0, 3, 0};
    station.body.angular_velocity = {0, 0, 0.05};
    station.point = {0, 8, 0};
    FlightOrder order;
    order.attitude = AttitudeOrder::MatchTarget;
    order.translation = TranslationOrder::GoToTarget;
    Targets targets;
    targets.attitude = targets.translation = station;
    const double seconds = 90;
    const Flown flown = fly_for(seconds, make_body(), order, targets);

    const double end_time = std::ceil(seconds * 60) / 60;
    const BodyState body = carried_forward(station.body, end_time);
    const TargetPoint goal = guidance::point_on(body, station.point);
    const BodyReading end = read_body(flown.body);
    const Vec3 center =
        end.state.position + rotate(end.state.orientation, end.mass.center_of_mass);
    CHECK(close(center, goal.position, 0.2));
    CHECK(close(metres(flown.body.velocity), goal.velocity, 0.05));
    CHECK(close(rotate(end.state.orientation, {1, 0, 0}), rotate(body.orientation, {1, 0, 0}),
                0.03));
}

TEST_CASE("A moving reference frame does not change how the ship flies") {
    // Everything moves along at 80 m/s, and the ship is told to stop relative to that.
    const Frame frame{.position = {0, 0, 0}, .velocity = {80, 0, 0}};
    FlightOrder order;
    order.attitude = AttitudeOrder::Hold;
    order.translation = TranslationOrder::GoToPlace;
    order.place = {.position = {0, 20, 0}, .in_frame = true};
    fake::Body body = make_body();
    body.velocity = {8000, 0, 0};
    const Flown flown = fly_for(60, body, order, {}, frame);
    CHECK(close(flown.body.velocity.plain(), {8000, 0, 0}, 2));
    const BodyReading end = read_body(flown.body);
    const Vec3 center =
        end.state.position + rotate(end.state.orientation, end.mass.center_of_mass);
    CHECK(close(center, {80 * 60.0, 20, 0}, 1.5));
}

TEST_CASE("A ship whose target is destroyed neither brakes nor drifts") {
    const double dt = 1.0 / 60;
    const Ship ship = make_ship();
    FlightOrder order;
    order.attitude = AttitudeOrder::MatchTarget;
    order.translation = TranslationOrder::GoToTarget;
    Target station;
    station.body.position = {500 * 60.0, 200, 0};
    station.body.velocity = {500, 0, 0};

    fake::Body body = make_body();
    body.velocity = {50000, 0, 0};
    FlightMemory flight;
    Vec3 when_lost;
    for (int i = 0; i < 60 * 60; ++i) {
        Targets targets;
        if (i < 5 * 60) targets = {.attitude = station, .translation = station};
        if (i == 5 * 60) when_lost = metres(body.velocity);
        const BodyReading self = read_body(body);
        const Wrench net = fly(flight, ship, self, order, targets, {}, dt);
        push_body<fake::DVector>(body, self.state.orientation, net);
        // Something keeps nudging it.
        if (i >= 5 * 60) body.AddForce(fake::DVector(Vec3{0, 0, 100 * 50}));
        body.advance(dt);
        station.body = carried_forward(station.body, dt);
    }
    CHECK(length(when_lost) > 499);
    CHECK(close(metres(body.velocity), when_lost, 0.1));

    // An order with a new target starts afresh.
    order.translation = TranslationOrder::Velocity;
    fly(flight, ship, read_body(body), order, {}, {}, dt);
    CHECK(!flight.velocity_when_lost);
}
