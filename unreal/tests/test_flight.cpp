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

        fly_body<fake::DVector, fake::DQuat>(flight, body, ship, order, targets, frame, dt, true);
        body.advance(dt);
    }
    return {body, flight.result};
}

// A hull of solid stone, five times as long as it is wide, with jets for a given acceleration at
// its corners. What it does in a step is far below what single precision resolves. It lies at an
// odd angle, since single precision is much finer next to no rotation at all.
const Quat odd_angle = Quat::from_axis_angle({1, 2, 3}, 1.1);
struct Giant {
    fake::Body body{};
    Ship ship{};
};
Giant make_giant(double length, double acceleration, double main_engine = 0) {
    Giant g;
    const double width = length / 5, mass = 2700 * length * width * width;
    const double along = mass * width * width / 6;
    const double across = mass * (length * length + width * width) / 12;
    g.body.orientation = fake::FQuat(odd_angle);
    g.body.mass = static_cast<float>(mass);
    g.body.moments = {along * inertia_per_kg_m2, across * inertia_per_kg_m2,
                      across * inertia_per_kg_m2};
    const Vec3 half{length / 2, width / 2, width / 2};
    for (int i = 0; i < 24; ++i) {
        const double x = i & 1 ? 1 : -1, y = i & 2 ? 1 : -1, z = i & 4 ? 1 : -1;
        const Vec3 inward[] = {{-x, 0, 0}, {0, -y, 0}, {0, 0, -z}};
        g.ship.thrusters.push_back({.position = {x * half.x, y * half.y, z * half.z},
                                    .direction = inward[i / 8],
                                    .max_thrust = mass * acceleration / 4});
    }
    if (main_engine > 0) {
        g.ship.thrusters.push_back({.position = {-half.x, 0, 0},
                                    .direction = {1, 0, 0},
                                    .max_thrust = mass * main_engine});
    }
    return g;
}

Vec3 point_of(const fake::Body& body, Vec3 point) {
    return metres(body.position) + rotate(rotation(body.orientation), point);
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
    // As exactly as a rotation in single precision places a centre of mass 40 cm away.
    CHECK(close(reading.state.position, {10, 20, 30}, 1e-7));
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

TEST_CASE("The stopping distance holds, also in a moving reference frame") {
    // A freighter of 100 m flies nose first at 40 m/s past a station, which itself moves at 80 m/s.
    const Vec3 course = rotate(odd_angle, {1, 0, 0});
    const Frame frame{.position = {7, 8, 9}, .velocity = {0, 80, 0}};
    Giant g = make_giant(100, 0.2, 5);
    const Vec3 velocity = course * 40 + frame.velocity;
    g.body.velocity = {static_cast<float>(velocity.x * 100), static_cast<float>(velocity.y * 100),
                       static_cast<float>(velocity.z * 100)};
    FlightOrder order;
    order.attitude = AttitudeOrder::PointAlong;
    order.aim = course;
    order.max_speed = 40;
    order.position_tolerance = 1;
    const double held = stopping_estimate(g.ship, read_body(g.body), order, {}, frame).distance;
    order.turn_to_burn = true;
    const double turning = stopping_estimate(g.ship, read_body(g.body), order, {}, frame).distance;
    CAPTURE(held, turning);
    CHECK(turning < 0.5 * held);
    // Whatever it is doing now, such as flying by hand with flight assist.
    for (const TranslationOrder now :
         {TranslationOrder::Free, TranslationOrder::BodyVelocity, TranslationOrder::BodyForce}) {
        order.translation = now;
        CHECK(stopping_estimate(g.ship, read_body(g.body), order, {}, frame).distance == turning);
    }

    const BodyReading start = read_body(g.body);
    const Vec3 center =
        start.state.position + rotate(start.state.orientation, start.mass.center_of_mass);
    struct Case {
        double share;
        bool component;  // told to go to the station with an offset, and not to a place beside it
    };
    for (const auto& [share, component] : {Case{0.75, false}, Case{1.02, false}, Case{1.02, true}}) {
        const Vec3 place = center + course * (turning * share) - frame.position;
        order.translation = component ? TranslationOrder::GoToTarget : TranslationOrder::GoToPlace;
        order.place = {.position = place, .in_frame = true};
        order.offset = place;
        fake::Body body = g.body;
        FlightMemory flight;
        const double dt = 1.0 / 30;
        double past = -infinity;
        for (int i = 0; i * dt < turning; ++i) {
            Frame now = frame;
            now.position = frame.position + frame.velocity * (i * dt);
            Targets targets;
            if (component) {
                targets.translation = Target{
                    .body = {.position = now.position, .velocity = now.velocity}};
            }
            fly_body<fake::DVector, fake::DQuat>(flight, body, g.ship, order, targets, now, dt,
                                                 true);
            const BodyReading reading = read_body(body);
            const Vec3 middle = reading.state.position +
                                rotate(reading.state.orientation, reading.mass.center_of_mass);
            past = std::fmax(past, dot(middle - now.position - place, course));
            if (past > order.position_tolerance || flight.result.report.translation.arrived) break;
            body.advance(dt);
        }
        CAPTURE(share, component, past);
        CHECK((past > order.position_tolerance) == (share < 1));
    }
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
        fly_body<fake::DVector, fake::DQuat>(flight, body, ship, order, targets, {}, dt, true);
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

TEST_CASE("A giant brings its bow to a place and says so") {
    for (const double size : {10e3, 50e3, 100e3}) {
        CAPTURE(size);
        const double dt = 1.0 / 30;
        Giant g = make_giant(size, 0.02);
        const Vec3 bow{size / 2, 0, 0};
        FlightOrder order;
        order.attitude = AttitudeOrder::Orientation;
        order.orientation = Quat::from_axis_angle({0, 0, 1}, 0.002) * odd_angle;
        order.angle_tolerance = 1e-4;
        order.translation = TranslationOrder::GoToPlace;
        order.control_point = bow;
        order.place.position = rotate(order.orientation, bow) + Vec3{40, 10, 0};
        order.position_tolerance = 0.2;
        order.velocity_tolerance = 0.005;
        FlightMemory flight;
        int left_again = 0;
        bool arrived = false;
        for (int i = 0; i * dt < 900; ++i) {
            fly_body<fake::DVector, fake::DQuat>(flight, g.body, g.ship, order, {}, {}, dt, true);
            g.body.advance(dt);
            const bool now = flight.result.report.translation.arrived;
            left_again += arrived && !now;
            arrived = now;
        }
        CHECK(arrived);
        CHECK(left_again == 0);
        CHECK(flight.result.report.attitude.arrived);
        CHECK(close(point_of(g.body, bow), order.place.position, 0.1));
    }
}

TEST_CASE("Pushes too weak for single precision add up all the same") {
    // 1 km/s sideways, and 0.5 mm/s^2 of thrust to change it with. A step's worth is a tenth of
    // the last digit.
    const double dt = 1.0 / 60;
    Giant g = make_giant(20e3, 5e-4);
    g.body.velocity = {60000, 80000, 0};
    FlightOrder order;
    order.attitude = AttitudeOrder::Hold;
    order.translation = TranslationOrder::Velocity;
    order.velocity = Vec3{600, 800, 0} + rotate(odd_angle, {0, 0.1, 0});
    FlightMemory flight;
    int steps = 0;
    while (steps * dt < 600 && !flight.result.report.translation.arrived) {
        fly_body<fake::DVector, fake::DQuat>(flight, g.body, g.ship, order, {}, {}, dt, true);
        g.body.advance(dt);
        ++steps;
    }
    CHECK(steps * dt == Approx(0.1 / 5e-4).margin(30));
    CHECK(close(metres(g.body.velocity), order.velocity, 0.011));
}

TEST_CASE("Weak brakes work at high speed") {
    // The engine that brought it to 600 m/s cannot push back, and jets have to stop it. Their push
    // is less than half of the last digit per step.
    const double dt = 1.0 / 60;
    Giant g = make_giant(10e3, 1e-3, 0.05);
    const Vec3 ahead = rotate(odd_angle, {1, 0, 0});
    g.body.velocity = centimetres<fake::FVector>(ahead * 600);
    FlightOrder order;
    order.attitude = AttitudeOrder::Hold;
    order.translation = TranslationOrder::GoToPlace;
    order.place.position = ahead * 1.8e8;  // no closer than it can stop
    FlightMemory flight;
    for (int i = 0; i < 120 * 60; ++i) {
        fly_body<fake::DVector, fake::DQuat>(flight, g.body, g.ship, order, {}, {}, dt, true);
        g.body.advance(dt);
    }
    CHECK(dot(metres(g.body.velocity), ahead) == Approx(600 - 1e-3 * 120).margin(0.002));
}

TEST_CASE("A small ship docks far from the middle of a giant that hardly turns") {
    // Its spin is there to read but, in single precision, too slow to ever turn it. At the port
    // that would make 5 cm/s.
    const double dt = 1.0 / 60;
    Giant giant = make_giant(100e3, 0.01);
    giant.body.spin = {0, 0, 1e-6};
    giant.body.velocity = {2000, 0, 0};
    fake::Body body = make_body();
    const Ship ship = make_ship();
    const Vec3 port{49e3, 10010, 0};
    body.position = centimetres<fake::DVector>(rotate(odd_angle, port + Vec3{20, 50, 0}));
    body.velocity = giant.body.velocity;

    FlightOrder order;
    order.attitude = AttitudeOrder::Hold;
    order.translation = TranslationOrder::GoToTarget;
    FlightMemory flight;
    SpinWatch watch;
    int late = 0;
    for (int i = 0; i * dt < 180; ++i) {
        const BodyReading read = read_body(giant.body);
        Motion moving = motion_of(read);
        moving.spin = watch.see(&giant, moving.orientation, moving.spin, dt);
        Targets targets;
        targets.translation = Target{.body = with_motion(read, moving).state, .point = port};
        fly_body<fake::DVector, fake::DQuat>(flight, body, ship, order, targets, {}, dt, true);
        body.advance(dt);
        giant.body.advance(dt);
        late += i * dt > 60 && !flight.result.report.translation.arrived;
    }
    CHECK(giant.body.orientation.plain() == fake::FQuat(odd_angle).plain());
    CHECK(late == 0);
}

TEST_CASE("A giant that turns stays in place, however far off its origin is") {
    // Only its spin is held. 15 km from the centre of mass, the rounding of each rotation moves
    // the origin by millimetres.
    const double dt = 1.0 / 60;
    for (const double rate : {1e-4, 1e-3}) {
        CAPTURE(rate);
        Giant g = make_giant(30e3, 0.02);
        const Vec3 off{15e3, 0, 0};
        for (Thruster& t : g.ship.thrusters) t.position = t.position + off;
        g.body.center = centimetres<fake::DVector>(off);
        g.body.spin = fake::FVector(rotate(odd_angle, {0, 0, rate}));
        const auto center = [&] {
            return metres(g.body.position) + arm_of_center(g.body);
        };
        const Vec3 start = center();
        FlightMemory flight;
        for (int i = 0; i * dt < 300; ++i) {
            fly_body<fake::DVector, fake::DQuat>(flight, g.body, g.ship, {}, {}, {}, dt, true);
            g.body.advance(dt);
        }
        CHECK(length(center() - start) < 1e-3);
    }
}

TEST_CASE("A weak giant falls along with a station that game code moves") {
    // The game pulls both round a planet, but no order mentions that. The ship can only do a
    // tenth of it.
    const double dt = 1.0 / 60, speed = 1000, gravity = 0.01, turning = gravity / speed;
    const double radius = speed / turning;
    const auto station_at = [&](double t) {
        const double a = turning * t;
        return Vec3{radius * std::sin(a), radius * (std::cos(a) - 1), 0};
    };
    Giant g = make_giant(20e3, 1e-3);
    const Vec3 place{0, 0, 12e3};
    g.body.position = centimetres<fake::DVector>(place + Vec3{2, -1, 1});
    g.body.velocity = {speed * 100, 0, 0};
    FlightOrder order;
    order.attitude = AttitudeOrder::Hold;
    order.translation = TranslationOrder::GoToPlace;
    order.place = {.position = place, .in_frame = true};
    FlightMemory flight;
    MotionTrack track({.velocity = {speed, 0, 0}});
    int late = 0;
    for (int i = 0; i * dt < 600; ++i) {
        const double time = i * dt;
        // The game has moved the station to where it will be after the step.
        const BodyState seen = track.see(station_at(time + dt), {}, dt);
        const Vec3 pull = Vec3{-std::sin(turning * time), -std::cos(turning * time), 0} * gravity;
        g.body.AddForce(fake::DVector(pull * (100 * static_cast<double>(g.body.mass))));
        Target station{.body = carried_forward(seen, -dt)};
        station.body.velocity = station.body.velocity - shared_fall(g.body, order, dt);
        fly_body<fake::DVector, fake::DQuat>(flight, g.body, g.ship, order, {},
                                             frame_of(station), dt, true);
        g.body.advance(dt);
        if (time < 300) continue;
        late += !flight.result.report.translation.arrived;
    }
    CHECK(late == 0);
    CHECK(close(metres(g.body.position), station_at(600) + place, 0.1));
}

TEST_CASE("A ship docks at the rim of a station that game code turns") {
    // The plugin samples the station and gives the port as a point on it.
    const double dt = 1.0 / 60, rate = 0.02;
    const Vec3 port{500, 0, 0};
    const auto station_at = [&](double t) {
        return Quat::from_axis_angle({0, 0, 1}, rate * t);
    };
    fake::Body body = make_body();
    body.position = centimetres<fake::DVector>(port + Vec3{30, 0, 0});
    body.velocity = {0, rate * 53000, 0};
    FlightOrder order;
    order.attitude = AttitudeOrder::MatchTarget;
    order.translation = TranslationOrder::GoToTarget;
    order.control_point = Vec3{-3, 0, 0};
    FlightMemory flight;
    MotionTrack track(BodyState{});
    int late = 0;
    double off = 0;
    for (int i = 0; i * dt < 200; ++i) {
        const BodyState seen = track.see({}, station_at((i + 1) * dt), dt);
        const Target target{.body = carried_forward(seen, -dt), .point = port};
        fly_body<fake::DVector, fake::DQuat>(flight, body, make_ship(), order,
                                             {.attitude = target, .translation = target}, {}, dt,
                                             true);
        body.advance(dt);
        if (i * dt < 100) continue;
        late += !flight.result.report.translation.arrived;
        off = std::fmax(off, length(point_of(body, *order.control_point) -
                                    rotate(station_at((i + 1) * dt), port)));
    }
    CHECK(late == 0);
    CHECK(off < 0.05);
}

TEST_CASE("The watch over a spin finds what single precision makes of it") {
    const double dt = 1.0 / 60;
    for (const double rate : {0.0, 1e-7, 3e-6, 1e-5, 1e-3, 0.3}) {
        CAPTURE(rate);
        fake::Body body = make_body();
        body.orientation = fake::FQuat(odd_angle);
        body.moments = {1e7, 1e7, 1e7};
        body.spin = {0, 0, rate};
        SpinWatch watch;
        Vec3 seen;
        Quat before;
        for (int i = 0; i < 3600; ++i) {
            const Quat now = rotation(body.orientation);
            if (i == 2400) before = now;
            seen = watch.see(&body, now, plain(body.spin), dt);
            body.advance(dt);
        }
        const Vec3 turned =
            rotation_vector(rotation(body.orientation) * conjugate(before)) * (1.0 / 20);
        if (rate < 0.1) CHECK(close(seen, turned, 1e-6));
        CHECK(close(seen, {0, 0, rate}, 4e-6));
    }
}

TEST_CASE("What something else does to the ship is not undone") {
    const double dt = 1.0 / 60;
    Giant g = make_giant(10e3, 0.01);
    FlightOrder order;  // free: no thrust at all
    FlightMemory flight;
    const auto step = [&] {
        fly_body<fake::DVector, fake::DQuat>(flight, g.body, g.ship, order, {}, {}, dt, true);
        g.body.advance(dt);
    };
    g.body.velocity = {10000, 0, 0};
    for (int i = 0; i < 10; ++i) step();
    g.body.velocity = {10000.01, 0, 0};
    g.body.spin = {0, 1e-6, 0};
    const Quat nudged = Quat::from_axis_angle({0, 0, 1}, 1e-3) * odd_angle;
    g.body.orientation = fake::FQuat(nudged);
    for (int i = 0; i < 10; ++i) step();
    CHECK(g.body.velocity.X == 10000.01f);
    CHECK(g.body.spin.Y == 1e-6f);
    CHECK(length(rotation_vector(rotation(g.body.orientation) * conjugate(nudged))) < 4e-7);

    // And if the thrusters are not to push, the ship is left alone altogether.
    const fake::Body before = g.body;
    fly_body<fake::DVector, fake::DQuat>(flight, g.body, g.ship, order, {}, {}, dt, false);
    CHECK_FALSE(flight.expected);
    CHECK(g.body.orientation.plain() == before.orientation.plain());
    CHECK(g.body.position.plain() == before.position.plain());
}
