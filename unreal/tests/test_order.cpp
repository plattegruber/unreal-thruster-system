#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "JetselectOrder.h"

using namespace jetselect;
using namespace jetselect_unreal;
using Catch::Approx;

namespace {

bool close(Vec3 a, Vec3 b, double tolerance = 1e-9) { return length(a - b) <= tolerance; }

const BodyState ship_state{.position = {10, 0, 0},
                           .orientation = Quat::from_axis_angle({0, 0, 1}, pi / 2),
                           .velocity = {1, 2, 3},
                           .angular_velocity = {0, 0, 0.1}};

// A station that spins about z, with a port 5 m out along its own x axis.
Target port() {
    Target target;
    target.body.position = {100, 0, 0};
    target.body.orientation = Quat::from_axis_angle({0, 0, 1}, pi / 2);
    target.body.velocity = {0, 7, 0};
    target.body.angular_velocity = {0, 0, 0.2};
    target.point = {5, 0, 0};
    return target;
}

Command make(const FlightOrder& order, const Targets& targets = {}, const Frame& frame = {},
             Vec3 velocity_if_lost = {}) {
    return make_command(order, ship_state, targets, frame, velocity_if_lost);
}

}  // namespace

TEST_CASE("No orders means no goals") {
    CHECK(make({}) == Command{});
}

TEST_CASE("Every attitude order gives a valid command") {
    FlightOrder order;
    Targets targets;
    targets.attitude = port();
    for (int mode = 0; mode <= static_cast<int>(AttitudeOrder::BodyTorque); ++mode) {
        order.attitude = static_cast<AttitudeOrder>(mode);
        order.aim_place.position = {0, 50, 0};
        CAPTURE(mode);
        CHECK(validate(make(order, targets)).ok());
        CHECK(validate(make(order)).ok());
    }
}

TEST_CASE("Every translation order gives a valid command") {
    FlightOrder order;
    Targets targets;
    targets.translation = port();
    for (int mode = 0; mode <= static_cast<int>(TranslationOrder::BodyForce); ++mode) {
        order.translation = static_cast<TranslationOrder>(mode);
        CAPTURE(mode);
        CHECK(validate(make(order, targets)).ok());
        CHECK(validate(make(order)).ok());
    }
}

TEST_CASE("Aiming at a place aims from where the ship is") {
    FlightOrder order;
    order.attitude = AttitudeOrder::PointAtPlace;
    order.aim_place.position = {10, 30, 0};
    const Command command = make(order);
    CHECK(command.attitude.mode == AttitudeMode::Point);
    CHECK(close(normalized(command.attitude.toward), {0, 1, 0}));

    SECTION("and holds still when there is no direction to it") {
        order.aim_place.position = ship_state.position;
        CHECK(make(order).attitude == Attitude::hold());
    }
}

TEST_CASE("Aiming at a target aims at the component and not at its body") {
    FlightOrder order;
    order.attitude = AttitudeOrder::PointAtTarget;
    Targets targets;
    targets.attitude = port();
    // The port is at (100, 5, 0) in the world.
    CHECK(close(make(order, targets).attitude.toward, {90, 5, 0}));
}

TEST_CASE("Going to a target follows the component as its body turns") {
    FlightOrder order;
    order.translation = TranslationOrder::GoToTarget;
    order.offset = {1, 0, 0};
    order.max_speed = 4;
    order.control_point = Vec3{0, 0, 2};
    Targets targets;
    targets.translation = port();
    const Translation goal = make(order, targets).translation;
    CHECK(goal.mode == TranslationMode::GoTo);
    CHECK(close(goal.target.position, {100, 6, 0}));
    CHECK(close(goal.target.velocity, {-0.2 * 6, 7, 0}));
    CHECK(close(goal.target.acceleration, {0, -0.04 * 6, 0}));
    CHECK(goal.max_speed == 4);
    CHECK(goal.control_point == Vec3{0, 0, 2});
}

TEST_CASE("The offset is in the component's frame, not its body's") {
    FlightOrder order;
    order.translation = TranslationOrder::GoToTarget;
    order.offset = {1, 0, 0};
    Targets targets;
    targets.translation = port();
    targets.translation->rotation = Quat::from_axis_angle({0, 0, 1}, pi / 2);
    CHECK(close(make(order, targets).translation.target.position, {99, 5, 0}));
}

TEST_CASE("Matching a target's rotation turns with it") {
    FlightOrder order;
    order.attitude = AttitudeOrder::MatchTarget;
    order.orientation = Quat::from_axis_angle({0, 0, 1}, pi / 2);
    Targets targets;
    targets.attitude = port();
    const Attitude goal = make(order, targets).attitude;
    CHECK(goal.mode == AttitudeMode::Orientation);
    CHECK(close(rotate(goal.target_orientation, {1, 0, 0}), {-1, 0, 0}));
    CHECK(close(goal.target_rate, {0, 0, 0.2}));
}

TEST_CASE("Attitude and translation can have different targets") {
    FlightOrder order;
    order.attitude = AttitudeOrder::PointAtTarget;
    order.translation = TranslationOrder::GoToTarget;
    Targets targets;
    targets.attitude = port();
    targets.attitude->body.position = {10, 0, 50};
    targets.translation = port();
    const Command command = make(order, targets);
    CHECK(close(command.attitude.toward, {0, 5, 50}));
    CHECK(close(command.translation.target.position, {100, 5, 0}));
}

TEST_CASE("Losing the target stops the ship from turning and drifting") {
    FlightOrder order;
    order.attitude = AttitudeOrder::MatchTarget;
    order.translation = TranslationOrder::GoToTarget;
    const Command command = make(order);
    CHECK(command.attitude == Attitude::hold());
    CHECK(command.translation.mode == TranslationMode::Match);
    CHECK(command.translation.target.velocity == Vec3{});
}

TEST_CASE("Stick input follows the ship's own axes") {
    FlightOrder order;
    order.attitude = AttitudeOrder::BodyRate;
    order.body_rate = {0.5, 0, 0};
    order.translation = TranslationOrder::BodyVelocity;
    order.body_velocity = {3, 0, 0};
    const Command command = make(order);  // the ship's x axis points along world y
    CHECK(close(command.attitude.target_rate, {0, 0.5, 0}));
    CHECK(close(command.translation.target.velocity, {0, 3, 0}));
}

TEST_CASE("Raw forces and torques pass through untouched") {
    FlightOrder order;
    order.attitude = AttitudeOrder::BodyTorque;
    order.body_torque = {1, 2, 3};
    order.translation = TranslationOrder::BodyForce;
    order.body_force = {4, 5, 6};
    const Command command = make(order);
    CHECK(command.attitude.raw_torque == Vec3{1, 2, 3});
    CHECK(command.translation.raw_force == Vec3{4, 5, 6});
}

TEST_CASE("In a moving frame, world places slide backwards and frame places stay put") {
    const Frame frame{.position = {5, 0, 0}, .velocity = {100, 0, 0}};
    FlightOrder order;
    order.translation = TranslationOrder::GoToPlace;
    order.place.position = {20, 0, 0};

    Translation goal = make(order, {}, frame).translation;
    CHECK(close(goal.target.position, {15, 0, 0}));
    CHECK(close(goal.target.velocity, {-100, 0, 0}));

    order.place.in_frame = true;
    goal = make(order, {}, frame).translation;
    CHECK(close(goal.target.position, {20, 0, 0}));
    CHECK(close(goal.target.velocity, {0, 0, 0}));

    const BodyState seen = relative_to(frame, ship_state);
    CHECK(close(seen.position, {5, 0, 0}));
    CHECK(close(seen.velocity, {-99, 2, 3}));
    CHECK(seen.angular_velocity == ship_state.angular_velocity);
}

TEST_CASE("A target looks the same from any frame, apart from the shift") {
    const Frame frame{.position = {-3, 8, 1}, .velocity = {50, -20, 5}};
    FlightOrder order;
    order.attitude = AttitudeOrder::PointAtTarget;
    order.translation = TranslationOrder::GoToTarget;
    Targets targets;
    targets.attitude = targets.translation = port();
    const Command still = make(order, targets);
    const Command moving = make(order, targets, frame);
    CHECK(close(still.attitude.toward, moving.attitude.toward));
    CHECK(close(still.translation.target.position - frame.position,
                moving.translation.target.position));
    CHECK(close(still.translation.target.velocity - frame.velocity,
                moving.translation.target.velocity));
    CHECK(close(still.translation.target.acceleration, moving.translation.target.acceleration));
}

TEST_CASE("Gravity is fed forward as an acceleration the other way") {
    FlightOrder order;
    order.external_acceleration = {0, 0, -9.81};
    for (const TranslationOrder mode : {TranslationOrder::Velocity, TranslationOrder::GoToPlace,
                                        TranslationOrder::BodyVelocity}) {
        order.translation = mode;
        CHECK(close(make(order).translation.target.acceleration, {0, 0, 9.81}));
    }
    order.translation = TranslationOrder::MatchTarget;
    Targets targets;
    targets.translation = port();
    CHECK(make(order, targets).translation.target.acceleration.z == Approx(9.81));
}

TEST_CASE("Turning to burn wraps only the orders that allow it") {
    FlightOrder order;
    order.turn_to_burn = true;
    order.attitude = AttitudeOrder::Hold;
    CHECK(make(order).attitude.serve_translation);
    order.attitude = AttitudeOrder::BodyRate;
    order.body_rate = {0, 0.1, 0};
    CHECK_FALSE(make(order).attitude.serve_translation);
    CHECK(validate(make(order)).ok());
}

TEST_CASE("A ship flown by hand may turn to burn once the stick is let go and it has an order") {
    FlightOrder order;
    order.turn_to_burn = true;
    order.attitude = AttitudeOrder::BodyRate;  // the rate is zero, as SetPilotInput leaves it
    for (const TranslationOrder travel : {TranslationOrder::Velocity, TranslationOrder::GoToPlace}) {
        order.translation = travel;
        CHECK(make(order).attitude.serve_translation);
        CHECK(make(order).attitude.mode == AttitudeMode::Hold);
    }
    // Still by hand. That velocity is along the ship's own axes, so it would turn with the ship.
    order.translation = TranslationOrder::BodyVelocity;
    CHECK_FALSE(make(order).attitude.serve_translation);
}

TEST_CASE("A sampled body is carried forward, or back, to the moment of the step") {
    BodyState body;
    body.position = {1, 0, 0};
    body.velocity = {0, 10, 0};
    body.angular_velocity = {0, 0, pi};
    const BodyState later = carried_forward(body, 0.5);
    CHECK(close(later.position, {1, 5, 0}));
    CHECK(close(rotate(later.orientation, {1, 0, 0}), {0, 1, 0}));
    CHECK(close(carried_forward(body, -0.1).position, {1, -1, 0}));
}

namespace {

// Something moved to where it should be only every `every` frames, watched each frame.
struct Watched {
    Vec3 velocity{};
    Vec3 spin{};
    int every = 1;
    double dt = 1.0 / 60;
    MotionTrack track{};
    BodyState real{}, shown{}, seen{};
    int frame = 0;

    void run(int frames) {
        for (int i = 0; i < frames; ++i) {
            real.velocity = velocity;
            real.angular_velocity = spin;
            real = carried_forward(real, dt);
            if (++frame % every == 0) shown = real;
            seen = track.see(shown.position, shown.orientation, dt);
        }
    }
};

}  // namespace

TEST_CASE("The speed of a target is right however seldom it is moved") {
    const int every = GENERATE(1, 2, 3, 6, 20);
    CAPTURE(every);
    Watched target{.velocity = {30, -4, 2}, .spin = {0, 0.2, 0}, .every = every};
    target.run(3 * every);
    for (int i = 0; i < 100; ++i) {
        target.run(1);
        CAPTURE(i);
        CHECK(close(target.seen.velocity, {30, -4, 2}));
        CHECK(close(target.seen.angular_velocity, {0, 0.2, 0}));
        CHECK(close(target.seen.position, target.real.position));
        CHECK(close(rotate(target.seen.orientation, {1, 0, 0}),
                    rotate(target.real.orientation, {1, 0, 0})));
    }
}

TEST_CASE("The speed of a target is right in fast-forward") {
    const double dt = GENERATE(0.4, 0.6, 2.0, 30.0);
    CAPTURE(dt);
    Watched target{.velocity = {30, -4, 2}, .spin = {0, 0.002, 0}, .dt = dt};
    target.run(3);
    for (int i = 0; i < 20; ++i) {
        target.run(1);
        CHECK(close(target.seen.velocity, {30, -4, 2}));
        CHECK(close(target.seen.angular_velocity, {0, 0.002, 0}));
        CHECK(close(target.seen.position, target.real.position));
    }
    target.velocity = target.spin = {};
    target.run(4);
    CHECK(target.seen.velocity == Vec3{});
}

TEST_CASE("A target that stops is soon seen to have stopped") {
    const int every = GENERATE(1, 3, 20);
    CAPTURE(every);
    Watched target{.velocity = {30, 0, 0}, .spin = {0.1, 0, 0}, .every = every};
    target.run(5 * every);
    target.velocity = target.spin = {};
    target.run(4 * every);
    CHECK(target.seen.velocity == Vec3{});
    CHECK(target.seen.angular_velocity == Vec3{});
    CHECK(close(target.seen.position, target.real.position));
}

TEST_CASE("A target at rest that is put somewhere else has not moved fast") {
    Watched target;
    target.run(60);
    target.shown.position = {500, 0, 0};
    target.every = 1000;
    for (int i = 0; i < 60; ++i) {
        target.run(1);
        CHECK(target.seen.velocity == Vec3{});
        CHECK(target.seen.position == Vec3{500, 0, 0});
    }
}

TEST_CASE("Without its target the ship keeps the velocity it had, whatever the frame") {
    const Frame frame{.position = {5, 0, 0}, .velocity = {100, 0, 0}};
    FlightOrder order;
    order.control_point = Vec3{4, 0, 0};
    order.external_acceleration = {0, 0, -2};
    for (const TranslationOrder each : {TranslationOrder::GoToTarget, TranslationOrder::MatchTarget}) {
        order.translation = each;
        const Translation goal = make(order, {}, frame, {130, 5, 0}).translation;
        CHECK(goal.mode == TranslationMode::Match);
        CHECK(close(goal.target.velocity, {30, 5, 0}));
        CHECK(close(goal.target.acceleration, {0, 0, 2}));
        CHECK(!goal.control_point);
    }
}

TEST_CASE("Places are measured from the reference actor and velocities from its centre of mass") {
    // Turned a quarter, so the centre of mass is 50 m along y from the actor.
    Target station;
    station.body.position = {1000, 0, 0};
    station.body.orientation = Quat::from_axis_angle({0, 0, 1}, pi / 2);
    station.center_of_mass = {50, 0, 0};
    station.body.velocity = {7, 0, 0};
    Frame frame = frame_of(station);
    CHECK(close(frame.position, {1000, 0, 0}));
    CHECK(close(frame.velocity, {7, 0, 0}));
    CHECK(close(frame.place_velocity, {}));

    // Spinning, the actor swings about the centre of mass, and the places swing with it.
    station.body.angular_velocity = {0, 0, 0.1};
    frame = frame_of(station);
    CHECK(close(frame.velocity, {2, 0, 0}));
    CHECK(close(frame.place_velocity, {5, 0, 0}));
    CHECK(close(frame.place_acceleration, {0, 0.5, 0}));

    FlightOrder order;
    order.translation = TranslationOrder::GoToPlace;
    order.place = {.position = {0, 20, 0}, .in_frame = true};
    const TargetPoint goal = make(order, {}, frame).translation.target;
    CHECK(close(goal.position, {0, 20, 0}));
    CHECK(close(goal.velocity, {5, 0, 0}));
}

TEST_CASE("Velocities are measured from the reference actor, not from a pivot that carries it") {
    // Game code turns a pivot at the world origin with a station 20 km from it.
    Target station;
    station.simulated = false;
    station.body.angular_velocity = {0, 0, 0.005};
    station.point = {20'000, 0, 0};
    const Frame frame = frame_of(station);
    CHECK(close(frame.position, {20'000, 0, 0}));
    CHECK(close(frame.velocity, {0, 100, 0}));
    CHECK(close(frame.place_velocity, {}));
    CHECK(close(frame.place_acceleration, {-0.5, 0, 0}));
}
