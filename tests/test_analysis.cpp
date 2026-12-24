// analyze(), authority() and the estimates, on layouts with known answers.
#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <limits>

#include "attainable.h"
#include "control_ships.h"

using namespace test;
using Catch::Approx;

// Three beams of four thrusters. Along each axis 200 N either way, and about each axis
// 200 N m either way, all independent of each other.
static Ship make_cross(double max_thrust = 100) {
    Ship ship{.body = {.mass = 1000, .inertia = Mat3::diagonal(1000, 2000, 4000)}};
    const Vec3 axes[] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int i = 0; i < 3; ++i) {
        for (const double side : {1.0, -1.0}) {
            for (const double way : {1.0, -1.0}) {
                ship.thrusters.push_back({.position = axes[i] * side,
                                          .direction = axes[(i + 1) % 3] * way,
                                          .max_thrust = max_thrust});
            }
        }
    }
    return ship;
}

static int count_issues(const LayoutReport& report, LayoutIssueKind kind) {
    int count = 0;
    for (const LayoutIssue& issue : report.issues) count += issue.kind == kind;
    return count;
}

TEST_CASE("analyze: a ship with full control") {
    const LayoutReport r = analyze(make_cross());
    CHECK(r.status == Status::Ok);
    CHECK(r.controllable_axes == 6);
    const double inertia[] = {1000, 2000, 4000};
    for (std::size_t i = 0; i < 3; ++i) {
        for (const auto side : {&AxisPair::positive, &AxisPair::negative}) {
            CHECK(r.force[i].*side == Approx(200));
            CHECK(r.torque[i].*side == Approx(200));
            CHECK(r.linear_acceleration[i].*side == Approx(0.2));
            CHECK(r.angular_acceleration[i].*side == Approx(200 / inertia[i]));
        }
    }
    CHECK(count_issues(r, LayoutIssueKind::NoForce) == 0);
    CHECK(count_issues(r, LayoutIssueKind::NoTorque) == 0);
    // Without any one of the twelve, some pure force is gone.
    CHECK(count_issues(r, LayoutIssueKind::CriticalThruster) == 12);
}

TEST_CASE("analyze: a spare for every thruster means none is critical") {
    Ship ship = make_cross();
    for (std::size_t i = 0; i < 12; ++i) ship.thrusters.push_back(Thruster(ship.thrusters[i]));
    LayoutReport r = analyze(ship);
    CHECK(r.force[0].positive == Approx(400));
    CHECK(r.issues.empty());

    // Lose one, and its twin becomes critical.
    ship.thrusters[3].availability = Availability::Disabled;
    r = analyze(ship);
    REQUIRE(r.issues.size() == 1);
    CHECK(r.issues[0].kind == LayoutIssueKind::CriticalThruster);
    CHECK(r.issues[0].thruster == 15);
}

TEST_CASE("analyze: what is missing is listed") {
    // One beam: force along y and torque about z, nothing else.
    Ship ship = make_cross();
    ship.thrusters.clear();
    for (std::size_t i = 0; i < 4; ++i) {
        ship.thrusters.push_back(Thruster(make_cross().thrusters[i]));
    }
    const LayoutReport r = analyze(ship);
    CHECK(r.controllable_axes == 2);
    CHECK(r.force[1].negative == Approx(200));
    CHECK(r.torque[2].positive == Approx(200));
    CHECK(count_issues(r, LayoutIssueKind::NoForce) == 4);
    CHECK(count_issues(r, LayoutIssueKind::NoTorque) == 4);
    CHECK(count_issues(r, LayoutIssueKind::CriticalThruster) == 4);
    for (const LayoutIssue& issue : r.issues) {
        if (issue.kind == LayoutIssueKind::NoForce) CHECK(issue.axis != 1);
        if (issue.kind == LayoutIssueKind::NoTorque) CHECK(issue.axis != 2);
    }
}

TEST_CASE("analyze: a single engine controls nothing both ways") {
    Ship ship{.body = {.mass = 10, .inertia = Mat3::diagonal(1, 1, 1)}};
    ship.thrusters.push_back(
        {.position = {0, 0, -1}, .direction = {0, 0, 1}, .max_thrust = 50});
    const LayoutReport r = analyze(ship);
    CHECK(r.status == Status::Ok);
    CHECK(r.controllable_axes == 0);
    CHECK(r.force[2].positive == Approx(50));
    CHECK(r.force[2].negative == 0);
    CHECK(r.linear_acceleration[2].positive == Approx(5));
    CHECK(count_issues(r, LayoutIssueKind::NoForce) == 5);
    CHECK(count_issues(r, LayoutIssueKind::NoTorque) == 6);

    ship.thrusters.clear();
    CHECK(analyze(ship).controllable_axes == 0);
    CHECK(analyze(ship).issues.size() == 12);
}

TEST_CASE("analyze: rounding errors in the directions are not control") {
    // The jets can push along x only by as much as they are crooked, 1e-8 of their thrust.
    const LayoutReport exact = analyze(built_at_an_angle({}, false));
    REQUIRE(exact.controllable_axes == 5);
    for (unsigned seed = 0; seed < 50; ++seed) {
        CAPTURE(seed);
        Random random(seed);
        const LayoutReport r = analyze(built_at_an_angle(random.orientation(), true));
        CHECK(r.controllable_axes == 5);
        CHECK(r.force[0].negative < 1);
        CHECK(count_issues(r, LayoutIssueKind::CriticalThruster) ==
              count_issues(exact, LayoutIssueKind::CriticalThruster));
        for (std::size_t i = 0; i < 3; ++i) {
            CHECK(r.force[i].positive == Approx(exact.force[i].positive).epsilon(1e-5));
            CHECK(r.torque[i].positive == Approx(exact.torque[i].positive).epsilon(1e-5));
            CHECK(r.torque[i].negative == Approx(exact.torque[i].negative).epsilon(1e-5));
        }
    }
}

TEST_CASE("analyze: angular acceleration accounts for a tilted inertia") {
    // Turning about x alone takes torque J * x, which has a part about y.
    Ship ship = make_cross();
    ship.body.inertia = Mat3::symmetric(1000, 2000, 4000, 500, 0, 0);
    const Vec3 needed = ship.body.inertia * Vec3{1, 0, 0};
    CHECK(analyze(ship).angular_acceleration[0].positive ==
          Approx(authority(ship, {.torque = needed}).scale));
    // Here the torques about the axes are independent, and x is the one that runs out.
    CHECK(analyze(ship).angular_acceleration[0].positive == Approx(0.2));
}

TEST_CASE("authority: mixes of force and torque") {
    const Ship ship = make_cross();
    CHECK(authority(ship, {.force = {0, 50, 0}}).scale == Approx(4));
    // Force and torque of one beam share the same thrusters.
    CHECK(authority(ship, {.force = {0, 1, 0}, .torque = {0, 0, 1}}).scale == Approx(100));
    CHECK(authority(ship, {.force = {0, 1, 0}, .torque = {1, 0, 0}}).scale == Approx(200));

    Ship lame = ship;
    lame.thrusters[0].availability = Availability::Disabled;
    const Authority none = authority(lame, {.force = {0, 1, 0}});
    CHECK(none.status == Status::Underactuated);
    CHECK(none.scale == 0);
    CHECK(authority(ship, {.force = {std::numeric_limits<double>::quiet_NaN(), 0, 0}}).status ==
          Status::InvalidInput);
}

TEST_CASE("authority: just inside is attainable, just outside is not") {
    for (int i = 0; i < 2000; ++i) {
        INFO("ship " << i);
        Random random(20'000'000u + static_cast<unsigned>(i));
        const Ship ship = any_ship(random, 2.0 * random.below(3));
        const Wrench d = random.below(2) == 0 ? attainable_wrench(random, ship, 0.1)
                                              : any_wrench(random, ship, 0.1);
        const Authority best = authority(ship, d);
        // Judged by the miss itself. When the limit is set by a thruster that is tiny next to
        // the others, being a little beyond it is still Status::Ok.
        const auto miss_at = [&](double scale) {
            const Wrench w{.force = d.force * scale, .torque = d.torque * scale};
            return relative_distance(ship, w, allocate(ship, w, {}, 0.01).achieved);
        };
        if (best.status == Status::Ok) {
            if (miss_at(best.scale * (1 - 1e-6)) > 1e-8) FAIL_CHECK("inside");
            if (miss_at(best.scale * (1 + 1e-3)) < 1e-10) FAIL_CHECK("outside");
        } else {
            if (best.scale != 0) FAIL_CHECK("no scale expected");
            if (miss_at(1) < 1e-9) FAIL_CHECK("possible after all");
        }
    }
}

TEST_CASE("internal authority: with something already committed") {
    using namespace jetselect::detail;
    const Layout layout = make_layout(make_cross());
    const Wrench about_z{.force = {}, .torque = {0, 0, 1}};
    const Wrench held{.force = {}, .torque = {0, 0, 50}};
    CHECK(attainable_scale(layout, {}, about_z) == Approx(200));
    CHECK(attainable_scale(layout, held, about_z) == Approx(150));
    CHECK(attainable_scale(layout, held, {.force = {}, .torque = {0, 0, -1}}) == Approx(250));
    CHECK(attainable_scale(layout, held, {.force = {0, 1, 0}, .torque = {}}) == Approx(150));
    CHECK(attainable_scale(layout, {.force = {}, .torque = {0, 0, 300}}, about_z) < 0);
    CHECK(attainable_scale(layout, held, {}) == 0);
}

TEST_CASE("internal authority: letting the other half go free") {
    using namespace jetselect::detail;
    // One side jet: it can only turn the ship by also pushing it.
    Ship ship{.body = {.mass = 10, .inertia = Mat3::diagonal(1, 1, 1)}};
    ship.thrusters.push_back({.position = {2, 0, 0}, .direction = {0, 1, 0}, .max_thrust = 50});
    const Layout layout = make_layout(ship);
    const Wrench turn{.force = {}, .torque = {0, 0, 1}};
    CHECK(attainable_scale(layout, {}, turn) == 0);
    CHECK(attainable_scale(layout, {}, turn, Rest::Free) == Approx(100));
    const Wrench push{.force = {0, 1, 0}, .torque = {}};
    CHECK(attainable_scale(layout, {}, push) == 0);
    CHECK(attainable_scale(layout, {}, push, Rest::Free) == Approx(50));
}

TEST_CASE("estimates: hand-computed times") {
    const Ship ship = make_cross();
    // Half the angle speeding up, half slowing down.
    CHECK(estimate_turn_time(ship, {0, 0, 1}, pi) == Approx(2 * std::sqrt(pi / 0.05)));
    CHECK(estimate_turn_time(ship, {0, 0, 5}, -pi) == Approx(2 * std::sqrt(pi / 0.05)));
    CHECK(estimate_velocity_change_time(ship, {0, -3, 0}) == Approx(15));
    CHECK(estimate_velocity_change_time(ship, {}) == 0);
    CHECK(estimate_turn_time(ship, {1, 0, 0}, 0) == 0);

    // Twice as strong one way as the other: the switch comes later or earlier.
    Ship uneven = ship;
    uneven.thrusters[0].max_thrust = uneven.thrusters[3].max_thrust = 50;  // both turn +z
    const double fast = 0.05, slow = 0.025;
    const double expected = std::sqrt(2 * pi * (1 / fast + 1 / slow));
    CHECK(estimate_turn_time(uneven, {0, 0, 1}, pi) == Approx(expected));
    CHECK(estimate_turn_time(uneven, {0, 0, -1}, pi) == Approx(expected));

    Ship lame = ship;
    lame.thrusters.clear();
    CHECK(estimate_turn_time(lame, {0, 0, 1}, 1) == infinity);
    CHECK(estimate_velocity_change_time(lame, {1, 0, 0}) == infinity);
    CHECK(std::isnan(estimate_turn_time(ship, {}, 1)));
    CHECK(std::isnan(estimate_turn_time(ship, {0, 0, 1}, infinity)));
    lame.body.mass = 0;
    CHECK(std::isnan(estimate_velocity_change_time(lame, {1, 0, 0})));
}

TEST_CASE("estimates: turning about a tilted axis, against a fine integration") {
    using namespace jetselect::detail;
    Ship ship = make_cross();
    ship.body.inertia = Mat3::symmetric(1000, 2000, 4000, 300, -200, 100);
    const Vec3 axis = normalized(Vec3{1, 2, -1});
    const Vec3 momentum = ship.body.inertia * axis;
    const Vec3 gyroscopic = cross(axis, momentum);
    const Layout layout = make_layout(ship);

    // Speed up from rest and, mirrored in time, brake to rest, both to the same rate.
    // The angle and the time are then those of the quickest turn that peaks at that rate.
    double angle = 0, time = 0, rate = 0;
    const double step = 1e-4;
    double next_check = 0.2;
    int checked = 0;
    while (checked < 4) {
        const double middle = rate + 0.5 * step;
        const Wrench hold{.force = {}, .torque = gyroscopic * (middle * middle)};
        const double up = attainable_scale(layout, hold, {.force = {}, .torque = momentum});
        const double down = attainable_scale(layout, hold, {.force = {}, .torque = -momentum});
        if (!(up > 1e-3 && down > 1e-3)) break;
        time += step / up + step / down;
        angle += middle * (step / up + step / down);
        rate += step;
        if (angle > next_check) {
            CHECK(estimate_turn_time(ship, axis, angle) == Approx(time).epsilon(1e-3));
            next_check *= 1.8;
            ++checked;
        }
    }
    CHECK(checked >= 2);
}

TEST_CASE("estimates: a turn never beats its own acceleration limit") {
    for (int i = 0; i < 300; ++i) {
        INFO("ship " << i);
        Random random(21'000'000u + static_cast<unsigned>(i));
        ShipOptions options{.thrusters = 24, .force = random.power_of_ten(0, 8)};
        const Ship ship = random_ship(random, options);
        const Vec3 axis = random.direction();
        const double angle = random.between(0.01, pi);
        const Vec3 momentum = ship.body.inertia * axis;
        const double up = authority(ship, {.torque = momentum}).scale;
        const double down = authority(ship, {.torque = -momentum}).scale;
        const double time = estimate_turn_time(ship, axis, angle);
        if (up > 0 && down > 0) {
            // Zero-rate limits; the gyroscopic torque can help a little, never by half.
            const double ideal = std::sqrt(2 * angle * (1 / up + 1 / down));
            if (!(time > 0.7 * ideal && time < infinity)) FAIL_CHECK(time << " vs " << ideal);
            if (!(estimate_turn_time(ship, axis, 2 * angle) > time)) FAIL_CHECK("not longer");
        } else {
            if (time != infinity) FAIL_CHECK("cannot turn at all");
        }
    }
}

// ---- Helpers that control() relies on ------------------------------------------------

TEST_CASE("strongest push: finds the main engine, and what is left of it while turning") {
    using namespace jetselect::detail;
    Ship ship{.body = {.mass = 1, .inertia = Mat3::diagonal(1, 1, 1)}};
    ship.thrusters.push_back({.position = {0, 0, -2}, .direction = {0, 0, 1}, .max_thrust = 1000});
    for (const double way : {-1.0, 1.0}) {
        for (const double end : {-2.0, 2.0}) {
            ship.thrusters.push_back(
                {.position = {0, 0, end}, .direction = {way, 0, 0}, .max_thrust = 10});
        }
    }
    const Layout layout = make_layout(ship);
    // The jets could add 0.02 % by pulling it to one side. Finding that is not required.
    const Vec3 best = strongest_push(layout);
    CHECK(std::abs(best.z - 1000) < 1e-6);
    CHECK(length(best) < std::hypot(1000, 20) + 1e-6);

    // 40 N·m about y takes all jets there are for it. The engine does not mind.
    const Vec3 busy = strongest_push(layout, {0, 0, 1}, {0, 40, 0});
    CHECK(length(busy - Vec3{0, 0, 1000}) < 1e-6);
    CHECK(strongest_push(layout, {0, 0, 1}, {0, 41, 0}) == Vec3{});

    // It can push both ways along x only.
    const Reach reach = force_reach(layout);
    CHECK(reach.rank == 1);
    CHECK(length(reach.keep * Vec3{3, 4, 5} - Vec3{3, 0, 0}) < 1e-9);
}

TEST_CASE("strongest push: a trace of torque that nothing can make does not put it out") {
    using namespace jetselect::detail;
    // Without roll jets, what the spin asks for has a rounding error about the long axis.
    Ship ship = rocket();
    for (Thruster& t : ship.thrusters) {
        if (t.position.x != 0) t.availability = Availability::Disabled;
    }
    const Vec3 engine = strongest_push(make_layout(ship), {0, 0, 1}, {1000, -500, 1e-3});
    CHECK(engine.z == Approx(300'000));
}
