// allocate() on small layouts whose answers can be worked out by hand.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators_all.hpp>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <vector>

#include "jetselect/jetselect.h"

using namespace jetselect;
using Catch::Approx;

static const double dt = 1.0 / 60.0;

static Ship make_ship(std::initializer_list<Thruster> thrusters, Priority priority = {}) {
    return {.body = {.mass = 1000, .inertia = Mat3::diagonal(1000, 1000, 1000)},
            .thrusters = thrusters,
            .settings = {.priority = priority}};
}

static void check_thrusts(const Allocation& a, std::initializer_list<double> expected) {
    REQUIRE(a.thrusters.size() == expected.size());
    std::size_t i = 0;
    for (const double thrust : expected) {
        INFO("thruster " << i);
        CHECK(a.thrusters[i++].thrust == Approx(thrust).margin(1e-6));
    }
}

static void check_vector(Vec3 actual, Vec3 expected, double margin = 1e-6) {
    CHECK(actual.x == Approx(expected.x).margin(margin));
    CHECK(actual.y == Approx(expected.y).margin(margin));
    CHECK(actual.z == Approx(expected.z).margin(margin));
}

// Two side thrusters pushing +y, one metre either side of the centre of mass along x, and
// two pushing -y. Pure force in y and pure torque about z are independent.
static Ship make_beam(Priority priority = {}) {
    return make_ship({{.position = {1, 0, 0}, .direction = {0, 1, 0}, .max_thrust = 100},
                      {.position = {-1, 0, 0}, .direction = {0, 1, 0}, .max_thrust = 100},
                      {.position = {1, 0, 0}, .direction = {0, -1, 0}, .max_thrust = 100},
                      {.position = {-1, 0, 0}, .direction = {0, -1, 0}, .max_thrust = 100}},
                     priority);
}

TEST_CASE("allocate: every output field is filled in") {
    Ship ship = make_ship({{.position = {0, 0, -2}, .direction = {0, 0, 1}, .max_thrust = 100,
                            .exhaust_velocity = 3000}});
    const Allocation a = allocate(ship, {.force = {0, 0, 60}}, {}, dt);

    CHECK(a.status == Status::Ok);
    const ThrusterOutput& o = a.thrusters[0];
    CHECK(o.thrust == Approx(60));
    CHECK(o.throttle == Approx(0.6));
    CHECK(o.force.z == Approx(60));
    CHECK(o.direction == Vec3{0, 0, 1});
    CHECK(o.gimbal == Vec3{});
    CHECK(o.mass_flow == Approx(0.02));
    CHECK_FALSE(o.at_limit);
    CHECK(a.propellant_flow == Approx(0.02));
    CHECK(a.force_fraction == 1);
    CHECK(a.torque_fraction == 1);
    CHECK(a.memory.steps == 1);
    CHECK(a.memory.thruster_count == 1);
    CHECK(a.memory.thrust[0] == o.thrust);
    CHECK(allocate(ship, {.force = {0, 0, 1000}}, a.memory, dt).thrusters[0].at_limit);
}

TEST_CASE("allocate: nothing asked, nothing done") {
    const Allocation a = allocate(make_beam(), {}, {}, dt);
    CHECK(a.status == Status::Ok);
    check_thrusts(a, {0, 0, 0, 0});
    CHECK(a.force_fraction == 1);
    CHECK(a.torque_fraction == 1);
}

TEST_CASE("allocate: a pair shares a force and splits for a torque") {
    check_thrusts(allocate(make_beam(), {.force = {0, 60, 0}}, {}, dt), {30, 30, 0, 0});
    check_thrusts(allocate(make_beam(), {.torque = {0, 0, 60}}, {}, dt), {30, 0, 0, 30});
    // 60 N and 60 N m: the right-hand thruster alone gives both.
    check_thrusts(allocate(make_beam(), {.force = {0, 60, 0}, .torque = {0, 0, 60}}, {}, dt),
                  {60, 0, 0, 0});
}

TEST_CASE("allocate: parallel thrusters of different size run at the same throttle") {
    const Ship ship = make_ship({{.position = {}, .direction = {0, 0, 1}, .max_thrust = 1000},
                                 {.position = {}, .direction = {0, 0, 1}, .max_thrust = 10}});
    check_thrusts(allocate(ship, {.force = {0, 0, 505}}, {}, dt), {500, 5});
}

TEST_CASE("allocate: torque is about the centre of mass, wherever the origin is") {
    Ship ship = make_beam();
    const Vec3 shift{100, -50, 7};
    for (Thruster& t : ship.thrusters) t.position = t.position + shift;
    ship.body.center_of_mass = shift;
    check_thrusts(allocate(ship, {.torque = {0, 0, 60}}, {}, dt), {30, 0, 0, 30});

    // Burn some fuel: the centre moves half a metre towards the first thruster.
    ship.body.center_of_mass.x += 0.5;
    const Allocation a = allocate(ship, {.force = {0, 60, 0}}, {}, dt);
    CHECK(a.status == Status::Ok);
    check_vector(a.achieved.force, {0, 60, 0});
    check_vector(a.achieved.torque, {});
    check_thrusts(a, {45, 15, 0, 0});
}

TEST_CASE("allocate: torque first gives up force") {
    // At full torque (200) both thrusters that push +y at x=1 and -y at x=-1 are at their
    // caps. A force then costs torque, so none is left over.
    const Allocation a =
        allocate(make_beam(), {.force = {0, 100, 0}, .torque = {0, 0, 200}}, {}, dt);
    CHECK(a.status == Status::Saturated);
    check_vector(a.achieved.torque, {0, 0, 200});
    // One pushes +y with 100, and the others make up the couple.
    check_vector(a.achieved.force, {0, 0, 0});
    CHECK(a.torque_fraction == 1);
    CHECK(a.force_fraction == Approx(0).margin(1e-6));

    // At 150 N m there is room for 50 N.
    const Allocation b =
        allocate(make_beam(), {.force = {0, 100, 0}, .torque = {0, 0, 150}}, {}, dt);
    CHECK(b.status == Status::Saturated);
    check_vector(b.achieved.torque, {0, 0, 150});
    check_vector(b.achieved.force, {0, 50, 0});
    CHECK(b.force_fraction == Approx(0.5));
}

TEST_CASE("allocate: force first gives up torque") {
    const Allocation a = allocate(make_beam(Priority::ForceFirst),
                                  {.force = {0, 150, 0}, .torque = {0, 0, 200}}, {}, dt);
    CHECK(a.status == Status::Saturated);
    check_vector(a.achieved.force, {0, 150, 0});
    check_vector(a.achieved.torque, {0, 0, 50});
    CHECK(a.force_fraction == 1);
    CHECK(a.torque_fraction == Approx(0.25));
}

// A hundred kilometres long and one across. Its roll jets have a millionth of the torque that the
// others have for pitch and yaw.
static Ship make_needle(Priority priority) {
    constexpr double half = 5e4;
    Ship ship = make_ship({{.position = {-half, 0, 0}, .direction = {1, 0, 0}, .max_thrust = 1e12},
                           {.position = {half, 0, 0}, .direction = {-1, 0, 0}, .max_thrust = 1e11}},
                          priority);
    for (const double end : {half, -half}) {
        for (const double sign : {1.0, -1.0}) {
            ship.thrusters.push_back(
                {.position = {end, 0, 0}, .direction = {0, sign, 0}, .max_thrust = 1e10});
            ship.thrusters.push_back(
                {.position = {end, 0, 0}, .direction = {0, 0, sign}, .max_thrust = 1e10});
        }
    }
    for (const double side : {500.0, -500.0}) {
        for (const double sign : {1.0, -1.0}) {
            ship.thrusters.push_back(
                {.position = {0, side, 0}, .direction = {0, 0, sign}, .max_thrust = 1e7});
        }
    }
    return ship;
}

TEST_CASE("allocate: a weak axis gets all it can when the others are asked for too much") {
    constexpr double most_roll = 1e10;  // N m, two jets 500 m from the axis
    for (const Priority priority : {Priority::TorqueFirst, Priority::ForceFirst}) {
        INFO("priority " << static_cast<int>(priority));
        const Ship ship = make_needle(priority);
        const auto roll = [&](Vec3 force, Vec3 torque) {
            return allocate(ship, {.force = force, .torque = torque}, {}, dt).achieved.torque.x;
        };
        CHECK(roll({}, {1.01 * most_roll, 0, 0}) == Approx(most_roll).epsilon(1e-6));
        CHECK(roll({2e12, 0, 0}, {0.5 * most_roll, 0, 0}) ==
              Approx(0.5 * most_roll).epsilon(1e-6));
        CHECK(roll({}, {0.5 * most_roll, 2e16, 0}) == Approx(0.5 * most_roll).epsilon(1e-6));
    }
}

TEST_CASE("allocate: balanced scales both") {
    const Allocation a = allocate(make_beam(Priority::Balanced),
                                  {.force = {0, 300, 0}, .torque = {0, 0, 100}}, {}, dt);
    // Force f and torque t (arm 1 m) need f + t <= 200 here, so the scale is one half.
    CHECK(a.status == Status::Saturated);
    check_vector(a.achieved.force, {0, 150, 0});
    check_vector(a.achieved.torque, {0, 0, 50});
    CHECK(a.force_fraction == Approx(0.5));
    CHECK(a.torque_fraction == Approx(0.5));
}

TEST_CASE("allocate: what cannot be done does not spoil what can") {
    // Nothing here pushes along x or z, or turns about x or y.
    const Wrench request{.force = {500, 50, 20}, .torque = {70, -30, 40}};
    for (const Priority p : {Priority::TorqueFirst, Priority::ForceFirst, Priority::Balanced}) {
        INFO("priority " << static_cast<int>(p));
        const Allocation a = allocate(make_beam(p), request, {}, dt);
        CHECK(a.status == Status::Underactuated);
        check_vector(a.achieved.force, {0, 50, 0});
        check_vector(a.achieved.torque, {0, 0, 40});
        // Shares are measured along the request.
        CHECK(a.force_fraction == Approx(50.0 * 50 / (500 * 500 + 50 * 50 + 20 * 20)));
    }
}

TEST_CASE("allocate: a main engine slightly off centre is balanced by the small jets") {
    // The engine sits 1 cm off centre. At full thrust it makes 1000 N m, and the pair of
    // jets, 10 m from the centre, needs 50 N each to cancel that.
    const Ship ship = make_ship(
        {{.position = {0.01, 0, -5}, .direction = {0, 0, 1}, .max_thrust = 100'000},
         {.position = {0, 0, 10}, .direction = {1, 0, 0}, .max_thrust = 40},
         {.position = {0, 0, -10}, .direction = {-1, 0, 0}, .max_thrust = 40}});
    const Allocation gentle = allocate(ship, {.force = {0, 0, 50'000}}, {}, dt);
    CHECK(gentle.status == Status::Ok);
    check_thrusts(gentle, {50'000, 25, 25});

    // Jets of 40 N allow 80% of full thrust. Torque first: hold the engine back to that.
    const Allocation full = allocate(ship, {.force = {0, 0, 100'000}}, {}, dt);
    CHECK(full.status == Status::Saturated);
    check_thrusts(full, {80'000, 40, 40});
    CHECK(full.force_fraction == Approx(0.8));
}

TEST_CASE("allocate: rounding noise in the layout does not stop an engine") {
    // Single-precision geometry leaves a main engine a hair off centre and off axis, with
    // nothing on board that could correct for it.
    for (const Priority p : {Priority::TorqueFirst, Priority::ForceFirst, Priority::Balanced}) {
        const Ship ship = make_ship({{.position = {1.2e-7, -0.9e-7, -5},
                                      .direction = normalized(Vec3{0.6e-7, 0, 1}),
                                      .max_thrust = 1000},
                                     {.position = {2, 1e-7, -5},
                                      .direction = normalized(Vec3{0, 1e-7, 1}),
                                      .max_thrust = 1000},
                                     {.position = {-2, 0, -5},
                                      .direction = {0, 0, 1},
                                      .max_thrust = 1000}},
                                    p);
        const Allocation straight = allocate(ship, {.force = {0, 0, 1500}}, {}, dt);
        CHECK(straight.status == Status::Ok);
        CHECK(straight.achieved.force.z == Approx(1500));
        const Allocation sideways = allocate(ship, {.force = {100, 0, 1500}}, {}, dt);
        CHECK(sideways.status == Status::Underactuated);
        CHECK(sideways.achieved.force.z == Approx(1500).epsilon(1e-3));
    }
}

TEST_CASE("allocate: opposed thrusters with nothing else do not fight each other") {
    // Equal and opposite, both off centre by the same arm but for rounding. A pure force is
    // impossible; burning both flat out for the last 1e-7 of it would be absurd.
    const Ship ship = make_ship(
        {{.position = {-1, 0, 1}, .direction = {1, 0, 0}, .max_thrust = 1000},
         {.position = {1, 0, 1.0000001}, .direction = {-1, 0, 0}, .max_thrust = 1000}});
    const Allocation a = allocate(ship, {.force = {500, 0, 0}}, {}, dt);
    CHECK(a.status == Status::Underactuated);
    check_thrusts(a, {0, 0});
}

TEST_CASE("allocate: a disabled thruster stays off and the others cover for it") {
    Ship ship = make_beam();
    ship.thrusters[0].availability = Availability::Disabled;
    const Allocation a = allocate(ship, {.force = {0, 60, 0}}, {}, dt);
    CHECK(a.status == Status::Underactuated);  // no pure +y force without the first one
    CHECK(a.thrusters[0].thrust == 0);
    CHECK_FALSE(a.thrusters[0].at_limit);
    check_vector(a.achieved.torque, {});
    CHECK(allocate(ship, {.force = {0, -60, 0}}, {}, dt).status == Status::Ok);
}

TEST_CASE("allocate: a stuck thruster fires at its cap and the others compensate") {
    Ship ship = make_beam();
    ship.thrusters[0].availability = Availability::StuckOn;
    const Allocation idle = allocate(ship, {}, {}, dt);
    CHECK(idle.status == Status::Ok);
    check_thrusts(idle, {100, 0, 100, 0});
    CHECK(idle.thrusters[0].at_limit);

    CHECK(allocate(ship, {.force = {0, 200, 0}}, {}, dt).status == Status::Ok);
    // Turning the other way takes both the opposing thrusters, and their forces do not
    // cancel. Torque comes first, so that is what happens.
    const Allocation b = allocate(ship, {.torque = {0, 0, -100}}, {}, dt);
    CHECK(b.status == Status::Saturated);
    check_thrusts(b, {100, 100, 100, 0});
    check_vector(b.achieved.torque, {0, 0, -100});

    // Stuck beats a throttle rate that could never have got it there.
    ship.thrusters[0].max_throttle_rate = 0.01;
    CHECK(allocate(ship, {}, {}, dt).thrusters[0].thrust == 100);
}

TEST_CASE("allocate: a ship without working thrusters") {
    Ship ship = make_ship({});
    CHECK(allocate(ship, {}, {}, dt).status == Status::Ok);
    CHECK(allocate(ship, {.force = {1, 0, 0}}, {}, dt).status == Status::Underactuated);

    ship = make_beam();
    for (Thruster& t : ship.thrusters) t.max_thrust = 0;
    const Allocation a = allocate(ship, {.force = {0, 5, 0}}, {}, dt);
    CHECK(a.status == Status::Underactuated);
    check_thrusts(a, {0, 0, 0, 0});
    CHECK(a.thrusters[0].throttle == 0);
}

TEST_CASE("allocate: throttle rates limit the change per tick") {
    Ship ship = make_ship({{.position = {}, .direction = {0, 0, 1}, .max_thrust = 100,
                            .max_throttle_rate = 2}});
    Memory memory;
    const Wrench request{.force = {0, 0, 100}};
    for (const double expected : {20.0, 40.0, 60.0, 80.0, 100.0, 100.0}) {
        const Allocation a = allocate(ship, request, memory, 0.1);
        CHECK(a.thrusters[0].thrust == Approx(expected));
        CHECK(a.status == (a.force_fraction == 1 ? Status::Ok : Status::Saturated));
        memory = a.memory;
    }
    for (const double expected : {80.0, 60.0, 40.0, 20.0, 0.0, 0.0}) {
        const Allocation a = allocate(ship, {}, memory, 0.1);
        CHECK(a.thrusters[0].thrust == Approx(expected).margin(1e-9));
        memory = a.memory;
    }
}

TEST_CASE("allocate: while one engine spools up the balance is kept") {
    // The left engine is slow. With torque first, the right one waits for it.
    Ship ship = make_ship({{.position = {-1, 0, 0}, .direction = {0, 0, 1}, .max_thrust = 100,
                            .max_throttle_rate = 1},
                           {.position = {1, 0, 0}, .direction = {0, 0, 1}, .max_thrust = 100}});
    Memory memory;
    for (int i = 1; i <= 5; ++i) {
        const Allocation a = allocate(ship, {.force = {0, 0, 200}}, memory, 0.1);
        check_thrusts(a, {10.0 * i, 10.0 * i});
        memory = a.memory;
    }
}

TEST_CASE("allocate: slow jets start a turn without help from the engines") {
    // Running just one of the engines would turn the ship sooner, but push it as well.
    Ship ship = make_ship(
        {{.position = {-1, 0, -5}, .direction = {0, 0, 1}, .max_thrust = 1000},
         {.position = {1, 0, -5}, .direction = {0, 0, 1}, .max_thrust = 1000},
         {.position = {0, 0, 5}, .direction = {1, 0, 0}, .max_thrust = 10, .max_throttle_rate = 1},
         {.position = {0, 0, -5}, .direction = {-1, 0, 0}, .max_thrust = 10,
          .max_throttle_rate = 2}});
    ship.settings.priority = GENERATE(Priority::TorqueFirst, Priority::Balanced);
    Memory memory;
    for (int i = 1; i <= 10; ++i) {
        const Allocation a = allocate(ship, {.torque = {0, 100, 0}}, memory, 0.1);
        CAPTURE(i);
        check_thrusts(a, {0, 0, 1.0 * i, 1.0 * i});
        CHECK(a.status == (i < 10 ? Status::Saturated : Status::Ok));
        memory = a.memory;
    }
    // Once the jets are at their caps, torque first does take an engine.
    const Allocation more = allocate(ship, {.torque = {0, 600, 0}}, memory, 0.1);
    const double expected = ship.settings.priority == Priority::TorqueFirst ? 500 : 0;
    check_thrusts(more, {expected, 0, 10, 10});
}

TEST_CASE("allocate: an engine off centre waits for slow jets to balance it") {
    Ship ship = make_ship(
        {{.position = {1, 0, -5}, .direction = {0, 0, 1}, .max_thrust = 1000},
         {.position = {0, 0, 5}, .direction = {1, 0, 0}, .max_thrust = 10, .max_throttle_rate = 1},
         {.position = {0, 0, -5}, .direction = {-1, 0, 0}, .max_thrust = 10,
          .max_throttle_rate = 1}});
    ship.settings.priority =
        GENERATE(Priority::TorqueFirst, Priority::ForceFirst, Priority::Balanced);
    Memory memory;
    for (int i = 1; i <= 10; ++i) {
        const Allocation a = allocate(ship, {.force = {0, 0, 100}}, memory, 0.1);
        CAPTURE(i);
        check_thrusts(a, {10.0 * i, 1.0 * i, 1.0 * i});
        memory = a.memory;
    }
}

TEST_CASE("allocate: min_thrust means off or at least that much") {
    Ship ship = make_ship({{.position = {}, .direction = {0, 0, 1}, .max_thrust = 100,
                            .min_thrust = 40}});
    const auto thrust_for = [&](double force, const Memory& memory) {
        return allocate(ship, {.force = {0, 0, force}}, memory, dt).thrusters[0].thrust;
    };
    CHECK(thrust_for(70, {}) == Approx(70));
    CHECK(thrust_for(40, {}) == Approx(40));
    CHECK(thrust_for(35, {}) == Approx(40));
    CHECK(thrust_for(10, {}) == 0);
    CHECK(thrust_for(0, {}) == 0);

    // In between, an engine that is off stays off and one that is on stays on.
    Memory on;
    on.thruster_count = 1;
    on.thrust[0] = 40;
    CHECK(thrust_for(20, {}) == 0);
    CHECK(thrust_for(20, on) == Approx(40));
    CHECK(thrust_for(5, on) == 0);
}

TEST_CASE("allocate: fewer engines run when a gentle push would be below their minimum") {
    // Four engines in a square, at least 40% each. 30% of the total needs two of them,
    // and to keep the torque at zero they must be opposite each other.
    Ship ship = make_ship({});
    for (const Vec3 p : {Vec3{1, 1, 0}, {-1, 1, 0}, {-1, -1, 0}, {1, -1, 0}}) {
        ship.thrusters.push_back(
            {.position = p, .direction = {0, 0, 1}, .max_thrust = 100, .min_thrust = 40});
    }
    const Allocation a = allocate(ship, {.force = {0, 0, 120}}, {}, dt);
    CHECK(a.status == Status::Ok);
    check_vector(a.achieved.force, {0, 0, 120});
    check_vector(a.achieved.torque, {});
    int firing = 0;
    for (const ThrusterOutput& o : a.thrusters) firing += o.thrust > 0;
    CHECK(firing == 2);

    // A slowly varying request does not make them take turns.
    Memory memory = a.memory;
    for (int i = 0; i < 100; ++i) {
        const Allocation b = allocate(ship, {.force = {0, 0, 120 + 30 * std::sin(0.3 * i)}},
                                      memory, dt);
        CHECK(b.status == Status::Ok);
        for (std::size_t k = 0; k < 4; ++k) {
            CHECK((b.thrusters[k].thrust > 0) == (a.thrusters[k].thrust > 0));
        }
        memory = b.memory;
    }
}

TEST_CASE("allocate: force first lights an engine even if it turns the ship") {
    // Two engines side by side, at least 40% each, and jets too small to balance one of them.
    // A quarter of their thrust takes one engine alone.
    Ship ship = make_ship({}, Priority::ForceFirst);
    for (const double y : {-2.0, 2.0}) {
        ship.thrusters.push_back({.position = {0, y, -15}, .direction = {0, 0, 1},
                                  .max_thrust = 500e3, .min_thrust = 200e3});
    }
    for (const double z : {-14.0, 14.0}) {
        for (const double y : {-1.0, 1.0}) {
            ship.thrusters.push_back(
                {.position = {0, 0, z}, .direction = {0, y, 0}, .max_thrust = 1000});
        }
    }
    const Wrench request{.force = {0, 0, 250e3}};
    Memory memory;
    for (int i = 0; i < 20; ++i) {
        const Allocation a = allocate(ship, request, memory, dt);
        CHECK(a.achieved.force.z == Approx(250e3));
        memory = a.memory;
    }

    // Torque first keeps the ship straight instead.
    ship.settings.priority = Priority::TorqueFirst;
    check_vector(allocate(ship, request, {}, dt).achieved.torque, {}, 1e-3);
}

TEST_CASE("allocate: lighting up a slow engine jumps to its minimum") {
    Ship ship = make_ship({{.position = {}, .direction = {0, 0, 1}, .max_thrust = 100,
                            .min_thrust = 40, .max_throttle_rate = 1}});
    Memory memory;
    for (const double expected : {40.0, 50.0, 60.0, 70.0}) {
        const Allocation a = allocate(ship, {.force = {0, 0, 70}}, memory, 0.1);
        CHECK(a.thrusters[0].thrust == Approx(expected));
        memory = a.memory;
    }
    for (const double expected : {60.0, 50.0, 0.0}) {
        const Allocation a = allocate(ship, {}, memory, 0.1);
        CHECK(a.thrusters[0].thrust == Approx(expected).margin(1e-9));
        memory = a.memory;
    }
}

TEST_CASE("allocate: minimum fuel picks the straight thruster over the angled pair") {
    // Two thrusters canted 60 degrees waste half their thrust; one more pushes straight.
    const double c = 0.5, s = std::sqrt(3.0) / 2;
    Ship ship = make_ship({{.position = {}, .direction = {s, 0, c}, .max_thrust = 100},
                           {.position = {}, .direction = {-s, 0, c}, .max_thrust = 100},
                           {.position = {}, .direction = {0, 0, 1}, .max_thrust = 100}});
    const Wrench request{.force = {0, 0, 80}};
    const Allocation smooth = allocate(ship, request, {}, dt);
    CHECK(smooth.thrusters[0].thrust > 1);

    ship.settings.objective = Objective::MinimumFuel;
    check_thrusts(allocate(ship, request, {}, dt), {0, 0, 80});
    check_thrusts(allocate(ship, {.force = {0, 0, 150}}, {}, dt), {50, 50, 100});
}

TEST_CASE("allocate: garbage in memory is survivable") {
    const Ship ship = make_beam();
    Memory memory;
    memory.thruster_count = 4;
    memory.thrust[0] = std::numeric_limits<double>::quiet_NaN();
    memory.thrust[1] = -1e300;
    memory.thrust[2] = infinity;
    memory.bound[3] = 100;
    const Allocation a = allocate(ship, {.force = {0, 60, 0}}, memory, dt);
    CHECK(a.status == Status::Ok);
    check_thrusts(a, {30, 30, 0, 0});
}

TEST_CASE("step: an invalid tick puts the thrusters out, and they start again from there") {
    Ship ship = make_beam();
    for (Thruster& t : ship.thrusters) t.max_throttle_rate = 1;
    const Command push{.translation = Translation::force({.force = {0, 200, 0}})};
    Memory memory;
    for (int i = 0; i < 20; ++i) memory = step(ship, {}, push, memory, 0.1).memory;
    CHECK(memory.thrust[0] == Approx(100));

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto carry_on = [&](const Memory& after) {
        CHECK(after.thrust[0] == 0);
        const StepResult r = step(ship, {}, push, after, 0.1);
        CHECK(r.report.status == Status::Saturated);
        CHECK(r.thrusters[0].throttle == Approx(0.1));
    };
    const StepResult off = step(ship, {.velocity = {nan, 0, 0}}, push, memory, 0.1);
    CHECK(off.report.status == Status::InvalidInput);
    CHECK(off.thrusters[0].thrust == 0);
    carry_on(off.memory);
    carry_on(allocate(ship, {.force = {nan, 0, 0}}, memory, 0.1).memory);
}

TEST_CASE("step: garbage in memory does not switch the ship off") {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    Memory memory;
    const Command point{
        .attitude = Attitude::point({.body_axis = {0, 0, 1}, .toward = {1, 0, 1}}),
        .translation = Translation::go_to(
            {.target = {.position = {0, 50, 0}, .velocity = {0, 1, 0}}, .pass_through = true})};
    Ship ship = make_beam();
    memory = step(ship, {}, point, memory, dt).memory;
    const auto spoil = [&](Vec3 Memory::*field) {
        Memory bad = memory;
        (bad.*field).y = nan;
        return bad;
    };
    std::vector<Memory> spoilt;
    for (const auto field : {&Memory::turn_axis, &Memory::burn_direction, &Memory::aim,
                             &Memory::aim_rate, &Memory::pass_point, &Memory::pass_velocity}) {
        spoilt.push_back(spoil(field));
    }
    spoilt.push_back(memory);
    spoilt.back().pass_time = nan;
    for (std::size_t i = 0; i < spoilt.size(); ++i) {
        INFO("field " << i);
        for (int k = 0; k < 3; ++k) {
            const StepResult r = step(ship, {}, point, spoilt[i], dt);
            CHECK(r.report.status != Status::InvalidInput);
            CHECK(std::isfinite(r.report.requested.force.y));
            spoilt[i] = r.memory;
        }
        CHECK(std::isfinite(length(spoilt[i].aim_rate)));
        CHECK(std::isfinite(length(spoilt[i].pass_velocity)));
    }
}

TEST_CASE("step: nothing asked for, nothing fired") {
    const StepResult r = step(make_beam(), {}, {}, {}, dt);
    REQUIRE(r.thrusters.size() == 4);
    CHECK(r.report.status == Status::Ok);
    for (const ThrusterOutput& t : r.thrusters) CHECK(t.thrust == 0);
    CHECK(r.memory.steps == 1);
}
