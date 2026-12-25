// Movable thrusters, one request at a time: which way they swing, and what they make on the way.
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <vector>

#include "../examples/example_ship.h"
#include "bench.h"
#include "control_ships.h"
#include "layout.h"

using namespace test;
using namespace jetselect::literals;

namespace {

Ship body_only() {
    return {.body = {.mass = 1000, .inertia = Mat3::diagonal(2000, 2000, 2000)}};
}

// Four nacelles at the corners that push up and swing fore and aft, and two that also tilt
// sideways if asked.
Ship nacelles(double rate, double range = 60_deg, bool cones = false) {
    Ship ship = body_only();
    for (const double x : {-3.0, 3.0}) {
        for (const double y : {-2.0, 2.0}) {
            ship.thrusters.push_back(
                {.position = {x, y, 0},
                 .direction = {0, 0, 1},
                 .max_thrust = 5000,
                 .gimbal = cones ? Gimbal::cone(range, rate)
                                 : Gimbal::hinge({0, 1, 0}, -range, range, rate)});
        }
    }
    return ship;
}

double off_by(const Ship& ship, const Wrench& wanted, const Allocation& a) {
    return relative_distance(ship, wanted, a.achieved);
}

double angle_between(Vec3 a, Vec3 b) { return std::atan2(length(cross(a, b)), dot(a, b)); }

Gimbal any_gimbal(Random& random, Vec3 direction, double rate, bool square = true) {
    if (random.below(2) == 0) {
        const double low = -random.between(0, pi / 2), high = random.between(0, pi / 2);
        Vec3 axis = random.direction();
        if (square) axis = normalized(cross(direction, axis));
        return Gimbal::hinge(axis, low, high, rate);
    }
    return Gimbal::cone(random.between(0.02, pi / 2), rate);
}

// Swings some of the thrusters by random angles within their range.
Ship frozen(const Ship& ship, const std::vector<Vec3>& deflection) {
    Ship fixed = ship;
    for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
        fixed.thrusters[i].direction =
            detail::thrust_direction(ship.thrusters[i], deflection[i]);
        fixed.thrusters[i].gimbal = Gimbal::fixed();
    }
    return fixed;
}

std::vector<Vec3> any_deflection(Random& random, const Ship& ship) {
    std::vector<Vec3> all;
    for (const Thruster& t : ship.thrusters) {
        const Gimbal& g = t.gimbal;
        Vec3 deflection{};
        if (g.kind == GimbalKind::Hinge) {
            deflection = g.axis * random.between(g.min_angle, g.max_angle);
        } else if (g.kind == GimbalKind::Cone) {
            const Vec3 across = normalized(cross(t.direction, random.direction()));
            deflection = across * random.between(0, g.max_angle);
        }
        all.push_back(deflection);
    }
    return all;
}

Ship any_movable_ship(Random& random, double rate, int most = 16, bool square = true) {
    ShipOptions o;
    o.thrusters = 2 + random.below(most - 1);
    o.style = static_cast<Style>(random.below(style_count));
    o.force = random.power_of_ten(0, 13);
    o.size = random.power_of_ten(0, 5);
    Ship ship = random_ship(random, o);
    for (Thruster& t : ship.thrusters) {
        if (random.below(2) == 0) t.gimbal = any_gimbal(random, t.direction, rate, square);
    }
    ship.settings.priority = static_cast<Priority>(random.below(3));
    return ship;
}

}  // namespace

TEST_CASE("gimbal: a hinge swings to where the force is wanted") {
    Bench bench{.ship = nacelles(infinity)};
    const Wrench wanted{.force = {3000, 0, 6000}, .torque = {}};
    const Allocation a = bench.ask(wanted);
    CHECK(a.status == Status::Ok);
    CHECK(off_by(bench.ship, wanted, a) < 1e-9);
    for (const ThrusterOutput& o : a.thrusters) {
        CHECK(std::abs(o.gimbal.y - std::atan2(0.5, 1)) < 1e-6);
        CHECK(std::abs(o.gimbal.x) + std::abs(o.gimbal.z) <= 0);
        CHECK(std::abs(o.thrust - std::hypot(3000, 6000) / 4) < 1e-3);
    }
}

TEST_CASE("gimbal: a nozzle takes its time, and the forces are those of where it is") {
    Bench bench{.ship = nacelles(0.5)};
    const Wrench wanted{.force = {3000, 0, 6000}, .torque = {}};
    const double angle = std::atan2(0.5, 1);
    int ticks = 0;
    Allocation a;
    double before = 0;
    while (ticks < 200) {
        a = bench.ask(wanted);
        ++ticks;
        CHECK(a.thrusters[0].gimbal.y >= before - 1e-12);  // and never back
        before = a.thrusters[0].gimbal.y;
        if (a.status == Status::Ok) break;
        CHECK(a.status == Status::Saturated);
    }
    CHECK(a.status == Status::Ok);
    CHECK(ticks <= static_cast<int>(angle / (0.5 * 0.02)) + 2);
}

TEST_CASE("gimbal: hinges with half a turn of travel") {
    Bench bench{.ship = nacelles(2, 90_deg)};
    for (const Vec3 force : {Vec3{8000, 0, 0}, Vec3{-8000, 0, 0}, Vec3{0, 0, 8000},
                             Vec3{8000, 0, 100}, Vec3{-8000, 0, 100}}) {
        const Allocation a = bench.ask_for({.force = force, .torque = {}}, 100);
        CAPTURE(force.x, force.z);
        CHECK(a.status == Status::Ok);
    }
    // Straight down is out of the question, whichever way they swing.
    const Allocation down = bench.ask_for({.force = {0, 0, -8000}, .torque = {}}, 100);
    CHECK(down.status == Status::Underactuated);
    CHECK(length(down.achieved.force) < 1e-6 * 8000);
}

TEST_CASE("gimbal: anything that some angles and thrusts can do gets done") {
    int failures = 0;
    for (int i = 0; i < 600; ++i) {
        INFO("ship " << i);
        Random random(41'000'000u + static_cast<unsigned>(i));
        const Ship ship = any_movable_ship(random, infinity);
        const Wrench wanted = attainable_wrench(random, frozen(ship, any_deflection(random, ship)));
        const Allocation a = Bench{.ship = ship}.ask(wanted);
        const double off = off_by(ship, wanted, a);
        CAPTURE(off);
        if (!(off < 1e-6)) ++failures;
        CHECK(off < 1e-3);
    }
    // Requests on the very edge of what is possible may come out slightly short.
    CHECK(failures <= 3);
}

TEST_CASE("gimbal: nozzles with a lot of range next to ones with hardly any") {
    // Few thrusters in one plane, along one line, of very different sizes: most requests that
    // they can do at all leave some of them no choice.
    int short_of_it = 0;
    for (int i = 0; i < 6000; ++i) {
        INFO("ship " << i);
        Random random(43'000'000u + static_cast<unsigned>(i));
        Ship ship = body_only();
        const int count = 2 + random.below(5);
        const auto in_plane = [&] {
            const double angle = random.between(0, 2 * pi);
            return Vec3{std::cos(angle), std::sin(angle), 0};
        };
        for (int k = 0; k < count; ++k) {
            const double along = random.between(-1, 1);
            Thruster t{.position = {along, random.between(-2e-3, 2e-3), 0},
                       .direction = in_plane(),
                       .max_thrust = random.below(3) == 0 ? 1.0 : 1000.0};
            const double ranges[] = {0.01, 0.1, 0.5, 1.0, pi / 2};
            if (random.below(3) > 0) {
                const double range = ranges[random.below(5)];
                t.gimbal = random.below(2) == 0
                               ? Gimbal::cone(range, infinity)
                               : Gimbal::hinge({0, 0, 1}, random.below(2) == 0 ? 0 : -range,
                                               range, infinity);
            }
            ship.thrusters.push_back(t);
        }
        ship.settings.priority = static_cast<Priority>(random.below(3));
        const Wrench wanted = attainable_wrench(random, frozen(ship, any_deflection(random, ship)));
        const Allocation a = Bench{.ship = ship}.ask(wanted);
        if (!(off_by(ship, wanted, a) < 1e-4)) ++short_of_it;
    }
    CHECK(short_of_it <= 3);
}

// The best answer over a grid of angles, for ships with two movable thrusters. The library may
// not be worse than that, whatever the priority.
TEST_CASE("gimbal: as good as trying every angle") {
    int checked = 0, worse = 0;
    for (int i = 0; i < 90; ++i) {
        INFO("ship " << i);
        Random random(42'000'000u + static_cast<unsigned>(i));
        ShipOptions o;
        o.thrusters = 2 + random.below(7);
        o.style = static_cast<Style>(random.below(style_count));
        Ship ship = random_ship(random, o);
        for (std::size_t k = 0; k < 2; ++k) {
            ship.thrusters[k].gimbal =
                any_gimbal(random, ship.thrusters[k].direction, infinity);
        }
        const bool torque_first = random.below(2) == 0;
        ship.settings.priority = torque_first ? Priority::TorqueFirst : Priority::ForceFirst;
        const double strength = random.power_of_ten(-1.5, 0.3);
        const Wrench wanted = any_wrench(random, ship, strength);

        const auto miss = [&](const Allocation& a) {
            const double force = length(wanted.force - a.achieved.force) / total_cap(ship);
            const double torque =
                length(wanted.torque - a.achieved.torque) / (total_cap(ship) * size_of(ship));
            return torque_first ? std::pair{torque, force} : std::pair{force, torque};
        };
        const auto found = miss(Bench{.ship = ship}.ask(wanted));

        const auto choices = [&](const Thruster& t) {
            std::vector<Vec3> all{{}};
            const Gimbal& g = t.gimbal;
            const Vec3 side = detail::square_to(t.direction), other = cross(t.direction, side);
            for (int k = 0; k <= 24 && g.kind == GimbalKind::Hinge; ++k) {
                all.push_back(g.axis * (g.min_angle + (g.max_angle - g.min_angle) * k / 24));
            }
            for (int ring = 1; ring <= 3 && g.kind == GimbalKind::Cone; ++ring) {
                for (int k = 0; k < 8 * ring; ++k) {
                    const double angle = 2 * pi * k / (8 * ring);
                    all.push_back((side * std::cos(angle) + other * std::sin(angle)) *
                                  (g.max_angle * ring / 3));
                }
            }
            return all;
        };
        std::vector<Vec3> deflection(ship.thrusters.size());
        std::pair best{infinity, infinity};
        for (const Vec3& first : choices(ship.thrusters[0])) {
            for (const Vec3& second : choices(ship.thrusters[1])) {
                deflection[0] = first;
                deflection[1] = second;
                const auto got = miss(allocate(frozen(ship, deflection), wanted, {}, 0.02));
                if (got.first < best.first - 1e-6 ||
                    (got.first < best.first + 1e-6 && got.second < best.second)) {
                    best = got;
                }
            }
        }
        ++checked;
        CAPTURE(found.first, best.first, found.second, best.second);
        CHECK(found.first < best.first * 1.001 + 1e-5);
        if (found.first > best.first + 1e-5 ||
            (found.first > best.first - 1e-6 && found.second > best.second + 1e-3)) {
            ++worse;
        }
    }
    CHECK(checked == 90);
    CHECK(worse <= 1);
}

namespace {

// All kinds of movable thrusters and all kinds of requests, with the rules checked every time.
void put_to_the_test(int number, double nudge = 0) {
    INFO("ship " << number);
    Random random(43'000'000u + static_cast<unsigned>(number));
    Ship ship = any_movable_ship(random, random.power_of_ten(-2, 1), 24, false);
    for (Thruster& t : ship.thrusters) {
        const int kind = random.below(12);
        if (kind == 0) t.availability = Availability::Disabled;
        if (kind == 1) t.availability = Availability::StuckOn;
        if (kind <= 4) t.min_thrust = random.between(0, 0.6) * t.max_thrust;
        if (kind >= 3 && kind <= 6) t.max_throttle_rate = random.power_of_ten(-1, 1);
        if (kind == 7) t.throttling = Throttling::OnOff;
        if (kind == 8) t.gimbal.max_rate = infinity;
        t.position = t.position * (1 + nudge);
    }
    if (random.below(4) == 0) ship.settings.objective = Objective::MinimumFuel;
    Bench bench{.ship = ship};
    Wrench wanted{};
    for (int tick = 0; tick < 40; ++tick) {
        INFO("tick " << tick);
        if (tick % 8 == 0) wanted = any_wrench(random, ship, random.power_of_ten(-2, 0.5));
        if (tick % 16 == 0) wanted = attainable_wrench(random, ship, 0.5);
        const Allocation a = bench.ask(wanted, random.power_of_ten(-3, -0.5));
        CHECK(a.status != Status::InvalidInput);
    }
}

}  // namespace

TEST_CASE("gimbal: the rules of the hardware hold for any ship, request and tick") {
    for (int i = 0; i < 150; ++i) put_to_the_test(i);
}

TEST_CASE("gimbal: the rules hold however the numbers happen to be rounded") {
    // Two ships with hinged engines that have a minimum. In one try out of twenty, rounding error
    // used to grow until the solver took such an engine to point out of the plane of its hinge.
    for (const int ship : {51, 412}) {
        for (int i = 1; i <= 30; ++i) put_to_the_test(ship, 1e-13 * i);
    }
}

TEST_CASE("gimbal: a constant request settles down and stays there") {
    int late = 0;
    for (int i = 0; i < 150; ++i) {
        INFO("ship " << i);
        Random random(44'000'000u + static_cast<unsigned>(i));
        const Ship ship = any_movable_ship(random, 1);
        const Wrench wanted =
            attainable_wrench(random, frozen(ship, any_deflection(random, ship)), 0.9);
        Bench bench{.ship = ship};
        // At 1 rad/s no nozzle needs more than half a turn, 3.2 s.
        const Allocation a = bench.ask_for(wanted, 40, 0.1);
        const Allocation b = bench.ask(wanted, 0.1);
        if (off_by(ship, wanted, a) > 1e-6) ++late;
        for (std::size_t k = 0; k < ship.thrusters.size(); ++k) {
            CHECK(length(b.thrusters[k].gimbal - a.thrusters[k].gimbal) < 1e-4);
            CHECK(std::abs(b.thrusters[k].throttle - a.thrusters[k].throttle) < 1e-3);
        }
    }
    CHECK(late <= 1);
}

namespace {

// Asks a ship and a copy of another size for the same. `nudge` only changes the rounding.
void compare_sizes(int number, double nudge) {
    INFO("ship " << number << ", nudge " << nudge);
    Random random(45'000'000u + static_cast<unsigned>(number));
    const Ship ship = any_movable_ship(random, 1);
    const double length_factor = random.power_of_ten(-3, 3) * (1 + nudge);
    const double force_factor = random.power_of_ten(-6, 6) * (1 + 1.7 * nudge);
    const Ship other = scaled(ship, length_factor, force_factor / length_factor, 1);
    Bench one{.ship = ship}, two{.ship = other};
    for (int tick = 0; tick < 10; ++tick) {
        const Wrench w = attainable_wrench(random, frozen(ship, any_deflection(random, ship)));
        const Allocation a = one.ask(w, 0.1);
        const Allocation b =
            two.ask({w.force * force_factor, w.torque * (force_factor * length_factor)}, 0.1);
        for (std::size_t k = 0; k < ship.thrusters.size(); ++k) {
            CHECK(length(a.thrusters[k].gimbal - b.thrusters[k].gimbal) < 1e-3);
            CHECK(std::abs(a.thrusters[k].throttle - b.thrusters[k].throttle) < 1e-3);
        }
    }
}

}  // namespace

TEST_CASE("gimbal: the same at every size") {
    for (int i = 0; i < 60; ++i) compare_sizes(i, 0);
}

TEST_CASE("gimbal: a nozzle that is off does not turn because of rounding") {
    // These have one that is off for a while. Rounding made that a push of 1e-16, and the nozzle
    // turned to wherever that pointed.
    for (const int ship : {26, 59}) {
        for (int i = 1; i <= 40; ++i) compare_sizes(ship, 1e-13 * i);
    }
}

TEST_CASE("gimbal: a nozzle with next to nothing to do does not hold up the others") {
    // One nozzle of this ship is ideally off. Whether rounding makes that zero or a hair more
    // depends on the size, and must not decide what the ship can do this tick.
    for (unsigned size = 100; size < 300; ++size) {
        INFO("size " << size);
        Random random(45'000'047u), sizes(size);
        const Ship ship = any_movable_ship(random, 1);
        random.power_of_ten(-3, 3);
        random.power_of_ten(-6, 6);
        const double length_factor = sizes.power_of_ten(-3, 3);
        const double force_factor = sizes.power_of_ten(-6, 6);
        Bench one{.ship = ship};
        Bench two{.ship = scaled(ship, length_factor, force_factor / length_factor, 1)};
        for (int tick = 0; tick < 10; ++tick) {
            const Wrench w = attainable_wrench(random, frozen(ship, any_deflection(random, ship)));
            const Allocation a = one.ask(w, 0.1);
            const Allocation b =
                two.ask({w.force * force_factor, w.torque * (force_factor * length_factor)}, 0.1);
            for (std::size_t k = 0; k < ship.thrusters.size(); ++k) {
                CHECK(std::abs(a.thrusters[k].throttle - b.thrusters[k].throttle) < 1e-3);
            }
        }
    }
}

// ---- What usually goes wrong with vectored thrust ---------------------------------------

TEST_CASE("gimbal: a request that passes through zero does not make the nozzles chatter") {
    for (const bool cones : {false, true}) {
        CAPTURE(cones);
        Bench bench{.ship = nacelles(3, 90_deg, cones)};
        bench.ask_for({.force = {4000, 0, 0}, .torque = {}}, 100);
        Vec3 before = bench.memory.gimbal[0];
        double travel = 0;
        for (int i = 0; i <= 400; ++i) {
            // A slow reversal, with noise in the last digits as it crosses zero.
            const double noise = i % 2 == 0 ? 1e-9 : -1e-9;
            const double force = 4000.0 * (200 - i) / 200;
            const Allocation a = bench.ask({.force = {force + noise, 0, 0}, .torque = {}});
            travel += length(a.thrusters[0].gimbal - before);
            before = a.thrusters[0].gimbal;
        }
        // From one side to the other, once.
        CHECK(travel < 1.01 * pi);
        CHECK(travel > 0.99 * pi);

        // Around zero for good.
        travel = 0;
        for (int i = 0; i < 200; ++i) {
            const Allocation a =
                bench.ask({.force = {i % 2 == 0 ? 1e-6 : -1e-6, 0, 0}, .torque = {}});
            travel += length(a.thrusters[0].gimbal - before);
            before = a.thrusters[0].gimbal;
        }
        CHECK(travel < 1.01 * pi);
    }
}

TEST_CASE("gimbal: with nothing to do the nozzles stay where they are") {
    Bench bench{.ship = nacelles(1, 60_deg, true)};
    const Allocation busy = bench.ask_for({.force = {3000, 2000, 6000}, .torque = {}}, 20);
    const Allocation idle = bench.ask_for({}, 50);
    CHECK(idle.status == Status::Ok);
    for (std::size_t i = 0; i < 4; ++i) {
        CHECK(idle.thrusters[i].thrust <= 0);
        CHECK(idle.thrusters[i].gimbal == busy.thrusters[i].gimbal);
    }
}

TEST_CASE("gimbal: thrusters that all point the same way still answer a sideways request") {
    // With every nozzle straight up, no change in thrust makes a sideways force, and neither do
    // small angles at zero thrust. That must not leave them stuck.
    for (const double lift : {0.0, 6000.0}) {
        CAPTURE(lift);
        Bench bench{.ship = nacelles(1, 90_deg)};
        bench.ask_for({.force = {0, 0, lift}, .torque = {}}, 5);
        const Wrench wanted{.force = {3000, 0, lift}, .torque = {}};
        const double angle = lift > 0 ? std::atan2(3000, lift) : pi / 2;
        const int needed = static_cast<int>(std::ceil(angle / 0.02));
        const Allocation first = bench.ask(wanted);
        for (const ThrusterOutput& o : first.thrusters) CHECK(o.gimbal.y > 0.0199);
        const Allocation a = bench.ask_for(wanted, needed);
        CHECK(a.status == Status::Ok);
    }
}

TEST_CASE("gimbal: an engine that is off gets turned to where it will be useful") {
    Ship ship = body_only();
    ship.thrusters.push_back({.position = {0, 0, -2},
                              .direction = {0, 0, 1},
                              .max_thrust = 10'000,
                              .gimbal = Gimbal::hinge({0, 1, 0}, -90_deg, 90_deg, 1)});
    ship.thrusters.push_back({.position = {0, 0, 2}, .direction = {1, 0, 0}, .max_thrust = 9000});
    Bench bench{.ship = ship};
    const Wrench wanted{.force = {5000, 0, 0}, .torque = {}};
    double before = 0;
    for (int i = 0; i < 60; ++i) {
        const Allocation a = bench.ask(wanted);
        CHECK(a.thrusters[0].gimbal.y > before);
        before = a.thrusters[0].gimbal.y;
        // On the way it must not blast in a direction nobody asked for.
        CHECK(a.achieved.force.z < 0.6 * 10'000);
        CHECK(length(a.achieved.torque) < 1e-6 * 20'000);  // torque comes first
    }
    CHECK(bench.ask_for(wanted, 30).status == Status::Ok);
}

TEST_CASE("gimbal: following a request that runs along the edge of the cone") {
    const double half = 10_deg;
    Ship ship = body_only();
    ship.thrusters.push_back({.position = {},
                              .direction = {0, 0, 1},
                              .max_thrust = 10'000,
                              .gimbal = Gimbal::cone(half, 1)});
    ship.settings.priority = Priority::ForceFirst;
    Bench bench{.ship = ship};
    for (int i = 0; i < 700; ++i) {
        const double angle = 0.01 * i;  // the nozzle has to move at 0.09 rad/s
        const Vec3 way = normalized({std::cos(angle), std::sin(angle), 2});  // 27 degrees off
        const Allocation a = bench.ask({.force = way * 5000, .torque = {}}, 0.02);
        if (i < 30) continue;
        const Vec3 best = normalized(
            {std::cos(angle) * std::sin(half), std::sin(angle) * std::sin(half), std::cos(half)});
        CHECK(angle_between(a.thrusters[0].direction, best) < 0.002);
        CHECK(a.status == Status::Underactuated);
        CHECK(std::abs(a.thrusters[0].thrust - 5000 * dot(way, best)) < 10);
    }
}

TEST_CASE("gimbal: it does not matter how long the ticks are") {
    const Wrench wanted{.force = {3000, 0, 5000}, .torque = {}};
    Bench steady{.ship = nacelles(0.5)}, uneven{.ship = nacelles(0.5)};
    Random random(7);
    double time = 0, last = 0;
    while (time < 0.9) {
        const double dt = random.power_of_ten(-3.5, -1);
        time += dt;
        uneven.ask(wanted, dt);
        CHECK(uneven.memory.gimbal[0].y >= last);
        last = uneven.memory.gimbal[0].y;
    }
    steady.ask_for(wanted, 100, time / 100);
    CHECK(std::abs(steady.memory.gimbal[0].y - uneven.memory.gimbal[0].y) < 1e-6);
}

TEST_CASE("gimbal: the neighbours swing round to cover for an engine that is out") {
    Bench bench{.ship = nacelles(1, 45_deg, true)};
    const Wrench wanted{.force = {0, 0, 6000}, .torque = {}};
    CHECK(bench.ask_for(wanted, 10).status == Status::Ok);
    bench.ship.thrusters[0].availability = Availability::Disabled;
    double worst = 0;
    for (int i = 0; i < 100; ++i) {
        const Allocation a = bench.ask(wanted);
        CHECK(a.thrusters[0].thrust <= 0);
        worst = std::max(worst, length(a.achieved.torque));
    }
    // Two opposite corners balance on their own, the torque never shows.
    CHECK(worst < 1e-6 * 6000);
    CHECK(bench.ask(wanted).status == Status::Ok);

    // Losing the other diagonal's corner too leaves two on one side. They can still hold the
    // torque, by leaning towards the centre of mass, and give up force for it.
    bench.ship.thrusters[1].availability = Availability::Disabled;
    const Allocation left = bench.ask_for(wanted, 100);
    CHECK(left.status != Status::Ok);
    CHECK(length(left.achieved.torque) < 1e-6 * 6000 * 3);
}

TEST_CASE("gimbal: pitch, yaw and roll together on a ring of engines at their limits") {
    Ship ship = body_only();
    ship.body.inertia = Mat3::diagonal(20'000, 20'000, 4000);
    for (int i = 0; i < 4; ++i) {
        const double angle = pi / 4 + i * pi / 2;
        ship.thrusters.push_back({.position = {2 * std::cos(angle), 2 * std::sin(angle), -5},
                                  .direction = {0, 0, 1},
                                  .max_thrust = 25'000,
                                  .gimbal = Gimbal::cone(6_deg, 1)});
    }
    const double sideways = 100'000 * std::sin(6_deg);
    const Vec3 most{sideways * 5, sideways * 5, sideways * 2};  // about each axis on its own
    for (const Priority priority : {Priority::TorqueFirst, Priority::Balanced}) {
        CAPTURE(static_cast<int>(priority));
        ship.settings.priority = priority;
        // All three at once at half of that is more than there is.
        Bench bench{.ship = ship};
        const Wrench wanted{.force = {0, 0, 80'000}, .torque = most * 0.75};
        const Allocation a = bench.ask_for(wanted, 60);
        CHECK(a.status != Status::Ok);
        CHECK(a.torque_fraction > 0.6);
        CHECK(a.torque_fraction < 1);
        // What is left points the right way: no axis is sacrificed for another.
        CHECK(angle_between(a.achieved.torque, wanted.torque) < 0.35);

        const Allocation easy = bench.ask_for({wanted.force, most * 0.3}, 60);
        CHECK(easy.status == Status::Ok);
    }
}

TEST_CASE("gimbal: an engine that cannot be shut down is turned aside") {
    Ship ship = nacelles(1, 60_deg, true);
    ship.thrusters[0].availability = Availability::StuckOn;
    Bench bench{.ship = ship};
    const Wrench wanted{.force = {4000, 0, 9000}, .torque = {}};
    const Allocation a = bench.ask_for(wanted, 100);
    CHECK(a.thrusters[0].throttle >= 1);
    CHECK(a.status == Status::Ok);
}

TEST_CASE("gimbal: garbage in memory is survivable") {
    const double nan = std::nan("");
    for (const Vec3 bad : {Vec3{nan, 0, 0}, Vec3{infinity, 0, 0}, Vec3{5, 5, 5}, Vec3{0, 0, 1}}) {
        for (const bool cones : {false, true}) {
            Bench bench{.ship = nacelles(1, 60_deg, cones)};
            bench.memory.thruster_count = 4;
            bench.memory.gimbal.fill(bad);
            // The rate cannot be checked on the first tick.
            const Wrench wanted{.force = {0, 0, 5000}, .torque = {}};
            const Allocation a = allocate(bench.ship, wanted, bench.memory, 0.02);
            CHECK(is_finite(a.achieved));
            bench.memory = a.memory;
            bench.last = as_step(wanted, a);
            bench.last_ship = bench.ship;
            bench.started = true;
            CHECK(bench.ask_for(wanted, 100).status == Status::Ok);
        }
    }
}

TEST_CASE("gimbal: the nozzle turns no faster than it can while a slow engine shuts down") {
    // Bench checks that at every tick.
    for (const bool hinge : {false, true}) {
        Ship ship = make_tug();
        ship.thrusters[0].max_throttle_rate = 0.5;
        ship.thrusters[0].gimbal = hinge ? Gimbal::hinge({1, 0, 0}, -5_deg, 25_deg, 10_deg)
                                         : Gimbal::cone(8_deg, 10_deg);
        for (int ticks = 1; ticks < 120; ticks += 3) {
            for (const double torque : {2e5, -1e5}) {
                Bench bench{.ship = ship};
                bench.ask_for({.force = {0, 0, 4e5}, .torque = {torque, 0, 0}}, ticks, 1.0 / 60);
                bench.ask_for({}, ticks + 5, 1.0 / 60);
            }
        }
    }
}
