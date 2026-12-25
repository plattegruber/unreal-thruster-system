// Things that must hold for every ship and every request, checked on thousands of random
// ones of every size.
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <vector>

#include "../examples/example_ship.h"
#include "control_ships.h"
#include "random_ships.h"

using namespace test;

static const double dt = 1.0 / 60.0;

static const Priority priorities[] = {Priority::TorqueFirst, Priority::ForceFirst,
                                      Priority::Balanced};

static double largest_difference(const Allocation& a, const Allocation& b, const Ship& ship) {
    double worst = 0;
    for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
        worst = std::fmax(worst, std::abs(a.thrusters[i].thrust - b.thrusters[i].thrust) /
                                     ship.thrusters[i].max_thrust);
    }
    return worst;
}

// Reports only what fails, which keeps thousands of checks fast.
#define EXPECT(condition) \
    do {                  \
        if (!(condition)) FAIL_CHECK(#condition); \
    } while (false)

static void check_consistent(const Ship& ship, const Wrench& request, const Allocation& a) {
    EXPECT(a.thrusters.size() == ship.thrusters.size());
    std::vector<double> thrust;
    for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
        const ThrusterOutput& o = a.thrusters[i];
        EXPECT(o.thrust >= 0);
        EXPECT(o.thrust <= ship.thrusters[i].max_thrust);
        EXPECT(length(o.force) <= ship.thrusters[i].max_thrust * (1 + 1e-15));
        EXPECT(o.throttle >= 0 && o.throttle <= 1);
        thrust.push_back(o.thrust);
    }
    EXPECT(relative_distance(ship, wrench_of(ship, thrust), a.achieved) < 1e-13);
    EXPECT(a.force_fraction >= 0 && a.force_fraction <= 1);
    EXPECT(a.torque_fraction >= 0 && a.torque_fraction <= 1);
    const double miss = relative_distance(ship, request, a.achieved);
    if (a.status == Status::Ok) {
        EXPECT(miss < 1.1e-6 * (1 + relative_distance(ship, request, {})));
        EXPECT(a.force_fraction == 1);
        EXPECT(a.torque_fraction == 1);
    }
    EXPECT(a.status != Status::IterationLimit);
    EXPECT(a.status != Status::InvalidInput);
}

TEST_CASE("property: attainable requests are met exactly, on every kind of ship") {
    // Thrusters on one ship may differ in size by up to a factor of a million.
    for (int i = 0; i < 6000; ++i) {
        INFO("ship " << i);
        Random random(1'000'000u + static_cast<unsigned>(i));
        Ship ship = any_ship(random, 2.0 * random.below(4));
        ship.settings.priority = priorities[random.below(3)];
        const double scale = random.below(2) == 0 ? 1 : random.power_of_ten(-6, 0);
        const Wrench request = attainable_wrench(random, ship, scale);

        const Allocation a = allocate(ship, request, {}, dt);
        check_consistent(ship, request, a);
        EXPECT(a.status == Status::Ok);
        EXPECT(relative_distance(ship, request, a.achieved) < 1e-9 * scale);
    }
}

TEST_CASE("property: impossible requests still give a sound answer") {
    int saturated = 0, underactuated = 0;
    for (int i = 0; i < 4000; ++i) {
        INFO("ship " << i);
        Random random(2'000'000u + static_cast<unsigned>(i));
        Ship ship = any_ship(random, 2.0 * random.below(3));
        ship.settings.priority = priorities[random.below(3)];
        const Wrench request = any_wrench(random, ship, random.power_of_ten(-3, 3));
        const Allocation a = allocate(ship, request, {}, dt);
        check_consistent(ship, request, a);
        saturated += a.status == Status::Saturated;
        underactuated += a.status == Status::Underactuated;
    }
    CHECK(saturated > 500);
    CHECK(underactuated > 500);
}

// How much closer to the request could any other thrusts get, at most? Adds up what each
// thruster could still gain along the missing part by itself. The set of attainable wrenches
// is convex, so nothing can beat that sum, and at the closest point it is zero. As a share
// of the ship's total thrust.
static double possible_gain(const Ship& ship, const Allocation& a, Vec3 missing,
                            Vec3 (*effect)(const Thruster&, Vec3 center), double unit) {
    const Vec3 towards = normalized(missing);
    double sum = 0;
    for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
        const Thruster& t = ship.thrusters[i];
        const double gain = dot(effect(t, ship.body.center_of_mass), towards) / unit;
        sum += gain > 0 ? gain * (t.max_thrust - a.thrusters[i].thrust)
                        : -gain * a.thrusters[i].thrust;
    }
    return sum / total_cap(ship);
}
static Vec3 force_effect(const Thruster& t, Vec3) { return normalized(t.direction); }
static Vec3 torque_effect(const Thruster& t, Vec3 center) {
    return cross(t.position - center, normalized(t.direction));
}

TEST_CASE("property: the important half of the request comes as close as physics allows") {
    int missed = 0;
    for (int i = 0; i < 4000; ++i) {
        INFO("ship " << i);
        Random random(3'000'000u + static_cast<unsigned>(i));
        Ship ship = any_ship(random);
        const Wrench request = any_wrench(random, ship, random.power_of_ten(-2, 2));

        ship.settings.priority = Priority::TorqueFirst;
        const Allocation turn = allocate(ship, request, {}, dt);
        const Vec3 torque_left = request.torque - turn.achieved.torque;
        if (length(torque_left) > 1e-6 * total_cap(ship) * size_of(ship)) {
            ++missed;
            EXPECT(possible_gain(ship, turn, torque_left, torque_effect, size_of(ship)) < 5e-6);
        }

        ship.settings.priority = Priority::ForceFirst;
        const Allocation push = allocate(ship, request, {}, dt);
        const Vec3 force_left = request.force - push.achieved.force;
        if (length(force_left) > 1e-6 * total_cap(ship)) {
            ++missed;
            EXPECT(possible_gain(ship, push, force_left, force_effect, 1) < 5e-6);
        }
        // Each priority does at least as well as the other at what it cares about.
        const double slack = 1e-7 * total_cap(ship);
        EXPECT(length(force_left) <= length(request.force - turn.achieved.force) + slack);
        EXPECT(length(torque_left) <=
               length(request.torque - push.achieved.torque) + slack * size_of(ship));
    }
    CHECK(missed > 1000);
}

TEST_CASE("property: getting the important half exactly does not cost more of the other") {
    int compared = 0;
    for (int i = 0; i < 2500; ++i) {
        INFO("ship " << i);
        Random random(13'000'000u + static_cast<unsigned>(i));
        Ship ship = any_ship(random, 6);
        // Known to be possible, so the best answer is at least as close.
        const Wrench known = attainable_wrench(random, ship);
        const double room = 1e-6 * total_cap(ship);

        ship.settings.priority = Priority::TorqueFirst;
        Wrench request = known;
        request.force = known.force + random.vector(0.1, 3) * total_cap(ship);
        const Allocation turn = allocate(ship, request, {}, dt);
        EXPECT(length(turn.achieved.torque - known.torque) < 1.1 * room * size_of(ship));
        EXPECT(length(turn.achieved.force - request.force) <=
               length(known.force - request.force) + room);

        ship.settings.priority = Priority::ForceFirst;
        request = known;
        request.torque = known.torque + random.vector(0.1, 3) * (total_cap(ship) * size_of(ship));
        const Allocation push = allocate(ship, request, {}, dt);
        EXPECT(length(push.achieved.force - known.force) < 1.1 * room);
        EXPECT(length(push.achieved.torque - request.torque) <=
               length(known.torque - request.torque) + room * size_of(ship));
        compared += turn.status != Status::Ok;
    }
    CHECK(compared > 2000);
}

TEST_CASE("property: torque first holds beside an engine thousands of times stronger than the jets") {
    // Directions as a game engine stores them, so an engine pushes a little sideways too, about as
    // much as rounding error looks like in the solver.
    const auto stored = [](double v) { return static_cast<double>(static_cast<float>(v)); };
    int too_much = 0;
    for (int i = 0; i < 6000; ++i) {
        INFO("ship " << i);
        Random random(31'000'000u + static_cast<unsigned>(i));
        Ship ship{.body = {.mass = 1, .inertia = Mat3::diagonal(1, 1, 1)},
                  .settings = {.priority = Priority::TorqueFirst}};
        const double engine = random.power_of_ten(3, 9), size = random.power_of_ten(0.7, 5);
        const double width = size * random.between(0.1, 0.4);
        const Quat angle = random.orientation();
        const auto add = [&](Vec3 position, Vec3 way, double thrust) {
            const Vec3 world = rotate(angle, way);
            const Vec3 rounded{stored(world.x), stored(world.y), stored(world.z)};
            ship.thrusters.push_back({.position = position,
                                      .direction = normalized(rotate(conjugate(angle), rounded)),
                                      .max_thrust = thrust});
        };
        add({0, 0, -size / 2}, {0, 0, 1}, engine);
        const double jet = engine * random.power_of_ten(-4, -3);
        for (const double end : {-size / 2, size / 2}) {
            for (const double side : {-width / 2, width / 2}) {
                for (const double way : {-1.0, 1.0}) {
                    add({side, 0, end}, {way, 0, 0}, jet);
                    add({0, side, end}, {0, way, 0}, jet);
                    add({side, 0, end}, {0, way, 0}, jet);
                }
            }
        }
        const double brakes = engine * random.between(0.05, 0.5);
        for (const double side : {-width / 2, width / 2}) add({0, side, size / 2}, {0, 0, -1}, brakes);
        ship.body.center_of_mass = {width * random.between(-0.1, 0.1), 0,
                                    size * random.between(-0.3, 0.3)};

        const Vec3 turn = random.direction();
        const double most = authority(ship, {.force = {}, .torque = turn}).scale;
        const Wrench request{
            .force = Vec3{random.between(-0.3, 0.3), random.between(-0.3, 0.3),
                          random.below(2) ? 1.0 : -1.0} *
                     (engine * random.between(0, 3)),
            .torque = turn * (most * random.between(0, 1))};
        const Allocation a = allocate(ship, request, {}, dt);
        too_much += a.status == Status::Saturated;
        EXPECT(length(a.achieved.torque - request.torque) <= 1e-3 * most);
    }
    CHECK(too_much > 3000);
}

TEST_CASE("property: balanced keeps the proportions when the request points somewhere possible") {
    int scaled = 0;
    for (int i = 0; i < 3000; ++i) {
        INFO("ship " << i);
        Random random(4'000'000u + static_cast<unsigned>(i));
        Ship ship = any_ship(random);
        ship.settings.priority = Priority::Balanced;
        const double excess = random.between(1, 20);
        Wrench request = attainable_wrench(random, ship);
        request = {.force = request.force * excess, .torque = request.torque * excess};
        const Allocation a = allocate(ship, request, {}, dt);
        check_consistent(ship, request, a);
        if (a.status == Status::Ok) continue;
        ++scaled;
        const double share = a.force_fraction;
        const Wrench expected{.force = request.force * share, .torque = request.torque * share};
        EXPECT(relative_distance(ship, expected, a.achieved) < 1e-7);
        EXPECT(share * excess > 1 - 1e-7);
        // The scale is the largest there is.
        const double possible = authority(ship, request).scale;
        EXPECT(std::abs(possible - share) < 1e-7 * possible);
    }
    CHECK(scaled > 1500);
}

TEST_CASE("property: a warm start changes the work, not the answer") {
    long cold_steps = 0, warm_steps = 0;
    for (int i = 0; i < 200; ++i) {
        INFO("ship " << i);
        Random random(5'000'000u + static_cast<unsigned>(i));
        Ship ship = any_ship(random);
        ship.settings.priority = priorities[random.below(3)];
        const Wrench from = attainable_wrench(random, ship);
        const Wrench to = any_wrench(random, ship, 0.3);
        Memory memory;
        for (int k = 0; k <= 60; ++k) {
            const double s = 0.002 * k;  // slow, like a controller at 60 ticks a second
            const Wrench request{.force = from.force * (1 - s) + to.force * s,
                                 .torque = from.torque * (1 - s) + to.torque * s};
            const Allocation cold = allocate(ship, request, {}, dt);
            const Allocation warm = allocate(ship, request, memory, dt);
            EXPECT(largest_difference(cold, warm, ship) < 1e-5);
            EXPECT(relative_distance(ship, cold.achieved, warm.achieved) < 1e-8);
            EXPECT(cold.status == warm.status);
            memory = warm.memory;
            if (cold.status == Status::Ok) {
                cold_steps += cold.solver_iterations;
                warm_steps += warm.solver_iterations;
            }
        }
    }
    CHECK(warm_steps < cold_steps);
}

TEST_CASE("property: repeating a request costs almost nothing") {
    std::vector<int> steps;
    for (int i = 0; i < 1000; ++i) {
        Random random(6'000'000u + static_cast<unsigned>(i));
        const Ship ship = any_ship(random);
        const Wrench request = attainable_wrench(random, ship, 0.5);
        const Allocation first = allocate(ship, request, {}, dt);
        const Allocation again = allocate(ship, request, first.memory, dt);
        EXPECT(largest_difference(first, again, ship) < 1e-7);
        steps.push_back(again.solver_iterations);
    }
    std::sort(steps.begin(), steps.end());
    CHECK(steps[steps.size() / 2] <= 3);
    CHECK(steps[steps.size() * 99 / 100] <= 20);
}

TEST_CASE("property: small changes in the request make small changes in the thrusts") {
    // Exactly on the edge of what is possible, the important half of a request can be so
    // sensitive that a hundred-millionth of it trades against a visible part of the other
    // half. The solver's own tolerance then shows as a jump. This search homes in on such
    // spots, so it finds them, but on few ships and never with Priority::Balanced.
    int jumps = 0;
    for (int i = 0; i < 500; ++i) {
        INFO("ship " << i);
        Random random(7'000'000u + static_cast<unsigned>(i));
        Ship ship = any_ship(random);
        ship.settings.priority = priorities[random.below(3)];
        // From nothing, through the edge of what is possible, to far outside.
        const Wrench far = random.below(2) == 0 ? any_wrench(random, ship, 1)
                                                : attainable_wrench(random, ship, 3);
        const auto at = [&](double s) {
            return allocate(ship, {.force = far.force * s, .torque = far.torque * s}, {}, dt);
        };
        // Halve the interval around the biggest jump. A real jump would stay; a steep but
        // continuous stretch keeps shrinking.
        double low = 0, high = 1;
        double jump = 1;
        for (int k = 0; k < 24 && jump > 1e-4; ++k) {
            double biggest = -1, best = low;
            const double width = (high - low) / 4;
            Allocation before = at(low);
            for (int part = 0; part < 4; ++part) {
                const Allocation after = at(low + width * (part + 1));
                const double difference = largest_difference(before, after, ship);
                if (difference > biggest) {
                    biggest = difference;
                    best = low + width * part;
                }
                before = after;
            }
            low = best;
            high = best + width;
            jump = biggest;
        }
        if (jump >= 1e-4) {
            ++jumps;
            EXPECT(ship.settings.priority != Priority::Balanced);
        }
    }
    CHECK(jumps <= 5);  // of 500
}

TEST_CASE("property: the order of the thrusters does not matter") {
    for (int i = 0; i < 1000; ++i) {
        INFO("ship " << i);
        Random random(8'000'000u + static_cast<unsigned>(i));
        Ship ship = any_ship(random);
        ship.settings.priority = priorities[random.below(3)];
        ship.settings.objective = random.below(2) == 0 ? Objective::Smooth : Objective::MinimumFuel;
        const Wrench request = random.below(2) == 0 ? attainable_wrench(random, ship, 0.9)
                                                    : any_wrench(random, ship, 0.5);
        std::vector<std::size_t> order(ship.thrusters.size());
        for (std::size_t k = 0; k < order.size(); ++k) order[k] = k;
        for (std::size_t k = order.size(); k > 1; --k) {
            std::swap(order[k - 1], order[static_cast<std::size_t>(random.below(static_cast<int>(k)))]);
        }
        Ship shuffled = ship;
        for (std::size_t k = 0; k < order.size(); ++k) {
            shuffled.thrusters[k] = ship.thrusters[order[k]];
        }
        const Allocation a = allocate(ship, request, {}, dt);
        const Allocation b = allocate(shuffled, request, {}, dt);
        double worst = 0;
        for (std::size_t k = 0; k < order.size(); ++k) {
            worst = std::fmax(worst, std::abs(a.thrusters[order[k]].thrust - b.thrusters[k].thrust) /
                                         shuffled.thrusters[k].max_thrust);
        }
        EXPECT(worst < 1e-5);
    }
}

TEST_CASE("property: every size of ship behaves the same") {
    for (int i = 0; i < 500; ++i) {
        INFO("ship " << i);
        Random random(9'000'000u + static_cast<unsigned>(i));
        ShipOptions options{.thrusters = 8 + random.below(24),
                            .style = static_cast<Style>(random.below(style_count))};
        const Ship small = random_ship(random, options);
        const Wrench request = random.below(2) == 0 ? attainable_wrench(random, small)
                                                    : any_wrench(random, small, 0.5);
        const Allocation a = allocate(small, request, {}, dt);

        const double force = random.power_of_ten(-3, 10), size = random.power_of_ten(-1, 4);
        Ship big = small;
        big.body.mass *= force;
        big.body.center_of_mass = small.body.center_of_mass * size;
        for (double& entry : big.body.inertia.m) entry *= force * size * size;
        for (Thruster& t : big.thrusters) {
            t.position = t.position * size;
            t.max_thrust *= force;
        }
        const Allocation b = allocate(
            big, {.force = request.force * force, .torque = request.torque * (force * size)}, {}, dt);
        EXPECT(a.status == b.status);
        for (std::size_t k = 0; k < small.thrusters.size(); ++k) {
            EXPECT(std::abs(a.thrusters[k].throttle - b.thrusters[k].throttle) < 1e-6);
        }
    }
}

TEST_CASE("property: turning the ship and the request together changes nothing") {
    for (int i = 0; i < 500; ++i) {
        INFO("ship " << i);
        Random random(10'000'000u + static_cast<unsigned>(i));
        Ship ship = any_ship(random);
        ship.settings.priority = priorities[random.below(3)];
        const Wrench request = random.below(2) == 0 ? attainable_wrench(random, ship)
                                                    : any_wrench(random, ship, 0.5);
        const Quat q = random.orientation();
        Ship turned = ship;
        turned.body.center_of_mass = rotate(q, ship.body.center_of_mass);
        for (Thruster& t : turned.thrusters) {
            t.position = rotate(q, t.position);
            t.direction = rotate(q, t.direction);
        }
        const Allocation a = allocate(ship, request, {}, dt);
        const Allocation b = allocate(
            turned, {.force = rotate(q, request.force), .torque = rotate(q, request.torque)}, {}, dt);
        // Rounding differs between the two, and close to the limit the split between thrusters
        // is more sensitive to that than the total is.
        EXPECT(largest_difference(a, b, ship) < 1e-4);
        const Wrench expected{.force = rotate(q, a.achieved.force),
                              .torque = rotate(q, a.achieved.torque)};
        EXPECT(relative_distance(ship, expected, b.achieved) < 1e-9);
    }
}

TEST_CASE("property: minimum fuel makes the same wrench with no more thrust") {
    int cheaper = 0;
    for (int i = 0; i < 3000; ++i) {
        INFO("ship " << i);
        Random random(11'000'000u + static_cast<unsigned>(i));
        Ship ship = any_ship(random, 2.0 * random.below(3));
        ship.settings.priority = priorities[random.below(3)];
        const Wrench request = random.below(3) > 0 ? attainable_wrench(random, ship, 0.5)
                                                   : any_wrench(random, ship, 0.5);
        const Allocation smooth = allocate(ship, request, {}, dt);
        ship.settings.objective = Objective::MinimumFuel;
        const Allocation lean = allocate(ship, request, {}, dt);
        check_consistent(ship, request, lean);
        EXPECT(lean.status == smooth.status);
        EXPECT(relative_distance(ship, smooth.achieved, lean.achieved) < 1e-9);
        EXPECT(total_thrust(lean) <= total_thrust(smooth) * (1 + 1e-12));
        cheaper += total_thrust(lean) < 0.99 * total_thrust(smooth);
    }
    CHECK(cheaper > 500);
}

TEST_CASE("property: minimum thrust, throttle rates and failures are always respected") {
    int ok = 0, total = 0;
    for (int i = 0; i < 300; ++i) {
        INFO("ship " << i);
        Random random(12'000'000u + static_cast<unsigned>(i));
        Ship ship = any_ship(random);
        ship.settings.priority = priorities[random.below(3)];
        for (Thruster& t : ship.thrusters) {
            if (random.below(2) == 0) t.min_thrust = random.between(0, 0.6) * t.max_thrust;
            if (random.below(3) == 0) t.max_throttle_rate = random.power_of_ten(-1, 2);
            const int fate = random.below(20);
            if (fate == 0) t.availability = Availability::Disabled;
            if (fate == 1) t.availability = Availability::StuckOn;
        }
        Memory memory;
        for (int k = 0; k < 10; ++k) {
            const Wrench request = attainable_wrench(random, ship, 0.6);
            const Allocation a = allocate(ship, request, memory, dt);
            check_consistent(ship, request, a);
            ++total;
            ok += a.status == Status::Ok;
            for (std::size_t j = 0; j < ship.thrusters.size(); ++j) {
                const Thruster& t = ship.thrusters[j];
                const double now = a.thrusters[j].thrust, last = memory.thrust[j];
                if (t.availability == Availability::Disabled) {
                    EXPECT(now == 0);
                } else if (t.availability == Availability::StuckOn) {
                    EXPECT(now == t.max_thrust);
                } else {
                    EXPECT(now == 0 || now >= t.min_thrust);
                    const double change = t.max_throttle_rate * dt * t.max_thrust * (1 + 1e-9);
                    // Lighting up and shutting down may jump past the forbidden gap.
                    EXPECT(now <= std::fmax(last + change, t.min_thrust));
                    EXPECT(now >= last - change || last - change <= t.min_thrust);
                }
            }
            memory = a.memory;
        }
    }
    CHECK(ok > 0);
    CHECK(ok < total);
}

TEST_CASE("property: thrusters with a minimum do not flicker while the request drifts") {
    // Counts how often thrusters light up or go out along a slow, smooth drift. Some must,
    // as the request changes; lighting up and going out by turns would give hundreds.
    int most = 0;
    for (int i = 0; i < 40; ++i) {
        Random random(13'000'000u + static_cast<unsigned>(i));
        ShipOptions options{.thrusters = 16, .style = i % 2 == 0 ? Style::Mirrored : Style::Scattered};
        Ship ship = random_ship(random, options);
        for (Thruster& t : ship.thrusters) t.min_thrust = 0.3 * t.max_thrust;
        const Wrench from = attainable_wrench(random, ship, 0.6);
        Memory memory;
        std::vector<int> switches(16, 0);
        for (int k = 0; k < 150; ++k) {
            // One per cent of drift, with a ripple of a millionth on top.
            const double s = 1 + 0.01 * k / 150 + 1e-6 * (k % 2);
            const Allocation a = allocate(
                ship, {.force = from.force * s, .torque = from.torque * s}, memory, dt);
            for (std::size_t j = 0; j < 16 && k > 0; ++j) {
                switches[j] += (a.thrusters[j].thrust > 0) != (memory.thrust[j] > 0);
            }
            memory = a.memory;
        }
        most = std::max(most, *std::max_element(switches.begin(), switches.end()));
    }
    CHECK(most <= 6);
}

TEST_CASE("property: directions in single precision cost neither accuracy nor propellant") {
    int wasteful = 0;
    for (int i = 0; i < 8000; ++i) {
        INFO("ship " << i);
        Random random(14'000'000u + static_cast<unsigned>(i));
        Ship ship = random_ship(random, {.thrusters = 5 + random.below(30),
                                         .style = static_cast<Style>(random.below(5)),
                                         .force = 1e6,
                                         .size = 1000});
        ship.settings.priority = priorities[random.below(3)];
        Ship crooked = through_single_precision(ship, random.orientation());
        const Wrench request = attainable_wrench(random, ship, random.power_of_ten(-4, -0.05));
        EXPECT(relative_distance(ship, allocate(crooked, request, {}, dt).achieved, request) <
               1e-5 * relative_distance(ship, request, {}));

        ship.settings.objective = crooked.settings.objective = Objective::MinimumFuel;
        const Allocation cheapest = allocate(ship, request, {}, dt);
        const Allocation a = allocate(crooked, request, {}, dt);
        EXPECT(relative_distance(ship, a.achieved, request) <
               1e-5 * relative_distance(ship, request, {}));
        wasteful += total_thrust(a) > 1.02 * total_thrust(cheapest);
    }
    // Some requests on the very edge leave next to no choice.
    CHECK(wasteful <= 2);
}

TEST_CASE("property: too big a request gets as much from directions in single precision") {
    // Twenty-four jets on a long hull, so that many of them do the same.
    Ship ship{.body = {.mass = 5e14, .inertia = Mat3::diagonal(2e21, 1.5e22, 1.5e22)}};
    for (int i = 0; i < 24; ++i) {
        const double x = i & 1 ? 1 : -1, y = i & 2 ? 1 : -1, z = i & 4 ? 1 : -1;
        const Vec3 ways[] = {{-x, 0, 0}, {0, -y, 0}, {0, 0, -z}};
        ship.thrusters.push_back({.position = {1e4 * x, 3e3 * y, 3e3 * z},
                                  .direction = ways[i / 8],
                                  .max_thrust = 2e10});
    }
    int too_big = 0;
    for (int i = 0; i < 2000; ++i) {
        INFO("request " << i);
        Random random(15'000'000u + static_cast<unsigned>(i));
        const Vec3 turn = random.direction();
        const Wrench request{
            .force = random.direction() * (1.6e11 * random.between(0.3, 1.2)),
            .torque = Vec3{turn.x * 4.8e14, turn.y * 1.04e15, turn.z * 1.04e15} *
                      random.between(0.3, 1.2)};
        const Allocation exact = allocate(ship, request, {}, dt);
        const Allocation a =
            allocate(through_single_precision(ship, random.orientation()), request, {}, dt);
        too_big += exact.status == Status::Saturated;
        EXPECT(length(a.achieved.force - exact.achieved.force) < 1e-3 * length(request.force));
        EXPECT(length(a.achieved.torque - exact.achieved.torque) < 1e-3 * length(request.torque));
    }
    CHECK(too_big > 1000);
}

TEST_CASE("property: thrusters with a minimum are not kept off by directions in single precision") {
    // Nothing on a tug pushes against the main engine except four small jets.
    Ship tug = make_tug();
    for (Thruster& t : tug.thrusters) t.min_thrust = (t.max_thrust > 1e4 ? 0.3 : 0.1) * t.max_thrust;
    for (const Priority priority : priorities) {
        tug.settings.priority = priority;
        int kept_off = 0;
        for (unsigned i = 0; i < 400; ++i) {
            Random random(16'000'000u + i);
            const Ship ship = through_single_precision(tug, random.orientation());
            std::vector<double> thrusts;
            for (const Thruster& t : ship.thrusters) {
                const double share = random.between(0, 1);
                thrusts.push_back(random.below(2) == 0
                                      ? 0
                                      : t.min_thrust +
                                            share * share * (t.max_thrust - t.min_thrust));
            }
            const Vec3 force = wrench_of(ship, thrusts).force;
            if (force == Vec3{}) continue;
            Allocation a;
            for (int tick = 0; tick < 10; ++tick) {
                a = allocate(ship, wrench_of(ship, thrusts), a.memory, dt);
            }
            kept_off += dot(a.achieved.force, force) < 0.05 * dot(force, force);
        }
        CAPTURE(static_cast<int>(priority));
        // Which thrusters to run at their minimum is a good guess, not a search.
        CHECK(kept_off <= 4);
    }
}

TEST_CASE("property: what is met is Ok, also a force alone or a torque alone") {
    // A 65 km hull with four engines on a ring, few jets towards its stern, and directions as
    // rotations in single precision leave them.
    const double length_z = 65e3, radius = 7e3, mass = 9e15;
    const double across = mass * (radius * radius / 4 + length_z * length_z / 12);
    Ship hull{.body = {.mass = mass,
                       .center_of_mass = {0, 0, -100},
                       .inertia = Mat3::diagonal(across, across, mass * radius * radius / 2)},
              .settings = {.objective = Objective::MinimumFuel}};
    for (const Vec3 out : {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{-1, 0, 0}, Vec3{0, -1, 0}}) {
        hull.thrusters.push_back({.position = out * (radius / 2) - Vec3{0, 0, length_z / 2},
                                  .direction = {0, 0, 1},
                                  .max_thrust = 8e12});
        const Vec3 along = cross(Vec3{0, 0, 1}, out);
        for (const double z : {-3e4, 0.0, 3e4}) {
            if (z < 1e4 && out.x == 0) continue;
            for (const Vec3 way : {-out, along, -along, Vec3{0, 0, 1}, Vec3{0, 0, -1}}) {
                hull.thrusters.push_back({.position = out * radius + Vec3{0, 0, z},
                                          .direction = way,
                                          .max_thrust = 4e11});
            }
        }
    }
    int not_ok = 0;
    for (unsigned i = 0; i < 1000; ++i) {
        Random random(17'000'000u + i);
        Ship ship = hull;
        for (Thruster& t : ship.thrusters) {
            t.direction = normalized(t.direction + random.direction() * 7e-8);
        }
        const Vec3 way = random.direction();
        const Wrench direction = i % 2 == 0 ? Wrench{.force = way, .torque = {}}
                                            : Wrench{.force = {}, .torque = way * length_z};
        const double size = authority(ship, direction).scale * random.between(0.01, 0.9);
        const Wrench request{.force = direction.force * size, .torque = direction.torque * size};
        const Allocation a = allocate(ship, request, {}, dt);
        EXPECT(relative_distance(ship, a.achieved, request) <
               2e-6 * relative_distance(ship, request, {}));
        not_ok += a.status != Status::Ok;
    }
    CHECK(not_ok == 0);
}

// From issue 1: a 12 m inspection disc with eight strong jets in its plane and sixteen leaning
// ones above and below, all with traces of rounding in their directions.
TEST_CASE("property: overloading a symmetric disc does not make the solver give up") {
    const auto disc = [](double strong) {
        Ship ship{.body = {.mass = 18400,
                           .center_of_mass = {0, 0, -0.06},
                           .inertia = Mat3::diagonal(225768, 225768, 441600)}};
        const auto add = [&](Vec3 position, Vec3 direction, double cap) {
            ship.thrusters.push_back(
                {.position = position, .direction = normalized(direction), .max_thrust = cap});
        };
        for (const double y : {1.0, -1.0}) {
            for (const double x : {-y, y}) {
                add({x * 0.5268794, y * 5.9718022, 0},
                    {-x * 0.087886406, -y * 0.9961305033, -3.81e-08}, strong);
            }
        }
        for (const double x : {1.0, -1.0}) {
            for (const double y : {x, -x}) {
                add({x * 5.9718022, y * 0.5268794, 0},
                    {-x * 0.9961304968, -y * 0.0878864799, -7.52e-08}, strong);
            }
        }
        for (const Vec3 corner : {Vec3{1, 1, 0}, Vec3{-1, 1, 0}, Vec3{-1, -1, 0}, Vec3{1, -1, 0}}) {
            for (const double z : {1.0, -1.0}) {
                for (const double side : {-1.0, 1.0}) {
                    const double wide = side < 0 ? 4.1457671 : 3.8897944;
                    const double high = side < 0 ? 3.8897944 : 4.1457671;
                    add({corner.x * wide, corner.y * high, z > 0 ? -0.681 : 0.611},
                        {corner.x * side * 0.2847792052, -corner.y * side * 0.2847792052,
                         z * 0.9153150324},
                        10400);
                }
            }
        }
        return ship;
    };

    const Ship reported = disc(35800);
    const double most = analyze(reported).force[2].positive;
    const Allocation a = allocate(reported, {.force = {0, 0, 1.35 * most}, .torque = {}}, {}, 1.0 / 24);
    CHECK(a.status == Status::Saturated);
    CHECK(std::abs(a.achieved.force.z - most) < 1e-6 * most);

    int gave_up = 0;
    for (unsigned i = 0; i < 300; ++i) {
        Random random(18'000'000u + i);
        Ship ship = disc(35800 * random.between(0.2, 3));
        const double noise = i % 3 == 0 ? 0 : i % 3 == 1 ? 1e-9 : 1e-7;
        for (Thruster& t : ship.thrusters) {
            t.direction = normalized(t.direction + random.direction() * noise);
        }
        const LayoutReport layout = analyze(ship);
        for (std::size_t axis = 0; axis < 3; ++axis) {
            for (const double sign : {1.0, -1.0}) {
                const double limit = std::abs(sign > 0 ? layout.force[axis].positive
                                                       : layout.force[axis].negative);
                const double size = sign * limit * random.between(1.01, 2.5);
                const Vec3 force{axis == 0 ? size : 0, axis == 1 ? size : 0, axis == 2 ? size : 0};
                const Allocation b = allocate(ship, {.force = force, .torque = {}}, {}, 1.0 / 24);
                gave_up += b.status == Status::IterationLimit;
                CHECK(length(b.achieved.torque) < 1e-6 * 35800 * 6);
                CHECK(dot(b.achieved.force, force) / std::abs(size) > limit * (1 - 2e-6));
            }
        }
    }
    CHECK(gave_up == 0);
}

TEST_CASE("property: a symmetric ship built at any angle gives all it has when asked for more") {
    // Its thrusters are then almost, but not quite, balanced in pairs.
    for (const Ship& ship :
         {make_tug(), stone_hull(), stone_hull(100e3, 10e3, 6 * 3600.0, 0.02)}) {
        const double full = authority(ship, {.force = {0, 0, 1}, .torque = {}}).scale;
        double worst = infinity;
        for (std::uint64_t seed = 0; seed < 2000; ++seed) {
            Random random(46'000'000 + seed);
            const Ship built = through_single_precision(ship, random.orientation());
            const Wrench too_much{.force = {0, 0, random.between(1.01, 3) * full}, .torque = {}};
            worst = std::min(worst, allocate(built, too_much, {}, 0.02).achieved.force.z / full);
        }
        CHECK(worst > 0.999);
    }
}

TEST_CASE("property: slow throttles get all the way to a request that stays the same") {
    for (const Priority priority :
         {Priority::TorqueFirst, Priority::Balanced, Priority::ForceFirst}) {
        int stuck = 0;
        for (std::uint64_t seed = 0; seed < 60; ++seed) {
            Random random(47'000'000 + seed);
            Ship ship = make_tug();
            ship.settings.priority = priority;
            slow_throttles(ship, 1);
            Memory memory;
            Wrench wanted;
            Allocation a;
            // One request after another, so that each starts from the thrusts of the last.
            for (int order = 0; order < 4; ++order) {
                Wrench way{.force = random.vector(0, 1), .torque = random.vector(0, 1) * 3};
                way.force.z = std::abs(way.force.z) * 300;
                const double part = 0.8 * authority(ship, way).scale;
                wanted = {.force = way.force * part, .torque = way.torque * part};
                for (int tick = 0; tick < 240; ++tick) {
                    a = allocate(ship, wanted, memory, 1.0 / 60);
                    memory = a.memory;
                }
                stuck += relative_distance(ship, a.achieved, wanted) > 1e-6;
            }
        }
        CHECK(stuck == 0);
    }
}
