// On/off thrusters, one request at a time: pulses that add up to what was asked for.
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>

#include "bench.h"
#include "control_ships.h"

using namespace test;

namespace {

Ship on_off(Ship ship) {
    for (Thruster& t : ship.thrusters) t.throttling = Throttling::OnOff;
    return ship;
}

Ship small_box() {
    return on_off(box_ship(1000, {1, 1, 1}, 100, Mat3::diagonal(700, 700, 700)));
}

Wrench operator+(const Wrench& a, const Wrench& b) {
    return {a.force + b.force, a.torque + b.torque};
}
Wrench operator*(const Wrench& a, double s) { return {a.force * s, a.torque * s}; }

int firing(const Allocation& a) {
    int count = 0;
    for (const ThrusterOutput& o : a.thrusters) count += o.thrust > 0 ? 1 : 0;
    return count;
}

}  // namespace

TEST_CASE("on/off: full thrust or nothing, and on average what was asked for") {
    for (int i = 0; i < 150; ++i) {
        INFO("ship " << i);
        Random random(51'000'000u + static_cast<unsigned>(i));
        Ship ship = on_off(any_ship(random));
        ship.settings.priority = static_cast<Priority>(random.below(3));
        const Wrench wanted = attainable_wrench(random, ship, random.power_of_ten(-1.5, 0));
        Bench bench{.ship = ship};
        Wrench sum{};
        const int ticks = 100;
        for (int tick = 0; tick < ticks; ++tick) {
            const Allocation a = bench.ask(wanted);
            CHECK(a.status == Status::Ok);  // on average
            for (std::size_t k = 0; k < ship.thrusters.size(); ++k) {
                CHECK((a.thrusters[k].throttle <= 0 || a.thrusters[k].throttle >= 1));
            }
            sum = sum + a.achieved;
        }
        // No thruster is ever off by more than a pulse, and between them they are off by a lot
        // less than that.
        const double off = relative_distance(ship, wanted, sum * (1.0 / ticks));
        CHECK(off < 0.5 / ticks);
    }
}

TEST_CASE("on/off: next to throttled thrusters the average is right as well") {
    int off_target = 0;
    for (int i = 0; i < 300; ++i) {
        INFO("ship " << i);
        Random random(52'000'000u + static_cast<unsigned>(i));
        Ship ship = any_ship(random);
        for (Thruster& t : ship.thrusters) {
            if (random.below(5) < 3) t.throttling = Throttling::OnOff;
        }
        ship.settings.priority = static_cast<Priority>(random.below(3));
        const Wrench wanted = attainable_wrench(random, ship, random.power_of_ten(-1.5, 0));
        Bench bench{.ship = ship};
        Wrench sum{};
        const int ticks = 300;
        for (int tick = 0; tick < ticks; ++tick) sum = sum + bench.ask(wanted).achieved;
        const double off = relative_distance(ship, wanted, sum * (1.0 / ticks));
        if (off > 0.5 / ticks) ++off_target;
        CHECK(off < 2.0 / ticks);
    }
    CHECK(off_target <= 6);
}

TEST_CASE("on/off: rare pulses for a weak request") {
    const Ship ship = small_box();
    Bench bench{.ship = ship};
    // Four jets push along x with 400 N. 1% of that takes a pulse of all four every 100 ticks.
    int pulses = 0;
    double most_torque = 0;
    for (int tick = 0; tick < 1000; ++tick) {
        const Allocation a = bench.ask({.force = {4, 0, 0}, .torque = {}});
        pulses += firing(a);
        most_torque = std::max(most_torque, length(a.achieved.torque));
        CHECK(a.force_fraction >= 1);
    }
    CHECK(std::abs(pulses - 40) <= 4);
    // Jets that would turn the ship on their own fire together.
    CHECK(most_torque < 1e-9);
}

TEST_CASE("on/off: a debt is dropped once nobody asks for it") {
    const Ship ship = small_box();
    Bench bench{.ship = ship};
    bench.ask_for({.force = {30, 0, 0}, .torque = {}}, 7);
    const Allocation idle = bench.ask({});
    CHECK(firing(idle) == 0);
    for (const double owed : idle.memory.pulse_remainder) CHECK(std::abs(owed) <= 0);
}

TEST_CASE("on/off: a request beyond the limits leaves nothing behind") {
    const Ship ship = small_box();
    Bench bench{.ship = ship};
    const Allocation full = bench.ask_for({.force = {5000, 0, 0}, .torque = {}}, 500);
    CHECK(full.status == Status::Saturated);
    CHECK(std::abs(full.achieved.force.x - 400) < 1e-9);
    CHECK(std::abs(full.force_fraction - 0.08) < 1e-9);
    CHECK(firing(bench.ask({})) == 0);

    bench.ask_for({.force = {5000, 0, 0}, .torque = {}}, 500);
    // The other way straight away, without paying anything back first.
    const Allocation back = bench.ask({.force = {-400, 0, 0}, .torque = {}});
    CHECK(std::abs(back.achieved.force.x + 400) < 1e-9);
}

TEST_CASE("on/off: the report tells pulses from averages") {
    Bench bench{.ship = small_box()};
    const Wrench wanted{.force = {100, 0, 0}, .torque = {}};
    double sum = 0;
    for (int tick = 0; tick < 40; ++tick) {
        const Allocation a = bench.ask(wanted);
        // `achieved` is what the ship feels in this tick.
        double real = 0;
        for (const ThrusterOutput& o : a.thrusters) real += o.force.x;
        CHECK(std::abs(real - a.achieved.force.x) < 1e-9);
        CHECK(a.status == Status::Ok);
        CHECK(a.force_fraction >= 1);
        CHECK(a.torque_fraction >= 1);
        sum += real;
    }
    CHECK(std::abs(sum / 40 - 100) < 10);
}

TEST_CASE("on/off: throttled jets keep the ship steady while the engine pulses") {
    // An engine 0.2 m off the centre of mass, and a full set of jets that can be throttled.
    Ship ship = box_ship(1000, {1, 1, 1}, 100, Mat3::diagonal(700, 700, 700));
    ship.thrusters.push_back({.position = {0.2, 0, -1},
                              .direction = {0, 0, 1},
                              .max_thrust = 1000,
                              .throttling = Throttling::OnOff});
    Bench bench{.ship = ship};
    int pulses = 0;
    double impulse = 0;
    for (int tick = 0; tick < 200; ++tick) {
        const Allocation a = bench.ask({.force = {0, 0, 600}, .torque = {}});
        CHECK(length(a.achieved.torque) < 1e-6);
        pulses += a.thrusters[24].thrust > 0 ? 1 : 0;
        impulse += a.achieved.force.z / 200;
    }
    CHECK(pulses > 50);
    CHECK(pulses < 150);
    CHECK(std::abs(impulse - 600) < 10);

    // What the jets can do alone, they do alone.
    const Allocation gentle = bench.ask_for({.force = {0, 0, 300}, .torque = {}}, 3);
    CHECK(gentle.thrusters[24].thrust <= 0);
    CHECK(std::abs(gentle.achieved.force.z - 300) < 1e-6);
}

TEST_CASE("on/off: the average holds for ticks of any length") {
    Random random(52'000'000);
    Bench bench{.ship = small_box()};
    double wanted = 0, got = 0, longest = 0;
    for (int tick = 0; tick < 2000; ++tick) {
        const double dt = random.between(0.008, 0.03);
        const Allocation a = bench.ask({.force = {150, 0, 0}, .torque = {}}, dt);
        wanted += 150 * dt;
        got += a.achieved.force.x * dt;
        longest = std::max(longest, dt);
        CHECK(std::abs(got - wanted) < 2 * 400 * longest);
    }
}

TEST_CASE("on/off: failures and leftovers") {
    Ship ship = small_box();
    ship.thrusters[0].availability = Availability::Disabled;
    ship.thrusters[1].availability = Availability::StuckOn;
    Bench bench{.ship = ship};
    for (int tick = 0; tick < 50; ++tick) {
        const Allocation a = bench.ask({.force = {60, 0, 0}, .torque = {}});
        CHECK(a.thrusters[0].thrust <= 0);
        CHECK(a.thrusters[1].thrust >= 100);
    }
    const double nan = std::nan("");
    for (const double bad : {nan, infinity, -infinity, 1e300}) {
        Memory memory;
        memory.thruster_count = 24;
        memory.pulse_remainder.fill(bad);
        const Allocation a = allocate(small_box(), {.force = {4, 0, 0}, .torque = {}}, memory, 0.02);
        CHECK(is_finite(a.achieved));
        for (const double owed : a.memory.pulse_remainder) CHECK(std::abs(owed) <= 4 * 100 * 0.02);
    }
}
