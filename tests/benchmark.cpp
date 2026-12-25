// How long step(), allocate() and friends take. Configure with -DJETSELECT_BUILD_BENCHMARKS=ON and
// -DCMAKE_BUILD_TYPE=Release, then run jetselect_benchmark on a quiet machine.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <vector>

#include "../examples/example_ship.h"
#include "control_ships.h"

using namespace test;

static const double dt = 1.0 / 60.0;
static double sink = 0;  // keeps the optimiser from dropping the work

struct Samples {
    std::vector<double> microseconds;

    template <class Work>
    void add(Work work) {
        const auto start = std::chrono::steady_clock::now();
        sink += work();
        const auto stop = std::chrono::steady_clock::now();
        microseconds.push_back(std::chrono::duration<double, std::micro>(stop - start).count());
    }
    void print(const char* name) {
        std::sort(microseconds.begin(), microseconds.end());
        const std::size_t n = microseconds.size();
        std::printf("  %-28s median %8.2f   99%% %8.2f   worst %8.2f us\n", name,
                    microseconds[n / 2], microseconds[n * 99 / 100], microseconds[n - 1]);
    }
};

// Some of every kind: movable, on/off, and engines that cannot run gently.
static Ship mixed(Ship ship) {
    for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
        Thruster& t = ship.thrusters[i];
        if (i % 3 == 0) t.gimbal = Gimbal::cone(0.3, 1.0);
        if (i % 5 == 1) t.throttling = Throttling::OnOff;
        if (i % 2 == 0) t.min_thrust = 0.3 * t.max_thrust;
    }
    return ship;
}

static void run(Style style, const char* style_name, int thrusters) {
    std::printf("%s, %d thrusters\n", style_name, thrusters);
    Samples cold, warm, warm_limit, lean, least, mix, analysis, query;
    for (int i = 0; i < 40; ++i) {
        Random random(static_cast<unsigned>(1000 * thrusters + i));
        Ship ship = random_ship(random, {.thrusters = thrusters, .style = style});
        const Wrench centre = attainable_wrench(random, ship, 0.6);
        const Wrench swing = any_wrench(random, ship, 0.05);
        // A request that wanders like a controller's does, a little every tick.
        const auto request_at = [&](int tick, double size) {
            const double s = std::sin(0.05 * tick);
            return Wrench{.force = (centre.force + swing.force * s) * size,
                          .torque = (centre.torque + swing.torque * s) * size};
        };
        Ship coarse = ship;
        for (Thruster& t : coarse.thrusters) t.min_thrust = 0.3 * t.max_thrust;
        const Ship special = mixed(ship);
        Memory memory, memory_limit, memory_lean, memory_least, memory_mix;
        for (int tick = 0; tick < 100; ++tick) {
            const Wrench request = request_at(tick, 1);
            cold.add([&] { return allocate(ship, request, {}, dt).propellant_flow; });
            ship.settings.objective = Objective::MinimumFuel;
            lean.add([&] {
                const Allocation a = allocate(ship, request, memory_lean, dt);
                memory_lean = a.memory;
                return a.propellant_flow;
            });
            ship.settings.objective = Objective::Smooth;
            warm.add([&] {
                const Allocation a = allocate(ship, request, memory, dt);
                memory = a.memory;
                return a.propellant_flow;
            });
            const Wrench too_much = request_at(tick, 5);
            warm_limit.add([&] {
                const Allocation a = allocate(ship, too_much, memory_limit, dt);
                memory_limit = a.memory;
                return a.propellant_flow;
            });
            query.add([&] { return authority(ship, request).scale; });
        }
        // These take so much longer that a quarter of the ships must do.
        for (int tick = 0; i % 4 == 0 && tick < 100; ++tick) {
            const Wrench request = request_at(tick, 1);
            least.add([&] {
                const Allocation a = allocate(coarse, request, memory_least, dt);
                memory_least = a.memory;
                return a.propellant_flow;
            });
            mix.add([&] {
                const Allocation a = allocate(special, request, memory_mix, dt);
                memory_mix = a.memory;
                return a.propellant_flow;
            });
        }
        analysis.add([&] { return analyze(ship).force[0].positive; });
    }
    warm.print("allocate, tick to tick");
    cold.print("allocate, no memory");
    warm_limit.print("allocate, asking too much");
    lean.print("allocate, minimum fuel");
    least.print("allocate, all min_thrust");
    mix.print("allocate, mixed kinds");
    query.print("authority");
    analysis.print("analyze");
}

// Boxes with three jets on every corner, one inside the other, and a main engine if asked.
static Ship nested_boxes(int boxes, bool engine) {
    Ship ship;
    for (int i = 0; i < boxes; ++i) {
        const double size = 1.0 - 0.1 * i;
        const Ship box = box_ship(10'000, Vec3{2, 2, 6} * size, 500,
                                  Mat3::diagonal(1.3e5, 1.3e5, 3e4));
        ship.body = box.body;
        for (const Thruster& t : box.thrusters) ship.thrusters.push_back(t);
    }
    if (engine) {
        ship.thrusters.push_back(
            {.position = {0, 0, -6}, .direction = {0, 0, 1}, .max_thrust = 300'000});
    }
    return ship;
}

// A whole trip with a turn, from one tick to the next.
static void fly(const char* name, const Ship& ship, bool automatic) {
    Samples samples;
    const Attitude heading =
        Attitude::orientation({.orientation = Quat::from_axis_angle({1, 2, 3}, 2)});
    const Command command{
        .attitude = automatic ? Attitude::automatic({.preferred = heading}) : heading,
        .translation = Translation::go_to({.target = {.position = {300, 200, -1'000}}})};
    BodyState state{.angular_velocity = {0.01, 0.02, -0.01}};
    Memory memory;
    for (int tick = 0; tick < 3600; ++tick) {
        StepResult result;
        samples.add([&] {
            result = step(ship, state, command, memory, dt);
            return result.report.force_fraction;
        });
        memory = result.memory;
        move(state, ship, result, dt);
    }
    samples.print(name);
}

// Asked at every tick of a turn while cruising.
static void ask_for_stop(const char* name, const Ship& ship, const Attitude& attitude) {
    Samples samples;
    BodyState state{.velocity = {3, 5, 90}};
    for (int tick = 0; tick < 2000; ++tick) {
        state.orientation = Quat::from_axis_angle({1, 2, 3}, 0.003 * tick);
        state.angular_velocity = Vec3{1, 2, 3} * (0.00002 * tick);
        samples.add([&] { return estimate_stop(ship, state, attitude).distance; });
    }
    samples.print(name);
}

static void fly_all(int boxes) {
    const Ship ship = nested_boxes(boxes, true);
    Ship gimbaled = ship, pulsed = ship, coarse = ship;
    gimbaled.thrusters[ship.thrusters.size() - 1].gimbal = Gimbal::cone(0.14, 0.35);
    for (std::size_t i = 0; i + 1 < ship.thrusters.size(); ++i) {
        pulsed.thrusters[i].throttling = Throttling::OnOff;
        coarse.thrusters[i].min_thrust = 0.3 * coarse.thrusters[i].max_thrust;
    }
    std::printf("Flying with %zu thrusters\n", ship.thrusters.size());
    fly("step, go_to", ship, false);
    fly("step, automatic", ship, true);
    fly("the same, gimbaled engine", gimbaled, true);
    fly("the same, on/off jets", pulsed, true);
    fly("the same, min_thrust jets", coarse, true);
    const Attitude ahead = Attitude::point({.body_axis = {0, 0, 1}, .toward = {0, 0, 1}});
    ask_for_stop("estimate_stop, nose held", ship, ahead);
    ask_for_stop("estimate_stop, automatic", ship, Attitude::automatic({.preferred = ahead}));
    ask_for_stop("the same, gimbaled engine", gimbaled, Attitude::automatic({.preferred = ahead}));
}

int main() {
    for (const int boxes : {1, 2, 5}) fly_all(boxes);
    for (const int thrusters : {8, 16, 32, 64, 128}) {
        run(Style::Mirrored, "Symmetric ship", thrusters);
        run(Style::Scattered, "Scattered ship", thrusters);
    }
    std::printf("(%g)\n", sink);
}
