// How long allocate() and friends take. Configure with -DJETSELECT_BUILD_BENCHMARKS=ON and
// -DCMAKE_BUILD_TYPE=Release, then run jetselect_benchmark on a quiet machine.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <vector>

#include "random_ships.h"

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

static void run(Style style, const char* style_name, int thrusters) {
    std::printf("%s, %d thrusters\n", style_name, thrusters);
    Samples cold, warm, warm_limit, lean, analysis, query;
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
        Memory memory, memory_limit, memory_lean;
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
        analysis.add([&] { return analyze(ship).force[0].positive; });
    }
    warm.print("allocate, tick to tick");
    cold.print("allocate, no memory");
    warm_limit.print("allocate, asking too much");
    lean.print("allocate, minimum fuel");
    query.print("authority");
    analysis.print("analyze");
}

int main() {
    for (const int thrusters : {8, 16, 32, 64, 128}) {
        run(Style::Mirrored, "Symmetric ship", thrusters);
        run(Style::Scattered, "Scattered ship", thrusters);
    }
    std::printf("(%g)\n", sink);
}
