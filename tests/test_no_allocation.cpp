// The library must never touch the heap. Replaces operator new for the whole test program,
// library included, and counts. Catch2 itself allocates, so its macros stay outside the
// counted stretches.
#include <catch2/catch_test_macros.hpp>
#include <cstdlib>
#include <new>

#include "random_ships.h"

#if defined(__GNUC__) && !defined(__clang__)
// With a sanitizer GCC sees free() called on what came from new, and misses that this new is ours.
#pragma GCC diagnostic ignored "-Wmismatched-new-delete"
#endif

static long allocation_count = 0;

static void* counted(std::size_t size) {
    ++allocation_count;
    return std::malloc(size > 0 ? size : 1);
}

void* operator new(std::size_t size) {
    if (void* memory = counted(size)) return memory;
    throw std::bad_alloc();
}
void* operator new[](std::size_t size) { return ::operator new(size); }
// The defaults of these would call the ones above, but not under every sanitizer.
void* operator new(std::size_t size, const std::nothrow_t&) noexcept { return counted(size); }
void* operator new[](std::size_t size, const std::nothrow_t&) noexcept { return counted(size); }
void operator delete(void* memory) noexcept { std::free(memory); }
void operator delete(void* memory, std::size_t) noexcept { std::free(memory); }
void operator delete(void* memory, const std::nothrow_t&) noexcept { std::free(memory); }
void operator delete[](void* memory) noexcept { std::free(memory); }
void operator delete[](void* memory, std::size_t) noexcept { std::free(memory); }
void operator delete[](void* memory, const std::nothrow_t&) noexcept { std::free(memory); }

using namespace test;

TEST_CASE("the counter counts") {
    const long before = allocation_count;
    ::operator delete(::operator new(1));  // called directly, so it cannot be optimised away
    CHECK(allocation_count == before + 1);
}

TEST_CASE("no public function allocates") {
    double sink = 0;  // keeps the results in use
    for (int i = 0; i < 100; ++i) {
        INFO("ship " << i);
        Random random(30'000'000u + static_cast<unsigned>(i));
        Ship ship = any_ship(random);
        ship.settings.priority = static_cast<Priority>(random.below(3));
        ship.settings.objective = static_cast<Objective>(random.below(2));
        for (Thruster& t : ship.thrusters) {
            if (random.below(4) == 0) t.min_thrust = 0.4 * t.max_thrust;
            if (i % 3 == 1 && random.below(2) == 0) t.gimbal = Gimbal::cone(0.3, 1);
            if (i % 3 == 2 && random.below(2) == 0) t.throttling = Throttling::OnOff;
        }
        Ship broken = ship;
        broken.body.mass = -1;
        const Wrench possible = attainable_wrench(random, ship);
        const Wrench wild = any_wrench(random, ship, 1);
        const Command command{.attitude = Attitude::hold(),
                              .translation = Translation::velocity({.velocity = {0, 0, 1}})};
        const Command trip{.attitude = Attitude::automatic(),
                           .translation = Translation::go_to({.target = {.position = {0, 9, 0}},
                                                              .control_point = Vec3{1, 0, 0}})};
        guidance::Route route;
        route.waypoints.push_back({.target = {.position = {1, 2, 3}}});

        const long before = allocation_count;
        const Allocation a = allocate(ship, possible, {}, 0.01);
        sink += allocate(ship, wild, a.memory, 0.01).propellant_flow;
        sink += allocate(broken, wild, {}, 0.01).propellant_flow;
        sink += control(ship, {}, command, {}, 0.01).desired.force.x;
        sink += step(ship, {}, command, {}, 0.01).memory.thrust[0];
        sink += step(ship, {}, trip, {}, 0.01).memory.thrust[0];
        Autopilot pilot{ship};
        sink += pilot.step({}, command, 0.01).memory.thrust[0];
        sink += analyze(ship).force[0].positive;
        sink += authority(ship, wild).scale;
        sink += estimate_turn_time(ship, {1, 1, 0}, 1) > 0;
        sink += estimate_velocity_change_time(ship, {1, 1, 0}) > 0;
        const BodyState moving{.velocity = {1, 2, 3}, .angular_velocity = {0.1, 0, 0.1}};
        sink += estimate_stop(ship, moving, Attitude::automatic()).distance > 0;
        sink += validate(ship).ok() + validate(broken).ok() + validate(command).ok() +
                validate(BodyState{}).ok();
        sink += describe(Problem::NotFinite)[0];
        sink += guidance::point_on({}, {1, 0, 0}).position.x;
        sink += guidance::point_at({}, {0, 0, 1}, {1, 0, 0}).toward.x;
        sink += guidance::hold_station({}, {1, 0, 0}).translation.target.position.x;
        sink += guidance::follow(route, {}, {}).translation.target.position.x;
        const long after = allocation_count;
        CHECK(after == before);
    }
    CHECK(sink == sink);
}
