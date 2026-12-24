// Seeded random ships and wrenches for property tests. The numbers come straight from the
// generator's bits, so every platform sees the same ships.
#pragma once

#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

#include "jetselect/jetselect.h"

namespace test {

using namespace jetselect;

class Random {
public:
    explicit Random(std::uint64_t seed) : bits_(seed) {}

    double between(double low, double high) {
        return low + (high - low) * static_cast<double>(bits_() >> 11) * 0x1p-53;
    }
    int below(int count) { return static_cast<int>(bits_() % static_cast<std::uint64_t>(count)); }
    double power_of_ten(double low, double high) { return std::pow(10, between(low, high)); }
    Vec3 direction() {
        while (true) {
            const Vec3 v{between(-1, 1), between(-1, 1), between(-1, 1)};
            if (length(v) > 0.1 && length(v) < 1) return normalized(v);
        }
    }

    // Any direction, with a length in this range. Never draw two numbers as arguments of the
    // same call or operator: compilers differ in which they evaluate first.
    Vec3 vector(double low, double high) {
        const double size = between(low, high);
        return direction() * size;
    }
    Quat orientation() {
        const double angle = between(0, pi);
        return Quat::from_axis_angle(direction(), angle);
    }

private:
    std::mt19937_64 bits_;
};

enum class Style {
    Scattered,   // anywhere, pointing anywhere
    Mirrored,    // axis-aligned and symmetric in x and y, like most real ships
    Duplicated,  // groups of identical thrusters
    Coplanar,    // all in one plane, so at most three axes can be controlled
    Grid,        // on a coarse grid with two sizes: many exact ties and dependencies
};
inline constexpr int style_count = 5;

struct ShipOptions {
    int thrusters = 16;
    Style style = Style::Scattered;
    double force = 1000;     // N, the largest cap
    double size = 10;        // m
    double cap_decades = 1;  // caps range over this many powers of ten
};

inline Ship random_ship(Random& random, const ShipOptions& o) {
    Ship ship;
    ship.body.mass = o.force * 0.1;
    const double j = ship.body.mass * o.size * o.size * 0.1;
    ship.body.inertia = Mat3::symmetric(j, 1.3 * j, 0.7 * j, 0.05 * j, 0.02 * j, -0.03 * j);
    if (o.style == Style::Scattered || o.style == Style::Duplicated) {
        ship.body.center_of_mass = random.direction() * (0.1 * o.size);
    }

    const Vec3 axes[] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    const auto full = [&] { return static_cast<int>(ship.thrusters.size()) >= o.thrusters; };
    while (!full()) {
        Thruster t{.position = random.vector(0.3, 1) * o.size,
                   .direction = random.direction(),
                   .max_thrust = o.force * std::pow(10, -random.between(0, o.cap_decades))};
        int copies = 1;
        switch (o.style) {
            case Style::Scattered: break;
            case Style::Mirrored: {
                t.direction = axes[random.below(6)];
                for (const double x : {1.0, -1.0}) {
                    for (const double y : {1.0, -1.0}) {
                        Thruster mirrored = t;
                        mirrored.position = {t.position.x * x, t.position.y * y, t.position.z};
                        mirrored.direction = {t.direction.x * x, t.direction.y * y, t.direction.z};
                        if (!full()) ship.thrusters.push_back(mirrored);
                    }
                }
                continue;
            }
            case Style::Duplicated: copies = 1 + random.below(4); break;
            case Style::Coplanar: {
                const double angle = random.between(0, 2 * pi);
                t.position.z = 0;
                t.direction = {std::cos(angle), std::sin(angle), 0};
                break;
            }
            case Style::Grid: {
                const auto cell = [&] { return 0.25 * o.size * (random.below(9) - 4); };
                t.position.x = cell();
                t.position.y = cell();
                t.position.z = cell();
                t.direction = axes[random.below(6)];
                t.max_thrust = random.below(2) == 0 ? o.force : 0.1 * o.force;
                break;
            }
        }
        for (; copies > 0 && !full(); --copies) ship.thrusters.push_back(t);
    }
    return ship;
}

// Any style, 4 to 128 thrusters, 1 N to 1e13 N, 1 m to 100 km.
inline Ship any_ship(Random& random, double cap_decades = 1) {
    ShipOptions o;
    o.thrusters = random.below(2) == 0 ? 4 + random.below(20) : 4 + random.below(125);
    o.style = static_cast<Style>(random.below(style_count));
    o.force = random.power_of_ten(0, 13);
    o.size = random.power_of_ten(0, 5);
    o.cap_decades = cap_decades;
    return random_ship(random, o);
}

inline double total_cap(const Ship& ship) {
    double sum = 0;
    for (const Thruster& t : ship.thrusters) sum += t.max_thrust;
    return sum;
}

inline double size_of(const Ship& ship) {
    double furthest = 0;
    for (const Thruster& t : ship.thrusters) {
        furthest = std::fmax(furthest, length(t.position - ship.body.center_of_mass));
    }
    return furthest;
}

// What a set of thrusts adds up to, worked out here rather than taken from the library.
inline Wrench wrench_of(const Ship& ship, const std::vector<double>& thrust) {
    Wrench sum;
    for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
        const Thruster& t = ship.thrusters[i];
        const Vec3 force = normalized(t.direction) * thrust[i];
        sum.force = sum.force + force;
        sum.torque = sum.torque + cross(t.position - ship.body.center_of_mass, force);
    }
    return sum;
}

// A wrench the ship can make, because these thrusts make it. Many sit on the very edge of
// what is possible: a good share of the thrusters are off or at their caps.
inline Wrench attainable_wrench(Random& random, const Ship& ship, double scale = 1) {
    std::vector<double> thrust;
    for (const Thruster& t : ship.thrusters) {
        const double share = random.below(2) == 0 ? random.between(0, 1) : 0.5 * random.below(3);
        thrust.push_back(t.max_thrust * share * scale);
    }
    return wrench_of(ship, thrust);
}

// A wrench in a random direction, `strength` times what all thrusters together could push.
inline Wrench any_wrench(Random& random, const Ship& ship, double strength) {
    const double force = total_cap(ship) * strength;
    return {.force = random.direction() * force,
            .torque = random.direction() * (force * size_of(ship))};
}

// The ship as a game engine hands it over: the directions of its thrusters have been in the world,
// where the ship lies at an odd angle, in single precision.
inline Ship through_single_precision(Ship ship, const Quat& orientation) {
    const auto stored = [](double v) { return static_cast<double>(static_cast<float>(v)); };
    for (Thruster& t : ship.thrusters) {
        const Vec3 way = rotate(orientation, normalized(t.direction));
        t.direction = normalized(rotate(conjugate(orientation),
                                        {stored(way.x), stored(way.y), stored(way.z)}));
    }
    return ship;
}

// Distance between two wrenches as a share of the ship's total thrust.
inline double relative_distance(const Ship& ship, const Wrench& a, const Wrench& b) {
    return std::fmax(length(a.force - b.force),
                     length(a.torque - b.torque) / size_of(ship)) /
           total_cap(ship);
}

inline double total_thrust(const Allocation& a) {
    double sum = 0;
    for (const ThrusterOutput& o : a.thrusters) sum += o.thrust;
    return sum;
}

}  // namespace test
