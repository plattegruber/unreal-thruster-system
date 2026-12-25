// Ships and measurements shared by the closed-loop control tests.
#pragma once

#include <algorithm>
#include <cmath>
#include <string>

#include "random_ships.h"
#include "sim.h"

namespace test {

inline sim::CommandFunction always(const Command& command) {
    return [command](double, const BodyState&, const StepResult&) { return command; };
}

// Three jets on every corner of a box, pushing inwards. Force and torque about each axis come
// out equal both ways, so optimal times are easy to work out by hand.
inline Ship box_ship(double mass, Vec3 half, double thrust, const Mat3& inertia) {
    Ship ship{.body = {.mass = mass, .inertia = inertia}};
    for (const double x : {-1.0, 1.0}) {
        for (const double y : {-1.0, 1.0}) {
            for (const double z : {-1.0, 1.0}) {
                const Vec3 corner{x * half.x, y * half.y, z * half.z};
                for (const Vec3 way : {Vec3{-x, 0, 0}, Vec3{0, -y, 0}, Vec3{0, 0, -z}}) {
                    ship.thrusters.push_back(
                        {.position = corner, .direction = way, .max_thrust = thrust});
                }
            }
        }
    }
    return ship;
}

// One axis is fifteen times easier to turn about than another.
inline Ship lopsided_box() {
    return box_ship(10'000, {2, 3, 8}, 500, Mat3::diagonal(3e5, 2e5, 2e4));
}

// A main engine along +z and small jets that come in pairs. It can shift sideways, but only
// the engine pushes along z, and only one way.
inline Ship rocket(double mass = 10'000, double engine = 300'000, double jet = 500,
                   double radius = 3, double half_length = 6) {
    const double across = mass * (radius * radius / 4 + half_length * half_length / 3);
    Ship ship{.body = {.mass = mass,
                       .inertia = Mat3::diagonal(across, across, mass * radius * radius / 2)}};
    ship.thrusters.push_back(
        {.position = {0, 0, -half_length}, .direction = {0, 0, 1}, .max_thrust = engine});
    const auto add = [&](Vec3 position, Vec3 direction) {
        ship.thrusters.push_back({.position = position, .direction = direction, .max_thrust = jet});
    };
    for (const double way : {-1.0, 1.0}) {
        for (const double end : {half_length, -half_length}) {
            add({0, 0, end}, {way, 0, 0});
            add({0, 0, end}, {0, way, 0});
        }
        add({radius, 0, 0}, {0, way, 0});
        add({-radius, 0, 0}, {0, -way, 0});
    }
    return ship;
}

// Pushes along x with an engine that only works forwards, and has jets for everything else, with
// `braking` along -x too. The engine and jets are turned into place by quaternions in single
// precision, on a ship built at some odd angle, so their directions are off by 1e-8 or so. That
// is what a game engine hands over.
inline Ship built_at_an_angle(const Quat& angle, bool rounded, bool braking = false) {
    Ship ship{.body = {.mass = 12'000, .inertia = Mat3::diagonal(20'000, 80'000, 80'000)}};
    const auto add = [&](Vec3 position, Vec3 direction, double thrust) {
        const Vec3 x{1, 0, 0};
        const Vec3 axis = cross(x, direction);
        const double turn = std::acos(dot(x, direction));
        const Quat exact =
            angle * Quat::from_axis_angle(axis == Vec3{} ? Vec3{0, 0, 1} : axis, turn);
        const auto stored = [](double v) { return static_cast<double>(static_cast<float>(v)); };
        const Quat q{stored(exact.w), stored(exact.x), stored(exact.y), stored(exact.z)};
        const Vec3 way = rotate(conjugate(angle), rotate(q, x));
        ship.thrusters.push_back({.position = position,
                                  .direction = rounded ? way : direction,
                                  .max_thrust = thrust});
    };
    add({-5, 0, 0}, {1, 0, 0}, 200'000);
    for (const double x : {4.0, -4.0}) {
        for (const double y : {1.5, -1.5}) {
            add({x, y, 0}, {0, 0, 1}, 440);
            add({x, y, 0}, {0, 0, -1}, 440);
            add({x, y, 0}, {0, y > 0 ? -1.0 : 1.0, 0}, 440);
        }
    }
    if (braking) {
        for (const double y : {1.5, -1.5}) add({4, y, 0}, {-1, 0, 0}, 440);
    }
    return ship;
}

// The same ship at another size: lengths, masses and times grow by these factors, and it
// should fly exactly the same trip.
inline Ship scaled(Ship ship, double length, double mass, double time) {
    const double force = mass * length / (time * time);
    ship.body.mass *= mass;
    for (double& m : ship.body.inertia.m) m *= mass * length * length;
    ship.body.center_of_mass = ship.body.center_of_mass * length;
    for (Thruster& t : ship.thrusters) {
        t.position = t.position * length;
        t.max_thrust *= force;
        t.min_thrust *= force;
        t.max_throttle_rate /= time;
    }
    return ship;
}

inline void slow_throttles(Ship& ship, double rate) {
    for (Thruster& t : ship.thrusters) t.max_throttle_rate = rate;
}

struct AxisRange {
    double weakest = infinity;
    double strongest = 0;
};
inline AxisRange of_axes(const std::array<AxisPair, 3>& axes) {
    AxisRange a;
    for (const AxisPair& axis : axes) {
        a.weakest = std::min({a.weakest, axis.positive, axis.negative});
        a.strongest = std::max({a.strongest, axis.positive, axis.negative});
    }
    return a;
}

// Any tensor a rigid body can have, principal axes anywhere, up to 50 times easier to turn
// about one axis than another.
inline Mat3 any_inertia(Random& random, double size) {
    const double a = random.between(0.05, 1), b = random.between(0.05, 1);
    const double c = std::max(0.02, random.between(std::abs(a - b), a + b));
    const Quat q = random.orientation();
    const Vec3 x = rotate(q, {1, 0, 0}), y = rotate(q, {0, 1, 0}), z = rotate(q, {0, 0, 1});
    const auto entry = [&](double Vec3::*i, double Vec3::*j) {
        return size * (a * x.*i * x.*j + b * y.*i * y.*j + c * z.*i * z.*j);
    };
    return Mat3::symmetric(entry(&Vec3::x, &Vec3::x), entry(&Vec3::y, &Vec3::y),
                           entry(&Vec3::z, &Vec3::z), entry(&Vec3::x, &Vec3::y),
                           entry(&Vec3::x, &Vec3::z), entry(&Vec3::y, &Vec3::z));
}

// A random ship that can turn and push every way, though its weakest turn may be a thousand
// times weaker than its strongest. 10 N to 1e13 N, 1 m to 50 km, with a main engine if asked.
inline Ship steerable_ship(Random& random, bool engine) {
    while (true) {
        ShipOptions o;
        o.thrusters = 8 + random.below(20);
        o.style = static_cast<Style>(random.below(3));
        o.force = random.power_of_ten(1, 13);
        o.size = random.power_of_ten(0, 4.7);
        Ship ship = random_ship(random, o);
        ship.body.mass = o.force * random.power_of_ten(-2, 1);
        ship.body.inertia = any_inertia(random, 0.2 * ship.body.mass * o.size * o.size);
        if (engine) {
            const Vec3 way = random.direction();
            const Vec3 behind =
                ship.body.center_of_mass - way * (o.size * random.between(0.2, 0.8));
            ship.thrusters.push_back({.position = behind + random.vector(0, 0.02) * o.size,
                                      .direction = way,
                                      .max_thrust = o.force * random.power_of_ten(0.5, 2)});
        }
        const LayoutReport report = analyze(ship);
        if (report.controllable_axes < 6) continue;
        const AxisRange turning = of_axes(report.angular_acceleration);
        if (turning.weakest < 1e-3 * turning.strongest) continue;
        ship.settings.priority = static_cast<Priority>(random.below(3));
        return ship;
    }
}

// A hull of solid stone, 30 km long if not told otherwise. The engine gives it 0.01 m/s², and the
// jets turn it round in three hours. They also push it about a little, at 0.0003 m/s².
inline Ship stone_hull(double length = 30e3, double width = 5e3, double half_turn = 3 * 3600.0,
                       double engine = 0.01) {
    const double mass = 2700 * length * width * width;
    const double across = mass * (length * length + width * width) / 12;
    const double jet = 4 * across * pi / (half_turn * half_turn) / (2 * length) / 0.8;
    Ship ship{.body = {.mass = mass,
                       .inertia = Mat3::diagonal(across, across, mass * width * width / 6)}};
    ship.thrusters.push_back(
        {.position = {0, 0, -length / 2}, .direction = {0, 0, 1}, .max_thrust = mass * engine});
    for (const double end : {-length / 2, length / 2}) {
        for (const double side : {-width / 2, width / 2}) {
            for (const double way : {-1.0, 1.0}) {
                const auto add = [&](Vec3 position, Vec3 direction) {
                    ship.thrusters.push_back(
                        {.position = position, .direction = direction, .max_thrust = jet});
                };
                add({side, 0, end}, {way, 0, 0});
                add({0, side, end}, {0, way, 0});
                add({side, 0, end}, {0, way, 0});
                add({side, 0, end}, {0, 0, way});
            }
        }
    }
    return ship;
}

// How often a goal that was reported as reached stopped being so.
inline int lost_arrivals(const sim::Run& run, GoalProgress Report::*goal) {
    int lost = 0;
    bool before = false;
    for (const sim::Sample& s : run.samples) {
        const bool now = (s.report.*goal).arrived;
        if (before && !now) ++lost;
        before = now;
    }
    return lost;
}

// The largest error over the last fifth of a run.
inline double late_error(const sim::Run& run, Vec3 sim::Sample::*error) {
    double most = 0;
    for (std::size_t i = run.samples.size() * 4 / 5; i < run.samples.size(); ++i) {
        most = std::max(most, length(run.samples[i].*error));
    }
    return most;
}

}  // namespace test
