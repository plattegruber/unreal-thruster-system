// A 12-tonne tug, used by the examples: one main engine and sixteen steering jets.
// Forward is +z.
#pragma once

#include <cmath>

#include "jetselect/jetselect.h"

inline jetselect::Ship make_tug() {
    namespace js = jetselect;

    js::Ship ship{
        .body = {.mass = 12'000, .inertia = js::Mat3::diagonal(8e4, 8e4, 3e4)},
        .thrusters = {{.position = {0, 0, -5}, .direction = {0, 0, 1}, .max_thrust = 400'000}},
    };

    // Four clusters around the hull, two at each end. Each jet pushes along one axis.
    for (const double z : {-4.0, 4.0}) {
        for (const double side : {-1.0, 1.0}) {
            const js::Vec3 mount{2 * side, 0, z};
            const js::Vec3 directions[] = {{0, 1, 0}, {0, -1, 0}, {-side, 0, 0}, {0, 0, side * z / 4}};
            for (const js::Vec3 direction : directions) {
                ship.thrusters.push_back(
                    {.position = mount, .direction = direction, .max_thrust = 440});
            }
        }
    }
    return ship;
}

// Stands in for your physics engine: applies every thruster's force where the thruster is, and
// moves the ship on by one tick. Simple and good enough for these examples, whose ships have a
// centre of mass at the origin and an inertia tensor without off-diagonal entries.
inline void move(jetselect::BodyState& state, const jetselect::Ship& ship,
                 const jetselect::StepResult& result, double dt) {
    using namespace jetselect;
    Vec3 force{}, torque{};
    for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
        force = force + result.thrusters[i].force;
        torque = torque + cross(ship.thrusters[i].position, result.thrusters[i].force);
    }
    const Vec3 rate = rotate(conjugate(state.orientation), state.angular_velocity);
    const Mat3& inertia = ship.body.inertia;
    const Vec3 rest = torque - cross(rate, inertia * rate);
    const Vec3 spin_up{rest.x / inertia(0, 0), rest.y / inertia(1, 1), rest.z / inertia(2, 2)};

    state.velocity = state.velocity + rotate(state.orientation, force) * (dt / ship.body.mass);
    state.position = state.position + state.velocity * dt;
    state.angular_velocity = rotate(state.orientation, rate + spin_up * dt);
    const Quat q = Quat::from_rotation_vector(state.angular_velocity * dt) * state.orientation;
    const double size = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    state.orientation = {q.w / size, q.x / size, q.y / size, q.z / size};
}
