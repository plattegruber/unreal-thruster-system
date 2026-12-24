// A 12-tonne tug, used by the examples: one main engine and sixteen steering jets.
// Forward is +z.
#pragma once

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
