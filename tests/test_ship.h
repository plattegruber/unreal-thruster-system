#pragma once

#include "jetselect/jetselect.h"

inline jetselect::Ship valid_ship() {
    return {
        .body = {.mass = 1000, .inertia = jetselect::Mat3::diagonal(100, 200, 300)},
        .thrusters = {
            {.position = {0, 0, -1}, .direction = {0, 0, 1}, .max_thrust = 50},
            {.position = {1, 0, 0}, .direction = {0, 1, 0}, .max_thrust = 10},
        },
    };
}
