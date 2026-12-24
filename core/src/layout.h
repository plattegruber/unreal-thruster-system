// Internal. A ship's thrusters as plain numbers of order one, which is what the solvers
// work on. Nothing here has units, so a 1-tonne pod and a 100-km ship look the same.
#pragma once

#include <array>
#include <cstddef>

#include "jetselect/config.h"
#include "jetselect/math.h"
#include "jetselect/ship.h"

namespace jetselect::detail {

// A wrench, or anything of the same shape: force in 0..2, torque in 3..5.
using Vec6 = std::array<double, 6>;
using Mat6 = std::array<Vec6, 6>;

// Which half of a wrench.
inline constexpr std::size_t force_rows = 0;
inline constexpr std::size_t torque_rows = 3;

// Comparisons that never let a NaN through and never meet a min/max macro.
constexpr double smaller(double a, double b) { return a < b ? a : b; }
constexpr double larger(double a, double b) { return a > b ? a : b; }
constexpr double clamp_to(double value, double lowest, double highest) {
    return value > lowest ? (value < highest ? value : highest) : lowest;
}

double dot6(const Vec6& a, const Vec6& b);

struct Layout {
    std::size_t count = 0;
    double force_scale = 1;   // N, the sum of all caps
    double length_scale = 1;  // m, the size of the ship

    // Wrench per unit of thrust: the unit direction, and the lever arm over length_scale.
    std::array<Vec6, max_thrusters> column{};
    // max_thrust over force_scale. Zero for disabled thrusters.
    std::array<double, max_thrusters> cap{};
    std::array<bool, max_thrusters> stuck{};

    // Directions in which no thruster has a grip worth more than a millionth of its thrust.
    // That is rounding noise in the ship's geometry, not control, so the columns above have
    // it removed. Otherwise "no roll, please" could forbid an engine with a stray 1e-7
    // of roll from firing at all.
    std::size_t dropped_count = 0;
    std::array<Vec6, 6> dropped{};

    Vec6 to_scaled(const Wrench& wrench) const;
};

// The way a thruster pushes right now, unit length. The single place to add gimbals.
Vec3 thrust_direction(const Thruster& thruster);

// The ship must be valid.
Layout make_layout(const Ship& ship);

// Removes the dropped directions from `v` and returns the length of what was removed.
double remove_dropped(const Layout& layout, Vec6& v);

}  // namespace jetselect::detail
