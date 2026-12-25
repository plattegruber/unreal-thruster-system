// Internal. A ship's thrusters as plain numbers of order one, which is what the solvers
// work on. Nothing here has units, so a 1-tonne pod and a 100-km ship look the same.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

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
double half_length(const Vec6& v, std::size_t first);

// Room for a few more columns than thrusters; see make_swivel_layout().
inline constexpr std::size_t max_ways = max_thrusters + 48;

struct Layout {
    std::size_t count = 0;  // columns, normally one per thruster
    double force_scale = 1;   // N, the sum of all caps
    double length_scale = 1;  // m, the size of the ship

    // Wrench per unit of thrust: the unit direction, and the lever arm over length_scale.
    std::array<Vec6, max_ways> column{};
    // max_thrust over force_scale. Zero for disabled thrusters.
    std::array<double, max_ways> cap{};
    std::array<bool, max_ways> stuck{};

    std::array<std::uint32_t, max_ways> thruster{};  // that the column belongs to
    // Columns next to each other that share one cap, because they are ways to point the same
    // thruster. 1 for a column on its own.
    std::array<std::uint8_t, max_ways> ways{};
    bool shared = false;  // whether there are any such

    // Directions, orthonormal, in which nothing has a grip worth more than a millionth of its
    // thrust. That is rounding noise in the ship's geometry, not control, so the columns above
    // have it removed. Otherwise "no roll, please" could forbid an engine with a stray 1e-7 of
    // roll from firing at all.
    //
    // First those in which that goes for all thrusters. After that the ones in which only some
    // have a grip, all the same way, such as a lone main engine. There the others have the noise
    // removed, or full thrust of all side jets would pass for a feeble reverse thrust.
    std::size_t dropped_count = 0;
    std::size_t one_way_count = 0;
    std::array<Vec6, 6> dropped{};
    // Columns that take part in some combination that adds up to nothing. The ship can push both
    // ways along whatever these span, and along nothing else.
    std::array<bool, max_ways> balanced{};

    Vec6 to_scaled(const Wrench& wrench) const;
};

// Deflections from nominal, as rotation vectors.
using Gimbals = std::array<Vec3, max_thrusters>;

// Any unit vector square to the unit vector `v`.
Vec3 square_to(Vec3 v);

// The way a thruster pushes when it is swivelled this far, unit length.
Vec3 thrust_direction(const Thruster& thruster, Vec3 gimbal = {});

bool can_swivel(const Thruster& thruster);

// The ship must be valid. Every thruster gets one column, in order, pointing as `gimbals` say
// or in its nominal direction.
Layout make_layout(const Ship& ship, const Gimbals* gimbals = nullptr);

// What the ship can do once its movable thrusters have swung round: each gets a few columns
// that point to the edges of its range. Any mix of them within the cap is something that the
// thruster can really do, so this never promises too much. It promises slightly too little
// between the columns. If there are too many movable thrusters for all to have several
// columns, the weaker ones stay at their nominal direction.
Layout make_swivel_layout(const Ship& ship);

// The same with only some of its columns in use. What counts as noise depends on which are left.
Layout keep_only(const Layout& layout, const std::array<bool, max_ways>& in_use);

// Finds the balanced columns; see Layout::balanced.
void find_balanced(Layout& layout);

// Removes the dropped directions from `v` and returns the length of what was removed.
double remove_dropped(const Layout& layout, Vec6& v);

// Removes what `v` has along the one-way directions, as far as that is a rounding error in
// something of length `size`. Returns whether there was any.
bool remove_one_way_noise(const Layout& layout, double size, Vec6& v);

}  // namespace jetselect::detail
