// Internal. Linear programs with six equations, solved by the bounded simplex method.
//
//   minimise   cost . x
//   such that  A x = target,  0 <= x <= upper
//
// Used where the exact extreme matters: how far the ship can push along a direction, and
// which thrusters are cheapest.
#pragma once

#include <array>
#include <cstddef>

#include "layout.h"

namespace jetselect::detail {

// One column for each in a Layout, and for ray queries one for the unknown scale and twelve more
// for directions next to the one in question.
inline constexpr std::size_t max_columns = max_ways + 13;

struct LinearProgram {
    std::size_t count = 0;
    std::array<Vec6, max_columns> column{};
    std::array<double, max_columns> cost{};
    std::array<double, max_columns> upper{};  // may be infinite
    Vec6 target{};
    // Effects smaller than this, next to the largest one on the same row, may be ignored. Two
    // rows that only rounding error connects make for a basis that cannot be inverted.
    double negligible = 1e-9;
};

struct LinearResult {
    std::array<double, max_columns> x{};
    // The cost of each unit of x once the rest of the solution adapts. At the optimum: zero
    // or more at the lower bound, zero or less at the upper, zero in between.
    std::array<double, max_columns> reduced_cost{};
    int iterations = 0;
    bool feasible = false;
    bool optimal = false;  // false with feasible true means the iteration limit was reached
};

// Rows and columns may be badly scaled. The caller promises a finite optimum.
void solve_linear(const LinearProgram& problem, LinearResult& result);

}  // namespace jetselect::detail
