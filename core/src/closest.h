// Internal. The closest that bounded thrusts can come to a wrench that is out of reach.
//
//   minimise   |target - A x|  over some of the rows
//   such that  lower <= x <= upper,  and the other rows of A x stay as they are, if so asked
//
// An active-set method that walks along the edge of what is possible with the few thrusters
// that are neither off nor at their caps, at most six at a time. Every decision about a thruster
// compares numbers of that thruster's own size. So an axis a billion times weaker than another,
// such as the roll of a very long ship, comes out just as exact.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "layout.h"

namespace jetselect::detail {

using ColumnValues = std::array<double, max_ways>;  // room for several columns per thruster

struct ClosestProblem {
    std::size_t count = 0;
    std::array<Vec6, max_ways> column{};
    ColumnValues lower{};
    ColumnValues upper{};  // both may be infinite
    Vec6 target{};
    // The rows that are to come close to the target.
    std::size_t first = 0;
    std::size_t last = 6;
    bool hold_others = false;  // else they do not matter
};

struct ClosestResult {
    ColumnValues x{};  // in: where to start, within the bounds
    std::array<std::int8_t, max_ways> set{};  // as in LeastSquares
    // Columns whose x is the same in every best answer: changing it, with the held rows as they
    // are, could only make things worse.
    std::array<bool, max_ways> settled{};
    int iterations = 0;
    bool converged = false;
};

void find_closest(const ClosestProblem& problem, ClosestResult& result);

}  // namespace jetselect::detail
