// Internal. Bounded least squares with at most six rows, the workhorse of allocation.
//
//   minimise   1/2 |x - center|^2  +  1/2 r' inverse(softness) r,    r = target - A x
//   such that  lower <= x <= upper
//
// The solver is an active-set method on the six-dimensional dual. For any multipliers m the
// best x is known at once: clamp(center + A'm) to the bounds. So the search runs over six
// numbers however many thrusters there are, the bounds hold at every iterate by
// construction, and one step may move many thrusters on or off their bounds. The dual is
// smooth and strictly convex, so parallel, duplicated and redundant columns need no special
// care, there is nothing to cycle, and the answer is unique and continuous in the target.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "layout.h"

namespace jetselect::detail {

using Values = std::array<double, max_thrusters>;
using WorkingSet = std::array<std::int8_t, max_thrusters>;  // -1 at lower, 0 free, +1 at upper

struct LeastSquares {
    std::size_t count = 0;
    std::array<Vec6, max_thrusters> column{};
    Values lower{};
    Values upper{};  // may be infinite
    Values center{};
    Vec6 target{};
    Mat6 softness{};  // positive definite; small means the target is met closely
};

struct LeastSquaresResult {
    Values x{};
    WorkingSet set{};
    Vec6 multipliers{};
    Vec6 achieved{};  // A x
    int iterations = 0;
    bool converged = false;
};

// Starts from the working set and multipliers already in `result`. `guess_set` says whether
// to trust the working set (last tick's, say) or the multipliers.
void solve_least_squares(const LeastSquares& problem, bool guess_set, LeastSquaresResult& result);

// Solves a x = b for symmetric positive definite a.
Vec6 solve_symmetric(const Mat6& a, const Vec6& b);

}  // namespace jetselect::detail
