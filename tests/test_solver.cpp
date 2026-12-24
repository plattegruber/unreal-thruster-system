// The solvers on their own, checked against the conditions that define an optimum.
#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>

#include "closest.h"
#include "least_squares.h"
#include "linear_program.h"
#include "random_ships.h"

using namespace test;
using namespace jetselect::detail;
using Catch::Approx;

// Columns of every awkward kind: parallel, duplicated, dependent, tiny, zero.
static LeastSquares random_least_squares(Random& random) {
    LeastSquares p;
    p.count = static_cast<std::size_t>(1 + random.below(60));
    const int rank = 1 + random.below(6);
    for (std::size_t i = 0; i < p.count; ++i) {
        const int kind = random.below(6);
        if (i > 0 && kind == 0) {
            p.column[i] = p.column[i - 1];
        } else if (i > 0 && kind == 1) {
            for (std::size_t r = 0; r < 6; ++r) p.column[i][r] = -2 * p.column[i - 1][r];
        } else if (kind > 2 || random.below(5) > 0) {
            for (std::size_t r = 0; r < static_cast<std::size_t>(rank); ++r) {
                p.column[i][r] = kind == 2 ? random.below(3) - 1 : random.between(-1, 1);
            }
        }
        p.lower[i] = random.below(3) == 0 ? random.between(-1, 0) : 0;
        p.upper[i] = random.below(8) == 0 ? p.lower[i] : random.between(0, 2);
        p.center[i] = random.below(2) == 0 ? 0 : random.between(-1, 2);
    }
    const double size = random.power_of_ten(-3, 1);
    for (double& t : p.target) t = random.between(-1, 1) * size;
    const double soft = random.power_of_ten(-8, 0);
    for (std::size_t r = 0; r < 6; ++r) p.softness[r][r] = soft;
    return p;
}

TEST_CASE("least squares: the answer satisfies the conditions for an optimum") {
    int most = 0;
    for (int i = 0; i < 20'000; ++i) {
        INFO("problem " << i);
        Random random(100u + static_cast<unsigned>(i));
        const LeastSquares p = random_least_squares(random);
        LeastSquaresResult result;
        solve_least_squares(p, false, result);
        REQUIRE(result.converged);
        most = std::max(most, result.iterations);

        // With m = (target - A x) / softness, x is optimal exactly if every x_i is
        // center_i + A_i . m, clamped to its bounds. The solver returns m. Check that it is
        // what it should be (multiplied out, since dividing would only magnify rounding
        // errors), and that x follows from it.
        double size = 1;
        for (const double m : result.multipliers) size = std::fmax(size, std::abs(m));
        for (std::size_t r = 0; r < 6; ++r) {
            double left = p.target[r];
            for (std::size_t j = 0; j < p.count; ++j) left -= p.column[j][r] * result.x[j];
            // Thrusts are sums of multipliers, so they cannot be finer than those allow.
            if (std::abs(left - p.softness[r][r] * result.multipliers[r]) > 1e-12 * size) {
                FAIL("multiplier " << r);
            }
        }
        for (std::size_t j = 0; j < p.count; ++j) {
            double x = p.center[j];
            for (std::size_t r = 0; r < 6; ++r) x += p.column[j][r] * result.multipliers[r];
            x = std::fmin(std::fmax(x, p.lower[j]), p.upper[j]);
            if (std::abs(result.x[j] - x) > 1e-13 * size) FAIL("thruster " << j);
            if (result.x[j] < p.lower[j] || result.x[j] > p.upper[j]) FAIL("out of bounds");
        }
    }
    CHECK(most <= 60);
}

TEST_CASE("least squares: any starting point leads to the same answer") {
    for (int i = 0; i < 3000; ++i) {
        INFO("problem " << i);
        Random random(50'000u + static_cast<unsigned>(i));
        const LeastSquares p = random_least_squares(random);
        LeastSquaresResult cold, warm;
        solve_least_squares(p, false, cold);
        for (std::int8_t& s : warm.set) s = static_cast<std::int8_t>(random.below(3) - 1);
        solve_least_squares(p, true, warm);
        REQUIRE(warm.converged);
        for (std::size_t j = 0; j < p.count; ++j) {
            if (std::abs(cold.x[j] - warm.x[j]) > 1e-6) FAIL("differs at " << j);
        }
    }
}

TEST_CASE("closest point: nothing within the bounds would bring it closer") {
    int most = 0;
    for (int i = 0; i < 20'000; ++i) {
        INFO("problem " << i);
        Random random(400'000u + static_cast<unsigned>(i));
        const LeastSquares source = random_least_squares(random);
        ClosestProblem p;
        p.count = source.count;
        p.target = source.target;
        ClosestResult r;
        // Axes of very different strength, and thrusters of very different size.
        Vec6 strength;
        for (double& s : strength) s = random.power_of_ten(-7, 0);
        for (std::size_t k = 0; k < p.count; ++k) {
            const double size = random.power_of_ten(-3, 0);
            for (std::size_t row = 0; row < 6; ++row) {
                p.column[k][row] = source.column[k][row] * strength[row] * size;
            }
            p.lower[k] = source.lower[k];
            p.upper[k] = source.upper[k];
            r.x[k] = p.lower[k] + (p.upper[k] - p.lower[k]) * 0.5 * random.below(3);
        }
        for (std::size_t row = 0; row < 6; ++row) p.target[row] *= strength[row];
        find_closest(p, r);
        REQUIRE(r.converged);
        most = std::max(most, r.iterations);

        Vec6 left = p.target;
        double terms = std::sqrt(dot6(left, left));
        for (std::size_t k = 0; k < p.count; ++k) {
            terms += std::sqrt(dot6(p.column[k], p.column[k])) * std::abs(r.x[k]);
            for (std::size_t row = 0; row < 6; ++row) left[row] -= p.column[k][row] * r.x[k];
        }
        for (std::size_t k = 0; k < p.count; ++k) {
            if (r.x[k] < p.lower[k] || r.x[k] > p.upper[k]) FAIL_CHECK("out of bounds");
            const double pull = dot6(p.column[k], left);
            const double room = pull > 0 ? p.upper[k] - r.x[k] : r.x[k] - p.lower[k];
            const double size = std::sqrt(dot6(p.column[k], p.column[k]));
            const double rounding = 1e-7 * std::sqrt(dot6(left, left)) + 1e-13 * terms;
            if (std::abs(pull) > size * rounding && room > 1e-7) {
                FAIL_CHECK("thruster " << k << " could bring it closer");
            }
        }
    }
    CHECK(most < 1000);
}

TEST_CASE("symmetric solve") {
    Mat6 a{};
    for (std::size_t r = 0; r < 6; ++r) {
        for (std::size_t c = 0; c < 6; ++c) a[r][c] = r == c ? 10.0 + static_cast<double>(r) : 1;
    }
    const Vec6 expected{1, -2, 3, -4, 5, -6};
    Vec6 b{};
    for (std::size_t r = 0; r < 6; ++r) b[r] = dot6(a[r], expected);
    const Vec6 x = solve_symmetric(a, b);
    for (std::size_t r = 0; r < 6; ++r) CHECK(x[r] == Approx(expected[r]));
}

TEST_CASE("linear program: a small one by hand") {
    // Make 3 units on row 0 from: a cheap column with little room, a dear one, and one that
    // pulls the other way.
    LinearProgram p;
    p.count = 3;
    p.column[0] = {1};
    p.column[1] = {1};
    p.column[2] = {-1};
    p.cost = {1, 5, 1};
    p.upper = {2, 10, 10};
    p.target = {3};
    LinearResult r;
    solve_linear(p, r);
    REQUIRE(r.optimal);
    CHECK(r.x[0] == Approx(2));
    CHECK(r.x[1] == Approx(1));
    CHECK(r.x[2] == 0);
    CHECK(r.reduced_cost[0] == Approx(-4));
    CHECK(r.reduced_cost[2] == Approx(6));

    p.target = {13};
    solve_linear(p, r);
    CHECK_FALSE(r.feasible);
    p.target = {0, 1};
    solve_linear(p, r);
    CHECK_FALSE(r.feasible);
}

TEST_CASE("linear program: feasible, optimal and quick on degenerate problems") {
    int most = 0;
    for (int i = 0; i < 20'000; ++i) {
        INFO("problem " << i);
        Random random(200'000u + static_cast<unsigned>(i));
        const LeastSquares source = random_least_squares(random);
        LinearProgram p;
        p.count = source.count;
        p.column = {};
        std::array<double, max_columns> made{};
        for (std::size_t j = 0; j < p.count; ++j) {
            p.column[j] = source.column[j];
            p.upper[j] = source.upper[j] > source.lower[j] ? 1 : 0;
            p.cost[j] = random.below(2) == 0 ? 1 : random.between(0, 1);
            made[j] = p.upper[j] * 0.5 * random.below(3);  // many at a bound
            for (std::size_t r = 0; r < 6; ++r) p.target[r] += p.column[j][r] * made[j];
        }
        LinearResult result;
        solve_linear(p, result);
        REQUIRE(result.feasible);
        REQUIRE(result.optimal);
        most = std::max(most, result.iterations);

        Vec6 left = p.target;
        double cost = 0, reference = 0;
        for (std::size_t j = 0; j < p.count; ++j) {
            const double x = result.x[j], d = result.reduced_cost[j];
            if (x < 0 || x > p.upper[j]) FAIL("out of bounds");
            // Optimal if no thruster off its bound would rather be on it, or the reverse.
            if (p.upper[j] > 0 && x < p.upper[j] - 1e-9 && d < -1e-8) FAIL("should grow " << d);
            if (x > 1e-9 && d > 1e-8) FAIL("should shrink " << d);
            for (std::size_t r = 0; r < 6; ++r) left[r] -= p.column[j][r] * x;
            cost += p.cost[j] * x;
            reference += p.cost[j] * made[j];
        }
        for (const double l : left) {
            if (std::abs(l) > 1e-8) FAIL("equation off by " << l);
        }
        if (cost > reference + 1e-8) FAIL("not the cheapest");
    }
    CHECK(most <= 200);
}
