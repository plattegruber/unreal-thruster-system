#include "least_squares.h"

#include <cmath>

namespace jetselect::detail {
namespace {

// Far above what is ever needed: tens are typical from a cold start, one or two when warm.
constexpr int iteration_limit = 200;

Vec6 multiply(const Mat6& a, const Vec6& v) {
    Vec6 out{};
    for (std::size_t r = 0; r < 6; ++r) out[r] = dot6(a[r], v);
    return out;
}

// x and the working set that belong to `result.multipliers`, and the dual gradient there.
// Also says whether the working set changed and how far x moved, squared.
Vec6 evaluate(const LeastSquares& p, Values& unclamped, LeastSquaresResult& result,
              bool& set_changed, double& moved) {
    set_changed = false;
    moved = 0;
    Vec6 achieved{};
    for (std::size_t i = 0; i < p.count; ++i) {
        const double z = p.center[i] + dot6(p.column[i], result.multipliers);
        const std::int8_t at = z <= p.lower[i]   ? std::int8_t{-1}
                               : z >= p.upper[i] ? std::int8_t{1}
                                                 : std::int8_t{0};
        const double x = at < 0 ? p.lower[i] : at > 0 ? p.upper[i] : z;
        set_changed = set_changed || at != result.set[i];
        moved += (x - result.x[i]) * (x - result.x[i]);
        unclamped[i] = z;
        result.set[i] = at;
        result.x[i] = x;
        for (std::size_t r = 0; r < 6; ++r) achieved[r] += p.column[i][r] * x;
    }
    result.achieved = achieved;
    Vec6 gradient = multiply(p.softness, result.multipliers);
    for (std::size_t r = 0; r < 6; ++r) gradient[r] += achieved[r] - p.target[r];
    return gradient;
}

// softness + A_free A_free'
Mat6 curvature(const LeastSquares& p, const WorkingSet& set) {
    Mat6 h = p.softness;
    for (std::size_t i = 0; i < p.count; ++i) {
        if (set[i] != 0) continue;
        const Vec6& a = p.column[i];
        for (std::size_t r = 0; r < 6; ++r) {
            for (std::size_t c = 0; c <= r; ++c) h[r][c] += a[r] * a[c];
        }
    }
    return h;
}

// The multipliers that would be right if `set` were the final working set.
Vec6 multipliers_from_set(const LeastSquares& p, const WorkingSet& set) {
    Vec6 rhs = p.target;
    for (std::size_t i = 0; i < p.count; ++i) {
        const double x = set[i] < 0 ? p.lower[i] : set[i] > 0 ? p.upper[i] : p.center[i];
        for (std::size_t r = 0; r < 6; ++r) rhs[r] -= p.column[i][r] * x;
    }
    return solve_symmetric(curvature(p, set), rhs);
}

// The Newton step for the present working set. A thruster exactly on the edge between free
// and bound counts as whichever the step makes of it; taking the other side would send the
// step straight into the edge, and the search would never get away from there. On return
// result.set is the set that the step was computed for.
Vec6 newton_step(const LeastSquares& p, const Values& unclamped, const Vec6& gradient,
                 LeastSquaresResult& result) {
    const double reach = std::sqrt(dot6(result.multipliers, result.multipliers));
    // Where thruster i sits: -1 or 1 on the edge of that bound, 0 on neither.
    const auto edge = [&](std::size_t i) {
        if (!(p.upper[i] > p.lower[i])) return std::int8_t{0};
        const double rounding = 1e-14 * (std::abs(p.center[i]) + reach);
        const bool at_lower = std::abs(unclamped[i] - p.lower[i]) <= rounding;
        const bool at_upper = std::abs(unclamped[i] - p.upper[i]) <= rounding;
        if (at_lower == at_upper) return std::int8_t{0};
        return at_lower ? std::int8_t{-1} : std::int8_t{1};
    };
    const auto step_for_set = [&] {
        Vec6 step = solve_symmetric(curvature(p, result.set), gradient);
        for (double& s : step) s = -s;
        return step;
    };

    for (int attempt = 0; attempt < 8; ++attempt) {
        const Vec6 step = step_for_set();
        bool changed = false;
        for (std::size_t i = 0; i < p.count; ++i) {
            const std::int8_t side = edge(i);
            if (side == 0) continue;
            const double rate = dot6(p.column[i], step);
            const std::int8_t now = side * rate < 0 ? std::int8_t{0} : side;
            changed = changed || now != result.set[i];
            result.set[i] = now;
        }
        if (!changed) return step;
    }
    // Going round in circles. Counting all of them as free gives a step that is too careful
    // rather than too bold, so it always leads down.
    for (std::size_t i = 0; i < p.count; ++i) {
        if (edge(i) != 0) result.set[i] = 0;
    }
    return step_for_set();
}

// How far to go along `step`: the minimum of a convex, piecewise quadratic function of one
// variable, whose slope at 0 is -decrement.
double line_search(const LeastSquares& p, const Values& unclamped, const Vec6& multipliers,
                   const Vec6& step, double decrement) {
    Values rate;
    for (std::size_t i = 0; i < p.count; ++i) rate[i] = dot6(p.column[i], step);
    const Vec6 soft_step = multiply(p.softness, step);
    const double soft_curvature = dot6(step, soft_step);
    const double base = dot6(multipliers, soft_step) - dot6(p.target, step);

    const auto slope = [&](double t) {
        double sum = base + t * soft_curvature;
        for (std::size_t i = 0; i < p.count; ++i) {
            sum += rate[i] * clamp_to(unclamped[i] + t * rate[i], p.lower[i], p.upper[i]);
        }
        return sum;
    };

    // Stopping short of the minimum is harmless. Going past it is not, unless by a hair.
    const auto good_enough = [&](double at_slope) {
        return at_slope >= -1e-3 * decrement && at_slope <= 1e-9 * decrement;
    };
    double low = 0, low_slope = -decrement;
    double high = 1, high_slope = slope(1);
    for (int i = 0; i < 60 && high_slope < -0.1 * decrement; ++i) {
        low = high;
        low_slope = high_slope;
        high *= 2;
        high_slope = slope(high);
    }
    if (high_slope <= 1e-9 * decrement) return high;

    // False position, with bisection every third time so that it cannot stall.
    for (int i = 0; i < 60; ++i) {
        const double share = i % 3 == 2 ? 0.5 : low_slope / (low_slope - high_slope);
        const double t = low + share * (high - low);
        const double s = slope(t);
        if (good_enough(s)) return t;
        if (s < 0) {
            low = t;
            low_slope = s;
        } else {
            high = t;
            high_slope = s;
        }
    }
    return low > 0 ? low : high;
}

}  // namespace

Vec6 solve_symmetric(const Mat6& a, const Vec6& b) {
    // Scaled to a unit diagonal, then Cholesky.
    Vec6 scale{};
    for (std::size_t i = 0; i < 6; ++i) scale[i] = a[i][i] > 0 ? 1 / std::sqrt(a[i][i]) : 0;
    Mat6 l{};
    Vec6 y{};
    for (std::size_t i = 0; i < 6; ++i) {
        for (std::size_t j = 0; j <= i; ++j) {
            double sum = a[i][j] * scale[i] * scale[j];
            for (std::size_t k = 0; k < j; ++k) sum -= l[i][k] * l[j][k];
            if (i == j) {
                l[i][i] = std::sqrt(larger(sum, 1e-15));
            } else {
                l[i][j] = sum / l[j][j];
            }
        }
        double sum = b[i] * scale[i];
        for (std::size_t k = 0; k < i; ++k) sum -= l[i][k] * y[k];
        y[i] = sum / l[i][i];
    }
    Vec6 x{};
    for (std::size_t i = 6; i-- > 0;) {
        double sum = y[i];
        for (std::size_t k = i + 1; k < 6; ++k) sum -= l[k][i] * x[k];
        x[i] = sum / l[i][i];
    }
    for (std::size_t i = 0; i < 6; ++i) x[i] *= scale[i];
    return x;
}

void solve_least_squares(const LeastSquares& p, bool guess_set, LeastSquaresResult& result) {
    result.converged = false;
    result.iterations = 0;
    if (guess_set) {
        result.multipliers = multipliers_from_set(p, result.set);
        ++result.iterations;
    }

    bool set_changed = false;
    bool took_full_step = guess_set;
    Values unclamped;
    double moved = 0;
    Vec6 gradient = evaluate(p, unclamped, result, set_changed, moved);
    double smallest_decrement = infinity;
    int no_progress = 0;

    while (true) {
        // The function is quadratic while the working set stays the same, and a full step
        // goes to the bottom of it.
        if (took_full_step && !set_changed) {
            result.converged = true;
            return;
        }
        if (result.iterations >= iteration_limit) return;

        const Vec6 step = newton_step(p, unclamped, gradient, result);
        ++result.iterations;

        // Twice the distance to the minimum, in units of |x|^2. It need not reach zero:
        // thrusters that sit exactly on a bound may flicker between sets for ever over
        // rounding errors. When it stops shrinking and x stands still, that is the answer.
        const double decrement = -dot6(gradient, step);
        double size = 0;
        for (std::size_t i = 0; i < p.count; ++i) size += result.x[i] * result.x[i];
        const double objective = std::abs(dot6(p.target, result.multipliers));
        if (!(decrement > 1e-26 * size + 1e-30 * objective)) {
            result.converged = true;
            return;
        }
        if (decrement < 0.5 * smallest_decrement) {
            smallest_decrement = decrement;
            no_progress = 0;
        } else if (++no_progress > 2 &&
                   decrement <= 1e-10 * size + 1e-15 * objective &&
                   moved <= 1e-14 * size +
                                1e-27 * dot6(result.multipliers, result.multipliers)) {
            result.converged = true;
            return;
        }

        const double t = line_search(p, unclamped, result.multipliers, step, decrement);
        for (std::size_t r = 0; r < 6; ++r) result.multipliers[r] += t * step[r];
        took_full_step = t == 1.0;
        gradient = evaluate(p, unclamped, result, set_changed, moved);
    }
}

}  // namespace jetselect::detail
