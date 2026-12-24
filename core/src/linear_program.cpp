#include "linear_program.h"

#include <cmath>
#include <utility>

namespace jetselect::detail {
namespace {

// Relative to rows and columns that have been scaled to order one. Thruster directions that have
// been through single precision are off by up to 1e-7, so a target right on the edge of what is
// possible may miss it by as much.
constexpr double feasibility_tolerance = 3e-7;
constexpr double cost_tolerance = 1e-10;
// An effect on another column that comes to less than this share of the entering one's own is such
// an error too, and left out. A basis that relies on two of those cannot be inverted.
constexpr double negligible = 3e-7;

constexpr std::size_t nothing = static_cast<std::size_t>(-1);

// The simplex method in its textbook form. The basis is six columns; it is inverted afresh
// at every pivot, which for six rows costs little and leaves no error to accumulate.
struct Simplex {
    std::size_t count = 0;  // columns, not counting the six artificial ones after them
    std::array<Vec6, max_columns + 6> column{};
    std::array<double, max_columns + 6> cost{};
    std::array<double, max_columns + 6> upper{};
    std::array<bool, max_columns + 6> at_upper{};
    std::array<bool, max_columns + 6> in_basis{};
    Vec6 target{};
    std::array<double, max_columns + 6> size{};  // of each column before the rows were scaled
    double largest_cost = 1;

    std::array<std::size_t, 6> basis{};
    Mat6 inverse{};
    Vec6 value{};  // of the basic columns
    Vec6 price{};  // of the rows
    int iterations = 0;

    bool invert_basis() {
        Mat6 a{};
        inverse = {};
        for (std::size_t r = 0; r < 6; ++r) {
            for (std::size_t c = 0; c < 6; ++c) a[r][c] = column[basis[c]][r];
            inverse[r][r] = 1;
        }
        for (std::size_t k = 0; k < 6; ++k) {
            std::size_t best = k;
            for (std::size_t r = k + 1; r < 6; ++r) {
                if (std::abs(a[r][k]) > std::abs(a[best][k])) best = r;
            }
            if (!(std::abs(a[best][k]) > 1e-18)) return false;
            std::swap(a[k], a[best]);
            std::swap(inverse[k], inverse[best]);
            const double scale = 1 / a[k][k];
            for (std::size_t c = 0; c < 6; ++c) {
                a[k][c] *= scale;
                inverse[k][c] *= scale;
            }
            for (std::size_t r = 0; r < 6; ++r) {
                if (r == k || a[r][k] == 0) continue;
                const double factor = a[r][k];
                for (std::size_t c = 0; c < 6; ++c) {
                    a[r][c] -= factor * a[k][c];
                    inverse[r][c] -= factor * inverse[k][c];
                }
            }
        }
        return true;
    }

    bool refresh() {
        if (!invert_basis()) return false;
        Vec6 rest = target;
        for (std::size_t j = 0; j < count + 6; ++j) {
            if (in_basis[j] || !at_upper[j]) continue;
            for (std::size_t r = 0; r < 6; ++r) rest[r] -= upper[j] * column[j][r];
        }
        price = {};
        for (std::size_t k = 0; k < 6; ++k) {
            // Only rounding error takes a value out of its bounds. Move the target along with it.
            // Left out instead, a column with next to no effect on this one could later enter for
            // it and take a billion times as much of the error.
            const double exact = dot6(inverse[k], rest);
            value[k] = clamp_to(exact, 0, upper[basis[k]]);
            for (std::size_t r = 0; r < 6; ++r) {
                target[r] -= (exact - value[k]) * column[basis[k]][r];
            }
            for (std::size_t r = 0; r < 6; ++r) price[r] += cost[basis[k]] * inverse[k][r];
        }
        return true;
    }

    double reduced_cost(std::size_t j) const { return cost[j] - dot6(price, column[j]); }

    // The column whose entry lowers the cost fastest. With `first` set, any column that
    // lowers it: slower, but together with the matching rule in leaving() it cannot cycle.
    std::size_t entering(bool first) const {
        std::size_t best = nothing;
        double best_gain = 0;
        for (std::size_t j = 0; j < count; ++j) {
            if (in_basis[j] || upper[j] <= 0) continue;
            const double d = reduced_cost(j);
            const double gain = at_upper[j] ? d : -d;
            if (!(gain > best_gain)) continue;
            // Rounding error scales with the terms that make up the difference.
            double magnitude = std::abs(cost[j]) + 1e-4 * largest_cost;
            for (std::size_t r = 0; r < 6; ++r) magnitude += std::abs(price[r] * column[j][r]);
            if (gain > cost_tolerance * magnitude) {
                best = j;
                best_gain = gain;
                if (first) return best;
            }
        }
        return best;
    }

    // Runs until the cost cannot be lowered. Returns false if stopped by `limit`.
    bool minimise(int limit) {
        int stalled = 0;
        while (refresh()) {
            const bool careful = stalled > 12;
            const std::size_t enter = entering(careful);
            if (enter == nothing) return true;
            if (iterations >= limit) return false;
            ++iterations;

            // Moving `enter` off its bound changes the basic values at these rates.
            const double sign = at_upper[enter] ? 1 : -1;
            Vec6 rate{};
            for (std::size_t k = 0; k < 6; ++k) {
                rate[k] = sign * dot6(inverse[k], column[enter]);
                if (std::abs(rate[k]) * size[basis[k]] <= negligible * size[enter]) rate[k] = 0;
            }

            // How far it can go before each of them hits a bound. The rule against cycling
            // depends on recognising ties, which rounding error would otherwise break.
            Vec6 reach{};
            double distance = infinity;
            for (std::size_t k = 0; k < 6; ++k) {
                if (rate[k] == 0) continue;
                double room = rate[k] < 0 ? value[k] : upper[basis[k]] - value[k];
                if (room < (careful ? 1e-11 : 0)) room = 0;
                reach[k] = room / std::abs(rate[k]);
                distance = smaller(distance, reach[k]);
            }
            // Among ties, the biggest pivot is the most accurate.
            std::size_t leave = nothing;
            for (std::size_t k = 0; k < 6; ++k) {
                if (rate[k] == 0) continue;
                if (reach[k] > distance * (1 + 1e-12)) continue;
                if (leave == nothing ||
                    (careful ? basis[k] < basis[leave]
                             : std::abs(rate[k]) > std::abs(rate[leave]))) {
                    leave = k;
                }
            }

            if (upper[enter] <= distance) {  // it reaches its own other bound first
                if (!(upper[enter] < infinity)) return false;
                at_upper[enter] = !at_upper[enter];
                stalled = 0;
                continue;
            }
            if (leave == nothing) return false;
            const double saved = distance * std::abs(reduced_cost(enter));
            stalled = saved > 1e-10 * largest_cost ? 0 : stalled + 1;

            const std::size_t out = basis[leave];
            in_basis[out] = false;
            at_upper[out] = rate[leave] > 0;
            basis[leave] = enter;
            in_basis[enter] = true;
            at_upper[enter] = false;
        }
        return false;
    }
};

}  // namespace

void solve_linear(const LinearProgram& p, LinearResult& result) {
    result = {};
    Simplex s;
    s.count = p.count;

    // Rows to a largest entry of one.
    Vec6 row_scale{};
    for (std::size_t j = 0; j < p.count; ++j) {
        for (std::size_t r = 0; r < 6; ++r) {
            row_scale[r] = larger(row_scale[r], std::abs(p.column[j][r]));
        }
    }
    for (std::size_t r = 0; r < 6; ++r) {
        row_scale[r] = row_scale[r] > 0 ? 1 / row_scale[r] : 1;
        s.target[r] = p.target[r] * row_scale[r];
    }
    for (std::size_t j = 0; j < p.count; ++j) {
        for (std::size_t r = 0; r < 6; ++r) s.column[j][r] = p.column[j][r] * row_scale[r];
        s.upper[j] = p.upper[j];
        s.size[j] = std::sqrt(dot6(p.column[j], p.column[j]));
    }

    // First make the equations hold: start from six artificial columns that satisfy them
    // on their own, and minimise how much of those is left.
    double target_size = 0;
    for (std::size_t k = 0; k < 6; ++k) {
        const std::size_t j = p.count + k;
        s.column[j][k] = s.target[k] < 0 ? -1 : 1;
        s.cost[j] = 1;
        s.upper[j] = infinity;
        s.size[j] = 1 / row_scale[k];
        s.basis[k] = j;
        s.in_basis[j] = true;
        target_size = larger(target_size, std::abs(s.target[k]));
    }
    const int limit = 100 + 20 * static_cast<int>(p.count);
    if (target_size > 0) s.minimise(limit);

    double missing = 0;
    for (std::size_t k = 0; k < 6; ++k) {
        if (s.basis[k] >= p.count) missing += s.value[k];
    }
    result.iterations = s.iterations;
    result.feasible = missing <= feasibility_tolerance * larger(target_size, 1e-300);
    if (!result.feasible) return;

    // Then hold the artificial columns at zero, and optimise.
    for (std::size_t k = 0; k < 6; ++k) {
        const std::size_t j = p.count + k;
        s.cost[j] = 0;
        s.upper[j] = 0;
    }
    s.largest_cost = 0;
    for (std::size_t j = 0; j < p.count; ++j) {
        s.cost[j] = p.cost[j];
        s.largest_cost = larger(s.largest_cost, std::abs(p.cost[j]));
    }
    result.optimal = s.minimise(limit + s.iterations);
    result.iterations = s.iterations;

    for (std::size_t j = 0; j < p.count; ++j) {
        result.x[j] = s.at_upper[j] ? s.upper[j] : 0;
        result.reduced_cost[j] = s.reduced_cost(j);
    }
    for (std::size_t k = 0; k < 6; ++k) {
        if (s.basis[k] < p.count) result.x[s.basis[k]] = s.value[k];
    }
}

}  // namespace jetselect::detail
