#include "closest.h"

#include <cmath>
#include <utility>

namespace jetselect::detail {
namespace {

// At most three rows are held and at most six followed, so with one more on its way in there
// are never more than this many thrusters in use at a time.
constexpr std::size_t most_in_use = 7;

// Layout sees to it that thrusters have at least a millionth of their thrust along anything that
// matters. A direction in which one has less than this of what it has in all is rounding error,
// which is 1e-7 if the directions of the thrusters have been through single precision.
constexpr double just_noise = 2e-7;
// Thrusters that differ by less than this can still hold a row, but not with a steady hand.
constexpr double shaky = 1e-4;
// How much more of a thruster must gain, next to its size, for it to be moved. Directions in single
// precision offer many gains of 1e-7. Now and then the walk leans on thrusters that can hardly keep
// the held rows right to have one of those, and falls. Then it tries again without them.
constexpr double any_gain = 1e-11;
constexpr double real_gain = 1e-6;
// How far the held rows may end up from where they were. Each is of unit length.
constexpr double most_slip = 2e-7;

using Small = std::array<double, most_in_use>;
using SmallMatrix = std::array<Small, most_in_use + 6>;  // of columns

// Householder's method: turns the columns of `a` (`rows` long) into an upper triangle, and turns
// the columns of `also` along with them. It does not matter if some are tiny next to others.
struct Triangle {
    SmallMatrix column{};
    std::size_t count = 0;
    bool sound = true;  // no column is a combination of those before it
};

Triangle make_triangle(SmallMatrix a, std::size_t count, std::size_t rows, SmallMatrix& also,
                       std::size_t also_count) {
    Triangle t;
    t.count = count;
    for (std::size_t k = 0; k < count; ++k) {
        double whole = 0, below = 0;
        for (std::size_t r = 0; r < rows; ++r) whole = std::hypot(whole, a[k][r]);
        for (std::size_t r = k; r < rows; ++r) below = std::hypot(below, a[k][r]);
        if (k >= rows || !(below > just_noise * whole)) {
            t.sound = false;
            return t;
        }
        Small v{};
        for (std::size_t r = k; r < rows; ++r) v[r] = a[k][r] / below;
        v[k] += v[k] < 0 ? -1 : 1;
        const double scale = 1 / std::abs(v[k]);  // 2 / |v|^2
        const auto reflect = [&](Small& c) {
            double along = 0;
            for (std::size_t r = k; r < rows; ++r) along += v[r] * c[r];
            for (std::size_t r = k; r < rows; ++r) c[r] -= scale * along * v[r];
        };
        for (std::size_t j = k; j < count; ++j) reflect(a[j]);
        for (std::size_t j = 0; j < also_count; ++j) reflect(also[j]);
    }
    t.column = a;
    return t;
}

// Solves R x = b, or its transpose.
Small solve_triangle(const Triangle& t, const Small& b) {
    Small x{};
    for (std::size_t k = t.count; k-- > 0;) {
        double sum = b[k];
        for (std::size_t j = k + 1; j < t.count; ++j) sum -= t.column[j][k] * x[j];
        x[k] = sum / t.column[k][k];
    }
    return x;
}
Small solve_transposed(const Triangle& t, const Small& b) {
    Small x{};
    for (std::size_t k = 0; k < t.count; ++k) {
        double sum = b[k];
        for (std::size_t j = 0; j < k; ++j) sum -= t.column[k][j] * x[j];
        x[k] = sum / t.column[k][k];
    }
    return x;
}

// x is measured from `lower`, in units of the range of each thruster, so that all are alike.
struct Walk {
    std::size_t count = 0;
    std::array<Vec6, max_ways> column{};               // the rows to follow; others zero
    ColumnValues size{};                                          // of the column
    ColumnValues whole{};                                         // of all its rows, held or not
    std::array<std::array<double, 3>, max_ways> held{};  // as orthonormal rows
    std::size_t held_count = 0;
    std::array<bool, max_ways> no_grip{};  // on the held rows, but for rounding error
    Vec6 target{};
    std::array<double, 3> held_value{};
    ColumnValues low{}, high{}, x{};
    std::array<bool, max_ways> moves{};
    std::array<bool, max_ways> in_use{};
    std::array<std::size_t, most_in_use> used{};
    std::size_t used_count = 0;

    Vec6 left{};                   // of the target
    double rounding = 0;           // in each of those
    Small slip{};                  // of the held rows
    std::array<double, 3> price{};  // of the held rows
    double least_gain = any_gain;
    int iterations = 0;

    void use(std::size_t i) {
        in_use[i] = true;
        used[used_count++] = i;
    }
    void stop_using(std::size_t place) {
        in_use[used[place]] = false;
        --used_count;
        for (std::size_t k = place; k < used_count; ++k) used[k] = used[k + 1];
    }

    void measure() {
        left = target;
        for (std::size_t r = 0; r < held_count; ++r) slip[r] = held_value[r];
        double largest = 0;
        for (std::size_t r = 0; r < 6; ++r) largest = larger(largest, std::abs(target[r]));
        for (std::size_t i = 0; i < count; ++i) {
            for (std::size_t r = 0; r < 6; ++r) {
                const double part = column[i][r] * x[i];
                left[r] -= part;
                largest = larger(largest, std::abs(part));
            }
            for (std::size_t r = 0; r < held_count; ++r) slip[r] -= held[i][r] * x[i];
        }
        rounding = 1e-15 * largest;
    }

    // Moves the thrusters in use, without looking at the others.
    void move(const Small& step, double share) {
        for (std::size_t k = 0; k < used_count; ++k) {
            const std::size_t i = used[k];
            const double change = share * step[k];
            x[i] += change;
            for (std::size_t r = 0; r < 6; ++r) left[r] -= column[i][r] * change;
            for (std::size_t r = 0; r < held_count; ++r) slip[r] -= held[i][r] * change;
        }
    }

    // Finds `held` from the rows from `first` on. Rows that depend on each other or on the choice
    // of axes are turned into ones that do not, each of unit length over all thrusters.
    void hold(const ClosestProblem& p, const ColumnValues& range, std::size_t first) {
        std::array<ColumnValues, 3> row{};
        for (std::size_t i = 0; i < count; ++i) {
            if (!moves[i]) continue;
            for (std::size_t k = 0; k < 3; ++k) row[k][i] = p.column[i][first + k] * range[i];
            no_grip[i] = half_length(p.column[i], first) * range[i] < 1e-6 * whole[i];
        }
        std::array<bool, 3> done{};
        while (held_count < 3) {
            // Next the one that some thruster has the best grip on, compared to what else that
            // thruster does. Rows in which there is only rounding error are left out.
            std::size_t best = 3;
            double best_grip = just_noise;
            for (std::size_t k = 0; k < 3; ++k) {
                for (std::size_t i = 0; i < count && !done[k]; ++i) {
                    if (std::abs(row[k][i]) > best_grip * whole[i]) {
                        best = k;
                        best_grip = std::abs(row[k][i]) / whole[i];
                    }
                }
            }
            if (best == 3) return;
            done[best] = true;
            double sum = 0;
            for (std::size_t i = 0; i < count; ++i) sum += row[best][i] * row[best][i];
            for (std::size_t i = 0; i < count; ++i) {
                row[best][i] /= std::sqrt(sum);
                held[i][held_count] = row[best][i];
            }
            ++held_count;
            for (std::size_t k = 0; k < 3; ++k) {
                for (int pass = 0; pass < 2 && !done[k]; ++pass) {
                    double along = 0;
                    for (std::size_t i = 0; i < count; ++i) along += row[k][i] * row[best][i];
                    for (std::size_t i = 0; i < count; ++i) row[k][i] -= along * row[best][i];
                }
            }
        }
    }

    // Lets thrusters go up to this far beyond their bounds, each a bit different.
    void set_bounds(const ClosestProblem& p, double room) {
        for (std::size_t i = 0; i < count; ++i) {
            const double some = static_cast<double>(i) * 0.6180339887498949;
            const double own = moves[i] ? 0.5 * room * (1 + some - std::floor(some)) : 0;
            low[i] = p.lower[i] > -infinity ? -own : -infinity;
            high[i] = p.upper[i] < infinity ? (moves[i] ? 1 + own : 0) : infinity;
        }
    }

    // Holding takes as many thrusters as there are rows. Any will do that do not depend on each
    // other; the ones that differ most are the most accurate.
    void start_holding() {
        auto rest = held;
        for (std::size_t k = 0; k < held_count; ++k) {
            const auto rest_size = [&](std::size_t i) {
                return rest[i][0] * rest[i][0] + rest[i][1] * rest[i][1] + rest[i][2] * rest[i][2];
            };
            std::size_t best = 0;
            for (std::size_t i = 1; i < count; ++i) {
                if (rest_size(i) > rest_size(best)) best = i;
            }
            const std::array<double, 3> way = rest[best];
            const double length_squared = rest_size(best);
            if (!(length_squared > 0)) return;
            use(best);
            for (std::size_t i = 0; i < count; ++i) {
                double along = 0;
                for (std::size_t r = 0; r < 3; ++r) along += way[r] * rest[i][r];
                for (std::size_t r = 0; r < 3; ++r) rest[i][r] -= along / length_squared * way[r];
            }
            rest[best] = {};
        }
        for (std::size_t i = 0; i < count; ++i) {
            for (std::size_t r = 0; r < held_count; ++r) held_value[r] += held[i][r] * x[i];
        }
    }

    // The step for the thrusters in use that is best if none of them meets a bound, and the
    // price of the held rows there. Returns false if two of them do the same.
    bool best_step(Small& step) {
        // Turn the axes so that the first few put the held rows right and the others leave them
        // alone. The identity comes along to get back.
        SmallMatrix across{}, turned{};
        for (std::size_t k = 0; k < used_count; ++k) {
            for (std::size_t r = 0; r < held_count; ++r) across[r][k] = held[used[k]][r];
            for (std::size_t r = 0; r < 6; ++r) turned[r][k] = column[used[k]][r];
            turned[6 + k][k] = 1;
        }
        const Triangle holding =
            make_triangle(across, held_count, used_count, turned, 6 + used_count);
        if (!holding.sound) return false;

        const Small fixed = solve_transposed(holding, slip);

        const std::size_t free = used_count - held_count;
        SmallMatrix follow{}, rest{};
        for (std::size_t r = 0; r < 6; ++r) {
            rest[0][r] = left[r];
            for (std::size_t k = 0; k < held_count; ++k) rest[0][r] -= turned[r][k] * fixed[k];
            for (std::size_t k = 0; k < free; ++k) follow[k][r] = turned[r][held_count + k];
        }
        const Small aim = rest[0];
        const Triangle following = make_triangle(follow, free, 6, rest, 1);
        if (!following.sound) return false;
        const Small moved = solve_triangle(following, rest[0]);

        for (std::size_t k = 0; k < used_count; ++k) {
            step[k] = 0;
            for (std::size_t r = 0; r < used_count; ++r) {
                step[k] += turned[6 + k][r] * (r < held_count ? fixed[r] : moved[r - held_count]);
            }
        }

        Small pull{};
        for (std::size_t r = 0; r < 6; ++r) {
            double still_left = aim[r];
            for (std::size_t k = 0; k < free; ++k) still_left -= follow[k][r] * moved[k];
            for (std::size_t k = 0; k < held_count; ++k) pull[k] += turned[r][k] * still_left;
        }
        const Small prices = solve_triangle(holding, pull);
        for (std::size_t r = 0; r < held_count; ++r) price[r] = prices[r];
        return true;
    }

    // Whether the thrusters in use can put the held rows right without this one. For that they must
    // differ by at least this much in what they do to those rows.
    bool holds_without(std::size_t place, double least) const {
        std::array<std::array<double, 3>, most_in_use> way{};
        const auto dot = [](const std::array<double, 3>& a, const std::array<double, 3>& b) {
            return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        };
        for (std::size_t k = 0; k < used_count; ++k) {
            const auto& own = held[used[k]];
            const double length = std::sqrt(dot(own, own));
            if (k == place || no_grip[used[k]] || !(length > 0)) continue;
            for (std::size_t r = 0; r < 3; ++r) way[k][r] = own[r] / length;
        }
        for (std::size_t found = 0; found < held_count; ++found) {
            std::size_t best = 0;
            for (std::size_t k = 1; k < used_count; ++k) {
                if (dot(way[k], way[k]) > dot(way[best], way[best])) best = k;
            }
            const auto next = way[best];
            const double squared = dot(next, next);
            if (!(squared > least * least)) return false;
            for (auto& other : way) {
                const double along = dot(other, next) / squared;
                for (std::size_t r = 0; r < 3; ++r) other[r] -= along * next[r];
            }
        }
        return true;
    }

    // How fast the square of the distance would shrink with more of thruster i, and what of that
    // may be rounding error.
    struct Pull {
        double size = 0;
        double noise = 0;
    };
    Pull pull_on(std::size_t i) const {
        Pull pull;
        pull.noise = size[i] * (least_gain * std::sqrt(dot6(left, left)) + rounding);
        for (std::size_t r = 0; r < 6; ++r) pull.size += column[i][r] * left[r];
        for (std::size_t r = 0; r < held_count; ++r) {
            pull.size -= held[i][r] * price[r];
            pull.noise += 1e-12 * std::abs(held[i][r] * price[r]);
        }
        return pull;
    }
};

// Returns false if it did not get to the end, or lost hold of the held rows on the way.
bool walk(const ClosestProblem& p, double least_gain, ClosestResult& result) {
    Walk w;
    w.count = p.count;
    w.least_gain = least_gain;
    result.converged = false;
    ColumnValues range{}, base{};
    for (std::size_t r = p.first; r < p.last; ++r) w.target[r] = p.target[r];
    for (std::size_t i = 0; i < p.count; ++i) {
        const double span = p.upper[i] - p.lower[i];
        w.moves[i] = span > 0;
        range[i] = span > 0 && span < infinity ? span : 1;
        base[i] = p.lower[i] > -infinity ? p.lower[i] : 0;
        for (std::size_t r = p.first; r < p.last; ++r) {
            w.column[i][r] = p.column[i][r] * range[i];
            w.target[r] -= p.column[i][r] * base[i];
        }
        w.whole[i] = std::sqrt(dot6(p.column[i], p.column[i])) * range[i];
        w.size[i] = std::sqrt(dot6(w.column[i], w.column[i]));
        if (w.size[i] <= just_noise * w.whole[i]) w.column[i] = {};
        w.x[i] = (result.x[i] - base[i]) / range[i];
    }
    w.set_bounds(p, 0);
    for (std::size_t i = 0; i < p.count; ++i) w.x[i] = clamp_to(w.x[i], w.low[i], w.high[i]);
    // Holding rows still can take several thrusters that sit right on their bounds, and the walk
    // could go round in circles without getting anywhere. A little room beyond the bounds, not
    // the same for any two thrusters, gets it past there. It is taken back at the end.
    constexpr double room = 1e-10;
    if (p.hold_others) {
        w.hold(p, range, 3 - p.first);
        w.start_holding();
        w.set_bounds(p, room);
    }

    // Each round takes the best step for the thrusters in use. One that meets a bound stays
    // there. Once none does, the one whose bound is most in the way joins them.
    std::array<bool, max_ways> passed_over{};
    std::size_t newest = p.count;
    const int limit = 100 + 20 * static_cast<int>(p.count);
    w.measure();
    while (w.iterations < limit) {
        ++w.iterations;
        Small step{};
        const bool sound = w.best_step(step);
        if (newest < p.count) {
            // If rounding error brought it in, it will not go the way it should.
            const double way = step[w.used_count - 1];
            const bool stuck =
                way > 0 ? w.x[newest] >= w.high[newest] : w.x[newest] <= w.low[newest];
            if (!sound || way == 0 || stuck) {
                w.stop_using(w.used_count - 1);
                passed_over[newest] = true;
                newest = p.count;
                continue;
            }
        }
        newest = p.count;
        if (!sound) break;

        double largest = 0;
        for (std::size_t k = 0; k < w.used_count; ++k) {
            largest = larger(largest, std::abs(step[k]));
        }
        double share = 1;
        std::size_t blocked = most_in_use;
        for (std::size_t k = 0; k < w.used_count; ++k) {
            const std::size_t i = w.used[k];
            const double end = step[k] > 0 ? w.high[i] : w.low[i];
            if (!(std::abs(end - w.x[i]) < share * std::abs(step[k]))) continue;
            // It may be the only one to keep a held row right. Let it go a hair too far then; the
            // end sees to that. One that hardly moves, next to the others or to its own range, may
            // already do so to spare the rest a shaky hand.
            const bool hardly = std::abs(step[k]) < 1e-6 * larger(largest, 1);
            if (!w.holds_without(k, hardly ? shaky : just_noise)) continue;
            share = std::abs(end - w.x[i]) / std::abs(step[k]);
            blocked = k;
        }
        w.move(step, share);
        if (blocked < most_in_use) {
            const std::size_t i = w.used[blocked];
            w.x[i] = step[blocked] > 0 ? w.high[i] : w.low[i];
            w.stop_using(blocked);
            if (share > 0) passed_over = {};
            continue;
        }
        w.measure();

        double strongest = 0;
        for (std::size_t i = 0; i < p.count; ++i) {
            if (!w.moves[i] || w.in_use[i] || passed_over[i]) continue;
            const auto pull = w.pull_on(i);
            if (pull.size > 0 ? w.x[i] >= w.high[i] : w.x[i] <= w.low[i]) continue;
            if (std::abs(pull.size) > larger(strongest, pull.noise)) {
                strongest = std::abs(pull.size);
                newest = i;
            }
        }
        if (newest == p.count) {
            result.converged = true;
            break;
        }
        w.use(newest);
    }
    if (w.used_count == most_in_use) w.stop_using(w.used_count - 1);

    if (p.hold_others) {
        w.set_bounds(p, 0);
        for (std::size_t i = 0; i < p.count; ++i) {
            if (w.in_use[i]) continue;
            if (w.x[i] < w.low[i] + room) w.x[i] = w.low[i];
            if (w.x[i] > w.high[i] - room) w.x[i] = w.high[i];
        }
        // The thrusters in use make up for that.
        w.measure();
        Small step{};
        if (w.best_step(step)) w.move(step, 1);
    }
    const double distance = std::sqrt(dot6(w.left, w.left));
    for (std::size_t i = 0; i < p.count; ++i) {
        const bool at_low = !w.in_use[i] && w.x[i] <= w.low[i];
        const bool at_high = !w.in_use[i] && !at_low && w.x[i] >= w.high[i];
        result.set[i] = at_low ? std::int8_t{-1} : at_high ? std::int8_t{1} : std::int8_t{0};
        result.x[i] = clamp_to(base[i] + w.x[i] * range[i], p.lower[i], p.upper[i]);
        if (at_high) result.x[i] = p.upper[i];
        const auto pull = w.pull_on(i);
        const double clear = larger(1e-6 * w.size[i] * distance, 100 * pull.noise);
        result.settled[i] = w.moves[i] && result.converged && (at_low || at_high) &&
                            std::abs(pull.size) > clear;
    }
    result.iterations = w.iterations;

    for (std::size_t i = 0; i < p.count; ++i) w.x[i] = clamp_to(w.x[i], w.low[i], w.high[i]);
    w.measure();
    bool held = true;
    for (std::size_t r = 0; r < w.held_count; ++r) {
        held = held && std::abs(w.slip[r]) <= most_slip;
    }
    return result.converged && held;
}

}  // namespace

void find_closest(const ClosestProblem& p, ClosestResult& result) {
    const ColumnValues start = result.x;
    if (walk(p, any_gain, result) || !p.hold_others) return;
    const int before = result.iterations;
    result.x = start;
    walk(p, real_gain, result);
    result.iterations += before;
}

}  // namespace jetselect::detail
