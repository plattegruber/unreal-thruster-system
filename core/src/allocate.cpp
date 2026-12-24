// From a wanted force and torque to a thrust for each thruster.
//
// 1. Ask for the wanted wrench exactly, at the least effort. That usually works.
// 2. If it is out of reach, find the closest wrench that is not, as Settings::priority
//    says, and ask for that instead.
// 3. For Objective::MinimumFuel, find the cheapest way to make the same wrench.
//
// Movable thrusters are swung round first, see swivel.h, so that the above can treat every
// thruster as fixed in the direction it has for this tick. On/off thrusters go through it as if
// they could be throttled. That gives an average, which choose_pulses() turns into pulses.
//
// Effort is the sum of thrust^2 / max_thrust. Thrusters doing the same job then run at the
// same throttle, and one big thruster behaves like two of half the size.
//
// Inside this file thrusts are scaled so that effort is a plain sum of squares:
//   x = thrust / (force_scale * weight),  weight = sqrt(max_thrust / force_scale)
#include <cmath>

#include "attainable.h"
#include "layout.h"
#include "least_squares.h"
#include "linear_program.h"
#include "swivel.h"

#include "jetselect/step.h"
#include "jetselect/validate.h"

namespace jetselect {
namespace detail {
namespace {

// Squared strength, relative to the whole ship, below which half a wrench is just noise.
constexpr double negligible = 1e-13;

struct Bounds {
    Values lower{};
    Values upper{};
};

struct Job {
    Layout layout{};
    Settings settings{};
    Values weight{};
    std::array<Vec6, max_thrusters> column{};  // layout.column * weight
    Mat6 gram{};                               // column * column'
    Vec6 wanted{};                             // scaled, as asked for
    Vec6 reachable{};                          // the same without the dropped directions
    double lost = 0;                           // length of what was dropped
    int iterations = 0;
    bool stopped_early = false;
};

struct Solution {
    Values x{};
    WorkingSet set{};
};

Vec6 wrench_of(const Job& job, const Values& x) {
    Vec6 sum{};
    for (std::size_t i = 0; i < job.layout.count; ++i) {
        for (std::size_t r = 0; r < 6; ++r) sum[r] += job.column[i][r] * x[i];
    }
    return sum;
}

LeastSquares make_problem(const Job& job, const Bounds& bounds) {
    LeastSquares p;
    p.count = job.layout.count;
    p.column = job.column;
    p.lower = bounds.lower;
    p.upper = bounds.upper;
    return p;
}

void run(Job& job, const LeastSquares& p, bool guess_set, LeastSquaresResult& result) {
    solve_least_squares(p, guess_set, result);
    job.iterations += result.iterations;
}

// The matrix that makes the solver meet its target to about `closeness` in one go, whatever
// the scale and direction. The extra on the diagonal is for rows that depend on each other.
void add_softness(const Mat6& gram, double closeness, std::size_t first, std::size_t last,
                  Mat6& softness) {
    for (std::size_t r = first; r < last; ++r) {
        for (std::size_t c = first; c < last; ++c) softness[r][c] = closeness * gram[r][c];
        softness[r][r] = gram[r][r] > 0 ? 1.1 * softness[r][r] : 1;
    }
}

// Two passes in a row that moved everything by the same amount. For how many more would that
// go on, before some thruster reaches or leaves a bound?
double passes_until_change(const LeastSquares& p, const LeastSquaresResult& before,
                           const LeastSquaresResult& now) {
    Vec6 drift{};
    for (std::size_t r = 0; r < 6; ++r) drift[r] = now.multipliers[r] - before.multipliers[r];
    double passes = infinity;
    for (std::size_t i = 0; i < p.count; ++i) {
        if (now.set[i] != before.set[i]) return 0;
        if (!(p.upper[i] > p.lower[i])) continue;
        double room = 0, rate = 0;  // towards the change, per pass
        if (now.set[i] == 0) {
            rate = now.x[i] - before.x[i];
            room = rate > 0 ? p.upper[i] - now.x[i] : now.x[i] - p.lower[i];
            rate = std::abs(rate);
        } else {
            room = std::abs(dot6(p.column[i], now.multipliers));
            rate = -now.set[i] * dot6(p.column[i], drift);
        }
        if (rate > 0) passes = smaller(passes, room / rate);
    }
    return passes;
}

// Least effort for exactly `target`. Returns false if that is out of reach, in which case
// `solution` is only a decent attempt. Also gives up if the solver does, which is for the
// simplex to sort out; see reach().
bool least_effort(Job& job, const Bounds& bounds, const Vec6& target, bool guess_set,
                  Solution& solution, int most_passes = 40, double closeness = 1e-8) {
    LeastSquares p = make_problem(job, bounds);
    add_softness(job.gram, 1e-9, 0, 6, p.softness);
    p.target = target;

    LeastSquaresResult result;
    result.set = solution.set;
    double goal = 0;
    for (std::size_t r = 0; r < 6; ++r) {
        if (job.gram[r][r] > 0) {
            goal = larger(goal, std::abs(target[r]) / std::sqrt(job.gram[r][r]));
        }
    }

    // What one pass leaves over is added to the target of the next, which usually takes the
    // error down to rounding in two. On the very edge of what the ship can do, each pass may
    // take the same small step instead; then take as many as it is good for at once. If that
    // would go on for ever, the target is out of reach.
    LeastSquaresResult previous;
    double error = infinity;
    for (int pass = 0; pass < most_passes; ++pass) {
        previous = result;
        run(job, p, guess_set && pass == 0, result);
        const double before = error;
        error = 0;
        for (std::size_t r = 0; r < 6; ++r) {
            if (job.gram[r][r] > 0) {
                const double left = std::abs(target[r] - result.achieved[r]);
                error = larger(error, left / std::sqrt(job.gram[r][r]));
            }
        }
        if (!result.converged || error <= 1e-14 * goal) break;
        if (error > 0.3 * before && error <= 1e-11 * goal) break;

        double passes = 1;
        if (pass > 0 && std::abs(error - before) <= 1e-3 * error) {
            const double same = passes_until_change(p, previous, result);
            if (same > 1e15) break;
            passes = larger(1, std::floor(same));
            for (std::size_t r = 0; r < 6; ++r) {
                result.multipliers[r] +=
                    (passes - 1) * (result.multipliers[r] - previous.multipliers[r]);
            }
        }
        for (std::size_t r = 0; r < 6; ++r) {
            p.target[r] += passes * (target[r] - result.achieved[r]);
        }
    }
    solution.x = result.x;
    solution.set = result.set;
    return result.converged && error <= closeness * goal;
}

// Whether to stop repeating a solve. The changes are relative; they shrink quickly until
// they are down to rounding error and then stay there.
bool has_settled(double change, double before) {
    return before < infinity && (change <= 1e-12 || (change <= 1e-8 && change > 0.5 * before));
}

// The point of { column * x : lower <= x <= upper } closest to `target`, by moving to the
// closest point that is also not far from the last one, until it stops moving.
Vec6 closest_point(Job& job, LeastSquares& p, LeastSquaresResult& result) {
    double strength = 0, target_size = 0;
    for (std::size_t i = 0; i < p.count; ++i) strength += dot6(p.column[i], p.column[i]);
    target_size = std::sqrt(dot6(p.target, p.target));
    p.softness = {};
    if (strength < negligible) return {};
    const double excess = larger(1, target_size / std::sqrt(strength));
    for (std::size_t r = 0; r < 6; ++r) p.softness[r][r] = 1e-6 * strength * excess;

    result.multipliers = {};
    Vec6 last{};
    double change = infinity;
    for (int pass = 0; pass < 30; ++pass) {
        run(job, p, false, result);
        const double before = change;
        change = 0;
        for (std::size_t r = 0; r < 6; ++r) {
            change = larger(change, std::abs(result.achieved[r] - last[r]) / std::sqrt(strength));
        }
        last = result.achieved;
        p.center = result.x;
        if (!result.converged || has_settled(change, before)) break;
    }
    if (!result.converged) job.stopped_early = true;
    return result.achieved;
}

// Something is still `missing` from the best the ship can do. A thruster at one of its bounds
// that would only make that worse by leaving it is there in every best answer. Pins those,
// so that whatever is solved next has only real choices left.
void pin_settled(const Job& job, const Vec6& missing, const WorkingSet& set, Bounds& bounds) {
    const double size = std::sqrt(dot6(missing, missing));
    if (size < 1e-12) return;
    for (std::size_t i = 0; i < job.layout.count; ++i) {
        const double pull = dot6(job.layout.column[i], missing);
        if (std::abs(pull) <= 1e-7 * size) continue;
        if (pull > 0 && set[i] > 0) bounds.lower[i] = bounds.upper[i];
        if (pull < 0 && set[i] < 0) bounds.upper[i] = bounds.lower[i];
    }
}

// The closest wrench where the half starting at row `first` matters infinitely more than
// the other. Narrows `bounds` to what still leads there.
Vec6 closest_in_order(Job& job, Bounds& bounds, std::size_t first, Solution& solution) {
    const std::size_t second = 3 - first;
    LeastSquaresResult result;

    // The important half on its own.
    LeastSquares p = make_problem(job, bounds);
    p.center = bounds.lower;
    for (std::size_t i = 0; i < p.count; ++i) {
        for (std::size_t r = second; r < second + 3; ++r) p.column[i][r] = 0;
        // A thruster that all but points through the centre of mass is no use for turning.
        // Do not burn a main engine at full thrust for a stray micron of lever arm.
        if (half_length(job.layout.column[i], first) < 1e-6) p.column[i] = {};
    }
    for (std::size_t r = first; r < first + 3; ++r) p.target[r] = job.wanted[r];
    const Vec6 best = closest_point(job, p, result);
    if (result.converged) {
        // The same as wanted - best, but exact even when that is a tiny difference.
        Vec6 missing{};
        for (std::size_t r = first; r < first + 3; ++r) {
            missing[r] = p.softness[r][r] * result.multipliers[r];
        }
        pin_settled(job, missing, result.set, bounds);
    }

    // Then the other half, holding the first where it is.
    double strength = 0;
    for (std::size_t r = second; r < second + 3; ++r) strength += job.gram[r][r];
    if (strength < negligible) strength = 1;
    const double excess =
        larger(1, half_length(job.wanted, second) / std::sqrt(strength));
    p.column = job.column;
    p.lower = bounds.lower;
    p.upper = bounds.upper;
    p.center = bounds.lower;
    p.softness = {};
    add_softness(job.gram, 1e-10, first, first + 3, p.softness);
    double held_strength = 0;
    for (std::size_t r = 0; r < 3; ++r) {
        p.softness[second + r][second + r] = 1e-5 * strength * excess;
        p.target[second + r] = job.wanted[second + r];
        p.target[first + r] = best[first + r];
        held_strength += job.gram[first + r][first + r];
    }

    result.multipliers = {};
    Vec6 last{};
    LeastSquaresResult previous;
    double change = infinity;
    for (int pass = 0; pass < 60; ++pass) {
        previous = result;
        run(job, p, false, result);
        const double before = change;
        change = 0;
        for (std::size_t r = second; r < second + 3; ++r) {
            change = larger(change, std::abs(result.achieved[r] - last[r]) / std::sqrt(strength));
        }
        for (std::size_t r = first; r < first + 3; ++r) {
            const double slip = std::abs(result.achieved[r] - best[r]);
            if (slip > 0) change = larger(change, slip / std::sqrt(held_strength));
            // What this pass leaves over is added to the target of the next.
            p.target[r] += best[r] - result.achieved[r];
        }
        last = result.achieved;
        p.center = result.x;
        if (!result.converged || has_settled(change, before)) break;

        // On the edge of what the ship can do, hundreds of passes may each make the same tiny
        // step. Take them all at once.
        if (pass == 0 || std::abs(change - before) > 1e-3 * change) continue;
        const double skip = std::floor(passes_until_change(p, previous, result)) - 1;
        if (!(skip >= 1 && skip < 1e15)) continue;
        for (std::size_t r = 0; r < 6; ++r) {
            result.multipliers[r] += skip * (result.multipliers[r] - previous.multipliers[r]);
        }
        for (std::size_t r = first; r < first + 3; ++r) {
            p.target[r] += skip * (best[r] - result.achieved[r]);
        }
        for (std::size_t i = 0; i < p.count; ++i) {
            p.center[i] += skip * (result.x[i] - previous.x[i]);
        }
        last = wrench_of(job, p.center);
    }
    if (!result.converged) job.stopped_early = true;
    solution.x = result.x;
    solution.set = result.set;
    return result.achieved;
}

// The largest common share of the request, after setting aside the part of it that this
// layout could not produce at any thrust.
Vec6 closest_in_proportion(Job& job, const Bounds& bounds, Solution& solution) {
    const Layout& layout = job.layout;
    LeastSquaresResult result;

    // Where to start from: zero, unless some thrusters cannot be off right now.
    LeastSquares p = make_problem(job, bounds);
    p.center = bounds.lower;
    bool idle_is_zero = true;
    for (std::size_t i = 0; i < p.count; ++i) {
        idle_is_zero = idle_is_zero && bounds.lower[i] <= 0;
    }
    Vec6 start{};
    result.x = bounds.lower;
    if (!idle_is_zero) start = closest_point(job, p, result);
    solution.x = result.x;

    Vec6 change{};
    for (std::size_t r = 0; r < 6; ++r) change[r] = job.wanted[r] - start[r];
    const double size = std::sqrt(dot6(change, change));
    if (!(size > 0)) return start;

    // As far that way as the caps allow.
    Caps room{}, use{};
    Vec6 from = start;
    for (std::size_t i = 0; i < layout.count; ++i) {
        room[i] = (bounds.upper[i] - bounds.lower[i]) * job.weight[i];
        for (std::size_t r = 0; r < 6; ++r) from[r] -= job.column[i][r] * bounds.lower[i];
    }
    double furthest = attainable_scale(layout, room, from, change, &use);
    if (!(furthest > 0)) {
        // Not at all. Keep the part of the change that the thrusters can push towards.
        for (std::size_t r = 0; r < 6; ++r) p.target[r] = change[r] / size;
        for (std::size_t i = 0; i < p.count; ++i) {
            p.column[i] = bounds.upper[i] > bounds.lower[i] ? layout.column[i] : Vec6{};
            const double slack = 1e-9 * (bounds.upper[i] - bounds.lower[i]);
            p.lower[i] = result.x[i] > bounds.lower[i] + slack ? -infinity : 0;
            p.upper[i] = result.x[i] < bounds.upper[i] - slack ? infinity : 0;
            p.center[i] = 0;
        }
        change = closest_point(job, p, result);
        for (double& c : change) c *= size;
        furthest = attainable_scale(layout, room, from, change, &use);
        if (!(furthest > 0)) {
            // It is off by a rounding error, for a ship without a thruster to spare. Then scale
            // the thrusts that came with it.
            Values step{};
            double room_left = 1;
            for (std::size_t i = 0; i < p.count; ++i) {
                if (p.column[i] == Vec6{} || !(job.weight[i] > 0)) continue;
                step[i] = result.x[i] * size / job.weight[i];
                const double end = step[i] > 0 ? bounds.upper[i] : bounds.lower[i];
                if (std::abs(step[i]) <= 1e-9 * bounds.upper[i]) step[i] = 0;
                if (step[i] != 0) {
                    room_left = smaller(room_left, (end - solution.x[i]) / step[i]);
                }
            }
            room_left = larger(room_left, 0);
            for (std::size_t i = 0; i < p.count; ++i) solution.x[i] += room_left * step[i];
            return wrench_of(job, solution.x);
        }
    }

    // Until something better turns up, the thrusts that do so are in proportion between the
    // two ends of that line.
    const double share = smaller(1, furthest);
    for (std::size_t i = 0; i < layout.count; ++i) {
        const double end = bounds.lower[i] + use[i] * (bounds.upper[i] - bounds.lower[i]);
        solution.x[i] += share / furthest * (end - solution.x[i]);
    }
    for (std::size_t r = 0; r < 6; ++r) start[r] += share * change[r];
    return start;
}

// The fewest newtons for exactly `target`, as a linear program. The unknowns run from 0 at a
// thruster's lower bound to 1 at its upper. Returns false if the target is out of reach.
bool solve_by_simplex(Job& job, const Bounds& bounds, const Vec6& target, LinearProgram& lp,
                      LinearResult& found) {
    lp.count = job.layout.count;
    lp.target = target;
    for (std::size_t i = 0; i < lp.count; ++i) {
        const double room = (bounds.upper[i] - bounds.lower[i]) * job.weight[i];
        const double base = bounds.lower[i] * job.weight[i];
        for (std::size_t r = 0; r < 6; ++r) {
            lp.column[i][r] = job.layout.column[i][r] * room;
            lp.target[r] -= job.layout.column[i][r] * base;
        }
        lp.cost[i] = room;
        lp.upper[i] = room > 0 ? 1 : 0;
    }
    solve_linear(lp, found);
    job.iterations += found.iterations;
    if (found.feasible && !found.optimal) job.stopped_early = true;
    return found.feasible;
}

void take_simplex_solution(const Bounds& bounds, const LinearResult& found, std::size_t count,
                           Solution& solution) {
    for (std::size_t i = 0; i < count; ++i) {
        const double x = found.x[i];
        solution.x[i] = bounds.lower[i] + x * (bounds.upper[i] - bounds.lower[i]);
        solution.set[i] = x <= 0 ? std::int8_t{-1} : x >= 1 ? std::int8_t{1} : std::int8_t{0};
    }
}

double total_thrust(const Job& job, const Values& x) {
    double sum = 0;
    for (std::size_t i = 0; i < job.layout.count; ++i) sum += x[i] * job.weight[i];
    return sum;
}

// Least effort for exactly `target`, if it is attainable at all. When that is not settled
// quickly, the simplex says whether to go on trying. Its own answer is good too, just not the
// one of least effort.
bool reach(Job& job, const Bounds& bounds, const Vec6& target, bool guess_set,
           Solution& solution) {
    if (least_effort(job, bounds, target, guess_set, solution, 4, 1e-11)) return true;
    LinearProgram lp;
    LinearResult found;
    if (!solve_by_simplex(job, bounds, target, lp, found)) return false;
    if (!least_effort(job, bounds, target, true, solution)) {
        take_simplex_solution(bounds, found, lp.count, solution);
    }
    return true;
}

// Same wrench, fewest newtons. Among equally cheap answers, the one with least effort.
void make_cheapest(Job& job, const Bounds& bounds, const Vec6& target, Solution& solution) {
    LinearProgram lp;
    LinearResult found;
    if (!solve_by_simplex(job, bounds, target, lp, found)) return;

    // Thrusters that would cost more to use, or save by being used more, are settled.
    Bounds narrowed = bounds;
    for (std::size_t i = 0; i < lp.count; ++i) {
        if (std::abs(found.reduced_cost[i]) <= 1e-8 * lp.cost[i]) continue;
        const double x = found.x[i] > 0.5 ? bounds.upper[i] : bounds.lower[i];
        narrowed.lower[i] = narrowed.upper[i] = x;
    }
    Solution cheaper;
    if (!found.optimal || !least_effort(job, narrowed, target, false, cheaper)) {
        take_simplex_solution(bounds, found, lp.count, cheaper);
    }
    if (total_thrust(job, cheaper.x) <= total_thrust(job, solution.x)) solution = cheaper;
}

// The best thrusts within `bounds`. Uses solution.set as a first guess if told to.
void solve_within(Job& job, Bounds bounds, bool guess_set, Solution& solution) {
    Vec6 target = job.reachable;
    const bool possible = job.lost <= 1e-6 * std::sqrt(dot6(job.wanted, job.wanted));
    if (!possible || !reach(job, bounds, target, guess_set, solution)) {
        switch (job.settings.priority) {
            case Priority::TorqueFirst:
                target = closest_in_order(job, bounds, torque_rows, solution);
                break;
            case Priority::ForceFirst:
                target = closest_in_order(job, bounds, force_rows, solution);
                break;
            case Priority::Balanced:
                target = closest_in_proportion(job, bounds, solution);
                break;
        }
        // Now the target is attainable, so this only tidies up which thrusters do it.
        Solution refined;
        if (reach(job, bounds, target, false, refined)) solution = refined;
    }
    if (job.settings.objective == Objective::MinimumFuel) {
        make_cheapest(job, bounds, target, solution);
    }
}

// Distance from the request, the important half first.
struct Miss {
    double first = 0;
    double second = 0;
};

Miss miss_of(const Job& job, const Values& x) {
    Vec6 error = wrench_of(job, x);
    for (std::size_t r = 0; r < 6; ++r) error[r] = job.reachable[r] - error[r];
    const double force = half_length(error, force_rows);
    const double torque = half_length(error, torque_rows);
    switch (job.settings.priority) {
        case Priority::TorqueFirst: return {torque, force};
        case Priority::ForceFirst: return {force, torque};
        case Priority::Balanced: break;
    }
    return {std::hypot(force, torque), 0};
}

bool is_no_worse(const Miss& a, const Miss& b, double tolerance) {
    return a.first <= b.first + tolerance && a.second <= b.second + tolerance;
}

// Thrusters that cannot run gently must be off or at min_thrust or more. `least` is that
// minimum and `was_on` whether the thruster is firing already.
//
// First switch off as many of the ones below their minimum as the request can do without,
// the least used first. The ones that are missed are then rounded, to on or off. Thrusters
// that are already firing are preferred.
void choose_which_to_fire(Job& job, Bounds bounds, const Values& least,
                            const std::array<bool, max_thrusters>& was_on, Solution& solution) {
    const std::size_t count = job.layout.count;
    const Miss before = miss_of(job, solution.x);
    const double tolerance = 1e-7 * total_thrust(job, solution.x);

    const auto too_low = [&](std::size_t i) {
        return solution.x[i] > 0 && solution.x[i] < least[i] * (1 - 1e-12);
    };
    std::array<bool, max_thrusters> needed{};
    std::array<std::size_t, max_thrusters> order{};
    std::size_t batch = max_thrusters;
    for (int attempt = 0; attempt < 48; ++attempt) {
        // Sorted by how close they are to their minimum.
        std::size_t low = 0;
        const auto use = [&](std::size_t i) {
            return solution.x[i] / least[i] + (was_on[i] ? 0.5 : 0);
        };
        for (std::size_t i = 0; i < count; ++i) {
            if (!too_low(i) || needed[i]) continue;
            std::size_t at = low++;
            for (; at > 0 && use(order[at - 1]) > use(i) + 1e-9; --at) order[at] = order[at - 1];
            order[at] = i;
        }
        if (low == 0) break;

        batch = batch < low ? batch : low;
        Bounds trial = bounds;
        for (std::size_t k = 0; k < batch; ++k) trial.upper[order[k]] = 0;
        Solution without = solution;
        solve_within(job, trial, true, without);
        if (is_no_worse(miss_of(job, without.x), before, tolerance)) {
            bounds = trial;
            solution = without;
        } else if (batch > 1) {
            batch /= 2;
        } else {
            needed[order[0]] = true;
        }
    }

    // Round what is left, and let the others make up for it. That can push another thruster
    // below its minimum, so repeat; every round settles at least one.
    for (int round = 0; round < 8; ++round) {
        bool rounded = false;
        for (std::size_t i = 0; i < count; ++i) {
            if (!too_low(i)) continue;
            rounded = true;
            if (solution.x[i] >= (was_on[i] ? 0.35 : 0.65) * least[i]) {
                bounds.lower[i] = least[i];
                bounds.upper[i] = larger(bounds.upper[i], least[i]);
            } else {
                bounds.upper[i] = 0;
            }
        }
        if (!rounded) return;
        if (round == 7) break;
        solve_within(job, bounds, true, solution);
    }
    for (std::size_t i = 0; i < count; ++i) {
        if (too_low(i)) solution.x[i] = bounds.lower[i];
    }
}

// Keeps to the thrusters that fired last tick unless changing is clearly better. Otherwise
// two choices that are about equally good would take turns.
void respect_minimum_thrust(Job& job, const Bounds& bounds, const Values& least,
                            const std::array<bool, max_thrusters>& was_on, Solution& solution) {
    choose_which_to_fire(job, bounds, least, was_on, solution);

    Bounds same = bounds;
    double largest_change = 0;
    for (std::size_t i = 0; i < job.layout.count; ++i) {
        if (least[i] <= 0) continue;
        if ((solution.x[i] > 0) != was_on[i]) {
            largest_change = larger(largest_change, least[i] * job.weight[i]);
        }
        if (was_on[i]) {
            same.lower[i] = larger(same.lower[i], least[i]);
        } else {
            same.upper[i] = 0;
        }
    }
    if (largest_change <= 0) return;
    Solution kept = solution;
    solve_within(job, same, true, kept);

    // Both in units of thrust: how far off the request it is, and what it burns to get there.
    const auto cost = [&](const Solution& s) {
        const Miss miss = miss_of(job, s.x);
        return miss.first + miss.second + 0.25 * total_thrust(job, s.x);
    };
    if (cost(kept) <= cost(solution) + 0.3 * largest_change) solution = kept;
}

// ---- On/off thrusters ---------------------------------------------------------------------

struct Pulses {
    std::array<bool, max_thrusters> on_off{};  // which thrusters this is about
    std::array<bool, max_thrusters> fires{};   // this tick
    // What each one owes, in ticks of its full thrust.
    std::array<double, max_thrusters> owed{};
};

// If the other thrusters can do it alone, on/off thrusters stay off: no need for pulses.
void spare_on_off(Job& job, const Pulses& pulses, bool guess_set, const Solution& last,
                  Bounds& bounds) {
    bool any_other = false;
    Bounds without = bounds;
    for (std::size_t i = 0; i < job.layout.count; ++i) {
        if (pulses.on_off[i]) {
            without.upper[i] = 0;
        } else {
            any_other = any_other || bounds.upper[i] > 0;
        }
    }
    if (!any_other || job.lost > 1e-6 * std::sqrt(dot6(job.wanted, job.wanted))) return;
    Solution trial = last;
    if (reach(job, without, job.reachable, guess_set, trial)) bounds = without;
}

// Each on/off thruster owes the ship the thrust it should give on average. It fires when that is
// worth a pulse. Which ones fire together is chosen so that the debts still open cancel out as
// far as possible: pairs pulse as pairs, and a force does not come with a stray torque.
//
// Debts do not grow beyond one pulse, and a thruster that is no longer needed drops its debt.
void choose_pulses(const Job& job, const Solution& average, Pulses& pulses) {
    // How much an even debt for each thruster counts against an even one for the ship.
    constexpr double fairness = 0.3;
    // A stray torque does more harm than a force that comes a little late.
    constexpr double care_for_torque = 4;
    const auto product = [](const Vec6& a, const Vec6& b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2] +
               care_for_torque * (a[3] * b[3] + a[4] * b[4] + a[5] * b[5]);
    };
    const std::array<double, max_thrusters> before = pulses.owed;
    const std::size_t count = job.layout.count;
    std::array<bool, max_thrusters> open{};  // a choice
    std::array<double, max_thrusters> size{};
    Vec6 debt{};
    for (std::size_t i = 0; i < count; ++i) {
        if (!pulses.on_off[i]) continue;
        const double share = job.weight[i] > 0 ? average.x[i] / job.weight[i] : 0;
        if (!(share > 1e-9)) {
            pulses.owed[i] = 0;
            continue;
        }
        pulses.owed[i] += share;
        open[i] = share < 1 - 1e-9;
        pulses.fires[i] = !open[i] || pulses.owed[i] > 0.5 - 1e-6;
        if (pulses.fires[i]) pulses.owed[i] -= 1;
        size[i] = product(job.layout.column[i], job.layout.column[i]);
        for (std::size_t r = 0; r < 6; ++r) {
            debt[r] += job.layout.column[i][r] * job.layout.cap[i] * pulses.owed[i];
        }
    }

    // Change one's mind about whichever thruster helps most, until none does.
    const auto gain = [&](std::size_t i) {
        if (!open[i]) return -infinity;
        const double cap = job.layout.cap[i], change = pulses.fires[i] ? 1 : -1;
        if (change < 0 && pulses.owed[i] <= 0) return -infinity;
        return -2 * product(debt, job.layout.column[i]) * cap * change - size[i] * cap * cap -
               fairness * cap * cap * (2 * pulses.owed[i] * change + 1);
    };
    const auto flip = [&](std::size_t i) {
        const double change = pulses.fires[i] ? 1 : -1;
        pulses.fires[i] = !pulses.fires[i];
        pulses.owed[i] += change;
        for (std::size_t r = 0; r < 6; ++r) {
            debt[r] += job.layout.column[i][r] * job.layout.cap[i] * change;
        }
    };
    std::size_t pair_searches = 0;
    for (std::size_t flips = 0; flips < 2 * count; ++flips) {
        std::array<double, max_thrusters> alone{};
        std::size_t best = count, partner = count;
        double best_gain = 0;
        for (std::size_t i = 0; i < count; ++i) {
            const double cap = job.layout.cap[i];
            alone[i] = gain(i);
            if (alone[i] > best_gain + 1e-9 * cap * cap) {
                best = i;
                best_gain = alone[i];
            }
        }
        if (best == count && pair_searches < 8) {
            // Two that only make sense together, such as a couple.
            ++pair_searches;
            for (std::size_t i = 0; i < count; ++i) {
                if (!(alone[i] > -infinity)) continue;
                for (std::size_t j = i + 1; j < count; ++j) {
                    if (!(alone[j] > -infinity)) continue;
                    const double both = job.layout.cap[i] * job.layout.cap[j];
                    const double same_way = pulses.fires[i] == pulses.fires[j] ? 1 : -1;
                    const double overlap = product(job.layout.column[i], job.layout.column[j]);
                    const double pair = alone[i] + alone[j] - 2 * same_way * both * overlap;
                    if (pair > best_gain + 1e-9 * both) {
                        best = i;
                        partner = j;
                        best_gain = pair;
                    }
                }
            }
        }
        if (best == count) break;
        flip(best);
        if (partner < count) flip(partner);
    }
    for (std::size_t i = 0; i < count; ++i) {
        pulses.owed[i] =
            clamp_to(pulses.owed[i], smaller(before[i], -1), larger(before[i], 1));
    }
}

// The other thrusters take out the torque by which this tick's pulses miss the average, if they
// can do so without adding any force.
void steady_the_pulses(Job& job, const Pulses& pulses, const Values& least, Bounds bounds,
                       Solution& solution) {
    Vec6 target = wrench_of(job, solution.x);
    bool any_other = false;
    for (std::size_t i = 0; i < job.layout.count; ++i) {
        if (!pulses.on_off[i]) {
            // Whatever has been decided about firing stays.
            const bool on = solution.x[i] > 0;
            if (least[i] > 0 && on) bounds.lower[i] = larger(bounds.lower[i], least[i]);
            if (least[i] > 0 && !on) bounds.upper[i] = 0;
            any_other = any_other || bounds.upper[i] > bounds.lower[i];
            continue;
        }
        const double x = pulses.fires[i] ? job.weight[i] : 0;
        for (std::size_t r = force_rows; r < force_rows + 3; ++r) {
            target[r] += job.column[i][r] * (x - solution.x[i]);
        }
        solution.x[i] = bounds.lower[i] = bounds.upper[i] = x;
    }
    if (!any_other) return;
    Solution steadied;
    if (least_effort(job, bounds, target, false, steadied, 4)) solution = steadied;
}

}  // namespace
}  // namespace detail

namespace {

using detail::clamp_to;
using detail::larger;
using detail::smaller;

double share_delivered(Vec3 wanted, Vec3 achieved) {
    const double size = length(wanted);
    const Vec3 direction = normalized(wanted);
    return clamp_to(dot(achieved, direction) / size, 0, 1);
}

}  // namespace

Allocation allocate(const Ship& ship, const Wrench& desired, const Memory& memory, double dt) {
    using namespace detail;

    Allocation out;
    out.memory = memory;
    out.thrusters.resize(ship.thrusters.size());
    if (!is_finite(dt) || dt <= 0 || !is_finite(desired) || !validate(ship).ok()) {
        out.status = Status::InvalidInput;
        return out;
    }

    const std::size_t count = ship.thrusters.size();
    const bool remembered = memory.thruster_count == count;

    // What each thruster can do this tick, N.
    Steering steering;
    Pulses pulses;
    bool any_minimum = false, any_on_off = false, any_moves = false;
    for (std::size_t i = 0; i < count; ++i) {
        const Thruster& t = ship.thrusters[i];
        if (remembered) steering.gimbal[i] = usable_gimbal(t, memory.gimbal[i]);
        if (t.availability == Availability::Disabled || t.max_thrust <= 0) continue;
        steering.usable[i] = true;
        any_moves = any_moves || can_swivel(t);
        if (t.availability == Availability::StuckOn) {
            steering.lowest[i] = steering.highest[i] = t.max_thrust;
        } else if (t.throttling == Throttling::OnOff) {
            steering.highest[i] = t.max_thrust;
            pulses.on_off[i] = any_on_off = true;
            const double owed = remembered ? memory.pulse_remainder[i] / (t.max_thrust * dt) : 0;
            // More than one pulse if the last tick was a longer one, but do not go on about it.
            pulses.owed[i] = is_finite(owed) ? clamp_to(owed, -4, 4) : 0;
        } else {
            double last = remembered ? memory.thrust[i] : 0;
            last = is_finite(last) ? clamp_to(last, 0, t.max_thrust) : 0;
            const double change = t.max_throttle_rate * dt * t.max_thrust;
            steering.was_on[i] = last > 0;
            double lowest = larger(0, last - change);
            // Lighting up goes straight to min_thrust, and shutting down starts from there.
            if (lowest <= t.min_thrust) lowest = 0;
            steering.lowest[i] = lowest;
            steering.highest[i] = larger(smaller(t.max_thrust, last + change), t.min_thrust);
            steering.minimum[i] = t.min_thrust;
            any_minimum = any_minimum || t.min_thrust > 0;
        }
    }

    Job job;
    job.settings = ship.settings;
    if (any_moves) {
        // Scales do not depend on where thrusters point.
        job.layout = make_layout(ship);
        const Vec6 wanted = job.layout.to_scaled(desired);
        bool done = false;
        if (any_on_off) {
            // Without on/off thrusters if possible, as below.
            Steering quiet = steering;
            for (std::size_t i = 0; i < count; ++i) {
                quiet.usable[i] = quiet.usable[i] && !pulses.on_off[i];
            }
            steer(ship, wanted, dt, quiet);
            job.iterations += quiet.iterations;
            done = quiet.possible;
            if (done) steering = quiet;
        }
        if (!done) {
            steer(ship, wanted, dt, steering);
            job.iterations += steering.iterations;
        }
    }
    const Values& lowest = steering.lowest;
    const Values& highest = steering.highest;

    job.layout = make_layout(ship, &steering.gimbal);
    job.wanted = job.reachable = job.layout.to_scaled(desired);
    job.lost = remove_dropped(job.layout, job.reachable);
    const double force_scale = job.layout.force_scale;
    Bounds bounds;
    Values minimum{};
    for (std::size_t i = 0; i < count; ++i) {
        job.weight[i] = std::sqrt(job.layout.cap[i]);
        for (std::size_t r = 0; r < 6; ++r) {
            job.column[i][r] = job.layout.column[i][r] * job.weight[i];
        }
        for (std::size_t r = 0; r < 6; ++r) {
            for (std::size_t c = 0; c < 6; ++c) {
                job.gram[r][c] += job.column[i][r] * job.column[i][c];
            }
        }
        if (!steering.usable[i] && !pulses.on_off[i]) continue;
        const double unit = force_scale * job.weight[i];
        bounds.lower[i] = lowest[i] / unit;
        bounds.upper[i] = highest[i] / unit;
        minimum[i] = steering.minimum[i] / unit;
    }

    Solution solution;
    if (remembered) solution.set = memory.bound;
    if (any_on_off) spare_on_off(job, pulses, remembered, solution, bounds);
    solve_within(job, bounds, remembered, solution);
    if (any_minimum) respect_minimum_thrust(job, bounds, minimum, steering.was_on, solution);
    const WorkingSet working_set = solution.set;
    const Values average = solution.x;
    if (any_on_off) {
        choose_pulses(job, solution, pulses);
        steady_the_pulses(job, pulses, minimum, bounds, solution);
    }

    // Back to newtons. Whatever happened above, the caps hold from here on.
    double busiest = 0;
    for (std::size_t i = 0; i < count; ++i) {
        if (job.weight[i] > 0) busiest = larger(busiest, solution.x[i] / job.weight[i]);
    }
    double gross = 0;
    Wrench expected;  // what the request is compared with: achieved, but on average
    for (std::size_t i = 0; i < count; ++i) {
        const Thruster& t = ship.thrusters[i];
        ThrusterOutput& o = out.thrusters[i];
        o.gimbal = steering.gimbal[i];
        o.direction = thrust_direction(t, o.gimbal);
        const Vec3 arm = t.position - ship.body.center_of_mass;

        double thrust = 0;
        if (pulses.on_off[i]) {
            thrust = pulses.fires[i] ? t.max_thrust : 0;
            o.at_limit = average[i] >= job.weight[i] * (1 - 1e-9);
            o.throttle = pulses.fires[i] ? 1 : 0;
        } else if (job.layout.cap[i] > 0) {
            thrust = solution.x[i] * force_scale * job.weight[i];
            // Remove rounding residue: off should be zero, and full should be the cap.
            const double residue = 1e-12 * busiest * t.max_thrust;
            if (thrust <= lowest[i] + residue) thrust = lowest[i];
            if (thrust >= highest[i] - residue) thrust = highest[i];
            if (thrust < t.min_thrust) thrust = thrust < 0.5 * t.min_thrust ? 0 : t.min_thrust;
            thrust = clamp_to(thrust, lowest[i], highest[i]);
            o.at_limit = thrust >= highest[i];
            o.throttle = thrust / t.max_thrust;
        }
        o.thrust = thrust;
        o.force = o.direction * thrust;
        if (t.exhaust_velocity > 0) o.mass_flow = thrust / t.exhaust_velocity;

        out.propellant_flow += o.mass_flow;
        out.achieved.force = out.achieved.force + o.force;
        out.achieved.torque = out.achieved.torque + cross(arm, o.force);
        const double usual =
            any_on_off ? average[i] * force_scale * job.weight[i] : thrust;
        const Vec3 usual_force = o.direction * usual;
        expected.force = expected.force + usual_force;
        expected.torque = expected.torque + cross(arm, usual_force);
        gross += usual / force_scale;
        out.memory.thrust[i] = thrust;
        out.memory.gimbal[i] = o.gimbal;
        out.memory.bound[i] = working_set[i];
        out.memory.pulse_remainder[i] =
            pulses.on_off[i] ? pulses.owed[i] * t.max_thrust * dt : 0;
    }
    for (std::size_t i = count; i < max_thrusters; ++i) {
        out.memory.thrust[i] = 0;
        out.memory.gimbal[i] = {};
        out.memory.pulse_remainder[i] = 0;
        out.memory.bound[i] = 0;
    }
    out.memory.thruster_count = static_cast<std::uint32_t>(count);
    ++out.memory.steps;

    // How did it go? Noise in the dropped directions is not held against the ship.
    Vec6 error = job.layout.to_scaled(expected);
    for (std::size_t r = 0; r < 6; ++r) error[r] = job.wanted[r] - error[r];
    remove_dropped(job.layout, error);
    const double force_size = half_length(job.wanted, force_rows);
    const double torque_size = half_length(job.wanted, torque_rows);
    const double all = std::hypot(force_size, torque_size);
    const bool nothing_lost = job.lost <= 1e-6 * all;
    const bool force_ok = nothing_lost && half_length(error, force_rows) <=
                                              1e-6 * force_size + 1e-8 * gross;
    const bool torque_ok = nothing_lost && half_length(error, torque_rows) <=
                                               1e-6 * torque_size + 1e-8 * gross;
    out.force_fraction = force_ok || force_size <= 1e-9 * all
                             ? 1
                             : share_delivered(desired.force, expected.force);
    out.torque_fraction = torque_ok || torque_size <= 1e-9 * all
                              ? 1
                              : share_delivered(desired.torque, expected.torque);
    out.solver_iterations = job.iterations;

    if (force_ok && torque_ok) {
        out.status = Status::Ok;
    } else if (job.stopped_early) {
        out.status = Status::IterationLimit;
    } else if (steering.possible) {
        out.status = Status::Saturated;  // nozzles are still on their way
    } else {
        // Would it work if the caps were as high as you like, wherever the nozzles are?
        if (any_moves) job.layout = make_swivel_layout(ship);
        const Layout& all_ways = job.layout;
        Vec6 needed = job.wanted;
        for (std::size_t i = 0; i < all_ways.count; ++i) {
            if (!all_ways.stuck[i]) continue;
            for (std::size_t r = 0; r < 6; ++r) {
                needed[r] -= all_ways.column[i][r] * all_ways.cap[i];
            }
        }
        const bool possible =
            attainable_scale(all_ways, equal_caps(all_ways), Vec6{}, needed) > 0;
        out.status = possible ? Status::Saturated : Status::Underactuated;
    }
    return out;
}

}  // namespace jetselect
