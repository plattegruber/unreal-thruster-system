#include "swivel.h"

#include "closest.h"

#include <cmath>

namespace jetselect::detail {

using namespace jetselect::literals;

namespace {

// Below this share of its cap a thruster is not worth turning. It keeps still unless exact
// thrust elsewhere calls for it, so that noise around zero does not make nozzles wave about.
constexpr double worth_turning = 1e-5;
// Below this share it is off, and the rest is rounding error with a direction of its own.
constexpr double as_good_as_off = 1e-9;

// One thruster. Its unknown is a vector x along the thrust, with |x| = thrust / weight in the
// units that make effort a sum of squares, see allocate.cpp.
struct Mount {
    Vec3 arm{};  // over length_scale
    double weight = 0;
    // Directions it may point in: no more than `half` from `middle`. For a hinge, within the
    // plane square to it.
    Vec3 middle{};
    double half = 0;
    Vec3 hinge{};  // zero for a cone or a fixed thruster
    // A hinge need not be square to the thrust. The thrust is then flat * x + lean * |x| * hinge,
    // where |x| is replaced by the part of x along `ahead`, a good guess of its direction.
    double flat = 1;
    double lean = 0;
    Vec3 ahead{};
    double least = 0;  // |x|
    double most = 0;

    // The set that x is taken from. If `least` is zero, that is the cone or wedge around `axis`
    // with this cosine and sine, up to a length of `high`. Otherwise it would have a hole, so it
    // is a short cylinder instead: `low` to `high` along `axis` and at most `slip` to the side.
    // That is good for directions close to `ahead`, and follows it from pass to pass.
    Vec3 axis{};
    double cosine = 1;
    double sine = 0;
    double low = 0;
    double high = 0;
    double slip = 0;
};

struct Mounts {
    std::size_t count = 0;
    std::array<Mount, max_thrusters> mount{};
    std::array<Vec3, max_thrusters> center{};
    // One more unknown, between 0 and its center, for asking how much of the request can be met.
    Vec6 share_column{};
    double share_center = 0;

    Vec6 target{};
    Mat6 softness{};  // as in LeastSquares
    // Wrenches the thrusters are taken not to make at all: noise in the geometry, as in
    // Layout::dropped, and whatever the question is not about.
    std::size_t ignored_count = 0;
    std::array<Vec6, 9> ignored{};
};

struct MountsResult {
    std::array<Vec3, max_thrusters> x{};
    double share = 0;
    Vec6 multipliers{};
    Vec6 achieved{};
    int iterations = 0;
    bool converged = false;
};

double angle_apart(Vec3 a, Vec3 b) { return std::atan2(length(cross(a, b)), dot(a, b)); }

Vec6 as_vec6(Vec3 force, Vec3 torque) {
    return {force.x, force.y, force.z, torque.x, torque.y, torque.z};
}

void add_scaled(Vec6& sum, const Vec6& v, double s) {
    for (std::size_t r = 0; r < 6; ++r) sum[r] += v[r] * s;
}

void ignore_some(const Mounts& p, Vec6& v) {
    for (std::size_t k = 0; k < p.ignored_count; ++k) {
        add_scaled(v, p.ignored[k], -dot6(p.ignored[k], v));
    }
}

// The wrench is linear in x. This is the matrix times x, and its transpose times m.
Vec6 wrench_from(const Mount& t, Vec3 x) {
    const Vec3 f = (x * t.flat + t.hinge * (t.lean * dot(t.ahead, x))) * t.weight;
    return as_vec6(f, cross(t.arm, f));
}
Vec3 pull_on(const Mount& t, const Vec6& m) {
    const Vec3 q = Vec3{m[0], m[1], m[2]} + cross(Vec3{m[3], m[4], m[5]}, t.arm);
    return (q * t.flat + t.ahead * (t.lean * dot(t.hinge, q))) * t.weight;
}

// What the thruster can really do that is closest to x: its length may have to change.
Vec3 real_thrust(const Mount& t, Vec3 x) {
    const double size = length(x);
    if (!(size > 0)) return t.ahead * t.least;
    return x * (clamp_to(size, t.least, t.most) / size);
}
Vec6 real_wrench(const Mount& t, Vec3 x) {
    const Vec3 real = real_thrust(t, x);
    const Vec3 f = (real * t.flat + t.hinge * (t.lean * length(real))) * t.weight;
    return as_vec6(f, cross(t.arm, f));
}

// The same per unit of x along `way`, and per unit that x moves to the side.
Vec6 real_wrench_along(const Mount& t, Vec3 way) {
    const Vec3 f = (way * t.flat + t.hinge * t.lean) * t.weight;
    return as_vec6(f, cross(t.arm, f));
}
Vec6 wrench_sideways(const Mount& t, Vec3 side) {
    const Vec3 f = side * (t.flat * t.weight);
    return as_vec6(f, cross(t.arm, f));
}

// The closest to x that the thruster can really do.
Vec3 within_range(const Mount& t, Vec3 x) {
    const double size = length(x);
    if (!(size > 0)) return real_thrust(t, x);
    const double angle = angle_apart(t.middle, x);
    if (angle > t.half) {
        const Vec3 across = normalized(x - t.middle * dot(x, t.middle));
        x = (t.middle * std::cos(t.half) + across * std::sin(t.half)) * size;
    }
    return real_thrust(t, x);
}

// How x gives way when the pull on it changes: by share[k] of the change along way[k].
struct Give {
    std::array<Vec3, 3> way{};
    std::array<double, 3> share{};
    std::size_t count = 0;

    void add(Vec3 w, double s) {
        way[count] = w;
        share[count++] = s;
    }
};

// The point of the set closest to v. On an edge, `give` is that of the roomier side.
Vec3 closest_in_set(const Mount& t, Vec3 v, double rounding, Give& give) {
    give.count = 0;
    if (!(t.high > 0)) return {};
    const bool flat = !(t.hinge == Vec3{});
    if (flat) v = v - t.hinge * dot(t.hinge, v);
    const double along = dot(v, t.axis);
    const Vec3 across = v - t.axis * along;
    const double aside = length(across);
    const Vec3 side = aside > 0 ? across * (1 / aside)
                                : (flat ? cross(t.hinge, t.axis) : square_to(t.axis));
    const Vec3 third = cross(t.axis, side);

    if (t.low > 0) {
        if (along > t.low - rounding && along < t.high + rounding) give.add(t.axis, 1);
        Vec3 x = t.axis * clamp_to(along, t.low, t.high);
        if (aside <= t.slip) {
            give.add(side, 1);
            if (!flat) give.add(third, 1);
            return x + across;
        }
        if (!flat) give.add(third, t.slip / aside);
        return x + side * t.slip;
    }

    if (along >= 0 && aside * t.cosine <= along * t.sine) {  // inside the cone
        const double size = length(v);
        if (size <= t.high + rounding) {
            give.add(t.axis, 1);
            give.add(side, 1);
            if (!flat) give.add(third, 1);
            return size > t.high ? v * (t.high / size) : v;
        }
        const Vec3 way = v * (1 / size);
        give.add(flat ? cross(t.hinge, way) : cross(third, way), t.high / size);
        if (!flat) give.add(third, t.high / size);
        return way * t.high;
    }
    const Vec3 edge = t.axis * t.cosine + side * t.sine;
    const double size = along * t.cosine + aside * t.sine;
    if (size <= -rounding) return {};
    if (size <= t.high + rounding) give.add(edge, 1);
    const double reached = clamp_to(size, 0, t.high);
    if (!flat && aside > 0) give.add(third, reached * t.sine / aside);
    return edge * reached;
}

// x for the present multipliers and the gradient of the dual there, and its curvature if asked.
Vec6 evaluate_mounts(const Mounts& p, MountsResult& result, Mat6* curvature) {
    const Vec6& m = result.multipliers;
    const double rounding = 1e-13 * std::sqrt(dot6(m, m));
    Vec6 felt = m;
    ignore_some(p, felt);
    if (curvature) *curvature = p.softness;
    const auto add_give = [&](Vec6 b, double share) {
        ignore_some(p, b);
        for (std::size_t r = 0; r < 6; ++r) {
            for (std::size_t c = 0; c < 6; ++c) (*curvature)[r][c] += share * b[r] * b[c];
        }
    };

    Vec6 sum{};
    Give give;
    for (std::size_t i = 0; i < p.count; ++i) {
        const Mount& t = p.mount[i];
        result.x[i] = closest_in_set(t, p.center[i] + pull_on(t, felt), rounding, give);
        if (!(t.high > 0)) continue;
        add_scaled(sum, wrench_from(t, result.x[i]), 1);
        if (!curvature) continue;
        for (std::size_t k = 0; k < give.count; ++k) {
            add_give(wrench_from(t, give.way[k]), give.share[k]);
        }
    }
    ignore_some(p, sum);
    if (p.share_center > 0) {
        const double z = p.share_center + dot6(p.share_column, m);
        result.share = clamp_to(z, 0, p.share_center);
        add_scaled(sum, p.share_column, result.share);
        if (curvature && z > 0 && z < p.share_center) add_give(p.share_column, 1);
    }
    result.achieved = sum;
    for (std::size_t r = 0; r < 6; ++r) sum[r] += dot6(p.softness[r], m) - p.target[r];
    return sum;
}

// Moves the multipliers along `step` until the slope of the dual that way is about zero, but not
// past that. The slope at the start is -decrement.
void search_mounts(const Mounts& p, const Vec6& step, double decrement, MountsResult& result) {
    const Vec6 start = result.multipliers;
    const auto slope_at = [&](double t) {
        for (std::size_t r = 0; r < 6; ++r) result.multipliers[r] = start[r] + t * step[r];
        return dot6(step, evaluate_mounts(p, result, nullptr));
    };
    double low = 0, low_slope = -decrement, high = 1, high_slope = slope_at(1);
    for (int i = 0; i < 40 && high_slope < -0.3 * decrement; ++i) {
        low = high;
        low_slope = high_slope;
        high *= 2;
        high_slope = slope_at(high);
    }
    // False position, with bisection every other time so that it cannot stall.
    double t = high;
    for (int i = 0; i < 60 && high_slope > 1e-3 * decrement; ++i) {
        const double part = i % 2 == 1 ? 0.5 : low_slope / (low_slope - high_slope);
        t = low + part * (high - low);
        const double slope = slope_at(t);
        if (slope > 0) {
            high = t;
            high_slope = slope;
        } else {
            low = t;
            low_slope = slope;
            if (slope > -0.3 * decrement) break;
        }
    }
    if (high_slope > 1e-3 * decrement && low > 0) t = low;
    for (std::size_t r = 0; r < 6; ++r) result.multipliers[r] = start[r] + t * step[r];
}

// Newton's method on the dual, as in least_squares.cpp, except that the sets are round here
// and there. Starts from the multipliers in `result`. Stops once result.iterations is at `limit`.
void solve_mounts(const Mounts& p, int limit, MountsResult& result) {
    result.converged = false;
    Mat6 curvature{};
    Vec6 gradient = evaluate_mounts(p, result, &curvature);
    // If this is the same problem as before with less softness, all may just have to grow.
    const double growth = -dot6(gradient, result.multipliers);
    if (growth > 0) {
        search_mounts(p, Vec6{result.multipliers}, growth, result);
        gradient = evaluate_mounts(p, result, &curvature);
    }
    double last = infinity;
    for (int iteration = 0; iteration < 60 && result.iterations < limit; ++iteration) {
        Vec6 step = solve_symmetric(curvature, gradient);
        for (double& entry : step) entry = -entry;
        const double decrement = -dot6(gradient, step);
        double size = 0;
        for (std::size_t i = 0; i < p.count; ++i) size += dot(result.x[i], result.x[i]);
        ++result.iterations;
        // Close by, each step leaves the square of the error before it. One last step will do.
        // Rounding may keep it from getting all the way there: then it stops improving.
        const bool stalled = decrement <= 1e-9 * size && decrement > 0.1 * last;
        last = decrement;
        if (stalled ||
            !(decrement > 1e-14 * size + 1e-28 * std::abs(dot6(p.target, result.multipliers)))) {
            add_scaled(result.multipliers, step, 1);
            evaluate_mounts(p, result, nullptr);
            result.converged = true;
            return;
        }
        search_mounts(p, step, decrement, result);
        gradient = evaluate_mounts(p, result, &curvature);
    }
}

// ---- Directions -----------------------------------------------------------------------

// The widest cone, or wedge, of directions that are within `half` of `middle` and also within
// `reach` of `from`, which is itself within the first.
struct Lens {
    Vec3 middle{};
    double half = 0;
};
Lens lens_between(Vec3 middle, double half, Vec3 from, double reach) {
    const double apart = angle_apart(middle, from);
    if (reach >= apart + half) return {middle, half};
    if (apart + reach <= half) return {from, reach};
    const double nearest = larger(apart - reach, -half);
    const Vec3 across = normalized(from - middle * dot(from, middle));
    const double angle = 0.5 * (nearest + half);
    return {normalized(middle * std::cos(angle) + across * std::sin(angle)),
            0.5 * larger(0, half - nearest)};
}

// From one direction towards another by no more than `reach`, without leaving the allowed ones.
Vec3 swing_towards(const Mount& allowed, Vec3 from, Vec3 to, double reach) {
    double angle = angle_apart(from, to);
    if (angle <= reach) return to;
    if (angle > 179_deg) {  // nearly opposite edges: go by way of the middle
        to = allowed.middle;
        angle = angle_apart(from, to);
        if (angle <= reach) return to;
    }
    const Vec3 across = normalized(to - from * dot(from, to));
    return normalized(from * std::cos(reach) + across * std::sin(reach));
}

// The nearest direction in the plane of the hinge. For others, just the direction.
Vec3 in_plane(const Mount& t, Vec3 direction) {
    return normalized(direction - t.hinge * dot(t.hinge, direction));
}

// Sets up the set for x. `ahead` must be a direction the thruster may point in.
void shape_set(Mount& t) {
    // It comes from the last pass. Rounding would lift it out of the plane a little more each time.
    t.ahead = in_plane(t, t.ahead);
    if (t.least > 0) {
        const Lens lens = lens_between(t.middle, t.half, t.ahead, 45_deg);
        const double leaning = dot(lens.middle, t.ahead);
        t.axis = lens.middle;
        t.low = t.least * leaning;
        t.high = t.most * leaning;
        t.slip = t.low * std::tan(smaller(lens.half, 45_deg));
        return;
    }
    t.axis = t.middle;
    t.cosine = std::cos(t.half);
    t.sine = std::sin(t.half);
    t.low = 0;
    t.high = t.most;
}

// ---- Answering a request ----------------------------------------------------------------

struct Planner {
    Mounts p{};
    MountsResult result{};
    Mat6 gram{};
    std::size_t noise_count = 0;  // of p.ignored, that nothing acts on
    // Iterations. Tens are normal. Requests on the very edge of what is possible may use it up,
    // and then the directions are good but not perfect.
    int limit = 0;

    void allow_more() { limit = result.iterations + 120; }

    void measure_strength() {
        gram = {};
        for (std::size_t i = 0; i < p.count; ++i) {
            if (!(p.mount[i].most > 0)) continue;
            for (const Vec3 unit : {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}}) {
                const Vec6 b = wrench_from(p.mount[i], unit);
                for (std::size_t r = 0; r < 6; ++r) {
                    for (std::size_t c = 0; c < 6; ++c) gram[r][c] += b[r] * b[c];
                }
            }
        }
    }
    void soften(double closeness, std::size_t first, std::size_t last) {
        for (std::size_t r = first; r < last; ++r) {
            for (std::size_t c = first; c < last; ++c) p.softness[r][c] = closeness * gram[r][c];
            p.softness[r][r] = gram[r][r] > 0 ? 1.1 * p.softness[r][r] : 1;
        }
    }
    double relative_size(const Vec6& v) const {
        double most = 0;
        for (std::size_t r = 0; r < 6; ++r) {
            if (gram[r][r] > 0) most = larger(most, std::abs(v[r]) / std::sqrt(gram[r][r]));
        }
        return most;
    }

    // Moves the sets that depend on a guess of the direction to where it is now. Returns the
    // largest change in direction, rad.
    double follow() {
        double turned = 0;
        for (std::size_t i = 0; i < p.count; ++i) {
            Mount& t = p.mount[i];
            if ((!(t.least > 0) && t.lean == 0) || result.x[i] == Vec3{}) continue;
            const Vec3 now = normalized(result.x[i]);
            turned = larger(turned, angle_apart(now, t.ahead));
            t.ahead = now;
            shape_set(t);
        }
        return turned;
    }
    Vec6 real_total() const {
        Vec6 sum{};
        for (std::size_t i = 0; i < p.count; ++i) {
            if (p.mount[i].most > 0) add_scaled(sum, real_wrench(p.mount[i], result.x[i]), 1);
        }
        add_scaled(sum, p.share_column, result.share);
        return sum;
    }

    // What the target has over what the thrusters would really make.
    Vec6 left_of(const Vec6& target) const {
        Vec6 left = real_total();
        for (std::size_t r = 0; r < 6; ++r) left[r] = target[r] - left[r];
        ignore_some(p, left);
        return left;
    }

    // As close as possible to the centers, with exactly this wrench. What a pass leaves over is
    // added to the target of the next. Returns false if it is out of reach.
    bool deliver(const Vec6& target) {
        p.softness = {};
        soften(1e-9, 0, 6);
        p.target = target;
        const double goal = relative_size(target);
        // It does not get much closer than this on the very edge of what is possible.
        const double close_enough = 2e-7 * goal;
        double error = infinity;
        std::array<Vec3, max_thrusters> kept{}, best{};
        double best_error = infinity;
        for (int pass = 0; pass < 14; ++pass) {
            solve_mounts(p, pass == 0 ? result.iterations + 15 : limit, result);
            if (pass == 0 && !result.converged) {
                result.multipliers = {};
                solve_from_afar();
            }
            const double turned = follow();
            const Vec6 left = left_of(target);
            const double before = error;
            error = relative_size(left);
            if (error < best_error) {
                best_error = error;
                best = result.x;
            }
            if (error <= 1e-13 * goal) return true;
            if (before <= close_enough && error >= before) {
                result.x = kept;
                return true;
            }
            kept = result.x;
            if (pass > 1 && error > 0.3 * before && turned < 1e-3) break;
            add_scaled(p.target, left, 1);
        }
        if (error <= close_enough) return true;
        result.x = best;
        return best_error < 0.3 * goal && finish(target);
    }

    // A request that leaves some thrusters no choice at all, as it does on the very edge of what
    // is possible, may call for multipliers without end, and passes that never get there. From
    // close by it can be reached another way: treat small changes of angle and thrust as if they
    // were thrusters of their own, find the changes that come closest, and repeat.
    bool finish(const Vec6& target) {
        const double goal = relative_size(target);
        double most_turn = 0.3;  // rad, for which that is about right
        double error = relative_size(left_of(target));
        allow_more();
        for (int round = 0; round < 25 && result.iterations < limit; ++round) {
            const std::array<Vec3, max_thrusters> before = result.x;
            const Changes changes = small_changes(most_turn);
            ClosestProblem step = changes.step;
            step.target = left_of(target);
            ClosestResult found;
            find_closest(step, found);
            result.iterations += found.iterations;
            for (std::size_t k = 0; k < step.count; ++k) {
                Vec3& x = result.x[changes.thruster[k]];
                x = x + changes.way[k] * found.x[k];
            }
            for (std::size_t i = 0; i < p.count; ++i) {
                result.x[i] = p.mount[i].most > 0 ? within_range(p.mount[i], result.x[i]) : Vec3{};
            }
            const double now = relative_size(left_of(target));
            if (now <= 1e-12 * goal) return true;
            if (now < error) {
                if (now > 0.5 * error) most_turn *= 0.5;
                error = now;
            } else {
                result.x = before;
                if (error <= 1e-9 * goal) return true;
                most_turn *= 0.25;
                if (most_turn < 1e-6) break;
            }
        }
        return error <= 2e-7 * goal;
    }

    struct Changes {
        ClosestProblem step{};
        std::array<Vec3, max_ways> way{};  // of x, per unit
        std::array<std::size_t, max_ways> thruster{};

        void add(const Planner& planner, std::size_t i, const Vec6& wrench, Vec3 change,
                 double lowest, double highest) {
            const std::size_t k = step.count;
            // The thrusters that cannot turn come first and need one place each.
            if (k == max_ways || !(highest > lowest)) return;
            step.column[k] = wrench;
            ignore_some(planner.p, step.column[k]);
            step.lower[k] = smaller(lowest, 0);
            step.upper[k] = larger(highest, 0);
            way[k] = change;
            thruster[k] = i;
            ++step.count;
        }
    };
    Changes small_changes(double most_turn) const {
        Changes c;
        for (std::size_t i = 0; i < p.count; ++i) {  // thrust
            const Mount& t = p.mount[i];
            const double size = length(result.x[i]);
            if (!(t.most > 0) || (size <= 1e-9 * t.most && t.half > 0)) continue;
            const Vec3 way = size > 0 ? result.x[i] * (1 / size) : t.ahead;
            c.add(*this, i, real_wrench_along(t, way), way, t.least - size, t.most - size);
        }
        for (std::size_t i = 0; i < p.count; ++i) {  // angle
            const Mount& t = p.mount[i];
            const double size = length(result.x[i]);
            if (!(t.most > 0) || !(t.half > 0)) continue;
            const bool hinged = !(t.hinge == Vec3{});
            if (size <= 1e-9 * t.most) {
                // It is off, so it can start any way it likes.
                const Vec3 side = hinged ? cross(t.hinge, t.middle) : square_to(t.middle);
                const Vec3 other = cross(t.middle, side);
                const auto start = [&](Vec3 way) {
                    c.add(*this, i, real_wrench_along(t, way), way, 0, t.most);
                };
                start(t.middle);
                for (const double sign : {1.0, -1.0}) {
                    start(t.middle * std::cos(t.half) + side * (sign * std::sin(t.half)));
                    if (hinged) continue;
                    start(t.middle * std::cos(t.half) + other * (sign * std::sin(t.half)));
                }
                continue;
            }
            const Vec3 way = result.x[i] * (1 / size);
            const Vec3 from_middle = cross(t.middle, way);
            const double angle = angle_apart(t.middle, way);
            // Away from the middle, and for a cone also around it.
            const Vec3 axis = hinged ? t.hinge * (dot(t.hinge, from_middle) < 0 ? -1.0 : 1.0)
                                     : (angle > 1e-9 ? normalized(from_middle) : square_to(way));
            const auto turn = [&](Vec3 side, double back, double onward) {
                c.add(*this, i, wrench_sideways(t, side), side, -smaller(back, most_turn) * size,
                      smaller(onward, most_turn) * size);
            };
            turn(cross(axis, way), t.half + angle, larger(0, t.half - angle));
            if (!hinged) turn(axis, most_turn, most_turn);
        }
        return c;
    }

    double half_strength(std::size_t first) const {
        const double sum = gram[first][first] + gram[first + 1][first + 1] +
                           gram[first + 2][first + 2];
        return sum > 0 ? sum : 1;
    }
    void ignore_half(std::size_t first) {
        for (std::size_t r = first; r < first + 3; ++r) {
            Vec6 unit{};
            unit[r] = 1;
            p.ignored[p.ignored_count++] = unit;
        }
    }
    // Solves with the softness that is set. Starting from zero it takes many small steps to large
    // multipliers, so begin softer and work down.
    void solve_from_afar() {
        const Mat6 softness = p.softness;
        for (const double softer : {1e6, 1e4, 1e2, 1.0}) {
            for (std::size_t r = 0; r < 6; ++r) {
                for (std::size_t c = 0; c < 6; ++c) p.softness[r][c] = softer * softness[r][c];
            }
            solve_mounts(p, limit, result);
        }
        follow();
    }
    void restart() {
        p.center = {};
        result.multipliers = {};
    }

    // As close to `wanted` as possible, where the half that starts at row `first` matters
    // infinitely more than the other.
    void approach_in_order(const Vec6& wanted, std::size_t first) {
        const std::size_t second = 3 - first;
        restart();
        // The important half alone, moving to the closest point that is not far from the last
        // one until that stops moving.
        const std::array<Vec6, 9> kept = p.ignored;
        p.ignored_count = 0;  // the rest of the noise matters only to the whole
        ignore_half(second);
        p.target = {};
        for (std::size_t r = first; r < first + 3; ++r) p.target[r] = wanted[r];
        p.softness = {};
        const double strength = half_strength(first);
        const double excess = larger(1, half_length(wanted, first) / std::sqrt(strength));
        for (std::size_t r = 0; r < 6; ++r) p.softness[r][r] = 1e-6 * strength * excess;
        Vec6 best{};
        for (int pass = 0; pass < 8; ++pass) {
            if (pass == 0) solve_from_afar();
            else solve_mounts(p, limit, result);
            follow();
            Vec6 change = result.achieved;
            add_scaled(change, best, -1);
            best = result.achieved;
            p.center = result.x;
            if (std::sqrt(dot6(change, change)) <= 1e-9 * std::sqrt(strength)) break;
        }

        // Then the other half, holding the first where it is.
        restart();
        p.ignored = kept;
        p.ignored_count = noise_count;
        p.softness = {};
        soften(1e-10, first, first + 3);
        const double other = half_strength(second);
        const double too_much = larger(1, half_length(wanted, second) / std::sqrt(other));
        for (std::size_t r = 0; r < 3; ++r) {
            p.softness[second + r][second + r] = 1e-5 * other * too_much;
            p.target[first + r] = best[first + r];
            p.target[second + r] = wanted[second + r];
        }
        Vec6 last{};
        for (int pass = 0; pass < 12; ++pass) {
            if (pass == 0) solve_from_afar();
            else solve_mounts(p, limit, result);
            follow();
            double change = 0;
            for (std::size_t r = 0; r < 3; ++r) {
                const double slip = best[first + r] - result.achieved[first + r];
                p.target[first + r] += slip;
                change = larger(change, std::abs(slip) / std::sqrt(strength));
                change = larger(change, std::abs(result.achieved[second + r] - last[second + r]) /
                                            std::sqrt(other));
            }
            last = result.achieved;
            p.center = result.x;
            if (change <= 1e-9) break;
        }
    }

    // The largest common share of the request.
    void approach_in_proportion(const Vec6& wanted) {
        // Getting the share right is worth this much more than sparing the thrusters.
        constexpr double eagerness = 1e3;
        restart();
        p.share_center = eagerness;
        for (std::size_t r = 0; r < 6; ++r) p.share_column[r] = -wanted[r] / eagerness;
        ignore_some(p, p.share_column);
        p.softness = {};
        soften(1e-9, 0, 6);
        p.target = {};
        const double goal = relative_size(wanted);
        for (int pass = 0; pass < 14; ++pass) {
            if (pass == 0) solve_from_afar();
            else solve_mounts(p, limit, result);
            follow();
            Vec6 left = real_total();
            for (double& entry : left) entry = -entry;
            ignore_some(p, left);
            if (relative_size(left) <= 1e-12 * goal) break;
            add_scaled(p.target, left, 1);
        }
        p.share_center = 0;
        p.share_column = {};
        result.share = 0;
    }

    // The part of a request that the thrusters can push towards, however weakly.
    Vec6 possible_part(const Vec6& wanted) {
        // So small a piece of the request that no thrust comes near its cap.
        const double piece = 1e-6 / relative_size(wanted);
        restart();
        for (std::size_t r = 0; r < 6; ++r) p.target[r] = wanted[r] * piece;
        p.softness = {};
        const double strength = half_strength(force_rows) + half_strength(torque_rows);
        for (std::size_t r = 0; r < 6; ++r) p.softness[r][r] = 1e-6 * strength;
        Vec6 best{};
        for (int pass = 0; pass < 8; ++pass) {
            if (pass == 0) solve_from_afar();
            else solve_mounts(p, limit, result);
            follow();
            Vec6 change = result.achieved;
            add_scaled(change, best, -1);
            best = result.achieved;
            p.center = result.x;
            if (relative_size(change) <= 1e-9 * relative_size(p.target)) break;
        }
        for (double& entry : best) entry /= piece;
        return best;
    }

    // The best answer to a request. Returns whether that is all of it.
    bool answer(const Vec6& request, Priority priority) {
        for (std::size_t i = 0; i < p.count; ++i) shape_set(p.mount[i]);
        restart();
        allow_more();
        Vec6 wanted = request;
        ignore_some(p, wanted);
        Vec6 lost = request;
        add_scaled(lost, wanted, -1);
        // If next to nothing is lost, the best answer is still to deliver the rest.
        const double lost_share = dot6(lost, lost) / dot6(request, request);
        const bool complete = lost_share <= 1e-12;
        if (lost_share <= 1e-6 && deliver(wanted)) return complete;
        allow_more();
        switch (priority) {
            case Priority::TorqueFirst: approach_in_order(request, torque_rows); break;
            case Priority::ForceFirst: approach_in_order(request, force_rows); break;
            case Priority::Balanced: {
                const Vec6 part = possible_part(wanted);
                allow_more();
                approach_in_proportion(part);
                break;
            }
        }
        // This close it may have been possible after all.
        return complete && relative_size(left_of(wanted)) <= 1e-2 * relative_size(wanted) &&
               finish(wanted);
    }
};

// The directions a thruster can take given enough time.
void set_travel(const Thruster& thruster, Vec3 gimbal, Mount& t) {
    const Vec3 nominal = normalized(thruster.direction);
    t.half = 0;
    t.hinge = {};
    t.middle = thrust_direction(thruster, gimbal);
    if (can_swivel(thruster) && thruster.gimbal.kind == GimbalKind::Cone) {
        t.middle = nominal;
        t.half = smaller(thruster.gimbal.max_angle, 90_deg);
    } else if (can_swivel(thruster)) {
        const Gimbal& g = thruster.gimbal;
        t.hinge = normalized(g.axis);
        t.lean = dot(t.hinge, nominal);
        t.flat = length(nominal - t.hinge * t.lean);
        if (std::abs(t.lean) < 1e-12) t.lean = 0;
        t.half = smaller(0.5 * (g.max_angle - g.min_angle), 90_deg);
        t.middle = in_plane(
            t, thrust_direction(thruster, t.hinge * (0.5 * (g.max_angle + g.min_angle))));
    }
    t.ahead = in_plane(t, thrust_direction(thruster, gimbal));
}

// The deflection that makes the thruster point along `direction`, which is in the plane of the
// hinge if it has one.
Vec3 gimbal_towards(const Thruster& thruster, const Mount& travel, Vec3 direction) {
    const Gimbal& g = thruster.gimbal;
    if (g.kind == GimbalKind::Hinge) {
        const double from_middle = std::atan2(dot(travel.hinge, cross(travel.middle, direction)),
                                              dot(travel.middle, direction));
        const double angle = 0.5 * (g.max_angle + g.min_angle) + from_middle;
        return travel.hinge * clamp_to(angle, g.min_angle, g.max_angle);
    }
    const Vec3 across = cross(travel.middle, direction);
    const double angle = std::atan2(length(across), dot(travel.middle, direction));
    return normalized(across) * smaller(angle, g.max_angle);
}

}  // namespace

Vec3 usable_gimbal(const Thruster& thruster, Vec3 gimbal) {
    const Gimbal& g = thruster.gimbal;
    if (!is_finite(gimbal) || g.kind == GimbalKind::Fixed) return {};
    if (g.kind == GimbalKind::Hinge) {
        const Vec3 axis = normalized(g.axis);
        return axis * clamp_to(dot(axis, gimbal), g.min_angle, g.max_angle);
    }
    const Vec3 nominal = normalized(thruster.direction);
    const double along = dot(gimbal, nominal);
    // Leave a proper deflection exactly as it is.
    if (std::abs(along) > 1e-15 * length(gimbal)) gimbal = gimbal - nominal * along;
    const double angle = length(gimbal);
    return angle > g.max_angle ? gimbal * (g.max_angle / angle) : gimbal;
}

void steer(const Ship& ship, const Vec6& request, double dt, Steering& s) {
    const std::size_t count = ship.thrusters.size();
    const Layout layout = make_swivel_layout(ship);
    Planner planner;
    Mounts& p = planner.p;
    p.count = count;
    p.ignored_count = planner.noise_count = layout.dropped_count;
    for (std::size_t k = 0; k < layout.dropped_count; ++k) p.ignored[k] = layout.dropped[k];
    Vec6 wanted = request;
    ignore_some(p, wanted);

    std::array<bool, max_thrusters> moves{};
    for (std::size_t i = 0; i < count; ++i) {
        const Thruster& thruster = ship.thrusters[i];
        Mount& t = p.mount[i];
        if (!s.usable[i] || !(s.highest[i] > 0)) continue;
        moves[i] = can_swivel(thruster);
        t.arm = (thruster.position - ship.body.center_of_mass) * (1 / layout.length_scale);
        t.weight = std::sqrt(thruster.max_thrust / layout.force_scale);
        t.least = s.lowest[i] / (layout.force_scale * t.weight);
        t.most = s.highest[i] / (layout.force_scale * t.weight);
        set_travel(thruster, s.gimbal[i], t);
    }
    planner.measure_strength();

    // First as if nozzles could swing round in no time.
    s.possible = planner.answer(request, ship.settings.priority);
    // One that cannot run gently is either off or at its minimum or more, which changes the angle
    // it takes to make the same torque.
    bool rounded = false;
    for (std::size_t i = 0; i < count; ++i) {
        Mount& t = p.mount[i];
        const double minimum = t.weight > 0 ? s.minimum[i] / (layout.force_scale * t.weight) : 0;
        const double use = length(planner.result.x[i]);
        if (!moves[i] || !(use > 0) || t.least > 0 || use >= minimum) continue;
        rounded = true;
        if (use >= (s.was_on[i] ? 0.35 : 0.65) * minimum) {
            t.least = minimum;
            t.ahead = normalized(planner.result.x[i]);
        } else {
            t.most = 0;
        }
    }
    if (rounded) planner.answer(request, ship.settings.priority);

    // Then move towards that. Mostly it is within reach.
    std::array<Vec3, max_thrusters> now{}, goal{}, ideal = planner.result.x;
    std::array<double, max_thrusters> reach{};
    std::array<bool, max_thrusters> held{};
    bool all_there = true, any_worth_it = false, any_held = false, ideal_is_near = s.possible;
    const std::array<Mount, max_thrusters> travel = p.mount;
    for (std::size_t i = 0; i < count; ++i) {
        if (!moves[i]) continue;
        Mount& t = p.mount[i];
        now[i] = in_plane(t, thrust_direction(ship.thrusters[i], s.gimbal[i]));
        reach[i] = smaller(ship.thrusters[i].gimbal.max_rate * dt, pi);
        if (length(ideal[i]) <= as_good_as_off * t.most) ideal[i] = {};
        const double use = length(ideal[i]);
        held[i] = !(use > 0) || (!(use > worth_turning * t.most) && !(t.least > 0));
        goal[i] = held[i] ? now[i] : in_plane(t, ideal[i]);
        any_worth_it = any_worth_it || !held[i];
        any_held = any_held || (held[i] && use > 0);
        if (use > 0 && angle_apart(now[i], normalized(ideal[i])) > reach[i]) ideal_is_near = false;
        all_there = all_there && angle_apart(now[i], goal[i]) <= reach[i];
    }

    bool exact = all_there && !any_held;
    if (!exact && s.possible && any_worth_it) {
        // Perhaps small changes in the angles are enough for the others to make up for those that
        // are not there yet.
        for (const bool all : {false, true}) {
            if (all && !any_held) break;
            for (std::size_t i = 0; i < count; ++i) {
                Mount& t = p.mount[i];
                t = travel[i];
                if (moves[i]) {
                    const Lens lens = lens_between(t.middle, t.half, now[i],
                                                   held[i] && !all ? 0 : reach[i]);
                    t.middle = lens.middle;
                    t.half = lens.half;
                    t.ahead = swing_towards(travel[i], now[i], goal[i], lens.half);
                }
                shape_set(t);
            }
            planner.restart();
            planner.allow_more();
            p.center = ideal;
            if (planner.deliver(wanted)) {
                exact = true;
                for (std::size_t i = 0; i < count; ++i) {
                    if (length(planner.result.x[i]) > as_good_as_off * p.mount[i].most &&
                        moves[i]) {
                        goal[i] = in_plane(travel[i], planner.result.x[i]);
                    }
                }
                break;
            }
        }
    }
    if (!exact && ideal_is_near) {
        exact = true;
        for (std::size_t i = 0; i < count; ++i) {
            if (moves[i] && !(ideal[i] == Vec3{})) goal[i] = in_plane(travel[i], ideal[i]);
        }
    }
    s.iterations += planner.result.iterations;

    for (std::size_t i = 0; i < count; ++i) {
        if (!moves[i]) continue;
        const Vec3 next = swing_towards(travel[i], now[i], goal[i], reach[i]);
        if (!(next == now[i])) s.gimbal[i] = gimbal_towards(ship.thrusters[i], travel[i], next);
        // One that stays where it is, having next to nothing to do, is as good as a fixed one.
        if (exact || held[i] || angle_apart(next, normalized(ideal[i])) <= 1e-9) continue;
        const double unit = layout.force_scale * travel[i].weight;
        const double use = length(ideal[i]) * unit;
        const double enough = use > 0 ? larger(use, s.minimum[i]) : 0;
        s.highest[i] = smaller(s.highest[i], larger(s.lowest[i], enough));
    }
}

}  // namespace jetselect::detail
