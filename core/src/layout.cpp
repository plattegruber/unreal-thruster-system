#include "layout.h"

#include <cmath>
#include <utility>

#include "linear_program.h"

namespace jetselect::detail {

using namespace jetselect::literals;

namespace {

constexpr double weakest_grip = 1e-6;
// Below this an entry of a column is what rounding left of a zero.
constexpr double no_grip = 1e-12;

// True if every direction of the symmetric matrix `a` is comfortably well represented, in
// which case nothing can need dropping. Cholesky with pivoting, stopping at a small pivot.
bool is_well_conditioned(Mat6 a, double smallest_pivot) {
    for (std::size_t k = 0; k < 6; ++k) {
        std::size_t best = k;
        for (std::size_t i = k + 1; i < 6; ++i) {
            if (a[i][i] > a[best][best]) best = i;
        }
        if (!(a[best][best] > smallest_pivot)) return false;
        std::swap(a[k], a[best]);
        for (Vec6& row : a) std::swap(row[k], row[best]);
        for (std::size_t i = k + 1; i < 6; ++i) {
            const double factor = a[i][k] / a[k][k];
            for (std::size_t j = k + 1; j < 6; ++j) a[i][j] -= factor * a[k][j];
        }
    }
    return true;
}

// Eigenvectors of the symmetric matrix `a`, as rows, by Jacobi rotations.
Mat6 symmetric_eigenvectors(Mat6 a) {
    Mat6 vectors{};
    for (std::size_t i = 0; i < 6; ++i) vectors[i][i] = 1;

    for (int sweep = 0; sweep < 30; ++sweep) {
        bool rotated = false;
        for (std::size_t p = 0; p < 6; ++p) {
            for (std::size_t q = p + 1; q < 6; ++q) {
                if (std::abs(a[p][q]) <= 1e-17 * (std::abs(a[p][p]) + std::abs(a[q][q]))) continue;
                rotated = true;
                const double theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
                const double t =
                    (theta >= 0 ? 1.0 : -1.0) / (std::abs(theta) + std::hypot(theta, 1.0));
                const double c = 1 / std::hypot(t, 1.0);
                const double s = t * c;
                for (std::size_t k = 0; k < 6; ++k) {
                    const double kp = a[k][p], kq = a[k][q];
                    a[k][p] = c * kp - s * kq;
                    a[k][q] = s * kp + c * kq;
                }
                for (std::size_t k = 0; k < 6; ++k) {
                    const double pk = a[p][k], qk = a[q][k];
                    a[p][k] = c * pk - s * qk;
                    a[q][k] = s * pk + c * qk;
                }
                a[p][q] = a[q][p] = 0;
                for (std::size_t k = 0; k < 6; ++k) {
                    const double pk = vectors[p][k], qk = vectors[q][k];
                    vectors[p][k] = c * pk - s * qk;
                    vectors[q][k] = s * pk + c * qk;
                }
            }
        }
        if (!rotated) break;
    }
    return vectors;
}

using Choice = std::array<bool, max_ways>;  // of columns

Mat6 gram_of(const Layout& layout, const Choice& chosen) {
    Mat6 gram{};
    for (std::size_t i = 0; i < layout.count; ++i) {
        if (!chosen[i]) continue;
        const Vec6& a = layout.column[i];
        for (std::size_t r = 0; r < 6; ++r) {
            for (std::size_t c = 0; c < 6; ++c) gram[r][c] += a[r] * a[c];
        }
    }
    return gram;
}

struct Directions {
    std::size_t count = 0;
    std::array<Vec6, 6> way{};
};

void remove_along(const Vec6& direction, Vec6& v) {
    const double along = dot6(direction, v);
    for (std::size_t r = 0; r < 6; ++r) v[r] -= along * direction[r];
}

// Adds what the directions in `from` have square to those in `to`. The most first, since scaling
// up a small remainder scales up its rounding error as well.
void add_rest(Directions from, Directions& to) {
    for (std::size_t k = 0; k < to.count; ++k) {
        for (Vec6& way : from.way) remove_along(to.way[k], way);
    }
    while (to.count < 6) {
        Vec6 most{};
        for (const Vec6& way : from.way) {
            if (dot6(way, way) > dot6(most, most)) most = way;
        }
        const double length = std::sqrt(dot6(most, most));
        if (length < 1e-3) return;
        for (double& entry : most) entry /= length;
        for (int pass = 0; pass < 2; ++pass) {
            for (Vec6& way : from.way) remove_along(most, way);
        }
        to.way[to.count++] = most;
    }
}

// The same directions, but with every axis of the ship that is a rounding error away from being
// among them taken as it is. Removing an axis leaves true zeros. Removing one that leans by 1e-8
// leaves a row of 1e-8, which the solvers would take for something to balance.
Directions along_axes(const Directions& found) {
    Directions out;
    for (std::size_t r = 0; r < 6; ++r) {
        Vec6 axis{}, rest{};
        axis[r] = rest[r] = 1;
        for (std::size_t k = 0; k < found.count; ++k) remove_along(found.way[k], rest);
        if (dot6(rest, rest) < weakest_grip * weakest_grip) out.way[out.count++] = axis;
    }
    add_rest(found, out);
    return out;
}

// Directions among rows first..last-1, looking at those rows alone, in which none of the chosen
// columns has a proper grip. Removes them from the chosen columns.
Directions drop_weak_directions(Layout& layout, const Choice& chosen, std::size_t first,
                                std::size_t last) {
    Mat6 gram = gram_of(layout, chosen);
    for (std::size_t r = 0; r < 6; ++r) {
        for (std::size_t c = 0; c < 6; ++c) {
            const bool inside = r >= first && r < last && c >= first && c < last;
            if (!inside) gram[r][c] = 0;
        }
    }
    Directions weak;
    for (Vec6 direction : symmetric_eigenvectors(gram)) {
        double size = 0, grip = 0;
        for (std::size_t r = first; r < last; ++r) size += direction[r] * direction[r];
        if (size < 0.5) continue;  // one of the rows left out
        for (std::size_t i = 0; i < layout.count; ++i) {
            if (chosen[i]) grip = larger(grip, std::abs(dot6(direction, layout.column[i])));
        }
        if (!(grip < weakest_grip)) continue;
        weak.way[weak.count++] = direction;
    }
    weak = along_axes(weak);
    for (std::size_t i = 0; i < layout.count; ++i) {
        for (std::size_t k = 0; k < weak.count && chosen[i]; ++k) {
            remove_along(weak.way[k], layout.column[i]);
        }
    }
    return weak;
}

Directions drop_all_weak_directions(Layout& layout, const Choice& chosen) {
    // Force and torque on their own first: a tilt of 1e-7 couples the two so neatly that the
    // whole wrench shows nothing wrong. The last call finds the earlier directions again.
    drop_weak_directions(layout, chosen, force_rows, force_rows + 3);
    drop_weak_directions(layout, chosen, torque_rows, torque_rows + 3);
    return drop_weak_directions(layout, chosen, 0, 6);
}

}  // namespace

double half_length(const Vec6& v, std::size_t first) {
    return std::hypot(v[first], v[first + 1], v[first + 2]);
}

double dot6(const Vec6& a, const Vec6& b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3] + a[4] * b[4] + a[5] * b[5];
}

Vec6 Layout::to_scaled(const Wrench& w) const {
    const Vec3 f = w.force * (1 / force_scale);
    const Vec3 t = w.torque * (1 / force_scale) * (1 / length_scale);
    return {f.x, f.y, f.z, t.x, t.y, t.z};
}

Vec3 square_to(Vec3 v) {
    return normalized(cross(v, std::abs(v.x) < 0.7 ? Vec3{1, 0, 0} : Vec3{0, 1, 0}));
}

Vec3 thrust_direction(const Thruster& thruster, Vec3 gimbal) {
    const Vec3 nominal = normalized(thruster.direction);
    if (gimbal == Vec3{}) return nominal;
    return normalized(rotate(Quat::from_rotation_vector(gimbal), nominal));
}

bool can_swivel(const Thruster& thruster) {
    const Gimbal& g = thruster.gimbal;
    const bool any_range = g.kind == GimbalKind::Cone ? g.max_angle > 0 : g.max_angle > g.min_angle;
    return g.kind != GimbalKind::Fixed && any_range &&
           thruster.availability != Availability::Disabled && thruster.max_thrust > 0;
}

namespace {

// Sets the scales. Returns false if there is no thrust at all.
bool measure(const Ship& ship, Layout& layout) {
    double total = 0, furthest = 0;
    for (const Thruster& t : ship.thrusters) {
        if (t.availability == Availability::Disabled || t.max_thrust <= 0) continue;
        total += t.max_thrust;
        furthest = larger(furthest, length(t.position - ship.body.center_of_mass));
    }
    if (total <= 0) return false;
    layout.force_scale = total;
    // The radius of gyration stands in for the size of the ship when every thruster is at,
    // or a rounding error away from, the centre of mass.
    const Mat3& j = ship.body.inertia;
    const double gyration =
        std::sqrt(larger(larger(j(0, 0), j(1, 1)), j(2, 2)) / ship.body.mass);
    layout.length_scale = larger(furthest, gyration);
    return true;
}

void add_column(const Ship& ship, std::size_t thruster, Vec3 direction, double cap, bool stuck,
                Layout& layout) {
    const std::size_t i = layout.count++;
    const Thruster& t = ship.thrusters[thruster];
    const Vec3 arm = (t.position - ship.body.center_of_mass) * (1 / layout.length_scale);
    const Vec3 m = cross(arm, direction);
    layout.column[i] = {direction.x, direction.y, direction.z, m.x, m.y, m.z};
    layout.cap[i] = cap;
    layout.stuck[i] = stuck;
    layout.ways[i] = 1;
    layout.thruster[i] = static_cast<std::uint32_t>(thruster);
}

// A combination cancels a thruster if this comes to less than the thrust of that one. So a stray
// wrench of up to about 1e-5 of it counts as nothing, and a million times as much thrust of the
// others is too much.
constexpr double cost_of_thrust = 1e-6, cost_of_stray = 1e5;

// Solves a * x = b for a symmetric positive definite `a`. False if it is not.
bool solve_definite(Mat6 a, Vec6& b) {
    for (std::size_t k = 0; k < 6; ++k) {
        if (!(a[k][k] > 0)) return false;
        for (std::size_t i = k + 1; i < 6; ++i) {
            const double factor = a[i][k] / a[k][k];
            for (std::size_t j = k + 1; j < 6; ++j) a[i][j] -= factor * a[k][j];
            b[i] -= factor * b[k];
        }
    }
    for (std::size_t k = 6; k-- > 0;) {
        for (std::size_t j = k + 1; j < 6; ++j) b[k] -= a[k][j] * b[j];
        b[k] /= a[k][k];
    }
    return true;
}

// Settles most columns without a linear program. Starts with all thrusters at full and goes, by
// Newton steps that keep every thrust above zero, to where they add up to nothing. Those that can
// be cancelled are then well above zero. On the way there may turn up a direction in which some
// push and none pushes back: those cannot. Clears `open` for the settled ones.
void settle_most(Layout& layout, Choice& open) {
    std::array<double, max_ways> x{};
    for (std::size_t i = 0; i < layout.count; ++i) x[i] = open[i] ? 1 : 0;
    for (int step = 0; step < 12; ++step) {
        Vec6 sum{};
        Mat6 matrix{};
        double total = 0;
        for (std::size_t i = 0; i < layout.count; ++i) {
            if (!(x[i] > 0)) continue;
            const Vec6& a = layout.column[i];
            total += x[i];
            for (std::size_t r = 0; r < 6; ++r) {
                sum[r] += a[r] * x[i];
                for (std::size_t c = 0; c < 6; ++c) matrix[r][c] += a[r] * a[c] * x[i] * x[i];
            }
        }
        double cost = cost_of_thrust * total;
        for (std::size_t r = 0; r < 6; ++r) cost += cost_of_stray * std::abs(sum[r]);
        bool all = true;
        for (std::size_t i = 0; i < layout.count; ++i) {
            if (!(x[i] > 0)) continue;
            if (x[i] > cost) {
                layout.balanced[i] = true;
                open[i] = false;
            }
            all = all && !open[i];
        }
        if (all) return;

        double trace = 0;
        for (std::size_t r = 0; r < 6; ++r) trace += matrix[r][r];
        for (std::size_t r = 0; r < 6; ++r) matrix[r][r] += 1e-13 * trace;
        Vec6 way = sum;
        if (!solve_definite(matrix, way)) return;
        const double size = std::sqrt(dot6(way, way));
        if (!(size > 0)) return;

        double back = 0, most = 0;
        for (std::size_t i = 0; i < layout.count; ++i) {
            if (!(x[i] > 0)) continue;
            const double along = dot6(way, layout.column[i]);
            back = larger(back, -along / size);
            most = larger(most, along * x[i]);
        }
        const double clear = larger(1e-4, 2 * back / cost_of_thrust);
        const double share = most > 0.9 ? 0.9 / most : 1;
        for (std::size_t i = 0; i < layout.count; ++i) {
            if (!(x[i] > 0)) continue;
            const double along = dot6(way, layout.column[i]);
            if (along / size > clear && open[i]) {
                open[i] = false;
                x[i] = 0;
            }
            x[i] *= 1 - share * along * x[i];
        }
    }
}

// Finds out how the others can cancel column i at the least effort. Returns false if they cannot.
bool cancel(const Layout& layout, const Choice& usable, std::size_t i, LinearResult& found) {
    LinearProgram lp;
    lp.count = layout.count;
    for (std::size_t j = 0; j < layout.count; ++j) {
        if (!usable[j] || j == i) continue;
        lp.column[j] = layout.column[j];
        lp.upper[j] = infinity;
        lp.cost[j] = cost_of_thrust;
    }
    for (std::size_t r = 0; r < 6; ++r) {
        lp.target[r] = -layout.column[i][r];
        for (const double sign : {1.0, -1.0}) {
            lp.column[lp.count][r] = sign;
            lp.upper[lp.count] = infinity;
            lp.cost[lp.count++] = cost_of_stray;
        }
    }
    solve_linear(lp, found);
    double cost = 0;
    for (std::size_t j = 0; j < lp.count; ++j) cost += lp.cost[j] * found.x[j];
    // Those that take part are cancelled by the rest, unless their part is a tiny one.
    for (std::size_t j = 0; j < layout.count; ++j) found.x[j] = found.x[j] > cost ? 1 : 0;
    return found.feasible && cost < 1;
}

void drop_noise(Layout& layout) {
    Choice all{};
    for (std::size_t i = 0; i < layout.count; ++i) all[i] = layout.cap[i] > 0;
    Directions dropped;
    if (!is_well_conditioned(gram_of(layout, all), 1e-6)) {
        dropped = drop_all_weak_directions(layout, all);
    }
    layout.dropped_count = dropped.count;
    find_balanced(layout);
    // This finds the ones above again.
    add_rest(drop_all_weak_directions(layout, layout.balanced), dropped);
    layout.one_way_count = dropped.count - layout.dropped_count;
    layout.dropped = dropped.way;
    for (std::size_t i = 0; i < layout.count; ++i) {
        for (double& entry : layout.column[i]) {
            if (std::abs(entry) < no_grip) entry = 0;
        }
    }
}

// Directions that between them span what a movable thruster can do.
struct Fan {
    std::array<Vec3, 9> way{};
    std::size_t count = 0;
};

Fan fan_of(const Thruster& t) {
    const Vec3 nominal = normalized(t.direction);
    const Gimbal& g = t.gimbal;
    Fan fan;
    if (t.availability == Availability::StuckOn) {
        // Steady thrust along the nominal direction, and a bit to every side.
        const auto to_side = [&](Vec3 way) { fan.way[fan.count++] = way; };
        if (g.kind == GimbalKind::Hinge) {
            const Vec3 side = normalized(cross(g.axis, nominal));
            if (g.max_angle > 0) to_side(side);
            if (g.min_angle < 0) to_side(-side);
        } else {
            const Vec3 side = square_to(nominal), other = cross(nominal, side);
            for (const Vec3 way : {side, other, -side, -other}) to_side(way);
        }
        return fan;
    }
    if (g.kind == GimbalKind::Hinge) {
        const double span = g.max_angle - g.min_angle;
        const int gaps = span > 135_deg ? 4 : span > 90_deg ? 3 : span > 45_deg ? 2 : 1;
        for (int k = 0; k <= gaps; ++k) {
            const double angle = g.min_angle + span * k / gaps;
            fan.way[fan.count++] = thrust_direction(t, normalized(g.axis) * angle);
        }
        return fan;
    }
    const Vec3 side = square_to(nominal), other = cross(nominal, side);
    if (g.max_angle > 20_deg) fan.way[fan.count++] = nominal;
    for (const double angle : {g.max_angle, 0.5 * g.max_angle}) {
        for (const Vec3 axis : {side, other, -side, -other}) {
            fan.way[fan.count++] = thrust_direction(t, axis * angle);
        }
        if (g.max_angle <= 60_deg) break;
    }
    return fan;
}

// How far a stuck thruster may lean, as a share of its thrust along the nominal direction and
// to the side.
struct Lean {
    double along = 1;
    double aside = 0;
};

Lean lean_of(const Gimbal& g) {
    double angle = g.max_angle;
    if (g.kind == GimbalKind::Hinge) {
        angle = g.min_angle < 0 && g.max_angle > 0 ? smaller(-g.min_angle, g.max_angle)
                                                   : larger(-g.min_angle, g.max_angle);
    }
    angle = smaller(angle, 45_deg);
    return {std::cos(angle), std::sin(angle)};
}

}  // namespace

Layout make_layout(const Ship& ship, const Gimbals* gimbals) {
    Layout layout;
    if (!measure(ship, layout)) {
        layout.count = ship.thrusters.size();
        for (std::size_t i = 0; i < layout.count; ++i) {
            layout.ways[i] = 1;
            layout.thruster[i] = static_cast<std::uint32_t>(i);
        }
        return layout;
    }
    for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
        const Thruster& t = ship.thrusters[i];
        if (t.availability == Availability::Disabled || t.max_thrust <= 0) {
            layout.ways[i] = 1;
            layout.thruster[i] = static_cast<std::uint32_t>(i);
            ++layout.count;
            continue;
        }
        add_column(ship, i, thrust_direction(t, gimbals ? (*gimbals)[i] : Vec3{}),
                   t.max_thrust / layout.force_scale,
                   t.availability == Availability::StuckOn, layout);
    }
    drop_noise(layout);
    return layout;
}

Layout make_swivel_layout(const Ship& ship) {
    Layout layout;
    if (!measure(ship, layout)) return make_layout(ship);

    // Hand out the spare columns, strongest thruster first.
    std::array<bool, max_thrusters> swivels{};
    std::size_t spare = max_ways - ship.thrusters.size();
    while (true) {
        std::size_t next = ship.thrusters.size();
        std::size_t next_needs = 0;
        for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
            const Thruster& t = ship.thrusters[i];
            if (swivels[i] || !can_swivel(t)) continue;
            if (next < ship.thrusters.size() && t.max_thrust <= ship.thrusters[next].max_thrust) {
                continue;
            }
            const std::size_t needs = fan_of(t).count;
            if (needs > spare) continue;
            next = i;
            next_needs = needs;
        }
        if (next == ship.thrusters.size()) break;
        swivels[next] = true;
        spare -= next_needs;
    }

    for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
        const Thruster& t = ship.thrusters[i];
        if (t.availability == Availability::Disabled || t.max_thrust <= 0) continue;
        const bool stuck = t.availability == Availability::StuckOn;
        const double cap = t.max_thrust / layout.force_scale;
        if (!swivels[i]) {
            add_column(ship, i, thrust_direction(t), cap, stuck, layout);
            continue;
        }
        const Fan fan = fan_of(t);
        const Lean lean = stuck ? lean_of(t.gimbal) : Lean{};
        if (stuck) add_column(ship, i, thrust_direction(t), cap * lean.along, true, layout);
        for (std::size_t k = 0; k < fan.count; ++k) {
            add_column(ship, i, fan.way[k], stuck ? cap * lean.aside : cap, false, layout);
            layout.ways[layout.count - 1] = static_cast<std::uint8_t>(fan.count);
        }
        layout.shared = layout.shared || fan.count > 1;
    }
    drop_noise(layout);
    return layout;
}

Layout keep_only(const Layout& layout, const std::array<bool, max_ways>& in_use) {
    Layout kept = layout;
    bool all = true;
    for (std::size_t i = 0; i < kept.count; ++i) {
        if (in_use[i] || !(kept.cap[i] > 0)) continue;
        kept.cap[i] = 0;
        all = false;
    }
    if (!all) drop_noise(kept);
    return kept;
}

void find_balanced(Layout& layout) {
    Choice usable{};
    for (std::size_t i = 0; i < layout.count; ++i) {
        usable[i] = layout.cap[i] > 0 && !layout.stuck[i];
    }
    layout.balanced = {};
    Choice open = usable;
    settle_most(layout, open);
    for (std::size_t i = 0; i < layout.count; ++i) {
        LinearResult others;
        if (!open[i] || layout.balanced[i] || !cancel(layout, usable, i, others)) continue;
        layout.balanced[i] = true;
        for (std::size_t j = 0; j < layout.count; ++j) {
            layout.balanced[j] = layout.balanced[j] || others.x[j] > 0;
        }
    }
}

double remove_dropped(const Layout& layout, Vec6& v) {
    double removed = 0;
    for (std::size_t k = 0; k < layout.dropped_count; ++k) {
        const double along = dot6(layout.dropped[k], v);
        removed += along * along;
        remove_along(layout.dropped[k], v);
    }
    return std::sqrt(removed);
}

bool remove_one_way_noise(const Layout& layout, double size, Vec6& v) {
    bool any = false;
    for (std::size_t k = 0; k < layout.one_way_count; ++k) {
        const Vec6& way = layout.dropped[layout.dropped_count + k];
        const double along = std::abs(dot6(way, v));
        if (!(along > 0) || along > weakest_grip * size) continue;
        remove_along(way, v);
        any = true;
    }
    return any;
}

}  // namespace jetselect::detail
