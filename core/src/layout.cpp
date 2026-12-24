#include "layout.h"

#include <cmath>
#include <utility>

namespace jetselect::detail {
namespace {

constexpr double weakest_grip = 1e-6;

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

Mat6 gram_of(const Layout& layout) {
    Mat6 gram{};
    for (std::size_t i = 0; i < layout.count; ++i) {
        if (layout.cap[i] <= 0) continue;
        const Vec6& a = layout.column[i];
        for (std::size_t r = 0; r < 6; ++r) {
            for (std::size_t c = 0; c < 6; ++c) gram[r][c] += a[r] * a[c];
        }
    }
    return gram;
}

// Drops every direction of weak grip among rows first..last-1, looking at those rows alone.
void drop_weak_directions(Layout& layout, std::size_t first, std::size_t last) {
    Mat6 gram = gram_of(layout);
    for (std::size_t r = 0; r < 6; ++r) {
        for (std::size_t c = 0; c < 6; ++c) {
            const bool inside = r >= first && r < last && c >= first && c < last;
            if (!inside) gram[r][c] = 0;
        }
    }
    layout.dropped_count = 0;
    for (Vec6 direction : symmetric_eigenvectors(gram)) {
        double size = 0, grip = 0;
        for (std::size_t r = first; r < last; ++r) size += direction[r] * direction[r];
        if (size < 0.5) continue;  // one of the rows left out
        for (std::size_t i = 0; i < layout.count; ++i) {
            if (layout.cap[i] > 0) {
                grip = larger(grip, std::abs(dot6(direction, layout.column[i])));
            }
        }
        if (grip < weakest_grip) layout.dropped[layout.dropped_count++] = direction;
    }
    for (std::size_t i = 0; i < layout.count; ++i) remove_dropped(layout, layout.column[i]);
}

}  // namespace

double dot6(const Vec6& a, const Vec6& b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3] + a[4] * b[4] + a[5] * b[5];
}

Vec6 Layout::to_scaled(const Wrench& w) const {
    const Vec3 f = w.force * (1 / force_scale);
    const Vec3 t = w.torque * (1 / force_scale) * (1 / length_scale);
    return {f.x, f.y, f.z, t.x, t.y, t.z};
}

Vec3 thrust_direction(const Thruster& thruster) { return normalized(thruster.direction); }

Layout make_layout(const Ship& ship) {
    Layout layout;
    layout.count = ship.thrusters.size();

    double total = 0, furthest = 0;
    for (const Thruster& t : ship.thrusters) {
        if (t.availability == Availability::Disabled || t.max_thrust <= 0) continue;
        total += t.max_thrust;
        furthest = larger(furthest, length(t.position - ship.body.center_of_mass));
    }
    if (total <= 0) return layout;
    layout.force_scale = total;
    // The radius of gyration stands in for the size of the ship when every thruster is at,
    // or a rounding error away from, the centre of mass.
    const Mat3& j = ship.body.inertia;
    const double gyration =
        std::sqrt(larger(larger(j(0, 0), j(1, 1)), j(2, 2)) / ship.body.mass);
    layout.length_scale = larger(furthest, gyration);

    for (std::size_t i = 0; i < layout.count; ++i) {
        const Thruster& t = ship.thrusters[i];
        if (t.availability == Availability::Disabled || t.max_thrust <= 0) continue;
        const Vec3 d = thrust_direction(t);
        const Vec3 arm = (t.position - ship.body.center_of_mass) * (1 / layout.length_scale);
        const Vec3 m = cross(arm, d);
        layout.column[i] = {d.x, d.y, d.z, m.x, m.y, m.z};
        layout.cap[i] = t.max_thrust / total;
        layout.stuck[i] = t.availability == Availability::StuckOn;
    }
    // Force and torque on their own first: a tilt of 1e-7 couples the two so neatly that the
    // whole wrench shows nothing wrong. The last call finds the earlier directions again.
    if (!is_well_conditioned(gram_of(layout), 1e-6)) {
        drop_weak_directions(layout, force_rows, force_rows + 3);
        drop_weak_directions(layout, torque_rows, torque_rows + 3);
        drop_weak_directions(layout, 0, 6);
    }
    return layout;
}

double remove_dropped(const Layout& layout, Vec6& v) {
    double removed = 0;
    for (std::size_t k = 0; k < layout.dropped_count; ++k) {
        const Vec6& direction = layout.dropped[k];
        const double along = dot6(direction, v);
        for (std::size_t r = 0; r < 6; ++r) v[r] -= along * direction[r];
        removed += along * along;
    }
    return std::sqrt(removed);
}

}  // namespace jetselect::detail
