// The small amount of maths that appears in the public API.
//
// Units are SI and angles are radians. Rotations follow the usual algebra:
// v = w x r for velocity at a point, r x F for torque, Hamilton quaternions.
#pragma once

#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>

namespace jetselect {

inline constexpr double pi = std::numbers::pi;
inline constexpr double infinity = std::numeric_limits<double>::infinity();

inline namespace literals {
constexpr double operator""_deg(long double degrees) {
    return static_cast<double>(degrees) * std::numbers::pi / 180.0;
}
constexpr double operator""_deg(unsigned long long degrees) {
    return static_cast<double>(degrees) * std::numbers::pi / 180.0;
}
}  // namespace literals

// True for anything but NaN and infinity. Reads the bits, so it still works in
// hosts that compile with fast-math.
constexpr bool is_finite(double value) {
    constexpr std::uint64_t exponent = 0x7FF0'0000'0000'0000ULL;
    return (std::bit_cast<std::uint64_t>(value) & exponent) != exponent;
}

struct Vec3 {
    double x = 0, y = 0, z = 0;

    constexpr bool operator==(const Vec3&) const = default;
};

constexpr Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
constexpr Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
constexpr Vec3 operator-(Vec3 a) { return {-a.x, -a.y, -a.z}; }
constexpr Vec3 operator*(Vec3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
constexpr Vec3 operator*(double s, Vec3 a) { return a * s; }
constexpr double dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
constexpr Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double length(Vec3 a) { return std::hypot(a.x, a.y, a.z); }
constexpr bool is_finite(Vec3 a) { return is_finite(a.x) && is_finite(a.y) && is_finite(a.z); }

// Unit vector along `a`, or zero if `a` has no direction.
inline Vec3 normalized(Vec3 a) {
    const double n = length(a);
    return n > 0 && is_finite(n) ? Vec3{a.x / n, a.y / n, a.z / n} : Vec3{};
}

// 3x3 matrix, row-major.
struct Mat3 {
    std::array<double, 9> m{};

    static constexpr Mat3 diagonal(double xx, double yy, double zz) {
        return {{xx, 0, 0, 0, yy, 0, 0, 0, zz}};
    }
    // The arguments are matrix entries. For an inertia tensor the off-diagonal
    // entries are the *negated* products of inertia.
    static constexpr Mat3 symmetric(double xx, double yy, double zz, double xy, double xz,
                                    double yz) {
        return {{xx, xy, xz, xy, yy, yz, xz, yz, zz}};
    }
    constexpr double operator()(std::size_t row, std::size_t column) const {
        return m[row * 3 + column];
    }
    constexpr bool operator==(const Mat3&) const = default;
};

constexpr Vec3 operator*(const Mat3& a, Vec3 v) {
    return {a.m[0] * v.x + a.m[1] * v.y + a.m[2] * v.z,
            a.m[3] * v.x + a.m[4] * v.y + a.m[5] * v.z,
            a.m[6] * v.x + a.m[7] * v.y + a.m[8] * v.z};
}
constexpr bool is_finite(const Mat3& a) {
    for (const double entry : a.m) {
        if (!is_finite(entry)) return false;
    }
    return true;
}

// Unit quaternion. Defaults to "no rotation".
struct Quat {
    double w = 1, x = 0, y = 0, z = 0;

    // Rotation by `angle` about `axis` (any non-zero length).
    static Quat from_axis_angle(Vec3 axis, double angle) {
        const Vec3 v = normalized(axis) * std::sin(angle / 2);
        return {std::cos(angle / 2), v.x, v.y, v.z};
    }
    // Rotation whose axis is the direction of `r` and whose angle is its length.
    static Quat from_rotation_vector(Vec3 r) { return from_axis_angle(r, length(r)); }

    constexpr bool operator==(const Quat&) const = default;
};

// Apply `b` first, then `a`.
constexpr Quat operator*(const Quat& a, const Quat& b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
constexpr Quat conjugate(const Quat& q) { return {q.w, -q.x, -q.y, -q.z}; }
constexpr Vec3 rotate(const Quat& q, Vec3 v) {
    const Vec3 u{q.x, q.y, q.z};
    const Vec3 t = 2.0 * cross(u, v);
    return v + q.w * t + cross(u, t);
}
constexpr bool is_finite(const Quat& q) {
    return is_finite(q.w) && is_finite(q.x) && is_finite(q.y) && is_finite(q.z);
}

// A force and a torque together. Body frame; torque is about the centre of mass.
struct Wrench {
    Vec3 force{};   // N
    Vec3 torque{};  // N·m

    constexpr bool operator==(const Wrench&) const = default;
};
constexpr bool is_finite(const Wrench& w) { return is_finite(w.force) && is_finite(w.torque); }

}  // namespace jetselect
