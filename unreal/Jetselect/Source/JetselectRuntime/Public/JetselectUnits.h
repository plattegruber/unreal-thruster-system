// The one place where Unreal units and SI units meet. Engine-free, so it can be tested alone
// (see unreal/tests). Works with any vector type that has X, Y, Z and quaternion with X, Y, Z, W.
//
// Unreal measures in cm, kg and s, so:
//   1 N      = 1 kg m/s^2   = 100 kg cm/s^2
//   1 N m    = 1 kg m^2/s^2 = 10 000 kg cm^2/s^2
//   1 kg m^2 = 10 000 kg cm^2
//
// There is no left-hand to right-hand conversion, on purpose. Unreal's axes are left-handed,
// but handedness only describes how the axes are drawn. The algebra is what the simulation
// uses, and it is the same on both sides: FVector::CrossProduct is (ay bz - az by, ...),
// FQuat::RotateVector is v + 2w(q x v) + 2q x (q x v), and Chaos uses v = w x r and
// torque = r x F. As long as nobody flips an axis, every number carries over unchanged.
#pragma once

#include <cmath>

#include "jetselect/math.h"

namespace jetselect_unreal {

inline constexpr double cm_per_m = 100.0;
inline constexpr double force_per_newton = 100.0;
inline constexpr double torque_per_newton_metre = 10000.0;
inline constexpr double inertia_per_kg_m2 = 10000.0;

// cm to m. Also cm/s to m/s and cm/s^2 to m/s^2.
constexpr double metres(double cm) { return cm / cm_per_m; }
constexpr double centimetres(double m) { return m * cm_per_m; }

template <class Vector>
jetselect::Vec3 metres(const Vector& cm) {
    return {metres(static_cast<double>(cm.X)), metres(static_cast<double>(cm.Y)),
            metres(static_cast<double>(cm.Z))};
}
template <class Vector>
Vector centimetres(jetselect::Vec3 m) {
    return Vector(centimetres(m.x), centimetres(m.y), centimetres(m.z));
}

// For directions, angular velocities (rad/s) and anything else without a length in it.
template <class Vector>
jetselect::Vec3 plain(const Vector& v) {
    return {static_cast<double>(v.X), static_cast<double>(v.Y), static_cast<double>(v.Z)};
}
template <class Vector>
Vector plain(jetselect::Vec3 v) {
    return Vector(v.x, v.y, v.z);
}

template <class Vector>
Vector unreal_force(jetselect::Vec3 newtons) {
    return Vector(newtons.x * force_per_newton, newtons.y * force_per_newton,
                  newtons.z * force_per_newton);
}
template <class Vector>
Vector unreal_torque(jetselect::Vec3 newton_metres) {
    return Vector(newton_metres.x * torque_per_newton_metre,
                  newton_metres.y * torque_per_newton_metre,
                  newton_metres.z * torque_per_newton_metre);
}

// Chaos keeps rotations in single precision, so restore unit length in double.
inline jetselect::Quat unit(const jetselect::Quat& q) {
    const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return n > 0 && jetselect::is_finite(n) ? jetselect::Quat{q.w / n, q.x / n, q.y / n, q.z / n}
                                            : jetselect::Quat{};
}
template <class Quaternion>
jetselect::Quat rotation(const Quaternion& q) {
    return unit({static_cast<double>(q.W), static_cast<double>(q.X), static_cast<double>(q.Y),
                 static_cast<double>(q.Z)});
}
template <class Quaternion>
Quaternion unreal_rotation(const jetselect::Quat& q) {
    return Quaternion(q.x, q.y, q.z, q.w);
}

// Unreal stores inertia as three moments (kg cm^2) along axes that are themselves rotated
// relative to the body. Gives the full tensor in the body frame, kg m^2.
template <class Vector, class Quaternion>
jetselect::Mat3 inertia(const Vector& moments, const Quaternion& mass_rotation) {
    using jetselect::Vec3;
    const jetselect::Quat q = rotation(mass_rotation);
    const Vec3 axis[3] = {rotate(q, Vec3{1, 0, 0}), rotate(q, Vec3{0, 1, 0}),
                          rotate(q, Vec3{0, 0, 1})};
    const double moment[3] = {static_cast<double>(moments.X) / inertia_per_kg_m2,
                              static_cast<double>(moments.Y) / inertia_per_kg_m2,
                              static_cast<double>(moments.Z) / inertia_per_kg_m2};
    double xx = 0, yy = 0, zz = 0, xy = 0, xz = 0, yz = 0;
    for (int i = 0; i < 3; ++i) {
        xx += moment[i] * axis[i].x * axis[i].x;
        yy += moment[i] * axis[i].y * axis[i].y;
        zz += moment[i] * axis[i].z * axis[i].z;
        xy += moment[i] * axis[i].x * axis[i].y;
        xz += moment[i] * axis[i].x * axis[i].z;
        yz += moment[i] * axis[i].y * axis[i].z;
    }
    return jetselect::Mat3::symmetric(xx, yy, zz, xy, xz, yz);
}

}  // namespace jetselect_unreal
