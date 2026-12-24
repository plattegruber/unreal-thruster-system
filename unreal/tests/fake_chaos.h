// A stand-in for a rigid body in Chaos, with the accessors of FRigidBodyHandle_Internal and the
// same habits: centimetres, a velocity that belongs to the centre of mass, single precision for
// most things, and inertia as three moments along rotated axes.
#pragma once

#include <cmath>

#include "jetselect/math.h"

namespace fake {

template <class T>
struct Vector {
    T X = 0, Y = 0, Z = 0;

    Vector() = default;
    Vector(double x, double y, double z)
        : X(static_cast<T>(x)), Y(static_cast<T>(y)), Z(static_cast<T>(z)) {}
    explicit Vector(jetselect::Vec3 v) : Vector(v.x, v.y, v.z) {}
    jetselect::Vec3 plain() const {
        return {static_cast<double>(X), static_cast<double>(Y), static_cast<double>(Z)};
    }
};
using DVector = Vector<double>;
using FVector = Vector<float>;

// Unreal's argument order: X, Y, Z, W.
template <class T>
struct Quaternion {
    T X = 0, Y = 0, Z = 0, W = 1;

    Quaternion() = default;
    Quaternion(double x, double y, double z, double w)
        : X(static_cast<T>(x)), Y(static_cast<T>(y)), Z(static_cast<T>(z)), W(static_cast<T>(w)) {}
    explicit Quaternion(const jetselect::Quat& q) : Quaternion(q.x, q.y, q.z, q.w) {}
    jetselect::Quat plain() const {
        return {static_cast<double>(W), static_cast<double>(X), static_cast<double>(Y),
                static_cast<double>(Z)};
    }
};
using FQuat = Quaternion<float>;

class Body {
public:
    DVector position{};  // of the actor's origin, cm
    FQuat orientation{};
    FVector velocity{};  // of the centre of mass, cm/s
    FVector spin{};      // rad/s
    float mass = 1;      // kg
    FVector moments{1, 1, 1};  // kg cm^2
    DVector center{};    // cm, from the origin, body frame
    FQuat mass_rotation{};

    // The names that the plugin uses.
    DVector X() const { return position; }
    FQuat R() const { return orientation; }
    FVector V() const { return velocity; }
    FVector W() const { return spin; }
    float M() const { return mass; }
    FVector I() const { return moments; }
    DVector CenterOfMass() const { return center; }
    FQuat RotationOfMass() const { return mass_rotation; }
    void AddForce(const DVector& f) { force_ = force_ + f.plain(); }
    void AddTorque(const DVector& t) { torque_ = torque_ + t.plain(); }

    // Like Chaos: velocity first, then position, all in centimetres. Includes the gyroscopic
    // torque that ConfigureBodyForSpace turns on.
    void advance(double dt) {
        using namespace jetselect;
        const Quat q = normal(orientation.plain());
        const Vec3 center_position = position.plain() + rotate(q, center.plain());
        const Vec3 v = velocity.plain() + force_ * (dt / static_cast<double>(mass));

        const Quat to_world = q * normal(mass_rotation.plain());
        const Vec3 w = rotate(conjugate(to_world), spin.plain());
        const Vec3 t = rotate(conjugate(to_world), torque_);
        const Vec3 i = moments.plain();
        const Vec3 momentum{i.x * w.x, i.y * w.y, i.z * w.z};
        const Vec3 net = t - cross(w, momentum);
        const Vec3 next = rotate(to_world, w + Vec3{net.x / i.x, net.y / i.y, net.z / i.z} * dt);

        const Quat turned = normal(Quat::from_rotation_vector(next * dt) * q);
        orientation = FQuat(turned);
        velocity = FVector(v);
        spin = FVector(next);
        position = DVector(center_position + v * dt - rotate(turned, center.plain()));
        force_ = {};
        torque_ = {};
    }

    static jetselect::Quat normal(const jetselect::Quat& q) {
        const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
        return {q.w / n, q.x / n, q.y / n, q.z / n};
    }

private:
    jetselect::Vec3 force_{};   // kg cm/s^2, world
    jetselect::Vec3 torque_{};  // kg cm^2/s^2, world
};

}  // namespace fake
