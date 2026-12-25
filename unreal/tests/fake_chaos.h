// A stand-in for a rigid body in Chaos, with the accessors of FRigidBodyHandle_Internal and the
// same habits: centimetres, a velocity that belongs to the centre of mass, single precision for
// most things, rotations used as they are stored, a little off unit length, and inertia as three
// moments along rotated axes.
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
using DQuat = Quaternion<double>;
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
    DVector Acceleration() const { return DVector(acceleration_); }  // from forces so far
    void SetX(const DVector& x) { position = x; }
    void SetR(const DQuat& r) { orientation = FQuat(r.plain()); }

    // Turned into accelerations at once, with the inverse mass and inertia that Chaos keeps.
    void AddForce(const DVector& f) {
        acceleration_ = acceleration_ + f.plain() * static_cast<double>(1 / mass);
    }
    void AddTorque(const DVector& t) {
        const jetselect::Quat q = normal(orientation.plain()) * normal(mass_rotation.plain());
        const jetselect::Vec3 inverse =
            FVector(1 / moments.X, 1 / moments.Y, 1 / moments.Z).plain();
        const jetselect::Vec3 a = rotate(conjugate(q), t.plain());
        spin_up_ = spin_up_ +
                   rotate(q, {a.x * inverse.x, a.y * inverse.y, a.z * inverse.z});
    }

    // What Chaos does in FPBDRigidsEvolutionGBF::Integrate: everything in double precision,
    // velocity first, then the gyroscopic part that ConfigureBodyForSpace turns on, then position.
    // Only what is left at the end is rounded.
    void advance(double dt) {
        using namespace jetselect;
        const Quat q = orientation.plain();
        const Vec3 center_position = position.plain() + rotate(q, center.plain());
        const Vec3 v = velocity.plain() + acceleration_ * dt;
        const Quat to_world = q * normal(mass_rotation.plain());
        const Vec3 w = rotate(
            to_world, coasting(rotate(conjugate(to_world), spin.plain() + spin_up_ * dt), dt));

        const Quat rate = Quat{0, w.x * dt / 2, w.y * dt / 2, w.z * dt / 2} * q;
        orientation = FQuat(normal({q.w + rate.w, q.x + rate.x, q.y + rate.y, q.z + rate.z}));
        velocity = FVector(v);
        spin = FVector(w);
        position =
            DVector(center_position + v * dt - rotate(orientation.plain(), center.plain()));
        acceleration_ = {};
        spin_up_ = {};
    }

    static jetselect::Quat normal(const jetselect::Quat& q) {
        const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
        return {q.w / n, q.x / n, q.y / n, q.z / n};
    }

private:
    // One Newton step of I (w - start) + dt w x I w = 0, in the frame of the moments.
    jetselect::Vec3 coasting(jetselect::Vec3 start, double dt) const {
        using jetselect::Vec3;
        const Vec3 i = moments.plain(), s = start * dt;
        const Vec3 momentum{i.x * s.x, i.y * s.y, i.z * s.z};
        const Vec3 off = cross(start, momentum);
        // The columns of the derivative.
        const Vec3 x{i.x, s.z * i.x - momentum.z, momentum.y - s.y * i.x};
        const Vec3 y{momentum.z - s.z * i.y, i.y, s.x * i.y - momentum.x};
        const Vec3 z{s.y * i.z - momentum.y, momentum.x - s.x * i.z, i.z};
        const double volume = dot(x, cross(y, z));
        return start - Vec3{dot(cross(y, z), off), dot(cross(z, x), off), dot(cross(x, y), off)} *
                           (1 / volume);
    }

    jetselect::Vec3 acceleration_{};  // cm/s^2, world
    jetselect::Vec3 spin_up_{};       // rad/s^2, world
};

}  // namespace fake
