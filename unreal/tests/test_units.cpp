#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "JetselectUnits.h"
#include "fake_chaos.h"

using namespace jetselect;
using namespace jetselect_unreal;
using Catch::Approx;

namespace {

bool close(Vec3 a, Vec3 b, double tolerance = 1e-9) { return length(a - b) <= tolerance; }

}  // namespace

TEST_CASE("Lengths, speeds and angles") {
    CHECK(close(metres(fake::DVector{100, 250, -1}), {1, 2.5, -0.01}));
    CHECK(close(centimetres<fake::DVector>({1, 2.5, -0.01}).plain(), {100, 250, -1}));
    CHECK(close(plain(fake::DVector{1, 2, 3}), {1, 2, 3}));
    CHECK(close(plain<fake::DVector>({1, 2, 3}).plain(), {1, 2, 3}));
}

TEST_CASE("One newton speeds up one kilogram by one metre per second, every second") {
    fake::Body body;
    body.AddForce(unreal_force<fake::DVector>({1, -2, 3}));
    body.advance(1.0);
    CHECK(close(body.velocity.plain(), {100, -200, 300}, 1e-4));  // cm/s
}

TEST_CASE("One newton metre spins up one kg m2 by one radian per second, every second") {
    fake::Body body;
    body.moments = {inertia_per_kg_m2, 2 * inertia_per_kg_m2, 4 * inertia_per_kg_m2};
    body.AddTorque(unreal_torque<fake::DVector>({1, 1, 1}));
    // For a moment only: once it spins, it also has gyroscopic torques.
    body.advance(1e-3);
    CHECK(close(body.spin.plain(), {1e-3, 0.5e-3, 0.25e-3}, 1e-8));
}

TEST_CASE("A force at a distance gives the same torque whichever units it is worked out in") {
    const Vec3 arm{1.5, -2, 0.25};
    const Vec3 force{30, 7, -11};
    const Vec3 in_centimetres =
        cross(centimetres<fake::DVector>(arm).plain(), unreal_force<fake::DVector>(force).plain());
    CHECK(close(unreal_torque<fake::DVector>(cross(arm, force)).plain(), in_centimetres, 1e-6));
}

TEST_CASE("Quaternions keep their meaning when the components change places") {
    const fake::FQuat quarter_turn_about_z{0, 0, 0.70710678, 0.70710678};
    const Quat q = rotation(quarter_turn_about_z);
    // Unreal's yaw: X turns towards Y.
    CHECK(close(rotate(q, {1, 0, 0}), {0, 1, 0}));
    const fake::Quaternion<double> back = unreal_rotation<fake::Quaternion<double>>(q);
    CHECK(back.W == Approx(q.w));
    CHECK(back.Z == Approx(q.z));
}

TEST_CASE("Rotations come out at unit length, and nonsense comes out as no rotation") {
    const Quat q = rotation(fake::FQuat{0.1, 0.2, 0.3, 0.9});
    CHECK(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z == Approx(1).epsilon(1e-15));
    CHECK(rotation(fake::FQuat{0, 0, 0, 0}) == Quat{});
}

TEST_CASE("Inertia along rotated axes becomes a full tensor") {
    SECTION("without rotation it is diagonal") {
        const Mat3 tensor = inertia(fake::FVector{10000, 20000, 30000}, fake::FQuat{});
        CHECK(tensor(0, 0) == Approx(1));
        CHECK(tensor(1, 1) == Approx(2));
        CHECK(tensor(2, 2) == Approx(3));
        CHECK(tensor(0, 1) == Approx(0).margin(1e-12));
    }
    SECTION("spinning about a principal axis gives that moment back") {
        const Quat q = Quat::from_axis_angle({1, 2, 3}, 0.7);
        const Mat3 tensor =
            inertia(fake::DVector{10000, 20000, 30000}, fake::Quaternion<double>(q));
        CHECK(close(tensor * rotate(q, {1, 0, 0}), rotate(q, {1, 0, 0})));
        CHECK(close(tensor * rotate(q, {0, 1, 0}), rotate(q, {0, 2, 0})));
        CHECK(close(tensor * rotate(q, {0, 0, 1}), rotate(q, {0, 0, 3})));
        CHECK(tensor(0, 1) == tensor(1, 0));
    }
}
