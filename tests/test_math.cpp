#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <limits>

#include "jetselect/math.h"
#include "jetselect/static_vector.h"

using namespace jetselect;
using Catch::Matchers::WithinAbs;

static void check_near(Vec3 a, Vec3 b) {
    CHECK_THAT(a.x, WithinAbs(b.x, 1e-12));
    CHECK_THAT(a.y, WithinAbs(b.y, 1e-12));
    CHECK_THAT(a.z, WithinAbs(b.z, 1e-12));
}

TEST_CASE("rotating by a quaternion follows the right-hand algebra") {
    const Quat quarter = Quat::from_axis_angle({0, 0, 2}, 90_deg);  // axis need not be unit
    check_near(rotate(quarter, {1, 0, 0}), {0, 1, 0});
    check_near(rotate(conjugate(quarter), {0, 1, 0}), {1, 0, 0});
    check_near(rotate(Quat{}, {1, 2, 3}), {1, 2, 3});
    check_near(rotate(Quat::from_rotation_vector({0, 0, pi / 2}), {1, 0, 0}), {0, 1, 0});
    CHECK(Quat::from_rotation_vector({}) == Quat{});
}

TEST_CASE("a product of quaternions applies the right-hand one first") {
    const Quat a = Quat::from_axis_angle({0, 0, 1}, 90_deg);
    const Quat b = Quat::from_axis_angle({1, 0, 0}, 90_deg);
    check_near(rotate(a * b, {0, 1, 0}), rotate(a, rotate(b, {0, 1, 0})));
    check_near(rotate(a * b, {0, 1, 0}), {0, 0, 1});
}

TEST_CASE("a matrix multiplies a vector by rows") {
    CHECK(Mat3{{1, 2, 3, 4, 5, 6, 7, 8, 9}} * Vec3{1, 0, 2} == Vec3{7, 16, 25});
}

TEST_CASE("finite checks catch NaN and both infinities") {
    CHECK(is_finite(0.0));
    CHECK(is_finite(-std::numeric_limits<double>::denorm_min()));
    CHECK_FALSE(is_finite(infinity));
    CHECK_FALSE(is_finite(-infinity));
    CHECK_FALSE(is_finite(std::numeric_limits<double>::quiet_NaN()));
}

TEST_CASE("degenerate vectors normalize to zero") {
    CHECK(normalized({}) == Vec3{});
    CHECK(normalized({infinity, 0, 0}) == Vec3{});
}

TEST_CASE("a static vector drops and flags what does not fit") {
    StaticVector<int, 2> v{1, 2, 3};
    CHECK(v.size() == 2);
    CHECK(v.overflowed());
    CHECK_FALSE(v.push_back(4));
    v.clear();
    CHECK(v.empty());
    CHECK_FALSE(v.overflowed());
    CHECK_FALSE(v.resize(3));
    CHECK(v.resize(2));
    CHECK(v[1] == 0);  // old contents do not come back
}
