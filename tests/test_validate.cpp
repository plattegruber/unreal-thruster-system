#include <catch2/catch_test_macros.hpp>
#include <cstring>
#include <limits>

#include "test_ship.h"

using namespace jetselect;

static const double nan_value = std::numeric_limits<double>::quiet_NaN();

template <class T>
static bool reports(const T& input, Problem problem, std::size_t thruster = not_a_thruster) {
    for (const ProblemReport& p : validate(input).problems) {
        if (p == ProblemReport{problem, thruster}) return true;
    }
    return false;
}

TEST_CASE("sensible input is valid") {
    CHECK(validate(valid_ship()).ok());
    CHECK(validate(BodyState{}).ok());
    CHECK(validate(Command{}).ok());
}

TEST_CASE("body problems are reported") {
    Ship ship = valid_ship();
    SECTION("mass unset") { ship.body.mass = 0; CHECK(reports(ship, Problem::MassNotPositive)); }
    SECTION("mass NaN") { ship.body.mass = nan_value; CHECK(reports(ship, Problem::NotFinite)); }
    SECTION("inertia unset") {
        ship.body.inertia = {};
        CHECK(reports(ship, Problem::InertiaNotPositiveDefinite));
    }
    SECTION("inertia lopsided") {
        ship.body.inertia.m[1] = 50;
        CHECK(reports(ship, Problem::InertiaNotSymmetric));
    }
    SECTION("inertia indefinite") {
        ship.body.inertia = Mat3::symmetric(1, 1, 1, 2, 0, 0);
        CHECK(reports(ship, Problem::InertiaNotPositiveDefinite));
    }
    SECTION("margin") {
        ship.settings.authority_margin = 1.5;
        CHECK(reports(ship, Problem::AuthorityMarginOutOfRange));
    }
}

TEST_CASE("inertia of any plausible size is accepted") {
    for (const double scale : {1e-3, 1.0, 1e25, 1e38, 1e150}) {
        Ship ship = valid_ship();
        ship.body.inertia = Mat3::symmetric(2 * scale, 3 * scale, 4 * scale, 0.1 * scale,
                                            0.2 * scale, 0.3 * scale);
        CHECK(validate(ship).ok());
    }
}

TEST_CASE("thruster problems are reported against the right thruster") {
    Ship ship = valid_ship();
    Thruster& t = ship.thrusters[1];
    SECTION("position") { t.position.y = infinity; CHECK(reports(ship, Problem::NotFinite, 1)); }
    SECTION("direction") { t.direction = {0, 2, 0}; CHECK(reports(ship, Problem::DirectionNotUnit, 1)); }
    SECTION("cap unset") { t.max_thrust = Thruster{}.max_thrust; CHECK(reports(ship, Problem::MaxThrustNotSet, 1)); }
    SECTION("cap negative") { t.max_thrust = -1; CHECK(reports(ship, Problem::MaxThrustNegative, 1)); }
    SECTION("floor") { t.min_thrust = 11; CHECK(reports(ship, Problem::MinThrustOutOfRange, 1)); }
    SECTION("throttle rate") { t.max_throttle_rate = 0; CHECK(reports(ship, Problem::ThrottleRateNotPositive, 1)); }
    SECTION("exhaust") { t.exhaust_velocity = -1; CHECK(reports(ship, Problem::ExhaustVelocityNegative, 1)); }
    SECTION("hinge axis parallel") {
        t.gimbal = Gimbal::hinge(t.direction, -1, 1, 1);
        CHECK(reports(ship, Problem::GimbalAxisInvalid, 1));
    }
    SECTION("hinge range without zero") {
        t.gimbal = Gimbal::hinge({1, 0, 0}, 0.1, 1, 1);
        CHECK(reports(ship, Problem::GimbalRangeInvalid, 1));
    }
    SECTION("cone too wide") {
        t.gimbal = Gimbal::cone(120_deg, 1);
        CHECK(reports(ship, Problem::GimbalRangeInvalid, 1));
    }
    SECTION("gimbal rate") {
        t.gimbal = Gimbal::cone(10_deg, 0);
        CHECK(reports(ship, Problem::GimbalRateNotPositive, 1));
    }
    SECTION("zero cap is a legitimate dead thruster") { t.max_thrust = 0; CHECK(validate(ship).ok()); }
    SECTION("widest legal gimbals") {
        t.gimbal = Gimbal::hinge({1, 0, 0}, -90_deg, 90_deg, infinity);
        CHECK(validate(ship).ok());
        t.gimbal = Gimbal::cone(90_deg, infinity);
        CHECK(validate(ship).ok());
    }
}

TEST_CASE("what does not apply to a thruster is not checked") {
    Ship ship = valid_ship();
    Thruster& t = ship.thrusters[1];
    SECTION("on/off thrusters have no minimum and no throttle rate") {
        t.throttling = Throttling::OnOff;
        t.min_thrust = 2 * t.max_thrust;
        t.max_throttle_rate = 0;
    }
    SECTION("locked hinge") { t.gimbal = Gimbal::hinge({1, 0, 0}, 0, 0, 1); }
    SECTION("locked cone") { t.gimbal = Gimbal::cone(0, 1); }
    CHECK(validate(ship).ok());
    ship.settings.priority = Priority::ForceFirst;
    const Allocation a = allocate(ship, {.force = t.direction * t.max_thrust}, {}, 0.02);
    CHECK(a.status != Status::InvalidInput);
    CHECK(a.thrusters[1].thrust > 0);
    CHECK(a.thrusters[1].gimbal == Vec3{});
}

TEST_CASE("too many thrusters is an error, not a silent truncation") {
    Ship ship = valid_ship();
    const Thruster spare = ship.thrusters[0];
    while (ship.thrusters.push_back(spare)) {}
    CHECK(ship.thrusters.size() == max_thrusters);
    CHECK(reports(ship, Problem::TooManyThrusters));
}

TEST_CASE("state and command problems are reported") {
    CHECK(reports(BodyState{.velocity = {nan_value, 0, 0}}, Problem::NotFinite));
    CHECK(reports(BodyState{.orientation = {2, 0, 0, 0}}, Problem::OrientationNotUnit));

    CHECK(reports(Command{.attitude = Attitude::point({.body_axis = {0, 0, 1}})}, Problem::PointAxisZero));
    CHECK(reports(Command{.attitude = Attitude::orientation({.orientation = {0, 0, 0, 0}})},
                  Problem::OrientationNotUnit));
    CHECK(reports(Command{.attitude = Attitude::automatic({.preferred = Attitude::rate({})})},
                  Problem::AutomaticNeedsHeading));
    CHECK(reports(Command{.translation = Translation::go_to({.max_speed = 0})}, Problem::LimitNotPositive));
    CHECK(reports(Command{.translation = Translation::velocity({.control_point = Vec3{nan_value, 0, 0}})},
                  Problem::NotFinite));
}

TEST_CASE("every problem has a description") {
    for (int i = 0; i <= static_cast<int>(Problem::AutomaticNeedsHeading); ++i) {
        CHECK(std::strcmp(describe(static_cast<Problem>(i)), "unknown problem") != 0);
    }
}
