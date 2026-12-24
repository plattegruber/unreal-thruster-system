// Compares with answers from SciPy, stored in oracle/cases.txt. See oracle/generate.py.
#include <catch2/catch_test_macros.hpp>
#include <fstream>
#include <string>
#include <vector>

#include "random_ships.h"

using namespace test;

namespace {

struct OracleCase {
    Ship ship;
    Wrench request, achieved;
    std::vector<double> thrust;
    double fuel = 0, authority = 0;
};

void expect_word(std::istream& in, const char* word) {
    std::string found;
    in >> found;
    REQUIRE(found == word);
}

Vec3 read_vector(std::istream& in) {
    Vec3 v;
    in >> v.x >> v.y >> v.z;
    return v;
}

std::vector<OracleCase> read_cases() {
    std::ifstream in(JETSELECT_ORACLE_FILE);
    REQUIRE(in.good());
    std::vector<OracleCase> cases;
    std::string word;
    while (in >> word) {
        REQUIRE(word == "case");
        OracleCase c;
        std::size_t count = 0;
        int priority = 0;
        in >> count >> priority;
        c.ship.settings.priority = static_cast<Priority>(priority);
        // Small enough that the furthest thruster sets the ship's size, as in the script.
        c.ship.body = {.mass = 1, .inertia = Mat3::diagonal(0.01, 0.01, 0.01)};
        for (std::size_t i = 0; i < count; ++i) {
            Thruster t;
            t.position = read_vector(in);
            t.direction = normalized(read_vector(in));
            in >> t.max_thrust;
            c.ship.thrusters.push_back(t);
        }
        expect_word(in, "request");
        c.request.force = read_vector(in);
        c.request.torque = read_vector(in);
        expect_word(in, "achieved");
        c.achieved.force = read_vector(in);
        c.achieved.torque = read_vector(in);
        expect_word(in, "thrust");
        c.thrust.resize(count);
        for (double& thrust : c.thrust) in >> thrust;
        expect_word(in, "fuel");
        in >> c.fuel;
        expect_word(in, "authority");
        in >> c.authority;
        REQUIRE(in.good());
        cases.push_back(c);
    }
    return cases;
}

}  // namespace

TEST_CASE("oracle: same wrench, thrusts, fuel and authority as SciPy") {
    static_assert(static_cast<int>(Priority::TorqueFirst) == 0);
    static_assert(static_cast<int>(Priority::ForceFirst) == 1);
    static_assert(static_cast<int>(Priority::Balanced) == 2);

    const std::vector<OracleCase> cases = read_cases();
    REQUIRE(cases.size() == 150);
    for (std::size_t i = 0; i < cases.size(); ++i) {
        INFO("case " << i);
        OracleCase c = cases[i];
        const double total = total_cap(c.ship);

        const Allocation smooth = allocate(c.ship, c.request, {}, 0.01);
        CHECK(relative_distance(c.ship, smooth.achieved, c.achieved) < 1e-8);
        double worst = 0;
        for (std::size_t k = 0; k < c.thrust.size(); ++k) {
            worst = std::fmax(worst, std::abs(smooth.thrusters[k].thrust - c.thrust[k]) /
                                         c.ship.thrusters[k].max_thrust);
        }
        CHECK(worst < 1e-6);

        c.ship.settings.objective = Objective::MinimumFuel;
        const Allocation lean = allocate(c.ship, c.request, {}, 0.01);
        CHECK(relative_distance(c.ship, lean.achieved, c.achieved) < 1e-8);
        CHECK(std::abs(total_thrust(lean) - c.fuel) < 1e-7 * total);

        CHECK(std::abs(authority(c.ship, c.request).scale - c.authority) <
              1e-7 * (1 + c.authority));
    }
}
