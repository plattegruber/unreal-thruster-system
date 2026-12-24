// Stubs. Inputs are checked for real; nothing is computed yet.
#include "jetselect/analysis.h"

#include <limits>

#include "jetselect/validate.h"

namespace jetselect {

LayoutReport analyze(const Ship& ship) {
    LayoutReport report;
    report.status = validate(ship).ok() ? Status::NotImplemented : Status::InvalidInput;
    return report;
}

Authority authority(const Ship& ship, const Wrench& direction) {
    Authority result;
    const bool valid = validate(ship).ok() && is_finite(direction) && !(direction == Wrench{});
    result.status = valid ? Status::NotImplemented : Status::InvalidInput;
    return result;
}

double estimate_turn_time(const Ship&, Vec3, double) {
    return std::numeric_limits<double>::quiet_NaN();
}

double estimate_velocity_change_time(const Ship&, Vec3) {
    return std::numeric_limits<double>::quiet_NaN();
}

}  // namespace jetselect
