// Internal. Where movable thrusters should point.
//
// The force of a movable thruster is a vector in a convex set: a cone, or a wedge for a hinge,
// cut off at its cap. The wrench is linear in those vectors, so choosing all directions and
// thrusts at once is a convex problem with one best answer, whichever way the nozzles happen
// to point now. In particular a thruster that is off still gets turned if it would help.
//
// Thrusts at the resulting directions are then worked out again in allocate(), so what comes
// out of there is exact whatever happens here.
#pragma once

#include <array>

#include "layout.h"
#include "least_squares.h"

#include "jetselect/ship.h"

namespace jetselect::detail {

struct Steering {
    // In: what each thruster can do this tick, N. `minimum` is Thruster::min_thrust where it
    // applies, and `was_on` whether the thruster is firing already.
    Values lowest{};
    Values highest{};
    Values minimum{};
    std::array<bool, max_thrusters> was_on{};
    // Which thrusters may be used at all.
    std::array<bool, max_thrusters> usable{};

    // In: the deflections now. Out: at the end of this tick.
    Gimbals gimbal{};

    // Out as well: `highest`. Lower than before for a thruster that is still swinging round, so
    // that it does not make up for its direction by firing at full blast.

    bool possible = false;  // the thrusters could deliver it all if they swung round at once
    int iterations = 0;
};

// Deflections as they may come from outside, made valid for this ship.
Vec3 usable_gimbal(const Thruster& thruster, Vec3 gimbal);

// `wanted` is in scaled units, see Layout.
void steer(const Ship& ship, const Vec6& wanted, double dt, Steering& steering);

}  // namespace jetselect::detail
