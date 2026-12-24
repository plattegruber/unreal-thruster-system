// Internal. How far can the ship push along a direction? Exact, and cheap enough for a few
// calls per tick: build one Layout with make_layout() and reuse it.
#pragma once

#include "layout.h"

namespace jetselect::detail {

using Caps = std::array<double, max_ways>;  // one per column of a Layout

// What happens to the parts of the wrench that the question is not about.
enum class Rest {
    Zero,  // the wrench must be exactly committed + s * direction
    Free,  // if the direction has no force, any force may come along; likewise torque.
           // Meant for ships that cannot turn without also being pushed.
};

// The largest s >= 0 for which `committed + s * direction` is attainable, with every
// thruster somewhere between off and its cap. `committed` is what the thrusters must
// deliver in any case, such as the gyroscopic torque, or a torque to hold while
// translating. For example, the pure angular acceleration available about a body axis n of
// a ship spinning at w is
//
//   attainable_scale(layout, {.torque = cross(w, J * w)}, {.torque = J * n})
//
// Returns a negative number if no s >= 0 works, typically because `committed` is already
// out of reach. Returns 0 if `direction` is zero or cannot be produced at all.
//
// Disabled thrusters are left out and stuck ones fire at their caps. Throttle rates and
// min_thrust are not considered. Thrusters may swivel only if the layout comes from
// make_swivel_layout(), and then the answer may be a little too low, but never too high.
//
// On return `use`, if given, holds the thrust of each column as a share of its cap.
double attainable_scale(const Layout& layout, const Wrench& committed, const Wrench& direction,
                        Rest rest = Rest::Zero, Caps* use = nullptr);

// The same with each cap (in units of Layout::force_scale) replaced by `caps`. Used to ask
// "at any thrust?" and "without this thruster?".
double attainable_scale(const Layout& layout, const Caps& caps, const Vec6& committed,
                        const Vec6& direction, Caps* use = nullptr);

// Caps of one for every thruster that can be throttled. With these, "can it be done?" does
// not depend on how strong the thrusters are.
Caps equal_caps(const Layout& layout);

// How many independent directions the ship can push along both ways, and which: the first
// rows of `basis`, orthonormal and in scaled units. Stops early on reaching `enough`.
int controllable_directions(const Layout& layout, const Caps& caps, Mat6& basis, int enough = 6);

// The torques or forces the ship can make both ways, as the matrix that keeps those and
// removes the rest. With Rest::Zero they must come without any of the other. `rank` is how
// many axes that is.
struct Reach {
    Mat3 keep{};
    int rank = 0;
};
Reach torque_reach(const Layout& layout, Rest rest);
Reach force_reach(const Layout& layout);

// The strongest force the ship can make without any torque, in N along body axes. Usually
// that is the main engine, trimmed by whatever it takes to balance it.
Vec3 strongest_push(const Layout& layout);

// The force that pushes hardest along the unit vector `way` while the ship makes `torque`. It
// need not point exactly along `way`. Zero if the torque is out of reach.
Vec3 strongest_push(const Layout& layout, Vec3 way, Vec3 torque);

// Rotation from rest to rest through `angle` (>= 0) about the unit body axis `axis`, as fast
// as the thrusters allow: full acceleration, then full braking. Seconds; infinity if the
// ship cannot. Includes the torque it takes to keep turning about an axis that is not a
// principal one.
double fastest_turn(const Ship& ship, const Layout& layout, Vec3 axis, double angle);

}  // namespace jetselect::detail
