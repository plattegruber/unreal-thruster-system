// Internal. How far can the ship push along a direction? Exact, and cheap enough for a few
// calls per tick: build one Layout with make_layout() and reuse it.
#pragma once

#include "layout.h"

namespace jetselect::detail {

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
// Disabled thrusters are left out and stuck ones fire at their caps. Throttle rates,
// min_thrust and gimbals are not considered.
double attainable_scale(const Layout& layout, const Wrench& committed, const Wrench& direction,
                        Rest rest = Rest::Zero);

// The same with each cap (in units of Layout::force_scale) replaced by `caps`. Used to ask
// "at any thrust?" and "without this thruster?". On return `use`, if given, holds each
// thruster's thrust as a share of its cap.
double attainable_scale(const Layout& layout, const std::array<double, max_thrusters>& caps,
                        const Vec6& committed, const Vec6& direction,
                        std::array<double, max_thrusters>* use = nullptr);

// Rotation from rest to rest through `angle` (>= 0) about the unit body axis `axis`, as fast
// as the thrusters allow: full acceleration, then full braking. Seconds; infinity if the
// ship cannot. Includes the torque it takes to keep turning about an axis that is not a
// principal one.
double fastest_turn(const Ship& ship, const Layout& layout, Vec3 axis, double angle);

}  // namespace jetselect::detail
