// Where things are and how they move.
//
// Everything here is in the reference frame: any non-rotating frame the host likes,
// as long as it uses the same one throughout. For ships orbiting together, a frame
// that moves with the formation keeps the numbers small and is the best choice.
#pragma once

#include "jetselect/math.h"
#include "jetselect/ship.h"

namespace jetselect {

struct BodyState {
    Vec3 position{};          // m, of the body-frame origin
    Quat orientation{};       // rotates body-frame vectors into the reference frame
    Vec3 velocity{};          // m/s, of the body-frame origin
    Vec3 angular_velocity{};  // rad/s, in the reference frame

    // For hosts that report position and velocity at the centre of mass.
    static constexpr BodyState from_center_of_mass(Vec3 com_position, Vec3 com_velocity,
                                                   const Quat& orientation,
                                                   Vec3 angular_velocity,
                                                   const MassProperties& body) {
        const Vec3 offset = rotate(orientation, body.center_of_mass);
        return {com_position - offset, orientation,
                com_velocity - cross(angular_velocity, offset), angular_velocity};
    }

    constexpr bool operator==(const BodyState&) const = default;
};

// A point in space that may be moving.
struct TargetPoint {
    Vec3 position{};      // m
    Vec3 velocity{};      // m/s
    Vec3 acceleration{};  // m/s², optional; helps track a point on something that spins

    constexpr bool operator==(const TargetPoint&) const = default;
};

}  // namespace jetselect
