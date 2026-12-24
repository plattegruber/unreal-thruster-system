// Optional helpers that turn everyday intentions into commands.
//
// These assume straight-line motion, which holds for trips that are short compared with
// the orbital period. Planning orbital transfers is the world simulator's job.
#pragma once

#include <cstddef>
#include <optional>

#include "jetselect/command.h"
#include "jetselect/result.h"
#include "jetselect/state.h"

namespace jetselect::guidance {

// A point fixed to another body, such as a docking port on a spinning station.
// `local_point` and `center_of_mass` are in that body's own frame. The centre of mass only
// affects the acceleration, and matters when it is not at the body's origin.
JETSELECT_API TargetPoint point_on(const BodyState& body, Vec3 local_point,
                                   Vec3 center_of_mass = {});

// Aim an axis of the ship at a place. The place must not be the ship's own origin.
JETSELECT_API Attitude point_at(const BodyState& self, Vec3 body_axis, Vec3 target_position);

// Keep a fixed position and orientation relative to another body, turning with it.
// `offset` is in the other body's frame and is where our centre of mass should sit.
JETSELECT_API Command hold_station(const BodyState& other, Vec3 offset,
                                   const Quat& relative_orientation = {});

// ---- Routes -----------------------------------------------------------------------

struct Waypoint {
    // Give it a velocity to pass through without stopping. The last one is matched instead, and
    // so is any whose position moves along with its velocity from call to call.
    TargetPoint target{};
    double max_speed = infinity;       // m/s
    double position_tolerance = 0.1;   // m
    double velocity_tolerance = 0.01;  // m/s, unless passing through

    constexpr bool operator==(const Waypoint&) const = default;
};
struct Route {
    StaticVector<Waypoint, 32> waypoints{};
    std::optional<Vec3> control_point = std::nullopt;  // body frame; empty is centre of mass

    constexpr bool operator==(const Route&) const = default;
};
struct RouteMemory {
    std::size_t current = 0;  // index of the waypoint being flown
    bool started = false;

    constexpr bool operator==(const RouteMemory&) const = default;
};
struct RouteStep {
    Translation translation{};  // the goal for this tick
    bool finished = false;    // the last waypoint has been reached; keeps holding it
    RouteMemory memory{};       // pass this to the next call

    constexpr bool operator==(const RouteStep&) const = default;
};
// Visit waypoints in order. `progress` is Report::translation from the previous step(),
// or GoalProgress{} on the first call.
JETSELECT_API RouteStep follow(const Route& route, const GoalProgress& progress,
                               const RouteMemory& memory);

}  // namespace jetselect::guidance
