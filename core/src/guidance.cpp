#include "jetselect/guidance.h"

namespace jetselect::guidance {

TargetPoint point_on(const BodyState& body, Vec3 local_point, Vec3 center_of_mass) {
    const Vec3 w = body.angular_velocity;
    const Vec3 arm = rotate(body.orientation, local_point);
    const Vec3 arm_from_center = rotate(body.orientation, local_point - center_of_mass);
    return {
        .position = body.position + arm,
        .velocity = body.velocity + cross(w, arm),
        .acceleration = cross(w, cross(w, arm_from_center)),
    };
}

Attitude point_at(const BodyState& self, Vec3 body_axis, Vec3 target_position) {
    return Attitude::point({.body_axis = body_axis, .toward = target_position - self.position});
}

Command hold_station(const BodyState& other, Vec3 offset, const Quat& relative_orientation) {
    return {
        .attitude = Attitude::orientation({.orientation = other.orientation * relative_orientation,
                                           .angular_velocity = other.angular_velocity}),
        .translation = Translation::go_to({.target = point_on(other, offset)}),
    };
}

RouteStep follow(const Route& route, const GoalProgress& progress, const RouteMemory& memory) {
    RouteStep result;
    result.memory = memory;
    if (route.waypoints.empty()) {
        result.finished = true;
        return result;
    }

    const std::size_t last = route.waypoints.size() - 1;
    std::size_t& current = result.memory.current;
    if (current > last) current = last;

    // On the first call `progress` may belong to some earlier goal, so ignore it.
    if (memory.started && progress.arrived) {
        if (current == last) {
            result.finished = true;
        } else {
            ++current;
        }
    }
    result.memory.started = true;

    const Waypoint& waypoint = route.waypoints[current];
    result.translation = Translation::go_to({
        .target = waypoint.target,
        .control_point = route.control_point,
        .max_speed = waypoint.max_speed,
        .position_tolerance = waypoint.position_tolerance,
        .velocity_tolerance = waypoint.velocity_tolerance,
        .pass_through = current != last && !(waypoint.target.velocity == Vec3{}),
    });
    return result;
}

}  // namespace jetselect::guidance
