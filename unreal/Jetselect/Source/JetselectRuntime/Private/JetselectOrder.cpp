#include "JetselectOrder.h"

namespace jetselect_unreal {
namespace {

using namespace jetselect;

Vec3 resolve(const Place& place, const Frame& frame) {
    return place.in_frame ? place.position : place.position - frame.position;
}
// A place that is fixed in the world drifts backwards through a moving frame.
Vec3 drift(const Place& place, const Frame& frame) {
    return place.in_frame ? Vec3{} : -frame.velocity;
}

Attitude aim_at(const FlightOrder& order, const BodyState& self, Vec3 place) {
    const Vec3 toward = place - self.position;
    if (!(dot(toward, toward) > 0)) return Attitude::hold();
    return Attitude::point({.body_axis = order.body_axis,
                            .toward = toward,
                            .max_rate = order.max_turn_rate,
                            .tolerance = order.angle_tolerance});
}

Attitude make_attitude(const FlightOrder& order, const BodyState& self,
                       const std::optional<Target>& target, const Frame& frame) {
    switch (order.attitude) {
        case AttitudeOrder::Free: return Attitude::free();
        case AttitudeOrder::Hold: return Attitude::hold();
        case AttitudeOrder::PointAlong:
            return Attitude::point({.body_axis = order.body_axis,
                                    .toward = order.aim,
                                    .max_rate = order.max_turn_rate,
                                    .tolerance = order.angle_tolerance});
        case AttitudeOrder::PointAtPlace:
            return aim_at(order, self, resolve(order.aim_place, frame));
        case AttitudeOrder::PointAtTarget: {
            if (!target) return Attitude::hold();
            const TargetPoint point =
                guidance::point_on(target->body, target->point, target->center_of_mass);
            return aim_at(order, self, point.position);
        }
        case AttitudeOrder::Orientation:
            return Attitude::orientation({.orientation = order.orientation,
                                          .angular_velocity = {},
                                          .max_rate = order.max_turn_rate,
                                          .tolerance = order.angle_tolerance});
        case AttitudeOrder::MatchTarget:
            if (!target) return Attitude::hold();
            return Attitude::orientation(
                {.orientation = target->body.orientation * target->rotation * order.orientation,
                 .angular_velocity = target->body.angular_velocity,
                 .max_rate = order.max_turn_rate,
                 .tolerance = order.angle_tolerance});
        case AttitudeOrder::BodyRate:
            return Attitude::rate({rotate(self.orientation, order.body_rate)});
        case AttitudeOrder::BodyTorque: return Attitude::torque({order.body_torque});
    }
    return Attitude::hold();
}

Translation keep_velocity(const FlightOrder& order, Vec3 velocity) {
    // A match goal rather than a velocity goal because it can carry an acceleration, which is
    // how gravity gets compensated.
    return Translation::match({.target = {.position = {},
                                          .velocity = velocity,
                                          .acceleration = -order.external_acceleration},
                               .control_point = order.control_point,
                               .velocity_tolerance = order.velocity_tolerance});
}

Translation travel(const FlightOrder& order, TargetPoint point) {
    point.acceleration = point.acceleration - order.external_acceleration;
    return Translation::go_to({.target = point,
                               .control_point = order.control_point,
                               .max_speed = order.max_speed,
                               .position_tolerance = order.position_tolerance,
                               .velocity_tolerance = order.velocity_tolerance});
}

Translation make_translation(const FlightOrder& order, const BodyState& self,
                             const std::optional<Target>& target, const Frame& frame) {
    switch (order.translation) {
        case TranslationOrder::Free: return Translation::free();
        case TranslationOrder::Velocity: return keep_velocity(order, order.velocity);
        case TranslationOrder::BodyVelocity:
            return keep_velocity(order, rotate(self.orientation, order.body_velocity));
        case TranslationOrder::BodyForce: return Translation::force({order.body_force});
        case TranslationOrder::GoToPlace:
            return travel(order, {.position = resolve(order.place, frame),
                                  .velocity = drift(order.place, frame),
                                  .acceleration = {}});
        case TranslationOrder::GoToTarget:
        case TranslationOrder::MatchTarget: {
            if (!target) return keep_velocity(order, {});
            const Vec3 local = target->point + rotate(target->rotation, order.offset);
            TargetPoint point = guidance::point_on(target->body, local, target->center_of_mass);
            if (order.translation == TranslationOrder::GoToTarget) return travel(order, point);
            point.acceleration = point.acceleration - order.external_acceleration;
            return Translation::match({.target = point,
                                       .control_point = order.control_point,
                                       .velocity_tolerance = order.velocity_tolerance});
        }
    }
    return Translation::free();
}

bool can_be_automatic(AttitudeMode mode) {
    return mode == AttitudeMode::Free || mode == AttitudeMode::Hold ||
           mode == AttitudeMode::Orientation || mode == AttitudeMode::Point;
}

}  // namespace

BodyState relative_to(const Frame& frame, const BodyState& world) {
    BodyState state = world;
    state.position = world.position - frame.position;
    state.velocity = world.velocity - frame.velocity;
    return state;
}

BodyState carried_forward(const BodyState& sampled, double age) {
    BodyState state = sampled;
    state.position = sampled.position + sampled.velocity * age;
    state.orientation =
        Quat::from_rotation_vector(sampled.angular_velocity * age) * sampled.orientation;
    return state;
}

Command make_command(const FlightOrder& order, const BodyState& self, const Targets& targets,
                     const Frame& frame) {
    const BodyState own = relative_to(frame, self);
    Targets seen = targets;
    if (seen.attitude) seen.attitude->body = relative_to(frame, seen.attitude->body);
    if (seen.translation) seen.translation->body = relative_to(frame, seen.translation->body);

    Command command;
    command.attitude = make_attitude(order, own, seen.attitude, frame);
    command.translation = make_translation(order, own, seen.translation, frame);
    if (order.turn_to_burn && can_be_automatic(command.attitude.mode)) {
        command.attitude = Attitude::automatic({command.attitude});
    }
    return command;
}

Wrench net_wrench(const Ship& ship, const StepResult& result) {
    Wrench net;
    for (std::size_t i = 0; i < result.thrusters.size() && i < ship.thrusters.size(); ++i) {
        const Vec3 force = result.thrusters[i].force;
        net.force = net.force + force;
        net.torque =
            net.torque + cross(ship.thrusters[i].position - ship.body.center_of_mass, force);
    }
    return net;
}

}  // namespace jetselect_unreal
