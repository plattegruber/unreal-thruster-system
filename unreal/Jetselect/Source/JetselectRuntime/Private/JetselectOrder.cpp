#include "JetselectOrder.h"

#include <cmath>

namespace jetselect_unreal {
namespace {

using namespace jetselect;

TargetPoint resolve(const Place& place, const Frame& frame) {
    if (place.in_frame) {
        return {.position = place.position,
                .velocity = frame.place_velocity,
                .acceleration = frame.place_acceleration};
    }
    // A place that is fixed in the world drifts backwards through a moving frame.
    return {.position = place.position - frame.position,
            .velocity = -frame.velocity,
            .acceleration = {}};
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
            return aim_at(order, self, resolve(order.aim_place, frame).position);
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
            // The stick has been let go.
            if (order.body_rate == Vec3{}) return Attitude::hold();
            return Attitude::rate({rotate(self.orientation, order.body_rate)});
        case AttitudeOrder::BodyTorque: return Attitude::torque({order.body_torque});
    }
    return Attitude::hold();
}

Translation keep_velocity(const FlightOrder& order, Vec3 velocity,
                          std::optional<Vec3> control_point) {
    // A match goal rather than a velocity goal because it can carry an acceleration, which is
    // how gravity gets compensated.
    return Translation::match({.target = {.position = {},
                                          .velocity = velocity,
                                          .acceleration = -order.external_acceleration},
                               .control_point = control_point,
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
                             const std::optional<Target>& target, const Frame& frame,
                             Vec3 velocity_if_lost) {
    switch (order.translation) {
        case TranslationOrder::Free: return Translation::free();
        case TranslationOrder::Velocity:
            return keep_velocity(order, order.velocity, order.control_point);
        case TranslationOrder::BodyVelocity:
            return keep_velocity(order, rotate(self.orientation, order.body_velocity),
                                 order.control_point);
        case TranslationOrder::BodyForce: return Translation::force({order.body_force});
        case TranslationOrder::GoToPlace:
            return travel(order, resolve(order.place, frame));
        case TranslationOrder::GoToTarget:
        case TranslationOrder::MatchTarget: {
            if (!target) return keep_velocity(order, velocity_if_lost - frame.velocity, std::nullopt);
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

// A velocity along the ship's own axes would turn with it, so do not turn the ship for that.
bool can_be_automatic(AttitudeMode mode, TranslationOrder translation) {
    if (translation == TranslationOrder::BodyVelocity) return false;
    return mode == AttitudeMode::Free || mode == AttitudeMode::Hold ||
           mode == AttitudeMode::Orientation || mode == AttitudeMode::Point;
}

}  // namespace

Vec3 rotation_vector(const Quat& q) {
    const Vec3 half = q.w < 0 ? Vec3{-q.x, -q.y, -q.z} : Vec3{q.x, q.y, q.z};
    const double sine = length(half);
    return sine > 0 ? half * (2 * std::atan2(sine, std::abs(q.w)) / sine) : Vec3{};
}

Frame frame_of(const Target& reference) {
    const Vec3 center = reference.center_of_mass;
    const TargetPoint origin = guidance::point_on(reference.body, reference.point, center);
    const Vec3 velocity =
        reference.simulated ? guidance::point_on(reference.body, center, center).velocity
                            : origin.velocity;
    return {.position = origin.position,
            .velocity = velocity,
            .place_velocity = origin.velocity - velocity,
            .place_acceleration = origin.acceleration};
}

bool follows_target(AttitudeOrder order) {
    return order == AttitudeOrder::PointAtTarget || order == AttitudeOrder::MatchTarget;
}

bool follows_target(TranslationOrder order) {
    return order == TranslationOrder::GoToTarget || order == TranslationOrder::MatchTarget;
}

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

Vec3 MotionTrack::speed_after(Timing& timing, bool changed, Vec3 change, Vec3 speed,
                              double frame_time) {
    // In game time, of which one frame can cover a lot when it runs fast.
    const double longest_pause = std::fmax(0.5, 3 * frame_time);  // s
    constexpr double overdue = 2.5;  // intervals; moves on a timer come unevenly
    timing.age += frame_time;
    if (changed) {
        timing.interval = timing.age;
        timing.age = 0;
        return timing.interval <= longest_pause ? change * (1 / timing.interval) : Vec3{};
    }
    const bool stopped = timing.age > longest_pause || timing.age > overdue * timing.interval;
    return stopped ? Vec3{} : speed;
}

BodyState MotionTrack::see(Vec3 position, const Quat& orientation, double frame_time) {
    last_.velocity = speed_after(travel_, position != last_.position, position - last_.position,
                                 last_.velocity, frame_time);
    last_.position = position;
    last_.angular_velocity =
        speed_after(turn_, orientation != last_.orientation,
                    rotation_vector(orientation * conjugate(last_.orientation)),
                    last_.angular_velocity, frame_time);
    last_.orientation = orientation;

    BodyState now = last_;
    now.position = carried_forward(last_, travel_.age).position;
    now.orientation = carried_forward(last_, turn_.age).orientation;
    return now;
}

Command make_command(const FlightOrder& order, const BodyState& self, const Targets& targets,
                     const Frame& frame, Vec3 velocity_if_lost) {
    const BodyState own = relative_to(frame, self);
    Targets seen = targets;
    if (seen.attitude) seen.attitude->body = relative_to(frame, seen.attitude->body);
    if (seen.translation) seen.translation->body = relative_to(frame, seen.translation->body);

    Command command;
    command.attitude = make_attitude(order, own, seen.attitude, frame);
    command.translation =
        make_translation(order, own, seen.translation, frame, velocity_if_lost);
    if (order.turn_to_burn && can_be_automatic(command.attitude.mode, order.translation)) {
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
