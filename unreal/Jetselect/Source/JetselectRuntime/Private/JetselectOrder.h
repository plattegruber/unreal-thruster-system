// Turns what an Unreal user asked for into a jetselect::Command for one physics step.
// Engine-free and in SI units, so it can be tested alone (see unreal/tests).
#pragma once

#include <cstdint>
#include <optional>

#include "jetselect/jetselect.h"

namespace jetselect_unreal {

enum class AttitudeOrder : std::uint8_t {
    Free,
    Hold,
    PointAlong,    // aim body_axis along `aim`
    PointAtPlace,  // aim body_axis at `aim_place`
    PointAtTarget, // aim body_axis at the target point
    Orientation,
    MatchTarget,   // the target's orientation times `orientation`, turning with it
    BodyRate,
    BodyTorque,
};

enum class TranslationOrder : std::uint8_t {
    Free,
    Velocity,
    MatchTarget,  // the target point's velocity
    GoToPlace,
    GoToTarget,   // the target point plus `offset`, which turns with the target
    BodyVelocity,
    BodyForce,
};

// A fixed place. In the reference frame if there is one and `in_frame` is set, else world.
struct Place {
    jetselect::Vec3 position{};
    bool in_frame = false;
};

struct FlightOrder {
    AttitudeOrder attitude = AttitudeOrder::Free;
    jetselect::Vec3 body_axis{1, 0, 0};
    jetselect::Vec3 aim{1, 0, 0};
    Place aim_place{};
    jetselect::Quat orientation{};
    jetselect::Vec3 body_rate{};    // rad/s
    jetselect::Vec3 body_torque{};  // N m
    double max_turn_rate = jetselect::infinity;
    double angle_tolerance = 0.0175;
    bool turn_to_burn = false;

    TranslationOrder translation = TranslationOrder::Free;
    jetselect::Vec3 velocity{};  // relative to the reference frame
    Place place{};
    jetselect::Vec3 offset{};
    jetselect::Vec3 body_velocity{};
    jetselect::Vec3 body_force{};  // N
    std::optional<jetselect::Vec3> control_point = std::nullopt;
    double max_speed = jetselect::infinity;
    double position_tolerance = 0.1;
    double velocity_tolerance = 0.01;

    // Acceleration that something else gives the ship but not the target, such as gravity.
    jetselect::Vec3 external_acceleration{};
};

// Something to aim at, fly to or follow: a component on another body. The body's state is in
// the world frame, the rest is in the body's own frame.
struct Target {
    jetselect::BodyState body{};
    jetselect::Vec3 center_of_mass{};
    jetselect::Vec3 point{};
    jetselect::Quat rotation{};
};
struct Targets {
    std::optional<Target> attitude = std::nullopt;
    std::optional<Target> translation = std::nullopt;
};

// The non-rotating frame that velocities are measured in.
struct Frame {
    jetselect::Vec3 position{};
    jetselect::Vec3 velocity{};
    // How the places that move with the frame move within it. See frame_of.
    jetselect::Vec3 place_velocity{};
    jetselect::Vec3 place_acceleration{};
};

// The frame of a reference body. Places are measured from the reference point, as the user sees
// it, but velocities from the centre of mass, the one point that a spin does not swing about.
Frame frame_of(const Target& reference);

jetselect::BodyState relative_to(const Frame& frame, const jetselect::BodyState& world);

// A body seen at `age` seconds after `sampled`, moving steadily.
jetselect::BodyState carried_forward(const jetselect::BodyState& sampled, double age);

bool follows_target(AttitudeOrder order);
bool follows_target(TranslationOrder order);

// `self` is in the world frame. An order whose target is missing (perhaps it was destroyed)
// stops the turn, or holds `velocity_if_lost`, also in the world frame.
jetselect::Command make_command(const FlightOrder& order, const jetselect::BodyState& self,
                                const Targets& targets, const Frame& frame,
                                jetselect::Vec3 velocity_if_lost);

// Net force and torque about the centre of mass, body frame, from the individual outputs.
jetselect::Wrench net_wrench(const jetselect::Ship& ship, const jetselect::StepResult& result);

}  // namespace jetselect_unreal
