# Unreal plugin API (draft)

Nothing here is built or compiled yet. It records the intended surface so that the core
API can be judged against it. An early throwaway Unreal project should test the
assumptions marked **check** before this is treated as settled.

## `UJetselectThrusterComponent` (scene component, one per thruster)

Position and direction come from the component's transform relative to the physics body.

| Settings | Outputs for your effects |
|---|---|
| Max thrust (N), min thrust, on/off or continuous | `Throttle` (0 to 1) |
| Gimbal type, limits and rate | `Thrust` (N) |
| Exhaust velocity | `GimbalRotation` |
| Enabled | `bAtLimit` |

## `UJetselectFlightComputerComponent` (actor component, one per ship)

Finds the thrusters, reads mass, centre of mass and inertia from the body, runs `step` on
the physics tick and applies the forces. Applying can be switched off to get outputs only.

- **Commands:** `Coast`, `HoldAttitude`, `PointAxisAt`, `SetTargetOrientation`,
  `SetTargetVelocity`, `MatchVelocityWith(Component)`, `GoTo(Location)`,
  `GoToComponent(Target, MyControlPoint)`, `HoldStation(Actor, Offset)`,
  `SetPilotInput(Translation, Rotation)`
- **Telemetry:** `GetReport`, `GetLayoutReport`
- **Events:** `OnArrived`, `OnSaturationChanged`, `OnLayoutIssue`
- **Setup:** reference-frame actor, priority, objective, and "configure body for space"

"Configure body for space" corrects the engine defaults that break spaceflight: linear
damping, gravity, sleeping, gyroscopic torque (off by default) and inertia conditioning.

## Editor module

Thrust arrows, lever arms, a table of authority per axis, and warnings for axes that
nothing can control.

## Boundary rules

- Units convert in exactly one place. 1 N is 100 Unreal force units, 1 N·m is 10,000 torque
  units and 1 kg·m² is 10,000 kg·cm².
- The core uses only the algebra `v = w x r` and `r x F`, so Unreal's left-handed axes
  should need no conversion. **check**
- Chaos stores rotation, velocity and inertia in single precision, so slow turns and small
  accelerations at high speed lose accuracy. Use the reference-frame actor to keep
  velocities small. **check** the real thresholds.
- Forces are applied on the physics step, not the game tick, using a simulation callback.
- Commands replicate over the network; thruster outputs are worked out locally.
