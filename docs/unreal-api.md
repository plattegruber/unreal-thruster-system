# Unreal plugin API

The plugin is in [unreal/Jetselect](../unreal/Jetselect). For installing it and flying a first
ship, see [unreal-setup.md](unreal-setup.md), which also says what has and has not been tested.

Units are Unreal's where Unreal has one: cm, cm/s, degrees. Forces are in newtons and torques
in newton metres. "World" means world axes. The ship's own axes are X forward, Y right, Z up.

## `UJetselectThrusterComponent` (scene component, one per thruster)

Attach it where the force acts, with its X axis along the way it pushes the ship. The exhaust
leaves the other way. Set `bForwardIsExhaust` if your nozzles point along the exhaust instead.

| Setting | Meaning |
|---|---|
| `MaxThrust`, `MinThrust` | N. The maximum is a hard cap. |
| `bOnOff` | Full thrust or nothing, averaged by pulsing |
| `ThrottleRate` | Fraction of full thrust per second, 0 for instant |
| `ExhaustVelocity` | m/s, only to report propellant use |
| `bThrusterEnabled`, `bStuckOn` | Damage. The other thrusters make up for it. |
| `Gimbal`, `HingeAxis`, `HingeMin`, `HingeMax`, `ConeAngle`, `GimbalRate` | How it swivels |
| `bFollowMotion` | Read its place again every frame, for engines on moving arms |

| Output | Meaning |
|---|---|
| `Throttle` | 0 to 1. Drive your exhaust effect with it. |
| `Thrust` | N |
| `GimbalRotation` | Relative rotation for a nozzle mesh attached to this component |
| `PropellantFlow` | kg/s |
| `bAtLimit` | Cannot give more, or cannot give less |

All settings can change while playing. The place and direction are remembered when play begins,
so animating the component does not move the force. `RefreshThrusters` reads them again.

## `UJetselectFlightComputerComponent` (actor component, one per ship)

It finds the thrusters on its actor and on actors attached to it, except those that have a
flight computer of their own. It reads mass, centre of mass and inertia from the body on every
physics step, so burning fuel or welding on cargo needs no extra call. But cargo moves the centre of
mass, and that is what `GoTo` and `HoldStation` keep in place: the hull slides along. To load a
parked ship, use `GoToComponent` with a `MyControlPoint` on the hull.

### Orders

An order stays in force until it is replaced. Attitude and translation are independent.

| Attitude | |
|---|---|
| `FreeAttitude` | No torque. A spin continues. |
| `HoldAttitude` | Stop turning |
| `PointAxisAt(BodyAxis, WorldLocation)` | Aim an axis of the ship at a place |
| `PointAxisAlong(BodyAxis, WorldDirection)` | Aim it along a direction |
| `PointAxisAtComponent(BodyAxis, Target)` | Keep it aimed at a component |
| `SetTargetOrientation(WorldRotation)` | Take up a full rotation |
| `MatchOrientationOf(Target, RelativeRotation)` | The same, relative to a component that may turn |

| Translation | |
|---|---|
| `FreeTranslation` | No force. Motion continues. |
| `SetTargetVelocity(WorldVelocity)` | Travel at a velocity. Zero stops the ship. |
| `MatchVelocityWith(Target)` | Match a component, including what its body's spin adds |
| `GoTo(WorldLocation, MaxSpeed)` | Go to a place in the world and stop there, also if the `ReferenceFrame` moves |
| `GoToComponent(Target, MyControlPoint, MaxSpeed, Offset)` | Bring a part of the ship to a component and match its motion |

| Both | |
|---|---|
| `Coast` | No force, no torque |
| `HoldStation(Actor, Offset, RelativeRotation, MaxSpeed)` | Keep a place beside another actor's root, turning with it. If the root is a plain scene component with a simulating mesh under it, beside that mesh. |
| `SetPilotInput(Translation, Rotation)` | Fly by hand, sticks from -1 to 1 along the ship's own axes |
| `SetCommand(Command)`, `GetCommand` | Everything above as one struct, plus raw force and torque, and places that move with the reference frame (`bAimMovesWithFrame` for `Aim`, `bLocationMovesWithFrame` for `Location`) |

If a target is destroyed, the ship stops turning and holds the velocity it has at that moment.

In `SetPilotInput`, positive `Rotation.X` raises the right side, `Rotation.Y` lowers the nose
and `Rotation.Z` turns the nose right. With `bPilotFlightAssist` the translation stick sets a
speed. Without it the stick sets a push, and the ship drifts when it is released. A turn rate stays in
force under a later `GoTo` or `SetTargetVelocity`, so send zeros first. The ship then stops turning, and
`bTurnToBurn` applies again.

### Telemetry

- `GetReport`: status, requested and achieved force and torque, the share delivered, distance,
  angle, speed error, estimated time to go, propellant flow. With async physics it takes a few ticks
  until a new order shows in it. Until then nothing counts as reached and the times to go are -1, but the
  rest is still about the old order.
- `GetLayoutReport`: the largest force, torque and acceleration along each axis, and a list of
  problems in words. Only the thrusters that are still on the ship's body count. It can be slow
  for ships with many thrusters, see Costs below.
- `GetStoppingDistance`: "if I order a stop now, how far will I travel?", in cm. How far ahead a point has
  to be for `GoTo`, with `MaxSpeed` at the present speed, to stop there without flying past. It uses the
  present attitude order, `bTurnToBurn` and `MaxTurnRate`, and measures relative to the `ReferenceFrame`.
  -1 if the ship cannot stop, or has no body, so check for that before you compare it with a distance. Use
  it to warn the player, or to order the stop when the time has come: at 1.1 times this distance or more.
  If the `ReferenceFrame` moves, the point has to move with it: order that stop with `GoToComponent` on it
  and an `Offset`, or with `SetCommand` and `bLocationMovesWithFrame`. `GoTo` stops in the world instead.
  Some ships need more still, see [known limitations](limitations.md#what-to-expect-in-flight).
- `GetThrusters`: the thrusters in use.
- `OnArrived`: once per order, when all its goals are reached.
- `OnSaturationChanged`: the thrusters have become unable, or able again, to do what is asked.
- `OnLayoutIssue`: the thrusters changed and now there is something the ship cannot do.
- `GetLastStep` (C++): the raw `jetselect::StepResult`.

### Setup

| Setting | Meaning |
|---|---|
| `bThrustersEnabled` | Main switch |
| `bApplyForces` | Clear it to get outputs only, and push the body yourself |
| `bConfigureBodyForSpace` | Run `ConfigureBodyForSpace` when play begins. On by default. |
| `Priority`, `Objective`, `AuthorityMargin` | See `Settings` in [api.md](api.md) |
| `bTurnToBurn` | The ship may turn by itself to use a stronger engine. Off by default. **Turn it on for ships with one big engine**: without it they brake on their small jets, which can take 40 times as long. The ship does not turn by itself while it follows a turn rate or a velocity along its own axes, as with `SetPilotInput`, but does once the turn rate is zero and it has another translation order. |
| `ReferenceFrame` | Velocities are measured relative to this actor's root, or its centre of mass if it is simulating. If it is destroyed, they are relative to the world again. |
| `ExternalAcceleration` | cm/s², what your own gravity does to the ship but not to what it flies to. The thrusters counter it. Forces on the body that are not mentioned here are taken to pull at the target too. |
| `MaxTurnRate`, `AngleTolerance`, `PositionTolerance`, `VelocityTolerance` | Limits, and what counts as arrived |
| `PilotMaxSpeed`, `PilotMaxTurnRate`, `bPilotFlightAssist` | For `SetPilotInput` |
| `bDrawForces`, `DrawScale` | Debug drawing |

- `ConfigureBodyForSpace` changes the engine defaults that break spaceflight: it turns off
  damping, gravity, sleeping and inertia conditioning, turns on gyroscopic torque, and raises
  the spin limit to at least 3600 degrees per second.
- `CheckSetup` returns everything that looks wrong with the ship and its present order, in
  words. It also runs by itself, one second
  after play begins, and writes what it finds to the log under `LogJetselect`.
- `SetPhysicsBody` picks the body, if it is not the actor's own root.
- `RefreshThrusters` reads the thrusters again after one has been moved.

## Editor

Selecting a flight computer or a thruster shows the push of every thruster, the range of its
gimbal, the lever arm to the centre of mass, and a table of what the ship can do along each
axis, with warnings in yellow.

## How it works

- **Physics step.** A Chaos simulation callback runs `jetselect::step` on the physics thread
  before every step, with async physics on or off. The game thread hands it the orders each
  frame, and reads the outputs back after physics.
- **Force.** The sum of all thruster forces is applied at the centre of mass, along with the
  sum of their torques. For a rigid body this is the same as pushing at each thruster. What Chaos
  rounded off its velocity and spin in the last step is added, and its rotation is set right in the
  last digit.
- **Targets.** If a target is fixed to a simulating body, that body is read on the physics
  thread at the moment of the step. Otherwise its velocity is worked out from how far it moves
  and how long that took, so it may well be moved less often than every frame, by a timer or by
  replication. In between it is taken to carry on, until its next move is well overdue. After
  more than half a second at rest its velocity is known from the second move on, so a target that
  is moved less often than twice a second always looks as if it stands still. In
  fast-forward, three frames are allowed if that is longer. The same goes for `ReferenceFrame`. It may
  be attached to something that game code turns, such as the pivot of an orbit: the speed that counts is
  that of its own root.
  A port that is fixed to a moved station is seen as part of it, so that it can turn with it, as
  long as nothing in between moves and it is not attached to a socket.
- **Units** are converted in one file, `JetselectUnits.h`: 1 N is 100 Unreal force units, 1 N m
  is 10,000 torque units and 1 kg m² is 10,000 kg cm².
- **No handedness conversion.** Unreal's axes are left-handed, but only drawings care. The
  library uses `v = w x r`, `torque = r x F` and quaternion rotation. Unreal computes all three
  with the same formulas in terms of components, so components can be copied as they are.
- **Velocity.** Chaos stores the velocity of the centre of mass and the position of the actor's
  origin. The plugin converts between them.
- **Modules.** `JetselectCore` is the library, copied in by `tools/package_unreal.py` and
  compiled with precise floating point. `JetselectRuntime` has the components, and
  `JetselectEditor` the drawing.

## Limits

- **Precision.** Chaos stores rotation and velocity in single precision, which loses small pushes
  on a fast ship and very slow turns. The plugin makes up for that on the ships it flies, but not
  with `bApplyForces` off. See [Large ships in Unreal](limitations.md#large-ships-in-unreal).
- **Networking.** Orders replicate from the server, so give them there. Each machine then flies
  the body itself if it simulates there. Where it does not, outputs stay at zero. Chaos
  resimulation (network physics prediction) is not supported: the solver's memory is not
  rewound.
- **One body.** A ship is one rigid body, possibly welded. Ships joined by physics constraints
  are not modelled as one.
- **Two flight computers on one body**, for example after welding two ships together, would
  fight. Clear `bThrustersEnabled` on one of them.
- **Thrusters.** At most 128 per ship. For more, package the plugin with
  `--max-thrusters 200`, say, and rebuild. Later updates keep the number. Extra ones are ignored everywhere until one of the others leaves
  the ship, and `CheckSetup` says so.

## Costs

- **Every physics step**, on the physics thread: one call of `jetselect::step`. See the table in
  [api.md](api.md#costs). Up to 25 thrusters it is well under a millisecond in the median, and
  about one at 50. With over a hundred, and with `bTurnToBurn` on, it is 2 to 5 ms, and at
  worst 12.
  `MinThrust` and many swivelling thrusters cost far more, up to tens of milliseconds at worst
  with a hundred of them.
- **`GetStoppingDistance`**, on the game thread, worked out afresh at every call: 0.2 to 1.3 ms in the
  median at 25 thrusters, up to 2.6 ms at 49, and 1 to 7 ms with over a hundred. For a warning light,
  a few times a second is plenty.
- **`GetLayoutReport`**, on the game thread: about 1 ms at 25 thrusters, 5 to 16 ms at 64 and 20 to
  100 ms at 128. Call it at a moment when a hitch does not matter. The answer is kept until the ship
  changes, but with `bFollowMotion` thrusters that is all the time. It only runs by itself if
  something is bound to `OnLayoutIssue`, or while you have a ship selected in the editor.
- **Memory**: a few hundred kB for each ship.

These were measured outside Unreal, on a shared cloud machine.
