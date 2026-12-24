# The jetselect API

Include `jetselect/jetselect.h` for everything, or the individual headers listed below.
The headers hold the field-by-field reference; this page is the tour.

## What the library owns, and what it does not

| Layer | Owns | Who |
|---|---|---|
| World simulator | Where things are, gravity, orbits, collisions, time | You |
| Guidance | Turning "go from A to B" into a target for right now | You, with optional helpers from `guidance.h` |
| Execution | The force at each thruster to reach that target | `step()` |

The library knows only what it is told each tick. It never sees an orbit, a planet or
another ship; it sees a target point that has a position and a velocity.

## Conventions

- **Units** are SI: m, kg, s, N, N·m, radians. `8_deg` converts from degrees.
- **Reference frame:** any non-rotating frame, chosen by you and used throughout. For ships
  orbiting together, use one that moves with the formation, which keeps the numbers small.
- **Body frame:** fixed to the ship, with its origin wherever you like.

| In the body frame | In the reference frame |
|---|---|
| `MassProperties`, `Thruster` | `BodyState` |
| `body_axis`, `control_point` | `TargetPoint`, orientations, velocities, `toward` |
| raw force and torque goals | angular velocities, including `Attitude::rate` |
| every output | |

For pilot-style rates, rotate first: `rotate(state.orientation, body_rate)`.

- **Infinity** means "no limit" for speeds and rates, or "responds instantly" for
  throttles and gimbals.

## Describing a ship (`ship.h`)

A `Ship` is a mass, a list of thrusters and a few settings, all plain values. Fuel burn,
damage and docking are edits you make between ticks.

- `Thruster::direction` is the way the force pushes the ship; exhaust leaves the other way.
- `Thruster::max_thrust` must be set. Forgetting it is an error, not a dead thruster.
- To take a thruster out of service use `Availability::Disabled`. Removing it from the list
  renumbers the others.
- `Gimbal::hinge` and `Gimbal::cone` describe thrusters that swivel.
- `Settings::priority` decides what gives way when the thrusters cannot do everything.

`validate(ship)` lists every problem and which thruster it concerns.

## Saying what you want (`command.h`)

A `Command` is one rotation goal and one translation goal.

| Rotation | Meaning |
|---|---|
| `Attitude::free()` | ask for no torque; a spin continues |
| `Attitude::hold()` | stop rotating |
| `Attitude::rate(...)` | spin at a rate |
| `Attitude::point(...)` | aim one axis of the ship, roll left free |
| `Attitude::orientation(...)` | take up a full orientation |
| `Attitude::torque(...)` | raw torque |
| `Attitude::automatic(...)` | turn whenever that serves the translation goal |

| Translation | Meaning |
|---|---|
| `Translation::free()` | ask for no force; motion continues |
| `Translation::velocity(...)` | travel at a velocity |
| `Translation::match(...)` | match a moving point's velocity |
| `Translation::go_to(...)` | arrive at a moving point and match its motion |
| `Translation::force(...)` | raw force |

`go_to` decides when to brake and reports `arrived`, so nobody has to say "stop now".
`control_point` applies a translation goal to a spot on the hull, such as a docking port.

## Running it (`step.h`)

```cpp
StepResult    step    (ship, state, command, memory, dt);  // both halves
ControlResult control (ship, state, command, memory, dt);  // goals -> force and torque
Allocation    allocate(ship, desired,        memory, dt);  // force and torque -> thrusters
```

All three are pure functions. Whatever must survive to the next tick (gimbal angles, the
solver's starting point) is in `Memory`: start with `Memory{}` and pass back the one you
were given. It is a plain value, so saving, replaying and rolling back are copies.

`state` and a moving target must be from the same instant. If the target is a tick older than
the ship, the ship settles that much to one side.

`Autopilot` (`autopilot.h`) carries `Memory` for you and does nothing else.

## Reading the result (`result.h`)

`StepResult::thrusters` has one entry per thruster, in order: the force to apply, plus
throttle, gimbal deflection and propellant flow to drive your own effects.

`StepResult::report` compares `requested` with `achieved`, gives the share delivered, and
tracks progress towards each goal.

## Asking what a ship can do (`analysis.h`)

`analyze(ship)` gives the pure force and torque available along each axis, and lists
problems such as an axis nothing can turn. `authority()` answers the same question for one
mix of force and torque. The two estimates give the time for a turn or a velocity change.

## Guidance helpers (`guidance.h`)

- `point_on(body, local_point)`: a point fixed to another moving, spinning body
- `point_at(self, axis, place)`: aim at a place
- `hold_station(other, offset)`: keep formation, turning with the other body
- `follow(route, progress, memory)`: visit waypoints in order

They assume straight-line motion, which holds for trips that are short compared with the
orbital period. Orbital transfers belong to the world simulator.

## Guarantees

All of these are tested, on thousands of random ships where that makes sense.

- Thrust is always within `[0, max_thrust]`, even if the solver stops early.
- Bad input switches every thruster off and reports `InvalidInput`.
- Results depend only on the arguments; the same binary gives the same bits.
- No exceptions, no RTTI, no memory allocation and no shared state, so the library is safe
  from any thread.
- A `Disabled` thruster outputs zero and a `StuckOn` thruster outputs its maximum.
- If the request is attainable, `achieved` equals `requested` to within a millionth.
- If it is not, `Settings::priority` decides what gives way and the report says by how much.
  A part that no thruster can produce is left out; the rest is still delivered.

## What to expect from the controller

- **Turns and trips** speed up, then brake as late as the thrusters allow, keeping
  some braking power in hand: `Settings::authority_margin` is the share to plan with, 0.8 by
  default. There is nothing else to tune.
- **If the real ship differs** from the one described, it still settles, but may overshoot once
  the margin is used up. Keep `body` up to date as fuel burns.
- **There is no integrator.** A steady push the library is not told about, such as drag, leaves a
  small constant offset. Gravity that pulls on ship and target alike does not matter.
  `TargetPoint::acceleration` is where to tell it about the rest.
- **Turning and travelling at once:** `Settings::priority` sets how much of the torque a turn may
  take while there is a translation goal: all of it with `TorqueFirst`, half with `Balanced`,
  a quarter with `ForceFirst`.
- **`Attitude::automatic`** turns the direction of strongest push, usually the main engine, to
  where it is needed, if that saves a good part of the time. It takes the attitude you prefer
  when it is done. The small thrusters steer meanwhile.
- **`arrived`** stays on for a ship that has settled. With automatic, the ship does not turn for
  leftovers inside the tolerance, so choose tolerances you can live with.
- **An engine with `min_thrust`** cannot stop more finely than one tick at its lowest thrust. Give
  `go_to` tolerances wider than that or it will keep correcting.
- **Very lopsided ships**, with hundreds of times less thrust or torque one way than another, may
  fly past the target and need a second approach, most of all when they start out spinning.
- **`time_to_go`** is an estimate, and `infinity` if the ship cannot get there.
- **If a ship cannot do all of it**, it does the part that it can and reports `Underactuated`.

## What to expect at the limits

- `TorqueFirst` and `ForceFirst` are strict: the important half gets as close as physics
  allows, whatever that costs the other half. A lone engine 1 mm off centre with nothing to
  balance it stays off under `TorqueFirst`. Use `Balanced`, or fix the layout.
- `min_thrust` turns allocation into a puzzle with no quick exact answer. The library finds
  a good choice of thrusters, not always the best, and sticks to it until another is clearly
  better.
- `analyze` and `authority` ignore `min_thrust`, `max_throttle_rate` and gimbals.

## Capacity

`JETSELECT_MAX_THRUSTERS` (default 128) fixes the size of every list. Every file in a
program must agree on it; the CMake cache variable of the same name takes care of that.

At the default capacity `step` needs about 120 KB of stack. Lower the capacity if you call
it from threads with small stacks.
