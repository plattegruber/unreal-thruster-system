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

A target with a velocity is a moving target, so move its position along with it every tick. To
fly through a point that stands still, set `pass_through` in the `GoToGoal`: the velocity is then
the one to have at the point.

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
- `follow(route, progress, memory)`: visit waypoints in order. One with a velocity is passed
  through, one without is a stop, and the last one is matched like any target of `go_to`.

They assume straight-line motion, which holds for trips that are short compared with the
orbital period. Orbital transfers belong to the world simulator.

## Guarantees

Tested, on thousands of random ships where that makes sense, with GCC, Clang, AppleClang and MSVC:

- Thrust is always within `[0, max_thrust]`, even if the solver stops early.
- Bad input switches every thruster off and reports `InvalidInput`.
- A `Disabled` thruster outputs zero and a `StuckOn` thruster outputs its maximum.
- An `OnOff` thruster outputs exactly zero or `max_thrust`.
- Gimbals stay within their range and rate, and forces always use the deflection of this tick.
- If the request is attainable, `achieved` equals `requested` to within a millionth. With
  on/off thrusters that goes for the average, and movable ones may first have to swing round.
- If it is not, `Settings::priority` decides what gives way and the report says by how much.
  A part that no thruster can produce is left out; the rest is still delivered.
- The library never allocates memory.
- Flying again from a saved state and `Memory` gives the same bits, on the same binary.

By design, and not something a test can prove: no exceptions, no RTTI, no shared state. That makes
it safe to call from any thread.

Not promised: identical bits from different compilers or processors.

## Tuning

There is little to tune, and the defaults are meant to be left alone at first.

| If | Then |
|---|---|
| The ship overshoots | Check that `body` and the thrusters match what the physics engine uses. If they cannot, lower `authority_margin`. |
| It brakes too early for your taste | Raise `authority_margin` towards 1, if `body` is accurate |
| It never says `arrived` | Loosen the tolerances, or make the jets finer: see `min_thrust` and on/off thrusters below |
| It turns away while accelerating | `Priority::TorqueFirst` |
| It accelerates too feebly while turning | `Priority::ForceFirst` or `Balanced` |
| Too much propellant goes to jets working against each other | `Objective::MinimumFuel` |
| It wobbles around its goal | Give it the state of this tick, not an old one, and use shorter ticks |

## What to expect from the controller

- **Turns and trips** speed up, then brake as late as the thrusters allow, keeping
  some braking power in hand: `Settings::authority_margin` is the share to plan with, 0.8 by
  default.
- **If the real ship differs** from the one described, it still settles, but may overshoot once
  the margin is used up: at the default, from about 1.25 times the stated mass. Keep `body` up to
  date as fuel burns.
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
- **Ships that push themselves along when they turn**, such as one with nothing but a gimbaled
  main engine, turn as far as they can: a single engine cannot roll the ship about its own line
  of thrust, which is reported as `Underactuated`. They drift off while turning, so for them
  `go_to` is best effort. Four engines on cone mounts mostly arrive. A lone engine, or engines on
  hinges that all push the same way, do not: they circle the target within about 200 m in
  our tests, and burn a good part of full thrust all the while. A few small fixed jets cure it.
- **With `Attitude::hold`**, a ship that can push one way but not back may be left with some speed
  that way, from nozzles that push while they swing round.
- **Passing through a point** puts the point first, within the position tolerance, and the velocity
  second. If the ship cannot have that velocity without backing up a long way first, it goes
  through at another one. In 1440 passes with random ships and velocities, 15 missed the point at
  first, nearly all with a main engine that has to be turned; those went back to it and finished
  the route. `arrived` means that it is through; then it carries on at the velocity asked for until it gets another goal. A ship that has to turn a main
  engine often needs longer to pass at a given velocity than to stop there, because it has to turn
  round either way.
- **`time_to_go`** is an estimate, and `infinity` if the ship cannot get there.
- **If a ship cannot do all of it**, it does the part that it can and reports `Underactuated`.

## Movable thrusters

- Nozzles are aimed at the best answer for all thrusters together, including those that are off,
  and stay where they are when nothing is asked of them, or next to nothing: less than a
  hundred-thousandth of their thrust.
- While a nozzle is still swinging round, it fires no harder than it will once it is there, and
  the report says `Saturated` if the rest cannot make up for it.
- The controller counts on the movable thrusters for pushing. For turning it does so only if that
  makes the ship much stronger about some axis; otherwise big engines stay out of it.
- A slow nozzle makes the whole ship cautious: it slows down early enough for the nozzles to come
  round before they have to brake. Give it a rate that swings it round in a fraction
  of the time the ship takes to turn.
- With `Objective::MinimumFuel` the directions are still those of least effort; only the thrusts
  at those directions are the cheapest.

## On/off thrusters

- They pulse, one tick at a time, so that the average is what a throttled thruster would give.
  `throttle`, `force` and `achieved` are what happens this tick; `status` and the fractions
  are about the average. Thrusters that can be throttled do the work alone if they can, and
  otherwise take out the torque of the pulses.
- What a pulse still owes is kept in `Memory`, never more than one pulse for long, and is dropped
  when the thruster is no longer needed. `min_thrust` and `max_throttle_rate` do not apply.
- **One tick at full thrust is the finest step there is.** The ship is left alone while its
  speed is wrong by less than about half of that. It therefore drifts slowly within the
  tolerance and gives a short push now and then instead of buzzing. It can drift out for a
  moment, and `arrived` with it.
- **Choose tolerances to match.** For `go_to`, a velocity tolerance of three pulses
  (`max_thrust * dt / mass` each) works. For turns, the change of turn rate by one pulse
  should be less than half of `sqrt(weakest angular acceleration * tolerance)`. With coarser
  jets ships may take long to settle or not settle at all. Shorter ticks help.
- A big on/off main engine is usually too coarse to stop with. A 10 t ship with a 300 kN one,
  0.6 m/s per tick at 50 Hz, came to within about 10 m of its target and stayed around there.

## What to expect at the limits

- `TorqueFirst` and `ForceFirst` are strict: the important half gets as close as physics
  allows, whatever that costs the other half. A lone engine 1 mm off centre with nothing to
  balance it stays off under `TorqueFirst`. Use `Balanced`, or fix the layout.
- `min_thrust` turns allocation into a puzzle with no quick exact answer. The library finds
  a good choice of thrusters, not always the best, and sticks to it until another is clearly
  better.
- `analyze` and `authority` ignore `min_thrust` and `max_throttle_rate`, take movable thrusters
  at their nominal direction and on/off ones as if they could be throttled.

## Capacity

`JETSELECT_MAX_THRUSTERS` (default 128) fixes the size of every list. Every file in a
program must agree on it; the CMake cache variable of the same name takes care of that.

At the default capacity `step` needs about 210 KB of stack, more in a build without optimisation.
Lower the capacity if you call it from threads with small stacks. Unreal 5.9 gives its worker
threads several megabytes on Windows and Linux.

## Costs

Microseconds for one call of `step`, on one core of a shared cloud machine (Xeon, 2.3 GHz), GCC
13 at `-O3`. Each line is a minute of flying: a trip of a kilometre with a turn, 60 ticks a second.

| Thrusters | | Median | 99 % below | Worst |
|---|---|---|---|---|
| 25 | `go_to` and a turn | 51 | 94 | 171 |
| 25 | with `Attitude::automatic` | 183 | 344 | 406 |
| 25 | the same with a gimbaled engine | 430 | 867 | 1444 |
| 25 | the same with on/off jets | 267 | 450 | 607 |
| 49 | `go_to` and a turn | 114 | 215 | 1277 |
| 49 | with `Attitude::automatic` | 421 | 850 | 1215 |
| 49 | the same with a gimbaled engine | 867 | 1607 | 2293 |
| 49 | the same with on/off jets | 614 | 987 | 1184 |
| 121 | `go_to` and a turn | 766 | 1372 | 2276 |
| 121 | with `Attitude::automatic` | 2020 | 5630 | 6735 |
| 121 | the same with a gimbaled engine | 3531 | 7271 | 10482 |
| 121 | the same with on/off jets | 1834 | 4493 | 5273 |

The other calls, median for random ships: symmetric ones first, then ones with thrusters
scattered all over.

| Thrusters | `allocate` | `allocate`, asking too much | `analyze` |
|---|---|---|---|
| 8 | 17, 25 | 26, 32 | 97, 101 |
| 16 | 17, 4 | 37, 48 | 257, 510 |
| 32 | 6, 6 | 84, 91 | 1023, 2467 |
| 64 | 11, 10 | 181, 177 | 5220, 12319 |
| 128 | 18, 19 | 340, 378 | 22341, 71826 |

`Attitude::automatic` asks many questions about what the ship can do, every tick. If a scene has
several ships with more than a hundred thrusters each, group small neighbouring jets into one, or
spread the ships over threads. `jetselect_benchmark` prints these numbers for your machine.
