# The jetselect API

Include `jetselect/jetselect.h` for everything, or the individual headers listed below.
The headers hold the field-by-field reference; this page is the tour.

What may surprise you is collected in [known limitations](limitations.md).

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
| `Attitude::automatic(...)` | turn whenever that serves the translation goal. The one to use for a ship with one big engine. |

| Translation | Meaning |
|---|---|
| `Translation::free()` | ask for no force; motion continues |
| `Translation::velocity(...)` | travel at a velocity |
| `Translation::match(...)` | match a moving point's velocity |
| `Translation::go_to(...)` | arrive at a moving point and match its motion |
| `Translation::force(...)` | raw force |

`go_to` decides when to brake and reports `arrived`, so nobody has to say "stop now". Give it while
the ship is still cruising, with `max_speed` at the present speed.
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
mix of force and torque. `estimate_turn_time()` and `estimate_velocity_change_time()` give the time
for a turn or a velocity change.

`estimate_stop(ship, state, attitude, target_velocity)` answers "if I order a stop now, how far will I
travel?", in metres and seconds. It is the one to ask while flying. The distance is how far ahead on
the line of travel a point has to be for a `go_to`, ordered now with that attitude and `max_speed` at the
present speed, to stop there without flying past.

- Pass the attitude that the order will have. With `Attitude::automatic` the estimate counts turning the
  main engine round, and any turn the ship is making already. With another attitude it counts only
  what the thrusters can do while the ship takes it up and keeps it.
- `target_velocity` is that of the point. Speed and distance are as seen from there.
- It has some in hand. For the ships in our tests the least that would do is 0.8 to 1 times the
  estimate, and down to 0.6 with `Attitude::automatic`, as the jets brake too while the ship turns.
  Still, order the stop from 1.1 times the estimate or more, as nearer than that it can end in small
  corrections that take long. From 1.7 times it if a small ship is in the middle of a turn and the stop
  has to be quick. [Known limitations](limitations.md#what-to-expect-in-flight) lists the
  ships for which it is further out, to either side.
- `distance` is that of the centre of mass. It is infinite, with `Status::Underactuated`, if the ship
  cannot stop, and NaN for invalid input.
- `time` is for the braking and the turn before it. The last metres go gently, so `arrived` comes
  later than that.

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
  `min_thrust` and movable thrusters are the exceptions, see their sections below.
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
  where it is needed, if that gets the ship there in 70 % of the time or less. Coasting that is
  needed either way does not count, nor does turning back afterwards, unless the target keeps
  speeding up. A ship that is up to speed coasts in the attitude you prefer until it is time to
  turn round and brake. If it is going to miss the point, it turns aside first to put that right. It takes the
  attitude you prefer when it is done, which may be right beside the target. If the hull is long, go
  to a point more than its length away first, and fly the last stretch with a fixed attitude:
  sideways, if no jets push fore and aft. The small thrusters steer meanwhile.
- **With automatic and a `control_point`**, turning moves the point, so the ship settles for the
  attitude to end in when it first turns to burn, and flies its centre of mass to where that puts it.
  With `Attitude::point` it may roll at the end to get there. With `hold` or `free` it ends in about the
  attitude in which it brakes, or after a short trip in the one it had at the start.
- **While a ship turns, its main engine stays off** if what it does now would have to be undone later.
  So a heading and a speed can be ordered together.
- **A target that keeps speeding up** may need the main engine all the time. With automatic, the
  ship then stays turned to where the target is speeding up to, and takes the attitude you prefer
  only once the target eases off; `attitude.arrived` stays off until then. If the ship cannot speed
  up as fast in any attitude it may take, the report says `Saturated` and `time_to_go` is infinite.
- **`arrived`** stays on for a ship that has settled. With automatic, the ship does not turn for
  leftovers inside the tolerance, so choose tolerances you can live with.
- **`max_rate`** holds for every turn, also those that `Attitude::automatic` decides on.
- **`tolerance` of an attitude** holds for a ship that is there. While it still has to change speed, it
  points itself to within 0.3 degrees, whatever the tolerance: small jets would have to make up for an
  engine that points further aside, and hold it up.
- **An engine with `min_thrust`** cannot stop more finely than one tick at its lowest thrust. Give
  `go_to` tolerances wider than that or it will keep correcting. The controller does not count on such an
  engine to brake gently, so it brakes in short, strong burns. Once the ship is there, jets with
  `min_thrust` are left alone as on/off ones are, see below. Holding a place that turns or speeds up
  gently, they take mostly 1.2 to 2.6 times the thrust it needs, and up to 5 times if it needs only a few
  hundredths of what they can do. The report then often says something other than `Ok` although the ship
  keeps its place, so go by `arrived`. With automatic, a coarse main engine may leave the last metres to
  the jets. In 60 random trips of 100 m to 3 km with the tug of the examples, 2 went 5 to 7 m past the
  target with a minimum of 10 %, 1 by 11 m with 30 % and 2 by up to 13 m with 50 %. Without a minimum
  none went further than 3 m.
- **A ship that nothing can push backwards**, flown with a heading and `Priority::ForceFirst`, may need one
  more turn for the last of its speed. Of 300 random orders to a 300 m freighter the slowest took 1.7
  times as long as three half turns and the burn.
- **Very lopsided ships**, with hundreds of times less thrust or torque one way than another, may
  fly past the target and need a second approach, most of all when they start out spinning.
- **Turning round to brake** needs jets that match the engine. Of 200 random trips on ships whose
  only way to push fore and aft was the main engine, 5 flew past the target by more than 2 % of the
  distance: by 11 m on a trip of 51 m, and at worst by 624 m on one of 1085 m. All five started
  off with some speed. They came back and settled. A few jets that push fore and aft, or a lower
  `max_speed`, make it easier.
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
  the route. `arrived` means that it is through; then it carries on at the velocity asked for until
  it gets another goal. A ship that has to turn a main engine often needs longer to pass at a given
  velocity than to stop there, because it has to turn round either way.
- **The last of the speed goes gently**, over some ten ticks or more, and no faster than the
  tolerances call for. So wide tolerances make a trip a little longer, not shorter.
- **`time_to_go`** is an estimate, and `infinity` if the ship cannot get there. It allows for turns, for
  the gentle end, and for sideways motion except while `Attitude::automatic` flies on the main engine.
- **`go_to` flies the centre of mass** unless there is a `control_point`. Loading cargo moves the
  centre of mass, and so the hull. A ship that loads while it is parked needs a `control_point` fixed
  to the hull.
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
- Aiming nozzles is a search that can end in a second-best answer. With thrusters scattered at
  random, about 1 attainable request in 500 is left a little or a lot short for good
  (49 of 22,584, and 17 of 44,997 for flat layouts). The report shows it in the fractions.
- With `Objective::MinimumFuel` the directions are still those of least effort; only the thrusts
  at those directions are the cheapest.

## On/off thrusters

- They pulse, one tick at a time, so that the average is what a throttled thruster would give.
  `throttle`, `force` and `achieved` are what happens this tick; `status` and the fractions
  are about the average. Thrusters that can be throttled do the work alone if they can, and
  otherwise take out the torque of the pulses. What those could not take out they make up for later.
- What a pulse still owes is kept in `Memory`, never more than one pulse for long, and is dropped
  when the thruster is no longer needed. `min_thrust` and `max_throttle_rate` do not apply, and
  are not checked.
- **One tick at full thrust is the finest step there is.** The ship is left alone while its
  speed is wrong by less than about half of that. It therefore drifts slowly within the
  tolerance and gives a short push now and then instead of buzzing. It can drift out for a
  moment, and `arrived` with it. The 12 t tug of the examples, with a trip behind it that cost 5
  to 8 m/s, used about 0.01 m/s in the next five minutes with jets of 440 N, and up to 0.3 with 2000 N.
- **Choose tolerances to match.** For `go_to`, a velocity tolerance of three pulses
  (`max_thrust * dt / mass` each) works. If `control_point` is away from the centre of mass, turning
  moves it too: add the distance between them times the change of turn rate by one pulse, or
  `arrived` keeps dropping out. For turns, the change of turn rate by one pulse
  should be less than half of `sqrt(weakest angular acceleration * tolerance)`. With coarser
  jets ships may take long to settle or not settle at all. Shorter ticks help.
- A big on/off main engine is usually too coarse to stop with. A 10 t ship with a 300 kN one,
  0.6 m/s per tick at 50 Hz, came to within about 10 m of its target and stayed around there.

## What to expect at the limits

- `TorqueFirst` and `ForceFirst` are strict: the important half gets as close as physics
  allows, whatever that costs the other half. A lone engine 1 mm off centre with nothing to
  balance it stays off under `TorqueFirst`. Use `Balanced`, or fix the layout.
  What is only a matter of time does not count as a limit: while slow throttles build up, the
  important half waits for them rather than push the other half off course. So a main engine never
  helps slow jets to start a turn.
- `min_thrust` turns allocation into a puzzle with no quick exact answer. The library finds
  a good choice of thrusters, not always the best, and sticks to it until another is clearly
  better. `priority` counts here too: with `ForceFirst` one of two engines may light although that
  turns the ship, and with `TorqueFirst` it does not. A push of much less than the minimum
  is rounded to nothing.
- `analyze` and `authority` ignore `min_thrust` and `max_throttle_rate`, take movable thrusters
  at their nominal direction and on/off ones as if they could be throttled.

- Directions of thrust are taken as exact to about a millionth, no better than single precision and
  a few rotations leave them. Control that rests on less than that, such as two jets pushing
  forwards because both are a hair crooked, counts as none: `analyze` does not list it, and
  nothing is burnt for it.

## Capacity

`JETSELECT_MAX_THRUSTERS` (default 128) fixes the size of every list. Every file in a
program must agree on it; the CMake cache variable of the same name takes care of that.

At the default capacity `step` needs about 210 KB of stack, more in a build without optimisation.
Lower the capacity if you call it from threads with small stacks. Unreal 5.9 gives its worker
threads several megabytes on Windows and Linux.

## Costs

Microseconds for one call of `step`, on one core of a shared cloud machine (Xeon, 2.3 GHz), GCC
13 at `-O3`. Each line is a minute of flying: a trip of a kilometre with a turn, 60 ticks a second.
The machine is a noisy one: the same run can take half as long again a minute later.
These are from before the last change to how a ship brakes while it turns. Side by side on the same
day, that made `go_to` and a turn take about 40 % longer, and the trip with `Attitude::automatic` 15 %.

| Thrusters | | Median | 99 % below | Worst |
|---|---|---|---|---|
| 25 | `go_to` and a turn | 87 | 195 | 309 |
| 25 | with `Attitude::automatic` | 383 | 796 | 885 |
| 25 | the same with a gimbaled engine | 905 | 1462 | 2405 |
| 25 | the same with on/off jets | 718 | 1176 | 1368 |
| 25 | the same with jets that have a `min_thrust` of 30 % | 944 | 2186 | 3370 |
| 49 | `go_to` and a turn | 211 | 517 | 590 |
| 49 | with `Attitude::automatic` | 838 | 2459 | 3768 |
| 49 | the same with a gimbaled engine | 1446 | 2969 | 3893 |
| 49 | the same with on/off jets | 1072 | 2301 | 2941 |
| 49 | the same with jets that have a `min_thrust` of 30 % | 2417 | 5752 | 7845 |
| 121 | `go_to` and a turn | 609 | 1074 | 1494 |
| 121 | with `Attitude::automatic` | 2131 | 4419 | 6534 |
| 121 | the same with a gimbaled engine | 3935 | 7005 | 9209 |
| 121 | the same with on/off jets | 2736 | 5156 | 5713 |
| 121 | the same with jets that have a `min_thrust` of 30 % | 6446 | 13194 | 23765 |

`estimate_stop` for the same ships, in the same run:

| Thrusters | | Median | 99 % below | Worst |
|---|---|---|---|---|
| 25 | nose held | 178 | 272 | 321 |
| 25 | with `Attitude::automatic` | 846 | 1263 | 1443 |
| 25 | the same with a gimbaled engine | 1321 | 1695 | 1880 |
| 49 | nose held | 422 | 670 | 1017 |
| 49 | with `Attitude::automatic` | 1409 | 2238 | 2585 |
| 49 | the same with a gimbaled engine | 1982 | 3076 | 4616 |
| 121 | nose held | 1223 | 1692 | 2684 |
| 121 | with `Attitude::automatic` | 4163 | 5539 | 9035 |
| 121 | the same with a gimbaled engine | 5825 | 7784 | 10566 |

The other calls, median for random ships: symmetric ones first, then ones with thrusters
scattered all over.

| Thrusters | `allocate` | `allocate`, asking too much | `analyze` |
|---|---|---|---|
| 8 | 14, 32 | 17, 33 | 110, 162 |
| 16 | 26, 14 | 44, 71 | 425, 989 |
| 32 | 14, 19 | 119, 141 | 1766, 4162 |
| 64 | 23, 28 | 263, 295 | 7707, 20412 |
| 128 | 42, 44 | 606, 588 | 38513, 84449 |

**Special thrusters cost far more.** With `min_thrust`, `allocate` has to try out which thrusters
to fire, and movable nozzles have to be aimed. The same ships again, with a `min_thrust` of
30 % on every thruster, and with a mixture: a third movable, half with `min_thrust`, a fifth on/off.
Each cell is the median and then the time that 99 % stay below.

| Thrusters | All `min_thrust`, symmetric | All `min_thrust`, scattered | Mixture, symmetric | Mixture, scattered |
|---|---|---|---|---|
| 8 | 87, 270 | 248, 681 | 548, 1432 | 678, 2145 |
| 16 | 285, 991 | 373, 1210 | 368, 1940 | 198, 2416 |
| 32 | 452, 2089 | 387, 1969 | 252, 2993 | 228, 3061 |
| 64 | 510, 3882 | 333, 3680 | 358, 1132 | 367, 495 |
| 128 | 672, 6966 | 188, 6655 | 617, 898 | 566, 791 |

A single tick can take much longer. In 8,376 calls for random ships of all kinds, with requests
that jump about, the worst took 8 ms up to 32 thrusters, 14 to 21 ms up to 64 and 20 to 38 ms at
128, in two runs. Give `min_thrust` only to the engines that really have one.

`Attitude::automatic` asks many questions about what the ship can do, every tick. If a scene has
several ships with more than a hundred thrusters each, group small neighbouring jets into one, or
spread the ships over threads. `jetselect_benchmark` prints these numbers for your machine.
