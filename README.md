# jetselect

Tell a spaceship where to point and how to move; get back the force each thruster must
produce. Real thruster positions, hard thrust caps, no cheating.

```cpp
namespace js = jetselect;

js::Command command{
    // Nose along x. But it may turn to use its main engine first.
    .attitude    = js::Attitude::automatic({.preferred =
                       js::Attitude::point({.body_axis = {0, 0, 1}, .toward = {1, 0, 0}})}),
    .translation = js::Translation::velocity({.velocity = {0, 7.5, 0}}),
};
js::StepResult result = js::step(ship, state, command, memory, dt);
memory = result.memory;
// result.thrusters[i].force: apply it at ship.thrusters[i].position
```

A standalone C++20 library with no runtime dependencies, and an Unreal Engine plugin around it. It
produces forces only: models, effects and animation are yours.

## Status

Version 1 candidate. Everything declared in the headers is implemented. The tests
fly over 400 random trips and a set of planned ones in a simple simulator: turning, travelling,
docking with a spinning station and following routes, with fixed, swivelling and on/off thrusters,
on ships of up to 100 km. They run on GCC, Clang, AppleClang and MSVC.

It has not flown in a real game yet. The Unreal plugin compiles against the source of Unreal Engine
5.9, but nobody has run it in the editor so far.

**Read the [known limitations](docs/limitations.md) before you build on it**, above all if your ships
are very large or you use Unreal.

## How to fly with it

The library is the helmsman, and your simulation is the captain. It carries out **one order at a
time**: from how the ship moves now to how you want it to move, with the thrusters it has. It is not a
flight planner.

| Your simulation decides | The library decides |
|---|---|
| Which order comes next, and when | How hard each thruster pushes, never above its cap |
| Where to go, at what speed, and around what | When to turn, and when to start braking |
| Gravity, orbits, obstacles, other traffic | How to keep the ship steady while it does so |

Call `step` at every physics tick with the present order. Give a new order whenever you like, also in the
middle of the last one. The ship carries on from whatever motion it has. A heading and a speed can be
ordered together: it does not fire the main engine before that helps.

| You want | In C++ | In Unreal |
|---|---|---|
| This heading, this speed | `Attitude::point` + `Translation::velocity` | `PointAxisAlong` + `SetTargetVelocity` |
| Slow down | `Translation::velocity`, with less | `SetTargetVelocity` |
| Stop as soon as you can | `Translation::velocity`, with zero | `SetTargetVelocity` |
| Stop at that point | `Translation::go_to` | `GoTo`, or `GoToComponent` if it moves |
| Bring this hatch to that port | `Translation::go_to` with a `control_point` | `GoToComponent` |
| To know how far a stop would take | `estimate_stop` | `GetStoppingDistance` |

```cpp
// Cruise at 100 m/s along `course`. The ship may turn round if that makes it quicker.
const auto heading = js::Attitude::automatic(
    {.preferred = js::Attitude::point({.body_axis = {0, 0, 1}, .toward = course})});
js::Command order{heading, js::Translation::velocity({.velocity = course * 100})};

// Later: stop at a point ahead. It coasts on, and starts to brake when the time has come.
order.translation = js::Translation::go_to({.target = {.position = stop_here}, .max_speed = 100});

// Done when result.report.translation.arrived is true.
```

"If I order a stop now, how far will I travel?" Ask at any time, for example to warn the player or to
show where braking has to begin:

```cpp
const js::StoppingEstimate stop = js::estimate_stop(ship, state, heading);
if (js::length(stop_here - state.position) < 1.1 * stop.distance) { /* order it now */ }
```

[examples/08_stop_in_time.cpp](examples/08_stop_in_time.cpp) flies exactly that.

What to expect:

- **Let ships with one big engine turn to use it**: `Attitude::automatic`, or `bTurnToBurn` in
  Unreal, where it is off by default. It keeps the heading you prefer whenever the engine is not
  needed. With the nose held on the course, only the small jets can brake or push sideways. The 12 t
  tug of the examples, flying at 100 m/s, turns back included:

  | Order | `automatic` | Nose held |
  |---|---|---|
  | A new heading, 60 degrees off, at the same speed | 24 s | 1169 s |
  | Slow down to 25 m/s | 28 s | 1010 s |
  | Stop from there | 27 s | 341 s |

- **You say where to stop, and the ship works out when to start.** Give `go_to` while the ship is still
  cruising. It coasts on with its nose where you want it, turns round in time and stops at the point.
  The tug at 100 m/s with 20 km to go begins to turn after 183 s and has stopped after 203 s.
- **Set `max_speed` to your cruising speed** when you order a stop at a point. Without it the ship speeds
  up first, to get there sooner.
- **Order the stop in good time.** If it is too late, the ship flies past the point and comes back, and
  the report says `Ok` all along. `estimate_stop` tells you beforehand: at 100 m/s the tug needs 1.4 km if
  it may turn round, and 77 km with its nose held. Told to stop within 20 km all the same, it went 48 km
  past. Order the stop from 1.1 times the estimate or more: nearer than that a ship may go a few metres
  past or take twice as long to settle, and [some ships need more
  still](docs/limitations.md#what-to-expect-in-flight). Do not use the ship's present position as the
  point: to stop as soon as possible, ask for zero velocity.
- **Big ships are slow, and that is the idea.** A stone hull of 30 km with modest engines takes 2 hours to
  stop from 5 m/s. It takes 3 to turn round, so turning does not always pay. Engines that point
  forward help.
- **`Ok` in the report means that the thrusters deliver what was asked of them**, not that the order
  will be done soon. Look at `arrived`, and at `time_to_go` for an estimate.
- **Give a `control_point` when cargo may change.** Without one, `go_to` keeps the centre of mass in
  place, and that moves as you load. A ship that turns to brake then has `arrived` only once it has
  turned back, as that is what brings the point to its place.

## Install it

- **In Unreal:** `python3 tools/package_unreal.py <YourProject>/Plugins`, then follow
  [docs/unreal-setup.md](docs/unreal-setup.md). Every run of the CI also has the packaged plugin
  attached as an artifact.
- **In a CMake project:** `add_subdirectory` this repository and link `jetselect::jetselect`.
- **Anywhere else:** compile `core/src/*.cpp` with `core/include` on the include path. Any C++20
  compiler will do.

## Build and test

```sh
cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build --parallel
ctest --test-dir build --parallel 4
```

The tests download Catch2. Use `-DJETSELECT_BUILD_TESTS=OFF` to build without it.
`-DJETSELECT_BUILD_BENCHMARKS=ON` adds `jetselect_benchmark`, which prints timings.

## Where to look

- [docs/limitations.md](docs/limitations.md): what it does not do, and what may surprise you
- [docs/api.md](docs/api.md): the API, its conventions, guarantees, limits and costs
- [examples/](examples): eight short programs that fly, one per use
- [docs/unreal-setup.md](docs/unreal-setup.md): install the plugin and fly a first ship
- [docs/unreal-api.md](docs/unreal-api.md): components, functions and settings of the plugin
- [tests/test_missions.cpp](tests/test_missions.cpp): whole flights, from docking to a 100 km ship
- [reports/](reports): the research behind the design
