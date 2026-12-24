# jetselect

Tell a spaceship where to point and how to move; get back the force each thruster must
produce. Real thruster positions, hard thrust caps, no cheating.

```cpp
namespace js = jetselect;

js::Command command{
    .attitude    = js::Attitude::point({.body_axis = {0, 0, 1}, .toward = {1, 0, 0}}),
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
middle of the last one. The ship carries on from whatever motion it has.

| You want | In C++ | In Unreal |
|---|---|---|
| This heading, this speed | `Attitude::point` + `Translation::velocity` | `PointAxisAlong` + `SetTargetVelocity` |
| Slow down | `Translation::velocity`, with less | `SetTargetVelocity` |
| Stop as soon as you can | `Translation::velocity`, with zero | `SetTargetVelocity` |
| Stop at that point | `Translation::go_to` | `GoTo` |
| Bring this hatch to that port | `Translation::go_to` with a `control_point` | `GoToComponent` |

```cpp
// Cruise at 100 m/s along `course`. The ship may turn round if that makes it quicker.
const auto heading = js::Attitude::automatic(
    {.preferred = js::Attitude::point({.body_axis = {0, 0, 1}, .toward = course})});
js::Command order{heading, js::Translation::velocity({.velocity = course * 100})};

// Later: stop at a point ahead. It coasts on, and starts to brake when the time has come.
order.translation = js::Translation::go_to({.target = {.position = stop_here}, .max_speed = 100});

// Done when result.report.translation.arrived is true.
```

What to expect:

- **Let ships with one big engine turn round to brake**: `Attitude::automatic`, or `bTurnToBurn` in
  Unreal, where it is off by default. With the nose held forward only the small jets can brake. The
  example tug then takes 341 s to stop from 25 m/s, instead of 32 s.
- **Set `max_speed` to your cruising speed** when you order a stop at a point. Without it the ship speeds
  up first, to get there sooner.
- **Order the stop in good time.** If it is too late, the ship flies past the point and comes back, and
  the report does not warn you. In particular, do not use the ship's present position as the
  point: to stop as soon as possible, ask for zero velocity.
- **Big ships are slow, and that is the idea.** A stone hull of 30 km with modest engines takes 2 hours to
  stop from 5 m/s. It takes 3 to turn round, so turning does not always pay. Engines that point
  forward help.
- **`Ok` in the report means that the thrusters deliver what was asked of them**, not that the order
  will be done soon. Look at `arrived`, and at `time_to_go` for an estimate.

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
- [examples/](examples): seven short programs that fly, one per use
- [docs/unreal-setup.md](docs/unreal-setup.md): install the plugin and fly a first ship
- [docs/unreal-api.md](docs/unreal-api.md): components, functions and settings of the plugin
- [tests/test_missions.cpp](tests/test_missions.cpp): whole flights, from docking to a 100 km ship
- [reports/](reports): the research behind the design
