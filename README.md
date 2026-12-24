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

## Use it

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
