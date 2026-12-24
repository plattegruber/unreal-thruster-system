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

A standalone C++20 library with no runtime dependencies, meant to be wrapped as an Unreal
Engine plugin later. It produces forces only: models, effects and animation are yours.

## Status

Everything declared in the headers is implemented and tested in a simulated ship, turning and
flying to fixed, moving and spinning targets. Two things are simplified in the allocator for
now: gimbals are held at their nominal direction, and on/off thrusters are throttled.
[What to expect](docs/api.md#what-to-expect-from-the-controller) lists the limits.

## Build

```sh
cmake -B build && cmake --build build --parallel && ctest --test-dir build
```

The tests download Catch2. Use `-DJETSELECT_BUILD_TESTS=OFF` to build without it.
`-DJETSELECT_BUILD_BENCHMARKS=ON` adds `jetselect_benchmark`, which prints timings.

## Where to look

- [docs/api.md](docs/api.md): the API, its conventions and its guarantees
- [examples/](examples): six short programs, one per use
- [docs/unreal-api.md](docs/unreal-api.md): draft of the Unreal plugin's surface
- [reports/](reports): the research behind the design
