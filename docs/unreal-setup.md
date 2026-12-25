# Adding jetselect to your Unreal project

This assumes you already have ships that fly in some way, and want jetselect to fly one. The
full list of functions is in [unreal-api.md](unreal-api.md).

## Read this first: what has been tested

**The plugin has never been run inside Unreal.** Nobody has opened the editor with it yet; you
would be the first. What has been done, without an editor:

- The code was generated and compiled against the real Unreal Engine 5.9 source, using
  Unreal's own header and build tools and its own compiler flags. This was done with Clang for
  Linux, for the editor and for a Shipping game. All modules compiled without warnings.
- It was never linked into a working engine. The parts that include Unreal's headers were never
  compiled with Visual Studio or on a Mac.
- Unit conversion, reading and pushing a body, and turning orders into goals have automatic
  tests that run without Unreal, against a stand-in for a Chaos body. In them a ship turns, travels
  and keeps station with a spinning target. They run with GCC and with Visual Studio's compiler.
- Timing against the real physics thread, networking, the editor drawing and Blueprint use
  have only been checked by reading the engine's source.

It is written to compile on 5.4 and later, but only 5.9 was checked. The plugin asks for C++20 by
itself. Your own code may use an older standard, unless it includes the headers of `JetselectCore`. If it fails to compile, or
does something odd, the exact message is the most useful thing you can send back.

The [known limitations](limitations.md) are worth reading before you start, above all for ships of
many kilometres.

## Install

You need a project that can compile C++, and Python 3.8 or newer for the packaging script.

1. Close the editor.
2. From this repository, run

   ```sh
   python3 tools/package_unreal.py <YourProject>/Plugins
   ```

   This writes `<YourProject>/Plugins/Jetselect`, a complete plugin with the library inside.
   Without Python, download `Jetselect-Unreal-plugin` from the latest run under the repository's
   Actions tab and unpack it into `<YourProject>/Plugins`.
   Do not copy `unreal/Jetselect` by hand: the library would be missing.
3. If your project is Blueprint only, add any C++ class once (Tools, New C++ Class), so that
   it gets a build setup.
4. Regenerate project files and build the editor target as usual. The plugin turns itself on.
   If it does not appear, look for "Jetselect" under Edit, Plugins.
5. Only if you will use it from C++: add `"JetselectRuntime"` to your module's dependencies in
   its `.Build.cs`. Add `"JetselectCore"` as well to use the library's own types.

To update, run step 2 again and rebuild. It replaces the plugin's source, so do not make
changes there. Ships of more than 128 thrusters need `--max-thrusters 200`, say, at the end of
that command. Later runs keep the number.

## Prepare one ship

Start with a copy of a ship, on its own in an empty level.

1. **The body.** The ship's root should be a mesh with **Simulate Physics** on and collision
   enabled. Check its mass: Unreal guesses mass from volume, which is rarely what you want.
   Set **Mass (kg)** yourself.
2. **Stop your current flight code for this ship.** Anything that sets its velocity or
   location, or adds forces to it, will fight the thrusters. That includes a movement
   component.
3. **Thrusters.** Add a **Jetselect Thruster** component for each one, attached to the root.
   Put it at the nozzle. Turn it so that its red X axis points the way it **pushes the ship**,
   opposite to the flame. Set **Max Thrust** in newtons.

   As a first guess for a small ship of mass `m` kg: attitude jets of about `m` newtons, and a
   main engine of about `10 x m` newtons, which is roughly 1 g.
4. **The computer.** Add a **Jetselect Flight Computer** component to the same actor.
   If the ship has one big engine, turn on **Turn To Burn** (`bTurnToBurn`). It then turns round to
   brake with that engine. Without it, only the small jets can.
5. **Look at it.** Select the flight computer in the viewport. You should see an arrow for each
   thruster, a star at the centre of mass, and a table of what the ship can do. "6 of 6 axes
   controllable" means it can push and turn every way. Yellow lines say what it cannot do.

A ship needs thrusters on opposite sides, facing opposite ways, to turn without drifting. The
simplest complete set is 12: two along each direction of each axis, set apart from each other.

## First flight

Work up in this order, in the ship's Blueprint. Each step checks something the next relies on.

1. **Begin Play: `HoldAttitude`.** Press play. Nothing should move. Now look at the Output Log
   and search for `LogJetselect`. About a second in, it lists anything wrong with the setup.
   Fix all of it before going on.
2. **Point.** Call `PointAxisAlong` with body axis (1, 0, 0) and direction (0, 1, 0). The nose
   should turn to world Y and stop there, without swinging past more than a little.
3. **Move.** Call `SetTargetVelocity` with (0, 0, 200). The ship should rise at 2 m/s while
   still pointing along Y. This is the moment to turn on **Draw Forces**.
4. **Go somewhere.** Call `GoTo` with a place some 50 m away. It should speed up, brake and
   stop. Bind `OnArrived` to print a message. Then do it from a cruise: `SetTargetVelocity`, and a
   little later `GoTo` with a place well ahead and `MaxSpeed` at that speed. It should coast on, then
   stop there.
5. **Follow something.** Call `GoToComponent` with a component on another actor. Then make that
   actor move.
6. **Fly by hand.** Every tick, call `SetPilotInput` with your stick values. Send zeros when
   the stick is released, because the last input stays in force.

From C++ the same looks like this:

```cpp
#include "JetselectFlightComputerComponent.h"

auto* Computer = Ship->FindComponentByClass<UJetselectFlightComputerComponent>();
Computer->bTurnToBurn = true; // for a ship with one big engine
Computer->PointAxisAlong(FVector::UpVector, FVector::ForwardVector);
Computer->SetTargetVelocity(FVector(0, 750, 0)); // cm/s
```

## Effects

Each thruster has a `Throttle` from 0 to 1. Every tick, feed it to your exhaust effect.

For a nozzle that swivels, attach its mesh to the thruster component, and set the mesh's
**relative** rotation to `GimbalRotation`. Do not turn the thruster component itself.

## Physics settings worth knowing

- **Async physics** (Project Settings, Physics, Tick Physics Async) is supported either way.
  With it on, the flight computer runs at the fixed physics rate, which gives the most even
  results. A rate of 60 Hz or more is sensible for small, quick ships. **Do not turn on Substepping
  together with it**, and keep **Async Fixed Time Step Size** no longer than **Max Physics Delta Time**.
  Otherwise Unreal moves everything by only part of each step, with its default settings by half, and
  ships fly that much too slowly. `CheckSetup` says so. This comes from reading the engine's source.
- **Fast-forward and low frame rates.** Unreal gives physics at most **Max Physics Delta Time** per
  frame, 1/30 s by default. The rest of the frame's game time is dropped, so with time
  dilation ships fly slower than the game clock says. Raise it in Project Settings, Physics (1 s at most),
  for example to 0.35 s for 20 times at 60 frames a second. Large ships can take steps that long.
  Small, quick ones cannot, so turn on **Substepping** for them, without async physics. The limit is then
  **Max Substep Delta Time** x **Max Substeps** (16 at most) instead. This comes from reading the engine's source.
- **Your own gravity.** The plugin turns off Unreal's gravity on the ship. If your sim applies
  its own, keep doing that, with `AddForce` before the physics step. If the thrusters should counter it,
  put the same acceleration in `ExternalAcceleration` (cm/s², every tick if it changes). If
  everything nearby falls together, as in orbit, leave that at zero and set `ReferenceFrame` to the
  station or lead ship. The plugin reads the forces on the body by itself, and takes them to
  pull at the station as well.
- **Large worlds.** Unreal destroys actors that fall below the world's **Kill Z**, and may do so
  outside its bounds. In a space level, turn off **Enable World Bounds Checks** in World
  Settings.

## When something is wrong

| What you see | Likely cause |
|---|---|
| Nothing happens at all | Look for `LogJetselect` in the log. Usually the root does not simulate physics, or Max Thrust is 0. |
| `GetReport` says Invalid Input | Call `CheckSetup` and print the result. One bad thruster, or an order that makes no sense, stops the whole ship. |
| The ship spins up instead of steadying | A thruster faces the wrong way. Its X axis is the push, not the flame. Check the arrows, or set `bForwardIsExhaust`. |
| It turns very slowly, or the status stays at Saturated | The thrusters are too weak for the mass. Check the mass on the body and the table in the viewport. |
| It drifts sideways while turning | The thrusters cannot make a pure turn. The yellow lines say which way. |
| It creeps to a halt when it should drift | Something still damps it, or another component sets its velocity. |
| It shakes near its goal | Another system is also pushing it, or `MinThrust` is high for the mass. On/off thrusters always pulse a little. |
| It moves in jumps at high speed, or a big ship does not respond or never arrives | With `bApplyForces` off, rounding in Unreal's physics, see [Large ships in Unreal](limitations.md#large-ships-in-unreal). Otherwise, something else is pushing it. |
| It lags behind the game clock when time runs fast | **Max Physics Delta Time**, see above. |
| `unresolved external` or `DLLIMPORT` errors when building | The core was not packaged, or your module lacks `JetselectCore` in its `.Build.cs`. |

## What to report back

The most useful things to send, in this order:

1. Your engine version, and the first compiler error if there is one.
2. The `LogJetselect` lines from the log.
3. What `GetReport` and `GetLayoutReport` say while the problem is visible.
4. The ship's mass and the list of its thrusters, with positions, directions and thrusts.
   With those, most problems can be replayed outside Unreal.
