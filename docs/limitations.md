# Known limitations

Read this before you build on jetselect. It lists what the library does not do, where it gives
less than you might expect, and what to do about it. Measured numbers come from a simulator, not
from a game. When something here is fixed or a new limit turns up, change this page in the same
commit.

## The short version

1. **The Unreal plugin has never run inside Unreal.** It compiles against the 5.9 source. Expect to
   find something on the first build.
2. **Nothing avoids obstacles.** Ships fly towards the target as if space were empty.
3. **Very large or slow ships have precision trouble in Unreal.** Today a ship of 10 km or more
   may stop just short of a dock and never report `arrived`. See [Large ships in
   Unreal](#large-ships-in-unreal).
4. **Keep speeds in the Unreal scene low.** Move the scene along with your group of ships and leave
   the orbital speed to the world simulator.
5. **Engines that cannot throttle down stop badly.** Give a ship some small throttled jets.
6. **The library believes what you tell it.** Wrong mass or old positions mean overshoot.

## What it does not do

| Not included | What that means for you |
|---|---|
| Avoiding obstacles or other ships | Plan a clear path yourself, and give it as waypoints or successive targets. |
| Orbits and long transfers | Guidance assumes straight-line motion, which holds for trips that are short compared with the orbital period. |
| Gravity, drag and other outside pushes | Tell it through `TargetPoint::acceleration`, or `ExternalAcceleration` in the plugin. A steady push it is not told about leaves a small constant offset. Gravity that pulls ship and target alike does not matter. |
| Gravity that differs along the hull | Not modelled. On a hull of tens of kilometres it is a small steady torque the library is not told about. |
| Bending or breaking | A ship is one rigid body. Several bodies joined by physics constraints are not treated as one ship. |
| Reaction wheels and anything else that is not a thruster | Only thrusters are used. |
| Fuel tanks | It reports propellant flow. You take that off the mass, and you decide when the tank is empty. |
| Damage and collisions | Out of scope. You can disable a thruster, and that is all. |

## Large ships in Unreal

Unreal's physics engine stores speed, turn rate and rotation as 32-bit numbers. Very small changes to
them are rounded, or lost altogether. Large ships change slowly, so they suffer first. The library
itself uses 64-bit numbers and does not have this problem outside Unreal.

### Slow pushes at high speed

A push is rounded once it is small next to the ship's speed **through the Unreal scene**. At 60 physics
steps a second:

| Ship's acceleration | Pushes can be off by 10 % from | Pushes do nothing from |
|---|---|---|
| 0.05 m/s² | 2.6 km/s | 21 km/s |
| 0.01 m/s² | 2.6 km/s | 5.3 km/s |
| 0.001 m/s² | 41 m/s | 330 m/s |
| 0.0001 m/s² | 10 m/s | 41 m/s |

These are for one push along the direction of travel. The error comes in steps, so it does not grow
evenly. At 120 steps a second the speeds are half of these, and at 30 they are double.

**Nothing warns you today:** the report says `Ok` while the ship does not move. Keep the scene
slow. `ReferenceFrame` makes orders convenient in a moving frame but does not bring the lost
digits back.

### Slow turns

Below a turn rate of about 3.5 millionths of a radian a second at 60 steps a second (7 at 120, 1.8
at 30), Unreal does not turn the body at all, although it still reports the rate. This happens
at any speed through the scene. The ship ends slightly off its angle. If you dock a point
far from the centre, that point stays off target and `arrived` never comes:

| Stone hull | Steps a second | Port ends up off by |
|---|---|---|
| 10 km, 0.01 m/s² | 120 | 0.56 m |
| 30 km, 0.01 m/s² | 60 | 0.34 m |
| 50 km, 0.005 m/s² | 60 | 4.3 m |
| 100 km, 0.01 m/s² | 60 | 2.1 m |

Until this is fixed, for such ships:

- Do not wait for `arrived` alone. Finish docking yourself once the port is close enough.
- Use wider tolerances for position **and** velocity, because the phantom turn rate also
  shows up as speed at the port.
- Run physics at 30 steps a second rather than 120. That makes the error smaller but does not remove it.

## Which ships fly badly

- **Main engine with a minimum thrust:** ships that flip to brake may overshoot. Of 60 trips of
  100 m to 3 km, 1 or 2 went 5 to 13 m too far, depending on the minimum.
- **On/off main engine:** too coarse to stop with. About a quarter of our test flights failed, and
  some never arrived. Throttle it, or leave the last stretch to small jets.
- **On/off jets:** they pulse for ever, and the ship drifts a little inside its tolerance. The
  tolerance has to be wider than what one tick of thrust does.
- **No jets that push fore and aft:** a ship that must turn round to brake may overshoot when its jets
  are weak next to the engine. The worst of 200 trips went 624 m too far on a trip of 1085 m,
  then came back.
- **Only one swivelling engine:** it circles the target within about 200 m and keeps burning. A few
  small fixed jets cure it.
- **Very lopsided ships**, hundreds of times weaker one way than another, may need a second approach.
- **Slow nozzles** make the whole ship cautious, because it waits for them to swing round.

`analyze(ship)` or `GetLayoutReport` shows at design time what a ship cannot do. It ignores
minimum thrust, on/off pulsing and swivelling, so it can be too kind to ships that use those.

## What it needs from you

- **The true mass, centre of mass and inertia**, kept up to date as cargo and fuel change. From about
  25 % more mass than stated, ships may overshoot. The plugin reads these from the body, so set
  the mass there. Unreal's guess from the volume is rarely right.
- **Positions of the same instant.** If the target is one tick older than the ship, the ship settles
  that far to one side.
- **Tolerances the ship can reach.** `arrived` never comes if they are finer than its thrusters.
- **The `Memory` from the last step.** Without it, slow throttles, nozzles and on/off jets go wrong.
- **To be the only thing that moves the ship.** Anything else that sets its velocity will fight it.

## What to expect in flight

- `time_to_go` is an estimate. With `Attitude::automatic` it leaves out sideways motion.
- With `Attitude::automatic`, the heading you prefer is only taken up when the main engine is no longer
  needed. That can be never if the target keeps speeding up.
- Passing through a waypoint puts the place first and the speed second. It is often no faster than
  stopping there.
- Swivelling thrusters miss about 1 in 500 requests they could have met. The report shows it.
- The same program repeats a flight bit for bit. A different compiler or processor does not, so do
  not rely on that for lockstep networking.

## More about Unreal

- **Untested:** running in the editor, linking, compiling the Unreal parts with Visual Studio or
  on a Mac, engine versions other than 5.9, networking, and ships of many kilometres as real bodies.
- **Fast-forward does not work by itself.** By default Unreal gives physics at most 1/30 s per
  frame, so at high time dilation ships fall behind the game clock. The same happens below 30 frames
  a second. Raise **Max Physics Delta Time** (1 s at most). This comes from reading the
  engine's source.
- **Waypoint routes** are only in the C++ library, not in the plugin.
- **Networking:** give orders on the server. Physics prediction with resimulation is not supported.
- **One flight computer per body.** Two would fight.

## Speed and memory

- 128 thrusters per ship by default. It can be raised, at a cost.
- About 0.1 to 0.3 ms per ship and step with 25 plain thrusters. With over a hundred, minimum
  thrust or many swivelling ones, it takes several milliseconds, and 20 to 40 at worst.
- `analyze` takes up to a tenth of a second with 128 thrusters. Do not call it every tick.
- `step` used up to 280 KB of stack at the default capacity when built with Visual Studio. Unreal's
  threads have room on Windows and Linux. Check your own threads and other platforms.

[Costs](api.md#costs) has the full tables.

## Known bugs

Found in review, in this version, and being worked on:

- **Large ships in Unreal** never reporting `arrived`, and lost pushes going unreported, as above.
- **Docking with a station that spins slowly in place** in Unreal can waste a lot of propellant and make
  `arrived` flicker: a port 2 km from the centre cost 17 times as much in one test. It happens when
  the station simulates physics, its centre of mass is at the actor's origin and it turns slower
  than about 0.012 rad/s.
- **A target moved by code** counts as standing still in Unreal when more than half a second of game
  time passes between its moves, for instance when fast-forwarding.
- **The table in the editor** shows zeros for large or slow ships. Use `GetLayoutReport` instead.
- **`Objective::MinimumFuel`** can use several times the least thrust on ships that cannot push or
  turn along some axis.
- **Asking for more than the ship can do**, with raw force and torque orders, can lose most of the
  force when thruster directions come from 32-bit rotations.

## A bug in Visual Studio's compiler

Visual Studio's compiler (tested: 19.44 and 19.52) can build a large struct wrongly when a `? :`
expression is passed straight to a function that takes the struct by value. A `Ship` is such a struct.
The function then gets an empty or garbage ship, and may crash. Clang and GCC are fine.

```cpp
js::Ship loaded(js::Ship ship, double cargo);              // your own function

js::Ship a = loaded(big ? hauler() : tug(), 5000);         // broken

const js::Ship plain = big ? hauler() : tug();             // fine
js::Ship b = loaded(plain, 5000);
```

The library's own functions take ships by reference. `Autopilot`'s constructor takes one by value; a
constructor like it came out right in the same test, but a variable is the safe choice there too.
