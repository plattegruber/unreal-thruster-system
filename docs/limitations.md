# Known limitations

Read this before you build on jetselect. It lists what the library does not do, where it gives
less than you might expect, and what to do about it. Measured numbers come from a simulator, not
from a game. When something here is fixed or a new limit turns up, change this page in the same
commit.

## The short version

1. **The Unreal plugin has never run inside Unreal.** It compiles against the 5.9 source. Expect to
   find something on the first build.
2. **Nothing avoids obstacles.** Ships fly towards the target as if space were empty.
3. **A long ship may make its last turn right beside the station**, if it is allowed to turn by
   itself. Bring it in by way of a point further out. See [What to expect in
   flight](#what-to-expect-in-flight).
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

Unreal's physics engine works in 64-bit numbers during a step, but stores speed, turn rate and
rotation as 32-bit ones in between. That rounds off more than a large ship changes in one step. The
plugin therefore remembers the exact motion of its ship and hands back at each step what the last
one lost. In a copy of the engine's integration step, stone hulls of 30 to 100 km then docked to
within 4 mm, and pushes of 0.1 mm/s² worked in full at 7.5 km/s. Real Unreal is still
to confirm that.

What remains:

- **Only ships flown by the flight computer get this.** With `bApplyForces` off you push the
  body yourself, and Unreal rounds or drops a push that is small next to the ship's speed through the
  scene. Nothing warns you. At 60 steps a second, for a push along the direction of travel:

  | Ship's acceleration | Pushes can be off by 10 % from | Pushes do nothing from |
  |---|---|---|
  | 0.05 m/s² | 2.6 km/s | 21 km/s |
  | 0.01 m/s² | 2.6 km/s | 5.3 km/s |
  | 0.001 m/s² | 41 m/s | 330 m/s |
  | 0.0001 m/s² | 10 m/s | 41 m/s |

  At 120 steps a second the speeds are half of these, and at 30 they are double.
- **A body that turns slower than about 0.0002 degrees a second may stand still** in Unreal while
  it reports that rate, if no flight computer flies it. The plugin notices when such a body is
  a target or the `ReferenceFrame`. Your own code that reads the rate does not.
- **If something else pushes the ship** at every step, such as a joint, the plugin starts afresh each
  time from what Unreal stored, rounding included. Your own gravity does not do that if you tell
  the plugin about it in `ExternalAcceleration`.
- Keep the scene slow all the same, for everything else in it.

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

- **If a `go_to` comes too late to stop in time, nothing warns you.** The ship flies past, comes back, and
  reports `Ok` all along. The tug, at 100 m/s and told to stop 300 m ahead, went 834 m past.
- `time_to_go` is an estimate. With `Attitude::automatic` it leaves out sideways motion.
- With `Attitude::automatic` (`bTurnToBurn` in the plugin), the heading you prefer is only taken up when
  the main engine is no longer needed. That can be never if the target keeps speeding up.
- **For the same reason a ship can reach the dock facing the wrong way, and swing its whole hull round
  beside the station.** In a test, ships of 400 m and 2 km still had to turn by 180 degrees
  there. Fly to a point more than a hull length out first. When the ship is there and has the docking
  attitude, order the last stretch with that attitude as a fixed goal, without automatic. In
  the same test nothing was left to turn near the station, and the trip took 40 % longer.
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
  a second. See [Physics settings](unreal-setup.md#physics-settings-worth-knowing).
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

- **A new heading and a new speed ordered together** can take many times too long with the default
  `Priority::TorqueFirst`. The main engine fires before the ship has turned, and small jets then have to
  take the sideways speed off again. The example tug took 182 s instead of 11 s. Until this is
  fixed, order the speed once `attitude.arrived` is true.
- **`Priority::Balanced` with a `min_thrust`** can deliver nothing at all, when thruster directions come
  from 32-bit rotations as in Unreal. The ship then neither turns nor moves.
- **Ships in Unreal whose actor origin is far from their centre of mass** drift while they turn:
  about 22 m in 10 minutes for a hull of 100 km with its origin at one end. Keep the origin at the
  centre of mass.
- **Outside forces that the plugin does not know of**, such as your own gravity, switch off the
  repair of Unreal's rounding described above. A very large ship may then never arrive.
- **A very large ship told to stop at a point a long way ahead** may brake early on its small jets where
  turning round would be quicker. In a test it took 19 hours instead of 14.
- **A wide `position_tolerance`** makes `go_to` arrive later, not sooner.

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
