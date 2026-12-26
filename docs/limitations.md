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
7. **It carries out one order at a time** and does not plan flights. Fly long journeys as a few orders:
   heading and speed, slow down, stop at a point.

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
within 4 mm, and pushes of 0.1 mm/s² worked in full at 7.5 km/s. Forces that your game adds, such as
its own gravity, are read from the body, and the origin of the actor may be anywhere on the hull. Real
Unreal is still to confirm all that.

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
- **If something else moves the ship** at every step and not by adding a force, such as a joint, or
  code that sets its velocity, the plugin starts afresh each time from what Unreal stored, rounding
  included.
- **A big hull that turns in place moves on the screen in jumps.** Unreal only moves the component
  once the body has turned by about 0.01 degrees. That is 10 m at the bow of a 100 km hull, and all that
  is attached to it jumps along: cameras, lights, docked ships. The body itself turns smoothly. Read it
  with `GetBodyInstance()->GetUnrealWorldTransform()` if you have to place something exactly. This
  comes from reading the engine's source.
- **A station that game code moves while gravity pulls at everything:** with several physics steps to a
  frame, the plugin can be wrong about the station's speed by up to half a frame's worth of falling.
- Keep the scene slow all the same, for everything else in it.

## Which ships fly badly

- **Main engine with a minimum thrust:** ships that flip to brake may overshoot. Of 60 trips of
  100 m to 3 km, 1 or 2 went 5 to 13 m too far, depending on the minimum.
  At a velocity order it leaves up to what one tick at its minimum does, unless jets can push fore and
  aft. The ship then takes up its heading all the same, but only says `arrived` if that is within the
  tolerance.
- **A port on the bow, a main engine with a minimum thrust, and no jets that push fore and aft:** the
  bow may swing past the place for the port. The engine cannot take off the last of the speed, so the
  ship sometimes turns once more to put that right, and its bow swings round with it. In 30 stops
  of ships of 20 m to 30 km with a minimum of 30 %, it swung about 0.8 hull lengths past in 2, while
  the centre of mass never passed its place. Without a minimum none did. The best cure is four small
  throttled jets fore and aft. With 1 % of the engine's thrust each, none of 12 swung past.
  Otherwise stop more than a hull length to the side, in the docking attitude, and order the last
  stretch sideways with that attitude as a fixed goal. That worked in 22 of 22 tries.
- **Thrusters with a minimum thrust and `Priority::Balanced`:** picking which ones to run is a good
  guess. For 1 of 400 random requests to the tug it picked none, although some could have helped.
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

- **If a `go_to` comes too late to stop in time, the report does not say so.** The ship flies past, comes
  back, and reports `Ok` all along. The tug, at 100 m/s and told to stop 300 m ahead, went 873 m past.
  With its nose held, and so only small jets to brake with, it went 48 km past a point 20 km ahead.
  Ask `estimate_stop` (`GetStoppingDistance` in the plugin) first.
- **`estimate_stop` is an estimate. Order the stop from 1.1 times that distance or more.** Balanced ships
  that do not spin stop from the estimate itself, though a few go up to 2 % past. With the nose held they
  fly past from 0.78 of it. With `Attitude::automatic` they can often do with less, down to 0.6, because
  their jets brake as well while the ship turns. We tried the tug and hulls of 300 m to 100 km, in random
  directions, from 1.1 to 1.5 times the estimate, some with thruster directions rounded to single
  precision. With automatic, 9 of 1800 stops went more than 1 % of the distance past, all but one of them
  by ships that were spinning when ordered to stop. The worst was 17 %. Closer than 1.1 times, many take
  two to eight times as long as needed, because they have to put the rest right with small jets. One tug
  that could have stopped within half a second even took 25 s, ordered at 1.3 times. This is
  most common for a small, slow ship that points nearly the right way already. **A small ship that is
  told to stop in the middle of a turn** can be that slow from a little farther too. Of 30 such stops with
  the tug at 100 m/s, 8 took over 1.4 times as long as needed when ordered at 1.1 times the estimate, up
  to 3.6 times, 1 when ordered at 1.3 times, and none at 1.7 or 2.5 times. A 30 km hull at 20 m/s was
  over 1.4 times in 6 of 30 at 1.1 times the estimate and in 5 at 1.3, and at worst 1.7 times. All of
  them stopped at the point. For a quick stop from a turn, order it from 1.7 times. Outside those:
  - **Ships that spin fast when ordered to stop with their nose held.** The torque to stop the spin can
    take all the jets, and then nothing is left to brake with. Of 600 with random spins, 12 went more
    than 1 % past, two of them by about 70 % of the distance: a 5 km hull by 74 m, and a 60 km hull by 48
    km. Stop the spin first.
  - **An engine that does not push through the centre of mass**, so that the jets have to hold the ship
    straight. With 1 cm between them the tug does as well as when balanced. A 30 km hull with 300 m
    between them, which takes 29 % of its jets' torque, stopped in time from 3, 10 and 20 m/s, nose first.
    We have not tried this for other starts since the last change to the estimate, so keep to 1.1 times.
  - **Lopsided ships.** Of 240 random ones, up to a thousand times weaker one way than another and half
    of them spinning, 9 needed more room than estimated, 5 of these over 10 % more, and at worst 1.5 times
    as much. 131 would have stopped from 0.8 of the estimate.
  - **Swivelling pods beside a main engine, with `Attitude::automatic`:** the ship can need several times the
    distance. `go_to` may change its mind halfway and turn the engine round after all, too late. With
    its nose held such a ship stops as estimated.
  - **A ship that is turning while its order is `hold` or `free`** needs less: down to 0.7 and 0.4 times the
    estimate for the tug, since it brakes at an angle that is hard to foresee.
  - It assumes 60 ticks a second, thrusters that start from rest, and that nothing else pushes the
    ship or the point.
- `time_to_go` is an estimate. For a ship that cruises straight at its point it was within 3 %. With
  `Attitude::automatic` it leaves out sideways motion: with 46 degrees to go round it was 10 % short.
  A ship that is about to fly past can be 30 % out.
- **A point off to the side and only just far enough ahead** may take a second approach. The ship first
  turns aside, and then has to brake before it is quite on course. In a test the tug went past by
  0.5 % of its braking distance, and then came back.
- **A little sideways drift can make a stop with the nose held up to three times as long.** The ship
  changes speed along a straight line, and weak side jets then set the pace. If strong engines could
  brake more than three times as hard, it lets them and takes out the drift by itself. `estimate_stop`
  counts the straight line. The tug with two strong engines on its nose stops from 100 m/s
  within 500 m, but needs 1360 m if it drifts sideways at 2 m/s, and 500 m again at 5 m/s.
- **A 30 km hull that is told to turn by 150 degrees or more and to speed up at the same time** takes about
  15 % longer than it could with `Priority::TorqueFirst`: its jets push early, some of it sideways,
  and that has to be undone.
- With `Attitude::automatic` (`bTurnToBurn` in the plugin), the heading you prefer is only taken up when
  the main engine is no longer needed. That can be never if the target keeps speeding up.
- **For the same reason a ship can reach the dock facing the wrong way, and swing its whole hull round
  beside the station.** In a test, ships of 400 m and 2 km still had to turn by 180 degrees
  there. Fly to a point more than a hull length out first. When the ship is there and has the docking
  attitude, order the last stretch with that attitude as a fixed goal, without automatic. In
  the same test nothing was left to turn near the station, and the trip took 40 % longer.
  Without jets that push fore and aft, make that last stretch sideways. Along its hull such a ship
  cannot brake without turning, so with a fixed attitude it never arrives.
- **`go_to` and `hold_station` keep the centre of mass in place, and cargo moves that.** A 100 m
  ship that loaded half its own mass aft slid along by 12 m, a 30 km one by 3.5 km. Give `go_to` a
  `control_point` fixed to the hull, such as its port, and the hull stays put. In the plugin use
  `GoToComponent` with `MyControlPoint`. `GoTo` and `HoldStation` have no such setting. With
  `Attitude::automatic` the point is in its place only once the ship has turned back, so `arrived`
  comes that much later. In 45 trips of a 30 km hull with the point on its bow, none flew past, and
  they took 4 % longer than without, turning back included.
- **Do not make a long trip straight to a port on a spinning station.** From the first moment the ship
  copies the port's circling. For 50 km to a port that circled at 5 m/s, a 100 m ship spent 224 m/s
  instead of 133. Go to a point near the station first, and order the port for the last stretch.
- **Keep ticks short next to the trip.** The last of the speed goes over some ten ticks or more. A 10 km hull
  that takes 50 minutes for 20 km takes 65 with ticks of 10 s and 163 with ticks of 60 s. Changing to
  60 s ticks in the middle of braking made it overshoot by 5 m. To run time faster, take more steps.
- **Wide tolerances do not save time.** The ship then closes in more gently. On a 10 km hull that needs
  2.7 hours for a trip, a `position_tolerance` of 1000 m instead of 0.1 m made it 13 % longer, and 31 % with a
  `velocity_tolerance` of 0.1 m/s as well. Widen them only as far as the ship needs to arrive at all.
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
