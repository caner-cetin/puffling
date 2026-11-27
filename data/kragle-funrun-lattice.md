# kragle-funrun, CPM 8 ms: the search so far

> History. The current kragle state is `data/kragle-funrun.md`. Some claims
> here were later found wrong; see the end of `docs/tools-and-traps.md`.

Map `build/data/kragle-funrun.bsp` (from `kraglecpm.pk3`), CPM, `df_promode 1`,
8 ms, gravity 800, rules key `df19125-cpm-8ms-v1`. No demo was read.

## puffling info

    spawn -9696 -8960 2472, rest -9696.00 -8960.00 2472.12, grounded
    start trigger -9217..-9087 -9281..-8639 2047..2689
    finish trigger -21121..-20863 -7873..-7423 2751..2945

The spawn platform's floor is z 2448 and ends at x -9280 (brushes 303,
304, 305, 354). The start trigger begins at x -9216: the line is 64 units
past the platform over a pit. The next walkway (brush 353) starts at
x -8800. The gap is 480 units; `puffling launch` needs 590 ups at the edge.

The launcher is at (6880/7008/7136, -1696, 3696) over a floor at 3672.
The map's 9999-damage `trigger_hurt` covers x -32025..15361,
y -17985..7937, z -1281..-895.

## The auto ruler

    ./build/engine-cm/puffling ruler build/data/kragle-funrun.bsp \
      --out build/plans/auto-kragle-funrun.txt
    ruler: 2959 cells traced, finish offset 11274

The fixed z 600 probe start is gone (the probe starts at the map's own
ceiling), so the spawn cell is found now. The map's route is not a floor
corridor: the A* stops 11,274 units from the finish, and no auto ruler is
written. `build/data/nav-kragle-funrun.txt` is the line used.

## puffling nav

With the hurt volume modeled, the pit floors are gone:

    5987x3304 columns, 814800 floors (20426286 outside playable air)
    12 teleports parsed (t3, t6, t7, t9; none from a floor)
    leg 0 (to the start): 8184 goal floors (8184 flown)
    leg 1 (to the finish): 1563 goal floors, 814470 of 814800 reach it
    route 4100 floors, 74907 units, 216 ruler points

The start leg is reached in flight. The teleport pads float over the pit,
so no floor touches them and they add no edges.

## puffling lattice

    ./build/engine-cm/puffling lattice build/data/kragle-funrun.bsp \
      --ruler build/data/nav-kragle-funrun.txt --time 300 \
      --bucket 0.5 --headings 31 --heading-range 150 --tick-cap 300 \
      --walk-hop 24 --jump-modes --out /tmp/kragle-300.tas

    prestart: grounded handover at tick 90, speed 632.0, at -9368 -8972
    lattice: start line over a pit, grounded handover at -9217 -8960
    lattice: heuristic ruler arc, 75692 units
    lattice: no solution in 300.75 s, 16491 states, 5376 expanded
    lattice: frontier arc 4132 of 75692 at -5562 -9136 2753, speed 539,
             haste 1, 1172 moves in

The run was made before the nav cache and used `--no-nav`; the command
above now takes its field from `.cache/nav` (build it once with `puffling
nav <bsp> --build`).

The first failing state: arc 4132, x -5562, y -9136, z 2753, 539 ups,
1172 moves in. The ruler's segment from arc 3842 (-5871 -8781 2598) is a
launch flight whose nav edge needs **2700 ups**; the hop arrives with 539
and cannot follow the air samples. The 300 s search ran the full budget
with 16,491 states, so this is not a time limit.

The walk hop is what gets past the platform lips: without it the default
controls stall at arc 1975, and the first stall (arc 2292) is the south
lip of platform 317. The 60 s run reaches arc 4081; the 300 s run 4132.

## Tool changes made for this map

- Recast compact cell index and count are 32-bit (`Recast.h`): the map
  builds 40.6M spans, past the 24-bit `rcCompactCell.index`.
- `nav` fly-tests start/finish triggers that no floor touches (`nav.cpp`).
- `misc_teleporter_dest` is accepted as a teleport destination; the array
  holds 16 (`sim.c`, `sim.h`).
- Trigger models use their own leaf brush list, not every overlapping
  brush (`shim.c`): *11 and *13 had picked up the neighboring wall.
- The lattice projects the start center with its real z (`lattice.c`).
- A grounded prestart gate (`--groundedGates`, `searchPrestartGrounded`):
  a line over a pit hands over on the last floor before it.
- `--heading-range N` (default 30) widens the heading fan.
- `HOP_JUMP_WALK` (`--walk-hop N`, off by default): a no-jump,
  no-air-press hop that runs for a short window.
- `trigger_hurt` is parsed and applied in `simStep`; the nav graph drops
  floors under a hurt volume.
- The auto ruler's probe starts at the map's ceiling, cached per checksum.
- TAS input rows carry an optional attack and weapon column in both
  clients (`ioq3`, `odfe`); the sim fires the launcher from the pmove's
  `EV_FIRE_WEAPON`, so the weapon switch delay is the engine's.

## Rocket jumps

`build/data/cpm/rl-jump.tas` raises the launcher, waits out the 450 ms
drop/raise, jumps and fires down at the apex. Sim: vz 144 -> 489,
z 3708 -> 3745. The engine's per-command trace: vz 207 -> 600, the
runner rises to z 3750. The engine fires; the gate's compare still
diverges on the `--place` spawn settle and on the rocket's flight timing,
which runs on server frames in the engine and on 8 ms steps in the sim.

The map's launcher is at (7008, -1696, 3696), on a different section from
the arc-4132 launch, so the rocket jump is not the blocker there.

## What is still missing

- The hop cannot follow a nav launch edge whose minimum speed is far
  above the state's speed. The ruler's 2700-ups flight at arc 3842 is
  the current wall. Either the search needs the launch's speed as a
  state, or the nav must not draw an edge the route cannot reach.
- Floating trigger pads are not nodes: the t3/t6/t7/t9 pads add no
  teleport edges.
- The rocket's flight timing must match the engine's server frame before
  the gate can pass a rocket-jump plan.
- The auto ruler still cannot finish this map; its A* stops 11,274 units
  short because the route is not floor-connected.

## The start-side A/B: hurt, pits and movers

Run with `--pads --max-launch-speed 1600`:

    22534 pad approaches flown, 18464 pad edges
    nav: leg 0 (to the start): 8184 goal floors (8184 flown), 17438 of 814800 floors reach it
    nav: leg 1 (to the finish): 1563 goal floors (0 flown), 588235 of 814800 floors reach it

`--no-hurt` (a diagnostic flag) keeps the floors under the map's 9999-damage
`trigger_hurt`, whose box is x -32025..15361, y -17985..7937, z -1281..-895.
It changes nothing above z -895. The start-side components are the same size
and bounds with and without it:

| seed | floors | bounds | exits | cost to finish |
|---|---|---|---|---|
| -9696 -8960 (spawn) | 3632 | x -9773..-9293 y -9197..-8653 z 2441..2471 | 943 jump, 4 launch (1100/1400) | unreachable |
| -8813 -8957 (first walkway) | 5673 | x -8813..-8077 y -9197..-8717 z 2448 | 847 jump (500..700 across) | unreachable |
| -7725 -8717 | 2257 | x -7725..-7437 y -9197..-8717 z 2448 | 637 jump | unreachable |
| -6221 -8781 | 3441 | x -6957..-6221 y -9197..-8725 z 2448 | 1002 jump (143..) | unreachable |
| -5871 -8781 (ramp lip) | 1665 | x -6125..-5837 y -9133..-8781 z 2463..2588 | 653 jump, 2 launch at 1400 | unreachable |

The only floors no-hurt adds are the 19.1M-cell bottom layer at z -2552,
entirely under the hurt slab. So the hurt pruning did not hide a drop route.

**The z 952 "pit floor" is a probe artefact.** `puffling probe` traces down
2048 units and prints the trace end when nothing is hit. From z 3000 the
end is z 952 with plane 0 0 0 and fraction 1.0 (no surface). The canyon
under the ramp and the island is empty down to the bottom; there is no
floor to land on.

**The pads never touch the start side.** All 12 teleport brushes are nets
at z 2240..2304 over the central and southern pits; none overlaps a
start-side floor, and every one of the 22,534 pad approaches starts from a
finish-side floor. The nearest t3 net edge is 3,471 units from the nearest
start-side floor.

**The movers do not connect anything.** `--movers` parses the three
`func_bobbing` brushes (model *7, *8, *15; height 32, speed 4/2/2; Z axis):

| mover | bounds | top | graph floors within 64 | boardable |
|---|---|---|---|---|
| *7 | x -1023..-769 y -8505..-8255 z 2496..3200 | 3169..3233 | 0 | 0 |
| *8 | x -4735..-4481 y 839..1089 z 3008..3712 | 3681..3745 | 0 | 0 |
| *15 | x -4735..-4481 y 839..1059 z 3264..3456 | 3425..3489 | 0 | 0 |

They are brush submodels, so the pmove never collides with them, and their
tops sit 336 to 624 units above every nearby floor. The game treats a
bobbing brush as an instant-kill pusher, so they are obstacles, not lifts.
No ride edge or wait row is needed.

## The exit the map actually has

With `--max-launch-speed 1600` the ramp lip's forward edge is a **1400-ups
launch to platform 40** (x -4176..-3824, z 2497..2541), 1,648 units across
the canyon. The default 3300 cap replaces it with a 2700-ups ballistic that
flies 5,000 units to platform 61; that is why the curated ruler shows a
2700-ups edge and why the 300 s lattice stops where it does.

The swept platform graph (`puffling platforms`) shows the rest of the chain as
real pmove flights:

    40 -1000-> 41 -1500-> 42 -320-> 44/45 -1000-> 61 -1500-> 79
    79 -1500-> 83 -1500-> 90 (t2 checkpoint) -1500-> 96 -320-> 97
    97 -1500-> 80, then a fall from 80 into t9 net *20 (500 west,
    2624 south, 1400 down) -> t9 dest 56 (t10) -> finish

Every gap is 880 to 1,896 units of **flat air at 1000 to 1500 ups**. The nav
graph cannot draw them: its jump edges stop at ~512 units and its launch
sites are only ramp tops and sloped faces, so platforms 40, 41 and 42 have
infinite cost-to-go in nav even at the 1600 cap.

The start therefore needs a **speed build to ~1400 ups at the ramp lip**,
not a map entity. The 3,872-unit start straight (platforms 33-35-36-37) has
three `item_haste` pickups and is long enough for five or six CPM
air-strafe jumps; the current windup hands over at 632 at the start line
and the hop controller is at 539 by the frontier. The missing primitive is
a speed-building windup plus a hop edge for fast flat jumps. Pads, hurt
pruning, the z 952 floor and the movers are all ruled out.

## The 1600 cap, 1700-unit jumps and the windup measurement

The nav launch cap now defaults to 1600 in `navDefaults`, so every consumer
that rebuilds the field (lattice, stitch) uses it, and `--max-launch-speed`
only lowers it. The local `build/data/nav-kragle-funrun.txt` is a 3300-cap
artifact: its `# launch at 2700` and `# launch at 3300` lines are the
phantoms, and no 1600 ruler can be written until the start connects.

The jump ray now sweeps 1700 units instead of 1120, so a long gap with a
drop is seen. The 40->41 gap is in the graph with `need 1011`; the chain
still ends at 44/45. A real pmove sweep shows why: the link to 61 is not a
flat jump. From the 45 catwalk no launch from 500 to 1600 ups lands (the
highest origin is 2606, the target 2728); from the 44 ramp, 1475 ups at
x -1500 and 1450 ups at x -1450 do land on 61. The platform table's
`61 -> 44/45` rows are one-way drops, not the reverse.

The full-straight windup (`puffling windup`, two grounded gates, widths 256 to
1024) gives:

| width | lip speed | max grounded | lip position |
|---|---|---|---|
| 256 | 1000 | 1000 | -5947 -9059 |
| 512 | 556 | 1080 | -5990 -8994 |
| 1024 | 786 | 1186 | -5966 -8881 |

The three hastes are on the line and the first is taken at 591 ups. The
best grounded speed anywhere on the straight is 1186, and the plan that
reaches the lip hands over at 1000. The 1404-ups state the unstopped beam
prints at tick 900 is airborne past the lip, so it is not a takeoff speed.

The lip's 1400-ups launch to platform 40 needs 1400; 1000 is 400 short, and
a 900 to 1450-ups launch from the handover point does not land on 40 at
all. The chain's next link, the 44 ramp to 61, needs 1450. The windup
cannot exceed 1200 at the lip, so the map's first gap is not legal at
gravity 800 with the current action model. Search stopped here; no lattice
run was made.

## The optimized windup and the ramp-face site

The full windup (`puffling windup --full`, 900 rows, rows past the lip) hands
over at 1000 ups at -5947 -9059. The optimizers score a plan by the fastest
**grounded** state in the last 400 units before the lip:

| run | evals | best grounded |
|---|---|---|
| yaw CEM, cp 8, 64 x 40 | 2561 | 1000 at -5947 -9059 |
| CMA-ES, cp 16, 64 x 50 | 320 | 1000 (the baked plan then misses the lip) |
| NLopt BOBYQA, cp 16 | 406 | 1000 |
| hop CEM (hold, press, yaw), 7 flights, 64 x 60 | 3841 | 1000 |

The plan takes one of the three hastes (mask `100`) and is 900 moves long.
The 1404-ups state the beam prints is at -2957 -9441, 2,900 units past the
lip and airborne; the speed at the lip is 1017. The lip launch to platform
40 needs 1400, so it is 400 short, and the 44 ramp to platform 61 needs
1450 from the ramp face. The stop condition (below 1300 grounded) holds.

`PUFFLING_NAV_RAMP_FAN=1` turns every sloped node into a launch site with
the headings 0, +-45 and +-50 degrees, a one-tick ground run and the
1500/1600 speed band. The 44 ramp's working flight is from (-1453 -8957
2520) at 1450 to 1475 ups, yaw 50, jump tick 1 with air forward; the plain
16-unit site lattice skips that row. The default graph is unchanged, so
the honest 1600 ruler at HEAD still reports:

    nav: the finish is unreachable from the route start (-9469 -8957 2448)

## The lip launch, measured with `puffling arc`

The 1400 figure above is a nav ladder rung, not a requirement. The ladder
is 500, 800, 1100, 1400, ...; 1100 missed, so nav recorded 1400. The old
launch tool could not see the real threshold either: it stopped a flight at
160 ticks (1.28 s), and a ramp jump from this lip is airborne for about
1.85 s. The tool also takes the player origin, not the floor.

`puffling arc` flies one takeoff with the jump schedule as a parameter, for
600 ticks, and reports where it lands. The origin is the floor plus 24.125,
the same convention as nav's launch sites. Run from the windup's own
handover line, aimed east at platform 39/40 (x -4176..-3824, y -9152..-8768,
floor z 2497..2541):

    ./build/release/puffling arc build/data/kragle-funrun.bsp \
      --from -5947 -9059 2563.5 --yaw 0 \
      --min 1140 --max 1150 --step 1 --jump-ticks 10 --ticks 600 \
      --box -4176 -3824 -9152 -8768 2515 2575

The flights jump on tick 1, ride the ramp, and take off with about 956 ups
horizontal and 683 ups vertical at 1,142. Results:

| arc | slowest entry that lands |
|---|---|
| flat single, from the lip catwalk (-5832 -9059 2612) | 1900 ups |
| ramp single, windup handover line (-5947 -9059 2563.5) | **1142 ups** |
| ramp single, windup's best site (-5966 -8881 2556) | 1160 ups |
| ramp single, nav's site (-5871.4 -8781 2598), jump tick 0 | about 1470 ups |
| ramp single, nav's site, jump tick 1 | **1100 ups** |
| ramp plus a second jump press | same as ramp single |

The last two rows isolate the cause. `launchFly` with `pre=0` presses jump
on the first tick, before `PM_WalkMove` has ridden the slope; the jump gets
270 ups of lift and no redirect. With `pre=1`, one ground tick converts
about 410 ups of horizontal speed into vertical on the 23-degree ramp, and
the jump adds 270 on top: takeoff 959 horizontal, 684 vertical. That is the
difference between 1,470 and 1,100. The default ramp-top site uses `pre=0`;
only the opt-in `PUFFLING_NAV_RAMP_FAN` builds `pre=1`.

The second jump does nothing here. `PM_CheckJump` is called only from
`PM_WalkMove`, and the runner is airborne from tick 1 to tick 231; an air
press is ignored. There is no step or ramp inside the 400 ms window to
land on, so the CPM double jump cannot extend this gap.

The windup's reproduced handover state is **1025 ups** at -6193.737
-8863.147 (vx 1024, vy 32; the optimizer's printed 1038 is the score
before the 16-bit snap). The standalone arc reads 1038 and injects the
velocity along its yaw, so its 1156 landing is optimistic: the real
state's velocity heading is 1.77 degrees, and a full plan that appends the
launch rows to the windup lands at -4078.9 -8954.4 with **1098 ups**.

The launch's yaw sets the landing lane. The natural 1.77 lands at
y -8778, ten units from platform 40's north edge; yaw -3 lands at
y -8954, the lane's centre, and costs about 50 ups. The aligned leg is
build/plans/kragle-leg1-aligned.tas; the rollout is 1069 moves, 8552 ms,
ending at -4078.91 -8954.44 2554.37 with 1098.00 ups.

The two middle gaps, measured with `puffling arc`:

| gap | bare threshold | carried |
|---|---|---|
| 40 to 41, from the leg's mid-ramp landing | about 1170 | 1098 |
| 41 to 42, from 41's east edge | 1175 | about 1050 |

The chain has now been flown from the swept platform edges. The swept
path 40 to 41 to 42 is 5 waypoints over 2 edges, and the chain's own beam
answers the first gap: from the seed at 1098 the hop reaches about 1013
of the 1071 units to platform 41. The best states peak at z 2594 on the
ramp's east edge (x -3848) and die over the gap. The east-edge launch
that costs 1000 needs a 247-unit ground run, and at 1098 the floor
friction takes about 52 ups a tick, so the run arrives far too slow. The
41-to-42 gap was not reached; its bare threshold is 1175.

The rocket launcher is on the far side of that gap. The map has three
RLs at (6880/7008/7136, -1696, 3696) over a ledge that stands at 3672.1
(the floor is 3648). The arc tool can now stand still for the 450 ms
raise, jump and fire: the boost takes vz from 150 to 482, peaks at
z 3866.6, and lands back on the ledge at tick 273. The start side cannot
reach the ledge while 40-to-41 fails, so the rocket jump is not the
start-side mechanism.

The remaining lever is the launch: 1098 against about 1150 to 1170 for
the 40-to-41 hop. The windup reaches 1214 on the flat but cannot carry it
to the edge; the edge handover is 1025. That is a windup problem, not a
new technique.


## Last-hop carry: 40 to 41 to 42 reached

Measured from `036e97c` on `kragle-arc`, CPM 8 ms, gravity 800,
`df_promode 1`, rules key `df19125-cpm-8ms-v1`. All suffixes below were
written by `puffling arc`, from replayed windup states.

### Corridor measurement

The first pass replayed 61 flat grounded cuts from x -7000..-6170 across
seven existing plans. It enumerated first presses 0..45, headings
-12/-6/0/6/12, five fixed air controls and analytic air-strafe: 84,180
policies. The handover box was x -6230..-5824, y -9152..-8768,
z 2470..2620. Follow-up launch sweeps used `--bounce`, second presses
and `--require-double`.

| source | flat cuts | best grounded handover speed | handover x y z |
|---|---:|---:|---|
| windup-to-lip | 4 | 1239.16 | -6057.675 -9097.188 2516.576 |
| windup-hops | 2 | 1051.18 | -6193.890 -8977.900 2472.125 |
| windup-flat-w1024 | 3 | 1007.69 | -6115.461 -9059.742 2491.197 |
| windup-flat-w1536 | 46 | 1226.51 | -6062.724 -8814.396 2514.483 |
| windup-flat-w512 | 2 | 1027.46 | -6203.055 -8807.170 2472.125 |
| windup-w1024 | 2 | 1114.02 | -6060.608 -8784.481 2515.229 |
| windup-opt-6194 | 2 | 1027.46 | -6203.055 -8807.170 2472.125 |

These are maxima of this measured policy set, not global ceilings.
The raw CSVs/logs are `build/plans/corridor-*`; the compact summary is
`build/plans/kragle-last-hop-corridor-summary.sexp`.

The fastest handover retains the first 482 commands of `windup-to-lip.tas`:
row 481 is the recorded 1214.300-ups state, velocity (1205 -150 0).
An immediate jump with analytic air-strafe toward yaw 6 contacts the ramp
after 58 moves at (-6057.675 -9097.188 2516.576), velocity
(1234 113 -78), **1239.163 ups**, grounded. The full prefix is
`build/plans/corridor-windup-to-lip-481-y6-s-edge.tas`.

The successful two-gap plan instead retains 451 commands of
`windup-flat-w1536.tas`. Its row 450 is grounded at
(-6649.677 -8917.228 2472.125), velocity (1203 157 0), **1213.202 ups**.
Jump immediately, yaw 12, air forward. After 61 moves the ramp handover is
**1226.511 ups**. Both handovers have expired old double windows.
These are ramp contacts, not friction-heavy runs to the flat edge.

### Grounded double and full replay

From the selected ramp contact, press at tick 0, then tick 4, with yaw -2
and analytic air-strafe. The trace at tick 0 is grounded, vz 485, jump
timer 400. Tick 3 is grounded, vz 418, timer 376. The tick-4 press fires
from `PM_WalkMove`: vz 782, timer 400, airborne. This is a real grounded
double. Evidence: `build/plans/true-ramp-double-trace.log`.

| grounded handover | plan commands | position x y z | velocity x y z | speed |
|---|---:|---|---|---:|
| windup to ramp | 512 | -6062.724 -8814.396 2514.483 | 1203 239 -96 | 1226.511 |
| launch to 40 | 780 | -3831.118 -8871.234 2521.142 | 1192 -28 -159 | 1192.329 |
| 40 to 41 | 890 | -2758.135 -8887.564 2468.166 | 1247 -10 -390 | 1247.040 |
| 41 to 42 | 980 | -1848.032 -8962.483 2468.125 | 1287 -99 0 | 1290.802 |

Landing on 40 just 7.118 units before its east edge avoids the old
247-unit ground run. Jump immediately toward yaw 0 to reach 41. The
extra tick-1 press does not fire a double. That flight lands 6.135 units
before 41's east edge. Jump immediately toward yaw -6 to reach 42 near
the lane centre.

The complete plans are `build/plans/kragle-arc-windup.tas`,
`build/plans/kragle-arc-leg1.tas`, `build/plans/kragle-arc-to41.tas` and
`build/plans/kragle-arc-to42.tas`. Matching `.csv` files come from rollout.
The final plan rolls **1180 moves, 9440 ms**, including the simulator's
200-move settle, with `started 1 finished 0 dead 0`. This is a movement
result through 42, not a finished course. No engine gate or rocket work
was run.

### Reproduction

Prefix tick counts exclude the 200 settling moves. From this worktree:

    p=./build/release/puffling
    bsp=build/data/kragle-funrun.bsp
    "$p" arc "$bsp" --prefix build/plans/windup-flat-w1536.tas \
      --prefix-ticks 451 --yaw 12 --jump1 0 --air 1 \
      --box -6230 -5824 -9152 -8768 2470 2620 \
      --out build/plans/kragle-arc-windup.tas
    "$p" arc "$bsp" --prefix build/plans/kragle-arc-windup.tas \
      --prefix-ticks 512 --yaw -2 --jump1 0 --jump2 4 --bounce --strafe \
      --box -4176 -3824 -9152 -8768 2515 2575 \
      --out build/plans/kragle-arc-leg1.tas
    "$p" arc "$bsp" --prefix build/plans/kragle-arc-leg1.tas \
      --prefix-ticks 780 --yaw 0 --jump1 0 --jump2 1 --bounce --strafe \
      --box -3008 -2752 -9152 -8768 2460 2480 \
      --out build/plans/kragle-arc-to41.tas
    "$p" arc "$bsp" --prefix build/plans/kragle-arc-to41.tas \
      --prefix-ticks 890 --yaw -6 --jump1 0 --strafe \
      --box -1920 -1536 -9152 -8768 2460 2480 \
      --out build/plans/kragle-arc-to42.tas
    "$p" rollout "$bsp" build/plans/kragle-arc-to42.tas \
      --csv build/plans/kragle-arc-to42.csv

The swept judge also lands both gaps from the selected 1192-ups launch:

    script -q /dev/null ./build/release/puffling platforms \
      build/data/kragle-funrun.bsp --chain build/plans/kragle-double-fast-chain.tas \
      --chain-seed build/plans/kragle-arc-leg1.tas --chain-seed-ticks 980 \
      --chain-sweep --chain-goal 42 --chain-partial 6 \
      --chain-max-speed 1600 --chain-loud

`build/plans/kragle-double-fast-chain.log` records its own accepted
40-to-41 landing at (-2742 -9040 2468), **1305 ups**, and 41-to-42 at
(-1791 -9152 2468), **1382 ups**. It returns `no complete chain`: the
six-edge request neither finishes the course nor reaches six hops.
Repeating with `--chain-partial 2` saves
`build/plans/kragle-arc-judge-to42.tas`; rollout ends at
(-1790.74 -9152.29 2468.12), **1381.60 ups**, alive on 42 after 1180 moves.
The arc plan above is the lane-centred result.

Build, `./build/release/puffling_tests` and `just tas-test` pass **17/17**,
including the added round-trip float serialization test. Prefix arc
outputs preserve the complete replay state and float commands. The
policy CSV reports the actual double count. Physics and compare tolerance
were not changed.

## Beyond 42: current frontier

The run now continues from 42 through 44, old 61, old 79, old 83, old 90 and
old 80, each step an engine-gated plan at 0.02 tolerance. The next failing
gap is old 80's south lip to platform 77: **1770 ups** are needed there and
the engine-clear route carries **750**, a **1020-ups** shortfall. Every
short flight at that gap falls into a net that teleports to
(-4192 928 3176) and lands on old 90.

Full measurements, plan paths, gate directories and the two source fixes
(post-teleport absolute headings, lattice walk-edge replay budget) are in
`data/kragle-after42.md`.
