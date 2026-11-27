# kragle-funrun: the entity graph and the exact shortcut blockers

> History. The current kragle state is `data/kragle-funrun.md`. Some claims
> here were later found wrong; see the end of `docs/tools-and-traps.md`.

The tools read the BSP and the engine's collision model, not the map's
readme and not the earlier route notes. CPM, `df_promode 1`, 8 ms, gravity
800, rules key `df19125-cpm-8ms-v1`. Map `build/data/kragle-funrun.bsp`,
checksum `-217289684`.

## The entity table

`puffling entities build/data/kragle-funrun.bsp` prints the exact table.
The BSP has 50 entities: 12 `trigger_teleport` (four targets), 3
`func_bobbing`, 3 `weapon_rocketlauncher`, 3 `item_haste`, one
`trigger_hurt`, six `trigger_multiple` timer gates, and no
`trigger_push`. The only liquid is one water brush. The bounding boxes are
the trigger brush boxes from the model leaf, not the model headers.

### Teleports

| target | model | trigger box | destination | yaw |
|---|---|---|---|---|
| t3 | *3 | x -1217..2945, y -5313..-4159, z 2239..2305 | -512 -5952 2792 | 90 |
| t3 | *4 | x 1343..2945, y -4161..-1599, z 2239..2305 | -512 -5952 2792 | 90 |
| t3 | *5 | x -8385..1345, y -3137..-1599, z 2239..2305 | -512 -5952 2792 | 90 |
| t3 | *6 | x -8385..-5503, y -1601..-383, z 2239..2305 | -512 -5952 2792 | 90 |
| t6 | *11 | x -5505..-3711, y -385..2305, z 2239..2305 | -7104 -1024 3048 | 90 |
| t6 | *12 | x -8449..-5503, y -385..2305, z 2239..2305 | -7104 -1024 3048 | 90 |
| t7 | *13 | x -3649..15233, y -385..2305, z 2239..2305 | -4192 928 3176 | 360 |
| t7 | *14 | x 6335..15233, y -12353..-383, z 2239..2305 | -4192 928 3176 | 360 |
| t7 | *20 | x 3391..6209, y -8385..-6143, z 2239..2305 | -4192 928 3176 | 360 |
| t9 | *17 | x 3391..6209, y -16385..-8383, z 2175..2241 | 4448 -7616 3416 | 270 |
| t9 | *18 | x -21377..3393, y -16385..-11263, z 895..961 | 4448 -7616 3416 | 270 |
| t9 | *19 | x -21377..-15807, y -11265..-6143, z 895..961 | 4448 -7616 3416 | 270 |

The destinations are the starts of the next section, not resets to the
same one: t3 lands on the south edge of platform 78, t6 on platform 82,
t7 on platform 89 and t9 on platform 55.

### Bobbing movers

Each `func_bobbing` is a brush model with many brushes, not one box. The
sim now keeps the whole leaf list and traces each brush at the command's
server time (`TR_SINE`, `base + sin((t - duration*phase)/duration * 2pi) *
height`).

| model | speed | height | phase | brushes | base bounds | swept z |
|---|---|---|---|---|---|---|
| *7 | 4 s | 32 | 0 | 29 | x -1023..-769, y -8505..-8255, z 2495..3201 | 2463..3233 |
| *8 | 2 s | 32 | 0 | 23 | x -4735..-4481, y 839..1089, z 3007..3713 | 2975..3745 |
| *15 | 2 s | 32 | 0 | 6 | x -4735..-4481, y 839..1059, z 3263..3457 | 3231..3489 |

The brushes form spiral wall lattices at four 192-unit levels, with a
full-footprint top slab (*7 at 3136..3200, *8 at 3648..3712). The walls
are 192 units high, so the model is an obstacle, not a staircase you can
climb on foot. *15 is a six-brush ring inside *8 at 3264..3456.

### Water and pickups

| kind | box | source |
|---|---|---|
| water | x -20848..-20816, y -7744..-7552, z 2784..2880 | brush 376, `textures/liquids/clear_ripple1_q3dm1` |
| RL | 6880, 7008, 7136, -1696, 3696 | three suspended `weapon_rocketlauncher`, count 1 |
| haste | -9440, -8960 / -8800 / -9120, 2496 | three suspended `item_haste`, count 999 |
| health | 7008/6880/7136, -1376, 3692; 7008, -5056..-6080, 3692; 4448, -7904, 3407 | large, small, mega |

The water is a 32 x 192 x 96 pool just east of the finish line, off the
route. The RL and its three health pickups sit on platform 79 (x
6707..7309, y -3520..-64, z 3648). The hastes are on the spawn platform
33 before the start line.

## The forward entity chain

The sweep's straight flights only connect the map backward: 82 -> 78,
89 -> 82, 95 -> 89, 96 -> 95, 79 -> 96. Those are real pmove flights from
the higher section down to the lower, not the route. The forward
transitions are the teleport nets and one ramp jump.

### Validated: 44 ramp -> 60, around mover *7

The direct 45 -> 60 line is a 171-unit rise and crosses mover *7. The 44
ramp jump clears the mover's west face and lands on 60:

```
puffling launch build/data/kragle-funrun.bsp \
  --from -1464 -8904 2516 --yaw 45 \
  --to -700 -7800 2728 --min 1500 --max 1500 \
  --radius 600 --spread 40 --out /tmp/launch44-60.tas
```

Result: 1500 ups, yaw 55, jump tick 1, air none; 118 moves, 944 ms;
lands at (-778.67, -7774.95, 2728.12) on platform 60 with 1399 ups. The
arc at y -8253 is x -1069; mover *7's west face is x -1023 at that
latitude, so the runner clears it by 46 units (31 units of box
clearance). The rollout confirms the landing.

### Validated: 78 -> 82 through t6

A jump north from platform 78's north edge enters the t6 net *11 and
exits on platform 82. The launch sweep generates the edge:

```
puffling launch build/data/kragle-funrun.bsp \
  --from -4376 -2120 2728 --yaw 90 \
  --to -7104 -1024 2984 --min 1400 --max 1800 \
  --radius 600 --spread 30 --out /tmp/launch78-82.tas
```

Result: 1400 ups, yaw 70, jump tick 1, air none; 235 moves, 1880 ms;
lands at (-7104.00, -857.60, 2984.12) on platform 82 with 400 ups. The
pad is 1.7 km north and 400 below the edge, and the jump arc crosses its
z 2239..2305 band inside its x/y footprint. This is the first forward
teleport of the route. The launch sweep's tick cap is 320 moves, because
the teleport exit adds a second fall to the same edge.

### Hazard, not a blocker: the direct 82 -> 89 line

The direct 82 -> 89 line is 1344 units with a 128-unit rise, with mover
*8's 23-brush lattice in the middle (x -4735..-4481, y 839..1089, z
3007..3713) and the t6 pads *11/*12 below the crossing. A launch sweep
from (-5632, 800, 2984) at 1500..2200 ups, yaw 0 +/- 30 degrees, finds no
landing on 89: at 2000 ups the jump enters t6 *11 and exits at the t6
destination on 82; at 1500 it falls to a 2473-unit shelf east of 82.

The usable forward edge is the catwalk pair north of that line:
82 -> 92 -> 94 -> 89 (the swept graph: 48 ms, 8 ms, 704 ms). It goes
around mover *8's south side at y 704..1216, where *8's y range starts at
839. The t6 pad *11/*12 is still a reset hazard if the line drifts south,
so the search must price the trigger box as a trap, not a floor.

### Blocked: the start, 38 -> 40

The first gap on the map is platform 38's catwalk at x -5840..-5824 to
platform 40 at x -4176..-3824: 1648 units with a 47-unit drop. The
launch tool finds the edge only at 2000 ups:

```
puffling launch build/data/kragle-funrun.bsp \
  --from -5832 -8960 2612 --yaw 0 \
  --to -4000 -8960 2521 --min 2000 --max 2000 \
  --radius 300 --spread 30
```

Result: 2000 ups, yaw -5, jump tick 1, air none; lands on move 123.
At 1200..1900 ups no policy lands. The windup search's best lip speed is
1299.6 at tick 750 with width 2048 and 1500 ticks (`puffling windup ...
--width 2048 --ticks 1500 --full`); it has no state after that. The start
is therefore 700 ups short of the only launch that crosses the first gap.
That is the exact entity-edge blocker for the 47.416 target: the map's
start requires a 2000-ups build before platform 38, and the current
windup search tops out at 1299.6. The 3 hastes at x -9440 are before the
start line and can all be taken, but the windup's straight gate/lip path
takes at most one; the speed build from the line to 38 cannot recover the
difference.

## What the tools did and what they cost

| step | command | time | notes |
|---|---|---|---|
| cold platform build | `platforms --report` | 41.1 s | 5,004,948 cells, 1,255,967 sites, 443 MB cache |
| warm platform load | `platforms --report` | 0.082 s | `.cache/platforms/-217289684-41800000.bin` |
| full sweep | `platforms --sweep` | 58.4 s | 639,656 flights, 311 platform pairs |
| quick sweep | `platforms --sweep-quick` | 7.0 s | 160,746 flights, 244 platform pairs, 8 headings x 3 speeds |
| route A* | `platforms --route --start-speed 2000` | 152 s | 760,712 flights rolled, no route; the 2000-ups start launch is missing |
| chain | `platforms --chain` | not run | stopped at the route, no ruler to follow |

`puffling platforms --route` uses `platLookupFlight` on demand; `--sweep`
is only for the report and the picture. The platform cache is keyed by the
BSP checksum and the cell size, and the format version is bumped when the
array layout changes. The chain keeps the original serial layer code (a
parallel layer rewrite was reverted after a double-free in the worker);
the node array now shrinks after each compaction, and non-kept command
buffers are freed as before.

The simulator's mover trace is opt-out with `PUFFLING_NO_MOVERS=1`, which
is how the 45 -> 60 and 82 -> 89 blockers were compared with the old
union-box collision. The trace itself is `simTraceBoxAt` at the command's
server time; the pmove's own traces include the movers automatically.

## Reproduce

```
just tas-sim
./build/release/puffling entities build/data/kragle-funrun.bsp
./build/release/puffling platforms build/data/kragle-funrun.bsp --threads 8 \
  --sweep-quick --report build/plans/kragle-platforms.md
./build/release/puffling platforms build/data/kragle-funrun.bsp --threads 8 \
  --route --start-speed 2000 --ruler-out build/plans/kragle-ruler.txt
./build/release/puffling launch build/data/kragle-funrun.bsp \
  --from -1464 -8904 2516 --yaw 45 --to -700 -7800 2728 \
  --min 1500 --max 1500 --radius 600 --spread 40 --out /tmp/launch44-60.tas
./build/release/puffling rollout build/data/kragle-funrun.bsp /tmp/launch44-60.tas
```

The game data and the BSP stay in `build/data/` and `gamedata/`; none of
the cache, plans or reports here are game data.
