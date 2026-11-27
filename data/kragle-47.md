# The 47.4 route: first tool blockers

q3df.org lists kragle-funrun's CPM record at **47.416 s**, then 48.872,
50.088 and 50.248. The 82,528 ms route averages 1,024 ups on the prefix
and 1,326 ups on the suffix; 47.416 is about 1,583 ups. The 82.5 route is
the wrong line, not a slow version of the record line.

## What is fixed

The simulator's pmove trace was world-only. `func_bobbing` is a brush
entity in the engine, so the server trace clips its brush model. The sim
now shifts each mover's brush boxes by the bob phase at the sim clock and
clips them in `simTrace` and `simTraceBox`.

At mover `*7` (x -1023..-769, y -8505..-8255, z 2495..3201) a player-box
trace from z 3260 stops at **3225**, the mover top 3201 plus the 24-unit
box. The same probe at that x/y without the mover fix reaches the world
floor at **-1448**. The sim collision is real.

## Engine verification

The TAS client has a `tas_trace x0 y0 z0 x1 y1 z1` server command that
calls `SV_Trace` with the player box. At mover `*7` it prints:

    frac 0.0537 end -896.000 -8380.000 3246.031 normal 0 0 1
    entity 86 contents 1 startsolid 0

Entity 86 is the `func_bobbing` brush, contents 1 is solid, and the end
is the mover top plus the 24-unit box. The sim's trace at its own clock
stops at 3225; the 21-unit difference is the bob phase between the sim
clock and the engine's `level.time`, not a collision gap. The brush
entity collision is verified on both sides.

Placing a normal simulated **player** on a mover is still a separate
gate blocker: `placeplayer` leaves `ps.gravity` at 0, and `setviewpos`
moves the view while the body respawns at the map spawn. A plan that
reaches the mover from the spawn is still needed for a player-level gate.

## Graph gaps

- The nav and platform caches are rebuilt with format 4/3 so their
  `standAt`/`simTraceBox` floors include the mover tops. The old caches
  predate the brush-entity trace and must not be used.
- The water volume is in the pmove (`PM_WaterMove` works; the *7 fall
  stalls at z 3361 in water) but not in the platform graph's floors, so
  the route search never enters or leaves the water.
- The teleports are t0..t3 -> old 79, t4/t5 -> old 83, t6/t7/t11 -> old
  90, t8/t9/t10 -> old 56. The platform graph has no net edges; the 82.5
  route uses only t9.

## Action gaps

The half-beat alternation exists in `hop.c` (the forced-side path above
320 ups), and the overbounce is in `ob`/the hop walk-off. The lattice and
the platform chain do not price the groundboost (rocket at the ground,
no friction), the skims, or the sticky wall/rebounce as route actions.
The route therefore stays near 1,400 ups and cannot reach the record
line's 1,583 average.

## Gate and rocket

The TAS input trace now flushes a command's row with the snapshot after
it ran. A 2,000-row run gates 2,000 matched, 0 divergent, 11 repeated
rows. The full 10,434-row run still desyncs at row 2,271 with the
position and z velocity of move 2,272 and the x/y velocity of move 2,271.
The rocket's vertical push matches; the horizontal push remains 13.8 ups
off (sim 10.05 +9.74, engine 11.54 -4.07) with the engine explosion 1.3
units north of the sim's. CPM uses 1,000 ups; the gate's 763.90 z matches
1,000 (900 gives 754.3).

## Frontier

The first physical shortcut is the mover/water/net complex, not a tick
change. The next tools are: a normal-player place or server trace for
the mover gate; mover-top, water and teleport edges in the platform
graph; then the snapping/half-beat, groundboost and overbounce actions
in the route search. None of these are a longer lattice run.

## Platform graph after the mover scan

The platform graph's floor scan now uses the server trace, so the mover
top and the water-column floors are in it:

| build | platforms | regions | sites | flights | pairs |
|---|---:|---:|---:|---:|---:|
| before the mover fix | 100 | 50 | 1,255,967 | 639,656 | 311 |
| after | 102 | 52 | 1,255,999 | 648,328 | 314 |

Platform **54** is the *7 top: x -1024..-768, y -8512..-8256, floor z
3201, area 65,536, drop 5,753. The two extra platforms and regions are
the mover tops the static graph could not see.

## Nav and route blocker

The nav's Recast voxelizer is still world-only: `nav --movers` reports
0 floors near all three movers. Its leg 1 (start to finish) reports
**1563 goal floors, 0 flown**, and `nav --from` the start line is
"finish unreachable" at every z from 2047 to 2647. The platform A* from
the start exits 1 after building that nav. The t0..t3 net shortcut to
old 79 therefore cannot be tested through the current nav, and the
platform graph still has no teleport edges.

The first physical shortcut is the **teleport net to old 79 from the
start side**, but the exact blocker is the nav start-to-finish leg being
0 flown plus the platform graph's missing net edges. The mover/water
floors are now present; the net and the start leg are not.
