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

## Engine verification blocker

The QVM's `placeplayer` usage is `x y z p y r v0 v1 v2`. It places the
body but leaves `ps.gravity` at 0; the game reports "invalid player
gravity 0" and the body is not a normal simulated player. `setviewpos`
takes `x y z yaw`, moves the view, and the body respawns at the map's own
spawn (measured at -536,-8380,3097 after a place at -896,-8380,3400).
There is no current gate command that starts a normal player on a mover,
so the engine side is the **exact blocker**. A plan that reaches the
mover from the map spawn, or a server-side trace console command, is
needed before the mover collision can be gated.

## Graph gaps

- The platform graph has no mover-top floors. `platforms --movers` still
  says 0 boardable because the tops sit 336 to 724 units above the static
  floors near them.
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
