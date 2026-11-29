# Research that applies to our searches

Our failures are not new problems. Robotics, racing and other games' TAS
tools have names and fixes for each of them. This file maps what we keep
hitting to the work that addresses it, so the next change is a known method
instead of another run of the same lattice.

## What keeps failing

1. **Whole-section searches are chaotic and stall.** A handover a few units
   different changes a 24 s section by 2-3 s. Kragle searches from the 77
   landing finish at 56-63 s, while one lucky search found the 52.7 s line.
2. **Narrow places defeat the search.** Item pickups 5 units outside the
   path, the ramp south of 55 that fast runs hit from the side, the hall
   exit. The wide fan steers around them and the narrow fan dead-ends.
3. **Good plans are thrown away.** Each search starts from scratch; the
   only reuse is a ruler sampled from an old plan.
4. **What worked was repair.** Keeping the old 52.7 s plan, changing 23 rows
   and searching only where its open-loop suffix left the line gained 8 s
   in one evening (`docs/tools-and-traps.md`).

## The fixes, by source

### bxt-rs: Half-Life's TAS optimizer, read from source

Half-Life runs Quake's movement code, and its TAS tool
[bxt-rs](https://github.com/YaLTeR/bxt-rs) has an optimizer in
`src/modules/tas_optimizer/` (read at commit `6ab51ed`). It is a hill
climber over a **script**, not over per-frame keys, and it needs no demo:
its seed is any script the user or a tool wrote.

- **What it mutates.** A script is a list of frame bulks: "strafe with
  maximum acceleration toward yaw Y, left or right, for N frames, jump
  when landing". A strafe controller expands each bulk into frames, the
  way our hop controller expands a hop. Each iteration changes one bulk
  (`mutate_single_frame_bulk`): the yaw by up to 1 degree (5% of the time
  a fresh random yaw), the strafe direction (flipped 5% of the time), the
  strafe type (max acceleration 90%, max angle 9%, max deceleration 1%),
  the jump or duck-tap action (10%), and the frame count by up to 10,
  moved to or from a nearby bulk so the total stays fixed. Optionally it
  changes 6 single frames instead.
- **How it accepts.** It re-simulates only from the first changed frame,
  reusing the cached frames before it (`stale_frame`), and keeps the
  mutation only if the objective is strictly better. Otherwise it
  discards it.
- **The objective.** A fixed frame count, and one value at the last frame
  to maximize or minimize: position on an axis or speed
  (`bxt_tas_optim_variable`, `bxt_tas_optim_direction`). One optional
  constraint (`pos.z > 3000`) rejects invalid runs. A Rhai script can
  instead judge the whole frame list. "Go as far as possible in N frames"
  is the dual of "reach the finish in the least time", and it gives a
  gradient on every try, where a finish time only changes when a run
  finishes.
- **Afterwards.** `bxt_tas_optim_minimize` removes keys and actions that do
  not change the simulated result and merges equal bulks.

What maps onto puffling. Our lattice result is already such a script: a
list of 14-20 hops, each a call to `hopGraphRollMode` with a heading
offset, a side, a jump mode and a tick cap. The search finds the hop
sequence; nothing then improves it. A bxt-rs-style `refine` would:

1. take a lattice plan's hop list (the lattice must write it beside the
   rows);
2. mutate one hop at a time with the same mix (offset by up to 1 degree,
   rarely a large jump; side flip; jump mode; tick cap);
3. re-roll from that hop's cached `simPlayer` (our sim is deterministic,
   so the cache is exact);
4. accept only strict improvements of: progress along the ruler at a fixed
   tick, or time to a trigger box, with constraints (alive, health, in a
   box). A wall hit costs progress, so the corner at the 55 ramp gets a
   gradient instead of a dead end.

This is the same family of local search as the TrackMania bruteforcer
below. Neither needs a recorded demo: the seed is our own tool-generated
plan.

### TrackMania's TAS bruteforcer: local search on a finished run

[TMInterface bruteforce](https://donadigo.com/tminterface/what-is-bf)
starts from a replay that finishes. It changes a few inputs slightly,
re-simulates from a save state taken just before the first changed input,
and keeps the change only if the run is strictly better at an evaluation
target: the finish, a checkpoint, or a user-placed
[trigger box](https://donadigo.com/tminterface/triggers). A trigger is
scored by a distance/speed trade-off: arrive sooner, or arrive faster.
After the trigger the run is discarded. Thousands of tries a minute come
from the save states.

This is the missing tool here. It answers failures 2 and 3 directly: a
5-unit miss of an item or a ramp edge is a small input change, and small
input changes are what it searches. Our deterministic sim already gives
save states for free (copy `simPlayer`). A `refine` command would take a
plan, a row window, a trigger box with a score (time to reach it, speed in
it, health on arrival), and perturb yaw, side and jump timing inside the
window.

### Learning MPC: every finished run is a safe set with a known cost

[Rosolia and Borrelli, "Learning How to Autonomously Race a Car"
(arXiv:1901.08184)](https://arxiv.org/abs/1901.08184) treat minimum-time
racing as an iterative task. Each finished lap is stored. Its states form a
safe set, and each stored state carries its remaining time to the finish.
The next lap's planner only has to reach the hull of nearby stored states;
the stored cost-to-go prices the rest. Lap time never increases.

For us the stored laps are the engine-validated plans. A search no longer
needs the finish: a goal is "reach a state close enough to a stored plan's
state that its remaining rows replay open-loop", scored by search time
plus that plan's stored time-to-finish. Kragle's repair showed how wide
"close enough" can be: 7 units and 1 ups held for 1,500 rows. This
turns failure 1 around: a fast new segment only has to merge back into a
known line, not find its own way to the finish.

### Go-Explore: return to a stored state, then explore

[Ecoffet et al., "First return, then explore" (arXiv:2004.12919)](https://arxiv.org/abs/2004.12919)
keeps an archive of cells (coarse state descriptions) with the best
trajectory found to each. Each round picks a promising cell, restores its
state exactly, and explores from there. Restoring instead of replaying a
policy avoids "derailment", and the archive keeps the search from
forgetting stepping stones.

Our handovers at landings are the "return" step done by hand. An archive
keyed by section and speed band, kept across runs and fed by every plan,
would choose handovers automatically instead of an agent picking a cut
tick.

### SST: sparse search with only a forward simulator

[Li, Littlefield and Bekris, "Asymptotically Optimal Sampling-based
Kinodynamic Planning" (arXiv:1407.2896)](https://arxiv.org/abs/1407.2896)
plan with forward propagation only, no steering function, which is our
setting. They keep one best-cost node per neighbourhood of radius
delta_s, and select among nodes within delta_BN of a random sample. They
prove the planner finds a path through a passage of clearance delta only
if delta_BN + 2 delta_s < delta.

Our lattice key is that neighbourhood. A bucket that merges states 30
units apart in cross-track, or that ignores height above the floor, cannot
keep the one state that clears a 15-unit ramp edge or a 5-unit item miss.
That is failure 2. The fix is finer keys only where the passage is narrow
(near goal boxes, items, ramp edges), not everywhere.

### Time-optimal flight through gates

[Foehn, Romero and Scaramuzza, "Time-Optimal Planning for Quadrotor
Waypoint Flight" (arXiv:2108.04537)](https://arxiv.org/abs/2108.04537)
and [CPC (arXiv:2007.06255)](https://arxiv.org/abs/2007.06255) show that
fixing when each waypoint is passed makes the result slower: their
optimizer chooses the timing of each gate together with the path. Our
rulers fix the path; our goal boxes fix where a segment ends. Prefer goals
that are boxes the run passes through at speed (triggers, as above) over
grounded landings in a box, which force a landing where none may be fast.

### Minimum-lap-time racing lines

[Kapania, Subosits and Gerdes (arXiv:1902.00606)](https://arxiv.org/abs/1902.00606)
alternate two easy problems until the lap time stops improving: the
fastest speed profile on a fixed path, then the smoothest path for that
speed profile. The racing-line literature also confirms what the 55 ramp
showed: a corner's entry point and speed decide its exit, so the corner is
optimized as one piece, not as the end of one segment and the start of
another.

## What was built

`puffling optim` (`src/optim.c`, `docs/tools-and-traps.md`) is item 1
below, with one addition the 55 ramp needed: block moves that turn 2-5
consecutive hops together. Its progress objective (`--at-tick`) is the one
that broke kragle's pool and ramp problems: kragle went from 52,144 to
48,608 ms in the engine.

`lattice --archive` is items 2 and 4: merge goals into archived runs and
the archive itself (`docs/tools-and-traps.md`, "The plan archive"). Its
tolerance is a fixed box (24 units, 40 ups), not yet measured per section.

## What to build, in order

1. **`refine`**, the bxt-rs optimizer over hop lists: the lattice writes
   its hops, `refine` mutates one hop at a time, re-rolls from the cached
   state at that hop, and accepts only strict improvements of progress at
   a fixed tick or time to a trigger, under constraints. First targets:
   the 55 ramp entry from the faster 89 segment, the large-health pass,
   and every slam that `puffling contacts` lists.
2. **Merge goals** (LMPC safe set): a lattice goal that is "within
   tolerance of a stored plan's state", priced with that plan's remaining
   time, followed by an open-loop replay of its rows. Measure the
   tolerance per section by perturbing and replaying, as the kragle repair
   did.
3. **Finer keys near narrow places** (SST): extra key resolution in
   cross-track and height near goal boxes, items and known slams.
4. **A plan archive** (Go-Explore): all validated plans' landings, indexed
   by section and speed, used as handover candidates.
