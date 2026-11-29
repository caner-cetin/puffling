# bull-highway

Bull & B6's "HighWay" (`scripts/bull-highway.defi`: style run, cpm 1).
Installed as `gamedata/movement/current/defrag/bull-highway.pk3`;
`just tas-map bull-highway` extracts the BSP (engine checksum 1933944274).
World record: 18.416 s.

## Current best

| plan (build/plans/) | sim ms | engine ms | walls | verdict |
|---|---|---|---|---|
| `bh-z-h15-o300.tas` | 18640 | 18640 | | VALIDATION PASS (OpenGL gate), loop windup + the l4 ruler tail |
| `bh-n-t19500-opt.tas` | 18824 | 18824 | | VALIDATION PASS (OpenGL gate), loop windup + ramp double |
| `bh-rj-c0-opt.tas` | 18848 | 18856 | 0 slams | VALIDATION PASS (OpenGL gate), ramp double |
| `bh-rj-cuts.tas` | 19016 | 19024 | 0 slams | VALIDATION PASS |
| `bh-rj.tas` | 19928 | 19928 | 1 slam | VALIDATION PASS |
| `bh-wr-c1186-opt.tas` | 21328 | 21328 | | VALIDATION PASS (OpenGL gate), the record's right lane |
| `bh-lat-h2000-opt.tas` | 21392 | 21392 | 1 slam | VALIDATION PASS (OpenGL gate) |
| `bh-lat-h2000.tas` | 21472 | | 1 slam | not gated |
| `bull-highway-traj60-nonav.tas` | 21912 | 21912 | 1 | VALIDATION PASS |
| `bull-highway-optim.tas` | 22032 | 22024 | 0 | VALIDATION PASS (clean) |

How the 21392 plan was made (seconds each, deterministic):

```
puffling lattice build/data/bull-highway.bsp --ruler build/plans/ruler-bull-highway-optim.txt \
  --no-nav --time 120 --bucket 0.5 --headings 21 --h-speed 2000 --out build/plans/bh-lat-h2000.tas
puffling optim build/data/bull-highway.bsp --plan build/plans/bh-lat-h2000.tas \
  --out build/plans/bh-lat-h2000-opt.tas --time 120
PUFFLING_RENDERER=opengl just tas-gate --course bull-highway --map build/data/bull-highway.bsp \
  --map-name bull-highway --plan build/plans/bh-lat-h2000-opt.tas --work build/plans/gate-bh-h2000-opt-ogl
```

The default `--h-speed 1200` was the whole 440 ms: the run is at 1,300 to
1,800 ups, so the heuristic overestimated and pruned.

The Vulkan gate repeats engine rows on this map (27 repeated rows, 639
divergent, no finish). The same plan passes with `PUFFLING_RENDERER=opengl`.

## The ramp double (PUFFLING_RAMP_JUMP)

The hop controller rode up-slopes whose redirect beat 270 ups, the VQ3
jump. In CPM the jump adds to the clipped vz, so `PUFFLING_RAMP_JUMP=1`
jumps on the first grounded move of an up-slope instead. Off by default;
the default lattice output is byte-identical with it off. Every search and
`optim` run below needs it set, because they re-roll hops.

```
export PUFFLING_RAMP_JUMP=1
puffling lattice build/data/bull-highway.bsp --ruler build/plans/ruler-bh-wr.txt --no-nav \
  --time 150 --bucket 0.5 --headings 21 --h-speed 2600 --tick-cap 400 \
  --prefix build/plans/bh-lat-h2000-opt.tas --cut-tick 838 --cut-step 1000000 \
  --out build/plans/bh-rj-c0.tas                                  # 19016 ms
puffling optim build/data/bull-highway.bsp --plan build/plans/bh-rj-c0.tas \
  --out build/plans/bh-rj-c0-opt.tas --time 240                   # 18848 ms
```

Cut 838 is the old plan at y -1232 (1,159 ups), the first root of
`--cut-from 2000 --cut-step 700`. A multi-root run's `.hops` does not
replay in `optim` (the seed dies); re-run the chosen root alone with
`--cut-tick`. The same switch from spawn on `ruler-bh-wr-spawn.txt`
(the record's line with the spawn prepended) gives 19080 ms.

With it the plan holds the record's pace from y 2225 to the finish (the
gap stays within 240..312 ms). The rest is the start: 578 ups at the
line against the record's 705, and 200 ms lost by y -1775. The next item
is the windup.

## The loop windup (--windup-loop)

The record laps the spawn room before it crosses: it walks to the line,
circle-jumps back south, bunny-hops a strafing loop (x 1105..1440, down to
y -4506), turns north and jumps on the line's edge at 705 ups (vz 264).
`lattice --windup-loop` reproduces this with ordered gates:

```
L1="1380,-3920;1210,-4100;1240,-4450;1420,-4380"
puffling lattice ... --windup-loop "$L1;$L1" --windup-width 1024 --windup-ticks 1500
```

| windup | crossing |
|---|---|
| default prestart (straight) | 578 ups, airborne |
| `$L1`, width 256 | 665, airborne (falls into the first pit) |
| `$L1;$L1`, width 1024, no crossing rule | 703, airborne (falls into the pit) |
| `$L1;$L1`, width 1024, grounded or fresh jump | 668, jump on the edge |

Gates west of x 1184 put the loop over hurt 0 and the beam dies. The
crossing must be grounded or a fresh jump (vz > 100): the line is the
floor's edge with a pit behind it, and every falling crossing dies there.

None of the windup plans beat 18848 yet:

| plan | sim ms |
|---|---|
| full ramp-jump lattice from the loop windup (`bh-wl.tas`) | 19232 |
| + optim 300 s (`bh-wl-opt.tas`) | 19184 |
| cuts along it, best root | 19240 |
| single cuts at rows 747/837/927 + optim 200 s | 19208/19176/19176 |
| the same cuts on the 18848 plan's own line (`ruler-bh-best.txt`) | 19376/19256 |
| h2000 lattice on the old ruler from the windup | 23848 |
| the 18848 plan's hops grafted after the windup | dies at y -2773 |

The windup gains where it should: 112 ms behind the record at y -2775
against 168 for the 18848 plan. The searches after it lose that and more
by y 1225 (336 against 256). The 18848 plan's opening is the old plan's
fall onto the down-ramp at y -1232 (1,014 to 1,159 ups), which no search
from the windup state has found again. The remaining 300 ms is the opening
section, not the crossing speed alone. A `optim --at-tick` run from the
windup plan accepted a nonsense score (arc 349,807,008) and wrote nothing.

## The opening (18824)

The best plan's opening gap (200 ms behind the record at y -1775) was the
start: 578 ups at the line against 705. The loop windup fixes the speed,
but the crossing's vz sets the phase of the hop chain after the line: the
record jumps on the line and lands at y -3288, on platform 8's near edge
at -2698, and from there falls onto the down-ramp at y -1339 (+135 ups).
A windup that jumps 70 units early lands at the far end of platform 8 and
overshoots the ramp.

Pipeline (all with `PUFFLING_RAMP_JUMP=1`):

```
L1="1380,-3920;1210,-4100;1240,-4450;1420,-4380"
lattice --ruler ruler-bh-wr-spawn.txt --no-nav --time 120 --stall 30 --bucket 0.5 \
  --headings 21 --h-speed 2600 --tick-cap 400 --windup-loop "$L1;$L1" --windup-width 1024 \
  --windup-ticks 1500 --windup-bands 8 --windup 4 --out bh-wb4.tas              # 18960
optim --plan bh-wb4.tas --time 300                                       # 18912 (bh-wb4-opt)
lattice --ruler ruler-bh-best.txt ... --prefix bh-wb4-opt.tas --cut-tick 2655 \
  --cut-step 1000000 --out bh-wb4-b2454.tas                              # 18936
optim --plan bh-wb4-b2454.tas --time 240                                 # 18856
optim --plan bh-wb4-b2454-opt.tas --at-tick 3215 --max-cross 600 --time 200  # arc +195
lattice --ruler ruler-bh-best.txt ... --prefix bh-n-p.tas --cut-from 19500 --cut-air \
  --cut-step 1000000 --out bh-n-t19500.tas                               # 18912
optim --plan bh-n-t19500.tas --time 150                                  # 18824
```

`ruler-bh-best.txt` is the 18848 plan's own line (64 ms samples). Tick
3215 is where that plan was at y ~15225.

Windup bands (8 bands of crossing vz), then a single-root lattice each:

| band | crossing | lattice |
|---|---|---|
| 1 | 623 ups, vz -246 | 21928 (slam) |
| 2 | 611, vz -228 | 19440 |
| 3 | 287, vz -114 | no solution |
| 4 | 659, vz -18 | 18960 |
| 5 | 658, vz 102 | 19176 |
| 6 | 668, vz 180 | 19232 |
| 7 | 638, vz 198 | 19232 |

Gap to the record now: 128 ms at y -1775, 168 at y 225, then it grows
evenly to 280 by y 18225 (about 10 ms per 1,000 units, speed rather than
one place). The opening still loses 128 ms: 659 ups at the line against
705, and the first section.

## The 18.544 demo (uN-DeaD!Egorka, mdf.cpm.tr)

Dumped with the vendored client (`cl_tasDump`, OpenGL, `timedemo 1`) to
`build/plans/wr-bh/defrag/wrdump.csv`: 8 ms commands, 2,967 states.
`build/plans/ruler-bh-wr.txt` is its line from the start crossing to the
finish (64 ms samples); `build/plans/refs-bh-wr.txt` the per-tick refs
from spawn. The demo also holds a second runner (lokki, 18.848).

Splits against our plans (ms from the start line, `scratchpad splits`):

| y | record | 21392 plan | 21328 plan |
|---|---|---|---|
| -2775 | 1288 | 1456 | 1456 |
| 1225 | 4936 | 5120 | 5120 |
| 3225 | 7000 | 7112 | 7592 |
| 7225 | 9920 | 10592 | 10752 |
| 11225 | 12256 | 13672 | 13416 |
| 22225 | 18048 | 20808 | 20912 |

What the record does that we do not:

1. **Windup.** It spends about 3 s circling the 256-wide spawn room and
   crosses the line at 705 ups; our prestart beam has 150 moves (1.2 s)
   and crosses at 578. That is 168 ms by y -2775.
2. **Stays high through y 1700..5100.** It lands on the floor at y 2722
   (x 2769, z ~194), y 4086 (x 2059) and y 5094 (x 2128) and re-jumps,
   then flies 2,450 units into the right lane and lands on its down-ramp
   at y 7551 (+140 ups). Our 21392 plan drops to the low floor at y 3415
   and swings back to the left lane (x 1029): 500 ms in y 3225..4225.
3. **Ramp double jump at y 10874.** Lined up at x ~1920, heading ~96, it
   jumps at y 10619 and meets the right lane's up-ramp 140 ms later while
   still rising (vz +186). The clip plus the additive 270 plus the 100 ups
   double give vz 875 while it keeps 1,706 ups, and it flies over the gap
   at y 12800 to y 13800. Every later section then runs at 1,800 to
   2,080 ups. Our right-lane plan meets the ramp at heading 123 from x
   2219, falling, rides it (mode 0) and leaves at 1,273. Forcing a jump at
   that contact (`arc --prefix-ticks 1879..1881`, yaw 90..102) lands on
   the ramp top at about 300 ups: the approach, not the press, is wrong.
   This one item is worth about 1.6 s.

How the 21328 plan was made: lattice on `ruler-bh-wr.txt` from our 21392
plan cut at its y 1892 landing (`--prefix bh-lat-h2000-opt.tas --cut-tick
1186 --cut-step 1000000 --h-speed 2400 --tick-cap 320`, 21528 ms), then
`optim --time 240`. Without `--tick-cap 320` the lattice cannot take the
record's 212-move flight after y 5094 (the default cap is 120 moves) and
exhausts at y 5972.

Searches that failed on the record's line:

- Lattice from spawn on `ruler-bh-wr.txt`: the prestart never crosses
  the line (the ruler starts at it) and the search exhausts at y 5976.
- `tbeam` on `ruler-bh-wr.txt`: all states die at tick 671 (y -1464, the
  beam drifts to x 907 and falls). With `--cross-weight 1
  --cross-deadzone 150`, or `--reject-hurt`, it circles y -3100 for 3,000
  ticks.
- `stitch --refs refs-bh-wr.txt`: dies at the first pit, 338 ups at the
  line.
- Forcing jump mode 1 on every hop of the right-lane plan changes nothing
  except hop 8 (the ramp), where the later hops then die.

## The 18640 plan (bh-z-h15-o300)

The plan is faster than the 18.544 demo from y 11225 to the finish and
slower only in the first 3,225 units. Splits (ms from the start line):

| y | record | 18640 plan | gap |
|---|---|---|---|
| -1775 | 2386 | 2524 | 138 |
| 225 | 4135 | 4305 | 171 |
| 1225 | 4933 | 5120 | 187 |
| 3225 | 7000 | 7192 | 192 |
| 6225 | 9250 | 9440 | 189 |
| 11225 | 12256 | 12449 | 194 |
| 13225 | 13390 | 13551 | 161 |
| 16225 | 15010 | 15152 | 141 |
| 22225 | 18041 | 18146 | 104 |
| finish | 18544 | 18640 | 96 |

The middle and tail gained on the record: the plan was 192 ms behind at
y 3225 and 96 behind at the line, so it made up 96 ms over the last
20,000 units.

How it was made (all with `PUFFLING_RAMP_JUMP=1`):

1. The loop windup plan `bh-wb4-opt.tas` (18824's prefix) was cut at its
   y 8225 flight and searched on `ruler-bh-wr.txt` with the default fan,
   then `optim --time 150`: `bh-p-wr8225-o150.tas`, 18792.
2. A ruler was sampled from the L4 windup's own optimised plan
   (`bh-wl4b5-best-o300.tas`, 18832): `ruler-bh-l4o.txt`, 64 ms samples.
   That plan's opening reaches y -1775 at 2394 (8 ms behind the record)
   and its second half carries 1,845 to 2,140 ups, more than the record.
3. `bh-p-wr8225-o150` was cut at arc 8170 of that ruler (tick 2272,
   2462 3274, 1,384 ups) and searched with `--headings 15
   --heading-range 120`: 18728. The same cut with 31 headings at
   `--heading-range 150` gives 18720; 11, 21 and 41 headings land at
   19.0 to 19.5 s. The fan picks the basin.
4. `optim --time 300` took it to 18640. Two more seeds stop at the same
   18640, and the two other basins optimise to 18656, so this is a flat
   local optimum.

The gain is the ruler, not the search budget. A ruler sampled from a plan
that is itself fast in the second half makes the hop controller chase that
line. The record's own ruler from a cut at y 8225 gives 18792
(`bh-p-wr8225-o150`); the l4o ruler from a cut at y 3274 gives 18640.
Sampling a plan's own ruler and cutting at a landing is a cheap iteration:
a lattice is seconds, and `optim` pays for itself (104 ms on one seed,
64 on another).

Openings tried and rejected (all keep the L1 band-4 prefix):

| search | result |
|---|---|
| L4 gates `1380,-3920;1210,-4100;1310,-4520`, band 5, 730 ups at vz 72 | full lattice 19080, optim 19032 |
| L4 gates, band 6, 672 ups at vz 150 | 19240 (one slam) |
| L3 gates `1400,-3950;1200,-4150;1210,-4460;1310,-4500`, band 6, 685 | 19176 |
| L1 band 6 on `ruler-bh-n18792.txt`, 668 ups | 19264 |
| the L4 windup on the stitched ruler (record to y 3200, then the 18640 line) | 19080 and 19552 |
| cutting the L4 optimised plan at its y 3225, 4117 or 2755 landing on `ruler-bh-l4o.txt` | 19080 each |
| cutting the 18640 plan at arcs 7095 to 7900 (l4o ruler) | 19000 to 19528 |
| grafting its own tail rows after the L4 opening's y 3274 row | dies at y 4065 |

The faster crossing does not survive: `bh-hy-1279.tas` reaches y -1775 in
2355 (31 ms ahead of the record) and y 3225 in 7135, but its state there
carries 1,354 ups against 1,384 and every tail search from it lands at
19080. The 8170 cut is the only state that searches well, and the wider
fans at the same cut converge on it.

`--goal-box` did not terminate any run in this build, even with a box
around the cut state or the whole map: the hop roll ends on a takeoff,
not on a landing, so the grounded test never fires. Do not use it for a
partial stage on this map.

## Map

- No teleports, items or push pads. Start, three checkpoints, finish,
  twelve `trigger_hurt` (200 damage). The simulator kept only eight of
  them until the cap was raised (`SIM_MAX_HURTS`); hurts 8 to 10 are the
  floors under the last section (y 15999..24257, z -977..-927).
- Path 28,353 units start to finish. The record over that line needs
  1,540 ups average; the 21392 plan averages 1,325. The timer starts at
  576 ups.
- y 6144..15873 has two lanes. The left (x 900..1100) is a wavy runway,
  -416 up to -160 and back. Beside it, x 1200..1300 at -536 is hurt 7; the
  right lane (x 1900..2100) runs -416 down to -672 and back up, with a gap
  at y 12800. Floors at -776 are hurt 6.
- The left lane's up-ramps (normal 0 -0.29 0.96) at y 8764 and y 13971
  cost 283 and 110 ups: the runner meets the slope descending or rising
  too slowly, the clip removes the normal component, and at y 8764 three
  ground-friction ticks follow before the jump. Forcing jump mode 1 on
  every hop does not change the roll.

## Negative results

- `tbeam --ruler ruler-bull-highway-optim.txt --width 4096 --ahead 0.8
  --ahead-steps 8 --aim 600`: estimate 22.0 to 23.3 s from tick 1000 on;
  every state died at tick 2436 (y 14400) with no terminal.
- Lattice `--h-speed 2000 --max-cross 600 --time 120`: nav ruler
  (`--no-nav`) 22496 ms, platform ruler (`--no-nav`) 23560 ms, optim
  ruler with the nav heuristic 21936 ms. All slower than the optim ruler
  with `--no-nav`.
- Every search here saturates at 21.4 to 21.5 s. The 3 s gap is speed,
  not the search budget: the next step is the record's line (a demo to
  dump with `TAS_DUMP`) or a ruler down the right lane.
