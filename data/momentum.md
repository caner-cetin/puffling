# Momentum: segmented CPM route

User supplied `momentum.pk3` and
`momentum[mdf.cpm.tr]02.15.816(uN-DeaD!Enter.RU).dm_68`.
Map author `[TAC]:RASTA:`; BSP checksum -1800273774.
All map-derived files stay in `build/plans/momentum/` and `build/data/`.

## Completed baseline

**Engine 2:15.808, simulator 2:15.808. VALIDATION PASS: 17,256 matched
commands, zero divergent at tolerance 0.02.** The supplied 2:15.816 demo
is 8 ms slower; this is a segmented baseline, not a claim about the world
record. Peak horizontal speed 9,675.1 ups; all 25 landmarks completed.

- Plan: `build/plans/momentum/momentum-segmented-135808.tas`
- Native demo: `build/plans/momentum/TAS_Cansu-momentum-135808.dm_68`
- Gate: `build/plans/momentum/gate-full-lockstep/result.json`
- Interactive atlas: `build/plans/momentum/atlas.html`
- Ordered boundaries: `build/plans/momentum/segments.csv`
- Current receipt: `build/plans/momentum/progress.json`

Reproduce with the final clock/model flags:

```sh
PUFFLING_POWERUPS=1 PUFFLING_LOCKSTEP=1 PUFFLING_RENDERER=opengl \
  build/release/puffling gate --map build/data/momentum.bsp --map-name momentum \
  --plan build/plans/momentum/momentum-segmented-135808.tas \
  --work build/plans/momentum/gate-momentum-repeat --tolerance 0.02
```

## Survey

- Spawn `-31456 -31216 -14920`, yaw 0.
- Start model *1: x -31016..-30920, y -31472..-30920,
  z -15000..-14232. Finish model *7: x -29232..-28824,
  y -25696..-25616, z -10360..-9256.
- 263 platforms: 106 halls, 76 floors, 30 ramps, 26 catwalks,
  22 chutes, 3 ledges. Floors z -15000..-6672.
- 13 teleport nets, 13 destinations; no movers or hurt entities.
  `entities-raw.txt` retains every key; `survey.txt` has expanded trigger boxes.
- Five stations, each rocket launcher, quad, envirosuit and haste, wait 1,
  count 999. Twelve rocket-ammo items. The first pickup is at
  `-31104 -31216 -14928.875` after settling.
- The reference uses no teleport. These are recovery nets, not automatic
  splice boundaries on its route. Never splice movement states across an
  ordinary boundary; carry position, velocity, flags, inventory, timers,
  projectiles and the clock by replaying the accepted prefix.

## Reference

The native client prints **2:15.816**. The full snapshot trajectory has
9,047 states, 142.336 s including setup and tail, and 129 inferred rocket
fire events. Peak horizontal speed is about 9,675 ups. The route travels
about 490,000 units in 3D. It is a sustained quad-rocket run, not a
bunny-hop-only map.

`reference/defrag/trajectory-full.csv` includes weapon, ammo, health,
powerups and event sequence. `reference/defrag/tas-demo-entities.csv`
records the actual item rest positions. `segments.csv` and `segments.json`
map 25 ordered landmarks and their exact exit states; each has a separate
`segment-NN-ruler.txt`. These times are **demo-relative command timestamps**,
not DeFRaG timer splits. The start volume is overlapped repeatedly during
the opening climb; the exact timer anchor still requires measurement.
Do not subtract the first broad-phase start overlap and call it official time.

The intended procedure is sequential: search a short continuation from the
accepted prefix, replay the complete resulting prefix, engine-gate it,
retain the fastest useful exit state, then extend to the next landmark.
Use overlapping windows at corners so the entry does not sacrifice the exit.

## Prerequisite physics

`PUFFLING_POWERUPS=1` opts into the new powerup/rocket path. Legacy searches
remain on the original path. This flag is required for both search and gate.

- Timed quad, envirosuit and haste at every station, with respawn.
  Haste also sets the playerState powerup used by PM_Weapon, so rocket
  refire is 615 ms rather than the legacy 800 ms.
- Quad captures 300 splash damage at firing; G_Damage caps knockback at
  200, so point-blank impulse is 1,000 ups. Envirosuit protects against
  splash and fall damage while preserving knockback.
- CPM pickup upper z bound is **66**, not 36. Pinned QVM function 19138,
  instructions 19199..19241 selects 66 with pm_flags 0x8000. The existing
  `SIM_PMF_WATER` name is misleading: bg_slidemove_cpm.c already documents
  this as the CPM selector, and every dry reference state has the bit.
  The opt-in path sets it consistently; legacy flag behavior is unchanged.
- In the private gate, the first missile evaluation includes an 8 ms server
  frame beyond the 50 ms prestep. 58 ms reproduces the wall shot that the
  old 50 ms path delayed by one move. This is measured, not a general
  claim about every server timing configuration.
- Multiple in-flight rockets must coexist. A rocket not hitting a nearby
  wall cannot suppress later shots. Pending-projectile support is opt-in.

## Engine-verified baseline

`s01-seed.tas`: 811 plan moves, 6.488 s from first command.
`gate-s01-58/result.json`: **VALIDATION PASS**, 811 matched, zero divergent
moves at tolerance 0.02. Includes five quad shots and the opening climb.
This is a route seed, not an optimized time or a finished run.

The first 50 ms-prestep gate failed on the second rocket: csv row 312,
engine impact one move before the sim. With 58 ms, the full opening passes.
A fixedtime/lockstep experiment did not change that result and was removed.

## Local reproduction

```sh
PUFFLING_POWERUPS=1 PUFFLING_RENDERER=opengl build/release/puffling gate \
  --map build/data/momentum.bsp --map-name momentum \
  --plan build/plans/momentum/s01-seed.tas \
  --work build/plans/momentum/gate-s01-check --quick --tolerance 0.02
```

The reference-guided local controller prototype and its compiler are
`beamtrack.c` and `compile-tool.py` under the artifact directory. They
produce seed inputs, not records. Every generated continuation must still
pass the real engine before it replaces the incumbent.

## Sequential search log

- `s01-best.tas`, 6.488 s / 811 commands: second opening candidate,
  `gate-s01-best/result.json` passes at 0.02 with zero divergent moves.
  Peak speed 1,455.2 vs 1,194.6 for the first seed at the same cutoff.
  The stronger exit matters: extending the weaker opening missed the
  first long corridor; extending this one recovered the reference line.
- `s02-best.tas`, 21.000 s / 2,625 commands:
  `gate-s02-best/result.json` passes, all 2,625 matched, peak 4,116.4 ups.
- `s03-best.tas`, 41.224 s / 5,153 commands:
  `gate-s03-candidate/result.json` passes, all 5,153 matched,
  peak 5,601.8 ups. Exit `-26846.26 -27972.70 -14847.96`, 4,781.94 ups.
- `s04b-candidate.tas`, 62.280 s: route found but **not accepted** at
  0.02. One transient mismatch at CSV row 5230, shot at demo command
  time 41.832 s: engine vx -4585.78 vs sim -4585.82. Subsequent snapped
  states agree. Do not loosen the tolerance or call this prefix accepted.
- `s04-fine.tas`: a finer yaw grid recovers the reference more closely,
  but the engine gate rejects it (334 divergent rows, first at row 6578).
  Close reference tracking is not an engine validity certificate.
- `opening-fast.tas`: compressing the opening after the second shot by
  2% (80 ms) misses the upper exit. Rejected; the accepted opening stays.
- A 32-state local beam is needed for the reference-guided seed. A greedy
  single-state follower lands one frame early at 11.68 s, loses the wall
  landing window and cannot recover the south ramp. Jump masks must vary
  within a 16 ms snapshot interval, not hold one jump value for both ticks.
- Inferred shot times must use `floor((615 - weaponTime)/8)`, not round.
  The residual weapon cooldown can be negative when firing. Rounding put
  the 43.680 s shot at 43.672 s, before the weapon was ready, and lost it.
- A long stationary overlap test exposes the existing compare aligner's
  24-move resync limit (88 repeated stationary rows). Its reported failure
  is not yet a projectile-physics diagnosis. Use a moving test or inspect
  command-aligned states before drawing a conclusion.

The regular Unity suite passes (18 tests). With `PUFFLING_POWERUPS` unset,
`bh-n-t19500-opt.tas` still rolls out to its published 18,824 ms.

`s04-best.tas` is the accepted 62.280 s prefix (11 route landmarks).
It changes the 41.832 s shot's pitch by +3 degrees, then searches the
continuation again. `gate-s04-aim/result.json` passes: 7,785 matched,
zero divergent moves at the original 0.02 tolerance. `progress.json` and
`best-prefix.tas` point to the latest accepted prefix.

`gate-overlapping-rockets-moving/result.json` passes all 383 commands.
It fires one rocket along the room, then launches a second into the floor
while the first is still flying. This checks concurrent projectiles without
the stationary-state ambiguity in the earlier diagnostic.

The opt-in path also models the start trigger's 0.5 s rearm. The legacy
path starts only on its first touch; Momentum's opening keeps overlapping
the start volume during two rocket boosts. In the opt-in replay, start
move 350 is followed by re-triggers at 413 and 476 (504 ms intervals).
That places the timer anchor at plan command time 2.208 s, consistent
with the reference's first finish contact at 138.024 s and 135.816 s
printed time. Final engine time remains authoritative.

## Later handovers and finish candidate

- `s05-best.tas` / `gate-s05c-rooms/result.json`: **78.408 s**, 9,801
  matched commands, zero divergent moves at 0.02; 15 landmarks completed.
  Rocket pitch choices (bounded to the plan format's +/-89 degrees) are
  needed to control the vertical phase through the small rooms.
- `s06-best.tas` / `gate-s06b-candidate/result.json`: **97.056 s**,
  12,132 matched, zero divergent. The alternative `s06-candidate.tas`
  failed at CSV row 11250 in the 90 s high-speed turn, initially by 1 ups.
  An opt-in QVM-angle arithmetic experiment did not fix that mismatch;
  it was removed. It is not part of the final implementation.
- The valid 97.056 s exit was poor for the following hall: its last rocket
  was still flying and the horizontal velocity was wrong. Keeping it
  simply because it passed the gate lost seconds. The selected repair
  replays its accepted prefix only through **95.296 s**, uses fixed-angle
  pitch choices for the 95.936/97.056 s shots, and re-searches the halls.
- `s07-best.tas` / `gate-s07c/result.json`: **113.552 s**, all 14,194
  commands match at 0.02. This replaces the weak station exit and is the
  accepted prefix used for the final section.
- `full-seed-trimmed.tas` finishes in the simulator at **135,808 ms**,
  start move 476 / finish move 17,452. It includes four commands after the
  finish for a safe native recording tail. The full engine gate is
  `gate-full-seed/result.json`.

The controller prototype keeps 32 or 64 states per snapshot, chooses keys
and jump edges independently within each 16/24 ms demo interval, and can
solve for a blast point along the desired knockback direction. That last
choice is needed because copying view angles from a network-recorded demo
does not always reproduce its blast direction on the private fixed-step
runner. It produces actual inputs and preserves the replayed prefix;
it never places the runner at a reference state.

Additional negatives:

- Compressing the lower-hall reference by 1% lost the rocket cadence and
  stalled. `fast-halls.log` retains the measurements; do not use that plan.
- A lattice suffix from the last drop gives 136,152 ms (344 ms slower).
  It saturated after 12 expansions, so more time would not help.
- A later north-approach lattice suffix ties 135,808 ms and does not
  improve the incumbent. Both are under `finish-*-lattice.*`.

The complete candidate has 143 classified wall contacts, 150 ceiling
contacts, 2,424 floors, 911 steps and 1,563 grazes before finishing.
`full-seed-contacts.txt` retains each wall's normal, loss and landing timer.
This is the fast quad-rocket product: wall approaches provide firing
surfaces and the sloped end walls redirect the long hall traversals. It
is not a zero-wall-contact product; no clean-route budget was requested.

## Long-run clock determinism

The first assembled native replay failed at command ~8,566 (68.5 s),
inside the **byte-identical** prefix that had passed through 113.552 s.
The engine advanced a rocket on a different server frame. Retiming each
usercmd to 8 ms did not retime the world/projectile clock, so host scheduling
could put two server frames between commands. `gate-full-seed/` preserves
this failed run. It is not the accepted result.

`PUFFLING_LOCKSTEP=1` opts the private gate into `cl_tasLockstep 1`:

- Common drives one 8 ms game/server frame per client frame.
- TAS emits one command per frame, without a second wall-clock throttle.
- The VM still executes the actual CPM movement and missile code.
- The clock override requires a running local server, a nonempty TAS
  script, `net_enabled 0`, one client and `sv_usercmdStep 8`.
- Normal/default/remote game execution remains on the original path.

The opening passes both clock tests, 811/811 matched at 0.02. The full
clock-controlled gate is `gate-full-lockstep/result.json`. Every future
Momentum gate must use **both** `PUFFLING_POWERUPS=1` and
`PUFFLING_LOCKSTEP=1` (plus `PUFFLING_RENDERER=opengl` on this machine).
Gate results now record these opt-in model/clock features for provenance.

## Route search for the 1:52.128 world record (2026-11-28)

No world-record demo exists; the target is 1:52.128, 23.7 s under the
2:15.808 baseline.

- **The route is forced.** `build/plans/momentum/shortcut/airflood.c`
  floods player-box free space at 64 units, follows teleports, and runs a
  BFS start to finish. A stationary box overlapping a patch is not
  startsolid, so cells are also swept across along each axis; without that
  the flood slips behind the half-pipe patches at the hall ends and reports
  a false level-2-to-bottom drop. With patches handled, the shortest air
  path is about 465,000 units and the reference's remaining distance falls
  monotonically. The 23.7 s has to come from speed, not a skip.
- **Threaded trace race, fixed in `src/cm_trace_odfe.c`.** Each thread had
  its own `cmStamp`, but the brush and patch `checkcount` marks are shared,
  so two threads at the same counter value skipped each other's brushes.
  The progress beam walked through the north wall into solid. Each thread
  now owns one residue modulo 64. Engine-gated plans were never affected;
  multithreaded search results (dp, hop, rbeam) were.
- **Progress beam.** `build/plans/momentum/rbeam/rbeam.c` scores distance
  along the line plus clear-path speed, not distance to the reference
  state. Level 1 east from 97.056 s: 9.552 s to the east end vs 10.288 s
  for the reference segment (which also includes its turnaround), exit
  6,480 ups. `rbeam/gate-s19.log`: VALIDATION PASS, 13,326 matched, zero
  divergent at 0.02.
- At more than about 1,000 ups a rocket fired behind the runner cannot
  reach it, so only a shot that explodes in the 58 ms prestep pushes.
  A floor shot like that gives about 620 ups forward and 850 up, and the
  850 up costs about 2 s of airtime. Horizontal speed comes from the ramps,
  the curved end walls and the turnaround wall shots.

## Deleting time from the accepted route (2026-11-28)

Segment-by-segment re-tracking was not reliable through the wall boosts.
A velocity-weighted reference tracker (`resume-route-v`) held the south
ramp to 0.04 units with a velocity weight of 0.005-0.02, but segments 6-7
lost their boost: the optimized seam changes the rocket and weapon state,
and an open-loop re-synthesis cannot recover it. The chain reached a
400 ms offset through segment 5 and stopped.

The finish objective is safer. `scriptoptim` can mutate only one
segment's commands (`--from-tick`, `--to-tick`) and keep the course finish
as the objective, so every accepted candidate has already finished the
whole plan. A 40 s search on the upper return straight (segment 24,
commands 16314..17029) deleted 83 commands for 664 ms, segment 23 deleted
42 commands for 336 ms, and segment 2 deleted four more commands:

- Plan `build/plans/momentum/optimized-134776.tas`
- Engine and simulator **134,776 ms**
- `gate-134776/result.json`: VALIDATION PASS, 17,127 matched moves,
  zero divergent
- Demo `build/plans/momentum/TAS_Cansu-momentum-134776.dm_68`
- Earlier checkpoints `optimized-134808.tas`, `optimized-135112.tas`,
  `optimized-135144.tas` and their gates

The deletion pass found 1,032 ms in total. It will not close the
22,648 ms to 1:52.128. The plan covers about 490,000 units in 134.8 s,
about 3,630 ups average; 1:52.128 needs about 4,370 ups average.
Deleting commands recovers slack in the straights; it cannot add
17 percent average speed.

The progress beam's level-1 hall line is not a banked gain either. It
reaches the east edge at 9.552 s and 6,480 ups, while the reference's
10.288 s segment includes the fall down the east shaft. The 736 ms is
that fall. Tracking the fall from the beam exit at four widths and
weights leaves the level-2 entry 113 units and about 1,500 ups off, with
vx -139 instead of -1,633. The beam's edge state is 500 units lower than
the reference's, and the reference's wall reversal does not reproduce.

The next route work is the slow vertical sections, where the reference
runs at 900-1,800 ups: the opening climb, the second vertical climb, the
west shaft, the narrow rooms and the tall pillar. Those are 40 s of the
135, and a faster rocket line through them is where 22 s can come from.

## Shot-sequence beam (2026-11-28)

`build/plans/momentum/shotbeam.c` searches the fire tick, aim and keys
from an accepted prefix, scored by the distance to the next landmark and
the velocity toward it. It keeps the accepted line in the beam and stops
when a state enters the goal box at the required speed.

Results on the accepted 134,776 plan:

- opening last two boosts: 128 ticks vs 132, 32 ms, exit 1,451 ups
- second vertical climb: 874 ticks vs 875, 8 ms
- first narrow room: 516 ticks vs 522, 48 ms, exit vz -1,606
- second room climb: 446 ticks vs 480, 272 ms, exit velocity changed
- tall pillar: 603 ticks vs 636, 264 ms, exit vx -982, reversed

The gains total about 0.6 s, and the changed exit velocities mean the
next segment must be rebuilt for each one. They are not a path to the
22 s gap. The map's teleport destinations are recovery nets in the same
rooms and halls, not forward skips; the reference route uses none.


