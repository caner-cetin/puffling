# pornstar-sirpopalot

Surveyed 2026-11-29 from the user-supplied `pornstar-sirpopalot.pk3`.
The package's `.defi` names the map **strafewhoring**, author **Pornstar**,
style `run`, with both CPM and VQ3 support. This task uses CPM at 8 ms,
gravity 800, rules key `df19125-cpm-8ms-v1`.

## Current racing result

Engine-verified TAS completion: **13.184 s**, **0.144 s faster** than
 the user-supplied **13.328 s** world-record benchmark. This is a private
TAS result, not a claim of an unassisted leaderboard record.

- Plan: `build/plans/pornstar-sirpopalot/r4-safe-full.tas`.
- Demo: `build/plans/pornstar-sirpopalot/r4-safe-full-gate/defrag/demos/tas.dm_68`.
- Proof: `build/plans/pornstar-sirpopalot/r4-safe-full-gate/result.json`.
- Engine 13,184 ms; simulator 13,176 ms. The one 8 ms trigger-time
  difference is within the documented gate behavior. All 2,462 commands
  match, zero divergent moves, zero repeated rows, `VALIDATION PASS`.
- All six checkpoints crossed. 12 jumps, engine peak 1,632.1 ups.
- One timed wall contact at (-1295, 7837, -12), pm 0, removes 219 ups
  along the normal but only drops total horizontal speed 1493 -> 1477.
  One untimed prestart wall contact loses 189 ups. There are 799 floor
  contacts (mostly in the 815-command untimed windup), 6 steps and 48
  grazes. This is the fastest result; no clean-contact constraint was used.
- Ruler and CSV: `r4-safe-full-ruler.txt`, `r4-safe-full.csv` in the map's
  plans directory. Timed 3D distance approximately 16,008 units, simulated
  mean speed 1,215 ups.
- Convenience copies: `best.tas`, `best.tas.hops`, and
  `TAS_Cansu-pornstar-sirpopalot-13184.dm_68` in the map plans directory.
  The previous 13.744-second run remains in its original files.
- Archived under `build/plans/pornstar-sirpopalot/archive/` (archive times
  are simulator times, so this result is indexed at 13,176 ms).

The plan carries `PUFFLING_LOCKSTEP=1` and `PUFFLING_RAMP_JUMP=1` in its
header. Use `build/release/puffling gate` with OpenGL. The older engine-cm
binary does not enable the new lockstep clock.

```sh
PUFFLING_RENDERER=opengl build/release/puffling gate \
  --map build/data/pornstar-sirpopalot.bsp --map-name pornstar-sirpopalot \
  --plan build/plans/pornstar-sirpopalot/r4-safe-full.tas \
  --work build/plans/pornstar-sirpopalot/recheck-fast
```

### Route and checkpoint splits

Keep the initial gap in the air, pass checkpoints one and two on the
upper path, then go west and drop into the lower corridor. Cross
checkpoint three below the maze, turn north after falling below the
wall, and jump the ramp near x -4550 toward checkpoint four. Curve east
through checkpoint five and north through checkpoint six. The lower
route bypasses the glass maze and the haste/kill trap.

| checkpoint | approximate time (ms) | speed (ups) |
|---|---|---|
| 1 | 1792 | 802 |
| 2 | 3632 | 1000 |
| 3 | 5592 | 1180 |
| 4 | 7680 | 1288 |
| 5 | 9440 | 1389 |
| 6 | 11192 | 1487 |
| finish | 13184 | 1632 |

Checkpoint splits are player-box overlaps with the BSP model bounds in
the simulator CSV; the finish time is the engine timer.

### Racing search history

- `fast-v1.tas`: 17.544 s, engine pass. Lattice on the walking plan's own
  ruler immediately replaced ground movement with strafe jumps.
- `fast-v2.tas`: 17.304 s, engine pass.
- `fast-ramp-v1.tas`: 15.528 s, engine pass. `racing-line.txt` shortens the
  lower route, and `PUFFLING_RAMP_JUMP=1` avoids riding the ramp.
- `fast-suffix-v1.tas`: 15.312 s, engine pass.
- `fast-line-v2.tas`: 15.072 s, engine pass. `racing-line-v2.txt` delays
  the north turn until the runner falls below the south wall; zero slams.
- `fast-loop-v1.tas`: 14.784 s, engine pass. Windup gates
  `-150,-560;-64,-610;30,-560;-64,-480`, 750 ticks, width 256, give a
  488.5-ups crossing at tick 46, vz 210, heading 94 degrees. The 140-unit
  gate radius means these gates guide a circle jump rather than a lap.
- `fast-loop-suffix.tas`: 14.160 s, engine pass. Search from grounded
  tick 1033 of the loop plan, on its own ruler, time 15, headings 21,
  bucket 0.5, h-speed 2600, no nav, cut-step 1000000; reopt improves
  14.248 to 14.160 s.
- `fast-look650.tas`: 14.384 s in sim, not gated because slower than the
  verified best. Same windup and racing-line-v2, lookahead 650.
- `fast-ramp-v2.tas`: wider 31-heading/both-side search on the 15.528
  plan's ruler worsens to 16.312 s; do not repeat unchanged.
- `fast-windup-v1`: grounded handover to (-64,-460) fails and falls back
  to an unusable 95.9-ups crossing; no solution.
- `fast-ramp-optim2`: optimizer accepted an invalid zero-ms/zero-hop
  candidate after 2,176 tries. Do not trust its output. No source changes
  were made to fix this unrelated in-progress optimizer.
- Scratch no-nav tbeam helpers in the ignored `helpers/` directory use
  existing simulation objects, without editing tracked source. Width
  4096 followed a good middle line but never finished (stuck outside the
  finish x-range); width 1024/end-arc trial lost every state at tick
  1048. Both are negative results, not plans to publish or repeat.

## Local artifacts

- BSP: `build/data/pornstar-sirpopalot.bsp`, checksum -808482453.
- Original package copied into ignored `gamedata/movement/current/defrag/`.
- Survey, entity lump, platform JSON/report, floor pictures, trial ruler,
  search logs and plans: `build/plans/pornstar-sirpopalot/`.
- Partial plan: `frontier.tas`; engine gate: `frontier-gate/result.json`.

## Map structure

Spawn (-64, -560, 152), yaw 90. Start bounds x -349..205,
y -413..-407, z -433..401. Finish bounds x -1345..-959,
y 10751..10881, z -73..321. Six checkpoint triggers; no teleports,
push pads, movers or weapons. One haste pickup at (-2848, 3328, -288)
inside a trap: trigger_multiple *1 activates target_kill and target_print.
Do not route through that pickup just to gain haste.

Checkpoint inline-model bounds (raw BSP model bounds, before the engine's
one-unit expansion):

| model | x | y | z |
|---|---|---|---|
| *3 | -720..-56 | 696..712 | -104..504 |
| *4 | -1680..-952 | 1976..2056 | -104..504 |
| *5 | -3472..-3384 | 2680..3520 | -360..504 |
| *6 | -4928..-3776 | 4600..4688 | -128..448 |
| *8 | -3336..-3248 | 6144..7488 | -320..576 |
| *9 | -1792..-448 | 7664..7752 | -320..576 |

Hurt model *10 covers x -383..323, y -708..703, z -372..-181.
Hurt model *11 covers x -3967..-189, y 5948..7551,
z -436..-181. Both have dmg 200. There are 133 platforms in 123 walk
regions. Platform counts include roofs and outlying floors, not just the
intended course. The restricted-height `floors.png` is more useful than
`top.png`, which includes the roof.

## Initial partial result (superseded)

The map loads and runs in the native oDFe/DeFRaG engine.
The one-second load test and the partial route both return
`VALIDATION PASS` with zero divergent moves.

The partial plan has 1,135 commands (9.080 seconds of inputs), 12 jumps
in the engine, and engine peak speed 953.7 ups. It ends alive near
(-2736.88, 3232.88, 58.26), speed 17.20. It does **not** finish;
there is no certified completion time. Rollout's 1,335 moves / 10.680 s
includes the initial 200 settle moves. Three wall contacts, all pm 0:
move 1049 loses 393 ups, move 1096 loses 713, move 1188 loses 619.

Reproduce the partial engine check:

```sh
DYLD_LIBRARY_PATH=/opt/homebrew/lib \
VK_ICD_FILENAMES=/opt/homebrew/etc/vulkan/icd.d/MoltenVK_icd.json \
build/engine-cm/puffling gate \
  --map build/data/pornstar-sirpopalot.bsp --map-name pornstar-sirpopalot \
  --plan build/plans/pornstar-sirpopalot/frontier.tas --quick \
  --work build/plans/pornstar-sirpopalot/recheck
```

## Negative results and next work

- Auto ruler, including `--loose`: no route, closest (-24, 648), finish
  offset 10,230 units. Nav also reports finish unreachable from spawn.
- Platform route: 23,442 expansions, no route. Closest (-47, 687, -320),
  755 ups. These methods fall to the low corridor at the opening.
- Hand sketch `manual.txt` with default prestart: only one expansion;
  prestart crosses at (-73, -426), 383.6 ups, but cannot continue.
- `--no-prestart --no-nav --h-speed 2000 --bucket 0.5 --headings 21`
  gets over the opening. Two 15-second searches reach the same frontier,
  ruler arc 6,493 / 18,920. The second uses
  `PUFFLING_LATTICE_FRONTIER=1` to retain the partial plan. Stop repeating
  this configuration; the trial ruler needs collision-level correction
  around x -2737, y 3200..3300. Its remaining points are unverified.
- Width-4096 tbeam trial was interrupted: its nav heuristic kept states
  near spawn, estimate 0.004 s through tick 201. Do not repeat this beam
  unchanged; the disconnected nav field needs to be handled first.

The original next step was to inspect the wall/catwalk geometry at the stalled corner, correct
the ruler, and search from a real prefix before the wall losses. Gate
each additional section. A full run must touch the checkpoint chain and
produce an engine finish print; the quick gate is only partial validation.

## Final optimization results

- `fast-loop-wide.tas`: engine 14.624 s, sim 14.616 s, zero divergent
  commands (one 8 ms trigger-time difference). Larger windup gates
  `-320,-600;160,-600;-64,-450`, 900 ticks, width 512, look 650. Crosses
  after 815 commands at 547.1 ups, vz 84, heading 91 degrees. Its timed
  495-ups wall loss at checkpoint two made the initial full plan slower.
- `fast-wide-suffix.tas`: **engine and sim 13.744 s**. Keep that stronger
  windup and the prefix through grounded tick 1454 (position -1474.55,
  1770.11, 7.10; speed 933.73 ups). Search the verified 14.160 plan's own
  ruler, look 420, headings 21, bucket 0.5, time 15, h-speed 2600,
  no nav, cut-step 1000000, archive auto. Reopt improves 13.776 to
  13.744. Gate: all 2,533 commands match, no repeated rows, full official
  timer finish, `VALIDATION PASS`. No timed wall contacts.
- `fast-merge-v1.tas`: earlier cut of the 14.160 plan with look 650 gives
  14.264 s; 11 archive merge replays improve nothing. Not gated because
  slower than the already verified best.
- Neither beam trial produced a full route; the current best is entirely
  lattice/analytic-hop generated from the map and its own prior plans.
- The 13.328 s world-record figure is supplied by the user; no claim of
  beating it or independently verifying the leaderboard is made.

## Further optimization: 13.744 -> 13.184 engine seconds

### Optimizer correction

In `src/optim.c`, growing the hop array with `realloc` could leave
`ctx.genes` pointing to the freed allocation during the immediate cache
rebuild. Refresh that pointer before the rebuild. This preserves the
movement code and fixes the invalid zero-time candidates seen earlier.
The release build and all 19 Unity tests pass. The formerly failing
`fast-ramp-v1` optimization now completes 8,192 trials / 64 rounds and
writes a valid 15.168-second simulated plan instead of the earlier
zero-hop result. Original plan/fixture bytes were preserved.

### Verified gains

- `r1-mid.tas`: 13.624 s engine, zero divergent moves. Search from tick
  1843 of the 13.744 plan on its own ruler, look 420, headings 21,
  bucket 0.5, 15 s, no nav, h-speed 2600, archive auto.
- `r1-optim.tas`: 13.608 s engine. 30 s, batch 128, seed 1 from the
  13.744 plan, using the corrected optimizer.
- `r2-mid-optim.tas`: 13.472 s engine / 13.464 s sim. Optimize r1-mid
  for 30 s, batch 128, seed 19. This improves the ramp/turn continuation.
- `r4-early-safe.tas`: partial prefix, all 1,254 commands engine-gated
  with zero divergences. Optimize the early section of `fast-loop-wide`
  for progress at move 1454, cross-track limit 400, floor depth 100,
  max drop 64, 20 s, batch 128, seed 31. At the same elapsed time, the
  runner reaches (-1419.003, 1859.934, 102.457), velocity (-325, 940,
  188), speed 994.6, versus the old prefix's 933.7 ups. Progress rises
  from ruler arc 2798.5 to 2857.0. The actual airborne prefix is retained.
- `r4-safe-full.tas`: **13.184 s engine / 13.176 s sim**. Continue that
  verified airborne prefix on `r2-mid-optim-ruler.txt`, cut-from 2886.9,
  cut-air, cut-step 1000000, no nav, h-speed 2600, look 420, 20 s,
  headings 21, bucket 0.5, archive auto. The cut is actual move 1454.
  Search finds 13.208 s, reopt 13.176 s; engine confirms the complete
  course with the documented one-tick trigger-time difference.

### Negative results and tool constraints

- r1-tail look 650: 13.752 s; r2-gap look 650: 13.576 s; both slower
  than later verified candidates.
- r2-optim-alternative: 58,880 trials give no time improvement from
  13.608. r3-optim with skims: 112,640 trials give no improvement from
  13.464. r3-script-tail: 43,118 tries and 2,595 neutral moves give no
  time improvement. Stop repeating these continuations unchanged.
- r1-script-early: 19,289 full-run mutations give no improvement;
  optimizing early progress separately provides a useful gradient.
- r3-fine (single-hop edges and bucket 0.35): 13.784 s, worse.
- r4-early-progress with max-drop 400/floor-depth 500 reaches z -222
  beneath checkpoint two, which it misses. Its movement matches the
  engine but it is rejected as a course prefix. Tighten max-drop to 64.
- Initial progress cross limit 150 rejects the seed. 400 includes the
  actual placed route; max-drop is the necessary height constraint.
- `--cut-tick` requires a grounded state even alongside `--cut-air` in
  the current CLI. For this airborne handover use `--cut-from 2886.9
  --cut-air` on the exact ruler above; the resulting root is move 1454.
- An early checkpoint-two script goal at exit yaw 130 / 900 ups is not
  reached by the seed. Correct yaw 110 yields the same 3.768-second
  goal time after 65,123 tries, without a useful speed gain.

SQL diagnostic: `tools/sql.sh slowest
csv=build/plans/pornstar-sirpopalot/r2-mid-optim.csv step=1500 top=12`
reported the first 1500 units at 692 ups and the next at 880 ups, versus
1211+ later in the run. This motivated the early-prefix optimization.
Full output is `r2-slowest.txt` in the map plans directory.

## Vertical Shorts capture

Requested by the user, recorded from the verified 13.184 s demo.

- Final: `build/capture/exports/pornstar-sirpopalot-13.184-vertical-shorts.mp4`.
- 1080x1920, 60 fps, H.264 about 25 Mbps, stereo AAC game audio.
- Duration 14.183 s. Native AVFoundation passthrough trim starts at source
  frame 427 (0.4 s before the timer starts) and keeps 851 frames, including
  0.6 s after the finish. The complete 21.7 s capture is retained.
- Full capture: `build/capture/run-KXwJUB/defrag/videos/TAS_Cansu-pornstar-sirpopalot-13184.mp4`.
- First person, FOV 80, followed/smoothed camera, railgun, MSAA 4,
  clean.look, no supersampling/HDR. Full overlay: timer, speed, mouse,
  WASD/jump, spatial progress, minimap, speed sparkline.
- QA: AVFoundation decoded four portrait frames; middle and final images
  visually inspected. Final timer reads 0:13.184. Audio RMS 0.1596,
  peak 0.9443; stereo audio present and non-silent. ffprobe confirms
  1080x1920, constant 60 fps, H.264/AAC. Metadata and sampled PNGs are in
  `build/capture/qa-pornstar-sirpopalot/`.
- The pipe capture wrapper checked for its output before the encoder had
  finalized it and printed an error. The encoder then finished normally;
  the resulting master and trimmed files were independently decoded and
  verified. No recapture was needed.

Capture command:

```sh
build/capture/bin/movement-capture \
  build/plans/pornstar-sirpopalot/TAS_Cansu-pornstar-sirpopalot-13184.dm_68 \
  --vertical --overlay --sparkline \
  --route build/plans/pornstar-sirpopalot/r4-safe-full-ruler.txt --run-ms 13184
```

## White floor diagnosis and capture comparison

The white area around Shorts seconds 5-8 is a map fog volume, not absent
floor textures. The lower floor surfaces use the packaged
`textures/eq2/eq2_trim_void` image at z -320; the fog's upper boundary is
z -304. Its stock material is `textures/sfx/fog_timctf1`. The lower route
passes close to/through this volume, masking floor detail.

The first capture used OpenArena/Q3MIN fallback shaders. The original
Quake 3 definition is gray/lavender RGB (.729, .729, .780), opaque depth
464; an OpenArena replacement uses (.7, .7, .72), depth 300. Repeating
with the original baseq3 packs still produced the white area, ruling out
missing stock textures as the cause. The original-assets comparison is
`build/capture/exports/pornstar-sirpopalot-13.184-vertical-original-assets.mp4`,
from `build/capture/run-SDk3qI`.

The capture driver now prefers existing local `current/baseq3/pak0.pk3`
assets, matching the gate, and retains its OpenArena fallback otherwise.
The driver rebuilt successfully; the real capture exercises the new
selection. No original game data was overwritten.

A display-only comparison increases this fog's depth from 464 to 8192,
revealing the floor pattern and removing the bright white wash. This is
an intentional visual adjustment, not the stock map appearance. It uses
an isolated `zzzz-capture-fog-visibility.pk3` under
`build/capture/fog-comparison-data/current/defrag/`; the source BSP,
original map PK3, demo, physics and timing are unchanged.

- Lighter-fog Shorts: `build/capture/exports/pornstar-sirpopalot-13.184-vertical-clear-fog.mp4`.
- Source capture: `build/capture/run-nB7JFt`.
- QA: `build/capture/qa-pornstar-sirpopalot-clear-fog/`.
- Same 1080x1920 at 60 fps, H.264, stereo AAC, 14.183 s cut, full overlay,
  and frozen 13.184 finish. Middle-frame comparison confirms the white
  wash is gone and underlying floor detail is visible. Audio RMS 0.1596,
  peak 0.9443. Original and adjusted captures are both retained.
