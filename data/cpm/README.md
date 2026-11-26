# CPM movement in puffling

CPM is `df_promode 1`, and it is the only movement code in puffling. It runs
at the community **8 ms** tick (125 fps, `pmove_msec 8`, `sv_usercmdStep 8`,
rules key `df19125-cpm-8ms-v1`), the tick of the 25.904 cpm_1 record and the
cpma3x demos. The gravity-750 variant of the demo's server uses
`df19125-cpm-8ms-g750-v1`. The 32 ms material below is historical.

CPM is CPMA's air control and double jump on top of the movement tick.
The pmove is `Pmove` in `src/bg_pmove_cpm.c`; it uses the standard
bg_pmove.c symbol names because it is the only pmove the simulator links.
The source is a copy in puffling, next to the vendored oDFe engine.

Every command runs CPM:

    puffling rollout build/data/cpm_1.bsp plan.tas
    puffling compare  build/data/cpm_1.bsp plan.tas engine-tas-inputs.csv
    puffling gate --course tatmt-s1 --plan plan.tas

There is no physics flag and no `PUFFLING_PHYSICS`. `simStep` always calls
`Pmove`.

## The collision trace

The replay engine is the vendored oDFe (the Quake3e fork), and its collision
model computes box and tree plane tests in double precision. At a
ramp/ledge seam a float trace picks a different plane even when both report
the same end point, and the CPM plans on the rusher maps run along those
seams. Both builds link the oDFe trace through `src/cm_trace_odfe.c`:

| binary | trace | use |
|---|---|---|
| `build/release/puffling` | `src/cm_trace_odfe.c`, oDFe double | searches and rollouts |
| `build/engine-cm/puffling` | the same trace | gates |

Build the gate binary once from this directory:

    cmake -S . -B build/engine-cm -DCMAKE_BUILD_TYPE=Release
    cmake --build build/engine-cm

`just tas-gate` builds it when needed. The gate commands below use
`build/engine-cm/puffling`, which links the trace the replay client runs.

The 499-state `df_cpma3x-4` frontier plan matches 499 of 499 under
`build/engine-cm`. The older float build matched 390 of 499; that build is
historical and no longer part of the tree. The seam and the exact float and
double trace numbers are in `qvm-slide-rule.md`.

## Water movement

DeFRaG keeps id's water branches, and the CPM pmove ports them unchanged:

- `PM_SetWaterLevel` samples the player's feet, waist and eye points
  against `MASK_WATER` and sets `waterlevel` 1 to 3 and `watertype`.
- `PM_WaterMove` applies water friction (1 per level), caps the wish
  speed at `ps.speed * pm_swimScale` (0.5), accelerates with
  `pm_wateraccelerate` (4), keeps speed along a ground plane, and slides.
- `PM_CheckWaterJump` runs at `waterlevel` 2 with no `pm_time`: a solid
  point 30 units ahead at +4 and a clear point 16 above it start the
  jump, which sets the horizontal velocity to 200 along the view and
  `velocity[2]` to 350, with `PMF_TIME_WATERJUMP` and 2000 ms of
  `pm_time`.
- `PM_WaterJumpMove` flies with no control, subtracts gravity, and ends
  the jump when the vertical speed turns negative.
- `PM_WalkMove` sends `waterlevel > 2` with forward into the ground into
  `PM_WaterMove`, clamps the walk speed by the wade scale, and uses water
  friction for any `waterlevel`.
- The DeFRaG water state is `pm_flags` 0x8000; the cpma3x-5 demo dump
  carries it on every water snapshot. `simPlayer` now keeps
  `waterlevel`/`watertype` from the pmove, sets that flag, and the hop,
  lattice and tick-beam keys include both the water level and
  `PMF_TIME_WATERJUMP`, so a swimmer and the same state in air are not
  merged.

The outside descriptions are the kz-rush "Water physics" page
(<https://kz-rush.ru/en/page/water-physics>) and the q3df physics
document (<https://github.com/Jelvan1/q3df-doc>), which lists air,
water and flight sections. The id `bg_pmove.c` water functions are the
code the DeFRaG QVM inherits.

## Sources and constants

The port follows the CPMA physics development notes, not memory:

- `cpm1_dev_docs.zip`, archived at
  <https://web.archive.org/web/2010/http://games.linuxdude.com/tamaps/archive/cpm1_dev_docs.zip>:
  `bg_promode.c` has `CPM_UpdateSettings` and `CPM_PM_Aircontrol`;
  `step2.txt` has the double jump, the air-control call site and the
  air-strafe clamp.
- q3df.org, "Groundboosting in the code"
  (<https://q3df.org/wiki?p=8>): a decompile of the DeFRaG QVM found
  `pm_accelerate = 15.0f`; the friction block still uses `pm_friction`.
- q3df.org Glossar (<https://www.q3df.org/wiki?p=3>) and the
  Defrag Racing glossary (<https://defrag.racing/wiki/glossary>):
  `df_promode` selects CPM; a double jump is a jump from a step or low
  ramp within 400 ms of the last jump; ramping is the 0-18 unit step-up;
  skimming is the wall-preserving window after a jump; the overbounce
  categories are HOB, VOB, DOB, ZWOB, SDOB; a circle jump can reach
  450+ ups; the half-beat is a strafe sub-technique at 1000+ ups; trimping
  is a CPM ramp-end jump.
- CPMA's 1.50 changelog (<https://www.playmorepromode.com/docs/cpma-150-changelog>)
  and the 1.48 CQ3 crouch-sliding thread
  (<https://www.esreality.com/post/1855606/cpma-1-48-cq3-crouchsliding/>):
  crouch sliding belongs to CQ3/DEV gameplay, not to the CPM gameplay.
- Ratmod `ratoa_gamecode` (`code/game/bg_pmove.c`, `MOVEMENT_CPM_DEFRAG`)
  and OpenQuake3/defrag (`src/game/sgame/phy/q3a.c`, `cpm_init`) are the
  cross-checks for the same constants and for the additive jump.

The port uses:

| value | CPM |
|---|---|
| ground accelerate | 15 |
| ground friction | 6 |
| air accelerate | 1 |
| air-strafe accelerate / wishspeed | 70 / 30 |
| air-stop accelerate | 2.5 |
| air control | 150, `k = 32 * 150 * dot^2 * frametime` |
| jump velocity | 270, added while already rising, otherwise set |
| double jump | +100 while the 400 ms timer is positive |
| timer | set to 400 on every jump, reduced by `pml.msec` each move |
| velocity | `trap_SnapVector` after every move, as VQ3 |

DeFRaG keeps VQ3's ground friction of 6, not CPMA's 8. The 21.904 biotrix
demo settles it: at full ground speed the 8 ms snapshots lose exactly
4.8% of horizontal speed per command (`1 - 6*0.008 = 0.952`), and the
simulator's engine gate then matches the native run. The demo is 8 ms
behaviour evidence only; the 32 ms plans and gates below are historical.

The double jump is additive. A jump while `velocity[2] > 0` adds 270,
then the open 400 ms window adds another 100. The biotrix demo jumps from
a step at vz 263 to 627, which is the same 263 + 270 + 100 less gravity.

## Tech matrix

Status means: **implemented** is in `Pmove` and gated at 8 ms;
**emergent** comes from shared engine code or from combining implemented
pieces; **unproven** is present but has no gate yet; **absent** is not in
the DeFRaG `df_promode 1` pmove, so implementing it would diverge from
the engine; **out of scope** cannot occur in a solo 8 ms run. The gate
column names the 32 ms plans. The Unity suite encodes the 8 ms cases in
C; the `-8ms` fixture plans under `fixtures/cpm/` reproduce four of them
with the engine gate.

| technique | source | engine behaviour | sim status | gate | action |
|---|---|---|---|---|---|
| ground acceleration | CPMA `step2.txt`, `CPM_UpdateSettings` (15) | 15 | implemented | `ground-accel.tas`, 40 matched | none |
| ground friction | CPMA sets 8; DeFRaG keeps 6 (21.904 demo) | 6, skipped on slick and knockback | implemented | `ground-accel.tas` and every run | keep 6 |
| air acceleration | CPMA `step2.txt` (1) | 1 | implemented | `air-control.tas`, 51 matched | none |
| air control | CPMA `CPM_PM_Aircontrol` (150, `32*150*dot^2*dt`) | only forward or back held | implemented | `air-control.tas`, 51 matched | none |
| air-strafe clamp | CPMA `step2.txt` (70 accel, 30 wishspeed) | side strafe only | implemented | `strafe-side.tas` 41, `strafe-diagonal.tas` 51 | none |
| air stop | CPMA `step2.txt` (2.5) | wishdir opposes velocity | implemented | `air-stop.tas`, 52 matched, 320 to 60 in 10 ticks | none |
| jump | CPMA / DeFRaG `JUMP_VELOCITY 270` | 270, no jump while `PMF_JUMP_HELD` | implemented | every plan; `double-jump.tas` | none |
| additive jump, ramp jump, trimp | CPMA 1.5 `pm_rampjump`; DeFRaG QVM launch; Defrag Racing (trimping) | adds 270 while rising | implemented | `ramp-jump.tas`, 62 matched, engine vz 372 from the 43 degree ramp | none |
| double jump (400 ms) | CPMA `step2.txt` (`STAT_JUMPTIME 400`, +100) | +100 when the timer is positive, reset on every jump | implemented | `double-jump.tas`, 64 matched, engine vz 438 | none |
| air double jump | CPMA 1.5x gameplay, not the `step2.txt` patch | `PM_CheckJump` is called only from `PM_WalkMove`; a press in the air does nothing | absent | `midair-jump-probe.tas`, 37 matched, engine jumps 1 | none; do not implement |
| chained double jumps | CPMA `step2.txt` timer reset; CPMA guide (stairs) | same timer, no chain limit | unproven | none; the ramp's airtime is over 400 ms and the s1 plan has no double jump | a step-staircase micro-plan on a map with 0-18 unit steps; cpm_1 has none (see "The two-hop line, measured") |
| crouch and double jump | crouch box is VQ3 `PM_CheckDuck`; the jump never reads `PMF_DUCKED` | no interaction | unproven | none | none; a combination, not a physics rule |
| circle jump | q3df Glossar, Defrag Racing (450+ ups) | ground turn plus jump | emergent | `circle-jump.tas`, 41 matched, 337.2 ups takeoff | none |
| strafe jump | q3df Glossar, Defrag Racing (single, double, half beat) | air accel plus the per-axis bug | emergent | the strafe micro-tests and every full run | none |
| half-beat | Defrag Racing (1000+ ups, acceleration zones overlap) | side strafe with a view turn | emergent | `half-beat.tas`, 65 matched, 377 sim / 384 telemetry | none |
| wall strafe | q3df Glossar (a strafe against a wall) | tangential speed survives the clip | emergent | none | a wall-contact micro-plan if a route needs it |
| ramping, step-up | q3df Glossar (0-18 units), Defrag Racing | `PM_StepSlideMove` lifts up to 18 units | emergent | block threshold experiment below; step contacts in the full runs | none |
| overbounce | q3df Glossar (HOB, VOB, DOB, ZWOB), Defrag Racing | `PM_StepSlideMove` / `PM_WalkMove` redirect | emergent | `puffling ob`: VQ3 and CPM both reflect at 15 and 60 units at the Stone Halls point | none; engine code, frame dependent |
| skim (`PMF_TIME_LAND`) | q3df Glossar, Defrag Racing | a hard landing keeps `primal_velocity` for 250 ms, so a wall clip is undone | emergent, partly proven | `hop.c` has `HOP_JUMP_SKIM` and tbeam prices the window; no standalone gate | a wall micro-plan if a route needs it |
| crouch slide | CPMA 1.48 CQ3/DEV, reset to CPM in 1.50; not in `step2.txt` | no; the duck clamp drops 320 to 80 | absent | `crouch-slide-probe.tas`, 61 matched, engine 320 to 80 | none; do not implement |
| wall jump | CPMA 1.5x gameplay, not the 1.0 notes or DeFRaG | no z boost at the cpm_1 block face | absent | `wall-jump-probe.tas`, 15 matched, no z boost | none; do not implement |
| high wall jump | Defrag Racing (100-125 unit ledges, 75/125 fps) | VQ3 jump-height timing, not a wall contact | out of scope | none | none; 32 ms does not reproduce 75/125 fps jump heights |
| weapon knockback, rocket | CPMA `step2.txt` (self rocket is VQ3's 24, others 40) | VQ3 `G_RadiusDamage` | implemented in the sim | no RL course gate yet | a df_vq3x-5 rocket-jump gate if a route needs it |
| groundboost | q3df "Groundboosting in the code", Defrag Racing | no ground friction while `PMF_TIME_KNOCKBACK` runs | emergent | none; the sim rocket sets the flag | a weapon micro-plan on df_vq3x-5 if needed |
| water, flight, grapple | CPMA notes leave these branches alone | VQ3 | out of scope | none | none; cpm_1 has no water or powerups |
| player collision | CPMA is a multiplayer mod; a solo course has one runner | player-vs-player | out of scope | none | none |
| CPM triggers (teleport, push) | id qagame, inherited by DeFRaG | `trigger_teleport` and `trigger_push` | implemented in the sim | the marathon pad plans; cpm_1 has none | none |
| velocity snapping | q3df Glossar | `trap_SnapVector` after every move | implemented | every compare is per move; the planner samples snap yaws | none |
| planner action model | QVM `PM_AirMove`, `CPM_PM_Aircontrol`, `PM_Accelerate` | 30/70 side strafe, accel 1 at `ps.speed` diagonal, 150 air control | implemented in `cpmact.c`; measured by `puffling yaw` | `puffling yaw`: the side and diagonal laws leave the pmove's own max snapped speed | none |
| per-tick follower | the demo line is a state trajectory | the pmove is inverted one 8 ms step at a time | implemented (`puffling follow`), exact state handover; snap-fragile and low-speed clamp-boundary moves are priced out; a lateral correction (0.5 s, 8-unit deadzone) closes sideways drift | lower hall 0 failures (mean 15.1), end 16273.4 1274.4 61.1 v 1414 314 132; prefix 0 failures (mean 8.1), end 2415.5 843.3 46.6 v 1017 524, the block's 1018 525 | the prefix ends 4.4 low in z (the block step); a 120/200-tick terminal beam that covers the takeoff still ends 46.589; the lower from the N=120 beam's end (2413.6 843.0) is clean (1363 ticks, end 1415 313 168); the return falls at the gap |
| demo-server gate variant | the demo's arcs fit g_gravity 750; the QVM's df_promode sets 800 | 8 ms snap makes both 6 ups/tick, so the arcs barely differ | `gate --gravity 750`, rules `df19125-cpm-8ms-g750-v1`, devmap + post-init set + respawn, Vulkan no-present, `com_maxfpsUnfocused 125` | jump plan 41/41 matched; the N=120 beam chain 5232 moves, 5232 matched, 0 divergent, VALIDATION PASS; engine 45.7 s, demo 5440 packets; the earlier 778-prefix chain still 6275/6275 | the route does not finish: the ramp fails first at tick 1 and exits 11 high/16 fast, the return fails at tick 700 |

The two absent rows are the important negative results. CPMA 1.5x has a
wall jump in some gameplays and CQ3/DEV has a crouch slide, but the
pinned DeFRaG 1.91.25 `df_promode 1` QVM does neither. Both probes run
the real engine with `df_promode 1` at 32 ms and match the simulator move
for move, so adding either to the CPM pmove would break every gate.

## Micro-tests

`just tas-test` runs the Unity suite in `puffling/test/`. It builds every
input in memory and reads no plan or map. The four 8 ms plans under
`fixtures/cpm/` are kept for the manual gates: `ground-accel.tas`,
`air-control-8ms.tas`, `strafe-side-8ms.tas` and `haste-pickup-8ms.tas`.
The 32 ms gates below are historical engine evidence. They run the plan in
the simulator and in the native client with `df_promode 1`, `pmove_fixed 1`,
`pmove_msec 32` and `sv_usercmdStep 32`.

    ./build/engine-cm/puffling gate --course tatmt-s1 --plan fixtures/cpm/ground-accel.tas --quick --work /tmp/cpm-ground
    ./build/engine-cm/puffling gate --course tatmt-s1 --plan build/data/cpm/air-control.tas --quick --work /tmp/cpm-air
    ./build/engine-cm/puffling gate --course tatmt-s1 --plan build/data/cpm/strafe-side.tas --quick --work /tmp/cpm-side
    ./build/engine-cm/puffling gate --course tatmt-s1 --plan build/data/cpm/strafe-diagonal.tas --quick --work /tmp/cpm-diag
    PUFFLING_NO_SETTLE=1 ./build/engine-cm/puffling gate --map build/data/cpm_1.bsp --map-name cpm_1 \
      --place --tolerance 0.15 --plan build/data/cpm/double-jump.tas --quick --work /tmp/cpm-dj

The newer tests run on cpm_1's flat floor or its 43 degree ramp. They all
start from a plan `spawn` row, so the gate writes it as `placeplayer` and
runs `devmap`:

    PUFFLING_NO_SETTLE=1 ./build/engine-cm/puffling gate --map build/data/cpm_1.bsp --map-name cpm_1 \
      --place --tolerance 0.15 --plan build/data/cpm/air-stop.tas --quick --work /tmp/cpm-air-stop
    PUFFLING_NO_SETTLE=1 ./build/engine-cm/puffling gate --map build/data/cpm_1.bsp --map-name cpm_1 \
      --place --tolerance 0.15 --plan build/data/cpm/half-beat.tas --quick --work /tmp/cpm-half-beat
    PUFFLING_NO_SETTLE=1 ./build/engine-cm/puffling gate --map build/data/cpm_1.bsp --map-name cpm_1 \
      --place --tolerance 0.15 --plan build/data/cpm/circle-jump.tas --quick --work /tmp/cpm-circle
    PUFFLING_NO_SETTLE=1 ./build/engine-cm/puffling gate --map build/data/cpm_1.bsp --map-name cpm_1 \
      --place --tolerance 0.15 --plan build/data/cpm/ramp-jump.tas --quick --work /tmp/cpm-ramp
    PUFFLING_NO_SETTLE=1 ./build/engine-cm/puffling gate --map build/data/cpm_1.bsp --map-name cpm_1 \
      --place --tolerance 0.15 --plan build/data/cpm/crouch-slide-probe.tas --quick --work /tmp/cpm-crouch
    PUFFLING_NO_SETTLE=1 ./build/engine-cm/puffling gate --map build/data/cpm_1.bsp --map-name cpm_1 \
      --place --tolerance 0.15 --plan build/data/cpm/wall-jump-probe.tas --quick --work /tmp/cpm-wall
    PUFFLING_NO_SETTLE=1 ./build/engine-cm/puffling gate --map build/data/cpm_1.bsp --map-name cpm_1 \
      --place --tolerance 0.15 --plan build/data/cpm/midair-jump-probe.tas --quick --work /tmp/cpm-midair

| test | sim | engine |
|---|---|---|
| ground acceleration | first tick 154 ups, top 320 | 40 matched, 0 divergent |
| W-only air control | final velocity 0, 320 after the turn | 51 matched, 0 divergent |
| pure side strafe | max 363.2 ups | 41 matched, 0 divergent |
| W+D diagonal strafe | max 452.0 ups | 51 matched, 0 divergent |
| ramp double jump | second jump vz 438 | 64 matched, 0 divergent, engine vz 438 |
| air stop | 320 to 60 in 10 ticks | 52 matched, 0 divergent |
| half-beat | 320 to 377 | 65 matched, 0 divergent, engine 384 telemetry |
| circle jump | 337.2 ups at takeoff | 41 matched, 0 divergent |
| ramp jump | vz 372 at the jump | 62 matched, 0 divergent |
| crouch slide probe | 320 to 80, the VQ3 duck clamp | 61 matched, 0 divergent, no slide |
| wall jump probe | no z boost at the block face | 15 matched, 0 divergent, no wall jump |
| midair jump probe | one jump; the air press does nothing | 37 matched, 0 divergent, engine jumps 1 |

The double jump, crouch-slide and wall-jump tests need `--place` because
the engine always spawns at the map's start. The gate writes the plan's
`spawn` row as `placeplayer` and runs the map with `devmap`, then starts
the script. `placeplayer` reports z 0.1 higher than the requested origin,
so these tests use a 0.15 tolerance; the velocity trace is exact.
`PUFFLING_NO_SETTLE=1` makes the simulator start from the same un-settled
state. Run each gate in a fresh `--work` directory: reusing one with
`--keep` can leave the client's first state from the previous run, which
shows up as one divergence on the spawn row.

The hand-authored 8 ms fixtures live in `fixtures/cpm/`:

- `ground-accel.tas` holds W from rest on the Stone Halls start floor.
- `air-control-8ms.tas` runs east, jumps, then holds W with the view 90
  degrees off. The velocity turns with it without a strafe key.
- `strafe-side-8ms.tas` holds only D in the air with the wish direction
  90 degrees off the velocity. The 30 ups wishspeed is the cap.
- `haste-pickup-8ms.tas` walks from the cpm_1 spawn past the haste.

The historical 32 ms plans and demo-derived lines are local files under
`build/data/cpm/`; they are not tracked and a fresh clone has none of
them. The bullets below describe them when a working tree keeps them.

- `air-control.tas` is the 32 ms air-control plan.
- `strafe-side.tas` is the 32 ms pure side strafe.
- `strafe-diagonal.tas` holds W+D in the air, the ordinary CPM strafe.
- `double-jump.tas` runs at 320 ups onto the cpm_1 ramp, jumps, lands
  inside 400 ms and jumps again.
- `air-stop.tas` jumps from ground speed and holds back for 10 ticks.
- `half-beat.tas` alternates W+A and W+D every 6 ticks with the view
  turning each beat.
- `circle-jump.tas` holds W+D while the view turns 90 degrees, then
  jumps.
- `ramp-jump.tas` runs onto the cpm_1 43 degree ramp and jumps while the
  slope is redirecting the velocity upward.
- `crouch-slide-probe.tas` holds crouch and forward at full ground speed.
- `wall-jump-probe.tas` runs at the cpm_1 block face, jumps and holds
  jump and forward into it.
- `midair-jump-probe.tas` runs at the block face, jumps, releases and
  presses jump again in the air. The engine counts one jump, so the pinned
  pmove has no air double jump.
- `cpm_1-block-suffix.tas` starts at the 25.904 demo's state at x 2415,
  lands at x 2542 with 982 589, jumps on the next tick and stops at the
  block face. It is the best legal 32 ms approach to the block.
- `cpm_1-demo-line.txt` is the 25.904 record sampled every 32 ms, with
  the `# demo line` header so the tbeam reads its five columns as
  `x y z vx vy` and keeps the projection z-aware.

`just tas-map <map>` or `just data` fills `build/data/` with the maps
these gates need. The `--course` gates also need `build/data/tatmt-s1.bsp`.

## Full CPM run

`build/plans/tatmt-s1-cpm-15808.tas` is a local Stone Halls plan searched with CPM physics:
`puffling lattice` resumes the 14.368 VQ3 plan at 200-tick cuts and steps CPM
from there. The gate:

    ./build/engine-cm/puffling gate --course tatmt-s1 --plan build/plans/tatmt-s1-cpm-15808.tas --work /tmp/cpm-run

Measured:

    sim     15808 ms, 575 steps (525 timed moves)
    engine  15840 ms (one 32 ms trigger-touch later)
    compare 525 matched, 0 divergent
    contacts 57 floor, 4 step, 3 wall, 2 graze

The plan has no double jump: every launch is a normal 244 ups after the
first 32 ms of gravity. The double-jump window is in the search state,
but the lattice has not used it.

The engine's DeFRaG build prints `Time performed by ... : 21:904` rather
than `reached the finish line` when CPM is active. The gate reads both
forms; only the puffling gate changed, not the engine or the mod.

## The df_cpma3x-4 frontier

`build/data/cpm/cpma3x-4-frontier.tas` is the lattice's furthest state from the
map spawn at 32 ms (`PUFFLING_LATTICE_FRONTIER=1`, `PUFFLING_NAV_APEX=measured`,
90 s). It is 499 moves and ends at 263 -596 -304 with 951 ups, on a level
above the finish trigger (top -407). The gate:

    ./build/engine-cm/puffling gate --map build/data/df_cpma3x-4.bsp --map-name df_cpma3x-4 \
      --plan build/data/cpm/cpma3x-4-frontier.tas --quick --work /tmp/cpma3x4-frontier

Measured: 499 matched, 0 divergent, `VALIDATION PASS`. Under the default
float build it matches 390 of 499; the ramp/ledge seam at move 390 is the
trace precision, documented in `qvm-slide-rule.md`.

The plan does not finish. The finish trigger is inside a room whose
openings are 40-unit wall slots above the outer hall, and no legal 32 ms
route from the spawn into that room has been found. The gate is a movement
and trace gate, not a recorded time.

### Trigger bounds and the two gates

`sim.c` now takes a teleport or push trigger's bounds from the trigger
brush that overlaps the BSP model header, not the header itself. The
engine's `SV_EntityContact` traces the brush, and on this map the header
is several units off: teleporter 3's header ends at z -751, its brush at
-736. The trigger brushes are translucent water in the BSP; the model
leaf can point at a solid under-brush. `simModelTriggerBounds` unions the
trigger-content brushes that overlap the header and keeps the header when
none does.

Two micro-gates cover the change (`cpma3x-4-trigger-gates.md`):

- `cpma3x-4-teleport-0.tas`: 24 matched, 0 divergent, VALIDATION PASS;
  exit `352 32 -655`, velocity `0 400 0`, yaw 90.
- `cpma3x-4-teleport-3.tas`: 13 matched, 1 divergent at the pit-lip fall;
  the teleport row itself matches at `352 32 -655`, velocity `0 400 0`,
  yaw 90.

Teleporter 2 is two brushes with the centre x 192..512 open over the
south ramp. The sim keeps each trigger brush separate; a union would
teleport a runner in the gap. `cpma3x-4-south-route.md` has the south
gap, the pit jump segment and the gated prefix to the upper level.

## Regression

The CPM Stone Halls plan is the 32 ms artifact `build/plans/tatmt-s1-cpm-15808.tas`; it
gates with 0 divergent moves on the oDFe trace. The 8 ms plans are the
micro-tests, the follower slices and the demo line.

    ./build/engine-cm/puffling gate --course tatmt-s1 \
      --plan build/plans/tatmt-s1-cpm-15808.tas --quick

`just tas-test` runs the simulator-only checks (16 Unity tests).

## cpm_1: the record route, the flight and the block

### Map anatomy

`PUFFLING_VERBOSE=1 ./build/release/puffling info build/data/cpm_1.bsp` prints 20 entities:

- one `trigger_multiple` to the start timer (brush bounds x 1407..1425,
  y 447..897, z -1..449; the `target_startTimer` origin is 1520 720 320);
- checkpoint triggers t3, t4, t5 and t6, with re-entry triggers for t3
  and t4 (the course passes them twice);
- one `trigger_multiple` to the finish timer (bounds x 127..257,
  y 511..833, z 655..1089; the `target_stopTimer` origin is 328 672 872);
- four `item_haste` pickups at the spawn floor;
- one `info_player_deathmatch` at 80 672 24.

There is no `trigger_teleport`, no `trigger_push`, no `target_position`
and no `target_teleporter`. The only brush entities are the timer
triggers. The 25.904 record's two surprising flights are therefore
movement, not map mechanisms.

### The long flight from x 1304

The dump row at 32 ms sample 4.48 s is at x 1304.1, y 638.6, z 72.6 with
v 201 822 -12. It is inside a 0.70 s, 845 ups strafe-jump arc that
launched with vz 264, one of the windup jumps around the spawn bowl. The
start line is at x 1407, and the runner crosses it at about 8.06 s, so
this flight is pre-start and free. It is not a jump pad. The stitcher
does not follow it because the demo line loops back over itself during
the windup and a greedy chase cannot re-project onto a self-intersecting
loop. Starting after the line is the correct fix, and `stitch --from`
does that.

### The block

The record jumps from the lower floor at x 2542.5, z 26.3 with velocity
971 618 and vz 264. It reaches x 2922.3, z 71.8 while still airborne, and
the next 8 ms sample is on the block at x 2930.1, z 88.1. The block top's
surface is z 64.1, so a resting origin is 88.1. The player box's leading
edge first overlaps the top at origin x 2928.9, where the box bottom is
16.3 below the top. That is inside the 18 unit step-up, which q3df calls
ramping. No trigger is involved.

At 32 ms the same state does not clear. A placed runner at x 2898.8 with
the suffix's velocity needs the pre-move origin at x 2926.65 to be at
least about 70.5; z 70.25 fails and z 70.75 succeeds, and the successful
tick lands on the block at origin 88.12 with 1143.8 ups. The suffix's
pre-move origin there is 66.2, about 4.3 units short. The demo's is 71.9,
1.4 units above the threshold. The difference is the 32 ms step: the
first move of a jump applies 32 ms of gravity before the first position
update, so the launch is 244 ups, not the 8 ms demo's 264. The apex is
about 6 units lower, more than the demo's 1.4 unit step-up margin. A 32
ms route cannot copy this jump from the flat floor.

### `stitch --from`

The command starts the chase at the demo's exact row:

    ./build/release/puffling stitch build/data/cpm_1.bsp --refs build/data/cpm/cpm_1-demo-line.txt \
      --from 2414.960 843.839 51.005 1018 525 -180 52.894 \
      --out /tmp/cpm1-suffix.tas

Measured: the runner lands at x 2542.3 with 982 589, jumps on the next
tick (the earliest the pmove can, since the landing happens inside the
previous move) and reaches the block side at x 2928.9 with its pre-move
origin at 66.2. It stalls there. The speed is correct (the demo lands at
972 615); the height is not. The full stitcher's prefix is also 160 ups
slower at x 2413, 859 442 against the demo's 1018 525, so the suffix is a
real repair of the speed but not of the block.

`--from-state` reads the one-line state a frontier dump writes. The state
carries the jump window, `pm_flags`, `pm_time`, the ground flag and the
timer start, so a suffix starts exactly where a search left off. A plan
written from such a state starts with a full `spawn` row and replays in
the simulator without settling.

### The tbeam frontier

The tbeam can start from the same state. The demo line's `# demo line`
header makes its projection z-aware, and `--spawn-started` marks the
timer as already running so the beam can see the finish:

    ./build/release/puffling tbeam build/data/cpm_1.bsp --ruler build/data/cpm/cpm_1-demo-line.txt \
      --spawn 2414.960 843.839 51.005 52.894 --spawn-vel 1018 525 -180 \
      --spawn-started 0 --dump-arc 7200 8 /tmp/cpm1-frontier \
      --ticks 300 --width 512

It dumps eight plans and eight `.state` files at tick 16, arc 7205. The
best state is x 2714.8, y 1174.6, z 69.0 with 428 679 10 and 112 ms left
in an open jump window. The beam's own leader still reaches the block
face and stalls at x 2927..2928 with 60 ups. The independent search
agrees with the stitcher: the block is a height gap at 32 ms, not a
stitcher artifact.

### The remaining gap

The 25.904 record is 8 ms. Its block crossing uses a 1.4 unit step-up
margin; the 32 ms jump loses 3.7 units of apex to the velocity snap, so
the margin is gone before the box reaches the block. A diagnostic run from
the suffix state with `--from-jump 400`, an artificial open window, changes
only the jump: the launch is 344 ups instead of 244, the runner crosses
x 2930 at z 107.8, and it flies over the block without the step-up. The
+100 clears it; the question is how to open the window legally. The
sections below answer that at 32 ms, with the collision brushes, the
engine and the probe plans.

### The block at 32 ms: the measured bound

The corridor floor is one flat brush at z 0 up to x 2944. The block is a
solid mass at x 2944..3072, z 0..64, across the whole width of the south
corridor (y 1152..1664) and of the north one (y -320..192). `puffling brushes`
prints the pieces: brush 1103 is the 0..16 slab, 1102 the 16..48 mass, and
the 48..64 cap is brushes 1095..1101. All of them start at x 2944, so the
west face is sheer from the floor to the top. There is no ledge or step in
front of it, and behind it the map is a pit with no floor within the
probe's 2048 units.

`PM_StepSlideMove` lifts a blocked move by 18 units (`STEPSIZE`), so the
step needs the box bottom (`origin[2] - 24`) plus 18 to clear the top at 64,
which is an origin of 70. A runner placed at the face (x 2928.87) with
900 ups toward it and a level velocity steps up at 70.25 and not at 70.0;
placed at x 2898.8 it needs 70.75, because the lift happens one move before
the box reaches the face.

A flat-floor jump reaches 68.99. The velocity snaps to integers after every
move, so the 32 ms step drops 26 ups per move from 270, and the apex is
44.87 above the floor's rest origin of 24.12. The engine agrees: the
`wall-jump-probe.tas` gate runs 15 moves, matches 15, and its highest origin
is 68.99. The demo reaches 72.63 at its apex, because at 8 ms the snap takes
6.4 down to 6 and the effective gravity is 750 instead of the 32 ms 812.5.
That 3.7 unit difference is the whole margin the map was built around.

So the jump is 1.1 units short at its apex, and the suffix's arrival is 3.9
short: it reaches x 2927.07 at 882 665 with vz -68 and an origin of 66.22,
then slides along the face. The contact is a wall at 2929 with a 883 ups
loss.

### The two-hop line, measured

The +100 needs `STAT_JUMPTIME > 0`, and the pmove sets that timer only in
`PM_CheckJump`, which only `PM_WalkMove` calls. A ground jump is the only
way to refresh it. On the flat floor a 270 ups jump is airborne for 20 moves
(640 ms) and is still 43 units up at 400 ms, so a landing needs a surface
43 or more above the takeoff inside 400 ms. The corridor has none:
the block is 64 high and the pit's rim walls are 192. A jump cannot land on
the block either, since that needs an origin of 88.1.

The air double jump is not in the pinned QVM. `midair-jump-probe.tas` jumps,
releases and presses jump again five moves into the arc; the engine counts
one jump and the sim matches 37 of 37 moves. The two-hop would need the first
hops to land on something the map does not have, so the suffix from x 2415
stands as the best legal approach: `cpm_1-block-suffix.tas` lands at x 2542
with 982 589, jumps on the next tick and stalls at the face.

### The y 200 bridge, measured

An earlier `puffling platforms --route` drew a line across the block at y 200
and z 40.1. The z 40.1 "floor" is the end point of a box trace that starts
inside the wall; `probe` refuses such traces now, and the current platforms
grid has no floor there. The geometry behind it is the 16 unit slot in the
corridor's side walls: the wall at y 192..200 (and y 1664..1672) is brushes
at z 16..48 and z 64..192, which leaves a 16 unit high, 8 unit deep gap at
z 48..64. No player box fits it; the crouched box is 40 high. Behind the
slot is the pit.

A runner placed at (2880, 200, 24.12) and run east stops at x 2928.87, z
24.12 in the sim and in the engine alike (20 of 20 moves matched). The same
run at y 150, 165, 175, 600, 1000, 1190 and 1620 stops at the same x; the
corridor's other side wall, at y 1664..1672, has the same slot. There is no
bridge.

### The map repeats the step later

The x 2944 block is not the only 64 unit step on the route. The demo's arc at
x 7110 has its pre-move origin at 71.80 and steps up onto the 64 unit ledge
at x 7168; at 32 ms the apex is 68.99 and the same step fails. The 8 ms snap
is what clears both. A 32 ms route would have to replace every such step,
not just the first one.

### The item pickup box

The sim used a 30 unit box at the item's map origin. The game drops each
item onto the floor (`FinishSpawningItem`, cpm_1's haste rests at z 15.12)
and tests `BG_PlayerTouchesItem`: x -50..+44, y and z -36..+36. The sim does
both now. `haste-pickup.tas` walks from the spawn past the haste at
(160, 416), 40 units west of it; the engine takes it on the move ending at
x 115.15 and the gate matches 60 of 60 moves (the old box: 36 divergent).
See the build and test section of `puffling/README.md`.

### The gates at the block

All 32 ms, `--quick`, `PUFFLING_NO_SETTLE=1`, `--tolerance 0.15`:

    PUFFLING_NO_SETTLE=1 ./build/engine-cm/puffling gate --map build/data/cpm_1.bsp --map-name cpm_1 \
      --place --tolerance 0.15 --plan build/data/cpm/wall-jump-probe.tas --quick --work /tmp/cpm-wall
    PUFFLING_NO_SETTLE=1 ./build/engine-cm/puffling gate --map build/data/cpm_1.bsp --map-name cpm_1 \
      --place --tolerance 0.15 --plan build/data/cpm/midair-jump-probe.tas --quick --work /tmp/cpm-midair

| probe | sim | engine | compare | contacts |
|---|---|---|---|---|
| block face, jump held (`wall-jump-probe.tas`) | stalls at 2928.87, apex 68.99 | stalls at 2928.87, apex 68.99 | 15 matched, 0 divergent | 15 moves: 8 step, 3 floor, 1 wall, 3 graze |
| jump again in the air (`midair-jump-probe.tas`) | 1 jump | 1 jump | 37 matched, 0 divergent | 37 moves: 8 floor, 8 step, 1 wall, 20 graze |
| y 200 run east (placed) | stops at 2928.87 | stops at 2928.87 | 20 matched, 0 divergent | 20 moves: 5 floor, 1 wall, 14 graze |

The block is a height bound, not a search problem: no 32 ms input reaches an
origin of 70 at the face. The missing condition is 1.1 units at the apex, or
a ground jump inside 400 ms of the block jump, which needs a 43 unit landing
inside 400 ms that the map does not have. The 25.904 record stays 8 ms
evidence.

## Planner state

The CPM double-jump window is part of the search state:
`simJumpActive` (`SIM_STAT_JUMPTIME`) is in the lattice, hop and tick-beam
keys, so a state with the 400 ms window open is not merged with the same
position and velocity after it has expired. The existing jump actions
still press jump on the landing tick; the timer decides whether that jump
gets the extra 100 ups.

`puffling tbeam` accepts `--spawn x y z yaw [--spawn-vel vx vy vz]
[--spawn-jump ms] [--spawn-started step]` for a local segment search. The
spawn is placed exactly, with no settle, so an airborne frontier state
keeps its height. `--dump-arc A N DIR` writes the top N plans and their
`.state` files when the leader reaches arc A. The state file is what
`stitch --from-state` reads.

`puffling stitch --from x y z vx vy vz yaw` starts a suffix at an explicit
state. `--from-jump ms` sets the double-jump window for a diagnostic
state; `--from-pre` leaves the timer not started; `--from-state FILE`
reads the full state, including the window, flags, ground flag and timer
start. A plan written from any of these starts with the full `spawn` row,
so `rollout` reproduces the suffix from the same state.

The stitcher's action grid now has the landing-aware jump pattern
(`jumpFrom 2`) as its fourth entry. The table had three entries while the
loop read four, so the fourth action was an out-of-bounds read. The
landing-aware action presses jump on the ground and re-presses before a
landing; it does not change a jump that is already one tick after the
landing, which is the earliest a 32 ms pmove can fire.

The stitcher reads a z-aware demo line from either parser now:
`stitchBody` from its five columns, and `stitchLoadLine` after a
`# demo line` header. Without the header the five-column line is
indistinguishable from a nav ruler's `x y z clear air`, and a course that
crosses over itself projects onto the wrong pass.

`puffling brushes <bsp> x0 y0 z0 x1 y1 z1` prints the collision brushes that
overlap a box, with each side's shader and plane. A ledge that fits the
player box exactly, or a slot behind a wall, is not visible to `probe` or
`platforms`, and the cpm_1 block needed the brushes.

## What CPM tech is still open

- Chained double jumps have the timer reset but no gate. The cpm_1 ramp's
  airtime is over 400 ms and the CPM s1 plan never double jumps, so a
  staircase with 0-18 unit steps is needed. cpm_1 has no such step: its
  16 unit ledges are 16 unit slots in a wall.
- The groundboost and the rocket jump are in the simulator's rocket model
  but have no course gate. CPMA's self-rocket knockback is VQ3's value,
  so this is a weapon test, not a pmove change.
- The skim has the `PMF_TIME_LAND` branch and the planner's `HOP_JUMP_SKIM`
  mode, but no standalone gate.
- `hop` and `tbeam` use CPM's side-strafe and diagonal laws and the
  forward-only air-control turn; a full-course CPM record gate is still
  missing.
- cpm_1 has no legal 32 ms finish. The 64 unit block at x 2944 needs an
  origin of 70 and the flat-floor jump reaches 68.99; the two-hop line
  needs a landing the map does not have, and the y 200 and y 1600 "bridge"
  is a 16 unit slot in a wall. The map is 8 ms evidence, like the record.
