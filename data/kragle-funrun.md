# kragle-funrun: current state

This file is the starting point for kragle. The older `kragle-*.md` files
are history; several of their claims are wrong (listed at the end of
`docs/tools-and-traps.md`). CPM 8 ms, gravity 800, rules
`df19125-cpm-8ms-v1`, BSP checksum `-217289684`. The CPM record is 47.416 s.

## Current best: 43,872 ms, engine-validated

`build/plans/kragle/kragle-43872.tas`: **43,872 ms in sim and engine**,
`VALIDATION PASS`, 0 divergent rows, 36 jumps, peak 2,620 ups, finished
with 71 health (minimum 71). Gate `build/gate-kragle-43872/result.json`.
3.54 s under the 47.416 s record.

**No rocket jump.** At 1,727 ups a plain jump from the lip lands on 77's
north tip (7,022, -4,797); the old notes' threshold of 1,770 ups was
measured to a landing further south. That skips the launcher-dependent
flight (about 2 s), the 50 self-damage and every health detour after it.
The launcher is still taken on the way (the lip goal asks for it) but not
used.

Construction, all from `kragle-47376.tas` (start-to-t7 prefix unchanged):

1. **89 to the lip**: lattice from cut 1928 (lands at 2017) along
   `s89b-ruler.txt` (its own CSV rows 1,727-3,260 every 20, `# end`), fan
   25, 40 s, goal the lip box with `--goal-ammo 1 --goal-health 100
   --goal-speed 900`: 27,400 ms of moves at 1,071 ups. Then `optim` with
   the same goal and `--goal-speed 1000`, 120 s: **26,896 ms, 1,727 ups**
   (the old lip was 27,640 ms, 1,429 ups).
2. **Lip to 77**: `arc --prefix s89b-o.tas --prefix-ticks 3162 --yaw -95
   --jump1 0`, no fire: lands at move 3,455 (the rocket route landed at
   3,711 with 1,439 ups and 45 health).
3. **77 to the ramp and the pool**: lattice from 3455 along `j77-ruler.txt`
   (77, 55's west end, the ramp top, the old line), fan 25: 53,584 ms with
   a ramp slam and the pool. `optim --at-tick 3901 --max-drop 80` put the
   runner on the ramp at 1,927 ups; `--at-tick 4101` carried it over the
   pool at 2,098; `--at-tick 4501` gave (-5,401, -13,528) at 2,558 ups,
   about 2.7 s ahead of the 47,376 ms route there.
4. **To the finish**: lattice from the landing at row 4,250 (cut 4451)
   along the 47,376 ms route's path, fan 25, 40 s: 43,872 ms. `optim` on
   finish time found nothing more in 120 s.

The floor check (`--floor-depth`, default 300) was added on the way: a
progress run beside the ramp sat at floor height over the void and scored
well while falling.

## Earlier: 47,376 ms, engine-validated, under the record

`build/plans/kragle/kragle-47376.tas`: **47,376 ms in sim and engine**,
`VALIDATION PASS`, 0 divergent rows, minimum health 10. Gate
`build/gate-kragle-47376/result.json`. The CPM record is 47.416 s: this is
40 ms under it.

Same tail as 48,608 / 47,848; only the start-to-t7 prefix changed again:
the teleport into net 11 at CSV row 1,674 (was 1,733, then 1,682). Found by
lattice seeds over cut ticks 381-861 and fans 15-90 on `s0-ruler.txt`
(`--tick-cap 300`, goal at 89), each followed by `optim --to-teleport
--min-health 100`. The winner: cut 661, fan 25, then `optim` (15,000 ms of
moves to the teleport). Most seeds converge to 15,040-15,064 ms.

Two model corrections came out of the gates on the way:

- A first 47,376 plan teleported one move earlier in the sim than in the
  engine: the runner grazed net 11 by 0.4 units, inside the brush's bounds
  but not inside the brush. Teleports now use the engine's own contact
  test, a zero-length `CM_TransformedBoxTrace` against the trigger model
  (`SV_EntityContact`). Every earlier kragle trace still compares clean.
- `optim` progress runs that cut the far-west corner over the void scored
  well and then fell; `--max-drop` (default 250) rejects states far below
  the ruler, and 80 keeps a run on the route's floors.

Still open: the far-west wall at move ~5,465 in the tail ((-16,290,
-14,961), 2,344 to 1,413 ups; the old 52.7 s line hits it too), the 0.5 s
standing restart at 89, and the pre-start: the line is crossed at about
700 ups after a 1 s straight run, and the 512-unit spawn platform has room
for a circling speed build (`windup` only searches straight runs).

## Earlier: 47,848 ms, engine-validated

`build/plans/kragle/kragle-47848.tas`: **47,848 ms in sim and engine**,
`VALIDATION PASS`, 0 divergent rows, minimum health 10. Gate
`build/gate-kragle-47848/result.json`. 0.43 s above the 47.416 record.

It is the 48,608 ms plan with a faster start-to-t7 prefix spliced in at the
t7 teleport. A teleport fixes the movement state, so the time to reach it
is the only thing the prefix changes. Lattice from cut 381 (the first
landing after the start line), ruler `s0-ruler.txt` (its own CSV rows 180
to 1,827 every 25, `# warp`, the t7 destination, the 89 landing, `# end`),
`--goal-box -4600 -1800 500 1700 3100 3125 --goal-health 100 --tick-cap
300`, fan 40, 60 s: the teleport at row 1,733 instead of 1,828, health 110
instead of 104. `--tick-cap 300` is needed: the drop into the net, the
teleport and the fall to 89 do not fit in the default 120-tick hop, and
without it the search stops at the hall end. `optim` on the goal then gave
4 moves at 89 but no earlier teleport. The spliced tail compared identical
to the old one over 4,364 rows.

## Previous best: 48,608 ms, engine-validated

`build/plans/kragle/kragle-48608.tas`: **48,608 ms in sim and engine**,
`VALIDATION PASS`, 0 divergent rows (37 repeated client rows), finished,
minimum health 10. Gate `build/gate-kragle-48608/result.json`. The record is
47.416 s: 1.19 s to go.

It is the 52,144 ms route up to the 89 landing, then:

1. **89 to the lip** (`s89-v900-15.tas`, below): lip at 1,428 ups, 1.7 s
   earlier.
2. **Rocket jump** (`arc ... --yaw -96 --fire 0`, `s89r-96.tas`): 77 landing
   at (6,927, -6,180), 1,439 ups, plan row 3,664.
3. **55 onto the ramp top**: lattice from cut 3865 along `ramp-full-ruler.txt`
   (77 landing, 55's west end, the ramp top at (4,480, -8,250), down the
   ramp, then `k52.csv` from row 4,410 every 20), fan 40, 15 s:
   `rf-40.tas`, 57,120 ms. It clears the ramp; searches aimed from 55's
   south edge all hit the ramp's side.
4. **Past the pool**: `optim --at-tick 4801 --min-health 10`, 90 s, on
   `rf-40.tas`: at move 4,801 the runner is at x -1,942 going 2,260 ups,
   about 3.5 s ahead of the old line. The seed had landed in the pool at
   (2,780, -13,020) and dropped to 350 ups.
5. **To the finish**: lattice from that plan, cut 4700 (lands at 4,793),
   ruler `old4900-ruler.txt` (`k52.csv` from row 4,900), fan 25, 40 s:
   48,904 ms. Then `optim` 120 s: 48,608 ms.

A first version (48,448 ms in the old sim) diverged in the engine at
row 4,540: the engine snaps velocity ties to even, the sim rounded them away
from zero (`docs/cpm-physics.md`). After that fix the sim reproduces the
failed engine trace exactly, and step 5 was redone under the fixed model.

The remaining losses, from `kragle-48608.tas`: the 0.5 s grounded restart at
89 (still in this prefix), the turn onto the ramp top (1,595 to 1,011 ups),
the last section's two climbs north (1,200-1,500 ups), and health 10 at the
end, which leaves no room for harder landings.

## Previous best: 52,144 ms, engine-validated

`build/plans/kragle/kragle-52144-safe.tas`: **52,144 ms in sim and engine**,
finished, alive, minimum health 10. Gate
`build/gate-kragle-52144-safe/result.json`: `VALIDATION PASS`, 0 divergent
rows (14 repeated rows), 38 jumps, peak 2,380 ups. It is the old unsafe
52.744 s line made survivable, not a new route.

Why the 60 s health-safe routes were slow: they detoured to the mega near 55
(down to 396 ups, about 2.9 s against the old line) and then landed in the
pool at (2,780, -13,020, 2,212), where water friction took 1,564 ups to 216
(rows 5,090-5,150 of `lw-late-15.csv`). The old line flies over both at
1,500-1,700 ups. Its only fault was health: it reaches the rocket with 85,
takes 50, then +5 +5 from smalls against 5+5+10+10+10+10+5 from landings.
The large health on the ledge is +15 if the runner is below 100, and the old
path passes it 3-6 units outside the touch box (x 6,953, the box needs
6,958 or more). +15 is exactly enough.

Construction, sim only until the final gate:

1. `hp-pert2.tas` (+2 degrees yaw at rows 3,408-3,430) takes the large health
   and reaches the 77 landing (CSV row 3,880) 7 units and 1 ups off the old
   line, with health 50 instead of 35.
2. Append the old plan's rows from 3,881 verbatim (`pert2-old.tas`). The
   open-loop suffix holds the old line, survives the fatal landing at row
   5,019 with 10 left, and only diverges into a wall at row ~5,390
   (-8,100, -13,650), 44 units off in y.
3. Hand over on the landing before that: `--prefix pert2-old.tas --cut-tick
   5490 --cut-step 1000000`, ruler `old5270-ruler.txt` (`k52.csv` from row
   5,270 every 20, clear 510), `--no-nav --max-cross 500 --headings 31
   --heading-range 40 --jump-modes --h-speed 2600 --stall 40 --goal-box
   <finish>`. 15 s gave 52,392 ms; 150 s stopped on the stall at 52,144 ms.

Without `--cut-step 1000000` the same command takes three roots and returns
the hop controller's "windup" rollout (52,792 ms, engine 52,800, also
`VALIDATION PASS`) instead of searching. A search from the 77 landing itself
along the old path (`old77-ruler.txt`) gave 61,144 ms: it drifted 100 units
east near (4,500, -10,000) and slammed. Hand over as late as the open-loop
suffix stays on the line.

General lesson: when a fast plan fails for a reason that a small change
fixes (an item a few units away), perturb the prefix, replay the old suffix
open-loop, find where it leaves the line, and search only from there.

## 89 segment: 1.7 s found, not yet joined to a finish

The earlier "exhausted" 89 searches printed only `-1 ms` windups. That is
the lattice's multi-root windup mode (see `docs/tools-and-traps.md`); they
never searched. With `--cut-step 1000000` the segment searches normally.

From `kragle-52144-safe.tas`, cut tick 2081 (the 89 landing), ruler
`s89-lip-ruler.txt` (its own CSV rows 1,880-3,624 every 20, then `# end`),
`--no-nav --max-cross 500 --headings 31 --heading-range 40 --jump-modes
--h-speed 2000 --goal-box 6707 7309 -3520 -3150 3670 3675 --goal-ammo 1
--goal-health 100 --goal-speed 900`, 15 s: `s89-v900-15.tas` lands on the
lip at plan row 3,408 at 1,428 ups heading -95 degrees, with the launcher
and 100 health. The 52,144 ms plan reaches the lip at row 3,623 at
1,071 ups: **1.72 s earlier and 357 ups faster.** Without `--goal-speed`
the lip comes at 28,888 ms of moves but at 665 ups heading south-east,
too slow for the rocket jump. With 1,000 there is no grounded solution.
The current plan's restart at 89 is visible in its CSV: it lands at
512 ups, then side-strafes on the ground for 52 rows down to 204 ups
before the first jump.

The rocket jump from that lip (`arc --prefix s89-v900-15.tas
--prefix-ticks 3409 --prefix-weapon 5 --prefix-weapon-from 3276 --yaw -96
--jump1 0 --fire 0`) lands on 77 at (6,927, -6,180) at 1,439 ups, plan
row 3,664, health 45. The old line passes that point near row 3,985, so it
is about 2.5 s ahead. Firing later (`--fire 1..10`) moves the landing only
from y -6,180 to -5,865. Every landing overflies the five smalls, so the
route has 45 health against the old line's roughly 50 of later landing
damage.

Every search from that landing finished worse than the current best:

| search | result |
|---|---|
| `old3980-ruler`, fan 40, 15 s | 56,576 ms |
| nav ruler and field, fan 150, 15 s | 57,008 ms |
| fire-10 landing (-5,865, 1,507 ups), fan 40, 15 s | 57,568 ms |
| `old3980-ruler`, fan 15, 15 s | no solution, dead end at (5,019, -8,104) |

The blocker is the turn from 55 into the corridor south (x about
4,300-4,700): at 1,600 ups the searches hit its wall (1,608 to 248 ups at
(4,686, -8,923)), and the narrow fan cannot turn there at all. The old line
entered it at 1,493 ups about 200 units further east. Next: a short segment
search from the 77 landing to a goal box inside the corridor (y about
-10,000) with `--goal-speed`, then the remainder, each from its own landing.
The rocket damage could also come down with a fire option that aims behind
or lower (`arc` fires at pitch 89 only).

## Earlier health-safe candidates

`build/plans/kragle/lw-late-15.tas`: **60,184 ms in sim**, finished, alive,
minimum health 35, final health 85. That is 400 ms better than the 60,584 ms
route. It is a local artifact and **not yet engine-gated**, because live gate
runs are stalling (see below). Both wall contacts remain: move 3695 at the
ledge (loss 338) and move 6999 in the last section (loss 1,499, down from
1,558).

Built by handing over at cut tick 6,793 of `health-mega-finish.tas` along
`late-ruler.txt`, which samples the plan's own path from CSV row 6,592 to the
end every 20 rows:

```sh
PUFFLING_THREADS=3 ./build/release/puffling lattice build/data/kragle-funrun.bsp \
  --prefix build/plans/kragle/health-mega-finish.tas --cut-tick 6793 \
  --ruler build/plans/kragle/late-ruler.txt --no-nav --max-cross 500 \
  --headings 31 --heading-range 40 --jump-modes --h-speed 2000 --stall 40 \
  --time 15 --goal-box -21121 -20863 -7873 -7423 2751 2945 \
  --out build/plans/kragle/lw-late-15.tas
```

Two negatives from the same attempt. `--no-nav` needs a ruler whose first point
is at the cut: without one the lattice prints only `-1 ms` windups and writes
no plan. Direct yaw edits fail as well; biasing plan rows 6,601-6,690 by
2-6 degrees, or rows 6,671-6,690 by 0.5-2, ended every variant unfinished at
420-432 ups, because an open-loop suffix desyncs from a view-angle change.

Three search outcomes around that cut, sim only:

- cut 6,793 at `--time 180` returned the same 60,184 ms with the same two
  slams and 1,896 ups lost, so 15 s already reached that frontier. Stop the
  configuration instead of buying time.
- cut 6,703 with `late-ruler2.txt` (sampled from CSV row 6,502) over 180 s gave
  60,264 ms, also two slams: an earlier handover is slightly worse.
- cut 2,081 at the 89 landing with `seg89-ruler.txt` gave 62,480 ms. Re-deriving
  the whole remaining route in 15 s cannot match the hand-built suffix.
- the same cut with a **segment-local** objective (`seg89-launcher-ruler.txt`,
  rows 1,880-3,457 every 20 and `# end`, `--goal-box 6900 7150 -1750 -1560 3600
  3800 --goal-ammo 1`, the other flags unchanged) wrote no plan at either
  budget: 15 s and 180 s both printed only `-1 ms` windups. The 180 s run spent
  162 s of budget before giving up, so this objective is exhausted rather than
  under-funded. Both instruments for the 89 segment are now spent; a next
  attempt needs a different cut, a coarser ruler, or a different goal point.

`build/plans/kragle/health-mega-finish.tas`: **60,584 ms in both sim and
engine**, alive, minimum health 35, final health 85. Gate:
`build/gate-health-mega-finish/result.json`. It takes the mega on 55.
The contact classifier counts two wall contacts: move 3695 at the ledge
(loss 338) and move 6999 in the last section (loss 1,558).

Every kragle engine trace recorded so far compares clean: this plan,
`hp-small-s5-180`, `health-jm-{92,95,98}` (15 s probes and full runs) and
`hp-s5-98-180`.

### Live re-gate runs are not usable yet

Five fresh native gates of this plan (`build/gate-health-mega-finish-{fix,
fix2,warm,v4,v5}`) all ended `NO FINISH` after 10-32 repeated engine rows and
32-33 jumps instead of 46, first diverging near plan move 2,258-2,299. The
plan sha256 and the generated `tas.cfg` were byte-identical to the recorded
run, and the first 19 jump takeoff speeds match, so the client's playback
lost commands rather than the model differing. The recorded trace
(`build/gate-health-mega-finish`, 12:22Z) is therefore still the engine
evidence the strict compare above uses. Treat a run with repeated rows as
unusable evidence, not as a model failure, and retry when the machine is
idle.

`build/plans/kragle/hp-small-s5-180.tas`: **61,176 ms in both sim and
engine**, alive, final health 10. Takes large health before the rocket,
then three additional smalls on 77. Gate:
`build/gate-hp-small-s5-180/result.json`; it also passes the strict compare
now.

All plans, CSVs, rulers and engine work directories are local artifacts.
Neither candidate beats the old unsafe 52.744 s model result or the record.

## Physics corrections, 2026-11-27

Four model errors surfaced while chasing the strict mismatches. Each was proved
from the pinned DeFRaG QVM with `tools/qvm_disasm.py`; the disassembly windows
are local artifacts under `build/plans/kragle/hs-qvm/`.

- **CPM swimming.** `PM_WaterMove` caps wish speed at 0.585 of `ps.speed` at
  waterlevel 1 and 0.54 at levels 2/3, and accelerates at 5 (fn@27411,
  instructions 27555..27618). The model used VQ3's 0.5 and 4.
- **Wading.** `PM_WalkMove` interpolates the same cap by `waterlevel/3` in
  float (29206..29250).
- **Ground friction in deep water.** `PM_Friction` skips the ground drop at
  waterlevel > 1 (26043..26049); the model applied it on the pool bottom.
- **Rockets.** `fire_rocket` leaves mins/maxs at zero, so the missile traces as
  a point; `G_RadiusDamage` measures from the linked, one-unit-expanded
  `absmin/absmax`; and CPM scales the normalized horizontal push by exactly
  1.2 (131200..131239). The model had a 3-unit missile box, unexpanded bounds
  and a fitted 1.1273.

The swimming and friction errors produced the last-move rows of the
60.584 s, 61.176 s and 62.864-63.600 s traces; the rocket error produced the
single row after the lip explosion. After the fixes every recorded trace
compares clean at 0.02, and the simulator's own times are unchanged
(60,584 / 61,176 / 63,600 / 62,864 / 63,288 ms).

## Old reference plan

`build/plans/kragle-52744.tas` (local, not tracked): **52,744 ms under the
old model**. With health enabled it dies at move 5,220 (CSV row 5019),
matching the engine gate (`build/gate-kragle-52744`). The prefix matches
5,020 engine moves through the start, 78 hall, t7 net, section 4, launcher
pickup, rocket jump and the first part of the last section. This is a
reference route, not an engine-valid finish. See "Resolved blocker".

These splits were remeasured from `k52.csv` (matching the original plan)
and the health rollout. Distance is XY path length, excluding teleport
jumps. The previous table mixed rows from different plans.

| segment | CSV rows | time | distance | average |
|---|---|---:|---:|---:|
| start line to the 78 hall | 116-1362 | 9.968 s | 11,951 u | 1,199 ups |
| 78 hall to grounded 89 | 1362-1880 | 4.144 s | 4,965 u | 1,198 ups |
| grounded 89 to launcher | 1880-3457 | 12.616 s | 13,194 u | 1,046 ups |
| launcher to the lip | 3457-3624 | 1.336 s | 1,557 u | 1,165 ups |
| rocket jump to 77 | 3624-3880 | 2.048 s | 2,109 u | 1,030 ups |
| 77 to the old model's finish | 3880-6709 | 22.632 s | 38,902 u | 1,719 ups |

The 89 teleport is CSV row 1828 (move 2029). First grounded 89 is row
1880 (move 2081). Row 1977 is already in a later hop, not the teleport.
The current hall prefix goes east/south off the south bar into a net,
not around the whole U. The slowest long segment is still 89 to the
launcher. The record implies roughly 1,580 ups over a route of this scale.

## The map's structure

Run `puffling entities build/data/kragle-funrun.bsp` for the exact table.

- **Sections and nets.** Teleport nets sit under each section and send
  the runner to that section's start: t3 to 78 (the hall), t6 to 82, t7
  to 89, t9 to 55. The order is start, 60, 78 hall, 82, 89, the ledge
  (platform 79, with the launchers), 77, 55, finish.
- **Section 1 is closed** at y -9920 and x 1024 for every height. No
  fall from it reaches the t9 or t7 nets.
- **The 78 hall is a U**: a south bar, an east column (x 1568..2016) and a
  north bar, with t3 nets in the middle. Its north edge is y -2112.
- **Movers.** Three `func_bobbing` (*7 near 44/60, *8 and *15 near 82/89),
  modelled with their full brush lists.
- **Launchers.** Three at (6880, 7008, 7136, -1696, 3696), count 1 each, on
  the ledge. One rocket per launcher touched (the ammo for extra pickups is
  modelled but not yet engine-verified).
- **Haste.** Three on the spawn platform, count 999 (the whole run).
- **Health.** Three large (+50, cap 100) at (6880/7008/7136, -1376,
  3692), just before the launchers. Five small (+5, cap 200) along x 7008,
  y -5056..-6080 on 77. Mega (+100, cap 200) at (4448, -7904, 3436), near
  55. Health and launchers have `wait 1` (one-second respawn).

## Shortcuts found and tested

| shortcut | result | numbers |
|---|---|---|
| 60 directly onto the 78 hall, no t3 net | used | the start search found it; the 78 landing comes at move 1,563 against 1,714 via the net |
| 78 to t7, skipping section 3 | used | current prefix exits east/south from the south bar, teleport at CSV1828; the earlier north-edge alternative needed 1,100 ups and saved 13 s |
| 78 north edge into t6 (*11) to 82 | worse | 1,400 ups, and section 3 still to run |
| section 1 south pit into t9 | impossible | walled at y -9920 |
| 60 east into t7 *20 or t9 *17 | impossible | about 2,200+ ups needed |
| all three launchers | not found | needs a run along the launcher row (two 90-degree turns at 1,300 ups); searches found one or two at best, and slowly |
| ledge lip to 77, plain jump | impossible | 1,770 ups needed |
| ledge lip to 77, rocket jump | used | lands at about 1,030 ups |

## Reproducing the health-aware searches

Build/test: `just tas-sim && just tas-test` (17/17). Health work is commit
`534a857`. Last-section smoke tests use `--time 15` before longer runs.
The following full command, unlike the earlier shorthand, fixes the
heading fan and hop modes as well as the heuristic:

```sh
PUFFLING_THREADS=3 ./build/release/puffling lattice build/data/kragle-funrun.bsp \
  --prefix build/plans/kragle/splice-c-98.tas --cut-tick 4081 \
  --ruler build/plans/kragle/kragle-after77-nav.txt \
  --headings 31 --heading-range 150 --jump-modes \
  --h-speed 2000 --stall 40 --time 180 \
  --out build/plans/kragle/health-jm-98.tas
```

Repeat with 92 and 95. `--jump-modes` gives 62 chains (FORCE and RIDE);
adding `--walk-hop 1` gives 93. These are different action sets.

For the 60.584 s candidate:

1. From `splice-c-98.tas`, cut tick 4081, use
   `health-mega-ruler.txt` (77, then 6000/-7400, 5200/-7904, mega
   4448/-7904, `# end`), `--no-nav --max-cross 500 --headings 31
   --heading-range 40 --jump-modes --h-speed 2000 --stall 40 --time 15
   --goal-box 4405 4490 -7938 -7870 3415 3417`. Output
   `health-mega-31-15.tas`: move 4542, health 135, speed 354.
2. Search from that plan, cut tick 4542, with the full command above's
   nav ruler/fan/modes, `--time 180`. Output `health-mega-finish.tas`.
   It improved from 61.968 to 60.584 s and stopped after 40 s without a gain.

For the large-health alternative, `hp-pert2.tas` adds +2 degrees to yaw
at original plan rows 3408..3430. Large health is taken at row 3428
(85 to 100), rocket landing at move 4081 has health 50. `hp-smallwalk.tas`
adds 225 grounded W/no-jump rows at yaw -90 to collect three more smalls:
move 4306, health 65, speed 416. Search from there with the full command's
nav ruler/fan/modes and `--cut-step 1000000` to produce
`hp-small-s5-180.tas`. Appending the old suffix to `hp-pert2` instead is
not a solution: the changed movement hits reset nets later.

## Original construction history

The handovers below describe earlier phases. Prefer the measured current
rows above when resuming `splice-c-*` or `kragle-52744.tas`.

Each phase is a lattice or arc from the previous phase's plan. Rulers are
sampled from the previous best plan's rollout CSV (map-derived, kept local
under `build/plans/kragle/`).

1. **Start to the 78 hall.** Lattice from the first landing after the
   start line (`--cut-from 0 --cut-step 1000000`), ruler sampled every 25
   rows to the t3 net, then `# warp`, the t3 landing, `# end`; `--no-nav
   --max-cross 700 --h-speed 2000 --goal-box -800 -250 -6000 -5500 2727
   2730 --stall 30`. Result: the 78 landing at move 1,563.
2. **The hall to 89.** Lattice from that landing, ruler through the south
   bar, the east column, the north edge (1750, -2110), into *13 (air
   points), `# warp`, 89, `# end`; `--goal-box -4600 -1800 500 1700 3100
   3125`. Converges in about 3 s; 89 at move 2,178.
3. **89 to the lip with the launcher.** Lattice from the 89 landing, ruler
   sampled from an engine-gated section-4 plan with the launcher on it,
   **narrow fan** `--headings 1 --heading-range 10 --goal-ammo 1
   --goal-box 6707 7309 -3520 -3150 3670 3675`. The wide fan steers
   around the pickup. Lip at move 4,337.
4. **The rocket jump.** `arc --prefix <lip plan> --prefix-ticks <rows>
   --prefix-weapon 5 --prefix-weapon-from <pickup row + 6> --yaw -98
   --jump1 0 --fire 0 --ticks 400 --box 6848 7168 -6336 -4800 3670 3675`.
5. **Splice.** The section 4 and rocket rows after the t7 teleport were
   spliced onto the hall plan (`docs/tools-and-traps.md`, "Splicing at
   teleports"); rows compared identical.
6. **77 to the finish.** Lattice with the nav ruler from 77
   (`kragle-after77-nav.txt`, `puffling nav ... --from 7144.59 -4941.93
   3672.125 --pads --max-launch-speed 1600`), the field heuristic,
   `--h-speed 2000 --stall 40 --time 240`. Results vary by 2-3 s with the
   rocket's landing point; yaw -98 gave 52,744 ms.

## Resolved blocker: death, not a missed jump

At CSV row 5019 the vz -978 landing at 2,016 ups takes 10 fall damage with
health at 5. The engine dies. Setting `PM_DEAD` from that move reproduces
its rows to 0.01: `PM_DeadMove` adds 20 ups of slowdown per move plus
friction and ignores input. There is no hard-landing jump exception.

Health along the old plan: spawn 125, decay 1/s above 100; falls take 5
(medium) or 10 (far); rocket takes 50 at row 3625; small health +5 at 3877
and 3908; falls -10 at 4409, 4589, 4810 and 5019 (dead). The sim now stops
at the same move 5,220. Reference cpm_1, tatmt-s1 and tatmt-s5 plans replay
unchanged.

Re-plan with health in the lattice key (tens). Take large health before
the rocket, take the mega in the last section, or avoid hard landings.
Teleport splices carry health and item state, so inspect the health column
in every new rollout. Start last-section searches from
`build/plans/kragle/splice-c-{92,95,98}.tas`, cut tick 4081,
`--h-speed 2000 --stall 40`. Try 15 s before longer searches.

## Bounded search results, 2026-11-27

- Original rocket landings, 62-chain fan, 180 s / stall 40:
  `health-jm-{92,95,98}.tas` = 63.600 / 62.864 / 63.288 s sim.
  Engine = 63.608 / 62.864 / 63.288 s. The 92 and 95 long plans are
  byte-identical to their 15 s probes. All finish alive. Their only
  divergent engine data-row ranges are, respectively, `3626;8065..8066`,
  `3626;7972..7974`, `3626;8025..8027`.
- Default 17-heading auto-hop searches exhausted in 0.14 s, no solution.
  A 31-heading side-forced fan also failed the 15 s probes. The two
  jump modes are important here; longer runtime alone is not a remedy.
- `hp-s5-98-180.tas` (large health only, health 50 at handover):
  65.408 s sim/engine, health 25 at finish. Stall 40 made no improvement.
  Its 93-chain walk-hop search ran 180 s without a solution, frontier
  arc 21,706/39,220. Do not repeat that configuration unchanged.
- Narrow 5-heading mega approach exhausted in 0.64 s. Requiring 900 ups
  through the mega with 31 headings/range 60 found no solution in either
  15 s probe, even with a wider goal. Both had the same frontier near
  (4269, -7855, 3418), speed 1,404. The slow, grounded pickup succeeds.
- Hall speed attack: no faster prefix. `hs-east400-15.log` and
  `hs-east400-90.log` reach the same near-goal frontier at move 2076,
  (-4055, 833, 3114), speed 473, but emit no plan. Commands used
  `--cut-tick 1563 --cut-step 1000000 --ruler hs-east-ruler.txt --no-nav
  --max-cross 700 --h-speed 2000 --goal-box -4600 -1800 500 1700 3100
  3125 --stall 30 --headings 31 --heading-range 150 --sides
  --tick-cap 400`. The north-U ruler exhausted in 3.52 s and is the
  wrong route shape for the current prefix. Stop this search, not another
  longer run on the same frontier.
- 89 segment, plan-sampled ruler (the documented different setup): the
  segment profile from `diag-mega.csv` rows 1881-3457 climbs 266 -> 1,472 ups
  and dips to 1,057 before the launcher. Rows 1881-1944 are **grounded** at
  204-471 ups (z flat 3,112) right after the teleport landing, about 0.5 s
  spent at walking speed before the first jump at row 1944; rows 3100-3140
  lose 1,535 -> 873 ups in a ramp redirect that adds vz 832. A lattice cut at
  move 2081 with `seg89-ruler.txt` (the plan's own path sampled every 30 rows,
  clear 510) and the usual 31-heading jump-mode fan produced **no plan**: every
  windup printed -1 ms. Also recorded: the harness itself is healthy, a short
  fixture gate (`fixtures/cpm/ground-accel.tas --quick`) passes `VALIDATION
  PASS` under the same load that stalls the 60 s run.

## Other open items

- The rocket's CPM horizontal scale is exactly 1.2 in the QVM; the old
  1.1273 fit came from the wrong 3-unit missile box. Both are fixed in
  `src/sim.c` and confirmed by every kragle engine trace.
- Section-5 searches stop near epsilon 1.03-1.47; more time or more
  handovers may gain 1-3 s.
- Groundboosts and rocket jumps in hops need extra rockets, and the extra
  pickups are unverified in the engine.
