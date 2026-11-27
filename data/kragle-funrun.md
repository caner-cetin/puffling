# kragle-funrun: current state

This file is the starting point for kragle. The older `kragle-*.md` files
are history; several of their claims are wrong (listed at the end of
`docs/tools-and-traps.md`). CPM 8 ms, gravity 800, rules
`df19125-cpm-8ms-v1`, BSP checksum `-217289684`. The CPM record is 47.416 s.

## Current health-safe candidates

`build/plans/kragle/health-mega-finish.tas`: **60,584 ms in both sim and
engine**, alive, minimum health 35, final health 85. Gate:
`build/gate-health-mega-finish/result.json`. It takes the mega on 55.
The contact classifier counts two wall contacts: move 3695 at the ledge
(loss 338) and move 6999 in the last section (loss 1,558).

**Strict validation still fails at tolerance 0.02.** Of 7,691 CSV lines,
7,687 match. Divergent engine data-row ranges (0-based, header excluded):
`3626` and `7688..7689`. Row 3626 is the known rocket vz difference of
0.05 ups, followed by matching rows. The first later mismatch is at
engine row 7688, x -20828 near the finish: vx/vy differ by 1/2 ups.
The engine finishes in the same time, but the cause of these last-move
mismatches has not been established. Do not label this `VALIDATION PASS`.

`build/plans/kragle/hp-small-s5-180.tas`: **61,176 ms in both sim and
engine**, alive, final health 10. Takes large health before the rocket,
then three additional smalls on 77. Gate:
`build/gate-hp-small-s5-180/result.json`, also strict FAIL. Its divergent
engine data rows are `3626` and `7761..7763` (the gate's physical CSV-line
numbers are 3628 and 7763..7765).

All plans, CSVs, rulers and engine work directories are local artifacts.
Neither candidate beats the old unsafe 52.744 s model result or the record.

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
- 89-to-lip speed attack: `health-89-5-15.tas` reaches a launcher/lip
  goal with speed >=1,100 at move 3970, slower than the existing lip at
  move 3825. Used cut 2081, ruler `sec4-rl3-ruler.txt`, no-nav,
  max-cross 700, headings 5/range 10, jump modes plus walk-hop 1,
  h-speed 2000, goal ammo 1. A 31-heading probe found no solution in
  15 s. No new prefix was adopted.

## Other open items

- The rocket's horizontal factor 1.1273 is measured on lip shots only.
- Section-5 searches stop near epsilon 1.03-1.47; more time or more
  handovers may gain 1-3 s.
- Groundboosts and rocket jumps in hops need extra rockets, and the extra
  pickups are unverified in the engine.
