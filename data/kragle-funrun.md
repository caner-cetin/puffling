# kragle-funrun: current state

This file is the starting point for kragle. The older `kragle-*.md` files
are history; several of their claims are wrong (listed at the end of
`docs/tools-and-traps.md`). CPM 8 ms, gravity 800, rules
`df19125-cpm-8ms-v1`, BSP checksum `-217289684`. The CPM record is 47.416 s.

## Best plan

`build/plans/kragle-52744.tas` (local, not tracked): **52,744 ms in the
sim**, finished, no slams. The engine gate (`build/gate-kragle-52744`)
matches the first **5,020 moves**: the start, the jump onto the 78 hall,
the hall, the t7 net, section 4, the launcher pickup, the rocket jump to 77
and the first 600 moves of the last section. It is not engine-valid yet;
see "Open blocker".

| segment | CSV rows | time | distance | average |
|---|---|---:|---:|---:|
| start line to the 78 hall | 116-1362 | 9.97 s | 11,951 u | 1,199 ups |
| 78 hall to 89 (t7 net) | 1362-1977 | 4.92 s | 5,170 u | 1,051 ups |
| 89 to the launcher | 1977-3968 | 15.93 s | 17,418 u | 1,094 ups |
| launcher to the lip | 3968-4136 | 1.34 s | 1,632 u | 1,214 ups |
| rocket jump to 77 | 4136-4392 | 2.05 s | 2,898 u | 1,415 ups |
| 77 to the finish | 4392-6709 | 18.54 s | 33,609 u | 1,813 ups |

The record averages about 1,580 ups over a route of this length. The
slowest segments are the targets: 89 to the launcher (1,094) and the hall
(1,051).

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

## Shortcuts found and tested

| shortcut | result | numbers |
|---|---|---|
| 60 directly onto the 78 hall, no t3 net | used | the start search found it; the 78 landing comes at move 1,563 against 1,714 via the net |
| 78 north edge into the t7 net (*13), skipping section 3 | used | needs 1,100 ups north at the edge; lands on 89 in 249 moves; saves 13 s |
| 78 north edge into t6 (*11) to 82 | worse | 1,400 ups, and section 3 still to run |
| section 1 south pit into t9 | impossible | walled at y -9920 |
| 60 east into t7 *20 or t9 *17 | impossible | about 2,200+ ups needed |
| all three launchers | not found | needs a run along the launcher row (two 90-degree turns at 1,300 ups); searches found one or two at best, and slowly |
| ledge lip to 77, plain jump | impossible | 1,770 ups needed |
| ledge lip to 77, rocket jump | used | lands at about 1,030 ups |

## How the plan was built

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

## Open blocker

At CSV row 5019 the runner lands from vz -978 at 2,016 ups with jump held
since row 5017 (pressed in the air, released at 5016). The sim jumps on
the next move (vz 265). The engine, from an identical logged state and
command, does not jump: it applies friction for six moves (2,013 to 1,311
ups) and the run leaves the plan. Six earlier landings with the same
pattern (up to 804 ups down, 1,677 across) matched. The cause is not known
yet. Look at what differs only at this landing: the fall speed (fall
damage events), the speed, the surface under (-1826, -13651, 1280), and the
harness's command alignment.

## Other open items

- The rocket's horizontal factor 1.1273 is measured on lip shots only.
- Section-5 searches stop near epsilon 1.03-1.47; more time or more
  handovers may gain 1-3 s.
- Groundboosts and rocket jumps in hops need extra rockets, and the extra
  pickups are unverified in the engine.
