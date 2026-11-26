# kragle-funrun: the launcher, the chutes and the 77 rocket jump

Measured from `dd39eb3` plus the launch-policy, launcher and prefix
tool changes on `kragle-arc`. CPM, `df_promode 1`, 8 ms, gravity 800,
rules `df19125-cpm-8ms-v1`.

## Launch edges replay

nav stored the speed, heading and sampled flight of a launch edge but not
the steer offset or the jump pre. The edge now carries `steer` (0 none,
1 back, 2 view +90, 3 view -90, 4 forward) and `pre` (1: one ground tick
before the press) in the flight, the cache (format 3) and the ruler
annotation. `puffling launch --steer N --pre N --speed V` replays the
same loop and prints the landing move, speed and peak.

The ledge's wide link is `1400 ups yaw 248 steer 2 pre 0`, from
`6891 -3421 3672.125` to the 77 node `7083 -4813 3672.125`:

    ./build/release/puffling launch build/data/kragle-funrun.bsp \
      --from 6891 -3421 3672.125 --yaw 248 --speed 1400 --steer 2 --pre 0 \
      --to 7083 -4813 3672.125 \
      --out build/plans/kragle-edge-1400-yaw248.tas

It lands on move **136** at `7061.739 -4793.126 3672.126`, **1306.203
ups**, peak **3778.098**, a horizontal miss of **29.103** from the node
and on target. The old `arc` sweep missed it because it never tested the
steer 2/3 air control.

The chute route's mirrored edge also replays: `1400 ups yaw 292 steer 3
pre 0` from `7147 -3373 3672.125` to the node `6891 -4813 3672.125`
lands move **142** at `6920.442 -4787.114`, **1299.828 ups**, peak
**3785.157**, miss **39.204**. Both 1400-ups launch edges are physical.

| edge | landing | speed | node miss |
|---|---|---:|---:|
| 1400 yaw 248 steer 2 pre 0 | 7061.739 -4793.126 3672.126 | 1306.203 | 29.103 |
| 1400 yaw 292 steer 3 pre 0 | 6920.442 -4787.114 3672.125 | 1299.828 | 39.204 |

## The chutes are not triggers

The entity lump has **no `trigger_push`** and no `trigger_teleport` above
z 2305. The twelve teleports are the t3, t6, t7 and t9 nets at
z 2239..2305 (t9 at 2175..2241 and 895..961). Nothing touches the
chutes.

The chutes are two `textures/common/weapclip` wedges, brushes 399 and
400:

| chute | bounds x | bounds y | bounds z | top plane |
|---|---|---|---|---|
| west, platform 83/87 | 6560..6704 | -704..-648 | 3768..3896 | `(0,-0.496,0.868) d 3704.17` |
| east, platform 84/88 | 7272..7408 | -704..-648 | 3768..3896 | `(0,-0.496,0.868) d 3704.17` |

The slanted top is the walkable floor: **3865.2** at the south lip
(y -704), **3884.6** at the median, **3896.7** at the north edge. The
platform graph reports the origin heights 3908.7 and 3920.1 (floor plus
24.125), which is where the 3908/3920 numbers come from.

The sim collides with the wedges like any brush. The nav models them as
floors and launch sites, not pad edges, because there is no trigger. The
platform graph's only chute edges are local:

| edge | flights | min ups | gap | drop |
|---|---:|---:|---|---:|
| 83 -> 79 | 79 | 320 | 236..537 | 237 |
| 83 -> 84 | 8 | 1000 | 566..722 | 0 |
| 83 -> 86 | 27 | 640 | 546..561 | 173 |
| 83 -> 87 | 16 | 320 | 54..57 | -11 |
| 84 -> 79 | 86 | 320 | 178..551 | 237 |
| 84 -> 83 | 6 | 1000 | 554..688 | 3 |
| 84 -> 85 | 27 | 640 | 492..551 | 173 |
| 84 -> 88 | 16 | 320 | 54..57 | -11 |

All of them return to the ledge. The nav route from the chute
`7336 -676 3920.1` to the finish is **2616 floors, 43685 units**: it
drops to `7227 -677 3672.1`, runs south to the lip `7147 -3373 3672.1`,
and then uses `# launch at 1400 ups yaw 292 steer 3 pre 0`. The route
carries 750 ups at that lip, **650 short** of that launch. The chute
adds no exit.

## The standing rocket jump

`stand 80, jump 80, fire 92` from the launcher at
`7136 -1696 3672.125` with the game's `fire_rocket` model (900 ups,
50 ms prestep) peaks at **3891.7**, not 3866.6. The old sim's 3866.6
peak was the missing prestep; the same fire now peaks 17.0 under the
median chute origin 3908.7, and its feet at **3867.7** are **2.5 above**
the south lip floor 3865.2. The box top is 3923.7. The 42 units are the
old model's origin difference, not a physical lip.

The fire tick sweep, same stand and jump:

| fire tick | peak |
|---:|---:|
| 80 | 3946.1 |
| 84 | 3944.3 |
| 88 | 3928.8 |
| 92 | 3891.7 |
| 96 | 3866.6 |
| 100 | 3840.1 |
| 114 (jump apex) | 3784.5 |

A later fire is worse. An earlier fire clears the median. The limiting
distance is horizontal: the launcher at `7136 -1696` to the east
chute's south lip `7336 -704` is **1027.6 units**, and the standing jump
moves 9. The hall lane runs north to y -690 at x 7136 and the chute is
128 units east, so a running entry is possible, but the chute then drops
back to the hall.

## The 77 rocket jump and the full plan

The engine-gated ledge plan passes 33.0 units from the second launcher
at `6880 -1696 3696` (closest row 5984 at `6846.97 -1695.68 3717.49`),
inside the pickup box. The sim now models all three launchers; the plan
picks that one up. The third launcher at 7136 is the one the old single
origin stored, so the route never had the launcher before this change.

The last grounded state before the gap is prefix tick **6229**:
`7150.974 -3377.039 3672.268`, velocity `-3 -787 -12`, **787.006 ups**.
The rocket jump fires on the first move after the cut, while the runner
is still over the ledge floor:

    ./build/release/puffling arc build/data/kragle-funrun.bsp \
      --prefix build/plans/kragle-after90-lattice.tas --prefix-ticks 6229 \
      --prefix-weapon 5 --prefix-weapon-from 5990 \
      --yaw -90 --jump1 0 --fire 0 --ticks 400 \
      --box 6848 7168 -6336 -4800 3670 3675 \
      --out build/plans/kragle-after90-rocket77.tas

Peak **4020.1**, landing move **242** at `7145.157 -5081.670
3672.125`, **878.0 ups**, on platform 77. The sim's push is +452.5 vz
and -91 vy; this later becomes the gate's blocker.

The suffix search hands over at the landing tick 6672 and uses the nav
ruler from `7144.59 -4941.93 3672.125` to the finish:

    ./build/release/puffling nav build/data/kragle-funrun.bsp \
      --from 7144.59 -4941.93 3672.125 --pads --max-launch-speed 1600 \
      --out build/plans/kragle-after77-nav.txt
    ./build/release/puffling lattice build/data/kragle-funrun.bsp \
      --ruler build/plans/kragle-after77-nav.txt \
      --prefix build/plans/kragle-after90-rocket77.tas \
      --cut-tick 6672 --cut-offset 0 --time 180 --max-states 250000 \
      --headings 31 --heading-range 150 --walk-hop 24 --jump-modes \
      --bucket 0.5 --tick-cap 300 --max-launch-speed 1600 --no-nav \
      --out build/plans/kragle-after77-lattice-prestep.tas

The full plan rolls **10387 moves** (200 settle included), `started 1
finished 1 dead 0`, run **80560 ms**, 17 hops. The last position is
`-20848.96 -7604.63 2820.14` at 1094.4 ups. `contacts` reports one wall
slam, move 6365 at `7154 -2963 3680`, normal `(-0.92 0 0.39)`, loss
**582** ups (978 -> 825), `pm 0`; the other 487 blocking contacts are
floors and grazes.

## The engine gate

The 6288-move ledge prefix still gates clean at 0.02 in
`build/gate-kragle-lattice-90-recheck`: **6288 matched, 0 divergent**.

The full plan's gate is `build/gate-kragle-full-prestep`:

- 6230 moves matched, then divergence at the rocket's fire move.
- Engine row 6230: `7150.95 -3383.34 3674.40`, velocity
  `8.54 -791.07 763.90`. The boost is on the fire move.
- Sim row 6230: the same position with velocity `-3 -787 264`, the jump
  only. The sim's boost is two moves later, row 6232:
  `-3.41 -878.07 716.48`.
- The engine's push is `+11.54 -4.07 +499.9`; the sim's is
  `-0.41 -91.07 +452.5`.

The engine's missile uses `CalcMuzzlePoint` (origin + viewheight 26 +
forward 14) and `trTime = level.time - 50`; the first trace is already
through the floor and the boost is point blank. The sim starts at the eye
with the 50 ms prestep and still needs two moves; the horizontal push
also differs. This is the exact blocker to the gate, not the chute.

## Per-link table

| link | requirement | carried | result |
|---|---:|---:|---|
| ledge lip to 77, normal jump | 1770 ups | 750 | 1020 short, t7 net |
| ledge lip back to 96, normal jump | 890 ups | 762 | 128 short |
| ledge lip to 77, rocket jump | 787 at the cut | fire 0 | lands 878 on 77 |
| launcher to east chute lip, standing | 1027.6 units horizontal | 9 | blocked |
| east chute lip, fire 92 | floor 3865.2 | feet 3867.7 | clear |
| east chute lip, fire 114 (apex) | floor 3865.2 | peak 3784.5 | 80.7 short |
| chute to finish | 1400-ups launch at the lip | 750 | 650 short, dead end |
| full plan, sim | finish | 80560 ms | finished 1, one 582-ups wall slam |
| full plan, engine | 0 divergent at 0.02 | 6230 matched | rocket boost 2 moves late, 3957 divergent |
