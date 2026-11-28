# CPM physics and techniques

What the simulator models, with numbers, where it lives in the code, and how
sure we are. "Engine-gated" means a plan using it matched the engine's
per-command trace at 0.02. "Measured" means fitted to engine traces without
reading the game code. "Unverified" means it follows id's source or a wiki
but no gate has exercised it yet.

All of it is DeFRaG 1.91.25, `df_promode 1`, 8 ms moves (`pmove_msec 8`,
`sv_usercmdStep 8`), gravity 800 unless the server says otherwise.

## The constants

| quantity | value | source |
|---|---|---|
| ground accelerate | 15 (the QVM's promode branch, `PM_WalkMove`) | `bg_pmove_cpm.c` `CPM_PM_ACCELERATE` |
| ground friction | 6, stop speed 100. DeFRaG keeps VQ3's 6, not CPMA's 8 | same file, measured on a demo |
| air accelerate | 1 | `CPM_PM_AIRACCELERATE` |
| air-stop accelerate | 2.5 when the velocity's projection on the wish direction is negative | `CPM_PM_AIRSTOPACCELERATE` |
| side-strafe accelerate | 70, with the wish speed capped at 30 | `CPM_PM_STRAFEACCELERATE`, `CPM_PM_WISHSPEED` |
| air control | 150 (`k = 32*150*dot^2*dt`), only with forward or back alone | `CPM_PM_AIRCONTROL` |
| jump | 270 ups; added to vz when already rising | `PM_CheckJump` |
| double jump | +100 ups when a jump comes within 400 ms of the last | `CPM_PM_JUMP_Z`, `CPM_JUMPTIME` |
| walk speed | 320, 416 with haste (x1.3) | `ps.speed` |
| step | 18 units | `STEPSIZE` |
| trigger_teleport | touched when a zero-length box trace of the player box against the trigger model starts solid (`SV_EntityContact`); the sim runs the same trace after a bounds check | `src/sim.c`, teleports |
| velocity | the engine snaps velocity to integers every frame with `rint`: ties go to the even integer (-2246.5 becomes -2246). The sim used to round ties away from zero, which split one kragle plan from the engine by 1 ups and lost the run | `trap_SnapVector` in `src/snap.c`, the engine's `Sys_SnapVector` |

## What each key pattern does in the air

This is the single most important table for speed. Getting it wrong held
every kragle search at 1,000-1,300 ups for weeks.

| keys | wish speed | accel | push per 8 ms move | use |
|---|---|---|---|---|
| side only (A or D) | 30 | 70 | 16.8 ups, mostly across the velocity | turning: about 120 deg/s at 1,000 ups, 80 at 1,500 |
| forward plus side (W+A or W+D) | 320 (416 with haste) | 1 | 2.56 (3.33 with haste) | gaining speed on a straight |
| forward only (W) | 320 | air control | turns without speed change | slow turns only: about 7 deg/s at 1,500 ups |

The speed a move can add at the optimal view angle is about
`L * (2w - L) / (2v)` with `L = accel * w * dt`. At 1,000 ups that is 0.36
ups per move for the side strafe and 0.82 (1.38 with haste) for W+strafe.
Measured on the kragle hall: side-strafe hops gained 34 ups/s, W+strafe
hops 140 ups/s.

So: side strafe to turn, W+strafe to run straight. The hop controller
(`hopGraphRollMode`, `src/hop.c`) now picks per move whichever leaves more
velocity along the aim heading. `PUFFLING_SIDE_ONLY=1` restores the old
side-only law for comparison. The analytic yaws are in `src/cpmact.c`:
`cpmActStrafeYaw` (side strafe at its clamp) and `cpmActDiagonalYaw` (W+strafe
at its clamp). The half-beat (alternating sides every move once aligned)
keeps a straight line while gaining.

## Jumps

- **Jump timing.** `PM_CheckJump` needs `upmove >= 10` and no
  `PMF_JUMP_HELD`. The flag clears on any move with `upmove < 10`, so a held
  key must be released for one move between jumps. Pressing in the air does
  not set the flag; only a jump does.
- **Pre-press.** Pressing jump during the descent and holding it through the
  landing jumps on the first grounded move, with no friction move. The hop
  controller does this (`hopAirPress`). Engine-gated at landings up to 804
  ups down and 1,677 ups across. The apparent failure at 978 down and 2,016
  across on kragle was death from fall damage, not a jump-timing exception.
- **Double jump.** A jump within 400 ms of the previous one adds 100 ups.
  Off a ramp or a step while still rising, the 270 is added to the current
  vz, so ramp doubles reach 800+ ups up (kragle 44: vz 412 then 830).
- **Ramps and trimps.** Landing on or running up a slope clips the velocity
  onto the plane; a jump there keeps the clipped vz. `hopGraphRoll` rides an
  up-slope instead of jumping when the walk move's redirect predicts more vz
  than 270 (`searchSlopeRedirect`). That comparison is the VQ3 jump: in CPM
  the 270 (and the 100 double) adds to the clipped vz, and the ride pays
  ground friction, about 65 ups a move at 1,600 ups. `PUFFLING_RAMP_JUMP=1`
  jumps on the first grounded move of an up-slope instead. On
  bull-highway's right-lane ramp the ride left at 1,273 ups; the jump is
  the record's ramp double, vz about 875 at 1,700 ups, and took the
  engine-verified run from 21.328 s to 18.856 s. Off by default, so older
  plans and searches stay byte-identical.
- **Circle jump.** On the ground the 15 accelerate at 320 wish speed builds
  about 490 ups before the first jump. The lattice's prestart windup finds
  it.

## The landing window and skims

A landing faster than 200 ups down sets `PMF_TIME_LAND` and `pm_time` 250.
While it runs, `PM_SlideMove` restores the pre-collision velocity, so a
wall contact costs nothing. At 8 ms that is 31 moves. A face that ends
inside the window can be skimmed; a long wall cannot. Search with
`--skims` (or `PUFFLING_SKIMS=1`). Engine-gated on earlier courses.

## Knockback, groundboost and teleports

`G_Damage` sets `PMF_TIME_KNOCKBACK` for `2 * knockback` ms (50 to 200).
While it runs, `PM_Friction` skips ground friction and the walk move keeps
the 15 accelerate. A rocket at the feet while grounded is a groundboost:
up to 200 ms of frictionless ground acceleration. Not a search action yet.

A teleporter sets the origin to the destination plus one unit up, the
velocity to 400 along the destination's yaw, the view yaw to it, and
`pm_time` 160 with `PMF_TIME_KNOCKBACK`. Everything after a teleport
depends on that fixed movement state and the clock (movers). Health, ammo
and item respawn state carry over. Check them after each splice; see
`docs/tools-and-traps.md`.

## Overbounces

At certain fall heights the landing trace misses the floor and the fall
speed is kept: straight up with no horizontal speed (VOB), into horizontal
speed with a jump (HOB), or from a hover 0.15-0.25 units above a floor
(sticky). `puffling ob` surveys the drop bands; `PUFFLING_WALKOFF=1` lets
the hop walk off a ledge into a band. Engine-gated on earlier courses.
Rarely useful on a fast line, because it needs near-zero horizontal speed
or an exact drop.

## Rockets

All in `simStep` (`src/sim.c`). Engine-gated at kragle's lip unless noted.

- **Pickup.** `BG_PlayerTouchesItem`: the origin within x -50..+44 and y, z
  within 36 of the item. Each `weapon_rocketlauncher` gives its `count` as
  ammo, and touching one while already holding the launcher still adds the
  ammo (`Pickup_Weapon`, `Add_Ammo`, cap 200). Each item respawns after its
  entity's `wait` seconds, default 5 for weapons; `wait -1` disables respawn.
  **The extra-pickup ammo is unverified** in the engine.
- **Weapon switch.** The plan carries a weapon column; `PM_Weapon` runs the
  drop and raise delay. Select the launcher early (`arc --prefix-weapon 5
  --prefix-weapon-from T`).
- **The missile.** 1000 ups under CPM. It starts at `CalcMuzzlePoint`: the
  snapped origin plus viewheight 26 plus 14 forward, snapped again. Its
  first position is 50 ms along (`MISSILE_PRESTEP_TIME`). `fire_rocket`
  leaves the spawned entity's mins/maxs at zero, so the trace is a point
  (`MASK_SHOT`). A 3-unit box was the model's earlier assumption; it put
  the kragle lip explosion 3 units high and low on vertical push. Refire is
  800 ms.
- **The impact.** `G_MissileImpact` snaps the impact toward the muzzle with
  `(int)v`, plus one when the muzzle is beyond it. Truncation toward zero
  makes that a move of up to two units on negative axes. This was a
  13.8-ups horizontal error before it was modelled.
- **The push.** `G_RadiusDamage`: 100 damage over a 120 radius, falling off
  from the entity's linked bounds, direction from the explosion to the
  runner's **unsnapped** origin with 24 added to z, impulse `1000 * kb / 200`,
  so 500 ups point blank. The bounds are `absmin/absmax`: the snapped origin
  plus the view box, expanded by one unit in `SV_LinkEntity`, so a point
  explosion at the feet still reaches full damage. Self-damage is halved
  after the knockback.
- **CPM horizontal factor.** After normalizing the push direction, CPM
  scales x and y by exactly 1.2 and leaves z (`G_Damage` 131200..131239 of
  the pinned QVM). The earlier 1.1273 was a fit that compensated for the
  wrong 3-unit missile box, so it matched one lip geometry only.
- **Search use.** `arc --fire T` for a single rocket jump.
  `PUFFLING_ROCKETS=jump` fires on each hop's takeoff, aimed behind the
  runner at `PUFFLING_ROCKET_PITCH` (default 70);
  `PUFFLING_ROCKETS=1` fires straight down while descending. Both need ammo.

## Items, triggers and hazards

- **Health.** `simPlacePlayer` spawns at 125 with maximum 100.
  `ClientTimerActions` decays excess health by 1 per second, including the
  settle moves. `simStep` applies 5 for `EV_FALL_MEDIUM`, 10 for
  `EV_FALL_FAR`. Rocket self-damage is half the integer radius damage,
  truncated and at least 1; knockback uses the integer damage before halving.
  At health <= 0 the sim ends the rollout. Kragle's old 52,744 ms plan dies
  at move 5,220, matching the engine. Replaying `PM_DEAD` at that move
  reproduces the engine's friction and extra 20-ups-per-move slowdown.
- **Health items.** The normal/small/large/mega quantities are 25/5/50/100.
  Small and mega are grabbable below twice max health and cap there (200);
  normal and large are grabbable below max and cap there (100). Entity
  `count` overrides the amount, not the grab rule. Touch bounds are the same
  as weapons. Entity `wait` overrides the default 35-second respawn;
  kragle's health and launchers use `wait 1`. The item rules follow id's
  `BG_CanItemBeGrabbed`, `Pickup_Health` and `Touch_Item`; new pickup routes
  still need an engine gate. `rollout --csv` appends a `health` column.
- **Haste.** `ps.speed` 416. Its duration is the item's `count`; kragle's
  are 999 s, so it lasts the run. Check the count on every map.
- **Timer triggers.** Start and finish are zero-length box overlaps after
  the move. The finish adds up to one 8 ms tick between sim and engine.
- **`trigger_hurt`** kills on overlap. The nav drops floors under it.
- **Water.** `PM_SetWaterLevel` reads point contents. CPM swimming uses
  acceleration 5 and caps wish speed at 0.585 of `ps.speed` for waterlevel 1,
  0.54 for levels 2/3 (QVM `PM_WaterMove` fn@27411, instructions
  27555..27618). Wading interpolates that scale by `waterlevel/3`, in float
  arithmetic (`PM_WalkMove` 29206..29250). Water friction subtracts
  `0.5 * speed * waterlevel * dt`; ground friction applies only at levels
  0/1 (`PM_Friction` 26043..26049). Deep swimming and bottom contact are
  engine-confirmed by kragle's finish traces. Shallow caps are QVM-proved,
  not separately engine-gated. The former VQ3 swim cap/acceleration (0.5/4)
  caused the last-move differences on the 60.584 s and 61.176 s candidates;
  the missing deep-water ground-friction guard caused the 62.864 s tail.
  Liquid-flagged brushes include DeFRaG trigger volumes. The sim caches
  their bounds and skips point-contents tree walks away from them.
- **Lava and slime** end the run in the sim.

## Movers

`func_bobbing` brush models move by `TR_SINE` at the server time:
`base + sin((t - duration*phase) / duration * 2pi) * height`. The sim traces
every brush of the model at the command's time (`simTraceBoxAt`).
`PUFFLING_NO_MOVERS=1` turns them off for comparison. A plan's validity near
a mover depends on the clock, so shifting a prefix by any time that is not a
multiple of the mover period can break a spliced tail near it.

## Techniques not implemented

- **Groundboost** as a search action (the physics is in the pmove).
- **Plasma, grenade and BFG jumps, plasma climbs.** Only the rocket is
  modelled. Add the weapon before routing a map that has one.
- **Sticky wall / rebounce** (accumulating speed against a wall, released
  by a splash).
- **High wall jump** (re-jumping at a 100-125 unit ledge).
- **Rocket jumps toward a wall** (horizontal wall shots, about 500 ups).
- **Multi-rocket stacks** (double and triple rocket jumps).

Sources: the defrag.racing wiki's technique, groundboosting, overbounce and
weapon pages (built from the q3df.org wiki), Jelvan1's q3df-doc physics
document, and the pinned QVM through `tools/qvm_disasm.py`.
