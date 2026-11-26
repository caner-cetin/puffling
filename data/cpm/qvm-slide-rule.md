# The DeFRaG CPM stair and slide rule, read from the pinned QVM

DeFRaG is not open source. The rule below comes from the instructions of the
QVM the movement records actually run, not from a decompilation, a wiki, or
CPMA's notes. CPMA's notes were used only to know what to look for.

## The file

```
mkdir -p /tmp/defrag-qvm
unzip -p gamedata/movement/current/defrag/core.pk3 vm/qagame.qvm > /tmp/defrag-qvm/qagame.qvm
shasum -a 256 /tmp/defrag-qvm/qagame.qvm
```

SHA-256 `0f0e21d163e496ff9b898fc9b70be0272d481a480f2700f4ecf5e63c7246459b`
(the hash the site server's `sv_defrag.c` pins), 542052 bytes.

Header, read the way `third-party/odfe/code/qcommon/vm.c` reads it:

| field | value |
|---|---|
| vmMagic | 0x12721444 (`VM_MAGIC`) |
| instructionCount | 167766 |
| codeOffset | 32 |
| codeLength | 500828 |
| dataOffset | 500860 |
| dataLength | 10412 (the byteswapped int pool) |
| litLength | 30780 (the string literals) |
| bssLength | 1715964 |

The VM image is `data[0..dataLength)` followed by `lit[0..litLength)`.
`OP_CONST` pushes its operand word, so a float literal appears as a `CONST`
whose operand is the float's bit pattern, and `OP_CALL`, `OP_JUMP` and the
branch opcodes carry an **instruction index**, which the interpreter maps
through `vm->instructionPointers[]` to the word index it runs. Those two
numberings are not the same and mixing them up moves every target.

## The decoder

`puffling/tools/qvm_disasm.py`. It decodes the whole code segment from the
opcode table and operand widths in `third-party/odfe/code/qcommon/vm_local.h` and
`vm_interpreted.c` (`OP_ENTER`, `OP_CONST`, `OP_LOCAL`, `OP_LEAVE`, the
comparisons and `OP_BLOCK_COPY` are 4-byte operands; `OP_ARG` is one byte).
It resolves `OP_CONST` to the int, the float and (for addresses past
`dataLength`) the literal string, and resolves `OP_CALL`, `OP_JUMP` and
every branch to instruction, byte and word positions.

```
python3 tools/qvm_disasm.py /tmp/defrag-qvm/qagame.qvm --verify
python3 tools/qvm_disasm.py QVM --func 35236          # one function
python3 tools/qvm_disasm.py QVM --find-float 18.0     # CONST immediates and data slots
python3 tools/qvm_disasm.py QVM --strings promode
python3 tools/qvm_disasm.py QVM --callers 34228
```

`--verify` on the pinned file prints 167766 instructions and 500828 bytes,
which is exactly `instructionCount` and `codeLength`.

The OpenArena VQ3 `qagame.qvm` from `gamedata/baseoa/pak6-patch088.pk3`
(`vm/qagame.qvm`, 757008 bytes) is a legitimate GPL reference and was used
to validate the decoder and to recognise functions: its `PM_StepSlideMove`
(instruction 106326) contains the `18.0`, `1.0` and `0.7` immediates and the
same `ENTER 204` frame as DeFRaG's, and its `PM_SlideMove` (105306) has the
same five `1.001` sites. The OpenArena file ends with one zero padding byte
after its last instruction; the decoder reports that as padding, not as an
instruction.

## What the QVM contains

There is one pmove, not two. `Pmove` (instruction 34046, byte 102071) chops a
command into at most 66 ms pieces and calls `PmoveSingle` (33244, byte 99784);
`PmoveSingle` calls `PM_GroundTrace` (30681, byte 92354) at the start and at
the end, and the movement functions in between. VQ3 and CPM share all of
them. CPM is a state bit, `pm_flags & 0x8000`, tested in the movement code;
the sim's CPM copy (`Pmove`) is only ever run in that mode, so the port
tests the state that changes per frame instead of the bit.

The functions this port touches:

| function | instruction | byte | frame |
|---|---|---|---|
| `PM_StepSlideMove` | 35236 | 105492 | 204 |
| `PM_SlideMove` | 34228 | 102594 | 344 |
| `PM_ClipVelocity` (3D) | 25874 | 78663 | 40 |
| `PM_ClipVelocity` (x, y) | 6562 | 20333 | 40 |
| `PM_CheckJump` | 26889 | 81533 | 28 |
| `PmoveSingle` | 33244 | 99784 | 88 |
| `Pmove` | 34046 | 102071 | 32 |

`PM_SlideMove` is upstream Quake III's algorithm. A normalised instruction diff
against OpenArena's (opcodes and `CONST` values, local and branch operands
dropped) shows no promode branch and no constant that differs: only the
compiler's choice of temporaries. It is kept as is.

## The rising step-up

`PM_StepSlideMove` traces down `STEPSIZE` from the pre-move origin and then
runs upstream's test at instructions 35327-35357 (bytes 105771-105857):

| instruction | byte | code |
|---|---|---|
| 35327-35334 | 105771-105790 | `ps->velocity[2]` (ps + 40), `0`, `LEF 35389` |
| 35335-35338 | 105795-105806 | `trace.fraction` (trace + 8), `1.0`, `EQF 35358` |
| 35339-35357 | 105811-105857 | `dot(trace.plane.normal, up)` (trace + 24 and the unit z), `0.7`, `GEF 35389` |

So VQ3 refuses the step while rising if nothing is below (`fraction == 1.0`)
or the floor is steeper than 0.7, and takes it otherwise. Upstream.

DeFRaG then runs a promode block at 35358-35388 (bytes 105862-105956), which
is reached only when upstream's test would refuse:

| instruction | byte | code |
|---|---|---|
| 35358-35367 | 105862-105887 | `pm_flags & 0x8000`, `0`, `EQ 35740`: not promode, return |
| 35368-35379 | 105892-105923 | `ps->velocity[2]`, `CONST 0x43b90000` (370.0), `GTF 35387`: above 370, return |
| 35380-35386 | 105928-105946 | `*(int *)(ps + 224)`, `0`, `GTI 35389`: the 400 ms window is open, step |
| 35387-35388 | 105951-105956 | otherwise return |

`ps + 224` is `stats[10]`. It is written by `PM_CheckJump` at instruction
27052 (byte 81933) to 400 and counted down in `PmoveSingle` at 33909-33929
(byte 101693-101748) by `pml.msec` (the bss global at 0x12d820, which is
`pml.msec`; `pml` starts at 0x12d7f8, the same base the pmove uses for
`pml.forward` and `pml.groundTrace`).

In one sentence: **in CPM a rising runner steps up where VQ3 would refuse,
as long as the vertical speed is at most 370 ups and a jump happened within
the last 400 ms.**

## The closing clip

The same function's final down trace ends with upstream's
`if (trace.fraction < 1.0) PM_ClipVelocity(velocity, trace.plane.normal, velocity, OVERCLIP)`
at instructions 35604-35671 (bytes 106617-106788), but the clip is chosen:

| instruction | byte | code |
|---|---|---|
| 35612-35621 | 106617-106642 | `pm_flags & 0x8000`, `0`, `EQ 35652`: not promode, 3D clip |
| 35622-35629 | 106647-106666 | `*(int *)(ps + 228)`, `0`, `EQ 35652`: zero, 3D clip |
| 35630-35650 | 106671-106727 | call 6562 with `1.001` (the `CONST 0x3f8020c5` at 35645) |
| 35652-35670 | 106733-106788 | call 25874 with `1.001` (at 35667) |

`ps + 228` is `stats[11]`. `PM_CheckJump` sets it at instruction 27042-27048
(byte 81990-82008) when a jump is taken while `stats[10]` is still positive,
that is, on the second jump inside the 400 ms window. `PmoveSingle` clears it
at 33932-33946 when the window has run out.

The two clip functions differ in one loop bound and nothing else. Both
compute `backoff = dot(in, normal)`, multiply by `overbounce` when it is
negative and divide when it is not, then subtract `normal[i] * backoff`:

* 25874 (the upstream body): `i < 3` (instruction 25991 pushes 3, 25992
  branches while `i < 3`).
* 6562: `i < 2` (instructions 6679-6680). The z component is untouched.

In one sentence: **after a double jump, for the rest of the 400 ms window,
the step's closing clip only touches x and y, so the vertical speed the step
was taken for survives.** Without the double jump the clip is upstream's and
zeroes the rising speed on a floor, which is what move 100 of the frontier
plan shows.

## The jump itself

`PM_CheckJump` (26889) is worth recording because the window is what the two
rules above depend on. After upstream's checks:

| instruction | byte | code |
|---|---|---|
| 26992-26999 | 81951-81971 | rising and promode: `velocity[2] += 270` |
| 27002-27008 | 81878-81896 | otherwise `velocity[2] = 270` |
| 27009-27018 | 81897-81922 | not promode, skip the window |
| 27022-27041 | 81934-81989 | `stats[10] > 0`: `velocity[2] += 100` |
| 27042-27048 | 81990-82008 | `stats[11] = 1` |
| 27049-27055 | 82009-82027 | `stats[10] = 400` |

The C port already had the +270 and +100 and the 400; the `stats[11]` mark
and the clip choice are new.

## What the QVM also does, and why it is not ported

`PM_GroundTrace` has one DeFRaG addition in the landing branch, at
instructions 31008-31048 (bytes 93309-93429): on the frame the ground is hit,
if `stats[12] & 512` or `trace.surfaceFlags & 0x80000`, it clips the velocity
to the ground plane with 1.001. It is not in the port because nothing on this
map can trigger it: no instruction writes `*(int *)(ps + 232)` anywhere in the
QVM (the only reads are the two in this block), so the stat side is always
zero, and 0x80000 is not one of the engine's surface flags (`SURF_DUST` is the
highest at 0x40000); the surfaces the frontier plan touches do not set it.
If a map starts using that flag, this is the block to port.

## The gate

The plan has 499 command rows; the simulator's 549 steps are those plus the
50 step spawn settle (the engine's CSV holds 499 states plus its spawn line).
The CPM gate uses the oDFe trace build:

```
cmake -S . -B build/engine-cm -DCMAKE_BUILD_TYPE=Release
cmake --build build/engine-cm
./build/engine-cm/puffling gate --map build/data/df_cpma3x-4.bsp --map-name df_cpma3x-4 \
  --plan build/data/cpm/cpma3x-4-frontier.tas --quick \
  --work /tmp/cpma3x4-frontier
```

It matches 499 of 499 states and the gate prints `VALIDATION PASS`. The
older float build matched 390 of 499; it is historical and no longer part
of the tree. Its first state without a match is state 390, produced by the
command out of

    origin 783.13 1939.59 -415.93   velocity 127 -398 -85

where the engine is at `786.41 1929.30 -418.12 v 103 -322 -68` and the float
sim is at `786.48 1929.09 -415.93 v 105 -328 0`.

The cause is a collision-plane tie, not another rule. The ground trace at
the start of the move (`PM_GroundTrace`, origin down 0.25, the player box
`(-15,-15,-24)..(15,15,32)`, `MASK_PLAYERSOLID`) starts at
`(783.127014, 1939.590820, -415.932098)` and ends at
`(783.127014, 1939.590820, -416.182098)`. A ramp meets a flat ledge exactly
at the box's contact point, and the two builds pick different planes:

| build | fraction | plane normal | end point |
|---|---|---|---|
| float (historical) | 0 | 0 0 1 (flat ledge) | 783.127014 1939.590820 -415.932098 |
| oDFe double | 3.9054863e-05 | 0.554704249 0 0.832047582 (ramp) | 783.127014 1939.590820 -415.932098 |

Both planes report the same end point. The float rounding puts the flat
plane's enter fraction at or below zero; the double build puts the ramp's at
+3.9054863e-05 (0.25 x that is 9.76e-06 units down). The old float build
walks, and the ground clip zeroes `vz`; the engine's double trace stays on
the ramp and in the air, so its next state keeps `vz -68`.

`puffling/src/cm_trace_odfe.c` is a copy of
`third-party/odfe/code/qcommon/cm_trace.c` with one change: the visit stamp
is the thread-local `cmStamp` the parallel searches rely on. The arithmetic
is oDFe's: `dist`, `d1`, `d2`, `t`, `t1`, `t2` and `offset` are double, and
the brush and tree plane dot products are DP. Both `build/release/puffling`
and `build/engine-cm/puffling` compile it, so searches and gates use the
same trace.

Forcing the ramp normal at that one move (`PUFFLING_FORCE_RAMP`, a temporary
experiment, not committed) reproduced the engine through state 462, and the
same seam appeared again at state 463 (`origin 972.95 1439.13 -495.93`, ramp
`n 0 0.555 0.832`). The double trace removes both seams at once: the plan
runs along ramp/ledge contacts, and this was never a missing QVM rule.

The CPM Stone Halls plan (15808 ms, 15840 in the engine) still gates with
0 divergent, and its rollout CSV is byte identical to the build before this
change. The 14368 ms VQ3 plan is a historical artifact and no longer runs
through this toolchain.

## Reproducing the regressions

```
./build/engine-cm/puffling gate --course tatmt-s1 --plan build/plans/tatmt-s1-cpm-15808.tas \
  --out /tmp/gate-cpm/result.json --work /tmp/gate-cpm
just tas-test
```

The 32 ms plan above is historical; the current suite runs at 8 ms.

## The movement functions, read from the same QVM

The slide rule above needed `PM_StepSlideMove`, `PM_SlideMove`,
`PM_ClipVelocity`, `PM_CheckJump` and `PmoveSingle`. The CPM action
model needed the rest, and they were read the same way, from the pins
`0f0e21d1...` and the decoder in `puffling/tools/qvm_disasm.py`.

| function | instruction | byte | frame |
|---|---|---|---|
| `PM_Friction` | 25995 | 78992 | 60 |
| `PM_Accelerate` | 26269 | 79787 | 40 |
| `PM_AirMove` | 27932 | 84482 | 116 |
| `CPM_PM_Aircontrol` | 6683 | 20662 | 56 |
| `PM_WalkMove` | 28953 | 87373 | 148 |

### PM_Accelerate (26269)

```
currentspeed = dot(ps->velocity + 32, wishdir)        // 26279-26313
addspeed     = wishspeed - currentspeed               // 26314-26320
if (addspeed <= 0) return                             // 26321-26326
accelspeed   = accel * pml.frametime * wishspeed      // 26327-26336
if (accelspeed > addspeed) accelspeed = addspeed      // 26337-26345
for (i = 0; i < 3; i++) velocity[i] += accelspeed*wishdir[i]   // 26346+
```

`pml.frametime` is the float at bss `0x12d81c`; `pml.msec` is
`0x12d820`. The constants are the arguments, not literals.

### PM_AirMove (27932)

`wishspeed = |wishvel| * PM_CmdScale` (28033-28052). Then the CPM
branch is entered only when `ps->pm_flags & 0x8000` (28053-28062), and
runs:

| instruction | byte | code |
|---|---|---|
| 28063-28066 | 84869-84880 | `wishspeed2 = wishspeed` (the pre-clamp value) |
| 28067-28070 | 84881-84892 | `accel = *(float*)0x14b0` (pm_airaccelerate = **1.0**) |
| 28082-28106 | 84893-84988 | `dot = v.wishdir`; if `dot < 0`, `accel = 2.5` |
| 28115-28122 | 85009-85036 | `movementDir == 2 || movementDir == 6`? |
| 28123-28132 | 85041-85078 | `wishspeed = min(wishspeed, 30)`; `accel = 70` |
| 28133-28142 | 85079-85107 | `PM_Accelerate(wishdir, wishspeed, accel)` |
| 28144-28153 | 85109-85137 | `CPM_PM_Aircontrol(pm, wishdir, wishspeed2)` |

The non-promode path (28157-28167) calls `PM_Accelerate(wishdir,
wishspeed, *(float*)0x14b0)`; there is no 30/70 branch.

### CPM_PM_Aircontrol (6683)

`movementDir` is `ps+88` (6684-6699): the function returns unless it is
0 or 4, and unless `wishspeed != 0` (6700-6705). It saves
`velocity[2]`, zeroes it, normalizes the horizontal velocity
(6706-6730), takes `dot = v.wishdir` (6744-6778), returns when `dot <= 0`
(6779-6782), and turns with

```
k = 4800 * dot * dot * pml.frametime      // 6783-6794: the literal is 4800 = 32*150
v = normalize(v * speed + wishdir * k) * speed
```

then restores `velocity[2]`. The aircontrol constant is therefore
**150**, folded into the 4800 immediate, and nothing here adds speed.

### PM_Friction (25995) and the gravity

`vel = ps+32`; `vec = vel`, `vec[2] = 0` when `pml.walking`
(25996-26013); `speed = |vec|`; `speed < 1` zeroes x/y and returns.
The ground block (26040-26106) is:

```
drop = 0
if (!pml.walking) skip
if (groundTrace.surfaceFlags & 2) skip       // SURF_SLICK
if (pm_flags & 0x40) skip                    // PMF_TIME_KNOCKBACK
control = max(speed, *(float*)0x149c)        // pm_stopspeed = 100.0
drop += control * *(float*)0x14bc * frametime // pm_friction = 6.0
```

There is no `waterlevel <= 1` gate around the ground block. The water
block (26107-26164) adds, for promode, `0.5 * speed * waterlevel *
pm_waterfriction * frametime` (the 0.5 literal at 26127), and for VQ3 the
unhalved `speed * waterlevel * pm_waterfriction * frametime`. Flight
uses `pm_flightfriction` (`0x14c4` = 3.0), spectator `0x14c8` = 5.0.
Then `newspeed = max(speed - drop, 0) / speed` scales all three
components.

Gravity is in `PM_SlideMove` (34228), only when its `gravity` argument
is set: `endVelocity = v - (float)*(int *)(ps + 48) * frametime`, the
position move uses `(v + endVelocity) * 0.5`, and the post-move velocity
is `endVelocity`. `ps+48` is `gravity`, an int; the QVM does not fix its
value. `df_promode` does: the command body (fn@6894) formats and sets
`g_speed 320`, **`g_gravity 800`**, `g_knockback 1000`, and the other
CPM server settings.

### The static movement slots

Read from the data segment (little-endian words, the way the engine's loader
byteswaps them):

| slot | value | variable |
|---|---|---|
| `0x149c` | 100.0 | pm_stopspeed |
| `0x14a0` | 0.25 | pm_duckScale |
| `0x14a4` | 0.5 | pm_swimScale |
| `0x14a8` | 0.7 | MIN_WALK_NORMAL's data copy |
| `0x14ac` | 10.0 | pm_accelerate |
| `0x14b0` | 1.0 | pm_airaccelerate |
| `0x14b4` | 4.0 | pm_wateraccelerate |
| `0x14b8` | 8.0 | pm_flyaccelerate |
| `0x14bc` | 6.0 | pm_friction |
| `0x14c0` | 1.0 | pm_waterfriction |
| `0x14c4` | 3.0 | pm_flightfriction |
| `0x14c8` | 5.0 | pm_spectatorfriction |

The CPM ground accel is **15.0 as a PM_WalkMove literal**, not
`pm_accelerate`: `PM_WalkMove` (28953) tests `pm_flags & 0x8000` at
29329-29338, stores 15.0 at 29339-29341 and jumps over the slick
check. The non-promode path tests `SURF_SLICK` and `PMF_TIME_KNOCKBACK`
(29344-29370) and uses `pm_airaccelerate` or `pm_accelerate`. So in
promode the ground accelerate is 15 on a slick surface and during
knockback too.

### Where the port differs

`src/bg_pmove_cpm.c` was written from CPMA's notes. The QVM agrees on
the air names (1.0 / 2.5 / 70 / 30 / 150), the jump (270, +100, 400), the
friction 6 and stopspeed 100, and the gravity form. Three checks differ:

1. **PM_WalkMove's accel on slick or knockback.** The port tests the
   slick/knockback condition first and falls back to
   `pm_airaccelerate` (1.0). The QVM's promode branch (29329-29343) takes
   15.0 before that test. Offset: PM_WalkMove fn@28953, instruction
   29329, byte 88486. Effect: on a slick floor or during knockback the
   port accelerates at 1.0 where the QVM uses 15.0. No cpm_1 surface on
   the checked-in routes is slick, so no gate has exercised it.
2. **PM_Friction's ground block gate.** The port wraps the ground block
   in `pm->waterlevel <= 1`; the QVM has no such gate (26050-26106).
   Offset: fn@25995, instruction 26050, byte 79176.
3. **Promode water friction.** The QVM halves it (the 0.5 at 26127,
   instruction 26114-26144); the port adds the full
   `speed*pm_waterfriction*waterlevel*frametime`. Same function,
   instruction 26124, byte 79402.

All three are now fixed in `src/bg_pmove_cpm.c`:

1. PM_WalkMove takes `CPM_PM_ACCELERATE` (15.0) before the slick and
   knockback tests; the slick gravity term after PM_Accelerate is
   unchanged.
2. PM_Friction has no `waterlevel <= 1` gate around the ground block.
3. Promode water friction is `0.5 * speed * waterlevel *
   pm_waterfriction * frametime`. The CPM copy only runs in promode,
   so the 0.5 is unconditional there; the vendored engine's game code is
   untouched.

Regressions after the fix, at the historical 32 ms tick: VQ3 14368 gates
482 rows, 481 matched, 0 divergent, engine 14368 ms; the CPM
df_cpma3x-4 frontier gates 500 rows, 499 matched, 0 divergent (it
crosses water surfaces); the 15808 CPM plan rolled out at 15808 ms with
the old `PUFFLING_CPM_STEP=32` override, which has been removed. The
current 8 ms suite is `just tas-test` (19 Unity tests).
