# Puffling

> A **puffling** is a baby puffin. A puffin is one of the fastest fliers in the seabird world, and a puffling is literally learning to fly just like how we learn the fastest line through the air.

Puffling is a deterministic, headless simulator of DeFRaG CPM movement and
collision. It plans routes on a course, writes a `.tas` plan, and verifies
that plan against the real engine one 8 ms command at a time, so the
engine's own DeFRaG timer is the final word.

It is a standalone project. The oDFe engine it gates against is vendored in
`third-party/odfe/`, and nothing here reads from the nobility website or its
arena service.

## What it does not do

- It does not render a game or play one. The simulator has no client, audio
  or network code.
- It does not manage accounts, tournaments, leaderboards or demos for the
  site. The arena and `arena/tools/movement-tas.ts` own that side, in the
  nobility repository.
- It does not ship game data. Maps, textures and the DeFRaG mod are
  separate downloads with their own licenses.
- It has no VQ3 or 32 ms mode. Every search, rollout, compare and gate runs
  CPM at 8 ms.
- It does not replace the engine. `puffling gate` runs the native client;
  the simulator alone cannot certify a time.

## Prerequisites

- macOS on arm64. The CMake build applies `-mcpu=native` to the simulator's
  own sources, and the gate's default client path is the arm64 oDFe app.
  The code is portable C23 and C++17, but other hosts are untested.
- clang, CMake 3.21 or newer, and a C23/C++17 toolchain.
- Homebrew SDL2 for the oDFe client. Its CMake module finds the system
  library. Vulkan on macOS is Homebrew's MoltenVK plus the loader; the gate
  recipe sets `DYLD_LIBRARY_PATH` and `VK_ICD_FILENAMES` for it.
- ccache is optional. When it is installed, CMake uses it for every build
  directory.
- For the engine gate: the vendored oDFe client (`just tas-client`) and
  prepared DeFRaG data under `gamedata/movement/` (see "External maps").
- Optional: NLopt, Eigen and libcmaes for `puffling global` and the
  CMA-ES/NLopt refinement paths. The build finds them through CMake and
  turns those commands off when they are absent.
- `movement-tas.ts` and the site-side leaderboard rehearsal are not part of
  this project. They stay in the nobility repository.

The C++ sources are the two Recast files, `nav.cpp` and `optwrap.cpp`; the
rest is C23.

## Build and test

From this directory:

    just tas-client   # cmake -S third-party/odfe -B build/odfe, Release
    just tas-sim      # cmake -S . -B build/release, Release
    just tas-test     # builds and runs the Unity suite

The default binary is `build/release/puffling`. The same commands by hand:

    cmake -S . -B build/release -DCMAKE_BUILD_TYPE=Release
    cmake --build build/release -j8
    ./build/release/puffling_tests

Release builds are profile-guided by default. `just tas-sim` uses the
cached Clang profile in `build/pgo/puffling.profdata` when it exists and
trains one with `tools/pgo-build.sh` when it does not. Training builds an
instrumented simulator in `build/pgo-gen`, runs a bounded set of replay,
lattice, tbeam, platforms and nav work (about 30-60 s) over a BSP from
`build/data` or `PUFFLING_PGO_BSP`, merges the counters with
`xcrun llvm-profdata`, and then builds Release. With no BSP it prints a
message and produces a normal build, so a fresh checkout still works.
Any direct Release configure, including `build/engine-cm`, picks up an
existing profile; non-Release, ThreadSanitizer and
`PUFFLING_AUTO_VAR_INIT` builds do not.

The profile is cached, not regenerated on every build. Regenerate it with
`just tas-pgo` after a meaningful change to a hot path. A stale profile
only makes Clang warn that it is out of date; the build still succeeds.
PGO changes code layout and inlining, not arithmetic: the movement
sources keep `-ffp-contract=off`, and plans remain byte-identical.

The suite has 16 tests. Every input is built in memory: the tests call the
pure movement, scoring and plan helpers directly and need no game data, no
plan files and no subprocess. The engine gate is the integration check and
still needs a BSP and the native client.

The simulator links the vendored oDFe collision model from
`third-party/odfe/code/qcommon`. Its trace is double precision, the same
trace the replay client runs. `src/cm_trace_odfe.c` is that trace with the
per-trace visit counter made thread-local, because the parallel searches
step many pmoves through one collision model.

`build/engine-cm` is the gate build. It links the same trace; the separate
directory keeps the historical gate command and binary. `just tas-gate`
builds it when needed:

    just tas-gate-build
    # or
    cmake -S . -B build/engine-cm -DCMAKE_BUILD_TYPE=Release
    cmake --build build/engine-cm -j8

### Sanitizer builds

AddressSanitizer and UBSan:

    cmake -S . -B build/asan -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_C_FLAGS="-fsanitize=address,undefined,float-cast-overflow -g -O1 -DNDEBUG" \
      -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined,float-cast-overflow -g -O1 -DNDEBUG" \
      -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined,float-cast-overflow"
    cmake --build build/asan -j8
    ASAN_OPTIONS=detect_leaks=0 UBSAN_OPTIONS=print_stacktrace=1 \
      ./build/asan/puffling_tests

ThreadSanitizer:

    cmake -S . -B build/tsan -DCMAKE_BUILD_TYPE=RelWithDebInfo \
      -DPUFFLING_TSAN=ON
    cmake --build build/tsan -j8
    just tas-map tatmt-s1
    ./build/release/puffling ruler build/data/tatmt-s1.bsp \
      --out build/plans/auto-tatmt-s1.txt
    TSAN_OPTIONS=suppressions=$PWD/tsan.supp:halt_on_error=1 \
      ./build/tsan/puffling lattice build/data/tatmt-s1.bsp \
      --ruler build/plans/auto-tatmt-s1.txt --time 10 --bucket 0.5 --headings 21 \
      --out build/plans/tsan-lattice.tas

`tsan.supp` covers the vendored oDFe collision caches and statistics
counters. Those are engine-internal races; the suppressions do not hide a
race in the simulator's own code.

`-DPUFFLING_AUTO_VAR_INIT=ON` builds with
`-ftrivial-auto-var-init=pattern`. It is a checking build: results must not
change.

## A first plan and a gate

`just data` extracts the course BSPs from the prepared game data into
`build/data/`. `just tas-map <map>` extracts one. Both read
`PUFFLING_GAMEDATA` (default `gamedata/movement`).

    just data
    ./build/release/puffling info build/data/tatmt-s1.bsp
    ./build/release/puffling ruler build/data/tatmt-s1.bsp \
      --out build/plans/auto-tatmt-s1.txt
    ./build/release/puffling lattice build/data/tatmt-s1.bsp \
      --ruler build/plans/auto-tatmt-s1.txt \
      --time 60 --bucket 0.5 --headings 21 \
      --out build/plans/tatmt-s1.tas
    ./build/release/puffling rollout build/data/tatmt-s1.bsp build/plans/tatmt-s1.tas

`rollout` prints `finished 1` and the predicted timer. The plan is only a
prediction until it is gated:

    just tas-gate --course tatmt-s1 --plan build/plans/tatmt-s1.tas

The recipe runs the engine-cm binary with the Vulkan environment the oDFe
client needs and the vendored client under `build/odfe/`. The gate writes
`result.json` under a temporary work directory unless `--work` names one,
and exits 0 only on `VALIDATION PASS`. The same gate by hand:

    ./build/engine-cm/puffling gate --course tatmt-s1 \
      --plan build/plans/tatmt-s1.tas --work /tmp/tatmt-s1-gate

The gate runs the plan in the simulator, starts the native client's private
loopback listen server, reads the DeFRaG timer's own finish print from
`native.log`, compares the per-command trace in `defrag/tas-inputs.csv`,
keeps the demo, and writes one JSON result. It needs no account, database,
HTTP server or arena process.

Useful options:

- `--quick` accepts a plan that does not finish a course. The run stops at
  the plan's last row and the per-move compare is the gate.
- `--sim-only` runs no client, game data or engine.
- `--engine-only` runs only the client and records it; no compare.
- `--map <bsp> --map-name <id>` gates a loose BSP instead of a course from
  `data/courses.json`.
- `--gravity 750` reproduces the 25.904 cpm_1 demo's server and uses the
  rules key `df19125-cpm-8ms-g750-v1`. The default is 800.
- `--client <binary>` or `TAS_ENGINE` overrides the client path.
- `--movement-data <dir>` or `PUFFLING_GAMEDATA` overrides the data path.

A plan that does not cover a full course is best gated with `--quick`:

    just tas-gate --course cpm_1 --map build/data/cpm_1.bsp \
      --map-name cpm_1 --gravity 750 \
      --plan fixtures/cpm/haste-pickup-8ms.tas --quick

`--course` is ignored when `--map` is given.

## How it works

The simulator links the vendored engine's collision model
(`third-party/odfe/code/qcommon`) and the DeFRaG CPM movement code
(`src/bg_pmove_cpm.c`, `src/bg_slidemove_cpm.c`) into a standalone binary.
The collision files are compiled with the same flags as the engine build, so
a trace is bitwise identical to the running server on the same machine. The
movement files are compiled with floating-point contraction off because the
DeFRaG QVM is bytecode: one float operation per instruction.

A plan is a list of per-command inputs. Each command steps exactly one 8 ms
`PmoveSingle`. The private TAS runs set `sv_usercmdStep 8` in the engine, so
the engine also executes one command per 8 ms move. `puffling compare`
aligns the simulator's per-move states with the engine's
`tas-inputs.csv` and reports every divergence. `VALIDATION PASS` means zero
divergent moves.

Searches never guess position. Every candidate is rolled through the same
pmove and the same traces, so a plan that the search reports is a plan the
simulator can replay move for move.

## Physics

All movement is CPM from the pinned DeFRaG QVM (`df_promode 1`), at 8 ms per
command, 125 fps, rules key `df19125-cpm-8ms-v1`. With `--gravity 750` the
rules key is `df19125-cpm-8ms-g750-v1`.

Per 8 ms command:

- `ps.speed` 320, `ps.gravity` 800 (750 for the 25.904 demo server).
- Ground friction 6. DeFRaG keeps the QVM's VQ3 friction, not CPMA's 8.
- Ground accelerate 15, air accelerate 1, air control 150.
- Side-strafe accelerate 70 at wishspeed 30; air-stop accelerate 2.5.
- Jump sets `velocity[2] = 270` and only fires when the jump key has been
  released for at least one command (`PMF_JUMP_HELD`).
- A jump from a step or low ramp while the 400 ms double-jump timer runs
  adds another 100. The timer is part of the search state.
- The pinned CPM has no crouch slide and no wall jump.
- View angles are quantized to `ANGLE2SHORT`; velocity is snapped with
  `Q_SnapVector` after every command.
- Traces are `CM_BoxTrace` with `MASK_PLAYERSOLID`, a box (not a capsule)
  from `-15 -15 -24` to `15 15 32`, with `entityNum` set as `sv_world.c`
  does.

The simulator has no physics option. The old 32 ms plans are not inputs to
any current search.

## Plan format

A plan is the engine's own `.tas` script format. Rows run in order, one
command at a time:

    input <ticks> <forward> <right> <up> <yaw> <pitch>
    ramp <ticks> <f0> <f1> <r0> <r1> <u0> <u1> <yaw0> <yaw1> [<pitch0> <pitch1>]

- `input` holds exact values for `ticks` commands. Movement values are
  -127..127; `up` 127 is jump, `up` -127 is crouch; yaw and pitch are
  degrees.
- `ramp` interpolates every channel linearly. Command k of the row uses
  `k/(ticks-1)`, so both endpoints are hit exactly. A yaw sweep or a jump
  edge is one row.
- `#` starts a comment. Plan writers put a `# puffling env v1` header on
  top that records the physics switches and gravity the plan was made
  under; reading the plan applies it (`docs/tools-and-traps.md`).
- `spawn <x> <y> <z> <yaw> ...` is a simulator-only row that starts a plan
  from an arbitrary state. The engine ignores it. A suffix plan uses it to
  replay from the exact state it was searched from.
- The engine's older closed-loop rows (`walk`, `strafe`, `hop`, `follow`,
  `ref`) still parse for hand-authored scripts. The optimizers emit only
  `input` and `ramp`, which replay deterministically.

The same file runs in the simulator and in the native client
(`movement-tas --script <file>`, in the nobility repository).

## Tools

Run `puffling` with no arguments for the built-in usage list.

| command | what it does |
|---|---|
| `info` | spawn, start and finish triggers, items and their settled rest state |
| `probe` | one floor trace at a point |
| `floors` | every walkable floor level at a point |
| `sweep` | floor levels over a rectangle |
| `trace` | one player-box trace between two origins |
| `brushes` | collision brushes in a box, with shaders and planes |
| `view` | top and side PNGs of the collision model, with overlays |
| `yaw` | the analytic CPM yaw laws against the pmove's own argmax |
| `follow` | per-tick trajectory follower with exact state handover |
| `state` | a plan's end state in the form `stitch --from-state` reads |
| `rollout` | replay a plan in the simulator and print the time |
| `contacts` | per-class collision contacts, wall losses and the `pm` timer |
| `compare` | per-move simulator check against an engine trace |
| `gate` | sim, engine run, demo and per-move compare in one `result.json` |
| `envelope` | step thresholds, jump apex and double-jump band for a map |
| `nav` | Recast navigation graph; `--build` writes the cache |
| `ruler` | automatic ruler from the collision model; `--from-plan P` samples a plan's own line |
| `rollout --csv F --ruler R` | per-move rows with run time, speed and arc, for `tools/sql.sh` (DuckDB) |
| `archive` | `add` finished plans' states to the map's archive, `list` them by place and speed |
| `platforms` | floors as platforms, real pmove flights, a landing-chain route |
| `launch` | the slowest speed at which a launch lands, or an exact nav-edge policy replay |
| `arc` | jump schedules from a point or a replayed prefix, including grounded CPM doubles |
| `ob` | overbounce band survey or one exact walk-off test |
| `windup` | windup search before the start line |
| `prestart` | windup beam to the start line |
| `lattice` | deterministic ARA* over closed-form hops, the default search |
| `tbeam` | per-tick beam ranked by an estimated finish |
| `hops` | closed-form hop graph, one aim per hop |
| `dp` | per-tick window lattice DP, a research baseline |
| `dpkey` | the DP key for one state |
| `stitch` | demo-seeded per-tick follower |
| `refine` | per-flight timing refinement after a plan |
| `global` | yaw control-point refinement with CEM, CMA-ES or NLopt |
| `windspeed` | windup speed search for a plan and a lip |
| `optim` | hill climbing over a lattice plan's hop list (`<plan>.hops`): finish time, a goal box, or progress at a fixed move |
| `flat` | a beam on a flat floor for strafe experiments |
| `course` | a beam from the world start through a refs line |

`tools/survey.sh` ranks a list of BSPs by the `envelope` summary.

A nav launch edge stores the policy that flew it: the view offset from the
site heading (`steer`: 0 none, 1 back, 2 view +90, 3 view -90, 4 forward)
and `pre` 1 when the jump press follows one ground tick. The ruler prints
both on the `# launch at ...` line. Replay that edge exactly:

    ./build/release/puffling launch build/data/kragle-funrun.bsp \
      --from 6891 -3421 3672.125 --yaw 248 --speed 1400 --steer 2 --pre 0 \
      --to 7083 -4813 3672.125 --trace --out build/plans/kragle-edge-1400-yaw248.tas

The first form sweeps speed and yaw and finds the slowest landing. The
`--steer`/`--pre` form flies one stored nav policy, prints the landing move
and peak, checks `--to`, and can write the exact plan. A nav edge is a route
link only after this replay lands on its node.

A rocket jump at a ledge lip has to fire while the runner is still over the
floor, so the launcher must be raised before the handover. `arc --prefix-weapon
WP --prefix-weapon-from T` selects the weapon from prefix tick T, and `lattice
--cut-tick N` hands over at an exact prefix tick instead of a ruler arc. The
simulator models every `weapon_rocketlauncher` pickup (each adds its
`count` of ammo), `fire_rocket`'s 1000 ups (CPM) and 50 ms missile prestep,
`G_MissileImpact`'s snap of the impact point toward the muzzle, and a
measured CPM horizontal knockback factor; `docs/cpm-physics.md` has the
details and what is engine-verified.

`docs/` holds the guidance for routing work: CPM physics and techniques,
reading a map, and the tools' traps. `PLAYBOOK.md` starts there.

The lattice rolls each expansion's hop chains on the shared thread pool
(`PUFFLING_THREADS`, default 8) and merges them in a fixed order, so its plans
do not depend on the thread count. `--no-nav` orders the search by ruler arc
instead of the Recast field. `--max-cross U` drops states farther than U from
the ruler. `--goal-box x0 x1 y0 y1 z0 z1` makes a grounded landing in the box
end a route, so a search to a point before the finish converges;
`--goal-rl`, `--goal-ammo N`, `--goal-speed V` and `--goal-health N` add conditions to it.
`--h-speed V` must exceed the speed the run reaches, or the heuristic
overestimates and the search stops early on a poor route. It is not a cap
on the runner; `--h-speed auto` reruns above the fastest state the search
saw. `--archive auto` adds merge goals into archived runs
(`docs/tools-and-traps.md`). `--stall S`
stops once the best route has not improved for S seconds. `--fan-speed V`
narrows the heading fan above V ups. `--windup-loop "x,y;x,y;..."` replaces
the prestart with a beam that laps those gates in order before it may touch
the start line, then crosses toward a point 400 units down the ruler
(`--windup-ticks`, default 900; `--windup-width`, default 256). A crossing
counts only if 100 moves of coasting from it do not die (a line on a floor
edge with a pit behind it). `--windup-bands N` builds one windup per band
of crossing vz (-400 to 270 split N ways), because the vz sets where the
next landings fall; `--windup K` searches band K alone. It is for a start
room the record laps for speed (bull-highway: 659 ups at the line, band 4
of 8, against the straight prestart's 578). A ruler line `# warp` marks the next
point as a teleport destination: the chord into it has no arc and no
projection, and the line past it counts only within 600 units. `# end` stops
the line there instead of extending it to the finish trigger. `arc --hop`
re-jumps on every landing with the W+strafe diagonal, for a speed build
straight to a takeoff.

For a launch from an existing run, replay the prefix instead of reconstructing
its speed and heading:

    ./build/release/puffling arc build/data/kragle-funrun.bsp \
      --prefix build/plans/kragle-arc-windup.tas --prefix-ticks 512 --yaw -2 \
      --policies --jump-ticks 8 --jump2-ticks 12 --require-double \
      --bounce --strafe --box -4176 -3824 -9152 -8768 2515 2575 \
      --csv build/plans/launch-policies.csv --out build/plans/kragle-arc-leg1.tas

Count `--prefix-ticks` in plan commands, excluding the simulator's 200-move
spawn settle. The cut must be alive, unfinished and grounded. With
`--policies`, enumerate first presses at ticks `0..jump-ticks-1` and second
presses `1..jump2-ticks` after each first press. Without `--strafe`, enumerate
the five fixed air controls. With it, use the analytic air-strafe. Select the
fastest grounded landing inside `--box`, retaining the real velocity, haste,
jump-held flag and timers. Use `--require-double` to require a fired grounded
double within the CPM window. Read every policy's landing, window and double
count in the CSV. The output includes the prefix and the selected continuation,
with round-trip float precision. Use `--jump1` and `--jump2` without `--policies`
to replay a selected schedule.

The search and debug switches are environment variables, documented by the
code that reads them. The common ones are `PUFFLING_VERBOSE`,
`PUFFLING_THREADS`, `PUFFLING_NO_SETTLE`, `PUFFLING_NAV_APEX`,
`PUFFLING_LATTICE_TRACE`, `PUFFLING_TRACE_HOPTICKS`,
`PUFFLING_TRACE_CLEAR` and `PUFFLING_DUMP_PRESTART`.

## Data and build layout

Game data is not in this repository. Nothing map-derived is tracked.

- `data/courses.json`: the gate's course list for Stone Halls, Lava Pillars
  and Lava Ledges. Its `bsp` paths resolve to `build/data/`.
- `data/*.md`, `data/cpm/README.md`: the movement, physics and gate notes.
- `fixtures/cpm/`: four small hand-authored 8 ms plans used by the manual
  CPM gate examples. The Unity suite does not read them; it builds its
  inputs in memory.
- `gamedata/movement/`: prepared game data. Ignored, never tracked.
  `PUFFLING_GAMEDATA` points elsewhere when the data lives outside the
  checkout.
- `build/data/`: the local map BSPs and reference lines. Ignored.
  `just data` extracts the maps the notes name, and `just tas-map <map>`
  extracts one. The extractor reads a loose
  `current/defrag/maps/<map>.bsp` when the map is loose, otherwise it
  searches the pk3s under the selected data directory.
  `build/data/stone-halls-refs.txt` is a local demo-derived reference line
  that several search commands use when no `--ruler` or `--refs` is given;
  pass one explicitly when it is missing.
- `build/plans/`: every plan, ruler and report a tool generates. Ignored.
  The tools create the directory. A search output is never a source file.
- `build/odfe/`: the vendored client build. Ignored.
- `build/capture/`: capture runs and the capture binary. Ignored.
- `.cache/nav/`: the solved nav graph, keyed by the BSP checksum, cell size,
  caps, apex, pads and hurt pruning. Ignored.

The build directories are `build/release` (searches, rollouts and tests)
and `build/engine-cm` (the gate). `build/asan` and `build/tsan` are the
sanitizer builds. All are ignored.

## External maps

The course BSPs come from two free data sets. Neither is distributed here,
and `gamedata/` is ignored.

- **OpenArena 0.8.8**, GPL v2 or later. Download the 0.8.8 release from
  <https://openarena.ws/> and keep its `baseoa/*.pk3` files. These carry the
  engine's core assets and OpenArena's own maps.
- **DeFRaG 1.91.25 and its mappack**, GPL v2 or later. The DeFRaG project
  at <https://q3df.org/> ships the mod, and the community mappacks carry the
  course maps used here (`tatmt-s1`, `tatmt-s3`, `tatmt-s5`, `df_cpma3x`,
  `df_vq3x`, `kragle-funrun` and others). The scene index at
  <https://defrag.racing/> links the current packs. Read the readmes in the
  packs; some map authors ask for credit or restrict commercial use.

The layout `just data` expects is the prepared movement tree:

    gamedata/movement/
      current/
        defrag/            core.pk3, map-*.pk3, maps/*.bsp, demos/
        baseq3/            OpenArena's pak0.pk3 through pak8.pk3
      defrag/              the immutable movement packs

A raw directory also works: point `PUFFLING_GAMEDATA` at a directory of
OpenArena and DeFRaG pk3s, or at a directory with `baseoa/`, `maps/` and
`defrag/` subdirectories. `tools/extract-map.sh` searches those layouts and
writes one `build/data/<map>.bsp` at a time.

If you prepare the data with the nobility site's
`arena/tools/movement-assets.ts`, it writes this tree. That builder is part
of the other repository; this project only reads the result.

## Layout

```
puffling/
  CMakeLists.txt        two targets: puffling and puffling_tests
  justfile              build, data, plans, gate and capture recipes
  src/                  simulator, searches, tools and the CPM pmove
  test/                 Unity suite and its shared helpers
  third-party/          cJSON, Recast, stb, Unity, libcmaes, vendored oDFe
  third-party/odfe/     the engine the gate runs, source only
  data/                 course list and notes (tracked)
  fixtures/             hand-authored 8 ms gate plans (tracked)
  tools/                map extraction, survey, capture and renderer
  gamedata/             prepared game data (ignored)
  build/                generated and local: binaries, plans, map BSPs
  .cache/               generated: the nav graph
  PLAYBOOK.md           how to run a routing task
  tsan.supp             ThreadSanitizer suppressions
```

`src/` is grouped by job: movement (`bg_pmove_cpm.c`,
`bg_slidemove_cpm.c`), simulation (`sim.c`, `simstate.c`, `shim.c`),
collision probes and pictures (`navgeom.c`, `view.c`, `envelope.c`),
searches (`search.c`, `hop.c`, `lattice.c`, `tbeam.c`, `dp.c`, `ruler.c`,
`platforms.c`, `platroute.c`, `stitch.c`, `prestart.c`, `launch.c`,
`refine*.c`), the trajectory follower (`follow.c`, `yaw.c`,
`cpmact.c`), and the gate (`gate.c`, `verify.c`, `courses.c`,
`sha256.c`).

## Recording

`just movement-capture <demo.dm_68>` records a demo with the vendored
client's own capture, burns the overlay and writes an mp4 with
VideoToolbox. Frames stream from the engine straight into the encoder
(`--pipe`, the default): a 47 s demo at 1080p60 takes about 30-50 s and
writes only the mp4 (about 150 MB). `--no-pipe` (or `--avi`, `--mjpeg`,
`--raw`) writes raw AVI parts first, about 16 GB for the same demo, which
`just movement-reencode <run-dir>` and `just movement-render-frame
<run-dir> <n>` reuse. The demo is deterministic, so capturing it again is
the usual way to change the overlay.

Capture uses the local Quake 3 `current/baseq3` packs when present, matching
the engine gate. Otherwise it uses OpenArena (`../gamedata/baseoa`, with
the Q3MIN GPL replacements below it) under the `defrag` mod, so a map
dropped in as its own pk3 still finds the stock Quake 3 texture names it
uses; without base assets kragle-funrun rendered as the engine's default grid.
The original packs also preserve stock shader behavior, including fog.
`tools/capture-compat.shader` aliases names OpenArena lacks (kragle's sky).
`--no-base` turns this off. The tool lives in `tools/movement-capture.c`
and `tools/movement-render.c`; it has no site dependency.

The demos it plays come from the private TAS runner,
`arena/tools/movement-tas.ts`, which stays in the nobility repository
because it needs the arena's auth, store and API. This project consumes the
demo files; it does not create the site's runs or records.

## Licensing and attribution

Puffling is licensed under the GNU General Public License, version 2 or
later (GPL-2.0-or-later). The full text is in `LICENSE`, and each source
file carries an SPDX identifier. The "or later" clause matters: the
optional libcmaes build links LGPLv3 code, which GPLv2-only cannot.

Puffling's simulator is built on GPL Quake III engine code and the DeFRaG
mod's movement code.

- The collision model is the vendored oDFe tree (`third-party/odfe/`, GPL
  v2 or later), a Quake3e fork.
- `src/cm_trace_odfe.c` is that tree's double-precision collision trace
  with a thread-local visit stamp (GPL).
- `src/bg_pmove_cpm.c` and `src/bg_slidemove_cpm.c` are derived from id's
  `bg_pmove.c` and `bg_slidemove.c` (GPL v2 or later), with the CPM rules
  from CPMA's physics notes and the DeFRaG QVM. `src/bg_local.h` is the
  matching game-side header.
- DeFRaG is GPL. OpenArena's assets are GPL. Neither mod nor map data is
  distributed here.
- Recast is zlib licensed (`third-party/recast/License.txt`).
- cJSON is MIT (`third-party/cjson/LICENSE`).
- Unity is MIT (`third-party/unity/LICENSE.txt`).
- `third-party/stb/stb_image_write.h` and `tools/stb_truetype.h` are public
  domain or MIT, at your choice.
- The overlay font is Rajdhani Bold, SIL OFL; its license is beside it in
  `tools/fonts/`.
- libcmaes is Apache-2.0 or LGPL-3-or-later (`third-party/libcmaes`).
  NLopt is an optional system library with its own license.
- `third-party/libcmaes` is not committed. Build or install it locally if
  you want the CMA-ES refinement path.

The 25.904 cpm_1 reference and the DeFRaG `.defi` map definitions are
local game data, not tracked. The map authors and record holders are
credited in the movement packs and the arena's movement page.
