# AGENTS.md

Operational notes for agents working in this checkout. `README.md` says
what the tools do; `PLAYBOOK.md` says how to route a course.

## Before claiming work is done

    just check

This runs `tools/check.sh` from the repo root and covers:

- a dedicated Release build in `build/check` with PGO disabled
  (`-DPUFFLING_PGO_PROFILE=`) and ccache disabled at build time;
- a zero-warning gate over `build/check/build.log`: any compiler
  `: warning:` or `: error:` line fails the check;
- `./build/check/puffling_tests` and
  `ctest --test-dir build/check --output-on-failure`;
- the `cpm_1` CLI goldens: `info`, `state`, `rollout --csv` and
  `contacts --csv` on `fixtures/cpm/haste-pickup-8ms.tas`, with stdout,
  stderr and CSV diffed against `fixtures/golden/cpm_1/haste-pickup-8ms/`.

The check reuses `build/check` when its own configuration stamp matches and
wipes it otherwise, so a first run is a full build and later runs are
incremental. Delete `build/check` to force a rebuild.

## Build and test

    just tas-sim    # Release build, cached PGO profile when available
    just tas-test   # tas-sim, then the Unity suite
    just tas-pgo    # retrain the PGO profile, then rebuild Release
    just check      # deterministic pre-commit gate above

The manual equivalent of the default build is:

    cmake -S . -B build/release -DCMAKE_BUILD_TYPE=Release
    cmake --build build/release -j8
    ./build/release/puffling_tests

The Unity suite is pure helpers: it needs no BSP, plan or subprocess.

## Determinism and the plan rule

Plans, states, rollout CSVs and the collision trace are deterministic.
The movement sources keep `-ffp-contract=off`, and PGO changes code layout
and inlining, not arithmetic. A change that alters a plan's bytes, a
rollout, or a golden output is a behavior change, not a cleanup. Do not
refresh `fixtures/golden/` without understanding and stating why the
output changed. `just check --update-golden` rewrites them; it is only
valid with the canonical BSP path and its diff must be reviewed.

`just check` does not cover the engine gate, long searches, other maps,
sanitizer builds or captures. Use `just tas-gate` and the relevant search
commands for those.

## Map data and the skip

Prepared game data lives in untracked `build/data/` (extract it with
`just tas-map <map>`, or `just data` for the documented set), with the
source packs under `gamedata/`. A fresh worktree has no BSP. The canonical
check map is `build/data/cpm_1.bsp`.

When that file is absent, `just check` prints
`check: skipping map-dependent checks`, still runs the build and unit
tests, and exits successfully. Point `PUFFLING_CHECK_BSP` at another path
to test the skip or a local copy; golden updates require the canonical
path. Do not commit BSPs, a `build/data` symlink, or absolute map paths.

## PGO cache

Release builds use the cached Clang profile
`build/pgo/puffling.profdata`. `just tas-sim` consumes it and, when it is
missing, trains one once if a BSP is available. `just tas-pgo` regenerates
the profile and rebuilds. Any direct Release configure, including
`build/engine-cm`, will also pick up an existing profile.

`just check` deliberately passes `-DPUFFLING_PGO_PROFILE=` so warnings and
goldens do not depend on the cache. PGO must never change arithmetic or
plan bytes; a profile mismatch is a build warning, not a behavioral
excuse.

## Warnings

`src/` and `test/` are kept warning-free under the probed CMake warning
set. Warnings in vendored code are excluded by the build, not suppressed
globally. The float flags `-Wconversion`, `-Wfloat-conversion`,
`-Wdouble-promotion`, `-Wfloat-equal` and `-Wbad-function-cast` are
deliberately absent because this code produces hundreds of non-actionable
promotion/cast warnings; do not re-enable them.

Do not add global `-Wno-*`, per-file pragmas or other suppressions to
silence a new warning. Fix the code or remove the dead construct.
`just check` fails on any compiler `: warning:` line.

## Main areas

- `src/main.c`: CLI dispatch; `src/sim.c`, `src/verify.c` and
  `src/bg_pmove_cpm.c` / `src/bg_slidemove_cpm.c`: world load, CPM pmove,
  replay and CSV.
- `src/lattice.c`, `src/tbeam.c`, `src/optim.c`, `src/refine*.c`,
  `src/search.c`: planning, search and refinement.
- `src/gate.c` and `third-party/odfe/`: engine gate and vendored client.
- `test/`: Unity suite; `fixtures/cpm/`: fixed input plans;
  `fixtures/golden/`: checked CLI outputs.
- `tools/`: check, PGO, map extraction, profiling and SQL helpers.
- `docs/`, `PLAYBOOK.md`, `README.md`: physics, map and tool notes.
- `build/data/`: untracked maps; `build/plans/`: generated plans and CSVs.
