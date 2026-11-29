# Puffling's commands: the CPM movement simulator, the planner, the native
# engine gate and the demo capture tool. Run `just` to list them.

default:
    @just --list

# Vulkan on macOS is Homebrew's MoltenVK plus the loader, and neither is on
# the default search path. The TAS client and the gate both use it.
vulkan := 'DYLD_LIBRARY_PATH=/opt/homebrew/lib VK_ICD_FILENAMES=/opt/homebrew/etc/vulkan/icd.d/MoltenVK_icd.json'

# --- engine ---

# Native oDFe client for private TAS authoring, the gate and demo capture.
# Built from the vendored tree in third-party/odfe.
tas-client:
    cmake -S third-party/odfe -B build/odfe -DCMAKE_BUILD_TYPE=Release
    cmake --build build/odfe -j8

# Build the DeFRaG movement simulator and optimizer. Release builds use
# the cached Clang PGO profile in build/pgo; a missing profile is trained
# once when a BSP is available, and a checkout without a BSP still builds.
# Normal build: Release with or without a cached PGO profile.
tas-sim:
    tools/pgo-build.sh --if-missing

# Retrain the PGO profile from the current sources, then rebuild Release.
# Instrumented build, ~30-60 s bounded training run, llvm-profdata merge.
# Run after a meaningful hot-path change; tas-sim reuses the cached profile.
tas-pgo:
    tools/pgo-build.sh --force

# The gate build. It links the same oDFe collision trace as the simulator;
# the separate directory keeps the historical gate command and binary.
# It is a Release build of the same target, so it uses the cached profile.
tas-gate-build:
    cmake -S . -B build/engine-cm -DCMAKE_BUILD_TYPE=Release
    cmake --build build/engine-cm -j8

# The simulator's Unity suite: course metadata, CPM micro-tests, the yaw
# law and follower, and the tool checks (test/).
tas-test: tas-sim
    ./build/release/puffling_tests

# Deterministic pre-commit gate: clean Release build without PGO or ccache,
# zero-warning check, Unity/CTest, and cpm_1 CLI goldens. The map cases are
# skipped when build/data/cpm_1.bsp is absent. --update-golden rewrites the
# tracked outputs in fixtures/golden/.
check *args:
    tools/check.sh {{args}}

# --- data ---

# Extract a BSP from the prepared game data into build/data/ (never tracked).
# PUFFLING_GAMEDATA selects the data directory, default gamedata/movement.
tas-map map='tatmt-s1':
    tools/extract-map.sh {{map}} build/data

# Extract the maps the docs and CPM gates name.
data:
    tools/extract-map.sh tatmt-s1 build/data
    tools/extract-map.sh tatmt-s3 build/data
    tools/extract-map.sh tatmt-s5 build/data
    tools/extract-map.sh cpm_1 build/data
    tools/extract-map.sh df_cpma3x-4 build/data
    tools/extract-map.sh df_vq3x-5 build/data
    tools/extract-map.sh kragle-funrun build/data

# The old name for `just data`.
tas-data: data

# --- plans ---

# Full sim pipeline for a course: automatic ruler, search, refinement,
# verification rollout. Prints the predicted DeFRaG time at the end.
# Engine-verify afterwards with `just tas-gate`.
tas-course map: tas-sim
    mkdir -p build/plans \
      && ./build/release/puffling info build/data/{{map}}.bsp \
      && ./build/release/puffling ruler build/data/{{map}}.bsp --out build/plans/auto-{{map}}.txt \
      && ./build/release/puffling lattice build/data/{{map}}.bsp --ruler build/plans/auto-{{map}}.txt --time 60 --bucket 0.5 --headings 21 --out build/plans/{{map}}.tas \
      && ./build/release/puffling refine build/data/{{map}}.bsp build/plans/{{map}}.tas --hops --pop 64 --iters 60 \
      && ./build/release/puffling rollout build/data/{{map}}.bsp build/plans/{{map}}.tas.refined

# Automatic ruler from the collision model alone (no demo needed).
tas-ruler map='tatmt-s1': tas-sim
    mkdir -p build/plans \
      && ./build/release/puffling ruler build/data/{{map}}.bsp --out build/plans/auto-{{map}}.txt

# No demo needed. Sim times only: gate the result.
# Example: just tas-iterate bull-highway build/plans/x.tas --rounds 4
# Self-ruler loop: ruler from the best plan, cut lattice, optim, keep faster
tas-iterate map seed *args: tas-sim
    tools/iterate.sh {{map}} {{seed}} {{args}}

# Writes build/plans/<map>/csv/<plan>.csv and <plan>.contacts.csv.
# A plan's rows and contacts as CSV for the SQL queries, arc along the ruler
tas-csv map plan ruler: tas-sim
    mkdir -p build/plans/{{map}}/csv \
      && ./build/release/puffling rollout build/data/{{map}}.bsp {{plan}} --ruler {{ruler}} \
           --csv build/plans/{{map}}/csv/$(basename {{plan}} .tas).csv | tail -1 \
      && ./build/release/puffling contacts build/data/{{map}}.bsp {{plan}} --ruler {{ruler}} \
           --csv build/plans/{{map}}/csv/$(basename {{plan}} .tas).contacts.csv | tail -1

# Example: just tas-sql lead a=build/plans/m/csv/x.csv b=build/plans/m/csv/y.csv
# Run queries/<query>.sql through DuckDB, name=value pairs as its variables
tas-sql query *args:
    tools/sql.sh {{query}} {{args}}

# PROFILE_HOT=1 also times every simStep. Example:
# just tas-profile s1 lattice build/data/tatmt-s1.bsp --ruler R --time 30
# Profile a puffling command with Tracy, headless; zones by self time
tas-profile name *args:
    tools/profile.sh {{name}} {{args}}

# Fixed-work A/B benchmark of two binaries: lattice --max-states 5000 and
# tbeam width 256 x 1200 ticks on tatmt-s1, 5 alternating runs, median wall
# and user time, plan hashes compared. Defaults to
# build/bench/puffling-base vs build/bench/cand/puffling (both PGO off);
# run `just bench-build` first. --platforms adds the swept platforms cache
# check. Examples:
# just bench
# just bench -n 3 --platforms build/bench/puffling-base build/bench/cand/puffling
bench *args:
    tools/bench.sh {{args}}

# Build the PGO-off benchmark pair for `just bench`: main's untouched
# baseline binary plus a candidate build of this tree in build/bench/cand.
bench-build:
    tools/bench-baseline.sh main
    cmake -S . -B build/bench/cand -DCMAKE_BUILD_TYPE=Release -DPUFFLING_PGO_PROFILE=
    cmake --build build/bench/cand -j8 --target puffling

# Collision-trace counters for one command (diagnostic build, PGO off):
# counts CM_BoxTrace/CM_Trace calls, tree nodes, leaf visits, leaf brush and
# surface entries, brush/patch tests and back-to-back repeated queries, then
# prints the summary to stderr at exit. Example:
# just tas-trace-stats lattice build/data/tatmt-s1.bsp --ruler R --max-states 5000
tas-trace-stats *args:
    cmake -S . -B build/trace-stats -DCMAKE_BUILD_TYPE=Release -DPUFFLING_PGO_PROFILE= -DPUFFLING_TRACE_STATS=ON
    cmake --build build/trace-stats -j8 --target puffling
    PUFFLING_TRACE_STATS=1 build/trace-stats/puffling {{args}}

# Build the untouched baseline binary for `just bench` from a git ref
# (default main), PGO off, in a throwaway worktree.
bench-baseline ref='main':
    tools/bench-baseline.sh {{ref}}

# Compare a sim plan against an engine run's per-command trace.
tas-compare plan csv map='tatmt-s1': tas-sim
    ./build/release/puffling compare build/data/{{map}}.bsp {{plan}} {{csv}}

# Collision contacts of a plan: per-class counts and the slam arcs.
tas-contacts plan map='tatmt-s1': tas-sim
    ./build/release/puffling contacts build/data/{{map}}.bsp {{plan}} --ruler build/plans/auto-{{map}}.txt

# Gate a plan: simulator rollout against a real client run, move for move.
# just tas-gate --course cpm_1 --map build/data/cpm_1.bsp --map-name cpm_1 \
#   --plan fixtures/cpm/haste-pickup-8ms.tas --gravity 750 --quick
tas-gate *args: tas-gate-build
    {{vulkan}} build/engine-cm/puffling gate {{args}}

# --- capture ---

# Render a DeFRaG demo with the native client's in-engine AVI capture
# (1920x1080 60fps by default). One C program records, burns the overlay
# and writes the mp4 with VideoToolbox; no screen recorder.
# just movement-capture /path/to/demo.dm_68
movement-capture *args: movement-render-bin
    build/capture/bin/movement-capture {{args}}

# Re-encode a saved capture run without the engine: the demo is
# deterministic, so overlay changes reuse the AVI parts.
# just movement-reencode build/capture/run-tD7uok
movement-reencode run-dir *args: movement-render-bin
    build/capture/bin/movement-capture --from {{run-dir}} {{args}}

# Build the capture driver and the overlay renderer as one binary. One C
# program: stb_truetype for the text, VideoToolbox for H.264, AudioToolbox
# for AAC, its own mp4 muxer.
movement-render-bin:
    mkdir -p build/capture/bin
    cc -O2 -Wall -Wextra -o build/capture/bin/movement-capture \
      tools/movement-capture.c tools/movement-render.c \
      -framework CoreFoundation -framework CoreVideo -framework CoreMedia \
      -framework CoreGraphics -framework ImageIO \
      -framework VideoToolbox -framework AudioToolbox

# One composited frame of a saved capture as a BMP, with the stats row it
# came from and per-region brightness probes (overlay checks, no encode).
# A third argument draws the stage strip along that course ruler.
# just movement-render-frame build/capture/run-tD7uok 720
# just movement-render-frame build/capture/run-tD7uok 720 build/plans/auto-tatmt-s1.txt
movement-render-frame run-dir frame route='': movement-render-bin
    build/capture/bin/movement-capture {{run-dir}} \
      --font tools/fonts/movement-capture-font.ttf \
      {{ if route != '' { '--route ' + route } else { '' } }} --frame {{frame}}
