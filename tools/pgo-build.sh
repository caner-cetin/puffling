#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
#
# Build puffling with Clang profile-guided optimization.
#
#   tools/pgo-build.sh --if-missing   # `just tas-sim`: use the cached
#                                     # profile, generate it if absent
#   tools/pgo-build.sh --force        # `just tas-pgo`: retrain from the
#                                     # current sources, then build
#
# The profile lives in build/pgo/puffling.profdata and any later Release
# configure of this tree consumes it, including build/engine-cm. Training
# uses a separate instrumented build (build/pgo-gen), a bounded set of
# commands covering replay, lattice, tbeam, platforms and nav, and then
# merges the raw counters with xcrun llvm-profdata.
#
# The training map is PUFFLING_PGO_BSP when set, otherwise a BSP under
# build/data. The cpm_1 fixture drives state/rollout; because cpm_1's
# ruler has no route to the finish, the first map whose ruler generates
# (tatmt-s1 by preference) drives lattice and tbeam. If no BSP exists the
# script prints a clear message and builds Release without a profile
# rather than failing: a fresh checkout still builds normally.
#
# The profile is cached, not rebuilt, on every invocation. Retrain it
# after a meaningful change to a hot path with `just tas-pgo`.
set -euo pipefail

root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
cd "$root"

mode=if-missing
case "${1:-}" in
	--if-missing) mode=if-missing ;;
	--force) mode=force ;;
	-h|--help)
		sed -n '2,30p' "$0" | sed 's/^# \{0,1\}//'
		exit 0
		;;
	*)
		echo "usage: $0 [--if-missing|--force]" >&2
		exit 2
		;;
esac

jobs=${PUFFLING_PGO_JOBS:-8}
threads=${PUFFLING_THREADS:-8}
profile=build/pgo/puffling.profdata
pgo_dir=build/pgo
gen_dir=build/pgo-gen
release_dir=build/release

build_release() {
	cmake -S . -B "$release_dir" -DCMAKE_BUILD_TYPE=Release
	if [ "${1:-}" = clean ]; then
		# A new profile changes no command-line argument when the path is
		# unchanged, so the build system would otherwise link the old
		# objects. An explicit retrain rebuilds from scratch.
		cmake --build "$release_dir" -j"$jobs" --clean-first
	else
		cmake --build "$release_dir" -j"$jobs"
	fi
	echo "pgo: built $release_dir/puffling"
}

if [ "$mode" = if-missing ] && [ -s "$profile" ]; then
	echo "pgo: using cached profile $profile (just tas-pgo regenerates it)"
	build_release
	exit 0
fi

# Pick the training BSP. Never bake a machine path into the script: the
# caller names one with PUFFLING_PGO_BSP, otherwise build/data is used.
bsp=${PUFFLING_PGO_BSP:-}
if [ -n "$bsp" ] && [ ! -f "$bsp" ]; then
	echo "pgo: PUFFLING_PGO_BSP=$bsp is not a file; ignoring it" >&2
	bsp=
fi
if [ -z "$bsp" ]; then
	if [ -f build/data/cpm_1.bsp ]; then
		bsp=build/data/cpm_1.bsp
	elif [ -d build/data ]; then
		bsp=$(find build/data -maxdepth 1 -type f -name '*.bsp' | LC_ALL=C sort | sed -n '1p')
	fi
fi

if [ -z "$bsp" ]; then
	echo "pgo: no training BSP found"
	echo "pgo: set PUFFLING_PGO_BSP=<map.bsp> or run 'just tas-map <map>' to fill build/data"
	echo "pgo: building Release without profile-guided optimization"
	build_release
	exit 0
fi

# The trackside fixture belongs to cpm_1. Use a build/data copy when it
# exists, otherwise the caller's BSP if that is cpm_1.
fixture_bsp=
if [ -f build/data/cpm_1.bsp ]; then
	fixture_bsp=build/data/cpm_1.bsp
else
	case "$bsp" in
		*/cpm_1.bsp|cpm_1.bsp) fixture_bsp=$bsp ;;
	esac
fi
fixture_plan=fixtures/cpm/haste-pickup-8ms.tas
if [ ! -f "$fixture_plan" ]; then
	fixture_bsp=
fi

mkdir -p "$pgo_dir"
rm -f "$pgo_dir"/*.profraw

# Profile generation runs the instrumented simulator, not the release
# binary. Clearing the profile path is important when retraining: the
# old file still exists and Clang cannot generate and consume a profile
# in the same compile.
echo "pgo: configuring instrumented build in $gen_dir"
cmake -S . -B "$gen_dir" \
	-DCMAKE_BUILD_TYPE=Release \
	-DPUFFLING_PGO_PROFILE= \
	-DCMAKE_C_FLAGS=-fprofile-instr-generate \
	-DCMAKE_CXX_FLAGS=-fprofile-instr-generate \
	-DCMAKE_EXE_LINKER_FLAGS=-fprofile-instr-generate
cmake --build "$gen_dir" -j"$jobs" --target puffling
gen=$gen_dir/puffling
if [ ! -x "$gen" ]; then
	echo "pgo: instrumented binary $gen was not produced" >&2
	exit 1
fi

# One raw file per process: %p is the pid and %m the binary signature, so
# a forked search cannot overwrite another process's counters.
export LLVM_PROFILE_FILE="$pgo_dir/prof-%p-%m.profraw"
export PUFFLING_THREADS=$threads

train() {
	local log=$1
	shift
	echo "pgo: training: $*"
	if ! "$@" >"$log" 2>&1; then
		echo "pgo: training command failed; last lines of $log:" >&2
		tail -20 "$log" >&2
		exit 1
	fi
}

train_start=$SECONDS

# state/rollout on the hand-authored cpm_1 fixture: the short deterministic
# replay that exercises the pmove and the CSV path.
if [ -n "$fixture_bsp" ]; then
	train "$pgo_dir/fixture-state.log" \
		"$gen" state "$fixture_bsp" "$fixture_plan"
	train "$pgo_dir/fixture-rollout.log" \
		"$gen" rollout "$fixture_bsp" "$fixture_plan" --csv "$pgo_dir/fixture.csv"
fi

# Pick a map whose generated ruler reaches the finish. cpm_1 is tried
# first when it is the training BSP, then tatmt-s1, then the other BSPs.
candidates=()
seen=" "
add_candidate() {
	case "$seen" in
		*" $1 "*) return 0 ;;
	esac
	[ -f "$1" ] || return 0
	candidates+=("$1")
	seen="$seen$1 "
}
add_candidate "$bsp"
add_candidate build/data/tatmt-s1.bsp
for candidate in build/data/*.bsp; do
	if [ -f "$candidate" ]; then
		add_candidate "$candidate"
	fi
done

search_bsp=
ruler=$pgo_dir/ruler.txt
for candidate in "${candidates[@]}"; do
	if "$gen" ruler "$candidate" --out "$ruler" >"$pgo_dir/ruler.log" 2>&1; then
		search_bsp=$candidate
		break
	fi
done

if [ -n "$search_bsp" ]; then
	echo "pgo: generated $ruler from $search_bsp"
	# A five-second-budget lattice build, then replay its plan: the shortest run
	# that still walks the full ARA* expansion and the pmove at once.
	train "$pgo_dir/lattice.log" \
		"$gen" lattice "$search_bsp" --ruler "$ruler" --time 5 \
			--bucket 0.5 --headings 21 --out "$pgo_dir/lattice.tas"
	train "$pgo_dir/lattice-state.log" \
		"$gen" state "$search_bsp" "$pgo_dir/lattice.tas"
	train "$pgo_dir/lattice-rollout.log" \
		"$gen" rollout "$search_bsp" "$pgo_dir/lattice.tas" --csv "$pgo_dir/lattice.csv"
	# Start the beam 800 ticks up the lattice plan and let it run 1200:
	# it reaches the finish from there, so the command succeeds, while
	# still spending a useful stretch in the per-tick beam loop. A beam
	# from the spawn needs more than 2000 ticks on this course and returns
	# failure when the budget runs out, which is not a good training run.
	train "$pgo_dir/tbeam.log" \
		"$gen" tbeam "$search_bsp" --ruler "$ruler" \
			--prefix "$pgo_dir/lattice.tas" --prefix-ticks 800 \
			--width 128 --ticks 1200 --threads "$threads" \
			--out "$pgo_dir/tbeam.tas"
else
	echo "pgo: no training map produced a ruler; skipping lattice and tbeam"
	search_bsp=$bsp
fi

# Platform sweeps and a nav build cover the collision-query heavy tools.
train "$pgo_dir/platforms.log" "$gen" platforms "$search_bsp" --sweep
train "$pgo_dir/nav.log" "$gen" nav "$search_bsp" --build --threads "$threads" \
	--out "$pgo_dir/nav.txt"

if ! compgen -G "$pgo_dir/*.profraw" >/dev/null; then
	echo "pgo: training wrote no profiles; building Release without profile-guided optimization"
	build_release
	exit 0
fi

if command -v xcrun >/dev/null 2>&1 && xcrun --find llvm-profdata >/dev/null 2>&1; then
	profdata_cmd=(xcrun llvm-profdata)
elif command -v llvm-profdata >/dev/null 2>&1; then
	profdata_cmd=(llvm-profdata)
else
	echo "pgo: llvm-profdata not found; building Release without profile-guided optimization" >&2
	build_release
	exit 0
fi

echo "pgo: merging $(find "$pgo_dir" -maxdepth 1 -name '*.profraw' | wc -l | tr -d ' ') raw profiles"
"${profdata_cmd[@]}" merge -o "$profile.tmp" "$pgo_dir"/*.profraw
mv "$profile.tmp" "$profile"
echo "pgo: wrote $profile ($(wc -c <"$profile" | tr -d ' ') bytes)"
echo "pgo: training took $((SECONDS - train_start)) s"

build_release clean
