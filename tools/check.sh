#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
#
# Deterministic pre-commit gate:
#   - configure and build a dedicated Release tree without PGO or ccache
#   - fail on compiler errors and any ": warning:" line
#   - run the Unity suite directly and through CTest
#   - diff the cpm_1 CLI outputs against tracked golden files
#
# Usage:
#   tools/check.sh                 # normal check
#   tools/check.sh --update-golden # rewrite fixtures/golden from this tree
#
# Map-dependent cases use PUFFLING_CHECK_BSP when set, otherwise the
# canonical relative path build/data/cpm_1.bsp. When that file is absent
# the check prints a skip message and still succeeds.
set -euo pipefail

root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
cd "$root"

update_golden=0
case "${1:-}" in
	'') ;;
	--update-golden) update_golden=1 ;;
	-h|--help)
		sed -n '2,17p' "$0" | sed 's/^# \{0,1\}//'
		exit 0
		;;
	*)
		echo "usage: $0 [--update-golden]" >&2
		exit 2
		;;
esac

# The golden replay must not inherit a local experiment's knobs.
unset PUFFLING_POWERUPS PUFFLING_LOCKSTEP PUFFLING_NO_SETTLE \
	PUFFLING_RAMP_JUMP PUFFLING_SIDE_ONLY PUFFLING_WALKOFF \
	PUFFLING_ROCKETS PUFFLING_ROCKET_PITCH PUFFLING_SQUASH \
	PUFFLING_SIDE_HOLD PUFFLING_SIDE_LATCH PUFFLING_YAW_CAP \
	PUFFLING_YAW_HOLD PUFFLING_CRASH PUFFLING_SLAM_SPEED \
	PUFFLING_VERBOSE PUFFLING_ENV_ANY

build=build/check
log=$build/build.log
bsp=${PUFFLING_CHECK_BSP:-build/data/cpm_1.bsp}
plan=fixtures/cpm/haste-pickup-8ms.tas
golden=fixtures/golden/cpm_1/haste-pickup-8ms
actual=$build/golden

if [[ $update_golden == 1 && "$bsp" != build/data/cpm_1.bsp ]]; then
	echo "check: --update-golden requires the canonical BSP path build/data/cpm_1.bsp" >&2
	exit 2
fi

# Reuse the tree only when it was configured for this check. Anything else
# (a manual configure, a different PGO or sanitizer setup) starts clean.
stamp='puffling-check-v1 Release pgo=off ccache=off'
if [[ ! -f "$build/.check-config" || "$(cat "$build/.check-config")" != "$stamp" ]]; then
	rm -rf "$build"
fi
mkdir -p "$build"

echo "check: build $build (Release, PGO off, ccache off)"
if ! (
	set -e
	echo "\$ cmake -S . -B $build -DCMAKE_BUILD_TYPE=Release -DPUFFLING_PGO_PROFILE="
	cmake -S . -B "$build" -DCMAKE_BUILD_TYPE=Release -DPUFFLING_PGO_PROFILE=
	echo "\$ CCACHE_DISABLE=1 cmake --build $build -j8"
	CCACHE_DISABLE=1 cmake --build "$build" -j8
) >"$log" 2>&1; then
	echo "check: FAIL: build failed; last 100 lines of $log:" >&2
	tail -n 100 "$log" >&2
	exit 1
fi

if grep -n ': warning:' "$log"; then
	echo "check: FAIL: compiler warnings above (full log: $log)" >&2
	exit 1
fi
if grep -n ': error:' "$log"; then
	echo "check: FAIL: compiler errors above (full log: $log)" >&2
	exit 1
fi

# Stamp only a configuration whose build was warning-free. A failed check
# starts clean next time, so an incremental build cannot hide the warning.
printf '%s\n' "$stamp" >"$build/.check-config"

echo "check: unit tests"
./build/check/puffling_tests
ctest --test-dir build/check --output-on-failure

if [[ ! -f "$bsp" ]]; then
	echo "check: skipping map-dependent checks: $bsp is absent"
	echo "check: add it with 'just tas-map cpm_1' (or copy the BSP into build/data)"
	echo "check: OK: build, warnings and unit tests"
	exit 0
fi

rm -rf "$actual"
mkdir -p "$actual"
if [[ $update_golden == 1 ]]; then
	mkdir -p "$golden"
fi

fail=0

run_case() {
	local name=$1 rc=0
	shift
	"$@" >"$actual/$name.stdout" 2>"$actual/$name.stderr" || rc=$?
	if (( rc != 0 )); then
		echo "check: FAIL: $name exited $rc" >&2
		cat "$actual/$name.stdout" "$actual/$name.stderr" >&2
		fail=1
	fi
}

compare_file() {
	local name=$1 expected=$2 actual_file=$3
	if [[ ! -f "$expected" ]]; then
		echo "check: FAIL: missing golden $expected" >&2
		echo "check: run 'just check --update-golden' with $bsp present" >&2
		fail=1
		return 1
	fi
	if ! diff -u "$expected" "$actual_file"; then
		echo "check: FAIL: $name differs from $expected" >&2
		fail=1
		return 1
	fi
}

run_case info "$build/puffling" info "$bsp"
run_case state "$build/puffling" state "$bsp" "$plan"
run_case rollout "$build/puffling" rollout "$bsp" "$plan" --csv "$actual/rollout.csv"
run_case contacts "$build/puffling" contacts "$bsp" "$plan" --csv "$actual/contacts.csv"

if (( fail )); then
	# Never rewrite goldens from a command that did not finish.
	echo "check: FAIL: map-dependent golden checks" >&2
	exit 1
fi

for name in info state rollout contacts; do
	if [[ $update_golden == 1 ]]; then
		cp "$actual/$name.stdout" "$golden/$name.stdout"
		cp "$actual/$name.stderr" "$golden/$name.stderr"
	fi
	compare_file "$name stdout" "$golden/$name.stdout" "$actual/$name.stdout" || true
	compare_file "$name stderr" "$golden/$name.stderr" "$actual/$name.stderr" || true
done
for name in rollout contacts; do
	if [[ $update_golden == 1 ]]; then
		cp "$actual/$name.csv" "$golden/$name.csv"
	fi
	compare_file "$name csv" "$golden/$name.csv" "$actual/$name.csv" || true
done

if (( fail )); then
	echo "check: FAIL: map-dependent golden checks" >&2
	exit 1
fi

if [[ $update_golden == 1 ]]; then
	echo "check: updated $golden"
fi
echo "check: OK: build, warnings, unit tests and map goldens ($bsp)"
