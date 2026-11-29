#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
#
# Fixed-work A/B benchmark for two puffling binaries. Every workload is a
# deterministic command with a fixed state/plan/beam budget, so the work is
# identical run to run (unlike a --time box, which is a different amount of
# work on every run). Wall and user time are measured with /usr/bin/time -p,
# runs alternate A/B order, and the median of N measured runs is printed.
# The workload's output file is hashed: a hash mismatch between the two
# binaries is a behavioral difference, not noise.
#
#   # PGO off, clean attribution: baseline binary saved from main, candidate
#   # from this tree.
#   tools/bench.sh build/bench/puffling-base build/check/puffling
#
#   tools/bench.sh -n 3 --platforms build/bench/puffling-base build/release/puffling
#
#   just bench                       # same defaults, 5 runs, lattice+tbeam
#   just bench -n 3 --platforms
#
# The default baseline path is build/bench/puffling-base and the default
# candidate is build/bench/cand/puffling, both PGO off. `just bench-build`
# makes that pair: it saves main's untouched binary and builds this tree in
# a separate Release directory with -DPUFFLING_PGO_PROFILE=. For a manual
# candidate without the recipe:
#
#   cmake -S . -B build/bench/cand -DCMAKE_BUILD_TYPE=Release \
#     -DPUFFLING_PGO_PROFILE=
#   cmake --build build/bench/cand -j8 --target puffling
#   tools/bench.sh build/bench/puffling-base build/bench/cand/puffling
#
# For the same A/B with PGO on, build both sides against the same profile
# (a profile trained on the baseline sources, so layout is the only change):
#
#   cmake -S . -B build/bench/cand-pgo -DCMAKE_BUILD_TYPE=Release
#   cmake --build build/bench/cand-pgo -j8 --target puffling
#   tools/bench.sh build/bench/puffling-base-pgo build/bench/cand-pgo/puffling
#
# Workloads:
#   lattice    --max-states 5000 on build/data/tatmt-s1.bsp, one thread
#   tbeam      1200 ticks, width 256, one thread, from the baseline lattice
#              plan's tick 800 (a fixed prefix, so the same beam work)
#   platforms  platforms --sweep on build/data/df_cpma3x-4.bsp; the
#              .cache/platforms cache is cleared before every run
#
# Artifacts (ruler and tbeam prefix) live in build/bench/art and are made
# once with the baseline binary, so both sides run the same input.
set -euo pipefail

root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
cd "$root"

runs=5
warmup=1
threads=1
plat_threads=8
workloads=lattice,tbeam
bsp=build/data/tatmt-s1.bsp
plat_bsp=build/data/df_cpma3x-4.bsp
art=build/bench/art
json=
verify=1

usage() {
	sed -n '2,55p' "$0" | sed 's/^# \{0,1\}//'
}

while [ "$#" -gt 0 ]; do
	case "$1" in
		-n) runs=$2; shift 2 ;;
		-w) warmup=$2; shift 2 ;;
		-t) workloads=$2; shift 2 ;;
		--threads) threads=$2; shift 2 ;;
		--platforms-threads) plat_threads=$2; shift 2 ;;
		--bsp) bsp=$2; shift 2 ;;
		--platforms-bsp) plat_bsp=$2; shift 2 ;;
		--art) art=$2; shift 2 ;;
		--json) json=$2; shift 2 ;;
		--no-verify) verify=0; shift ;;
		--platforms) workloads=lattice,tbeam,platforms; shift ;;
		-h|--help) usage; exit 0 ;;
		--) shift; break ;;
		-*) echo "bench: unknown option: $1" >&2; usage >&2; exit 2 ;;
		*) break ;;
	esac
done

base=${1:-build/bench/puffling-base}
cand=${2:-build/bench/cand/puffling}
if [ "$#" -gt 2 ]; then
	echo "bench: too many arguments" >&2
	usage >&2
	exit 2
fi

for bin in "$base" "$cand"; do
	if [ ! -x "$bin" ]; then
		echo "bench: $bin is not executable; run 'just bench-build' first" >&2
		exit 2
	fi
done
if [ "$runs" -lt 1 ] || [ "$warmup" -lt 0 ]; then
	echo "bench: -n must be >= 1 and -w >= 0" >&2
	exit 2
fi

names=()
oldifs=$IFS
IFS=,
for name in $workloads; do
	[ -n "$name" ] || continue
	case "$name" in
		lattice|tbeam|platforms) names+=("$name") ;;
		*) echo "bench: unknown workload: $name" >&2; exit 2 ;;
	esac
done
IFS=$oldifs
if [ "${#names[@]}" -eq 0 ]; then
	echo "bench: no workloads selected" >&2
	exit 2
fi

if [ ! -f "$bsp" ]; then
	echo "bench: missing $bsp; run 'just tas-map tatmt-s1'" >&2
	exit 2
fi
for name in "${names[@]}"; do
	if [ "$name" = platforms ] && [ ! -f "$plat_bsp" ]; then
		echo "bench: missing $plat_bsp; run 'just tas-map df_cpma3x-4'" >&2
		exit 2
	fi
done

sha() {
	if command -v shasum >/dev/null 2>&1; then
		shasum -a 256 "$1" | cut -d' ' -f1
	else
		sha256sum "$1" | cut -d' ' -f1
	fi
}

# The fixed inputs must not change between the two binaries. Make them once
# with the baseline, then leave them alone.
mkdir -p "$art"
map=$(basename "$bsp" .bsp)
ruler=$art/ruler-$map.txt
prefix=$art/lat-$map.tas
if [ ! -f "$ruler" ]; then
	echo "bench: making ruler $ruler with $base"
	PUFFLING_THREADS=1 "$base" ruler "$bsp" --out "$ruler" >"$art/ruler.log" 2>&1
fi
wants_tbeam=0
for name in "${names[@]}"; do
	if [ "$name" = tbeam ]; then
		wants_tbeam=1
	fi
done
if [ "$wants_tbeam" = 1 ] && [ ! -f "$prefix" ]; then
	echo "bench: making tbeam prefix $prefix with $base"
	PUFFLING_THREADS=1 "$base" lattice "$bsp" --ruler "$ruler" \
		--max-states 5000 --bucket 0.5 --headings 21 \
		--out "$prefix" >"$art/prefix.log" 2>&1
fi

tmp=$(mktemp -d "${TMPDIR:-/tmp}/puffling-bench.XXXXXX")
if [ "${PUFFLING_BENCH_KEEP:-0}" = 1 ]; then
	trap 'echo "bench: kept $tmp"' EXIT INT TERM
else
	trap 'rm -rf "$tmp"' EXIT INT TERM
fi

# ARGS and ENVV are set by workload_args. Both arrays are plain arrays, so
# the empty case expands cleanly.
ARGS=()
ENVV=()

workload_args() {
	local name=$1 out=$2
	ARGS=()
	ENVV=()
	case "$name" in
		lattice)
			ENVV=(PUFFLING_THREADS=$threads)
			ARGS=(lattice "$bsp" --ruler "$ruler" --max-states 5000
				--bucket 0.5 --headings 21 --out "$out")
			;;
		tbeam)
			ENVV=(PUFFLING_THREADS=$threads)
			ARGS=(tbeam "$bsp" --ruler "$ruler" --prefix "$prefix"
				--prefix-ticks 800 --width 256 --ticks 1200
				--threads "$threads" --out "$out")
			;;
		platforms)
			# The sweep cache would turn later runs into a cache read, not
			# the sweep. Clear it before every run, including warmups.
			rm -rf .cache/platforms
			ARGS=(platforms "$plat_bsp" --sweep --threads "$plat_threads")
			;;
	esac
}

# measure <binary> <workload> <tag> <dir> <side>: run once, append
# "wall user sys" to <dir>/<side>.times and print the output hash.
measure() {
	local bin=$1 name=$2 tag=$3 dir=$4 side=$5
	local out=$dir/$name-$tag.tas log=$dir/$name-$tag.log
	local sout=$dir/$name-$tag.stdout
	local rc=0
	workload_args "$name" "$out"
	# Do not send stdout to --out: the plan file and the command's progress
	# output are separate, and mixing them made the hash depend on timing.
	env "${ENVV[@]}" /usr/bin/time -p "$bin" "${ARGS[@]}" >"$sout" 2>"$log" || rc=$?
	if [ "$rc" -ne 0 ]; then
		echo "bench: $name failed with $bin (exit $rc); $log:" >&2
		tail -20 "$log" >&2
		exit 1
	fi
	local wall user sys
	wall=$(awk '$1 == "real" { print $2 }' "$log" | tail -1)
	user=$(awk '$1 == "user" { print $2 }' "$log" | tail -1)
	sys=$(awk '$1 == "sys" { print $2 }' "$log" | tail -1)
	if [ -z "$wall" ] || [ -z "$user" ]; then
		echo "bench: no timing in $log" >&2
		tail -20 "$log" >&2
		exit 1
	fi
	echo "$wall $user $sys" >>"$dir/$side.times"
	if [ -f "$out" ]; then
		sha "$out"
	else
		echo none
	fi
}

# median <file> <column>
median() {
	awk -v col="$2" '{ print $col }' "$1" | sort -n | awk '
		{ a[NR] = $1 }
		END {
			if (NR == 0) { print "nan"; exit }
			if (NR % 2) print a[(NR + 1) / 2]
			else printf "%.6f\n", (a[NR / 2] + a[NR / 2 + 1]) / 2
		}'
}

pct() {
	awk -v b="$1" -v c="$2" 'BEGIN {
		if (b == 0 || b == "nan" || c == "nan") { print "-"; exit }
		printf "%+.1f%%", (c - b) * 100.0 / b
	}'
}

echo "bench: base $base"
echo "bench: cand $cand"
echo "bench: workloads $workloads, runs $runs (warmup $warmup), threads $threads"
echo "bench: base sha256 $(sha "$base") size $(wc -c <"$base" | tr -d ' ')"
echo "bench: cand sha256 $(sha "$cand") size $(wc -c <"$cand" | tr -d ' ')"

printf '\n%-12s %10s %10s %8s %10s %10s %8s %8s\n' \
	"workload" "base wall" "cand wall" "delta" "base user" "cand user" "delta" "output"

json_rows=()
for name in "${names[@]}"; do
	dir=$tmp/$name
	mkdir -p "$dir"
	: >"$dir/base.times"
	: >"$dir/cand.times"
	: >"$dir/base.hash"
	: >"$dir/cand.hash"

	# Unmeasured runs, so the first measured run is not paying for the page
	# cache and the map load. Platforms clears its cache per run.
	w=0
	while [ "$w" -lt "$warmup" ]; do
		measure "$base" "$name" "warm-base-$w" "$dir" base >/dev/null
		measure "$cand" "$name" "warm-cand-$w" "$dir" cand >/dev/null
		w=$((w + 1))
	done
	: >"$dir/base.times"
	: >"$dir/cand.times"

	i=1
	while [ "$i" -le "$runs" ]; do
		# Alternate which side goes first, so a thermal drift or a busy
		# machine does not land on one binary.
		if [ $((i % 2)) -eq 1 ]; then
			first=$base; first_side=base
			second=$cand; second_side=cand
		else
			first=$cand; first_side=cand
			second=$base; second_side=base
		fi
		h=$(measure "$first" "$name" "$first_side-$i" "$dir" "$first_side")
		printf '%s\n' "$h" >>"$dir/$first_side.hash"
		h=$(measure "$second" "$name" "$second_side-$i" "$dir" "$second_side")
		printf '%s\n' "$h" >>"$dir/$second_side.hash"
		i=$((i + 1))
	done

	base_wall=$(median "$dir/base.times" 1)
	cand_wall=$(median "$dir/cand.times" 1)
	base_user=$(median "$dir/base.times" 2)
	cand_user=$(median "$dir/cand.times" 2)

	out="same"
	if [ "$verify" = 1 ]; then
		if [ "$(sort -u "$dir/base.hash" | wc -l | tr -d ' ')" != 1 ] ||
		   [ "$(sort -u "$dir/cand.hash" | wc -l | tr -d ' ')" != 1 ]; then
			out="NONDET"
		elif [ "$(head -1 "$dir/base.hash")" != "$(head -1 "$dir/cand.hash")" ]; then
			out="DIFF"
		fi
	fi

	printf '%-12s %10s %10s %8s %10s %10s %8s %8s\n' \
		"$name" "$base_wall" "$cand_wall" "$(pct "$base_wall" "$cand_wall")" \
		"$base_user" "$cand_user" "$(pct "$base_user" "$cand_user")" "$out"

	json_rows+=("{\"workload\":\"$name\",\"base_wall\":$base_wall,\"cand_wall\":$cand_wall,\"base_user\":$base_user,\"cand_user\":$cand_user,\"output\":\"$out\"}")
done

echo
echo "bench: wall is the median of $runs runs after $warmup warmup(s); user is CPU time"
echo "bench: output compares each side's own plan; platforms writes no plan, so"
echo "bench: its output column is not a correctness check"
if [ -n "$json" ]; then
	mkdir -p "$(dirname "$json")"
	{
		printf '{"base":"%s","candidate":"%s","runs":%d,' "$base" "$cand" "$runs"
		printf '"rows":['
		first=1
		for row in "${json_rows[@]}"; do
			[ "$first" = 1 ] || printf ','
			first=0
			printf '%s' "$row"
		done
		printf ']}\n'
	} >"$json"
	echo "bench: wrote $json"
fi
