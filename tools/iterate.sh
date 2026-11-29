#!/usr/bin/env bash
# The self-ruler loop: each round samples a ruler from the best plan so far,
# searches suffixes from cuts along that plan on its own line, optimises
# the winner and keeps it only if the simulator says it is faster. It needs
# no demo: the line comes from the tools' own previous best.
#
#   tools/iterate.sh <map> <seed.tas> [--rounds N] [--cut-from A] [--cut-step S]
#                    [--lattice-time S] [--optim-time S] [--work DIR] [-- lattice args...]
#
# Lattice arguments after -- are appended to the defaults (--bucket 0.5
# --headings 21 --h-speed auto), so a later flag overrides an earlier one.
# The plans carry their own physics switches (# env rows), so nothing needs
# exporting. The result is a sim time: gate the best plan before trusting it.
set -euo pipefail

map=${1:?map}; seed=${2:?seed plan}; shift 2
rounds=6; cutFrom=600; cutStep=1500; latTime=60; optTime=120
work=build/plans/$map/iterate
extra=()
while [ $# -gt 0 ]; do
	case $1 in
		--rounds) rounds=$2; shift 2 ;;
		--cut-from) cutFrom=$2; shift 2 ;;
		--cut-step) cutStep=$2; shift 2 ;;
		--lattice-time) latTime=$2; shift 2 ;;
		--optim-time) optTime=$2; shift 2 ;;
		--work) work=$2; shift 2 ;;
		--) shift; extra=("$@"); break ;;
		*) echo "iterate: unknown option $1" >&2; exit 2 ;;
	esac
done

P=${PUFFLING:-build/release/puffling}
bsp=build/data/$map.bsp
mkdir -p "$work"
log=$work/progress.tsv

runms() {
	"$P" rollout "$bsp" "$1" 2>/dev/null | sed -n 's/^run time: \([0-9]*\) ms.*/\1/p'
}

best=$work/round-0.tas
cp "$seed" "$best"
cp "$seed.hops" "$best.hops" 2>/dev/null || true
bestMs=$(runms "$best")
if [ -z "$bestMs" ]; then
	echo "iterate: $seed does not finish in the simulator" >&2
	exit 1
fi
printf 'round\tcut_from\tlattice_ms\toptim_ms\tbest_ms\tplan\n' > "$log"
printf '0\t-\t-\t-\t%s\t%s\n' "$bestMs" "$seed" >> "$log"
echo "iterate: seed $bestMs ms"

phase=0
for ((k = 1; k <= rounds; k++)); do
	ruler=$work/ruler-$k.txt
	lat=$work/lattice-$k.tas
	opt=$work/optim-$k.tas
	from=$((cutFrom + phase * cutStep / 2))
	"$P" ruler "$bsp" --from-plan "$best" --out "$ruler" > /dev/null
	"$P" lattice "$bsp" --ruler "$ruler" --prefix "$best" --cut-from "$from" --cut-step "$cutStep" \
		--time "$latTime" --bucket 0.5 --headings 21 --h-speed auto ${extra[@]+"${extra[@]}"} \
		--out "$lat" > "$work/lattice-$k.log" 2>&1 || true
	latMs=$(runms "$lat" || true)
	optMs=
	if [ -n "$latMs" ]; then
		"$P" optim "$bsp" --plan "$lat" --time "$optTime" --out "$opt" > "$work/optim-$k.log" 2>&1 || true
		optMs=$(runms "$opt" || true)
	fi
	cand=; candMs=
	if [ -n "$optMs" ] && { [ -z "$latMs" ] || [ "$optMs" -le "$latMs" ]; }; then cand=$opt; candMs=$optMs
	elif [ -n "$latMs" ]; then cand=$lat; candMs=$latMs; fi
	if [ -n "$candMs" ] && [ "$candMs" -lt "$bestMs" ]; then
		best=$cand; bestMs=$candMs; phase=0
		echo "iterate: round $k: $bestMs ms ($best)"
	elif [ "$phase" -eq 0 ]; then
		# the same plan with the same cuts gives the same search: shift the
		# cuts half a step once before giving up
		phase=1
		echo "iterate: round $k: no gain (lattice ${latMs:--}, optim ${optMs:--}); shifting the cuts"
	else
		printf '%s\t%s\t%s\t%s\t%s\t%s\n' "$k" "$from" "${latMs:--}" "${optMs:--}" "$bestMs" "$best" >> "$log"
		echo "iterate: round $k: no gain again; stopping"
		break
	fi
	printf '%s\t%s\t%s\t%s\t%s\t%s\n' "$k" "$from" "${latMs:--}" "${optMs:--}" "$bestMs" "$best" >> "$log"
done
cp "$best" "$work/best.tas"
[ -f "$best.hops" ] && cp "$best.hops" "$work/best.tas.hops"
echo "iterate: best $bestMs ms, $work/best.tas (sim only: gate it)"
