# SPDX-License-Identifier: GPL-2.0-or-later
#!/bin/sh
# Rank maps by CPM viability with puffling envelope.
#
#   tools/survey.sh [out-dir] <bsp> ...
#
# Each map gets its own log in out-dir (default /tmp/puffling-survey); the
# table at the end is the summary line of each, sorted by margin. Run from
# puffling/ after `just tas-sim`.
set -u
out=/tmp/puffling-survey
case "${1:-}" in *:*) ;; ?*) out=$1; shift ;; esac
mkdir -p "$out"
for bsp in "$@"; do
	name=$(basename "$bsp" .bsp)
	./build/release/puffling envelope "$bsp" --nav-out "$out/$name-route.txt" \
		> "$out/$name.log" 2>&1
done
printf '%-14s %-4s %8s %5s %8s %9s %8s %8s %6s %8s %11s %s\n' \
	map phys route steps largest threshold apex margin nav32 needApex launch@arc verdict
for bsp in "$@"; do
	name=$(basename "$bsp" .bsp)
	line=$(grep '^envelope: summary' "$out/$name.log" || echo "envelope: summary verdict=ERROR")
	get() { echo "$line" | tr ' ' '\n' | sed -n "s/^$1=//p"; }
	printf '%-14s %-4s %8s %5s %8s %9s %8s %8s %6s %8s %11s %s\n' \
		"$name" cpm "$(get route)" "$(get steps)" "$(get largest)" "$(get threshold)" \
		"$(get apex)" "$(get margin)" "$(get nav32)" "$(get needApex)" "$(get launch)" "$(get verdict)"
done | sort -k8 -g -r
