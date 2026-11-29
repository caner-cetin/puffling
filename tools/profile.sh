#!/usr/bin/env bash
# Profile one puffling command with Tracy, headless, and print where the
# time went. Agents never open the Tracy GUI: tracy-capture records the
# trace, tracy-csvexport turns it into per-zone CSV, DuckDB ranks it.
#
#   tools/profile.sh <name> <puffling args...>
#   PROFILE_HOT=1 tools/profile.sh <name> ...   also time every simStep
#
# Writes build/profile/<name>.tracy, <name>.csv (self time per zone) and
# <name>-total.csv (inclusive time). Uses port 8099: Tracy's default
# 8086 is the arena's TAS report server. A forked fan or cut search
# profiles only its parent; profile one root (--cut-tick with
# --cut-step 1000000, or --windup K) to see the search itself.
set -euo pipefail
name=${1:?name}; shift
dir=build/profile
hot=OFF; [ "${PROFILE_HOT:-0}" = 1 ] && hot=ON
cmake -S . -B "$dir" -DCMAKE_BUILD_TYPE=Release -DPUFFLING_TRACY=ON -DPUFFLING_TRACY_HOT=$hot > /dev/null
cmake --build "$dir" -j8 --target puffling > /dev/null
port=${TRACY_PORT:-8099}
trace=$dir/$name.tracy
rm -f "$trace"
tracy-capture -o "$trace" -a 127.0.0.1 -p "$port" -f > "$dir/$name.capture.log" 2>&1 &
cap=$!
# TRACY_NO_EXIT: the run waits at exit until the capture has every event.
# Localhost and IPv4 only: the capture dials 127.0.0.1, and a client on
# ::1 alone is never found.
TRACY_PORT=$port TRACY_NO_EXIT=1 TRACY_ONLY_LOCALHOST=1 TRACY_ONLY_IPV4=1 \
	"$dir/puffling" "$@" > "$dir/$name.out" 2>&1 &
run=$!
wait "$run" || true
# the capture ends when the client disconnects; give it a bound anyway
for _ in $(seq 1 120); do kill -0 "$cap" 2>/dev/null || break; perl -e 'select(undef,undef,undef,0.5)'; done
kill "$cap" 2>/dev/null || true
wait "$cap" 2>/dev/null || true
if [ ! -s "$trace" ]; then
	echo "profile: no trace written; see $dir/$name.capture.log" >&2
	exit 1
fi
tracy-csvexport -e "$trace" > "$dir/$name.csv"
tracy-csvexport "$trace" > "$dir/$name-total.csv"
tail -3 "$dir/$name.out"
echo "profile: $trace, self times $dir/$name.csv, inclusive $dir/$name-total.csv"
"$(dirname "$0")/sql.sh" profile csv="$dir/$name.csv" top="${PROFILE_TOP:-15}" 2>/dev/null
