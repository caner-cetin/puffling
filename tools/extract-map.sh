#!/bin/sh
# Extract a BSP from the prepared game data into build/data.
#
#   tools/extract-map.sh <map> [out-dir]
#
# PUFFLING_GAMEDATA selects the data directory (default gamedata/movement).
# It may be a prepared movement tree (current/defrag, current/baseq3) or a
# raw directory of OpenArena and DeFRaG pk3s. Nothing map-derived is
# tracked; `just data` calls this and writes build/data/.
set -eu

here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root=$(CDPATH= cd -- "$here/.." && pwd)

if [ "$#" -lt 1 ]; then
	echo "usage: $0 <map> [out-dir]" >&2
	exit 2
fi

map=${1%.bsp}
out=${2:-"$root/build/data"}
gamedata=${PUFFLING_GAMEDATA:-"$root/gamedata/movement"}

case "$map" in
	''|*[!A-Za-z0-9._-]*)
		echo "extract-map: invalid map name: $map" >&2
		exit 2
		;;
esac

mkdir -p "$out"
dest=$out/$map.bsp
entry=maps/$map.bsp
tmp=$out/.$map.bsp.$$
trap 'rm -f "$tmp"' EXIT INT TERM

for loose in \
	"$gamedata/current/defrag/maps/$map.bsp" \
	"$gamedata/maps/$map.bsp" \
	"$gamedata/$map.bsp"
do
	if [ -f "$loose" ]; then
		cp "$loose" "$tmp"
		mv "$tmp" "$dest"
		echo "extracted $map -> $dest (loose)"
		exit 0
	fi
done

for dir in \
	"$gamedata/current/defrag" \
	"$gamedata/current/baseq3" \
	"$gamedata/defrag" \
	"$gamedata/baseoa" \
	"$gamedata/maps" \
	"$gamedata"
do
	for pk3 in "$dir"/*.pk3; do
		[ -f "$pk3" ] || continue
		if ! unzip -l "$pk3" "$entry" >/dev/null 2>&1; then
			continue
		fi
		if unzip -p "$pk3" "$entry" >"$tmp" 2>/dev/null; then
			mv "$tmp" "$dest"
			echo "extracted $map -> $dest ($(basename "$pk3"))"
			exit 0
		fi
	done
done

echo "extract-map: no $entry under $gamedata" >&2
echo "extract-map: set PUFFLING_GAMEDATA to the prepared movement data" >&2
exit 1
