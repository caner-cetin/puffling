#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
#
# Build the untouched baseline binary for tools/bench.sh from a git ref
# (default main). The tree is built in a throwaway worktree under
# build/bench/, with PGO off, and the resulting puffling is saved at
# build/bench/puffling-base. Nothing in the ref or the current checkout is
# modified.
#
#   tools/bench-baseline.sh [ref]
#   tools/bench-baseline.sh 5dbe6ea
#
# PGO-off is the clean attribution build: no profile changes code layout or
# inlining, so a difference is the source change. For a PGO-on A/B build
# both sides against the same profile, as described in tools/bench.sh.
set -euo pipefail

root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
cd "$root"

ref=${1:-main}
src=build/bench/base-src
build=build/bench/base-build
out=build/bench/puffling-base
jobs=${PUFFLING_BENCH_JOBS:-8}

if ! git rev-parse --verify --quiet "$ref^{commit}" >/dev/null; then
	echo "bench-baseline: no such ref: $ref" >&2
	exit 2
fi
mkdir -p build/bench

# A previous run leaves a registered worktree and a build tree with absolute
# paths. Remove both so the baseline is a real build of the named ref.
git worktree remove --force "$src" >/dev/null 2>&1 || true
rm -rf "$src" "$build"

echo "bench-baseline: worktree $src at $(git rev-parse --short "$ref")"
git worktree add --detach "$src" "$ref" >/dev/null
trap 'git worktree remove --force "$src" >/dev/null 2>&1 || true' EXIT INT TERM

echo "bench-baseline: configure/build (Release, PGO off)"
cmake -S "$src" -B "$build" -DCMAKE_BUILD_TYPE=Release -DPUFFLING_PGO_PROFILE= >/dev/null
cmake --build "$build" -j"$jobs" --target puffling >/dev/null

cp "$build/puffling" "$out"
echo "bench-baseline: wrote $out"
shasum -a 256 "$out" 2>/dev/null || sha256sum "$out"
