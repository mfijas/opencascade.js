#!/bin/bash
# check-patches.sh <OCCT tree at the commit in DEPS.json, clean>
#
# Applies every patch build-wasm.sh applies, in its order, twice: an image build does so too, and
# a patch must take its file as patched by the later ones for "already patched". Changes the tree.
set -euo pipefail
export OCCT_ROOT; OCCT_ROOT=$(cd "$1" && pwd)
cd "$(dirname "$0")/.."
patches=$(grep -oE 'src/patches/patch_[a-z0-9_]+\.py' build-wasm.sh)
[ -n "$patches" ] || { echo "no patches found in build-wasm.sh" >&2; exit 1; }
missing=$(comm -23 <(ls src/patches/patch_*.py | sort) <(sort <<< "$patches"))
[ -z "$missing" ] || { echo "not applied by build-wasm.sh: $missing" >&2; exit 1; }
log=$(mktemp)
for pass in 1 2; do
  for p in $patches; do
    python3 "$p" > "$log" 2>&1 || { echo "pass $pass: $p failed" >&2; cat "$log" >&2; exit 1; }
  done
  sum=$(cd "$OCCT_ROOT" && find src -type f -print0 | sort -z | xargs -0 shasum -a 256 | shasum -a 256)
  [ $pass = 1 ] && first=$sum
done
[ "$first" = "$sum" ] || { echo "the second pass changed the tree" >&2; exit 1; }
echo "$(wc -l <<< "$patches" | tr -d ' ') patches applied, and unchanged by a second pass"
