#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Line coverage per crate (cargo-llvm-cov): a report, not a gate.
#
#   scripts/coverage.sh            run the tests and print the report
#   scripts/coverage.sh --report   print the report of the last run again
#
# Some tests stop programs while they write their profile. Such a profile cannot be read and is left
# out; the report says how many there are, and more than 5 % of all fail it.
set -eu
cd "$(dirname "$0")/.."
SUB=--workspace
[ "${1:-}" != --report ] || SUB=report
ERR=$(mktemp)
trap 'rm -f "$ERR"' EXIT
st=0
cargo llvm-cov $SUB --failure-mode all --summary-only 2> "$ERR" || st=$?
cat "$ERR" >&2
[ "$st" = 0 ] || exit "$st"
DIR=$(cargo metadata --no-deps --format-version 1 | python3 -c 'import json, sys; print(json.load(sys.stdin)["target_directory"])')
ALL=$(find "$DIR/llvm-cov-target" -maxdepth 1 -name '*.profraw' | wc -l)
BAD=$(grep -c '^warning: .*\.profraw: ' "$ERR" || true)
echo "profiles: $BAD of $ALL could not be read and are left out"
[ "$ALL" -gt 0 ] || { echo "coverage: no profiles found"; exit 1; }
[ $((BAD * 100)) -le $((ALL * 5)) ] || { echo "coverage: more than 5 % of the profiles are missing"; exit 1; }
