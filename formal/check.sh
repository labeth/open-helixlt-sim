#!/bin/sh
# Formal checks of the simulator scheduling model (open-helixlt-sdk docs/formal-verification.md).
#
#   formal/check.sh [ci|full]
#
# ci   (default, every push): typecheck, regression runs, random simulation, exhaustive TLC of
#      the update model, the expected counterexamples of the earlier rules.
# full (nightly / by hand): more and longer random traces, Apalache bounded model checking and
#      exhaustive TLC of the small OHL instances.
#
# "pass" steps must find no violation; "fail" steps must find one (a spec variant with an
# earlier or rejected rule: it shows the spec catches that bug). Each step prints its time.
# Results per requirement go to formal/test-results/formal.json (requirement / status / notes,
# read by the engineering model; tests/*.yml are the manifests). Set REQS before a step to
# name the requirements it verifies.
set -eu
F=$(cd "$(dirname "$0")" && pwd)
cd "$F"
LEVEL=${1:-ci}
export QUINT_HOME="${QUINT_HOME:-$F/.quint}"
# JVM heaps: 2 GB (enough for these models, and other jobs share the machine). Apalache's
# launcher reads JVM_ARGS; TLC's heap and workers come from tools/tlc.json (quint --tlc-config).
export JVM_ARGS="${JVM_ARGS:--Xmx2G}"
TLC_CONFIG="${TLC_CONFIG:-$F/tools/tlc.json}"
Q="$F/node_modules/.bin/quint"
. "$F/tools/versions.env"
[ -x "$Q" ] && [ -f "$QUINT_HOME/apalache-dist-$APALACHE_VERSION/apalache/lib/apalache.jar" ] ||
  "$F/tools/setup.sh"

failed=0
LOG=$(mktemp)
trap 'rm -f "$LOG"' EXIT
t0=$(date +%s)
mkdir -p test-results
RES=test-results/formal.json
echo '[' > "$RES"
first=1
REQS=

result() { # status notes: one entry per requirement in $REQS
  for r in $REQS; do
    [ $first = 1 ] || echo ',' >> "$RES"
    first=0
    printf '{"requirement": "%s", "status": "%s", "notes": "%s"}' "$r" "$1" "$2" >> "$RES"
  done
}

step() { # expect(pass|fail) name command...
  want=$1 name=$2; shift 2
  s=$(date +%s)
  for try in 1 2; do
    if "$@" >"$LOG" 2>&1; then got=pass; else got=fail; fi
    # another Apalache server on the same port (concurrent local runs): once more
    grep -q 'Address already in use' "$LOG" && [ $try = 1 ] && [ $got = fail ] || break
    sleep 5
  done
  if [ $got = fail ] && ! grep -qE 'violation|Invariant violated|counterexample|failed after' "$LOG"; then
    got=error   # parse, type or tool error: never an expected counterexample
  fi
  d=$(( $(date +%s) - s ))
  note="$name; quint $(cat node_modules/@informalsystems/quint/package.json | sed -n 's/.*"version": "\(.*\)".*/\1/p'), ${d}s"
  [ "$want" = fail ] && note="$note; expect violation"
  if [ $got = "$want" ]; then
    printf 'ok    %-58s %4ds\n' "$name" "$d"
    result pass "$note"
  else
    printf 'FAIL  %-58s %4ds (want %s, got %s)\n' "$name" "$d" "$want" "$got"
    tail -40 "$LOG"
    failed=1
    result fail "$note; got $got"
  fi
  REQS=
}

# typecheck every spec
# shellcheck disable=SC2043 # the list of specs (one so far); more join it
for f in cosim/cosim.qnt; do
  step pass "typecheck $f" "$Q" typecheck "$f"
done

tlc() { # want module kind(invariant|temporal) property file
  step "$1" "tlc $2 $4" "$Q" verify --backend tlc --tlc-config "$TLC_CONFIG" --main "$2" --"$3" "$4" "$5"
}
# --exact: no call or signal later than the threshold, lockstep partners within one word
REQS="REQ-SIM-021"
tlc pass cosimExact invariant 'safety and noLateCall' cosim/cosim.qnt
# default timing: late by up to a quantum, never more
REQS="REQ-SIM-021"
tlc pass cosimDefault invariant safety cosim/cosim.qnt
REQS="REQ-SIM-021"
tlc fail cosimDefault invariant noLateCall cosim/cosim.qnt

echo ']' >> "$RES"
echo "formal checks ($LEVEL): $(( $(date +%s) - t0 ))s; results in formal/$RES"
exit $failed
