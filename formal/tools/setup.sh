#!/bin/sh
# Install the pinned formal tools into formal/.quint (QUINT_HOME): Quint from package-lock.json,
# Apalache (Java 17+) and the Quint Rust evaluator from their GitHub releases, each checked
# against its SHA-256 before use. Idempotent; CI caches formal/.quint and formal/node_modules.
set -eu
F=$(cd "$(dirname "$0")/.." && pwd)
. "$F/tools/versions.env"
export QUINT_HOME="${QUINT_HOME:-$F/.quint}"
cd "$F"
[ -x node_modules/.bin/quint ] || npm ci --no-fund --no-audit
fetch() { # url sha256 destdir
  tmp=$(mktemp -d)
  curl -sSfL --retry 3 -o "$tmp/a.tgz" "$1"
  echo "$2  $tmp/a.tgz" | sha256sum -c --quiet -
  mkdir -p "$3"
  tar xzf "$tmp/a.tgz" -C "$3"
  rm -rf "$tmp"
}
A="$QUINT_HOME/apalache-dist-$APALACHE_VERSION"
[ -f "$A/apalache/lib/apalache.jar" ] ||
  fetch "https://github.com/apalache-mc/apalache/releases/download/v$APALACHE_VERSION/apalache.tgz" \
        "$APALACHE_SHA256" "$A"
E="$QUINT_HOME/rust-evaluator-$QUINT_EVALUATOR_VERSION"
[ -x "$E/quint_evaluator" ] ||
  fetch "https://github.com/quint-co/quint/releases/download/evaluator%2F$QUINT_EVALUATOR_VERSION/quint_evaluator-x86_64-unknown-linux-gnu.tar.gz" \
        "$QUINT_EVALUATOR_SHA256" "$E"
java -version 2>&1 | head -1
echo "quint $(node_modules/.bin/quint --version), apalache $APALACHE_VERSION, evaluator $QUINT_EVALUATOR_VERSION in $QUINT_HOME"
