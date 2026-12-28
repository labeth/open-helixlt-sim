#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Build the programs as they are passed on: a plain `cargo build --release` leaves the directories
# of this computer in them (source paths in panic messages and debug information), and a home
# directory names its owner. Here names stand in their place, and a program that still holds one of
# the directories is removed and ends the script with an error.
#
#   scripts/release.sh                                    every program of the workspace
#   scripts/release.sh -p helixlt-sim --features jit      what `cargo build` is asked for
#
# Environment: CARGO_TARGET_DIR (default: target/passed-on). RUSTFLAGS must not be set: it would
# replace the setting used here.
set -euo pipefail
cd "$(dirname "$0")/.."
[ -z "${RUSTFLAGS:-}" ] || { echo "release.sh: RUSTFLAGS is set" >&2; exit 2; }
[ $# -gt 0 ] || set -- --workspace --bins
export CARGO_TARGET_DIR=${CARGO_TARGET_DIR:-$PWD/target/passed-on}
beside=$(cd .. && pwd -P)
# the compiler takes the last that fits
places=("$HOME=home" "${CARGO_HOME:-$HOME/.cargo}=cargo" "$beside=.")
flags=$(printf '"--remap-path-prefix=%s",' "${places[@]}")
cargo build --release --config "target.'cfg(all())'.rustflags=[${flags%,}]" "$@"
seen=0
while IFS= read -r -d '' program; do
    seen=$((seen + 1))
    for place in "${places[@]%=*}"; do
        if grep -qaF -e "$place" "$program"; then
            echo "release.sh: $program names a directory of this computer: $place" >&2
            rm "$program"
            exit 1
        fi
    done
    echo "$program"
done < <(find "$CARGO_TARGET_DIR/release" -maxdepth 1 -type f -perm -u+x -print0)
[ "$seen" -gt 0 ] || { echo "release.sh: no program found" >&2; exit 1; }
