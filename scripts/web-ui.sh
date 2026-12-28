#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# One command for the web front end with our own firmware (docs/user-guide.md §10), then
# prints the URL.
#
#   scripts/web-ui.sh                UX mode (default): our host app (ohfw-app) and DSP engine
#                                    built for the PC, real time with sound; NOT cycle-exact
#                                    (open-helixlt-firmware host/tools/ohfw-ux)
#   scripts/web-ui.sh --sim          exact simulator, UI-fast: host + panel firmware images,
#                                    DSPs left out (no audio), a few percent of real time
#   scripts/web-ui.sh --full         exact simulator, both DSPs boot our engine: audio, ~1 %
#   options: --port N (default 8080)  --engine FILE.ldr (use this engine, build none)
#            --no-build (start from what was built last)  -- ARGS (more helixlt-sim run args)
#
# Environment: OHFW_DIR the firmware checkout (default: ../open-helixlt-firmware next to this
# repository); WEB_UI_DIR where everything is built (default: target/web-ui);
# SHARC_TOOLCHAIN_BIN an open-sharc-toolchain release build at the firmware's
# dsp/TOOLCHAIN_PIN (default: built here from ../open-sharc-toolchain at that commit, in a
# separate worktree); OHFW_VENDOR_HXF your own update package (the firmware tools take the
# panel MCU firmware from it at build time, see the firmware's docs/host-testing.md);
# WEB_UI_MEM memory cap of the run (default 4G); WEB_UI_NICE its nice level (default 10).
set -euo pipefail
SIM_ROOT=$(cd "$(dirname "$0")/.." && pwd)
FW=$(cd "${OHFW_DIR:-$SIM_ROOT/../open-helixlt-firmware}" && pwd)
WORK=${WEB_UI_DIR:-$SIM_ROOT/target/web-ui}
PORT=8080
FULL=0
SIMMODE=0
BUILD=1
ENGINE=
EXTRA=()
while [ $# -gt 0 ]; do
    case "$1" in
        --full) FULL=1; SIMMODE=1 ;;
        --sim) SIMMODE=1 ;;
        --port) PORT=$2; shift ;;
        --engine) ENGINE=$(realpath "$2"); FULL=1; SIMMODE=1; shift ;;
        --no-build) BUILD=0 ;;
        --) shift; EXTRA=("$@"); break ;;
        -h|--help) sed -n '2,24p' "$0"; exit 0 ;;
        *) echo "web-ui.sh: unknown option $1 (--help)" >&2; exit 2 ;;
    esac
    shift
done
mkdir -p "$WORK"
export CARGO_BUILD_JOBS=${CARGO_BUILD_JOBS:-2}
LOW=(nice -n 19 ionice -c3)
SIM=$WORK/sim/release/helixlt-sim
OUT=$WORK/ohfw-$([ $FULL = 1 ] && echo full || echo fast)
say() { printf '\n== %s\n' "$*" >&2; }

if [ $SIMMODE = 0 ]; then
    UX=$WORK/ux/release/ohfw-ux
    if [ $BUILD = 1 ]; then
        say "UX mode: host app and DSP engine for the PC (open-helixlt-firmware host/tools/ohfw-ux)"
        (cd "$FW/host/tools/ohfw-ux" && CARGO_TARGET_DIR=$WORK/ux "${LOW[@]}" cargo build -q --release)
    fi
    [ -x "$UX" ] || { echo "web-ui.sh: $UX missing (run without --no-build)" >&2; exit 1; }
    mkdir -p "$WORK/ux-state"
    say "starting UX mode: open http://127.0.0.1:$PORT/ (Ctrl-C stops; presets kept in $WORK/ux-state)"
    exec nice -n "${WEB_UI_NICE:-10}" "$UX" --web "127.0.0.1:$PORT" --state "$WORK/ux-state" "${EXTRA[@]}"
fi

if [ $BUILD = 1 ]; then
    say "simulator (release, Arm JIT tier)"
    (cd "$SIM_ROOT" && CARGO_TARGET_DIR=$WORK/sim "${LOW[@]}" scripts/release.sh -q -p helixlt-sim --features jit >&2)
    if [ $FULL = 1 ] && [ -z "$ENGINE" ]; then
        PIN=$(tr -d '[:space:]' < "$FW/dsp/TOOLCHAIN_PIN")
        BIN=${SHARC_TOOLCHAIN_BIN:-}
        if [ -z "$BIN" ]; then
            say "SHARC toolchain at the firmware's pin ${PIN:0:7}"
            TC=$WORK/toolchain-$PIN
            if [ ! -e "$TC/Cargo.toml" ]; then
                git -C "$SIM_ROOT/../open-sharc-toolchain" worktree add --detach "$TC" "$PIN" >&2
            fi
            (cd "$TC" && CARGO_TARGET_DIR=$WORK/toolchain-target "${LOW[@]}" cargo build -q --release -p sharc-cc -p sharc-binutils)
            BIN=$WORK/toolchain-target/release
        fi
        say "DSP engine (open-helixlt-firmware dsp/)"
        OUT_DIR=$WORK/engine SHARC_TOOLCHAIN_BIN=$BIN "${LOW[@]}" sh "$FW/dsp/build.sh" >&2
        ENGINE=$WORK/engine/engine.ldr
    fi
    say "host firmware (M4 + M0), simulator package and eMMC fixture"
    DSPARG=()
    [ $FULL = 1 ] && DSPARG=(--dsp "$ENGINE")
    (cd "$FW/host" && HELIXLT_SIM=$SIM OHFW_OUT=$OUT CARGO_TARGET_DIR=$WORK/fw-tools \
        "${LOW[@]}" cargo run -q -p ohfw-xtask -- fixture "${DSPARG[@]}")
fi
for f in "$SIM" "$OUT/emmc-fixture.img" "$OUT/panel.img"; do
    [ -e "$f" ] || { echo "web-ui.sh: $f missing (run without --no-build)" >&2; exit 1; }
done

ARGS=(run --emmc "$OUT/emmc-fixture.img" --panel "$OUT/panel.img" --web "127.0.0.1:$PORT"
      --uart "console=file:$WORK/console.log")
if [ $FULL = 1 ]; then
    # the SHARC JIT tier: byte-identical to the interpreter (the firmware lockstep gate)
    export SHARC_JIT=1
else
    ARGS+=(--no-dsp)
fi
ARGS+=("${EXTRA[@]}")
CAP=()
if command -v systemd-run >/dev/null && systemd-run --user --scope -q true 2>/dev/null; then
    CAP=(systemd-run --user --scope -q -p "MemoryMax=${WEB_UI_MEM:-4G}" -p MemorySwapMax=0)
fi
say "starting: open http://127.0.0.1:$PORT/ (Ctrl-C stops; console log in $WORK/console.log)"
exec "${CAP[@]}" nice -n "${WEB_UI_NICE:-10}" "$SIM" "${ARGS[@]}"
