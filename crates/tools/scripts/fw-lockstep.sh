#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Exactness gate on real firmware: renders a scene through the DSP engine image on two
# simulated ADSP-21469 (open-helixlt-firmware's dsp-render, built against this checkout of the
# simulator) with the reference interpreter (SHARC_SLOW=1) and with the fast tiers
# (SHARC_JIT=1: blocks, loop JIT, poll fast-forward), and requires byte-identical run logs of
# every core (sharc::exec::RunLog), WAV and DSP messages.
#
#   fw-lockstep.sh OUTDIR ENGINE_LDR [SCENE [TIME]]      (default: guitar_crunch 1s)
#
# The firmware checkout must sit next to this one (../open-helixlt-firmware: dsp-render finds
# the simulator by relative path). dsp-render builds in FW_TARGET_DIR (default: the firmware's
# own target directory, never the simulator's). Run it under a memory cap;
# it takes a few minutes. Exit 0 if everything agrees, 1 otherwise.
set -eu
out=${1:?outdir}; ldr=${2:?engine.ldr}; scene=${3:-guitar_crunch}; time=${4:-1s}
here=$(cd "$(dirname "$0")/../../.." && pwd)
fw=$(cd "$here/../open-helixlt-firmware/dsp" && pwd)
mkdir -p "$out/inputs"
out=$(cd "$out" && pwd)
tdir=${FW_TARGET_DIR:-$fw/target}
(cd "$fw" && CARGO_TARGET_DIR="$tdir" cargo build --quiet --release -p dsp-render)
bin=$tdir/release/dsp-render
[ -e "$out/inputs/guitar_di.wav" ] || python3 -I "$fw/tools/gen_inputs.py" "$out/inputs" >/dev/null
rm -f "$out"/ref.* "$out"/fast.*
cd "$out/inputs"
for v in ref fast; do
    if [ $v = ref ]; then e=SHARC_SLOW=1; else e=SHARC_JIT=1; fi
    env -u SHARC_NO_SKIP $e SHARC_RUNLOG="$out/$v" "$bin" --ldr "$ldr" \
        --script "$fw/renders/$scene.txt" --in "dsp1:13:7=$out/inputs/guitar_di.wav" \
        --out "dsp2:18=$out/$v.wav:6,7" --log "$out/$v.messages.txt" -v --time "$time" \
        > "$out/$v.out" 2>&1 || { echo "fw-lockstep: $v run failed"; tail -3 "$out/$v.out"; exit 1; }
done
status=0
for r in "$out"/ref.[0-9]*; do
    n=${r##*.}
    if cmp -s "$r" "$out/fast.$n"; then echo "core $n: run logs identical"; else
        echo "core $n: run logs differ"; status=1
        if command -v sharc-runlog-diff >/dev/null; then sharc-runlog-diff "$r" "$out/fast.$n" | tail -3; fi
    fi
done
cmp -s "$out/ref.wav" "$out/fast.wav" || { echo "WAV differs"; status=1; }
cmp -s "$out/ref.messages.txt" "$out/fast.messages.txt" || { echo "messages differ"; status=1; }
[ $status = 0 ] && echo "fw-lockstep: $scene $time exact"
exit $status
