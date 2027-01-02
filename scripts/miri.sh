#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Miri (undefined-behaviour checker) on unsafe code Miri can run: the Arm interpreter with its
# direct-memory fast paths (host_read/host_write over DirectRegion/FastRegion) and the SHARC
# interpreter. The Cranelift tiers (feature jit) generate native code, which Miri cannot run.
# Miri is ~100x slower than native: only tests that exercise the unsafe paths quickly run here;
# numeric sweeps (of the numbers, of the MPU windows) and the debugger server (no unsafe) are skipped.
# Usage: scripts/miri.sh   (toolchain: $MIRI_TOOLCHAIN, default nightly)
set -eu
cd "$(dirname "$0")/.."
TC=${MIRI_TOOLCHAIN:-nightly}
export MIRIFLAGS="${MIRIFLAGS:-} -Zmiri-strict-provenance"
nice cargo "+$TC" miri test -p armv7m --lib -- --skip host_cross_check --skip an_mpu_window_has --skip gdb::
nice cargo "+$TC" miri test -p armv7m --test poll -- polling_detected_on_a_plain_bus ram_loop_is_not_polling
nice cargo "+$TC" miri test -p sharc --no-default-features --lib -- --skip fast_path_agrees_with_exact_path
