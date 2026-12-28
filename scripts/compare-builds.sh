#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Run two simulator builds on the same command line and check that they give the same result:
# every output file byte for byte and the run's log line for line, apart from what names the
# build or measures wall time. Used to show that a speed change leaves `--exact` results
# unchanged (docs/performance.md).
#
#   scripts/compare-builds.sh BIN_A BIN_B OUTDIR -- run --exact ... --emmc-out @OUT@/out.img
#
# `@OUT@` in the arguments becomes OUTDIR/a or OUTDIR/b, so that each build writes its own
# files (eMMC image, write log, USB/eMMC/signal traces). A USB/IP session is repeatable only
# from a log: record it once with `--usbip-log`, then pass `--usbip-replay LOG` here. The two
# runs go in parallel at nice 19 (JOBS=1 runs them one after the other). Files that name the
# build (the eMMC write log holds the simulator commit) are compared with each build's commit
# replaced by @COMMIT@ (files under 1 GiB). An audio file (*.wav) without sound on either side
# fails too, as it compares nothing; the frames and levels are printed. Exit status 0 when
# everything matches, 1 on a difference (listed) or a file without sound, 2 on a usage error.
set -u
[ $# -ge 5 ] && [ "$4" = "--" ] || {
	echo "usage: $0 BIN_A BIN_B OUTDIR -- ARGS... (@OUT@ = the build's output folder)" >&2
	exit 2
}
a=$1 b=$2 out=$3
shift 4
mkdir -p "$out/a" "$out/b" || exit 2

run_one() { # BIN DIR ARGS...
	bin=$1 dir=$2
	shift 2
	n=$#
	i=0
	while [ $i -lt $n ]; do
		x=$1
		shift
		case $x in *@OUT@*) x=$(printf '%s' "$x" | sed "s|@OUT@|$dir|g") ;; esac
		set -- "$@" "$x"
		i=$((i + 1))
	done
	t0=$(date +%s.%N)
	nice -n 19 "$bin" "$@" >"$dir/log" 2>&1
	echo "exit $?" >"$dir/status"
	awk -v a="$t0" -v b="$(date +%s.%N)" 'BEGIN { printf "%.1f\n", b - a }' >"$dir/wall_s"
}

if [ "${JOBS:-2}" = 1 ]; then
	run_one "$a" "$out/a" "$@"
	run_one "$b" "$out/b" "$@"
else
	run_one "$a" "$out/a" "$@" &
	run_one "$b" "$out/b" "$@" &
	wait
fi

# The build's commit as its log names it (empty if none).
commit() { # DIR
	sed -n 's/^simulator commit: *\([0-9a-f]*\).*/\1/p' "$1/log" | head -1
}
ca=$(commit "$out/a")
cb=$(commit "$out/b")
# `FILE` with the build's commit as @COMMIT@.
mask() { # FILE COMMIT
	if [ -n "$2" ]; then LC_ALL=C sed "s/$2/@COMMIT@/g" "$1"; else cat "$1"; fi
}
# Log lines that measure wall time or hash a file that names the build (the file itself is
# compared masked); output folders as @OUT@, commits as @COMMIT@.
norm() { # DIR COMMIT
	mask "$1/log" "$2" | LC_ALL=C sed -e "s|$1|@OUT@|g" -e 's/^\(emmc-write-log: .*\) sha256=[0-9a-f]*/\1/' |
		grep -av -e '^simulator commit:' -e ' s wall' -e 's wall:' -e '^  [a-z0-9]* *[0-9.]* s wall'
}
# Same file content, apart from the build's commit.
same_masked() { # FILE_A FILE_B
	[ -n "$ca$cb" ] && [ "$(stat -c %s "$1")" -lt 1073741824 ] || return 1
	mask "$2" "$cb" >"$out/masked.tmp" || return 1
	mask "$1" "$ca" | cmp -s - "$out/masked.tmp"
	r=$?
	rm -f "$out/masked.tmp"
	return $r
}
rc=0
norm "$out/a" "$ca" >"$out/a.log.norm"
norm "$out/b" "$cb" >"$out/b.log.norm"
if ! cmp -s "$out/a.log.norm" "$out/b.log.norm"; then
	echo "DIFF log:"
	diff "$out/a.log.norm" "$out/b.log.norm" | head -20
	rc=1
fi
for f in "$out"/a/*; do
	n=$(basename "$f")
	case $n in log | wall_s) continue ;; esac
	if ! cmp -s "$f" "$out/b/$n"; then
		if same_masked "$f" "$out/b/$n"; then
			echo "same apart from the build commit: $n"
		else
			echo "DIFF $n"
			rc=1
		fi
	fi
done
for f in "$out"/b/*; do
	[ -e "$out/a/$(basename "$f")" ] || {
		echo "DIFF $(basename "$f") only in b"
		rc=1
	}
done
for f in "$out"/a/*.wav "$out"/b/*.wav; do
	[ ! -e "$f" ] || python3 "$(dirname "$0")/wav-level.py" "$f" || rc=1
done
echo "wall: a $(cat "$out/a/wall_s") s, b $(cat "$out/b/wall_s") s"
files=
for f in "$out"/a/*; do
	case ${f##*/} in log | wall_s) ;; *) files="$files${f##*/} " ;; esac
done
if [ $rc = 0 ]; then
	echo "IDENTICAL: log and $files"
fi
exit $rc
