# helixlt-sim

Command line of the Helix LT simulator.

    helixlt-sim info PACKAGE.hxf
    helixlt-sim mkemmc PACKAGE.hxf -o emmc.img [--sectors 0x760000]
    helixlt-sim run [--package X.hxf | --emmc emmc.img] [--host host.elf|host.img] [--m0 m0.elf]
                    [--panel panel.bin] [--dsp both.ldr | --dsp1 a.ldr --dsp2 b.ldr]
                    [--time 2s | --forever] [--inputs script.txt]
                    [--audio-in guitar=in.wav[:ch]] [--audio-out main=out.wav]
                    [--uart console=stdout|file:PATH|none] [--lcd-png shot.png]
                    [--gdb m4=3333,...] [--usbip 127.0.0.1:3240] [--exit-on-bkpt]
                    [--quantum-us 1] [--i2s0-dsp 1] [--trace-signals FILE] [-v]
                    [--web [127.0.0.1:8080]] [--web-out dspN:PIN:L,R] [--web-in ...]
                    [--emmc-cut-after-writes N[@T]] [--emmc-write-log FILE] [--emmc-out FILE]
                    [--emmc-read-error LBA[+COUNT]:heal|stuck[:timeout|timeout-tran|crc]]...
                    [--emmc-delta D] [--emmc-out-delta FILE] [--verdict RULES]
    helixlt-sim emmc-cut --base IMG --log LOG --at N [--tear old|new|erased|garbage|
                    partial[@K]|partial-old@K] [--seed S] [--partial-bytes K] [--erased-byte 0x00|0xFF]
                    --out OUT | --out-delta OUT
    helixlt-sim emmc-cut --base IMG --log LOG --plan FILE [--delta] [--jobs J]
    helixlt-sim emmc-cut --list LOG
    helixlt-sim emmc-materialise --base IMG --delta D --out OUT

Script format: see `board::script`. `--web` (feature `web`, default): a page with the LCD, LEDs,
the drawn panel, audio, MIDI and an instrument (docs/user-guide.md §10; `scripts/web-ui.sh`
builds and starts our own firmware with it). Features `live-audio` and `window` are placeholders.
Status: inputs are checked and the board runs; chips without a model yet are absent.

Power-cut images (`emmc_cut.rs`, docs/user-guide.md §8a): `--emmc-write-log` records every block
write that reaches the card and every erase; `emmc-cut` rebuilds offline the user area a power
cut during any logged write leaves, with five tear modes, instead of one full replay per cut
point. Tested: rebuilding at the last write equals `--emmc-out`; `--at K+1 --tear old` equals a
run with `--emmc-cut-after-writes K` byte for byte for every K of a synthetic workload driven
through the host's eMMC glue (single and multi-block writes, a rewrite, a trim, a bus test);
the log does not change responses, trace or image. Not modelled: docs/open-questions.md,
helixlt-sim. For sweeps (`emmc_delta.rs`, user guide §8a): `emmc-cut --plan` builds many cuts in
one pass over the log, each output and provenance line identical to the single command, and
images can be kept as deltas against the base (`--emmc-delta`, `--emmc-out-delta`,
`--out-delta`, `emmc-materialise`) while every hash line still names the full image. Tested: the
batch equals the single command for every write and tear mode; a run from base plus delta
equals the run from the full image (responses, trace, write log byte for byte, output hash).

Verdict (`verdict.rs`, docs/user-guide.md §8b): `--verdict RULES` classifies a boot from generic
observations (host addresses executed: first time, more than N times, over a span; lockup,
HardFault, time in a fault handler; USB attach and configuration, also as deadlines; a
simulated-time budget; an address or a USB event also only `since` or `before` a milestone in the
present start of the chip, and a recovery judged by that start alone, `this-start`), maps them to milestones and decisions, stops the run once the decision
is final and ends it with one line `verdict: recovered|bricked|undecided reason="..." at=S
milestones=...` and exit status 0/10/11. Addresses are watched through a counting bit of the
Armv7-M core's hook map (`Cpu::add_pc_count`): executions are noted with their cycle and the
core never stops for them, so a watched run equals a plain one (tested: instruction counts
with adjacent counted instructions; armv7m `counted_pcs_do_not_stop_or_double_count`). Each run
also prints `run-config: dsp=on|off inputs=-|SHA script=- window=on|off usbip=on|off
switches=-|FS6,FS12,... verdict=-|SHA` at its start (switches = footswitches and panel switches
held after the script's time-0 steps), for evidence gates to check how a run was made.
Not covered: faults are sampled per main-loop step (at most 1 ms), poll-loop fast-forward skips
iterations of a detected polling loop (a `count>` there counts executed iterations only); USB
rules need `--usbip` or scripted `usb` lines.
