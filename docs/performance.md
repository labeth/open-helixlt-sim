# Performance

Measurements of the release build on a shared 8-core machine under load (load average 10-15 unless
noted), so wall times vary by ±30 %. Hot spots come from stack sampling (gdb attached to the running
process).

**Runs of the maker's firmware.** Some choices below were made with whole-board runs of the maker's
firmware package in the simulator. That package is not part of this repository, so others cannot repeat
those runs from it. Their figures stand here only where a choice rests on them, and each place says so.
The ADC burst case below was found in such a run.

## Hot spots found and fixed

| where | cause | fix |
|---|---|---|
| lpc43xx `Gima::evaluate` -> `Scu::pins_with_function` | string search over the pin table at every chip step | evaluated on input change only, cached lookups (lpc43xx) |
| lpc43xx ADC burst mode at the fastest ADC clock | one event per conversion, ~18 M/s | stop scheduling once the result flags saturate (lpc43xx) |
| lpc43xx RIT `next_event` | recomputed per call | cached match time (lpc43xx) |
| board host glue | core clock recomputed through the clock tree per slice | cached per clock-tree generation (board) |
| board panel glue | MCU advanced every quantum while idle | only when an MCU event is due (board) |
| sharc hot path | allocation per instruction, decode | decode cache, no allocation (~3x, sharc) |

## SSP burst mode (`--ssp-burst`, off by default)

The board hands each predicted burst to the DSP as one `Request::SpiBlock` (adsp2146x
`spi_slave_xfer_block`: every frame processed at its own time, as a per-frame exchange would).
In two comparisons from one snapshot of a whole-board run it saved 18 % and 24 % of the wall time with
the same host memory and M4 state; by all our records it was the maker's firmware (others cannot repeat that). The mode was the default for a
while and is opt-in again since a run with a DSP program failed (that case is not yet in the
equality test).

## Arm cores: direct regions and JIT

`direct_region` for the host RAMs (also through the 0x0 shadow) and the panel flash/SRAM; DMA writes
into RAM invalidate the cores' code caches. The cores are a small share now: sampling showed most host
time in the peripheral catch-up of lpc43xx on every peripheral read. Per-chip wall statistics are sampled
(1 quantum in 32) instead of two clock reads per chip run call.

## Exact mode speed

With `--exact` most of the wall time was fixed cost per 100 ns step (interrupt and IRQ-line refresh,
peripheral catch-up, `next_event` scans, the board's own loop over 12 chips), not the cores' own work.

What changed:
- Core time on an absolute clock grid per core (`core::CoreGrid`): host and panel no longer
  add up rounded per-call steps (each call lost up to 1 ps, so the time depended on how many
  calls the board made), and the panel no longer cuts a core's last instruction at the step end.
- A host peripheral read or write that schedules a chip event before the end of the core's
  slice (starting an SD/MMC command, popping a FIFO) now ends the slice. Before, the event was
  handled at the end of the slice: up to one step late, 1 µs in the default mode.
- Lateness is measured from the time the board ran the receiver to, not from the core's time
  past it by part of an instruction.
- Opt-in speculative spans (`--exact --speculate`, user guide §3): longer steps from a snapshot,
  run again at 100 ns where anything was late. Snapshots reuse the previous one's buffers (no
  fresh 64 MB host SDRAM allocation each time: 300 ms per snapshot before, about 30 ms after).

Since then the two modes are byte-identical. Every source of step-length dependence found on
the way was a fidelity bug in all modes, fixed with a call-pattern test:
- GPDMA: an idle engine started at the last idle service call, not at the request (lpc43xx).
- An access that cleared a host interrupt did not end the core's slice: the core re-entered the
  handler until the slice ended.
- armv7m: a SysTick due during exception stacking was seen only at the next step.
- Host core time from start + `used` instead of the core's cycle count; a chip event due at
  a core's time applied only after one more instruction.
- The two host cores alternated relative to each other, so where they switched depended on
  where the board ended its steps; now on a fixed grid, and board steps end on the quantum's
  absolute grid.

`--speculate` stays opt-in because it gains little now. In runs of the maker's firmware in the simulator
(others cannot repeat them) with identical outputs and no late call it was about 1.25x faster on the full
board and slower in update mode, where the host and panel talk often enough that many spans are run again.

The same runs also showed that saving a snapshot changes nothing, and that a run loaded from a
snapshot is byte-identical to the straight run past that point.

## Exact mode: fixed per-quantum costs (2026-12-21)

An exact run takes 100 ns quanta, about 10 M per simulated second, and in update mode none
are skipped when the host never sleeps. Sampling showed the wall time almost entirely in fixed work per
quantum, not in the cores: peripheral catch-up, interrupt refresh and `next_event` of the host; stepping
every peripheral of the panel and a scan of all its 192 pins per quantum for UART output that was not
there; the board loop and the passive chips. The eMMC transfer itself is negligible. With
the DSPs running, the sharc core's interrupt recognition (a walk of the 42 IVT entries before
each instruction while an interrupt is latched but masked) and two copies of the whole core
state per poll-loop mark were the largest DSP-side items.

What changed (none of it changes a result):
- board: chips that only follow time (converters, mux, observer, ident, DAI tap, absent DSPs;
  `Chip::time_only`) skip the inbox and next-event work of the catch-up.
- host: after a core slice that did not access the chip, the chip's time just moves
  (`Lpc4350::run_idle_until`, given the next event asked before the slice; it does what
  `run_until` would do in that state); one interrupt refresh per sync.
- panel: the next event is asked once per step; the MCU is not advanced after a slice that
  touched nothing with nothing due.
- lpc40xx/lpc43xx: UART output collection returns at once when nothing was sent; counter
  match search linear instead of quadratic; u64 clock conversions (u128 only on overflow).
- sharc: interrupt recognition from bit masks on the 2146x IVT; poll marks share one copy of
  the core state; the scheduler skips the cancelled-set lookup while nothing is cancelled.

Equivalence: `scripts/compare-builds.sh` runs the old and new build side by side on the same
arguments and compares the log (apart from wall times and the build commit) and every output
file byte for byte: eMMC trace, eMMC write log, `--emmc-out` image, USB trace, signal trace,
verdict line. USB/IP sessions are recorded once (`--usbip-log`) and replayed
(`--usbip-replay`). Audio files are compared too, and a file without sound fails, as it compares
nothing (`scripts/wav-level.py` says how much each holds). Unit tests guard each shortcut
against the path it replaces (`time_only_shortcut_changes_nothing`,
`fast_paths_match_wide_arithmetic`, `recognize_masks_match_the_priority_walk`).

## Exact cross-chip timing (late-call guard)

The 100 ns step of `--exact` is kept fixed, because the mode cost only 1.7x the default one (an adaptive
step was only needed above about 5x) and showed no late call and no late signal (late = more than 100 ns).
That was measured with the maker's firmware in the simulator; others cannot repeat it.

Every synchronous call that finds its callee more than 100 ns past the call time is counted
(`Stats::late_calls`, per callee, caller and port kind) and reported as a warning at the end of
a run. Fixed so far: SSP frames now reach the DSP at their last clock edge (they arrived up to a
quantum late), the I2S0 bridge is timed signals one frame after the frame, DAI receive calls
are made at the core's time.

DSP <-> DSP link ports: while a link transmitter holds a word (adsp2146x `lp_tx_pending`) the
two DSPs run interleaved at most one link word time apart. The lockstep is on by default although a run
took 2.7x as long with it, because late link words fell from 406 (up to 711 ns) to 12 (up to 200 ns). That
was measured with the maker's firmware in the simulator; others cannot repeat it. Still reported: SPI
frames from the host to DSP 2 up to 260 ns late, because the host model advances SSP0 and SSP1 one after
the other rather than in time order (with link words from DSP 1 pulling DSP 2 ahead in between).

## Fast-forward (on by default)

- Idle: with both host cores asleep (WFI/WFE, nothing pending) the host reports the next chip
  event or SysTick wake-up, so the board jumps there; test: same ticks, memory and cycle count
  as plain stepping, >5x fewer quanta.
- Poll loops: a core spinning on one register read (armv7m detection) whose value cannot change
  before the next chip event (`read_is_pure` in lpc43xx/lpc40xx) skips whole iterations up to
  that event (host: capped at the other core's time). Test: the reaction to a pin edge comes at
  the same picosecond and cycle as with plain stepping.

## Next

1. Done: lpc43xx lazy per-block catch-up; DSP poll-loop fast-forward (adsp2146x
   `read_is_pure`). Open: SSP burst on by default (opt-in, see above); the fixed start/end
   cost of exact update runs (input image hash, output image copy and hash).
2. Exact mode: the remaining per-quantum work is the lpc43xx and lpc40xx `next_event` scans
   and the board's per-quantum scans of every chip (`halted`, inbox, next event).
3. Parallel DSPs (opt-in `--parallel N`, approved; not built yet). Findings that shape it:
   - islands of chips without synchronous calls between them do not pay: host, both DSPs, the
     DAI tap and the converters are joined by SPI, link-port and audio calls; only the panel
     (~3 % of wall time) is outside;
   - with SSP burst mode (default) the DSPs execute almost entirely inside the host's
     `SpiBlock` calls (each DSP runs to the end of its burst), one DSP after the other;
   - so the lever is running the two burst calls (SSP0 -> DSP 1, SSP1 -> DSP 2) concurrently.
     During them each DSP needs: link-port words to the other DSP buffered and delivered when
     both are done (the approved semantic difference: up to one burst of link latency instead
     of exact), and its own share of the DAI tap (audio sources per DSP pin, the I2S0 queue)
     so that two DSP threads never touch the same chip;
   - test: the same digest (host memory, DSP state, SPI/link traces) at 1, 2 and 5 threads;
     validation: the full-board checks and the host firmware's scenarios give the same pass/fail in exact
     and parallel mode.

## Web front end (`--web`), our firmware (2026-11-29)

`open-helixlt-firmware` main (host + panel images, our DSP engine), release build with
`--features jit`, 8-core machine under load (load average 6-8), `nice -n 19`:

| mode | speed | notes |
|---|---|---|
| UI-fast (`--no-dsp`), 1 s from the fixture, no page | 0.027-0.037x (27-36 s wall) | quantum 1/10/100 µs: 0.028/0.032/0.037x |
| UI-fast with `--web` and a page connected | 0.037x | the page costs nothing measurable |
| full (both DSPs, `SHARC_JIT=1`), graph live, `--web` | 0.009x | audio reaches the page (main out peak 0.28 from a plucked chord) |

The front end's own work (inputs, screen tiles, LEDs, audio) is outside the board run and is
not visible in these numbers; the real-time cap never engages at these speeds. The host is the
limit in UI-fast mode: a profile over 0.3 s simulated (`--host-profile`) shows ~150 M Arm
instructions per simulated second, the M0 ~120 M of them in a loop polling USB0 registers
(0x40006144, 0x400061AC, 0x400061BC) and the M4 main loop running without sleeping. Firmware
that waits for its interrupts (WFI/WFE) would let the cores skip that time. Even so the
simulated host stays far below real time, so real-time UX testing uses the firmware's UX mode
(native host app and engine behind the same page; `scripts/web-ui.sh` default).
