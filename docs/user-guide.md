# User guide

How to build and run your own firmware in the simulator, debug it, and feed it audio.

> **A pass here is no proof that something is safe on a unit.** The simulator was never checked
> against a real unit, no firmware of this project has run on one, and what the model leaves out or gets
> wrong shows only on the hardware.
>
> Status: early. Sections or items marked **planned** describe the intended workflow (see
> `docs/architecture.md` and the engineering model in `model/`); they are filled in as features
> land. No file of the maker is in this repository. Most of it needs none; the web page's simulator modes
> (§10) take the panel firmware from your own update package.

## 1. What the simulator is for

The simulator models two units — the **Helix LT** (from the chips' public manuals and the
`open-helixlt` board specifications) and the **HX Stomp** (single ADSP-21469 DSP, 32 MiB SDRAM,
15-partition eMMC, 320×240 LCD; see `docs/stomp-sim.md`). Both share the NXP LPC4350 host
controller (Cortex-M4F + Cortex-M0) and ADI ADSP-21469 SHARC DSP; the Helix LT adds a second
ADSP-21469 and a separate panel controller. It runs whatever firmware you give it, deterministically:
the same firmware, inputs and configuration give bit-identical results. The aim is a model close
enough to find faults before a unit does; it cannot show that there are none. No Helix LT and no
HX Stomp was ever compared with this simulator.

What it guarantees and what it does not:

- Cores: instruction-exact (Armv7-M/Armv6-M, SHARC Programming Reference).
- Peripherals: register-exact per the user manuals.
- Timing: cycle-approximate. Each crate's `README.md` lists the effects it does not model (wait
  states, bus contention, pipeline stalls) and how far off they can be. Cross-chip signals arrive
  at most one quantum (default 1 µs) late.
- Anything not modelled is reported (core, PC, address), never guessed. A clean run report
  (no unmodelled accesses) is part of validating your firmware.

## 2. Building the simulator

Requirements: Rust stable (`rustup`), a Linux PC. Optional: `usbip` tools for USB, `gdb-multiarch`.

```sh
git clone <this repository> open-helix-sim
cd open-helix-sim
cargo build --release
cargo test
```

To pass a program on, build it with `scripts/release.sh`: a plain build holds the directories of your
computer, with your account's name.

## 3. Running firmware

The command line is `helixlt-sim` (`cargo run --release -p helixlt-sim -- ...`):

```sh
helixlt-sim info PACKAGE.hxf                      # list the records of an update package
helixlt-sim mkemmc PACKAGE.hxf -o emmc.img        # factory eMMC image from a package (spec 09)
helixlt-sim run [--package X.hxf | --emmc emmc.img] [--host host.elf|host.img] [--m0 m0.elf] \
                [--panel panel.bin] [--dsp both.ldr | --dsp1 a.ldr --dsp2 b.ldr] \
                [--time 2s | --forever] [--inputs script.txt] [--quantum-us 1] [-v]
helixlt-sim stomp-dsp [--package STOMP.hxf | --ldr e2.ldr] [--elf prog.elf] \
                      [--dai-in PIN=in.wav] [--dai-out PIN=out.wav] [--time 40ms] [-v]
helixlt-sim stomp [--package STOMP.hxf] [--ram-plan DIR] [--host host.elf] \
                  [--panel TIME:ACTION] [--dai-sine PIN:SLOT=HZ:AMP] [--dai-out PIN=out.wav] \
                  [--lcd-png shot.png] [--time 7s] [-v]
```

For the HX Stomp subcommands (`stomp-dsp` for Stage a DSP-only and `stomp` for Stages b and c full
board), active stand-ins and every `UNKNOWN` / `UNVERIFIED` hardware detail are documented in
`docs/stomp-sim.md` and printed at startup. No HX Stomp unit was ever compared with this simulator.

| what you have | how |
|---|---|
| an update package you own | `--package X.hxf` (or `mkemmc` once, then `--emmc`) |
| an eMMC image | `--emmc emmc.img` (copy-on-write: the file is never modified) |
| your own host image | `--host host.elf` or a spec 02 host image (`--m0` is accepted, not used yet) |
| your own DSP code | `--dsp both.ldr` or `--dsp1 a.ldr --dsp2 b.ldr` (checked; the host firmware boots the DSPs over SPI, as on the unit) |
| your own panel firmware | `--panel` with a raw image, a spec 06 image or an ELF |
| your own resident loader | `--spifi` boots it through the boot-ROM path from SPIFI instead of the high-level loader model |

The board starts from reset and boots through the same path as the hardware: the host's
resident loader (modelled from spec 02 §4.2), the boot media, the SPI boot of the DSPs.
Status: the board runs; chips whose model is not finished are absent stand-ins, reported at
start (`-v`).

Tools for building DSP code: `sharc-dis` in `crates/tools` and the separate
open-sharc-toolchain (assembler, linker, boot-stream builder, C compiler).

### Timing modes

The chips run in time steps (`--quantum-us`, 1 µs). Words between chips (SPI frames, I2S0,
link ports, audio frames) are delivered at their own times; where a chip could otherwise run
ahead of a word sent to it, the board keeps the two together:

| mode | flag | what it does | use it for |
|---|---|---|---|
| default | (none) | the two DSPs stay within 4 link-port word times (~108 ns) of each other while a link word is pending | everyday development |
| exact | `--exact` | every strict-timing option on: 100 ns steps, the DSPs in lockstep (1 link word) whenever both run, DSP cores strict | the reference: final checks. A pass does not show that a write to a unit is safe |
| fast | `--no-link-lockstep` | no lockstep between the DSPs: link words may arrive up to a quantum late | quick runs that do not depend on DSP-to-DSP timing |

In every mode the DSPs' FIR, IIR and FFT accelerators wait for the DMA of other peripherals (as an upper
bound), and the cores wait for the memory words of the accelerators. `--no-accelerator-waits` turns both
off, to see what they cost a program (open question 50).

The run prints its mode at the start and a `timing:` line at the end: synchronous calls and
signal deliveries in total, how many arrived after their receiver's time and by how much at
most. Any late call also gives a warning naming the receiver, the sender and the port kind.
Late means more than 100 ns past the time the board had run the receiver to (a core that
ends its last instruction a few ns past that time is not counted again for it). An exact run
shows none. A default run may show a few wire edges (GPIO lines between chips) up to one 1 µs
step late.

`--exact --speculate` (opt-in, faster): the board runs spans speculatively with 10 µs steps
from a snapshot (1 ms, growing to 16 ms while nothing happens), and keeps a span only if
nothing in it was late (no late call, no late signal, none left waiting). Otherwise it returns to
the snapshot and runs that span again with 100 ns steps up to just past the first late delivery.
The "0 late" guarantee is the same as plain `--exact`; the end of the run prints
`speculation: N spans kept, M run again at 100 ns`. Nothing leaves the simulator from a
discarded span: USB/IP packets, script events, console and UART output, WAVs and the eMMC image
pass between the board and the outside only between spans, and diagnostics the chips print
during a span are held back until it is kept. `--speculate=Q,SPAN` (µs, default `10,1000`) sets
the step and span. It is off while a profiler (`--host-profile`, `--dsp-profile`) or a debugger
(`--gdb`) is attached, since those act outside the board state.

A speculative run is byte-identical to the plain `--exact` run of the same inputs: console,
UART and USB traces, WAVs, the eMMC image and the signal trace (which is written in time
order). This holds because every chip's result is independent of the step lengths it is run
in; `board_result_does_not_depend_on_the_call_pattern` and
`speculative_exact_equals_plain_exact` in the board tests guard it, and the regression
harness compares a `--speculate` run with the plain one for each firmware test. So
`--speculate` may be used for evidence runs; if a check ever finds a difference, plain
`--exact` is the reference.

Under `--exact` the DSP cores are also strict: code whose hardware behaviour is undefined (a
PGR loop-rule violation such as a branch in the last three instructions of a loop, an
undefined opcode, an access to unbacked internal memory) stops the run with an error and exit
code 3 instead of being run as the model guesses. The `timing:` line ends with the number of
distinct loop-rule violations seen (warnings included).

## 4. Inputs and outputs

- Controls: `--inputs script.txt`, one action per line at an absolute or `+relative` simulated
  time: `fs N press|release`, `toe`, `pedal CH POS`, `switch`, `encoder`, `touch`,
  `type TERM "text"`, `midi HEX..`, `screenshot FILE`, `stop` (format: rustdoc of `board::script`).
- Display: `--lcd-png shot.png` writes the LCD image (also from a script line); `--window` shows
  the LCD live in a window (optional `window` feature).
- Serial ports: `--uart NAME=stdout|file:PATH|none` with NAME `console` (USART2), `midi` (UART1)
  or `linkctl` (USART3).
- Test firmware can print and exit through Arm semihosting (`BKPT 0xAB`); the exit code becomes
  the CLI's exit code.

## 5. Audio in and out

- Input: `--audio-in JACK=in.wav[:CH]` feeds a WAV file into an input's converter at the sample
  rate the board's clocks produce. Jacks: `guitar` (= `guitar_lo` and `guitar_hi`), `aux`, `mic`,
  `return1`-`return4`, `spdif_in_l`, `spdif_in_r`.
- Output: `--audio-out JACK[,JACK]=out.wav` records outputs: `main` (= `main_l`, `main_r`),
  `xlr_l`, `xlr_r`, `send1`-`send4`, `phones_l`, `phones_r`, `spdif_out_l`, `spdif_out_r`.
- `--dai-out dspN:PIN=out.wav` records what a DSP transmits on a DAI pin. A DSP in reset transmits
  nothing, and the file does not show it. The report has a line `out.wav: frames from S s: N` for each piece
  without a pause: the simulated time of its first frame and its number of frames.
- `--i2s0-dsp 1` selects which DSP the host's I2S0 (USB audio) is wired to where the specs
  leave it open.
- Audio between chips is carried frame by frame (one I2S/TDM frame per signal), so sample
  timing follows the programmed clocks.
- Planned: live audio through JACK or PipeWire (feature `live-audio`, a placeholder today);
  buffer underruns and overruns are reported.

## 6. USB

`helixlt-sim run --usbip 127.0.0.1:3240` starts a USB/IP server; on the PC:

```sh
sudo modprobe vhci-hcd
usbip list -r localhost
sudo usbip attach -r localhost -b 1-1
```

The PC then sees the simulated device and uses its own drivers (tested with Linux vhci-hcd:
snd-usb-audio and MIDI bind). Requests from the PC are applied at simulated time and logged, so a
session can be replayed without sockets. USB traces are pcap files Wireshark opens directly. A
built-in test host enumerates the device without a PC (for CI).

A live session is not repeatable: each request is applied at the simulated time it arrives,
which depends on how fast the simulator runs. `--usbip-log FILE` (with `--usbip`) records every
input with its simulated time; `--usbip-replay FILE` (instead of `--usbip`) applies them at the
recorded times without a socket and drops the device's replies. A replay of the same build and
inputs gives the same results as the recorded run, so a recorded update session can be run
again to compare builds (`scripts/compare-builds.sh`).

`--usbip-end TIME` (with either) ends the run that much simulated time after the client closed
its session, as `--time` ends one, so a live run and its replay end at the same moment. A session is
a connection that has imported the device; a request for the device list is none. If a client
imports again before the time is over, the run goes on, and the time counts from the close of
that session. `--time` (1 s unless given) or `--forever` applies as well: the earlier end counts.
Without a session that is closed the run ends by `--time` alone. The log says when the session was
closed and when the run will end (`usbip-end: ...`), and `run-config:` names the option. It cannot be
used in a run that starts from a snapshot.

## 6a. Long runs: checkpoints and resume

Build with `--features snapshot`. `--checkpoint FILE,every=TIME` saves the whole board every TIME
of simulated time (e.g. `every=60s`), and also whenever `FILE.request` appears or the process
gets SIGUSR1; `FILE.request` is removed after the save. Each save is written as `FILE.tmp`,
flushed to disk and renamed over `FILE`; the previous checkpoint stays as `FILE.prev`, so a
crash at any moment leaves a complete file. Each save prints `saved checkpoint FILE at T s` on
stderr. Resume a crashed or stopped run with the same command line plus `--load-snapshot FILE`
(same firmware, options and simulator build; `--time` stays absolute).

A snapshot file loads only into a build with the same layout fingerprint (state type sizes and
chip order, `HelixBoard::snapshot_layout`). The fingerprint changed with the DDR2 read
timing state in the external port model: snapshots and checkpoints saved by earlier builds
must be made again with the new build, or loaded with the build that saved them. It changed
again with the eMMC write log (`emmc-cut`, state of the log and of the last erase in the host
and eMMC models).

With `--usbip` the checkpoint also holds the USB/IP session (host port, device address,
configuration, alternate settings, data toggles, endpoints, exported device), and is taken only
at a point where no USB transfer is in flight; a due checkpoint waits for one. A driving tool asks
for one at a quiet point of its own: let its URBs complete or unlink them, create `FILE.request`,
wait for the `saved checkpoint` line, then save its own position. A run resumed from such a
checkpoint holds simulated time until the client imports the device again (OP_REQ_IMPORT on a new
connection); the session then continues without a port reset or re-enumeration. Inputs from the
PC are applied at the simulated time they arrive, so a resumed session is not bit-identical to
an uninterrupted one unless the client paces itself on simulated time; the board and USB state at
the checkpoint are exact. A PC that keeps an URB posted all the time (Linux snd-usb-audio's MIDI
IN) never reaches a quiet point; checkpoints then wait. The scripted USB host (`usb` lines in
`--inputs`) is not saved.

## 7. Debugging

- GDB: `--gdb m4=3333,m0=3334,panel=3335,dsp1=3336,dsp2=3337` starts a stub per core and waits for
  the debugger to attach (like QEMU `-S`). Arm cores: `gdb-multiarch`, `target remote :3333`. The
  SHARC stubs speak the same remote protocol; the SHARC core also has a DAP server for VS Code.
  `--exit-on-bkpt` ends the run at a BKPT.
  `gdb-multiarch` for the Arm cores: `target remote :<port>`.
- When any core stops (breakpoint, watchpoint, step), the whole board stops, so debugging does
  not change the run. On a real unit the other chips would keep running.
- Traces: `--trace-signals FILE` writes every inter-chip signal with simulated time. `-v` prints
  chip states, diagnostics and simulation speed at the end of a run. Instruction and peripheral
  traces per core are available in the crates (planned as CLI options).
- Run report: every unmodelled or unverified behaviour your firmware used.

## 8. Checking firmware in the simulator (planned)

These steps find faults. They do not show that a program is safe on a unit.

1. Run your scenarios with `--exact` (the reference timing mode, see §3) and `--strict` (stop
   on any unmodelled access).
2. Check the run report: no unmodelled accesses, no timing warnings.
3. Run with `--driven-pins FILE`: a list of the pins that your firmware may drive, one per line as
   `chip | pin | signal | source`, for example `dsp1 | FLAG3 | ready line | measured, 2027-01-05`.
   `chip` is `host`, `dsp1`, `dsp2` or `panel`, `pin` the name in the chip's manual (`P3_1`, `DAI5`,
   `DPI2`, `FLAG3`, `P0.15`). `source` says how it is known that the pin is an output of that chip
   on this board: `manual` (with the evidence from the board), `maker's firmware`, `measured`, `not
   recorded` (a specification names it, nobody knows from where), `guess`, or `never` (a
   specification says that the board drives the pin), then a comma and the place. The run ends with
   exit status 12 if the firmware drives a pin at any time that is not listed, is listed as `guess`
   or `never`, or is driven by the board as well, or if a chip on the board drove none (the panel
   controller counts only with a program in its flash, and a chip for which the list allows no pin may
   drive none). A run that ends with an error of its own keeps that status. The report counts the pins
   compared per chip and names those `not recorded`: settle them before a program goes onto a unit.
   `--help` names the pins the check does not see. With `--pin-writes` besides, every write that
   drives or reconfigures a host pin that nobody knows enough about is an event of its own, also if
   it only changes a pull or an input: a pin that the list does not have or has as `guess`
   (`unknown`), a SPIFI pin (`spifi`) and GPIO0[11] (`gpio0-11`), the last two whatever the list
   says. So the inputs that the firmware sets up have to stand in the list, as `never`:

   ```text
   event: 0.001200000 s pin write: kind=spifi pin=P3_3 m4 pc=0x10000a1c addr=0x4008618c value=0x3 function=SPIFI_SCK level=-
   pin writes: unknown=0 spifi=1 gpio0-11=0
   ```

   The writer is `m4`, `m0` or `dma` (without a `pc`); `function` and `level` are what the pin has
   after the write (`-`: no GPIO output). Counted are writes to the pin's SFS register, to the analogue
   selects, to its GPIO direction and output; of a register for a whole port (DIR, PIN, MPIN), the
   pins whose bit changes. Not seen: a peripheral that starts to drive a pin that was muxed to it
   before. The loader's own writes are left out. The `pin writes:` line is there in every run with
   the option, and does not change the exit status.
4. Run twice and compare hashes (determinism).
5. Where a real-unit capture exists for a scenario, compare (`helixlt-sim compare`). Note which
   firmware the unit ran: a capture of a unit's own (vendor) firmware is evidence only for that
   version (label it with that version), never for another version's behaviour; captures
   of firmware you built yourself, and standard-protocol rules, are version-independent.

## 8a. Power cuts during eMMC writes: write log and offline cut images

`--emmc-cut-after-writes K[@T]` cuts the power once K more blocks have been written (after time
T, default 0): those K blocks land, the next block and all later ones are lost, and from the
cut on no command reaches the card (an erase or trim the firmware sends after the cut point
no longer changes the array; before this was fixed, commands later in the same board step
still reached the card). The run then ends; `--emmc-out` holds what survived.

Checking in the simulator that an update survives a power cut needs every cut point, and replaying
the update for each is slow. Instead, run the update once with a write log, then build the image of any cut offline:

```sh
helixlt-sim run --emmc base.img --emmc-write-log w.log --emmc-out after.img ...
helixlt-sim emmc-cut --list w.log            # which writes went where (map them to partitions)
helixlt-sim emmc-cut --base base.img --log w.log --at N --tear old --out cut.img
helixlt-sim run --emmc cut.img ...            # does the unit recover from this cut?
```

`--at N` (1-based block-write number): writes 1..N-1 land, write N according to `--tear`, later
writes are lost; erases logged between writes N-1 and N land. Tear modes: `old` (write N lost;
`--at K+1 --tear old` is byte-identical to `--emmc-cut-after-writes K` from power-on), `new`
(write N complete), `erased` (that sector reads the erased value, by default the card model's
EXT_CSD ERASED_MEM_CONT, 0x00; `--erased-byte 0xFF` overrides), `partial@K` (bytes 0..K new,
K..512 old; K from 1 to 511), `partial-old@K` (bytes 0..K old, K..512 new: the order in which a
card programs the bytes of a sector is unknown, so a split may leave either side new),
`partial` (`partial@K` with `--partial-bytes K`, default 256: a bare `partial` is `partial@256`),
`garbage` (bytes from a PRNG seeded with `--seed S`, reproducible). The real tearing granularity
of a card is unknown. A split at 256 never tears a header of a few bytes at the start of a
sector: to cut inside one, split inside its fields (`partial@4`, `partial@8`, ...). `OUT` is a reflink
copy of the base on btrfs/XFS (else a sparse copy) with only the changed sectors written.
The base must be the image the logged run was given (its SHA-256 is in the log header and is
checked); the output has the base file's length, so it equals `--emmc-out` when the base is the
full user area (as `mkemmc` writes it).

Provenance lines (stderr of `run`, stdout of `emmc-cut`), for chaining a cut image to the run
that recovers from it:

    emmc-image: IMG sha256=HEX                      (run --emmc, at the start)
    host-image: record 0 sha256=HEX                 (run, one line, at the start: the image in host copy 0;
                                                    `given` with --host; `host-image: not known` with
                                                    --spifi or without a valid copy. With the loader model
                                                    it comes at the first start, with the copy that it
                                                    started, or at the end, `host-image: none, the
                                                    loader started no image`)
    event: T s misuse: BLOCK: TEXT                  (run, when the host firmware does what the manual
    event: T s unimpl: BLOCK: TEXT                  forbids or the chip's model does not have; the same
                                                    text of a block once per start of the unit)
    misuse reports: N                               (run, once, at the end, on every way out: the number
                                                    of both kinds; 0 without any)
    emmc-out: FILE sha256=HEX                       (run --emmc-out, after writing it)
    emmc-write-log: FILE writes=N sha256=HEX        (run --emmc-write-log, at the end)
    emmc-cut base=HEX log=HEX at=N lba=0xHEX tear=MODE seed=S|- changed-sectors=C
        delta-sha256=HEX erases=E other-area=A out=HEX

`tear=` names a partial tear always with its split (`partial@256` for a bare `partial`, also
with `--partial-bytes`); a reader of older lines takes `tear=partial` as `partial@256`.

`delta-sha256` is the SHA-256 over (u64 LE LBA, 512 data bytes) of every sector of OUT that
differs from the base, in ascending LBA order; `erases` counts the user-area erases applied,
`other-area` the logged entries up to N that are not user-area sectors (boot partitions, RPMB,
bus test, erases of boot partitions), which an update should never produce.

Write log format (version 1, little-endian): an 88-byte header (magic `HXWLOG1\n`, u32 version
1, u32 block size 512, 32-byte SHA-256 of the `--emmc` base file or zeros, 40-byte simulator
commit in ASCII hex, NUL-padded), then 536-byte entries: u64 seq, u64 time in ps, u64 LBA,
512 data bytes. A block that reached the card has seq = the block-write count after it
(1, 2, 3, ..., one entry per block of a multi-block write) and, for the user area, LBA = the
sector index written (byte-addressed cards: byte address / 512). Bit 63 of the LBA marks other
entries, bits 56..62 their area: 1 boot 1, 2 boot 2, 3 RPMB, 4 bus test, 5 user-area write that
is not a whole aligned sector (byte-addressed cards only; `emmc-cut` refuses it), 6 erase. An
erase repeats the seq of the write before it; its data holds u64 start byte, u64 end byte
(exclusive, rounded to the erase unit), the fill byte, the partition's area and a flag for
write-protected units left unerased (`emmc-cut` refuses that). A log started from a
`--load-snapshot` does not begin at write 1; `emmc-cut` needs a log from power-on. Logging
does not change the run (tested: same responses, eMMC trace and image).

What a cut image does not model (page size, paired pages, FTL, reliable write):
`docs/open-questions.md`, helixlt-sim.

### Starts after a reset of the chip (`--chip-restarts`)

A reset of the host chip ends a run. With `--chip-restarts N` the resident loader starts the host image in the
eMMC again, N times at most, so a firmware can be tried that counts its failed starts. The first start takes the
image of `--host` if there is one; later ones take what the eMMC holds then, and `--host` only when the card is
blank where the host copies are (not when it cannot be read or a copy is damaged). What a reset resets follows UM10503 Tables 165 and 166; the manual is not clear about the rest
(`open-questions.md`), so it is chosen:

| Option | Values (default first) |
|---|---|
| `--reset-loses LIST` | nothing; `watchdog-flag`, `backup-registers`, `local-sram` |
| `--reset-rules` | `sdram=lost\|kept`, `sysreset=rom\|memmap`, `m0=held\|restarts`, `m0-sysreset=chip\|ignore`, `rgu=reset\|cause`, `wdtof-armed=ignore\|reset`, `wdtof-write1=ignore\|set`, `wdtof-write0=feed\|clear\|ignore` |

`--host-word ADDR=VALUE` writes a word to memory or a register before the first instruction (with `--loader`:
before the loader). The DSPs are not started again by the model; they stay as the reset of their pins leaves
them. A checkpoint keeps the options, and a resumed run must name the same ones.

### Loader, memory and clocks

These say how the unit around the firmware may behave. Without them nothing changes.

| Option | What it does |
|---|---|
| `--loader first=0\|1` | the host copy it tries first |
| `check=image\|crc\|header` | what makes a copy unacceptable: also the image's own checks, also the CRC, the storage header only |
| `fallback=on\|off` | the other copy if the first is not acceptable, or nothing |
| `unreadable=fallback\|stop` | a copy that the card cannot read: treated like any other that is not acceptable, or the loader gives up |
| `wdtof=keep\|clear\|set` | the watchdog's flag when the image starts |
| `clocks=spec\|reset\|rom\|NMHz` | the clocks it sets up: spec 02 §3 (204 MHz); none (12 MHz, internal oscillator); those of the boot ROM (cores 96 MHz, the rest 12 MHz); spec 02 §3 with PLL1 at N MHz, up to 204 |
| `clocks-off=NAME+NAME`, `reg=ADDR:VALUE` | branch clocks it leaves off, any other register (repeatable), also the M4's own from 0xE000E000 on: NVIC, SysTick, SCB (SCR: `reg=0xE000ED10:2` leaves SLEEPONEXIT set) |
| `reg-delay=TIME` | time between the last of these writes and the first instruction of the image; the watchdog and the timers run on in it. Needs `reg=` |
| `primask=0\|1` | `1`: the image starts with PRIMASK set |
| `m0=held\|ADDR`, `m0-reg=ADDR:VALUE` | the M0 in reset, or running a program of the loader's at ADDR (512 bytes, a multiple of 4096); writes to that M0's own registers (repeatable) |
| `word18=ignore\|stack\|clear:BYTES` | what it does with word 0x18 of the image |
| `after-watchdog=start\|hang` | `hang`: after a watchdog reset it starts nothing until another reset or a power cut |
| `card=untouched\|idle\|transfer`, `delay=TIME` | the state it leaves the card in; the time before it does anything |
| `bus=works\|wide` | `wide`: it reads the card over 8 lines at high speed and meets the modes of `--emmc-fails-in` |
| `--emmc-fails-in 4bit\|8bit\|hs[,...]` | bus modes that carry no data, from the first start on |
| `--chip-timing watchdog=manual\|all\|none` | writes that reach the watchdog three cycles of its 12 MHz clock later (UM10503 §37.6): MOD with WDTOF and TC, WINDOW too, or none |
| `crystal=250us\|TIME\|never`, `pll-lock=50us\|TIME` | from switching the crystal on to its clock; from a PLL's power-up, or its input's first clock, to LOCK |
| `freq-mon=100\|PERCENT\|never` | what the CGU's frequency measurement finds, in per cent of the truth; `never`: MEAS stays 1 |
| `--usb-refuse-flush N` | USB0 refuses the first N writes of ENDPTFLUSH that name a primed endpoint, as when a packet is in progress (UM10503 §24.10.11.5): ENDPTSTAT still shows it |
| `--usb0 no-clock` | CLK_M4_USB0 never runs: its CFG can be written, RUN in its STAT stays 0, and accesses to USB0 go by `--unclocked` |
| `--usb0 in-reset` | USBCMD.RST reads 1 for ever once it was written; the controller stays off the bus. USB0_RST of the RGU clears it until the next write |
| `--usb0 prime-stuck[@TIME]` | bits written to ENDPTPRIME, from TIME on, stay 1 for every endpoint and nothing gets ready; a flush clears them unless `--usb-refuse-flush` refuses it. The keys of `--usb0` can be joined by commas, also with `until=reset`; the `injections:` line at the end counts those that struck |
| `--ram-at-power-on zero\|random:SEED` | contents of on-chip SRAM and SDRAM |
| `--boot-overwrites ADDR+LEN=zero\|random\|0xNN\|hex:BYTES` | a range written at every start, before the image (repeatable) |
| `--unclocked ignore\|fault\|stall` | an access to a block whose clock is off (the M0 stands still without CLK_M4_M0APP, whatever this says) |
| `--bad-access ADDR[+LEN]=hang\|fault[,core=m4\|m0][,from=TIME][,nth=N][,until=reset]` | an access of a core to a peripheral or SPIFI address goes wrong (repeatable; LEN is 4 if not given): `hang`: it never ends, and that core stands still until it is reset; `fault`: a bus error, for a buffered write an imprecise one. Only those of one core, from a time on, or only the N-th that fits (counted over the whole run); `until=reset`: the next reset of the chip ends it. A USB0 that does not answer: `0x40006000+0x1000=hang` |
| `--lockup stop\|continue` | a core in lockup ends the run, or stays there while the watchdog runs on |
| `--sdram-size SIZE[K\|M][:fault\|wrap]` | another size, and what lies behind its end |
| `--emmc-addressing sector\|byte` | the card's addressing against its capacity |

Each access that `--bad-access` strikes has an event, the first 1000 of each option:
`injected: bad access 0: m0 pc=0x20000152 write addr=0x40006140 nth=1: the core hangs`; the number is the option's place on the
command line, from 0. The `injections:` line at the end counts the options that struck and names the others.

What a watchdog that the loader started has done long before the image starts:
`reg=0x40080004:3000,reg=0x40080000:1,reg=0x40080008:0xAA,reg=0x40080008:0x55,reg-delay=20ms` is one
without its reset that ran out after 1 ms: the image finds TV at 0 and WDTOF set by the run-out
itself, where `wdtof=set` only sets the flag. With its reset (`reg=0x40080000:3`) it resets the chip
in `reg-delay` or `delay`, before any image starts, as often as `--chip-restarts` allows; without that
option the run ends there.

The loader reads the card once and sees `--emmc-read-error` and the scripted faults of a read (`read-crc`, `silent`,
`answer` and `read-status` at a sector or `any`, `stuck-read`, `fail-reads`, a card without power after `cut-after-writes`). It does
not start such a copy, and says `loader: copy 0 refused: sector 0x1 cannot be read: bad CRC`. A fault that strikes the loader is used
up. Faults of commands do not reach it, those of bus modes only with `bus=wide`. Without `--loader` the first start takes the image from the
storage of the card, unless `--emmc-read-error` names a sector of copy 0: then the loader model starts the unit.

What the loader leaves in the cores, for example an enabled and pending interrupt line, SysTick running and a protected watchdog
of 1 s:

```text
--loader primask=1,reg=0xE000E100:0x40000000,reg=0xE000E200:0x40000000,reg=0xE000E014:0x1000,reg=0xE000E010:7,reg=0x40080004:0x2DC6C0,reg=0x40080000:0x13,reg=0x40080008:0xAA,reg=0x40080008:0x55
```

Each write to a core has an event (`loader leaves m4 0xe000e100=0x40000000`). Without `primask=1` a pending interrupt is taken before the
first instruction of the image, through the vector table that VTOR names then (`reg=0xE000ED08:ADDR`; else the boot ROM's,
which reads as zeros, so the core locks up). The M0's program sleeps and counts the interrupts it takes in the word at
ADDR+0xD4. An M0 that is held comes out of its reset with a clear NVIC, so there is nothing to leave in it.

All `--loader` keys go into one option, joined by commas. The `run-config:` line names every option that was given.

### Comparing two loaders, two builds, two runs

`--start-state` (a build with the `snapshot` feature) logs the hash of the state of the whole board before the first instruction of
every start: `start-state: start=N at=SECONDS sha256=H`. `--start-state-out DIR` also writes it, as text with one named value a line,
to `DIR/start-N.state`. The state is what a snapshot file has: time, pending events, busy times, all chips with their
registers and memories, the written sectors of the card and its inner state with the unreadable sectors, the counters of
faults and injections, the seeds. It does not have the loader's own options, the script lines that set them, the lines of the log that wait to be printed, what a snapshot
leaves out (caches that do not change results, and for a DSP the end of its last DDR2 accesses), and the base image, which the
`emmc-card:` line names. The run itself does not change.

To compare two loader models on the same unit, run up to the same point with the same `--loader`, and give one run a script
line `loader KEYS` before the reset or power cycle; beside each `start-state:` line, `start-loader: start=N from=option|script keys=KEYS`
names the loader that made the start (`option`: the run's `--loader`, `-` without one). The states leave out such script lines
only: every other fault that a script asked for is in them. Nothing changes until then, and the starts that follow use the new keys, all others
being the defaults. A snapshot from after such a start cannot be resumed, as the command line has another loader.

`helixlt-sim compare A B` compares two files, or two directories with the files of a run, byte by byte, names the first difference of each
(the value of a state file, the line of a text, the entry of a write log) and ends with status 1 if there is one. One thing may
differ, as it has to between two builds: the commit of the simulator, that is the `simulator commit:` line of a log, the commit field
in the header of a write log (bytes 48 to 87), and the hash of that file in the log, if the file itself lies beside both logs
under the name that the log has and is the same but for that field. Write the files of each run to a directory of its own, with
relative names.

### Trace of the card

`--emmc-trace FILE` writes every command that reaches the card and every read of it, in order, as the run goes. There is no
limit. The reads are counted where the data is kept, so a reader without a line of its own cannot be missed.

```text
emmc-trace 2 kinds=host,loader,sim
TIME CMDn ARG BLOCKS RESP HASH [area=NAME] [failed=N first=K]
TIME LOADER LBA BLOCKS ok|failed HASH
TIME SIM LBA BLOCKS ok - what=PURPOSE [area=NAME]
end commands=N
```

- `TIME` is simulated time in ps. `HASH` is FNV-1a 64 of the good data moved, `-` for none; `RESP` is the 48-bit response, `-`
  for none or R2. More `name=value` fields may follow a line in later versions.
- `CMDn`: `ARG` is the command's argument (a sector or byte address, by the card's addressing). `BLOCKS` counts the data
  blocks of the command, also when a CMD13 came between them, and also the failed ones. `failed=N first=K`: N of them
  failed, the first being block K (from 0). Failed is a block with an error, one that a wrong bus width lost, and the one in
  flight at a power cut. `area=boot1|boot2|rpmb`: not the user area. EXT_CSD is the block of CMD8.
- `LOADER`: a read by the loader model (`--loader`). With `failed` some of the sectors may have been read.
- `SIM`: a read by the simulator itself, which the board does not see and no fault strikes. `setup`: records 0 and 3 before the
  start, without which the board would start otherwise; `blank-check`: the loader's check for an empty card; `card-hash`:
  the hash of the whole image; `host-image-line`: the hash of the `host-image:` line; `write-log`: what a block that was
  not stored as sent left behind; `card-out`: `--emmc-out`, `--emmc-out-delta`; `snapshot`: written sectors saved to a file;
  `other`: none of these.
- `end commands=N`: N lines stand between the first line and this one, and nothing is missing. It is not there if the run was
  killed or ended in an error, started from a snapshot, or if a read had no line; the log then says why, if it could.

The log names the file at the end, `emmc-trace: FILE commands=N sha256=H`, and the card at the start and at the end of the run:
`emmc-card: start|end user-sha256=H boot1-sha256=H boot2-sha256=H unreadable=LIST ext-csd-sha256=H`. `LIST` is `none`, the unreadable
sectors joined by commas, or, for more than 16, `COUNT:sha256=H` with the hash of that list. The hash of the user area
takes up to some seconds each time, unless nothing was written or `--emmc-out-delta` has just made it.

After a power cut (`--emmc-cut-after-writes`) no command reaches the card, so there are no more lines of the host.

### Faults on demand, and the record of them

Script lines (`--inputs`), at any time:

```text
2s   emmc fault read-crc 0x24000        # KIND SECTOR|any[:N] [TIMES]; :N = the N-th such access from now on
2s   emmc fault lost cmd13:2            # a command: answer|lost|status|stuck cmdI[:N] [TIMES]
2s   emmc busy on                       # stuck busy until `off` or a power cut
2s   emmc fails-in 8bit,hs              # bus modes that carry no data: 4bit|8bit|hs|none
2s   core m0 hang                       # m4|m0 hang|hardfault|lockup
2s   core m0 hang 1200us                # stops for that time, then goes on where it was (cycle counter and SysTick stop too)
2s   reset watchdog                     # watchdog|core|pin|sysreset
2s   powercycle 200ms keep-sram         # chip, card and RAM off and on
2s   loader check=crc,wdtof=clear       # another loader model (keys of --loader) from the next start on
2s   usb unplug in 3ms                  # also plug, bus-reset, speed full|high; `in T` is optional
2s   usb disable-endpoint 0x81
```

Kinds of a sector's fault, for the user area:

| Kind | The host sees | The card |
|---|---|---|
| `read-crc` | CRC error, wrong data | |
| `silent` | no data | |
| `read-status` | good data, ERROR in the next answer | |
| `write-crc` | CRC error | keeps the old content |
| `write-crc-stored` | CRC error | has the new content |
| `program` | ERROR in the next answer only | keeps the old content |
| `program-stored` | ERROR in the next answer only | has the new content |
| `answer` | the command's answer with a CRC error | carries it out |
| `busy SECTOR MS` | a long busy time | has the new content |
| `stuck-read`, `stuck-write` | busy without end | has the new content |

The USB lines act on the scripted host (whose cable is out until `usb plug` or `usb enumerate`), or with `--usbip`
on the exporter's.

Whatever fires is printed with its simulated time, so a test can prove that it happened:

```text
event: 0.001812000 s start 1: copy 0 crc32=0x1c291ca3 pc=0x10000040 sp=0x10007000 wdtof=0
event: 2.000000000 s injected: Hang of the m4 at pc=0x10000a1c
event: 2.400000000 s reset 1: watchdog time-out wdtof=1
event: 2.401812000 s start 2: copy 0 crc32=0x1c291ca3 pc=0x10000040 sp=0x10007000 wdtof=1
event: 2.700000000 s card fault: read-crc at lba=0x24000
```

At the end of a run with injected faults each one that did not strike, or less often than it was to,
has a line, and one line has the counts. That covers all fault lines of the script, the ones that the run
ended before, `--emmc-cut-after-writes` and `--emmc-read-error`. A test of a fault passes only with
`partly=0 not-fired=0`:

```text
injection: fired 1 of 3 times: card fault read-crc at any lba
injection: did not fire: card fault write-crc at lba=0x7
injection: did not fire: host Reset(Pin), inputs line 4 at 9.000000000 s not reached
injections: asked=5 fired=2 partly=1 not-fired=2
```

`--access-log FILE` writes one line, `time_ps text`, per block written to any area of the card, per block read from
a boot area or the RPMB area, per SWITCH, erase and write-protect command, and per access of either core or the DMA to SPIFI, OTP, EEPROM and the watchdog (`wwdt`).
The programming of the panel controller shows as `panel-uart` (writes to USART0 and reads of its received data),
`panel-reset` and `panel-isp-line` (writes to PF_1 and PE_15, with the level that the host drives afterwards) and `panel-isp-entry`: the
panel left its reset while the host held the other line low, so its ROM bootloader starts (spec 06 §2.4).
`--log-range ADDR[+LEN]` (repeatable; peripherals and SPIFI) adds every access of a core to that range, with the value read or
written: for example (made up) `5000000 range m4 pc=0x10000200 addr=0x40084004 bytes=4 write value=0x1`, or `value=none (bus fault)`. The DMA's accesses and
the loader's writes are not among them. `--dump-state FILE`
writes the machine state at every start, or where `--dump-state-at start|ADDR` (repeatable) says: the cores, the
registers of the chip, the card and hashes of the memories, one per line, so that two starts can be compared with
`diff`. Counters of cycles and time differ of course.

### Unreadable sectors (`--emmc-read-error`)

A card may answer a read of a damaged sector with an error instead of data. To run firmware
against that, name the sectors (repeatable):

```sh
helixlt-sim run --emmc card.img --emmc-read-error 0x1234:heal ...          # one sector
helixlt-sim run --emmc card.img --emmc-read-error 0x1234+8:stuck:crc ...   # eight sectors
helixlt-sim run --emmc card.img --emmc-read-error @sectors.txt ...         # one of these a line, # starts a comment
```

`LBA[+COUNT]:heal|stuck[:timeout|timeout-tran|crc]`; LBA is a 512-byte sector of the user area.

- `heal`: a successful write (or erase, trim) of the sector makes it readable again, as on a
  card that programs new data to another physical page. `stuck`: writes succeed and the sector
  still cannot be read. There is no default: say which one a test assumes.
- `timeout` (default): the card stops before the bad block and stays in the data state until
  CMD12 (JESD84 block read rules for an error during a transfer); the host controller reports a
  data read time-out (DRTO) after the TMOUT[31:8] card clocks that the firmware programmed. `timeout-tran`: also no
  data, but the card ends the read by itself and is back in the transfer state. `crc`: the block
  arrives with a CRC that does not match (host: DCRC) and the transfer goes on.
- Run firmware with `timeout` and `timeout-tran`: a driver that waits for the transfer state
  without sending CMD12 hangs with the first and goes on with the second, and which one a card
  (or a host controller that sends its auto-stop after a time-out) shows is not documented.
- All set DEVICE_ECC_FAILED (R1 card status bit 21) in the card's next response, normally that
  of CMD12 or CMD13. The read command's own R1 shows no error: the card finds out later.

The `run-config:` line ends with ` emmc-read-error=0x1234+1:heal:timeout,...` when the option is
used, and only then, so that a log of such a run cannot pass for a plain one. For more than 16 ranges it has `COUNT:sha256=H`,
the hash of that list as it would stand there, and the whole list counts as one injection: `injection: did not fire: unreadable
sectors, N ranges` then says that the run read none of them. That is a check that sectors are never read. The simulator's own reads
do not fail on them; `--emmc-trace` has those. The end of the run
prints what happened:

    emmc-read-errors: sectors=S failed-reads=N unreadable-at-end=U
    emmc-read-error: lba=0xHEX heal:timeout failed-reads=N first=T last=T writes=W healed=T|-

(the second line for each sector that was read or written; times in simulated seconds). An image
does not hold the errors: to carry a still unreadable sector into the next power-on, give the
option again. A resumed run (`--load-snapshot`) must name the same errors as the saved one. The
built-in loader model reads the host image straight from the card's storage, so errors in the
host firmware's own records are not seen by it. The script line `emmc fail-reads on` is
different: every read fails with a CRC error, without a card status.

### Sweeps: many cuts in one pass, and image deltas

A sweep needs hundreds of cuts and as many recoveries. Two things keep its time and disk
down: build all cuts in one pass over the log, and keep images as **deltas** (only the sectors
that differ from the base) instead of full card images.

```sh
# the parent run: base in, its write log, the updated card as a delta
helixlt-sim run --emmc base.img --emmc-write-log w.log --emmc-out-delta after.delta ...
# every cut of the plan, one pass over the log; one provenance line per plan line
helixlt-sim emmc-cut --base base.img --log w.log --plan plan.txt --delta [--jobs J] > cuts.txt
# a recovery from a cut, saving its result as a delta against the same base
helixlt-sim run --emmc base.img --emmc-delta cut-812-old.delta \
    --emmc-out-delta final-812-old.delta ...
# any delta as a full image, to check by hand
helixlt-sim emmc-materialise --base base.img --delta final-812-old.delta --out final.img
```

`plan.txt` has one cut per line, `AT TEAR SEED|- OUT` (blank lines and `#` comments
skipped; `garbage` needs a seed), for example `812 old - cut-812-old.delta` or
`812 garbage 77 cut-812-g77.delta` or `812 partial@12 - cut-812-p12.delta`. Line K of the output is the provenance line of plan line K,
byte for byte what `emmc-cut --at AT --tear TEAR [--seed SEED]` prints, and each output is the
image that command writes (`--delta`: as a delta). Save line K to the file a results line names
with `cut=`. `--partial-bytes` (the split of a bare `partial`) and `--erased-byte` apply to
every line. The base is hashed
once, the log read twice (checked, then applied), and the plan may be in any order. Cuts that
the log cannot rebuild (an unaligned write or a write-protected erase before them) fail the
whole batch. `--jobs J` writes and hashes J cuts at a time. One cut as a delta:
`emmc-cut ... --at N --tear T --out-delta cut.delta`.

**Image identity.** A delta stands for its full logical image, and every hash line names that
image: `emmc-image:` (the delta's path, the image's SHA-256), `emmc-out:` after
`--emmc-out-delta`, and emmc-cut's `out=`. Each is the SHA-256 the materialised file has. So
evidence from delta runs and from full-image runs is the same and chains across both (a cut
written as a delta, recovered from a full image, and so on). The write log of a run from a
delta is byte-identical to the one from the materialised image, because its header holds the
same image hash. The hash is streamed from the base file and the delta. A SHA-256 cannot be
derived from the base's hash and the delta, and a hash composed per chunk would be a different
value that existing evidence could not be compared with. So each image line costs one pass
over the logical card (3.9 GB for a Helix card; full-image runs pay the same). With
`--emmc-delta`, the run checks the image hash against the one in the delta's header. A wrong
base gives a different image and is refused, unless it differs only in sectors the delta
replaces: then the image is the same and the run is valid. A run from a delta also prints
`emmc-delta: D base=BASE base-sha256=HEX sectors=N`.

An output delta (`--emmc-out-delta`) is relative to the `--emmc` file, also when the run
started from a delta. So every image of a sweep is one delta against the parent's input
image, and no delta needs another delta. Both `--emmc-out` and `--emmc-out-delta` may be given.
`hxupdate attest-sweep` takes a delta as `final-image=` when it is against the parent's input
image (`base-image=`).

Delta format (version 1, little-endian): a 128-byte header (magic `HXDELT1\n`, u32 version 1,
u32 sector size 512, 32-byte SHA-256 of the base file, 32-byte SHA-256 of the image, u64
image length in bytes, u64 base file length, u64 sector count, zeros to byte 128), then per
sector u64 index and 512 data bytes, in strictly ascending order. The image is `image length`
bytes. A listed sector holds its data; any other byte is the base file's byte at that offset,
or zero beyond the base file's end. Writers list exactly the sectors that differ, so the same
image gives the same delta against one base.

## 8b. Automatic verdict: did the unit come back? (`--verdict`)

A power-cut sweep runs hundreds of boots; `--verdict RULES` classifies each one and stops the run
as soon as the answer is known. The rules file names **your firmware's** facts (addresses of
its milestones and failure loops); the simulator only offers generic observations:

| condition | meaning |
|---|---|
| `pc ADDR [m0]` | the host M4 (or M0) executes ADDR (first time) |
| `pc ADDR [m0] count>N` | ... more than N times (e.g. a retry loop without a limit) |
| `pc ADDR [m0] for>TIME` | ... again more than TIME after the first time |
| `lockup` | a host core locked up (Armv7-M ARM B1.5.15) |
| `hardfault` | a host core seen in its HardFault handler (IPSR 3) |
| `fault-handler>TIME` | a host core in a fault handler (IPSR 3-6) for longer than TIME |
| `usb-attached`, `usb-configured` | the device attached to the run's USB host / completed SET_CONFIGURATION |
| `usb-data-in` | the device sent data on a non-control endpoint (a non-empty DATA packet answering an IN token for an endpoint other than 0, USB 2.0 §8.5.2): something on the device answered a client. The run's own enumeration uses endpoint 0 only |
| `no usb-attached by TIME`, `no usb-configured by TIME`, `no usb-data-in by TIME`, `no milestone NAME by TIME` | the event did not happen by TIME |
| a `pc` or `usb-...` condition, then `since NAME` | only what comes after the milestone NAME's address was executed in the present start of the chip |
| a `pc` or `usb-...` condition, then `before NAME` | only what comes as long as it was not |
| `no usb-attached since NAME within TIME`, also `usb-configured`, `usb-data-in` | TIME has passed since NAME was executed in the present start, and no such event came after NAME |
| `no milestone OTHER since NAME within TIME` | the same for a milestone: OTHER did not happen after NAME in the present start, also if it was reached before |

Rules, one per line (`#` comments, reasons in double quotes):

```text
milestone NAME COND                 # NAME is reached the first time COND holds
bricked "REASON" COND               # final; the run stops
undecided "REASON" COND             # final; the run stops
needs-dsp "REASON" COND             # only with --no-dsp: final undecided (left the part of the
                                    # firmware a run without DSPs is exact for)
recovered when A[,B] [unless C[,D]] [this-start] [stop]
                                    # all of A, B and none of C, D reached: recovered (final with
                                    # `stop`, else provisional: a later final decision or reaching
                                    # C/D replaces it); with `this-start` all of it in the present
                                    # start of the chip
budget TIME [bricked|undecided "REASON"]
                                    # default: undecided "simulated-time budget exhausted"
```

Example (addresses of your own firmware):

```text
milestone update-mode pc 0x10002a40
milestone usb-attached usb-attached
bricked "retry loop" pc 0x10003010 count>3
bricked "fault" fault-handler>200ms
recovered when update-mode,usb-attached
bricked "no USB" no usb-attached by 30s
budget 600s
```

**Two programs at the same addresses.** An address says nothing about which program runs there: a
boot program and the program it starts, or two versions of a firmware, often lie in the same
RAM, and both may use USB. `since NAME` and `before NAME` tell them apart by an address that
only one of them passes:

```text
milestone other-program pc 0x10000200                  # executed by the other one only
milestone service pc 0x10002a40 before other-program   # the same address, our program
milestone other-usb usb-configured since other-program
bricked "other's retry loop" pc 0x10002a40 count>3 since other-program
bricked "other is silent" no usb-attached since other-program within 90s
```

The words come last: `pc ADDR [m0] [count>N | for>TIME] [since NAME | before NAME]`,
`usb-attached [since NAME | before NAME]`. The other conditions do not take them. `within TIME`
counts from the first execution of NAME in the present start: as long as NAME was not executed
in it, the condition does not hold, and a new start cancels a time that runs. `by TIME` is the
simulated time since the start of the run, over all starts and whichever program runs. For a
milestone of one program (`no milestone boot-done by 60s`, where the unit may first run another
one) write `no milestone boot-done since other-program within 60s`: OTHER in this form is a
milestone of any condition, and that condition has to hold again after NAME in the present start.

NAME is a milestone whose condition is `pc ADDR` or `pc ADDR m0` and nothing more, anywhere in the
file (with several such rules of one NAME, any of them). Everything in such a condition begins
again at every start of the chip (power-on, watchdog or other reset, also a reset of the M4
alone): whether NAME was executed, the number for `count>` and the first time for `for>`, of
which only the executions that qualify are part. So `count>3 since NAME` means more than three
times in one start; to count over all starts leave the words out. The milestones reached stay
reached, in the verdict line and for `recovered`, `no milestone ... by` and `unless`.

So `recovered when service,attached unless other-program` can never hold once the other program ran
in any start, also if the unit then came back to our service. `this-start` asks for what the
present start did:

```text
recovered when service,attached unless other-program this-start
```

`service` and `attached` have to happen in the present start, again if they were reached earlier,
and `other-program` counts only if it happened in it. Every new start withdraws the recovery until
it is shown again, so what counts at the end of the run is its last start. Without the word the
rule looks at the whole run.

The order is that of time, not of when the simulator looks, so NAME and what follows it may come
within one step. An execution has the clock cycle in which its instruction starts; the execution
that is NAME itself counts for neither side. NAME may run on one core and the condition be for
the other: both run from one clock and the same order holds between them; where both start an
instruction in the same cycle, the M4's comes first. The simulator runs the two cores in turns
of a fixed time grid, so do not build a verdict on an order that hangs on a few cycles
between them. A USB event has the time at which the run's host sees it, and counts for neither
side if NAME is executed at the same time. The event itself has to qualify: a connection
that was there when NAME was executed is not `usb-attached since NAME`. The host looks for the
pull-up every 125 µs, so an attach may count up to that much after it was switched on.

A run from `--load-snapshot` refuses the words, `this-start` too, as it does not know what ran before.

The run ends with exactly one line on standard error, the last one of the run,

    verdict: recovered|bricked|undecided reason="..." at=SECONDS milestones=A,B   (or milestones=-)

and exit status 0 (recovered), 10 (bricked) or 11 (undecided). `at` is the simulated time of the
deciding event; a provisional recovery stands if nothing final happens until the run ends
(`--time`, a signal, a host exit); with no decision at all the verdict is undecided with the
reason the run ended. Reached milestones are also printed as they happen (`T s milestone NAME`).

`--verdict-hold` keeps a `recovered ... stop` recovery provisional: the run goes on until it
is stopped (SIGTERM ends it normally, with its outputs and the verdict line) or a later final
decision (the budget included) replaces it, or one of its `unless` milestones is reached, which
withdraws it. With several `recovered` rules the one that holds for the longest time is reported, and
each is withdrawn by its own `unless` only. A program that boots an image and then runs a
client session on the unit uses it, so the run is still there for the session and the verdict
still covers everything up to the end of it; it stops the run itself once the session is done.

Watching does not change the run: the core model counts executions of the named addresses as
the instructions start (with their cycle) and never stops for them; faults are sampled after
every main-loop step (at most 1 ms apart), so a fault handler that returns at once is seen only
through a `pc` rule on its address. A poll loop the simulator fast-forwards executes fewer
iterations, so a `count>` on an address inside such a loop counts only the executed ones. USB
rules need a USB host (`--usbip` or `usb` script lines). `--no-dsp` is exact only while the
host firmware has not yet touched the DSPs: mark the point where it starts with a `needs-dsp`
rule, so a run without DSPs that gets there can never count as evidence.

## 9. Reporting a difference from the hardware

If your firmware behaves differently on a unit, record the scenario, the simulator version and
what the unit did, and add it to `docs/open-questions.md` under the crate that models that part.

## 10. Web front end (`--web`)

`helixlt-sim run ... --web [ADDR]` (default `127.0.0.1:8080`, feature `web`, on by default; the
page and server are the dependency-free `webui` crate) serves one self-contained page: the LCD live, the footswitch LED rings and a
drawn front panel with every input of the unit, the main or phones output as audio, MIDI and an
instrument for the guitar input. The run then lasts until Ctrl-C and is held to real time (it
never runs ahead of the wall clock; the page can lift that cap). The header shows simulated
time, wall time and the speed over the last 1.5 s.

With our own firmware, one command builds everything and starts it:

```sh
scripts/web-ui.sh            # UX mode: our host app + DSP engine built for the PC, real time
scripts/web-ui.sh --sim      # exact simulator, UI-fast: host + panel images, no DSPs (no audio)
scripts/web-ui.sh --full     # exact simulator, both DSPs boot our engine: audio, ~1 % speed
scripts/web-ui.sh --sim --port 8090 --no-build -- --exact     # more options: --help
```

**UX mode** (the default) is for trying the user experience: the firmware repository's
`host/tools/ohfw-ux` runs our host application code (`ohfw-app`: the App, UI drawing, presets,
MIDI and graph compiler the M4 runs) and our DSP engine's C built for the PC
(`dsp/harness/dsp-native`) in real time, behind the same page. The page says so in its header
("UX mode: native host UI + native DSP, not cycle-exact"). It does not model the M0, the panel
MCU, the eMMC, the host<->DSP link or any timing: evidence comes from the simulator modes.
Presets and settings are kept in `target/web-ui/ux-state`.

For `--sim` and `--full` it builds the simulator (release, Arm JIT tier), then in `../open-helixlt-firmware` the host
images, the simulator package and the claimed-eMMC fixture (`ohfw-xtask fixture`; the panel
MCU firmware comes from your own update package, see that repository's `docs/host-testing.md`),
in `--full` mode also the DSP engine with open-sharc-toolchain at the firmware's
`dsp/TOOLCHAIN_PIN` (built in its own worktree unless `SHARC_TOOLCHAIN_BIN` is set), all under
`target/web-ui/`. The run has a 4 GB memory cap; the firmware console goes to
`target/web-ui/console.log` and to the page.

Inputs (the page sends `board::script` lines, applied at the current simulated time exactly like
`--inputs` and `--window`; nothing else, no files, USB or fault injection, is accepted):

| on the page | input | keys (panel mode) |
|---|---|---|
| footswitch cap / ring | `fs N` press (with its touch sensor) / `touch N-1` only | 1 … 0 - = (Shift: touch only) |
| knobs 1-6: drag, wheel, ◀ ▶, click | `encoder 0-5`, push `switch 0-5` | A/Z S/X D/C F/V G/B H/N, push Q W E R T Y |
| joystick: arrows, centre, turn | `switch 8-11`, `switch 6`, `encoder 7` | arrows, Enter, [ ] |
| HOME MENU SAVE ACTION BYPASS PRESET PAGE◀ PAGE▶ | `switch 12-19` | J M K L P O , . |
| SW 7, ENC 6 (no function assigned yet) | `switch 7`, `encoder 6` | U, ; ' |
| expression pedal, toe switch | `pedal 7 POS`, `toe` | PgUp PgDn Home End, \ |
| EXP 2 / EXP 3 jacks | `pedal 2 POS`, `pedal 5 POS` | |

(Which panel index is which control follows our firmware's `controls.rs`; the specs leave it
open.) Every press lasts at least 80 ms of simulated time and presses of one control are at
least 40 ms apart: at a few percent of real time a mouse click is only a few simulated
milliseconds, shorter than any debounce. Right-click gives a timed hold (seconds of simulated
time, e.g. FS12 held for the tuner).

Audio: two slots of a DSP DAI pin are streamed as 16-bit PCM, by default `--web-out
dsp2:P18:6,7` (the 1/4" main outputs) and `--web-phones dsp2:P20:0,1`, the engine's output slot
order (firmware `docs/dsp-io.md`). The page buffers them in an AudioWorklet: when the simulation
is slower than real time it shows the underrun and re-buffers (up to 1 s) instead of stuttering;
"Replay last" plays the last 5-30 s of output at real speed.

MIDI: the unit's DIN MIDI in and out (UART1). With Web MIDI enabled, a MIDI keyboard or
controller goes to the unit's MIDI in, to the instrument, or both; the unit's MIDI out is shown in
a monitor and can be sent to a Web MIDI output.

Instrument ("guitar as a piano"): a polyphonic plucked-string model (Karplus-Strong, velocity,
sustain, strummed chords) played from the on-page keyboard, the computer keys (\` switches the
keys between panel and instrument), or a MIDI keyboard; an audio file (WAV read with the same
parser as `--audio-in`, other formats decoded by the browser) and the microphone are mixed in.
It is produced in simulated time and fed as live sources into `--web-in` (default
`dsp1:P13:6,7`, guitar low/high through the DAI tap; `--web-in guitar` uses the input
converter jacks like `--audio-in`).

Speed with our firmware: UX mode runs in real time (both engines need ~4 % of real time on one
core); the simulator modes reach 0.03x (`--sim`) and 0.009x (`--full`) on a loaded 8-core machine (table in
`docs/performance.md`, "Web front end", with where the host's time goes). The page binds to 127.0.0.1 and refuses
requests whose Host or Origin is another site; binding another address prints a warning (there
is no authentication).
