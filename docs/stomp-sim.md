# HX Stomp Simulator

This document describes the hardware differences between the **Helix LT** and the **HX Stomp** as
modelled in `open-helix-sim`, the staged simulator modes (`stomp-dsp` and `stomp`), every active
stand-in, and every `UNKNOWN` or `UNVERIFIED` hardware detail.

> **Important:** Passing in this simulator does **not** prove that a firmware or sound is safe on
> a real HX Stomp. **No HX Stomp unit has ever been compared with this simulator.** Every hardware
> detail below names its origin or is marked `UNKNOWN`, and every stand-in is named explicitly in
> code (`StompBoard::stand_ins`) and printed at startup. No maker firmware files or extracts are
> included in this repository.

---

## 1. Hardware differences: Helix LT vs. HX Stomp

Both units share the same main processor families: an **NXP LPC4350** (Cortex-M4F + Cortex-M0
coprocessor) host MCU and an **Analog Devices ADSP-21469** SHARC DSP.

| Subsystem | Helix LT (`open-helix-sim`) | HX Stomp (`open-helix-sim`) | Origin / Status |
|---|---|---|---|
| **Number of DSPs** | **2× ADSP-21469** (DSP 1 inputs, DSP 2 outputs, connected via Link Ports LP0/LP1) | **1× ADSP-21469** (single DSP handles all audio I/O and processing; no DSP2, no link ports) | `hxtra` (`docs/architecture.md`, `docs/resource-limits.md`) |
| **Host on-chip SRAM** | LPC4350: 128 KiB (`0x1000_0000`), 72 KiB (`0x1008_0000`), 64 KiB AHB (`0x2000_0000`) | Same LPC4350 on-chip SRAM map | NXP UM10503; `hxtra` (`src/ramboot/ramboot.c`) |
| **Host external SDRAM (EMC CS0 `0x2800_0000`)** | 64 MiB assumed (`assemble.rs`, UNVERIFIED) | **32 MiB** (`0x2800_0000..0x2A00_0000`): two 128 Mbit ×16 parts on a 32-bit bus, EMC at 102 MHz | `hxtra` (`src/ramboot/sdram.h`, verified on unit by `hxtra`) |
| **Host SPIFI NOR flash (`0x1400_0000`)** | Resident loader in SPIFI not shipped in `.hxf` | Holds Stage 1 bootloader (Entry 1, XIP at `0x1400_0000`), supports LPC4350 ROM DFU handoff. Exact flash IC part number and total capacity: **UNKNOWN** (Entry 1 partition capacity is `0x800` sectors = 1 MiB) | NXP UM10503; `hxtra` (`src/ramboot/lpc4350.h`, `tools/hxf_ram.py`) |
| **Host clock** | 12 MHz crystal assumed (UNVERIFIED), PLL1 = 204 MHz | 12 MHz crystal, PLL1 = 12 MHz × 17 = **204 MHz**, EMC = 102 MHz | NXP UM10503; `hxtra` (`src/ramboot/ramboot.c`, `sdram.h`) |
| **DSP on-chip SRAM** | ADSP-21469: 5 Mbit across Blocks 0–3 | Same ADSP-21469 5 Mbit internal SRAM (Blocks 0–3) | ADI ADSP-21469 data sheet |
| **DSP external DDR2 (`0x200000`)** | ×16 DDR2 (`sharc::ddr2::Ddr2X16`), size UNVERIFIED | ×16 DDR2 mapped at `0x200000`. Exact DDR2 IC part number, total capacity (≥ 64 MiB implied), and `CLKIN` crystal frequency: **UNKNOWN** (assumed 25 MHz -> 450 MHz CCLK) | ADI ADSP-214xx HWR; `hxtra` (`docs/resource-limits.md`) |
| **Codecs & analog audio I/O** | 10 ADC ch on DSP 1, 12 DAC ch on DSP 2; converter ICs UNKNOWN | Single DSP handles Main In L/R, Return/Aux In L/R, Main Out L/R, Send L/R, and Phones; 6 active I2S SPORTs (`SPORT0A/0B`, `SPORT1A`, `SPORT2A` USB in, `SPORT4A/4B`, `SPORT5A` USB out, `SPORT6A`). **Observed in simulation (UNVERIFIED on physical hardware):** `DAI07` 49.152 MHz external MCLK, Philips I2S 1-SCLK delay on DAI 1/2/3/6/15/18/19/20, `DAI18:1` high-gain Guitar In L, `DAI19:1` Main In R, `P1_17` (`GPIO0[12]`) mono guitar jack sense. **UNKNOWN:** converter IC part numbers, exact PCB DAI pin wiring, oscillator IC/pins, and codec control bus | HX Stomp Owner's Manual; `hxtra` (`docs/research/sharc/usb-routing.md`); simulation observation (UNVERIFIED) |
| **Storage (eMMC & `.hxf`)** | eMMC on LPC4350 SD/MMC (`0x40004000`), 16 partitions, 16 L6IA entries | eMMC on LPC4350 SD/MMC (`0x40004000`), **15 partitions** (`STOMP_PARTITIONS` in `crates/board/src/stomp/layout.rs`), **15 L6IA entries** plus a trailing updater image ignored by `Package::parse_stomp`. **UNKNOWN:** exact eMMC part number, total capacity (≥ 2 GiB, sector-addressed), and user-data volume sector map | `hxtra` (`src/ramboot/emmc.h`, `tools/hxf_ram.py`, `tools/l6ia.py`); spec 01 & spec 09 |
| **Panel (controls & LEDs)** | Separate panel MCU (LPC1774 on `USART0`) + host switch mux | **No separate panel MCU record in `.hxf`.** 3 capacitive-touch footswitches with RGB rings, 5 rotary push-encoders, 4 buttons, master volume knob, external TRS EXP/FS jack. **Observed in simulation (UNVERIFIED on physical hardware):** front-panel events arrive as 6-byte I2C packets to LPC4350 `I2C0` slave `0x40`; `PC_8` (`GPIO6[7]`) / `PD_1` (`GPIO6[15]`) act as coprocessor SWD lines, and `PE_2` (`GPIO7[2]`) as an active-low test-mode strap. **UNKNOWN:** exact coprocessor part number and physical LED/encoder/touch PCB wiring | `hxtra` (`docs/research/m4/controls.md`, `footswitches.md`); simulation observation (UNVERIFIED) |
| **Screen (LCD)** | 800×480 colour LCD on LPC4350 LCD controller (`0x40008000`), `P6_7` display power | **320×240** colour LCD (2.4"), RGB565, driven by LPC4350 LCD controller (`0x40008000`), `P6_7` (`GPIO5[15]`) display power. **UNKNOWN:** LCD panel controller IC and init interface wiring | `hxtra` (`docs/research/m4/home-screen.md`); NXP UM10503 |
| **Link: Host ↔ DSP SPI** | `SSP0` + `P9_0` (CS), `PE_1` (RESET), `PE_0` (READY) for DSP 1; `SSP1` for DSP 2 | Single DSP on `SSP0` (`0x40083000`): SPI slave boot (Entry 2 LDR) and 256-word framed DMA messages. **Observed in simulation (UNVERIFIED on physical hardware):** `P9_0` (CS), `PE_1` (RESET), `PE_0` (READY) with SHARC `FLAG3` (configurable via `--dsp-cs-pin`, `--dsp-reset-pin`, `--dsp-ready-pin`) | `hxtra` (`src/ramboot/lpc4350.h`, `docs/research/m4/dsp-link.md`); simulation observation (UNVERIFIED) |
| **Link: Host ↔ DSP Audio** | LPC4350 M0APP (`USB0` ↔ `I2S0`) ↔ DSP DAI pins (UNVERIFIED) | LPC4350 M0APP bridges `USB0` (UAC2 8×8 ch) ↔ `I2S0` (8 slots/48 kHz) ↔ SHARC `SPORT2A`/`SPORT5A`. Physical DAI pin numbers for `I2S0` (`DAI20` TX, `DAI15` RX observed in simulation) are **UNVERIFIED** on hardware | `hxtra` (`docs/research/sharc/usb-routing.md`); simulation observation (UNVERIFIED) |
| **Link: DSP ↔ DSP** | SHARC Link Ports LP0/LP1 | **None** (single DSP) | `hxtra` (`docs/architecture.md`) |
| **MIDI / External** | `UART1` MIDI DIN, `USART3` external link, Ext Amp relay GPIOs | 5-pin MIDI IN/OUT. Exact LPC4350 UART/pins for MIDI: **UNKNOWN** | HX Stomp Owner's Manual; `hxtra` (`src/ramboot/lpc4350.h`) |

---

## 2. Staged simulator modes

The HX Stomp board lives in `crates/board/src/stomp/` with CLI subcommands in `crates/helixlt-sim`:
`stomp-dsp` (Stage a) and `stomp` (Stages b and c). Both reuse the shared `sharc`, `adsp2146x`,
`armv7m`, `lpc43xx`, `devices`, and `board::cosim` crates without altering Helix LT behaviour.

### Stage (a): DSP-only with host stand-in (`helixlt-sim stomp-dsp`)

- **What is real:** Single `ADSP-21469` (`DspChip` with 48-bit ISA + internal/DDR2 VISA, DDR2
  external port, SPI slave boot DMA, SRU/DAI, SPORT0–7, timers, interrupts), booting an Entry 2
  LDR stream over SPI slave boot or running a standalone SHARC ELF.
- **Stand-ins (named in `StompBoard::stand_ins`):**
  1. `StompHostStandIn`: replaces the LPC4350 host MCU (drives `RESET`/`SPIDS`, streams paced
     16-bit SPI slave boot frames, records `READY` transitions, and optionally polls 256-word
     framed SPI control messages).
  2. `DaiTap`: ideal 24-bit converters on `DAI1..20` (no physical codec ICs or analog stages).
  3. `DspClocks`: board-driven external MCLK/FS/SCLK stand-in on DAI pins.
- **Self-contained tests (no `.hxf` required):** `stomp_board_wires_single_dsp_without_dsp2_or_panel`,
  `stomp_stage_a_boots_own_spi_slave_program_and_drives_ready`, and
  `stomp_stage_a_audio_passthrough_on_dai` in `crates/board/src/stomp/tests.rs`.

### Stage (b): Real LPC4350 host starts and loads the single DSP (`helixlt-sim stomp`)

- **What is real:** Real `LPC4350` (`HostChip`, Cortex-M4F + Cortex-M0, 32 MiB SDRAM, 15-partition
  HX Stomp eMMC, optional SPIFI NOR flash) wired to the single `ADSP-21469` over `SSP0` and `I2S0`.
- **Stand-ins (named in `StompBoard::stand_ins`):**
  1. `Resident loader HLE` (when not using `--boot-spifi`): replaces the Stage 1 SPIFI bootloader
     (sets 204 MHz clocks, loads Entry 0 segments, initializes the bootloader parameter block).
  2. `DaiTap` + `DspClocks` (ideal 24-bit converters and 49.152 MHz MCLK on `DAI07`; wiring UNVERIFIED).
  3. `StompPanelStandIn` (optional `--panel` I2C0 slave `0x40` front-panel packet injector, or
     absent controls when no `--panel` events are passed) and `PC_8` pulled high (no coprocessor
     SWD peer).
  4. `SPIFI NOR W25Q64 JEDEC stand-in` (`EF 40 17`; physical flash part `UNKNOWN`), `IdentDevice`
     with `allow_any_b1 = true`, `PE_2` pull-up (test-mode strap), and `P1_17` pull-up (mono guitar
     jack sense; polarity `UNVERIFIED`).
- **Self-contained test (no `.hxf` required):** `stomp_stage_b_host_boots_own_dsp_over_ssp0` in
  `crates/board/src/stomp/tests.rs`.

### Stage (c): Full `hxtra` RAM-run simulation (`helixlt-sim stomp --ram-plan DIR`)

- **What is real:** Loads a user-supplied `plan.json` + SDRAM region directory (produced by
  `hxtra` or `open-sound-studio`) into 32 MiB SDRAM against an untouched stock eMMC image, runs
  the staged copy descriptor, boots the patched Entry 0 + compiled `ramboot_hook.c` eMMC overlay
  on M4, loads patched Entry 2 into the single ADSP-21469 over `SSP0`, and processes audio through
  `DAI18` → `DAI01` with `eMMC writes = 0`.
- **Stand-ins (named in `StompBoard::stand_ins`):**
  1. `RamPlan loader HLE`: replaces the USB DFU transfer of `ramboot.c` (loads `plan.json`
     regions into 32 MiB SDRAM and executes the staged copies before handing off to the real
     compiled overlay + Entry 0).
  2. `StompPanelStandIn`, `DaiTap` + `DspClocks`, `SPIFI NOR JEDEC stand-in`, `IdentDevice`,
     `PE_2` pull-up, and `P1_17` pull-up (same as Stage b).
- **Honest limit:** **No HX Stomp hardware unit has ever been compared with this simulator.**
  Passing Stages (a), (b), or (c) does not guarantee safe or glitch-free behaviour on a real unit.
