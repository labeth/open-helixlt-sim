# Architecture

A deterministic, cycle-approximate simulator of two hardware units — the **Helix LT** (per the
`open-helixlt` specs) and the **HX Stomp** (single ADSP-21469 DSP, 32 MiB host SDRAM, 15-partition
eMMC, 320×240 LCD; see `docs/stomp-sim.md`). Both share the host controller (NXP LPC4350:
Cortex-M4F + Cortex-M0) and SHARC DSP (ADI ADSP-21469); the Helix LT adds a second SHARC DSP and
separate panel controller (NXP LPC177x/LPC407x class Cortex-M). It runs firmware the user supplies.
No Helix LT and no HX Stomp was ever compared with this simulator.

## Crates (`crates/`), one owner each

| crate | what | depends on |
|---|---|---|
| `sim-core` | time (`Ps` = picoseconds, u64), clocks, event scheduler, signal types shared between chips (GPIO level, UART byte, SPI word, I2S/TDM frame, USB packet), tracing | — |
| `armv7m` | Cortex-M4F (Armv7E-M + FPv4-SP) and Cortex-M0 (Armv6-M) interpreters; NVIC, SCB, SysTick, MPU (registers), DWT/ITM basics, exception model incl. lazy FP stacking, WFI/WFE/SEV | sim-core |
| `sharc` | ADSP-2146x SHARC core: decoder, disassembler, executor (SISD/SIMD, DAGs, sequencer, loops, interrupts, core timer) | sim-core |
| `adsp2146x` | SHARC on-chip peripherals: PICR, PMCTL/PLL, SPI/SPIB, IOP DMA, SRU/SRU2, DAI/DPI, SPORT0–7, PCG, ASRC, S/PDIF, timers, UART, TWI, link ports, MTM, FIR/IIR/FFT accelerators, external port (AMI, DDR2) | sim-core, sharc |
| `lpc43xx` | LPC4350 peripherals: CGU/CCU/RGU/CREG, SCU, GPIO, UARTs, SSP, GPDMA, timers, RIT, ADC, LCD, SD/MMC + IDMAC, I2S, USB0/USB1 device controller, EMC/SDRAM, SPIFI, boot ROM behaviour (HLE where the ROM is not public) | sim-core, armv7m |
| `lpc40xx` | panel MCU peripherals: SYSCON, IOCON, GPIO, UART, I2C, timers, ADC, flash + IAP/ISP ROM behaviour (HLE) | sim-core, armv7m |
| `devices` | off-chip parts: eMMC card (JEDEC), SDRAM/DDR2 arrays, LCD panel → frame buffer, converters/codecs, LED drivers, touch/switch/encoder inputs, expression pedal | sim-core |
| `board` | Helix LT and HX Stomp (`crates/board/src/stomp/`) board wiring, stand-ins, reset/clock tree, and the co-simulation loop | all above |
| `usbip` | USB/IP server exposing the simulated device to the PC; test host | sim-core |
| `helixlt-sim` | CLI: load a package or own images, run Helix LT (`run`) or HX Stomp (`stomp-dsp`, `stomp`), attach audio (WAV in/out, later JACK/PipeWire), USB/IP, screenshots, GDB stubs per core | board, usbip |
| `tools` | `sharc-dis`, `sharc-as` (assembler: the open toolchain for own DSP code), image/package tools | sharc |

## Co-simulation

- Global time in picoseconds. Each chip runs from its own clock (host 204 MHz, SHARC CCLK per
  PMCTL, panel per its PLL); `sim-core::Clock` converts cycles ↔ ps exactly.
- The board advances all chips in quanta (default 1 µs, smaller near pending cross-chip
  events) in a fixed order, so runs are bit-reproducible.
- Chips talk only through `sim-core` signals, timestamped. Synchronous exchanges (SPI full-duplex,
  I2C ACK) call the peer directly through the board; the peer is never more than one quantum
  behind.
- Everything observable is traceable (instruction trace per core, bus/peripheral trace, signal
  trace), and every core gets a GDB remote stub.

## Testing

- Unit tests from manual examples per crate. Architecture conformance suites for the CPU cores
  (instruction semantics per the manuals, including flags and edge cases).
- Differential testing: the Arm cores against an independent emulator (e.g. Unicorn, as a dev-only
  oracle outside the build) on random instruction streams.
- Own test firmware (written by us) for each chip, run in CI.
