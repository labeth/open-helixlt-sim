# board

The Helix LT board for the simulator: the chips of the open-helixlt specs wired together, the
deterministic co-simulation loop, and the inputs the board takes from outside (update packages,
eMMC images, firmware images, scripted inputs, audio files).

## Modules

| module | what | sources |
|---|---|---|
| `cosim` | quantum co-simulation on ps time: `Chip` trait, nets (wires with strong/pull drive resolution, channels), exact-time signal delivery, synchronous calls that first catch the peer up, snapshot/restore (clone), idle skipping, speed statistics, signal trace | docs/architecture.md |
| `wiring` | the netlist as data, each net citing its spec table; board choices the specs leave open (`BoardOptions`) | specs 02 §7-8, 03 §2, 05 §3, 06 §2.2, 07 §1.4, 10 |
| `helix` | `HelixBoard`: host, DSP 1, DSP 2, panel, converters, switch mux, terminals, observer, in a fixed order; any slot can hold a stand-in (`Absent` by default) | |
| `host` | LPC4350 chip: `lpc43xx::chip::Lpc4350` + Cortex-M4F + Cortex-M0 (armv7m), SRAMs, SDRAM window, 0x0 shadow (cores and DMA), eMMC on SD/MMC (block-write counter), SSP peers through the board, UARTs, pins, LCD frames, USB0 port, resident-loader HLE (spec 02 §3/§4.2), semihosting, GDB target | spec 02, 07, 09, UM10503 |
| `dsp` | ADSP-21469 chip: `sharc` core + `adsp2146x` peripherals, CoreLink over the core side, SPI slave from the host, reset/boot, ready pin option, x16 DDR2, DAI audio ports with use log, link ports LP0/LP1, TWI log | spec 03, HWR, DS |
| `panel` | panel MCU chip: `lpc40xx::Lpc40xx` + Cortex-M3, ROM ISP/IAP, board pins of spec 06 §2.2 | spec 06, UM10470 |
| `panel_parts` | switches, encoders, QT2120 touch on I2C0, LED multiplexer on the spec 06 pins | spec 06 §1.2, §5, §6 |
| `assemble` | the full board from a package / eMMC image / own images; power cut and cold start | specs 01, 02, 09 |
| `core` | `ArmCore` (what the glue needs from a Cortex-M), armv7m adapter, `NoCore`, `ScriptCore` | |
| `audio` | generic TDM/I2S converter (slots, widths, gain, jack map), WAV read/write, codec control logger | spec 05 |
| `parts` | host-read switch multiplexer, UART terminal, level observer | spec 02 §8.6, 10 §3.4 |
| `package` | update package reader/writer (IFF, zlib, MD5, record CRCs, version rule) | spec 01 |
| `storage` | factory eMMC layout (partition map, headers), record read-back | spec 09 §2.1 |
| `image` | host image (spec 02 §4.1), panel image (spec 06 §2.1), ELF32 | |
| `script` | scripted inputs (footswitches, toe, pedal, panel switches/encoders/touch, terminal bytes, screenshots) | |

## Not modelled yet

Host I2S0 frames to the DSP (I2S not in lpc43xx yet), converters on the DSP DAI pins (pins
unknown: the DSP glue logs which pins the firmware uses), EMC commands to `devices::Sdram`
(plain RAM window), SPIFI boot path for an own resident loader, GDB for the panel and the DSPs,
file snapshots (in-memory snapshots of the whole board work).
