# lpc43xx: NXP LPC4350 on-chip peripherals

Register-level models of the LPC4350 blocks the Helix LT host controller uses, written from
NXP UM10503 Rev. 1.7 (LPC43xx user manual) and the LPC4350/30/20/10 data sheet Rev. 4.6.
Depends only on `sim-core`; the `board` crate connects the Cortex-M4/M0 cores, memories and
off-chip parts. Every behaviour cites its UM section/table; gaps are reported through
`diag::Diag` (`unimpl` / `misuse`), ambiguities are in `docs/open-questions.md`.

## Conventions (`bus.rs`)

- `Peripheral::read/write(&Access { now, master }, offset, size)`; narrow accesses use lanes.
- Interrupts are level getters (`irq()`); the chip maps them to M4 (Table 75) and M0APP
  (Table 76) inputs.
- Bus masters reach memory through `DmaBus`; the chip wraps it so DMA also reaches registers.
- Time: blocks with timing expose `next_event()` and `advance(now, ...)`; state is evaluated
  lazily and exactly (cycle counts via `sim_core::Clock`).

- Snapshots: state types are `Clone` and, with the `snapshot` feature, serde-serialisable
  (`#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]`); string
  fields in state use `sim_core::StaticStr`. New state types must keep both.

## Coverage

| block | file | modelled | not modelled |
|---|---|---|---|
| CGU, CCU1/2 | clocks.rs | PLL0USB/AUDIO (MDEC/NDEC/PDEC, fractional), PLL1 (all modes), IDIVA-E, base clocks, lock delay, FREQ_MON, branch gating, PM/wake-up, EMC divider | autoblock glitches, analogue limits (reported) |
| RGU | rgu.rs | software resets with hierarchy, M0APP/M0SUB level resets, status/ext-status | — |
| CREG | creg.rs | memory map shadows, TXEV latches, DMAMUX, CREG0/5/6 | flash/ETB/JTAG effects |
| SCU | scu.rs, pins.rs, pins_table.rs | all SFS registers, pull/repeater/EZI, PINTSEL, ENAIO, pin function table from the data sheet | drive strength/slew/glitch filter (stored) |
| GPIO, PINT, GINT | gpio.rs | ports (B/W/DIR/MASK/PIN/MPIN/SET/CLR/NOT), pad resolution, direction changes propagate, pin interrupts (edge/level), group interrupts (OR/AND, edge/level) | — |
| USART0/2/3, UART1 | uart.rs | FIFOs, fractional baud + OSR, character timing, THRE/RDA/CTI/RLS/modem interrupts, DMA requests, loopback, break, parity/baud check of received chars | auto-baud, IrDA, smart card, sync mode, RS-485 |
| SSP0/1 | ssp.rs | PL022 master with bit-rate timed frames, SSEL, slave, loopback, interrupts, DMA SREQ/BREQ | Microwire |
| GPDMA | gpdma.rs | 8 channels, priorities, bursts/singles from request lines, LLI, widths, TC/error interrupts, master-0 restriction, timing | peripheral flow control, big-endian |
| Timer0-3 | timer.rs | exact prescaled counting, match int/reset/stop, EMR, capture, counter mode, DMA requests | — |
| RIT | rit.rs | masked compare, auto-clear | — |
| SD/MMC | sdmmc.rs | DesignWare host: timed commands/responses, RTO, R1b busy, data blocks at card-clock rate, auto-stop, IDMAC (chained/ring, DSL, DU/PLDMND, TI/RI/FBE/CES), PIO FIFO with watermarks | CE-ATA, SDIO, boot mode, voltage switch, streams |
| USB0/1 | usb*.rs | see the USB section | |
| chip | chip.rs | `Lpc4350`: address decode, clock/reset distribution, DMAMUX routing, IRQ maps, `Ext` | |
| EMC | emc.rs | registers, SDRAM init command sequencing (NOP/PALL/MODE/NORMAL, self-refresh), mode-register decode from the row address, decoded SDRAM geometry (Table 430), refresh interval | static memory timing (registers kept), big-endian |
| LCD | lcd.rs | PL111 TFT: panel timing, LNBU/VCOMP/BER interrupts, all pixel formats (palette 1-8 bpp, 1:5:5:5, 5:6:5, 4:4:4, 24 bpp), byte/pixel orders, BGR, hardware cursor (32x32/64x64, clip), frames as LCDVD pin values | STN, dual panel, cursor interrupt, FIFO underflow |
| SPIFI | spifi.rs | command mode (opcode/address/intermediate/data framing, 1/2/4 lanes, POLL, output data), frame timing, INTRQ, memory mode windows | memory-mode timing/cache, DMA |
| boot ROM | bootrom.rs, bootrom_dfu.rs | HLE: boot source (OTP/pins), 96 MHz, SPIFI boot (0xFF then 0x03 reads, with/without header), USB0/USB1 DFU boot device (1FC9:000C, DFU 1.1 download, UsbDevicePort), UART boot protocol (auto-baud '?', OK/FAILED), memmap, SP/PC | EMC/SSP boot, AES/CMAC |
| I2S0/1 | i2s.rs | frame-level audio (AudioFrame), fractional MCLK, master/slave, FIFO packing, mute/stop/reset, IRQ/DMA | MCLK pin outputs |
| SCT | sct.rs | unified or split L/H counters, prescaler, bidirectional, limit/halt/stop/start, match and input-conditioned events per state, outputs + RES, captures, DMA flags | output-conditioned events, input clocks |
| I2C0/1 | i2c.rs | master state machine (status codes), bit timing, `Ext::i2c_target`; slave mode as `I2cTarget` (`chip.i2c_slave(n)`) | clock stretching, monitor, arbitration loss |
| ADC0/1 | adc.rs | software/burst conversions with timing, DONE/OVERRUN, interrupts, DMA, `Ext::adc_input_mv` | edge-triggered starts |
| WWDT | wwdt.rs | feed sequence, window, warning interrupt, time-out reset (chip reset via the board) | write sync delays |
| RTC, alarm timer | rtc.rs | calendar counting from 32.768 kHz, increment/alarm interrupts, calibration (simple), alarm down-counter | write synchronisation |
| event router | eventrouter.rs | level/edge detection, status/enable, interrupt; inputs ATIMER/RTC/WWDT/USB0/USB1/SD-MMC, board inputs via `set_event_input` | GIMA-routed, QEI, CAN, ETH inputs |
| GIMA | gima.rs | capture and SCT input muxes: pin functions, timer matches, CTOUT lines, inversion, edge/pulse | SGPIO, USART activity, I2S MWS sources |
| trace | chip.rs | `enable_trace`/`take_trace`: every register access with time (REQ-SIM-041) | |
| others | stub.rs | register store + `unimpl` note: MCPWM, QEI, DAC, C_CAN, ADCHS, SPI, SGPIO, ETHERNET, PMC, OTP, REGFILE, flash/EEPROM | |

## Sources

UM10503 chapters 2-3 (memory map), 5 (boot ROM), 8 (NVIC), 9 (event router), 10 (CREG),
12 (CGU), 13 (CCU), 14 (RGU), 16 (SCU), 18 (GPIO), 20 (GPDMA), 21 (SD/MMC), 22 (EMC), 23
(SPIFI), 28 (LCD), 29 (SCT), 31 (timers), 34 (RIT), 35-37 (alarm timer, RTC, WWDT), 39-41
(UART, SSP), 43 (I2S), 45 (I2C), 46 (ADC); data sheet Table 3 (pin functions). ARM PL022/PL080 TRMs for behaviour the UM refers to.
