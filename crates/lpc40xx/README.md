# lpc40xx

NXP LPC177x/8x (UM10470, Cortex-M3) and LPC407x/8x (UM10562, Cortex-M4) peripherals for the
Helix LT panel controller (spec 06). Depends only on `sim-core`; the board glues the armv7m core
(bus, IRQ lines, IAP PC hook) and the devices. `Lpc40xx` is `Clone` (snapshots).

## Coverage

| block | modelled | not modelled (reported when used) | source |
|---|---|---|---|
| memory map | flash, local SRAM, peripheral SRAM per part, boot ROM page (IAP entry), AHB/APB decode, bus errors for undecoded space | EMC / SPIFI memory windows, bit-band (in the core) | UM10562 §2 Tables 3-6 |
| SYSCON | PLL0/1 with feed rule and lock, CLKSRCSEL, CCLKSEL, PCLKSEL, EMC/USB dividers, PCONP gating, PBOOST/FLASHTIM checks, RSID, RSTCON0/1, EXTINT/MODE/POLAR, SCS oscillator, EMCCAL | power-down modes, BOD, CLKOUT pin | UM10562 §3, §4 Table 49 |
| IOCON | all pins of both families: type D/A/U/I/W bit masks and reset values, FUNC names, pulls, repeater, inversion, open drain, analog mode | filter/slew/hysteresis timing effects | UM10562/UM10470 §7 Tables 76-91 |
| GPIO | DIR/MASK/PIN/SET/CLR (byte/half/word), port 0/2 edge interrupts (IRQ 38) | DMA | §8 |
| UART0-4 | wire-frame line model, baud from DLL/DLM/FDR (UART4 OSR), FIFOs and triggers, IIR priorities, THRE rule, CTI, LSR errors, break, overrun, auto-baud, RS-485/modem register storage | RS-485 receive modes, auto-RTS/CTS, IrDA, smart card, synchronous mode, DMA | §17-19 |
| I2C0-2 | master transmitter/receiver with status codes, SCLH/SCLL timing, pin routing check | slave modes, monitor mode, arbitration, stretching | §22 Tables 507, 508, 511 |
| SSP0-2 | SPI master, 4-16 bit frames, FIFOs, RIS/MIS/ICR, loopback, SSEL | slave, TI/Microwire, DMA | §21 |
| Timer0-3 | prescaler, match interrupt/reset/stop (Fig 140/141 timing), EMR outputs on MAT pins, capture, counter mode | DMA requests | §24 |
| PWM0/1 | counter, shadow registers + LER, single/double edge flip-flops, waveform drive on pins, capture | PWM0/1 master sync | §26 |
| ADC | software and burst conversions (31 clocks), DR/GDR/STAT/INTEN, input voltages from the board | hardware-triggered starts, DMA | §32 |
| flash / IAP | sectors, prepare/erase/copy/blank check/compare/part ID/version/serial/re-invoke ISP, timing, flash signature | EEPROM (LPC407x) | UM10470 §37 |
| boot ROM | P2.10 / watchdog flag / checksum / CRP decision, ISP HLE over UART0 (all commands of Table 735, CRP rules, UU-encoding, echo) | the ROM code itself | UM10470 §37.3-37.7 |
| CRP | CRP1/2/3 latched at power-on, ISP restrictions, Danger reports for CRP2/CRP3/NO_ISP | JTAG lock (no debugger model) | UM10470 §37.6 |

Not modelled at all (Unimpl report, read 0): WDT, RTC, comparators, DAC, CAN, I2S, MCPWM, QEI,
SD card interface, GPDMA, Ethernet, LCD, USB, CRC, SPIFI, EMC, EEPROM.

Timing effects not modelled, with bounds: flash/peripheral wait states (0 wait states returned;
real flash accelerator: up to FLASHTIM + 1 CCLKs per line miss), I2C START/STOP length (± 1
SCL period), SSP inter-frame gaps (+ ≤ 1 SCK per frame), timer CEN clear (1 PCLK early).

Every choice the manuals leave open is in `docs/open-questions.md` under "lpc40xx".

## Use

    let mut c = lpc40xx::Lpc40xx::new(lpc40xx::Part::Lpc1774, lpc40xx::Config::default());
    c.load_flash(&image);
    c.power_on(0, false);           // RESET high: boot ROM decides after rom_boot_ps
    // board loop: core events, bus accesses, advance(ext, t), irq_lines(), pins, UART frames

See `tests/chip.rs` for boot, ISP, pad, clock and trace examples.
