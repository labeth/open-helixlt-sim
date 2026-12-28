# Register audit: LPC4350 host and LPC177x/407x panel models

Every peripheral register that our own code (`open-helixlt-sdk` PACs/HALs/BSP/templates and
`open-helixlt-firmware/host`) reads or writes, compared with the model and the user manual:
implemented width and readable bits, reset value, read-only and reserved bits, write-1-to-clear,
read side effects, and pad effects (mux, pull resistors, input buffer). The point is to find model
behaviour our code could silently depend on.

Sources: UM10503 (LPC43xx), UM10562 (LPC407x/8x), UM10470 (LPC178x/7x), LPC4350 data sheet
Table 3. "Used by" names the SDK module (`hal43::` = `lpc43xx-hal`, `hal40::` = `lpc40xx-hal`,
`bsp::` = `helixlt-bsp`) or the firmware (`fw`).

Status: **ok** = model matches the manual for everything our code relies on; **fixed** = the
model was changed by this audit (test named); **note** = matches, but our code has a problem the
model already shows (reported to its owner); **open** = cannot be settled from the manual, see
`docs/open-questions.md`.

## LPC4350 host

| Register(s) | Used by | Model vs manual | Status |
|---|---|---|---|
| SSPn CR0 / CR1 | hal43::ssp | CR0 16 bits, CR1 4 bits; FIFOs kept over SSE = 0 (PL022) | ok |
| SSPn DR | hal43::ssp | TX masked to DSS; RX right-justified; read pops; FIFO 8 | ok |
| SSPn SR | hal43::ssp | RO; TFE/TNF/RNE/RFF/BSY from FIFO and shifter; reset 0x3 | ok |
| SSPn CPSR | hal43::ssp | stored bit 0 written by software; manual: "bit 0 always reads as 0" (§41.6.5) | fixed (`ssp::cpsr_bit0_reads_zero`) |
| SSPn IMSC / RIS / MIS / ICR | hal43::ssp (ROR via RIS/ICR) | RIS RO, reset 0x8 (TXRIS); ICR WO W1C for ROR/RT | ok |
| SSPn DMACR | hal43::ssp | 2 bits; SREQ/BREQ per PL022 | ok |
| SSP pads (SCK, MOSI, MISO, SSEL) | bsp pins, hal43::ssp | the link to the DSP was made at peripheral level: frames reached the peer and MISO came back with no pin muxed and EZI = 0 on MISO. Table 188: input buffer must be enabled for receiving | fixed (`chip::ssp_needs_muxed_pins_and_ezi_on_miso`, `ssp::unrouted_pins`) |
| GPDMA CONFIG | hal43::gpdma | E/M0/M1; big-endian reported | ok |
| GPDMA INTTCCLEAR / INTERRCLR / RAWINTTCSTAT / RAWINTERRSTAT / ENBLDCHNS | hal43::gpdma | WO W1C / RO, 8 bits | ok |
| GPDMA CSRCADDR / CDESTADDR | hal43::gpdma | advance per item; read gives progress | ok |
| GPDMA CLLI | hal43::gpdma | bit 1 reserved (Table 345): masked on register write but kept when loaded from a linked-list item | fixed (`gpdma::clli_reserved_bit_reads_zero`) |
| GPDMA CCONTROL | hal43::gpdma | TRANSFERSIZE counts down, reloaded from LLI; I bit gates TC | ok |
| GPDMA CCONFIG | hal43::gpdma (stop = RMW of E) | 19 bits; A (bit 17) RO, reads 0 (bursts atomic); E cleared at end of list and on error | ok |
| I2S0 DAO / DAI | hal43::i2s | 16 / 15 bits, reset 0x87E1 / 0x07E1, RESET flushes FIFO, STOP/RESET hold | ok |
| I2S0 TXFIFO / RXFIFO | hal43::i2s | WO / RO, 8 words, packing per §43.7.2 | ok |
| I2S0 STATE | hal43::i2s | RO; IRQ, DMAREQ1/2, RX_LEVEL 11:8, TX_LEVEL 19:16 | ok |
| I2S0 DMA1 / DMA2 / IRQ | hal43::i2s | mask 0xF0F03 | ok |
| I2S0 TXRATE / RXRATE / TXBITRATE / RXBITRATE / TXMODE / RXMODE | hal43::i2s | 16 / 16 / 6 / 6 / 4 / 4 bits | ok |
| I2S0 pads (RX_SCK, RX_WS, RX_SDA, TX_SDA) | bsp pins | slave frames were accepted and answered with no pins muxed | fixed (`chip::i2s_slave_needs_muxed_pins`) |
| USART0/UART1/USART2 RBR/THR/DLL/DLM/IER/FCR/LCR/LSR/FDR | hal43::uart, bsp console/panel/MIDI | IIR read clears THRE int; LSR read clears OE and top PE/FE/BI; FCR WO; FDR reset 0x10; TER reset 0x01 (USART) / 0x80 (UART1) | ok |
| UART pads (Un_TXD, Un_RXD) | bsp pins | characters left and arrived with no pin muxed / RXD without EZI | fixed (`chip::uart_needs_muxed_pins`); USART2/3 exempt on the board (no spec pins) |
| TIMER0/3 TCR / PR / MCR / CTCR / TC | hal43::timer | CRST holds TC/PC at 0 while set; MCR 12, CTCR 4 bits | ok |
| ADC0 CR | hal43::adc | mask 0x0F2F_FFFF (bits 20, 22, 23, 28..31 reserved); CR write clears GDR DONE | ok |
| ADC0 DRn | hal43::adc | RO; DONE/OVERRUN cleared by reading DRn (Table 1112) | ok |
| ADC0 analog inputs (ENAIO0) | hal43::adc channels 7, 2, 5 | model samples the channel without looking at ENAIO0 | open (which channels are on dedicated pins needs the data sheet ADC pin table) |
| SCU SFS (normal / high-drive) | hal43::scu, bsp pins | masks 0xFF / 0x3DF (bit 5 reserved on high-drive); reset 0 (pull-up on, EZI off); GPIO reads through EZI | ok |
| GPIO DIR / SET / CLR / NOT / PIN | hal43::gpio | SET reads the output latch, CLR/NOT WO; PIN through EZI and mux (output pins with EZI = 0 read 0) | note: `hal43::gpio::Output::is_set_high` reads PIN, which is 0 for outputs set up with EZI = 0 (all board outputs) |
| CGU XTAL_OSC_CTRL | hal43::clocks (RMW) | reset 0x5; ENABLE active low | ok |
| CGU PLL1_CTRL / PLL1_STAT | hal43::clocks | STAT LOCK after lock time; lock restarts on divider change; register stores all 32 bits (reserved bits read back as written) | ok (our code never reads reserved bits back) |
| CGU PLL0USB_CTRL / MDIV / NP_DIV / STAT | hal43::usb | CLKEN gates output; decode per §12.7.4.3 | ok |
| CGU IDIVA_CTRL, BASE_x_CLK | hal43::clocks, hal43::usb | PD / AUTOBLOCK / CLK_SEL decoded; reserved bits stored | ok |
| CCU1/CCU2 CLK_x_CFG / CLK_x_STAT | hal43::clocks::enable_branch, bsp | CFG 3 bits (EMCDIV 0xE7); STAT RO, RUN = effective state; reset all running | ok |
| CREG0 (USB0PHY) | hal43::usb (RMW) | reserved bit 4 and 31:18 masked; reset 0x0F2C | ok |
| CREG M0APPMEMMAP | hal43::reset | bits 31:12; reset 0x2000_0000 | ok |
| CREG M4TXEVENT / M0APPTXEVENT | hal43::reset | write 0 clears the latch, 1 no effect | ok |
| RGU RESET_CTRL1 (M0APP_RST) | hal43::reset, fw | WO; M0APP held while the bit is 1 (not self-clearing) | ok |
| USB0 USBCMD | hal43::usb | RST self-clears; SUTW cleared by a setup; ATDTW cleared on a dTD add hazard; ITC reset 8 | ok |
| USB0 USBSTS / ENDPTSETUPSTAT / ENDPTCOMPLETE | hal43::usb | W1C | ok |
| USB0 USBMODE / ENDPOINTLISTADDR / USBINTR / DEVICEADDR | hal43::usb | CM write-once; list address bits 31:11; USBADRA staging | ok |
| USB0 PORTSC1 | hal43::usb (RMW with PFSC) | device mode: only FPR/PIC/PTC/PHCD/PFSC writable | ok |
| USB0 ENDPTPRIME / ENDPTFLUSH / ENDPTSTAT | hal43::usb | prime reads 1 until taken; flush self-clears; STAT RO | ok |
| USB0 ENDPTCTRL0..5 | hal43::usb (RMW) | TXR/RXR read 0 (RMW does not re-reset toggles); EP0 RXE/TXE read 1, type control | ok |
| SDMMC CTRL / CMD / RINTSTS / STATUS / BLKSIZ / BYTCNT / CLKDIV / CLKENA / CLKSRC / CTYPE / TMOUT / INTMASK / PWREN / RESPn / DATA | hal43::sdmmc | CTRL reset bits self-clear; CMD start_cmd clears when taken, HLE on a second command; RINTSTS W1C; STATUS RO | ok |
| LCD TIMH / TIMV / POL / LE / UPBASE / CTRL / INTMSK / INTRAW / INTCLR / PAL / CRSR | hal43::lcd | UPBASE bits 2:0 read 0; TIMH bits 1:0 0; CTRL 0x1_3FFF; INTCLR WO; INTRAW RO | ok |

## LPC177x/407x panel

| Register(s) | Used by | Model vs manual | Status |
|---|---|---|---|
| SCS / CLKSRCSEL / PLL0CFG / PLL0CON / PLL0FEED / PLL0STAT | hal40::clocks | feed sequence with no other SYSCON access between (§3.3.3.x); PLOCK bit 10 after lock; OSCSTAT RO | ok |
| CCLKSEL / PCLKSEL / USBCLKSEL / EMCCLKSEL | hal40::clocks (RMW) | masked to implemented bits | ok |
| PCONP | hal40::clocks (RMW) | stored as written (reserved bits read back) | ok (our code ORs known bits only) |
| IOCON type D/A/U/I/W | hal40::iocon, bsp panel_pins | per-type masks, reset values per tables; ADMODE = 0 disconnects the digital input; type A bit 5 reserved | ok |
| GPIO DIR / SET / CLR / PIN / MASK | hal40::gpio | MASK hides PIN read bits and guards writes; SET reads latch; CLR WO | ok |
| UART0 RBR/THR/DLL/DLM/IER/FCR/LCR/LSR/FDR | hal40::uart | 16550 semantics as on the host; pads checked (U0_TXD/U0_RXD) | ok |
| I2C0 CONSET / CONCLR / STAT / DAT / SCLH / SCLL | hal40::i2c | CONSET read 0x7C bits; STO cleared when the stop is sent; CONCLR WO (read reported); STAT reset 0xF8; SDA/SCL pads checked | ok |
| PWM1 PR / MCR / MR0..6 / PCR / LER / TCR / TC | hal40::pwm | shadow MRs latched by LER at a Match 0 event in PWM mode; MR0 resets TC only with MCR.PWMMR0R | note: hal40::pwm sets MCR = 0 (spec 06 §6, UNVERIFIED), so TC does not restart at MR0; the model shows the same, no mismatch |

## Findings for our own code

- Host: no SDK or firmware code was found that depends on a model mismatch. The pad checks added
  here pass with the BSP pin table: every SSP, I2S and UART signal our code uses is muxed with
  the right MODE (data sheet Table 3) and inputs have EZI = 1.
- `hal43::gpio::Output::is_set_high` / `is_set_low` read the PIN register; the board's outputs
  are set up with EZI = 0, so on the hardware (and in the model) they always read low. Reading
  the SET register (output latch) gives the driven level, as `hal40::gpio` already does.
- Console output (USART2) appears in the simulator only because the board connects USART2 with
  no pins; on the unit the console needs pins the specs do not name (spec 02 §8.8).
