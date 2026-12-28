# ADSP-21469 register fidelity audit

Scope: every ADSP-21469 I/O processor register that open-helixlt-sdk, open-helixlt-firmware and
open-helixlt-sounds reference by name in their C, assembly, Rust and linker sources (the
register-definition crate `adsp2146x-defs` itself excluded), checked in the `adsp2146x` model
against the ADSP-214xx SHARC Processor Hardware Reference (HWR): width and readable bits, reset
value, read-only and reserved bits, write-1-to-clear (W1C) and write-1-to-set (W1S) bits, and
side effects on read and write. Core registers (MODE1, IMASK, LIRPTL, ...) belong to the SHARC
core model and are not in this table. Registers reached only through computed addresses in
linked images are not covered.

Audit date 2026-11-27, model at the commit that adds this file. "Used by": `sdk` =
open-helixlt-sdk templates/dsp, `fw` = open-helixlt-firmware dsp/engine and dsp/harness,
`snd` = open-helixlt-sounds crates (sound-dsp, sound-bench).

Reserved bits: HWR A-4 allows either behaviour on read ("the last written value to these bits
or the reset value"); the model stores them or drops them per register, both conforming.

## Results

| Register | Used by | Model vs HWR | Status |
|---|---|---|---|
| SPICTL, SPICTLB | fw, sdk | reset 0x400, bits 22-0 RW except 6 (table A-115); SPIEN 1->0 flushes, W1C status kept; SPIEN/SPIMS locked while MME (16-32) | OK |
| SPIFLG, SPIFLGB | fw harness | reset 0xF80 / 0xF00, bits 11-8 and 3-0 RW (table A-119); bit 7 ISSS keeps its reset value | Open: A-115 (ISSEN) and 16-33 say bit 7 shows the SPIDS pin, table A-119 describes it as a selection; not changed (open question 10) |
| SPISTAT, SPISTATB | fw, sdk | reset 0x01; bits 0, 3, 5, 7 RO; 1, 2, 4, 6 W1C, clearing TUNF/ROVF/MME also clears SPIUNF/SPIOVF/SPIMME (table A-118) | OK; TXCOL (bit 6) is never set (write coinciding with the shift-register load not modelled) |
| TXSPI | fw, sdk | 32 bits RW, write sets TXS, read has no side effect (16-22) | OK |
| RXSPI | fw, sdk | RO, read clears RXS and may start a TIMOD=00 transfer (16-22) | OK |
| SPIBAUD | fw harness | bits 15-1 BAUDR, 25-20 STDC (table A-117) | OK |
| IISPI, IISPIB | fw, sdk | 19 bits (table 3-2); **was full width after a TCB load** | Fixed |
| IMSPI, CSPI, IMSPIB, CSPIB | fw, sdk | 16 bits (tables 3-3, 3-4) on core writes and TCB loads | Fixed (TCB loads) |
| CPSPI, CPSPIB | fw, sdk | 20 bits, PCI bit 19 (table 3-5) | OK |
| SPIDMAC, SPIDMACB | fw, sdk | bits 0-4, 7, 8 RW; 9-16 RO status computed on read (table A-116) | OK |
| SPCTL0-3 | fw, sdk | bits 25-0 RW, 31-26 DXS/DERR RO computed (table A-84); SPEN 1->0 flushes and clears DERR | OK (6-cycle flush delay not modelled) |
| SPMCTL1-3 | fw | bits 12-0, 23 RW; CHNL, DMAS, DMACHS RO (table A-86) | OK |
| SP1CS0, SP2CS0, SP3CS0 | fw | 32 bits RW, one bit per slot (A-171) | OK |
| TXSP1A | sdk | table 3-9: RW; **reads returned 0 (write-only)** | Fixed (this commit): reads return the last word written |
| RXSP0A | sdk | table 3-9: RW (for in-place expansion, 11-63); model RO, read pops the buffer | Open: core writes to a receive buffer not modelled (no user) |
| IISP2A, IISP3A | fw | 28 bits, no 0x80000 offset (table 3-2, 3-4) | OK |
| CPSP1A, CPSP1B, CPSP2A, CPSP3A | fw | 29 bits: 18-0 address, 19 PCI, 28-20 address bits 27-19 (tables 3-10, 3-12); **chain start on a write tested bits 18-0 only** | Fixed (this commit) |
| SRU_CLK0, SRU_CLK4, SRU_DAT0, SRU_DAT1, SRU_FS0 | sdk, fw | reset values bit-exact with app. B; 30-bit fields (figs. A-61..A-74) | OK |
| SRU_PIN0-4, SRU_PBEN0-3 | sdk, fw | reset values bit-exact; 28/30-bit fields (figs. A-79..A-90) | OK |
| SRU2_INPUT0, SRU2_INPUT1, SRU2_PIN0, SRU2_PBEN0 | sdk, fw | reset values bit-exact; 5-bit fields at 14:10 (the figures print "14-11", which does not decode the app. B resets) | OK |
| PCG_CTLA0, PCG_CTLA1 | sdk, fw | 32 bits RW, no reserved bits (tables A-96, A-97) | OK; a spurious "divisors changed while enabled" note for the HWR 15-21 sequence (enable and divisor in one CTLx0 write) removed (this commit) |
| LCTL0, LCTL1 | fw | bits 3-0, 12-6 RW (table A-31); **LEN 1->0 kept the latched LSTAT bits**; chains started only on the LDEN edge | Fixed (LSTAT cleared on disable; chain start on a CPLB write, HWR 3-35) |
| LSTAT0, LSTAT1 | fw | RO; bits 4-0 read-to-clear, FFST 6:5, LPBS 8 (table A-32) | OK (LERR, bit 7, not modelled) |
| IILB0/1, IMLB0/1, CLB0/1 | fw | 19 / 16 / 16 bits (tables 3-2..3-4) | OK (TCB loads fixed) |
| EPCTL | snd | reset 0xF0, bits 21-12 and 10-0 RW (table A-9) | OK |
| DMAC0 (EP) | snd | RW bits 0-4, 7-9, 12; DFLSH W1S; DMAS/CHS/DIRS computed (table A-10) | OK (DFS, TLS, WBS, EXTS read 0) |
| CPEP0 | snd | 21 bits: address, PCI 19, CPDR 20 (tables 3-10, 3-13) | OK |
| DDR2CTL0 | snd | reset 0x18000018; RW1S bits self-clearing (A-40); **DDR2PSS read 1 until power-up ended**; **reset by a running reset** | Fixed: DDR2PSS clears at once (progress in DDR2STAT0); DDR2CTL0-5, DDR2RRC, DDR2STAT0 survive a running reset (table 24-1) |
| PMCTL | sdk, fw, snd | DIVEN W1S, CRAT RO, PLLM reset from CLK_CFG (table A-3); hardware reset only (table 24-1) | OK |

Also changed because the same rules apply to registers outside the list:

- FIR/IIR accelerator DMA parameter registers had 32-bit masks; now index/base 19, modify and
  count 16, chain pointer 20 bits (tables 3-2..3-6), and FIR/IIR TCB loads keep those widths.
- PMCTL1 is now reset by a hardware reset only, like PMCTL (table 24-1, power management).
- UART DMA chains start on a chain pointer write with chaining enabled (HWR 3-35).

## Code that relied on a mismatch

- 19-bit index registers after a TCB load: SDK `templates/dsp/ohl/ohl_dma.c` and the
  DSP engine of `open-helixlt-firmware` were written against the old full-width readback.
- TXSPxA readback, CPSPxy start check, LSTAT clear on disable, DDR2PSS: no reference in the
  three repositories depends on the old behaviour (grep of the sources; sound-bench waits for
  DDR2 power-up through `ddr2_ready()`, which reads DDR2STAT0).

## Not modelled (no user found)

SPISTAT.TXCOL, LSTAT.LERR, EP DMAC DFS/TLS/WBS/EXTS, core writes to RXSPxA/B, the 6-cycle SPORT
buffer flush and the "hang indefinitely" core stall on an inactive SPORT buffer (11-45).
