# Open questions

One section per crate; each item: question, source page, the choice the code makes.

## adsp2146x

Page numbers are HWR (ADSP-214xx Hardware Reference rev 1.1) unless noted. Each entry: the
question, then the model's choice.

1. **SPCTLN5 address** (B-6): listed at 0x819, which is also SPERRCTL5. The SPORT pattern
   (SPCTLN4 0x81A, SPCTLN6 0x481A, SPCTLN7 0x481B) gives 0x81B. Model: 0x81B.
2. **PICR selection code 0x2** (A-14, table A-6): named "GPTMR1I, GP Timer 0"; code 0xA is also
   "GPTMR1I, GP Timer 1". Model: 0x2 = timer 0, 0xA = timer 1.
3. **Number of general-purpose timers**: HWR ch. 17 ("Timer1-0"), app. B and DS p. 9 give two.
   Model: 2.
4. **DPI interrupt bit positions** (A-19 fig. A-9 vs table 2-2): the table says "DPI_INT2,0
   UARTRX/TX, DPI_INT4 TWI"; the figure lists UART0_TX, UART0_RX, TWI then DPI_05..07. Model:
   TX = bit 0, RX = bit 2, TWI = bit 4, MISCB0..8 = bits 5..13.
5. **DAI/DPI SIC latching when masked** (2-9): not stated whether an edge with its mask bit
   clear is latched. Model: only unmasked edges latch. The DAI rising-edge detector sees the
   masked input, so setting a DAI_IMASK_RE bit while that input is already high latches it.
   Without that, firmware that unmasks the S/PDIF receiver LOCK interrupt after the receiver
   has locked would never see it.
6. **TWII / UARTRXI in the DPI latch** (2-11: "acknowledge occurs in these peripheral's latch
   register"). Model: their DPI_IRPTL bits follow the masked request level and are not cleared
   by reading DPI_IRPTL.
7. **DAI_IRPTL_PRI changed while bits are latched**: not specified. Model: pending bits stay in
   the latch they were captured in.
8. **Internal DMA index register width** (3-4, 3-28): 19 bits with a 0x80000 offset; the boot
   tables (24-16) list IISPI = 0x92000. Model: stores bits 18-0, the address used is
   0x80000 | II, so IISPI reads 0x12000 after boot. Readback unverified.
9. **SPI SGN without PACKEN** (A-225): SGN is documented only with packing. Model: sign-extends
   a received 8/16-bit word to 32 bits.
10. **SPIFLG.ISSS (bit 7)** (A-233): "service selection" (reset 1 for SPI, 0 for SPIB) vs 16-31
    "reflects the state of the input pin". Model: RO, keeps the reset value.
11. **SPI master word-to-word gap**: A-225 (SMLS = 0) says 2.5 SPICLK; 16-18 gives
    T4 = 1.5 SPICLK + T3 with T3 = 0.5 SPICLK. Model: 2 SPICLK, or 1.5 + STDC SPICLK with
    WTWDEN; none with SMLS.
12. **SRU2_INPUT field positions** (A-210..A-212): SPI_DS_I printed as bits 14-11; FLAG4_I
    printed twice. The reset value 0x00021462 only fits 5-bit fields at 0/5/10/15/20/25.
    Model: 5-bit fields; SRU2_INPUT1 bits 19-15 and SRU2_INPUT2 bits 14-10 reserved (stored).
13. **SRU_CLK4 bits 14-10** (A-128): no signal named. Model: reserved, stored.
14. **Group D code 0x51** (A-141): printed "1011001 (0x51) PCG_CLKD_O" (and 0x52 as 1011010);
    binary and hex disagree. Model: hex (0x50..0x53 = CLKC, CLKD, FSC, FSD).
15. **Reserved SRU source codes**: behaviour not specified. Model: reported as unimplemented,
    read as LOW.
16. **PMCTL EPCKR reset value** (A-10): not given. Model: 000.
17. **ROMID** (B-1, 0x20FF): "hardware dependent". Model: reads 0.
18. **MLB on ADSP-21469**: DS table 7: automotive models only. Model: MLB registers are
    storage stubs that report use.
19. **SPI master boot** (24-13..24-14): the read command and 0xA5 check are a hardware
    sequence that the manual does not describe at register level. Model, at reset with the
    presets:
    - The device on SPI_FLG0 gets the wire word 0x03000000 (32 bits).
    - Then 8 bits are read. If they are not 0xA5, the boot is aborted.
    - Then the SPI DMA of 0x180 words is armed.
    - The header exchanges are stamped 32 and 40 bit times after reset, but the DMA's first
      word starts at reset itself. The words arrive at the peer in the right order, but the
      header's time is not added to the DMA timing.
20. **SPI word bit order towards board devices**: `sim_core::signal::SpiPeer::exchange` does
    not define the bit order of `mosi`. Model: wire order (bit `bits-1` is the first bit on
    the wire), `SpiMode::lsb_first` reports the SHARC's MSBF setting.
21. **8-to-16 packing byte order** (16-22: "0xXXLMXXJK sends 0xJK then 0xLM"): the second
    byte comes from bits 23-16 of the transmit word, the received pair is packed as
    (second << 16) | first. Model: as printed.
22. **Timer PWM_OUT invalid period/width** (17-8 "the timer sets both the TIMxOVF and the
    TIMIRQx bits" vs 17-15 "with the IRQEN bit cleared, the timer does not set its interrupt
    latch"). Model: TIMxOVF always, TIMxIRQ only with IRQEN.
23. **TMSTAT.TIMxOVF clearing** (table A-140 marks it RO; 17-12 "TIMxIRQ and TIMxOVF bits are
    sticky bits, and programs must explicitly clear them"). Model: W1C like TIMxIRQ.
24. **Timer counter rate and capture values** (17-11 "count register (= TMxCNT ÷ 2)", fig.
    17-6): Model: PWM_OUT TMxCNT counts at PCLK/2 (register units); WDTH_CAP counts PCLK from
    1 at the leading edge and stores count/2 in TMxW/TMxPRD (a 200-PCLK pulse reads 100).
25. **EP DMA WRBEN write-back target** (4-132: "writes ... the current index address + 1 into
    the TCB memory which is the start address for the next TCB"). Model: at the end of a
    chained block the post-modified EIEP is written into the EIEP slot (CP-3) of the next TCB
    before it is loaded.
26. **EP DMA transfer time** (DDR2 now per question 57): the manual gives bus bandwidths (3-49), not per-word timing.
    Model: DDR2 and internal-to-internal one 32-bit word per PCLK; AMI 4 byte accesses of
    (WS + 1 + HC) external-port clocks per word. Arbitration (EPCTL EPBR/DMAPR/FRZ*) not
    modelled.
27. **DDR2 power-up timing** (4-86 "around 1340 DDR2 cycles"): Model: DDR2STAT0.DDR2PUA for
    680 DDR2 clocks, then DDR2DLLCAL for 660 clocks per DDR2 bank assigned in EPCTL; the DLL
    locks immediately after reset (DLLxSTAT0.DLL_LOCKED reads 1, 9 CCLK after a RESETDLL).
28. **MTMCTL status bit positions** (fig. A-31 shows MTMDMA0ACT "memory write DMA status" and
    MTMDMA1ACT "memory read DMA status" in bits 31-16 without numbers). Model: MTMDMA1ACT =
    bit 16, MTMDMA0ACT = bit 17; MTM counts are in 32-bit words.
29. **SPORT default interrupt routing**: table 11-12 lists SP0I = P7I, SP2I = P8I, SP4I = P9I;
    table A-6 and the PICR reset values give SP0I = P6I, SP2I = P7I, SP4I = P8I (EPDM0I = P9I).
    Model: the register reset values (table A-6).
30. **SPCTL.LSBF in I2S/left-justified mode** (A-84: "internally set" vs appendix C "MSB
    first"). Model: I2S/left-justified data MSB first.
31. **SPORT frame-level timing**: a receive word enters the buffer at its last bit, a transmit
    word leaves the buffer at its slot start (shifter load); the HWR's "second PCLK after the
    last bit" interrupt delay (11-54) and the 2-cycle control effect latency are not added.
    The I2S master's first half frame is the high (right) segment (11-21); with L_FIRST
    selecting left, that first segment stays idle.
32. **SPMCTLx DMA status bits 26-27, 30-31** ("compatible to legacy programming model"):
    Model: they show the paired SPORT's (n xor 1) channel status, bits 24-25/28-29 the own.
33. **Slave SPORT enabled during a frame** (11-58 FSED, external FS): Model: the first frame
    processed starts at the first frame sync at least 3 SCLK after enabling. If the board declares the
    length of the frame sync ([`ClockForm`]) and FSED is 0, a multichannel SPORT that is enabled within
    an active frame sync starts at the next bit and every later frame stays shifted by that much. The
    manual says only that it then "behaves similar to previous SHARCs"; that the shift stays is the
    dearer reading, and it is meant for frames that their slots fill.
34. **PCG phase direction** (15-9: "if the phase shift is 1, the frame sync output transitions
    one input clock period ahead of the clock transition"; the I2S example uses phase =
    CLKDIV/2 to put FS edges on SCLK falling edges). Model: FS rising edges at
    t0 - phase + m x FSxDIV input clocks, t0 = enable + 3 input clocks (15-19).
35. **UART0MODE reset value** (app. B: 0x1 = UARTPACK set, UARTPST = 00 "TX low"; table
    A-122: UARTPST 01 "three-stated (default)"). Model: 0x20 (no packing, TX three-stated).
36. **UART0RBRSH address**: not listed in app. B (the IIR/LSR shadows are 0x3C09/0x3C0A).
    Model: 0x3C08.
37. **UART receive errors at frame level**: a character whose bit period differs from the
    receiver's by more than half a bit over the frame is a framing error; parity is checked
    against the sender's parity bit; a break is an all-zero character with framing error.
38. **FIR accelerator summation order** (7-35: four MACs on every fourth tap, then "adds the
    four MAC outputs together to the previous partial sum"). Model: MAC k accumulates taps
    k, k+4, ... in order, the first product initializing it; result ((MAC0 + MAC1) + (MAC2 +
    MAC3)) + partial, partial = +0 in the first iteration. Each operation is exact IEEE
    single precision rounded once; subnormals are kept (gradual underflow) and NaN results
    are the default quiet NaN 0x7FC00000.
39. **FIR_RND/IIR_RND modes 100 "round to nearest up" and 101 "round away from zero"**:
    Model: 100 = nearest with ties away from zero; 101 = directed, magnitude up.
40. **IIR biquad operation order** (fig. 7-10, one MAC): Model: y = A0 x + D2;
    D2' = (A1 x + B1 y) + D1; D1' = A2 x + B2 y. 40-bit mode uses the same rules with a
    31-bit fraction.
41. **FIR/IIR MACSTAT clearing** (7-48: "cleared only when the register is read and the
    previous set of MAC operations resulted in a non-zero/valid output"). Model: a read
    returns the sticky bits and leaves set those raised by the last channel's operations.
42. **FIR/IIR timing**: outputs and the TCB write back appear in memory at the end of the
    channel time given by the throughput formulas (7-50 with its decimation term, 7-74). The
    published errata of the HWR (NR003851E, DOC-1709) correct the IIR: the round of C channels
    is 7 PCLK shorter, and the coefficient pass takes 18 + 14 x biquads PCLK per channel for an
    odd and 17 + 14 x biquads for an even number of biquads. Not specified: at which channel the
    7 PCLK are saved (Model: the last) and the coefficient pass in 40-bit mode (Model: twice the
    14 per biquad, as each value is two words, 7-67).
    Specified but not modelled: the time of saving the biquad states with IIR_SS (7-68); here
    they are in memory at once.
    Specified but not modelled: a FIR of more than 1024 taps writes the sums of each pass into the
    output buffer and reads them back for the next (7-33, 7-45). Here the buffer changes once, at
    the end, so software that takes a changed output for a finished one passes here and is wrong.
    The words of the further passes do count for the bus and the blocks. That each pass fetches the
    inputs of the window again follows from figure 7-5; no count of words is printed.
    Not specified: the time of such a filter, as 7-50 gives it for up to 1024 taps. Model: the same
    formula.
    Clearing FIR_EN or IIR_EN during a run: the manual does not say whether the run ends at once,
    completes a write under way or goes on to its end. It says so only of the IIR's save state,
    which completes (7-68); that a DMA ends with its enable bit holds without chaining (3-31),
    and the accelerators are chained. Model: the run ends at once and its results are dropped.
    To measure on a unit: stop a run at different times, then look whether its output buffer,
    II and OI change afterwards. Until then software lets a run finish before it reuses the memory.
43. **ASRC transfer function**: the 64-tap, 2^20-phase coefficient ROM and servo loop are not
    published (13-5..13-8). Model: Blackman-windowed sinc interpolation (64 taps, cutoff
    0.45 x min(fsin, fsout)) at the output frame time minus 48 input periods (13-10 group
    delay), unity DC gain; outputs match silicon in rate, delay and level, not in low bits.
    MUTE_OUT clears 4096 input frames after enabling; SRCRATx.RATIO = fsout/fsin in 4.11.
44. **IDP DAI interrupt bits 9-8** (table 2-2: "IDP Buffer, 2 channels"): only
    IDP_FIFO_GTN_INT (bit 8) is named. Model: bit 9 = FIFO overflow (SRU_OVFx set), level,
    cleared by IDP_CLROVR. IDP words of a frame enter the FIFO at the frame end (left first).
45. **S/PDIF at frame level**: biphase-mark coding and the receiver's PLL are not simulated.
    Board frames carry two 32-bit subframes (audio 31-8, block start 3, V 2, U 1, C 0); the
    receiver locks as soon as a stream is declared on its pin; the DIR's DAI interrupts
    (DAI_INT_7-0) are not raised. DIR_CLK_O = 64 fs, DIR_TDMCLK_O = 512 fs (14-15).
46. **SPORT chain pointers to internal TCBs** (tables 3-10, 3-12): CPSPx bits 28-20 hold
    external address bits 27-19. Model: with that field zero the TCB is internal and the
    0x80000 offset of all IOP chain pointers applies (3-12), like the other DMA channels.
47. **SPEN with MCE** (table 11-8 vs 11-9): Model: SPEN_x is ignored when MCEx is set (bit 0
    and 24 are "reserved" in multichannel/packed mode).
48. **FFT butterfly arithmetic** (7-3: four multipliers, six adders; twiddles Re, Im, -Im,
    Re): Model: t = (br Re + bi Im, br (-Im) + bi Re), a' = a + t, b' = a - t, each operation
    IEEE single precision rounded to nearest; bit-reversed input, natural-order output;
    FFT_DENORM flags subnormal operands/results, FFT_OVR infinities, FFT_NAN invalid ones.
    The FFT DMA moves 32-bit words and steps the index by IM per word. In the large-FFT
    recipe (7-25, 7-26: modify 2H or 2V over a circular buffer of 2N - 1, plus a count-1 TCB),
    the vertical and horizontal streams are a block's reals followed by its imaginaries, and
    the special buffer holds Re/Im pairs. A-75 instead says packing is "always set" above 256
    points, which contradicts the recipe. Model: the recipe. A job starts once it is started
    (EN|START|DMAEN) and both chain pointers are non-zero, whichever comes last (7-22 sets
    START before the DMAs). A program that waits for an unchained coefficient DMA before
    writing CPOFFT would therefore wait forever. Results become visible in memory at the end
    of the frame time.
49. **AMI boot wake-up interrupt** (24-8..24-11 give the AMICTL1/EPCTL/DMAC0 presets but not
    which interrupt ends the boot DMA; the link boot maps P1I to LP0I, 24-21). Model: P1I is
    mapped to EPDM0I at an AMI-boot reset so the idling core wakes on the kernel DMA.
50. **DMA arbitration details** (3-37..3-43, 3-49). The manual gives the priority order and the
    per-bus bandwidths, but not cycle-level grant timing. Model:
    - Transfers are slots on IOD0, IOD1 and the external port bus.
    - A higher priority request is placed over lower priority slots that were already granted;
      those slots are not moved.
    - The rotating link-port and MLB groups are treated as fixed.
    - Freezing (FRZDMA/FRZCR/FRZSP) is not modelled.
    - ACC and FFT words: the TCB, the coefficients and the delay line of a FIR channel come in one
      burst at its start (7-42, 7-50), all others are spread evenly over the rest of the job.
    - Wait of an accelerator: it is the last in the order (table 3-29), and the manual gives its
      times without other DMA. Model, an upper bound: a job ends later by the whole time that other
      groups held IOD0 during it, although a FIR channel fetches only one input per output after its
      start and could go on computing.
    - Wait of the core: PGR 7-20 says that an instruction with a block conflict takes "two or three"
      cycles, and 7-21 that I/O wins and asks at most once in two core cycles. Model: a DMA word holds
      its block for both of these cycles, and each data access of the core that meets it costs one more
      cycle, two for a word at most: the I/O holds the block no longer than that. To measure on a unit: a
      loop of loads from one block, with and without a FIR run in that block.
    - Not modelled: a DMA word in the block that code is fetched from also delays the fetch (PGR 4-110).
    - `--no-accelerator-waits` turns both waits of the accelerators off, to compare the figures.
    - A SPORT RX word that finds two writes still pending sets DERR, but its data is still
      written; it is not dropped.
51. **SPIF after disabling the SPI**: reset value 0x01 (A-226). The manual does not say what SPIF
    reads after SPIEN is cleared in the middle of a word, for example right after an SPI boot.
    Model: clearing SPIEN sets SPIF again, so the port reads idle as it does at reset.
52. **EP tap-list addressing** (4-133..4-142). Table 4-28 and table 4-29 write the address of a
    tap's first word as EIEP + TL + EMEP x 1, but figure 4-28 puts that word at EIEP + TL.
    Model: the figure, so word j of a tap (counting from 0) is at EIEP + TL + EMEP x j.
    For delay-line reads, the text says reads index from the write pointer, and figure 4-33
    labels RIEP as the internal destination. Model: external reads at EIEP (after the writes)
    + TL + RMEP x j, stored at RIEP, which advances by IMEP.
    The manual does not say whether TPEP and TCEP advance per tap. Model: TPEP increments and
    TCEP decrements per tap, and ICEP reloads to the block size for each tap.
    The TCB word order follows tables 3-25..3-27, read in ascending order up to CP, where CP
    points at the top word (IIEP), as for the other EP TCBs (open question 25).
53. **PWM period and on-times** (8-5..8-16).
    - The period formulas on 8-5 contradict the surrounding text and the worked example.
      Model, from the example and 8-16: center-aligned Ts = 2 x PWMPERIOD x tPCLK,
      edge-aligned Ts = PWMPERIOD x tPCLK.
    - Center-aligned on-time per half period: P/2 + duty - DT for both outputs of a paired
      pair, with the low side using -duty. Dead time is not applied to non-paired outputs.
    - Edge-aligned: high side ceil(P/2) + duty; the paired low side is the rest of the period
      minus 2 DT.
    - The PWMGSTAT bit is set at the boundary itself, not 1 PCLK after it.
    - Not modelled: emergency dead time, PWMDBG (reads 0), the AMI address pins, and the
      polarity applied to pins.
54. **PDAP**: IDP_PDAP_EN takes over IDP channel 0. The model does not require IDP_EN0 in
    IDP_CTL1, only IDP_EN.
    - The clock comes from IDP0_CLK_I and the hold input from IDP0_FS_I (figure 12-2).
    - Words go to the FIFO as packed; table 12-8's channel bits do not apply.
    - With IDP_PP_SELECT (AMI_ADDR pins), no clock source is modelled, and this is reported.
    - PDAP_STRB_O (a 2 PCLK pulse per word) is not driven.
55. **S/PDIF receiver interrupts** (14-19, figure A-8). The interrupt bits are 0 VALID,
    1 LOCK, 2 NOSTREAM, 3 CRCERROR, 4 NOAUDIO, 5 EMPHASIS, 6 ERROR and 7 STATCNG. Figure A-8
    gives no bit numbers; its right column is read top-down as bits 0-7, like the DPI figure
    A-9 (UART0_TX_INT = bit 0), with the left column as bits 15-8 (the IDP sources).
    - VALID, LOCK, NOSTREAM and EMPHASIS are levels. STATCNG (bytes 0-4 changed since the
      previous block) and CRCERROR are pulses at the block start.
    - Lock comes after one channel-status block (192 frames, 4 ms at 48 kHz) of a declared
      stream on the receiver's current input pin. The real PLL lock time is not given.
    - CRCC is x^8+x^4+x^3+x^2+1, preset to ones, over bytes 0-22 in transmission order. The bit
      order in which byte 23 carries it is UNVERIFIED.
    - Emphasis is read from IEC 60958 byte 0: consumer bits 5-3 non-zero, or professional bits
      4-2 above 001.
    - NOAUDIO (SMPTE 337M detection) and ERROR (parity or biphase) never occur at frame level.
56. **Two SPI slave ports on one set of pins**: SRU2 can route SPIB's CLK, MOSI and DS inputs
    from the same DPI pins as SPI's (A-210).
    - Model: a board transfer on the SPI pins (`spi_slave_xfer`) reaches every port whose clock
      and MOSI inputs trace to the same sources. DS follows the SRU per port.
    - MISO is taken from the port whose MISO output drives a DPI pin buffer; if that cannot be
      decided, from the addressed port.
    - The manual does not discuss two ports driving one MISO line.
57. **DDR2 access timing**: the manual gives register fields and throughput measurements
    (tables 4-32, 4-34, 4-35, 4-37; read-optimisation examples 4-149..4-152), not a cycle
    model. Model, in DDR2 clocks per 32-bit word:
    - Core read issued back to back (in the instruction right after the previous read's data
      returned, no other DDR2 access in between, same row; "any cycle between consecutive
      reads ... results in non-sequential reads", 4-101): 1 when DDR2OPT predicts it (last
      address + DDR2MODIFY) or when it is the second word of the previous read's BL = 4 burst
      (aligned pair); otherwise CL + AL + 6, + 1 with DDR2OPT on (a wrong prediction).
    - Interrupted core read (any cycle in between): CL + AL + 6.5, + 0.5 with DDR2OPT on.
      The half clocks are fitted to Listings 4-9 and 4-12 (a NOP between the reads), not
      derived from a command-level timing; the manual's own figures for the CL = 3 case
      (4-101: 9220 non-sequential, 10262 interrupted with DDR2OPT, labelled core cycles but
      matching DDR2 clocks) differ from this rule by up to 5 %.
    - The core is held for a DDR2 data read or write less its instruction's own cycle (one
      instruction per access gives 1 DDR2 clock per sequential word: Listing 4-8, Listing
      4-4 "2088 core cycles", table 4-35), and so is an instruction fetch (1.5 clocks per
      sequential ISA instruction and CL + 8 per non-sequential one, table 4-37), once per
      instruction: a data access of an instruction fetched from DDR2 waits for the fetch to
      leave the port and gets no second overlap (no HWR figure for that case).
    - Listings 4-8..4-13 (1024 reads, CL 4, tRCD 4, tRP 4) run on the board model within
      5 % (adsp2146x `ddr2_read_optimisation_listings`, board
      `ddr2_read_optimisation_listings_on_the_core`); the residual is the row activations
      at the internal bank changes and a refresh, which the manual's "same page" runs may
      not have had.
    - Not modelled: the bank-boundary restriction of read optimisation (4-100) and SIMD
      reads filling a whole burst with DDR2MODIFY = 2 (4-152).
    - Posted write: 1. DMA word: 1. Any non-read access breaks a read sequence.
    - Instruction fetch: CL + AL + 8 when non-sequential, 1.5 when sequential.
    - Row opening: + tRCD; + tRP (+1 with 8 banks) when another row is open in that internal
      bank. Rows are mapped per DDR2ADDRMODE on 16-bit units.
    - Refresh: every RDIV clocks from the end of power-up. It blocks for tRFC and closes all
      rows.
    - Not modelled: tRAS, tWTR, tRTP, tRRD and tFAW.
58. **Link port service requests: LTRQ vs LRRQ** (HWR 5-9..5-10 vs table A-32, A-64). The two
    sources describe the request bits in opposite directions.
    - Chapter 5: a disabled port whose LACK is driven by an enabled receiver on the other side
      raises the transmit request (LTRQ). A disabled port whose LCLK is driven by an enabled
      transmitter raises the receive request (LRRQ).
    - Table A-32: LTRQ "indicates when another processor is attempting to send", and LRRQ the
      reverse.
    - Model: chapter 5, which describes the mechanism. A word offered to a disabled port sets
      LRRQ there; the other side's receiver becoming ready at a disabled port sets LTRQ.
    - The maker's DSP firmware, run in the simulator, does not depend on the choice. UNVERIFIED on
      hardware.
59. **FIR/IIR: DMAEN set in a later write than EN** (7-51 step 5, 7-59 step 6, 7-78, A-79): the
    programming models set both in one write, and 7-51 names "the enable bit" as the start.
    Whether a unit enabled without its DMA starts when the DMA is enabled is not stated. Model:
    it does not start, and the write is reported.
60. **#lckr-2148x Link port clock ratio on the ADSP-2148x**: `PMCTL.LCKR` (HWR A-10) divides the
    link port clock, and these parts have no link ports (DS-2148x table 2). Model: the field is
    not writable and reads 0. This is inferred; whether the silicon resets it to 10 as on the
    ADSP-2146x is not known.
61. **#ami-2148x AMI bus width on the ADSP-2148x**: the data sheet gives a 16-bit external port
    (tables 2 and 11). Model: `AMICTL.BW` = 01 selects 16 bits, the code of the ADSP-2137x (HWR
    A-22), and 10 is reserved; the code is not confirmed for the 2148x. Only the time of an access
    depends on it.
62. **#loop-rewrite Code rewritten while it is in the pipeline**: three instructions after the
    executing one are fetched already (PGR 4-58), which the boot kernel's `FINAL_INIT` loop relies
    on (loader manual 5-30..5-32, EE-345 listing 7). Model (classic SHARC): inside the innermost
    loop, an instruction rewritten up to three places ahead runs as it was fetched; in straight
    code, in an outer loop's body past the inner one and on the SHARC+ the new word acts at once.

## devices (eMMC, SDRAM, LCD, SPI NOR)

Written without the JEDEC JESD84-B50 text at hand (from the field layouts common to public eMMC
data sheets and the standard's structure); section numbers in `emmc.rs` refer to JESD84-B50 and
should be checked against the text when available.

1. **CMD55 in idle state** (JESD84-B50 §6.10.4 command class 8 / state table): eMMC defines
   CMD55, but whether a device in idle state answers an SD host's CMD55 is unclear. Model: no
   response (host sees RTO), as a host-side SD probe expects; `EmmcConfig::cmd55_in_idle`
   switches it.
2. **CMD1 with an all-zero voltage window**: treated as an OCR inquiry (answer, stay idle, no
   power-up start). Not verified against the standard.
3. **OCR busy duration**: real parts vary (up to 1 s). Model: ready once 5 ms have passed since
   the first CMD1 and at least one busy answer was given (`EmmcTiming::power_up`,
   `min_busy_polls`).
4. **ILLEGAL_COMMAND reporting**: no response to the illegal command, bit set in the next
   response and cleared by it (SD-spec style "E R, clear B"). SWITCH_ERROR, WP_ERASE_SKIP and
   out-of-range during a multi-block transfer are also deferred to the next response.
5. **Write/read to a protected or out-of-range start address**: R1 carries the error and the
   device stays in tran (no data phase); the host then sees a data time-out.
6. **Byte-addressed devices of 1-2 GiB**: CSD C_SIZE saturates at 0xFFF with READ_BL_LEN 9
   (1 GiB); a 1-2 GiB byte-mode device would need READ_BL_LEN 10. Not handled (the target
   device is > 2 GiB).
7. **PARTITION_ACCESS after CMD0**: reset to the user area (with BUS_WIDTH and HS_TIMING).
8. **CMD13 in sleep state**: refused (only CMD0 and CMD5 accepted in slp).
9. **RPMB**: stub; every authenticated request answers result 0x0007 (key not programmed); key
   programming answers 0x0001 and is never stored, so a run cannot lock a key in.
10. **Boot ACK and boot bus conditions**: not modelled; alternative-boot data is read as
    ordinary blocks from the enabled boot partition (or user area for value 7).
11. **SPI NOR continuous-read mode byte**: M7..M4 = 0b1010 enters/keeps continuous mode (the
    common Winbond/GigaDevice convention; Macronix/Spansion use other patterns).
12. **SPI NOR QE bit**: SR2 bit 1 (Winbond/GigaDevice layout); Macronix keeps QE in SR1 bit 6.
13. **SPI NOR BP bits**: any non-zero BP2..BP0 protects the whole array (the region table is
    vendor specific).
14. **SPI NOR dummy-clock mismatch**: recorded as a problem but the data is still returned
    unshifted.
15. **SPIFI intermediate bytes**: counted on the address lanes (or data lanes without an
    address) when computing the wait clocks.
16. **A card that stays busy** (script `emmc busy on`, `emmc fault stuck-write`): JESD84-B50 gives no way out
   but a reset of the card. Model: it answers CMD13 with state prg, never gets ready over CMD0 and CMD1,
   and only a power cut frees it; a reset of the host chip does not, as RST_n is not known to be wired.
17. **Addressing against the capacity rule** (`--emmc-addressing`): a card above 2 GiB that wants byte
   addresses, or a small one that wants sectors, breaks JESD84-B50 §6.6.3. Model: OCR bit 30 and the meaning
   of the argument follow the option, all else the capacity.

## lpc43xx: USB0/USB1 device controller (`usb.rs`)

UM10503 rev 1.7. Each entry: the question, then the model's choice.

1. **SETUP to a bulk/interrupt endpoint**: Table 506 says STALL, Table 509 says Ignore. Model:
   ignore (no response); iso endpoints STALL (Table 511).
2. **NYET rule** (Table 509/510 note 2): "NYET unless the dTD has packets remaining". Not
   stated whether a following primed dTD changes it. Model: NYET whenever an OUT completes the
   current dTD at high speed (and always with USBMODE.SDIS); ACK otherwise.
3. **Interrupt threshold** (USBCMD.ITC, Table 464/469): "issue an interrupt at the next
   interrupt threshold". Model: USBSTS.UI/UEI set at once; the IRQ line for them is held until
   ITC x 125 µs after the previous UI/UEI interrupt was issued; other sources are immediate.
4. **Prime of a control endpoint while ENDPTSETUPSTAT is set** (§24.10.8.2 "a prime fails ...
   a setup arriving during the prime"). Model: the prime fails (ENDPTSTAT stays 0) for both
   directions of that endpoint.
5. **DEVICEADDR read while USBADRA staging** (Table 474: "held in a hidden register"). Model:
   reads the active USBADR with USBADRA = 1.
6. **Default address** (§24.6.7.1: "the default address will match all incoming addresses").
   Model: while USBADR = 0 the controller answers any address.
7. **Tokens to a disabled endpoint**: not stated. Model: no response.
8. **Overflow (long OUT packet)** (§24.10.7 "discard the remaining packet"): which bytes reach
   memory. Model: none; Total_bytes unchanged; Halted + Buffer error; NAK (Table 509).
9. **FRAME_N** (Table 504, page 1 bits 10:0, "frame number in which a packet finishes"). Model:
   FRINDEX[13:3] (the 11-bit frame number), also at high speed.
10. **DCSuspend (SLI)**: Table 467 says the controller clears it on exit from suspend, Table 469
    says the interrupt fires when it "transitions". Model: level = SLI & SLE; SLI set on suspend
    entry, cleared by hardware on resume end.
11. **SOF substitute** (Table 467 "when a SOF is extremely late"): how late. Model: SRI is set
    1.5 (micro)frame periods after the last SOF and then every period while Run/Stop = 1 and not
    suspended, including the 1 ms ticks before connect.
12. **USB1 PORTSC1.PSPD encoding**: Table 546 lists 1 = FS, 3 = HS; Table 484 (USB0) and EHCI
    give 0 = FS, 2 = HS. Model: 0/2 for both.
13. **USB1 PORTSC1.PTS reset value** ("-" in Table 546). Model: 0 (reserved, no PHY); attach is
    refused (Misuse note) until software selects 2 (ULPI) or 3 (FS PHY).
14. **USB1 USBCMD reset**: Table 519 gives 0x0004_0000, Table 525 gives ITC reset 0x8. Model:
    0x0008_0000 (bit table).
15. **DCCPARAMS.DEN**: bit table says reset 0x4, register table says 0x186 (DEN = 6) for USB0.
    Model: 0x186 for USB0, 0x184 for USB1. HCCPARAMS: 0x6 (Table 458) for USB0, 0x5 for USB1.
16. **ENDPTCTRLx.TXR reset 1** (Table 496) for a write-1-to-set bit. Model: reads 0.
17. **BURSTSIZE reset**: Table 458 says 0, Table 479 fields 0x10/0x10. Model: 0x1010.
18. **Timing**: a prime completes at the next `advance` (ENDPTPRIME reads 1 until then), flush
    and ULPI viewport operations complete at once, DMA moves a whole packet at its token. Real
    latencies are not documented.
19. **Clock tolerance**: the model accepts the USB clock within 500 ppm of 480 MHz (USB0) or
    60 MHz (USB1 FS PHY), USB 2.0 §7.1.11; outside it the device does not attach.

## usbip

Linux `Documentation/usb/usbip_protocol.rst` (kernel 7.4 docs). Each entry: question, choice.

1. **number_of_packets for non-iso**: the table says 0xFFFFFFFF, the doc's own capture and the
   kernel's vhci send 0. Model: the server accepts both and echoes the client's value in
   RET_SUBMIT; start_frame is 0.
2. **Iso start_frame units**: not defined by the doc. Model: microframe number (frame << 3 |
   microframe) at high speed, frame number at full speed; requested start frames are ignored
   (all iso URBs are scheduled ASAP).
3. **Host scheduling**: the host model retries a NAKed transfer once per 125 µs slot and uses
   a per-slot byte budget instead of EHCI's exact bandwidth allocation; device reaction latency
   is therefore up to 125 µs.

## lpc40xx

Sources: UM10562 Rev. 2 (LPC408x/407x), UM10470 Rev. 4.0 (LPC178x/7x), LPC178x/7x data sheet
Rev. 5.5. "Model" = what the code does.

1. **P1.14 / P1.16 / P1.17 pin type on LPC177x/8x.** UM10470 Table 77 lists them as type D
   (reset 0x030); §7.4.1.5 lists P1.5-7, P1.14, P1.16-17 as type W, whose bit 7 "must be set to
   1 for normal operation" (Table 90, reset 1), which contradicts the 0x030 reset value. The
   data sheet shows plain digital pads. Model: type D (`IoconOptions::lpc17xx_w_pins` = false
   selects the §7.4.1.5 reading). This is the only firmware-visible pin difference between
   the two families for the Helix LT panel: the maker's firmware writes 0x28 (bit 7 = 0) to
   P1.14 (encoder 7 B; spec 06 §1.2, how it was seen is not recorded).
2. **LPC407x type W reset value.** UM10562 Table 77 gives 0x030 for P1.5-7/14/16/17 (ADMODE = 0,
   analog), Table 90 gives ADMODE reset 1. Model: 0x0B0 (`w_reset_admode_digital`).
3. **Digital input of a pin in analog mode.** §8.5.1.3: "not valid". Model: reads 0
   (`AnalogRead::Zero`), reported.
4. **Floating inputs** (no pull, not driven): model keeps the last level and reports.
   P2.10 is "in high impedance mode after reset" (UM10470 §37.3) while Table 78 gives the
   pull-up reset value 0x030; model: pull-up.
5. **IOCON reserved bits** read back as 0 (only implemented bits are stored); writing 1s is
   reported (e.g. 0xB0 to a type D pin).
6. **SCS reset value.** Table 9 says 0, Table 33 gives EMCSC = 1 and MCIPWRAL = 1. Model: 0x09.
7. **PLL lock time**: not given in the manuals or data sheet. Model: 100 µs
   (`SysconOptions::pll_lock_ps`). CCLKSEL selecting an unlocked PLL: model stops the clock.
8. **Peripheral with PCONP = 0**: §3.3.2.2 only says accesses are not valid. Model: read 0,
   write ignored, reported.
9. **APB register aliasing** within a 16 KiB slot (§2.3.2 "typically aliased"): not modelled;
   undecoded offsets read 0 and are reported.
10. **UART THRE interrupt at reset / after a single character**: modelled as "one character
    time minus the stop bit" after the THRE event (§18.6.5); enabling THREIE with THRE = 1 does
    not raise it immediately (classic 16550 does).
11. **UART CTI timeout formula** (Table 394) uses "word length"; model takes the frame length
    in bits (start + data + parity + stop).
12. **UART auto-baud result**: model loads DL = round(PCLK · bit time / 16) from one measured
    bit (mode 1) or two (mode 0); the counter's exact rounding is not documented.
13. **UART receive sampling**: centre of each bit from the start edge with the receiver's bit
    time; the 16x majority sampling and resynchronisation after a framing error are not
    modelled.
14. **PWM shadow registers outside PWM mode**: MR writes with PWMEN = 0 take effect at once;
    only with PWMEN = 1 they wait for LER + Match 0 (§26.6.2). The manual does not say this
    explicitly for timer mode.
15. **PWM single-edge outputs with MRn = 0** (PWM mode, TC never 0): treated as acting at the
    Match 0 event, so clear-wins makes the output always low (§26.4.1 rule 1 + §26.4.2 rule 2).
16. **Helix LT LED PWM set-up (spec 06 §6, MCR = 0)**: with no reset on MR0 the counter does
    not cycle; by the documented rules every output with 0 < MRn < MR0 goes low at TC = MRn,
    high at the Match 0 event (TC = 255, 8 µs into the 2.16 ms slot) and stays high for the
    rest of the slot. The model reproduces that; a 125 kHz PWM (spec 06's reading) would need
    MR0R in MCR. Whether the LED drivers invert, or the real PWM behaves differently, needs
    a measurement on a unit.
17. **Timer stop on match**: TCR.CEN clears one PCLK after the match (Fig 141); model clears it
    at the match (TC/PC freeze is exact).
18. **I2C START/STOP duration**: no figure; model one SCL period each. Clock stretching by
    targets is not modelled.
19. **SSP inter-frame SSEL pulse** for CPHA = 0 back-to-back frames: length not given; not added.
20. **Boot ROM time** to the P2.10 / checksum decision: "up to 3 ms" (UM10470 §37.3). Model:
    300 µs (`Config::rom_boot_ps`).
21. **ISP echo order.** Echo is per character (§37.7.3) and a line ends at CR or LF, so the reply
    to "Synchronized<CR><LF>" comes after the echoed CR and before the echoed LF:
    `Synchronized<CR>OK<CR><LF><LF>`. Spec 06 §2.4 says "expect its echo, then OK"; a host must
    accept both orders. Unverified on a part.
22. **ISP auto-baud divider**: the ROM's divider choice is not documented; model picks the
    DL/DIVADDVAL/MULVAL closest to the measured rate at the 12 MHz IRC.
23. **ISP clocks**: UM10470 §37.7.8 says ISP runs from the IRC with the PLLs off; UM10562
    §3.10.1 says the boot code sets up the main PLL with the IRC. Model: IRC, PLL off, PCLK = CCLK
    = 12 MHz.
24. **ISP `G 0 T`** on a Cortex-M part (address 0 holds the vector table): model starts from the
    vectors like a reset, reported. `G` to another address uses SP = RAM top − 32.
25. **ISP `K` output order** (major/minor), boot code version and serial number values: not
    given; model prints major then minor; values are `RomIds` (default 0).
26. **RAM used by the ROM**: model overwrites 0x1000_0120 and the top 32 bytes at every boot,
    0x1000_0118-0x1000_01FF on ISP entry, and the top 32 bytes on IAP flash commands, with
    0xCD (`Config::rom_ram_clobber`); real contents unknown.
27. **IAP timing**: erase 100 ms per operation, program 1 ms per 256 bytes (data sheet Table 15
    typical); the CPU stalls for that time in the call.
28. **Flash write from the bus** (not through IAP): model ignores and reports (real behaviour,
    e.g. bus fault, not documented).
29. **NO_ISP pattern** 0x4E697370 at 0x2FC: not defined for these parts; model treats it as no
    CRP but reports it as dangerous.
30. **Flash accelerator wait states**: not modelled (0 wait states); FLASHTIM/PBOOST settings
    too slow for CCLK are reported as dangerous.

## devices: front panel parts (panel, panel_touch, leds)

1. **AT42QT2120 I2C during boot**: the data sheet says the device NACKs for ~200 ms after a soft
   reset and CHANGE first asserts 85 ms after power-up/reset; it does not say whether it
   answers I2C before that after a hardware reset. Model: NACK until 85 ms
   (`Qt2120Config::answer_while_booting`).
2. **Write address range**: §4.3 says 5-51 in one place, 6-51 in the note. Model: 6-51.
3. **Read address limit**: "ACKs if below 0x63" excludes register 99; model accepts 0-98 as
   start address (reads continue to 99).
4. **Detect integrator on release**: DI is documented for entering detect; model also needs DI
   consecutive acquisitions to leave detect.
5. **Firmware version register**: no value given; model 0x15 (configurable).
6. **Calibration time**: 15 bursts at 16 ms (estimate from §2.8).
7. **Repeated START**: §4 allows it, appendix A.6 says every cycle must end with STOP; model
   accepts repeated START.
## lpc43xx (all blocks except USB)

UM10503 Rev. 1.7 unless noted. Each entry: question, page/table, choice in the code.

1. **CHIPID**: Table 103 allows 0x5906002B or 0x6906002B for LPC4350. Model: 0x5906002B.
2. **PLL lock time**: not given in UM or data sheet. Model: LOCK = 1 50 µs after PD 1->0 or a
   divider change (`--chip-timing pll-lock=TIME`). Outputs run at the programmed frequency at once.
   The time starts anew when the PLL's input gets its clock.
3. **PLL0 CLKEN (bit 4)**: Table 125 "PLL0 clock enable". Model: CLKEN = 0 gates the PLL0USB /
   PLL0AUDIO output (no clock to base clocks).
4. **PLL0 bypass with DIRECTO = 0**: does the input still go through the /2P post-divider?
   Model: yes (Fout = Fin / 2P); DIRECTO = 1: Fout = Fin. Same for PLL1 BYPASS with DIRECT = 0.
5. **CGU reset values**: Table 121 lists three columns (reset / after EMC-UART boot / after USB
   boot). Model: first column; BASE_USB0/BASE_PERIPH reset to CLK_SEL = PLL0USB (0x0700_0000)
   as printed. The SPIFI-boot state is set by the boot ROM HLE (see the boot ROM entries).
6. **CREG0 reset**: Table 93 gives "-" (plus 0xF3C/0xF1C after boot); Table 94 bit defaults give
   0x0000_0F2C. Model: 0x0F2C at power-on; kept over partial resets (Table 166 note 2).
7. **M0APP interrupt map**: Table 76 (Rev 1.7) puts SSP0|SSP1 on M0 IRQ 22 and SPI|DAC on 20.
    An earlier prototype of ours assumed SSP1 on 20. Model: Table 76.
8. **GPIO input with EZI = 0 or pin muxed away**: the GPIO PIN register reads the pad through
   the input buffer, which "must be enabled for receiving" (Table 188). Model: reads 0 when
   EZI = 0 or the SCU MODE is not the GPIO function, also for pins driven as outputs.
9. **PINT RISE/FALL when IENR/IENF = 0**: §18.6.4.1 says RISE/FALL "detect edges on each
   interrupt pin". Model: edges are always recorded; enabling later raises a stale edge.
10. **GINT level mode clear**: writing INT = 1 while the condition is still active. Model: INT
    is set again at the next evaluation (stays requested).
11. **Timer match + reset**: MRnR "TC will be reset if MRn matches it" (Table 787). Model: the
    count after TC == MRn goes to 0 (period MRn + 1), as in other NXP LPC timers.
12. **Timer DMA request clearing**: Table 782 says clearing IR clears the DMA request. Model:
    also cleared when the GPDMA services the line (`DmaPort::dma_done`).
13. **UART THRE interrupt**: §39.6.4 one-character-minus-stop-bit delay for the first character
    after idle is modelled; later THRE interrupts fire when the TX FIFO empties.
14. **UART CTI**: 3.5-4.5 character times (Table 926). Model: 4 character times.
15. **UART bit-rate tolerance**: a received character is a framing error (data 0xFF) when the bit-time error accumulated to the middle of the stop bit exceeds 1/2 bit minus one oversampling clock (about 4.6 % for 8N1 at 16x); the
    start-edge phase within the oversampling clock is taken as the worst case.
16. **SSP TI / Microwire**: TI treated as SPI frame-wise; Microwire reported unimpl.
17. **GPDMA timing**: 2 DMA-clock cycles per item (read + write); bursts are atomic; channel
    "Active" bit reads 0 between actions. Peripheral flow control (FLOWCNTRL 4-7) unimpl.
18. **GPDMA master 0**: §20.3 "master 0 can access memories and the SGPIO only". Model: a
    master-0 access to 0x4000_0000-0x400F_FFFF or SPI (0x4010_0000) is a bus error (error
    interrupt, channel disabled).
19. **SD/MMC DRTO**: on a card read time-out the model sets DRTO and DTO. UM10503 §21.7.4.5 has DTO "when data
    transfer is over or terminated"; that a read time-out terminates it is our reading. The time counts from the end of
    the command's response (Table 359 does not say from where). **SBE, HTO**: never set. Table 371 does not tell a
    start bit that is missing (SBE) from data that does not come in time (DRTO); the model sets DRTO alone. HTO would
    be due when software leaves the FIFO full or empty for TMOUT[31:8] clocks in a transfer. **CES** (IDSTS): set for
    DRTO, DCRC and for a missing or malformed response to a command with data; not for RCRC, and not for
    commands without data, though Table 383 has the OR of all error bits. **Update clock**:
    no CDONE (Table 365 says so). **NCR**: fixed 2 clocks. **Write CRC status**: 8 clocks.
20. **SD/MMC RST_N**: toggling RST_N is logged; the card model is not reset through it (the
    sim-core SdCard trait has no reset input). **PWREN**: with POWER_ENABLE = 0 the card answers
    no command (a Misuse note says why). It is not known that SD_POW switches the card's supply on
    this board; the model takes the strict side, and the card keeps its state meanwhile.
    **Width**: with another width in CTYPE than in the card's BUS_WIDTH every data block has a CRC
    error (a real controller may show a start bit error or a time-out instead) and nothing is
    stored; the bus test (CMD19, CMD14) goes with any. Not checked: the limits of the card clock
    (400 kHz in the identification, 26 or 52 MHz by HS_TIMING), the pin functions of the SD pins
    and the delays of SDDELAY.
21. **Access to a block whose register branch clock is off**: real hardware behaviour not
    documented (bus stall or fault). Model: read 0 / write ignored, Misuse note; `--unclocked
    fault` gives a bus error, `--unclocked stall` a core that hangs until a reset. The watchdog
    runs from the IRC and goes on in both. The M0 is no such access: without CLK_M4_M0APP it
    executes nothing, in every mode, and goes on where it was when the clock runs again. The
    register interface of the RGU does not hang on that clock, so a release of M0APP_RST without
    it is taken (not documented) and noted.
22. **Unmapped peripheral addresses**: Model: read 0, write ignored, Misuse note (not a bus
    fault).
23. **WWDT after time-out without WDRESET**: the counter stops at 0 until the next feed (UM does
    not say whether it wraps). §37.6 names MOD and TC as taking effect after three
    WDCLK (250 ns), and says nothing of WINDOW and WARNINT: model: MOD with WDTOF and TC wait,
    WINDOW by `--chip-timing watchdog=all`. A second write to a register within the time takes
    the place of the first. The age of TV when read (§37.7.4) is not modelled; a
    FEED write other than 0xAA/0x55 breaks the sequence; MOD reads return set-only bits as
    accumulated, effective from the next feed (§37.7.1). A WWDT reset is applied like the
    external reset (Table 166 priority 1) and reported to the board as a CORE reset.
24. **Event router**: valid inputs taken as bits 0-16 and 19-21; STATUS resets to 0x03FD_FFFF
    as printed (including reserved bits 22-25); all inputs start LOW. ATIMER, RTC, WWDT,
    USB0, USB1 and SD/MMC interrupts are connected by the chip; WAKEUP0-3, BOD, RESET and DPD
    come from the board (`Lpc4350::set_event_input`); the GIMA-routed inputs 13/14/16, QEI,
    CAN and ETH stay low (those blocks are stubs).
25. **ADC**: code = min(1023, mV x 1024 / VDDA) (VDDA default 3300 mV); low bits zeroed for
    CLKS < 10 bits; OVERRUN copies the previous DONE; in burst mode a CR write while converting
    does not restart the conversion; DMA request = conversion done on an enabled channel.
    Burst mode stops scheduling conversions once every selected channel shows DONE and OVERRUN
    and resumes at the next ADC register access, so values read after a long idle stretch are
    from the conversion that follows the access rather than from just before it.
26. **I2C**: STA still set in states 0x08/0x10 is ignored (address sent after SI clears);
    STO + STA = STOP then START (status 0x08). Slave mode answers each external bus event at
    once from the current AA/DAT: clock stretching while SI is set is not modelled, so the
    board's master must give the firmware time between events. Monitor mode and arbitration
    loss (0x38) are not modelled (reported).
27. **RTC**: register writes take effect at once (no 1.5-tick synchronisation, §36.7.1); CALVAL
    skips/doubles every CALVAL-th second without the even/odd averaging (§36.7.2); power-on time
    2000-01-01 00:00:00 (UM: undefined); leap year = divisible by 4; at most ~11 simulated days
    are caught up per call. The RTC/ATIMER run only while CREG0 PD32KHZ = RESET32KHZ = 0.
28. **Boot ROM HLE**: the CPU clock source for the 96 MHz (IRC assumed), the BASE_SPIFI_CLK
    setting and the SPIFI read command the ROM uses (serial 0x03 assumed) are not documented;
    the ROM's own time is not modelled (boot is instantaneous); state of other registers after
    the ROM beyond what is listed is the reset state. Boot pin values 9-15 have no documented
    source: reported as a boot failure.
29. **SPIFI memory mode**: reads take no simulated time and bypass the SPIFI cache; CLIMIT and
    prefetch are not modelled.
30. **LCD**: the frame buffer is read once per frame at the start of the front porch (no
    tearing within a frame); FIFO underflow is never raised; LCDPWR = 0 suppresses output.
31. **I2S**: 16-bit stereo packs the left sample in bits 15:0 (§43.7.2 as read); IRQ/DMA use
    RX level >= depth and TX level <= depth; underrun transmits zeros.
32. **SCT**: unified or split L/H counters on the bus clock (input-clocked modes not modelled);
    in split mode an event belongs to the half selected by HEVENT. Input conditions (CTIN_0..7 from the
    GIMA): RISE/FALL fire on the edge, LOW/HIGH fire once on entering the level (not on every
    SCT clock while held); AND combines with a match at the same count. Output-conditioned
    events (OUTSEL = 1) are reported as not modelled. When several firing events change the
    state, the highest-numbered one wins.
33. **UM Table 187 misprint**: SFSP9_3 is printed at 0x49C; the model uses 0x48C (0x80 x 9 +
    4 x 3, as the other pins and NXP's SVD).
34. **ADC clock above 4.5 MHz**: UM10503 §46.4 and Table 1109 (CLKDIV) say the divided clock
    "should be less than or equal to 4.5 MHz" and the data sheet gives fclk(ADC) max 4.5 MHz
    (Table "ADC characteristics"); neither says what happens above it (accuracy and
    conversion behaviour are unspecified). Model: a conversion still completes in 11 (CLKS)
    of the programmed clocks with the nominal code, and the out-of-spec clock is reported once
    per ADC as Misuse. (§46.4 names the clock CLK_APB4_ADC0/1; the CCU has CLK_APB3_ADC0/1,
    which the model uses.)
35. **Boot ROM USB DFU device** (§5.3.6.5 documents only: DFU class, IDs 0x1FC9/0x000C or
    OTP, USB0 HS/FS, USB1 FS, 12 MHz crystal, header required, image to 0x1000_0000). Chosen:
    no string descriptors, bcdDevice 0x0100, one configuration with a DFU-mode interface
    (FE/01/02), DFU 1.1 functional descriptor with bitCanDnload only, wDetachTimeOut 255,
    wTransferSize 2048, bwPollTimeout 0, no UPLOAD; not manifestation tolerant (after the
    GETSTATUS that reports dfuMANIFEST the device leaves the bus and the image runs). USB1's
    60 MHz clock path (PLL0USB / IDIVA 8) is an assumption. Validate against a real LPC4350
    in DFU boot (`dfu-util -l`) when one is available.
36. **Boot ROM UART boot** (§5.3.6.1): auto-baud on '?' at 115200/57600/38400/19200/9600
    (3 % window), answer "OK\r\n" (the UM shows "OK"; CR LF assumed as for the final status),
    then header + image without flow control; "FAILED\r\n" for an invalid header. The ROM's
    behaviour on characters at other rates or on a too-long image is not documented.
37. **SSP DMA burst replay** (simulator feature, not hardware): `ssp_burst_preview` predicts
    MOSI words from the frame in progress, the TX FIFO and the GPDMA linked list as it is in
    memory at the time of the call; a buffer the firmware rewrites before the DMA reaches it is
    mispredicted, the first differing frame ends the replay and later frames go to the real
    peer (reported by `take_ssp_burst_breaks`). The peer did see the predicted words, so the
    board must resynchronise it; burst mode is therefore off by default on the board.
38. **Peripheral links and pads**: the board connects SSP, UART and I2S at peripheral level, so
    the chip checks the SCU itself (`routing.rs`, Table 188): outputs need a pin muxed to the
    signal, inputs also EZI = 1. An unrouted input reads 0 (as entry 8); an unrouted output or
    clock means the bus sees nothing. Not required: EZI on SSP SCK in master mode (the manual
    does not say the clock is fed back through the pad); SSEL only gates the hardware select.
    USART2/USART3 are exempt on the Helix LT board (`uart_pin_check`), whose specs map no pins
    for them. Master-mode I2S frames, SD/MMC, SPIFI, I2C, LCD and ADC analog inputs (ENAIO) are
    not yet pad-checked.
39. **WDTOF beyond its reset**: Table 902 (p. 1082) says of the flag "causes a chip reset if
    WDRESET = 1", which can mean that a flag left set resets the chip as soon as WDRESET takes
    effect, and it names writing 0 as the way to clear it, but not what writing 1 does. Model: no
    reset, and a 1 is ignored; `--reset-rules wdtof-armed=reset` and `wdtof-write1=set` choose the
    other reading. §37.7.1 wants a feed before "any changes" of MOD take effect, the table names none
    for the flag. Model: writing 0 clears WDTOF at the next feed; `wdtof-write0=clear`: without one.
    `wdtof-write0=ignore`, a flag that software cannot clear, is against the table and
    there to try firmware that must not rely on it. The manual does not say either what comes of a 0
    written before the counter runs out and not yet fed when it does. Model: the time-out sets the flag
    and drops the clear, so a later feed leaves WDTOF set until software writes 0 again.
40. **RGU status after a reset of the chip**: Table 166 (p. 206) resets the RGU itself with the pin,
    the watchdog and CORE_RST, so RESET_STATUS0-3 would hold their reset values and not the cause
    that §14.3 (p. 205) says they monitor. Model: reset values; `--reset-rules rgu=cause` keeps the
    registers and records the cause.
41. **M0 over a PERIPH_RST**: its hold bit is in the RGU, which PERIPH_RST (and so SYSRESETREQ,
    p. 203) does not reset (Table 166), while Table 165 (p. 205) resets the core with MASTER_RST and
    says that software must clear that reset. Model: held; `--reset-rules m0=restarts`: a released M0
    runs again at once from M0APPMEMMAP.
42. **SYSRESETREQ of the M0**: p. 203 names that of the M4 only. Model: the same;
    `--reset-rules m0-sysreset=ignore`.
43. **LOCKUP**: the manual does not connect a core's LOCKUP to a reset. Model: the run stops
    (`--lockup stop`), or the core stays there and the rest of the chip goes on (`continue`).
44. **Crystal start-up time**: not given (§12.8.2: "wait for the crystal to stabilize"). Model:
    250 µs from XTAL_OSC_CTRL.ENABLE = 0, `--chip-timing crystal=TIME|never`.
45. **Things that take time on the chip and none here**: the reset outputs of the RGU last 1 or 3
    IRC cycles (§14.4.1; a block is ready at once here); the reset bits of SD/MMC CTRL clear after two
    AHB and two card clocks (Table 354); the card clock changes with the write to CMD (Table 365 gives
    no time); USBCMD.RST and the power-up of the USB0 PHY (no time given); a PLL's output before LOCK.

## board (wiring, co-simulation, loader HLE)

1. **Board pulls** (spec 02/03/06 give none): reset lines (DSP 1/2, panel) are modelled pulled
   to their asserted level, chip selects and ready lines pulled up, mux select lines floating.
   Check on a unit with the host held in reset. The ready pull-up agrees with both ends' pads:
   the host's ready pins are set up with SCU values 0x44/0x40 (spec 03 §2: EPUN = 0, pull-up
   enabled, UM10503 SFS bit 4) and FLAG3-0 have internal pull-ups (ADSP-21469 DS pin table,
   "ipu", FLAG input in reset). A FLAG input that no one drives therefore reads 1 in FLAGS.
2. **DSP ready output** (spec 03 §2: "a FLAG pin is likely"): `BoardOptions::dsp_ready`
   (`--dsp-ready`), default FLAG3. Which FLAG (or other pin) reaches the host is UNVERIFIED.
   The two candidates, FLAG2 and FLAG3, were found in a run of a full DSP boot stream in the simulator.
   Evidence for FLAG3: in runs in this simulator, not measured on a unit, the maker's firmware
   drives FLAG2 and FLAG3 high at start and drops only FLAG3 once its initialisation is done; FLAG2
   stays high, so with FLAG2 as the ready line the host's ready wait (spec 03 §3 step 4) would
   always time out.
   What else sits on the two pins is not known. At the first contact with a unit: measure both
   before own DSP code drives either.
3. **DSP SPI slave select pin**: `spi_set_ds` (SPI_DS_I through SRU2, default DPI P04 per
   adsp2146x); the board pin the host chip select reaches is not in the specs.
4. **Host I2S0 far end** (spec 05 §3.3): which DSP and which DAI pins; `--i2s0-dsp`, default 1.
   Converter DAI pins: unknown; the DSP glue records every DAI pin the firmware uses.
5. **MISO with no driver** (DSP in reset, or no peer): modelled as reading all ones (pull-up).
6. **SDRAM size on EMC CS0**: 64 MiB assumed (spec 02 §2: at least 8 MiB).
7. **DSP CLKIN**: 25 MHz assumed (board value not in the specs; with it, PLLM 18 and /2 give the
   ADSP-21469 maximum of 450 MHz, DS). These PLL settings are also those of the
   maker's DSP firmware, seen in that firmware; by our conclusion in a run in the simulator. Not measured on a unit.
8. **Resident loader** (spec 02 §4.2) is not public: `HostChip::load_resident` is an HLE that
   writes the clock registers of spec 02 §3 and copies the sections. The boot ROM + SPIFI path
   (lpc43xx `boot_rom_hle`) is available for an own loader image in SPIFI.
   What the 0x0000_0000 shadow (M4MEMMAP) points to when the loader starts the image is not
   known either: the ROM sets it to the boot image (UM10503 §5.3: SRAM for an image with a
   header, the external memory for one without), and the loader may change it. The HLE leaves
   the reset value 0x1040_0000 (boot ROM). Boot ROM contents are not public: they read as zeros
   and writes change nothing (whether a write is ignored or raises a bus error is not stated in
   UM10503). Every run reports the firmware's boot ROM reads and writes
   (`rom: host boot ROM (not modelled) reads=N writes=M first_read=... first_write=... last_read=...`): a result that depends on them,
   e.g. data read through a null pointer, is not evidence of what a unit does.
9. **TXEV -> RXEV between M4 and M0**: modelled as both the CREG inter-core interrupt (spec 02
   §6) and the other core's event input (wakes WFE); UM10503 does not state the RXEV wiring.
10. **Wait states**: on-chip SRAM and SDRAM accesses are zero-wait in the host glue; EMC/SDRAM
    timing (CAS latency, refresh) is not charged to the cores yet.
11. **Audio clocks at the DSP DAI pins**: `BoardOptions::dsp_clocks` follows spec 05 §1.1 (master
    clock on P07, frame clock P01, serial-port clocks P16/P17, P10/P11, P04/P09, all from the
    board side); which part drives them, their exact rates, and whether both DSPs share them is
    UNVERIFIED. The pins were first taken from a run of a DSP program in the simulator, by all our
    records the maker's firmware; not measured on a unit.
12. **DSP identity strap**: the specs do not say how the two DSPs tell which one they are. The
    board holds DPI_P14 low on DSP 1 and leaves DSP 2's DPI pins pulled up
    (`BoardOptions::dsp_straps`, `--dsp-strap`; `--dsp-strap dsp2:14=0` gives the other
    assignment). Inferred from a run in the simulator of firmware that works on units: by our conclusion
    the maker's firmware, since none of ours has run on a unit; not recorded. Not measured on a unit;
    confirm by board inspection (UNVERIFIED). With both pulled up both DSPs take the same role. With the other
    assignment DSP 2 never reports ready in that run.
13. **S/PDIF between the DSPs**: `--dsp-spdif-link dspA:PIN>dspB:PIN` (off by default) wires a transmitter pin of one DSP to a receiver pin of
    the other at 48 kHz for experiments; whether such a link exists is UNVERIFIED.
14. **Host switch sense lines at rest**: spec 10 §3.4 gives the sense lines as active low but
    not what holds them high when a switch is open. The board models a board pull-up on each
    line (`IDLE_HIGH`) that dominates the LPC4350 pad's own pull and keeper, so an open switch
    reads high even when the firmware disables the pad pull-up. If the unit instead relies on
    the pad pull-up, firmware that disables it would read every switch as closed: UNVERIFIED,
    a real-unit risk for any firmware that changes the SCU set-up of P8_0, PC_1 or PC_3.
    An indication, not evidence: the maker's firmware disables the pad pull-ups on these pins, and
    units read their switches with it. How that was observed is not recorded. The open host firmware
    keeps the pad pull-ups enabled, so it reads the switches correctly either way.
15. **What a reset of the host chip leaves** (`--chip-restarts`, `hostmodel.rs`, `host/restart.rs`). The
    watchdog's flag WDTOF: UM10503 rev. 1.7 says that it can be examined after the reset and must be
    cleared by software (p. 1080), and Table 902 (p. 1082) that only an external reset clears it; "both
    flags are cleared by ... a Watchdog timer reset" in the text below that table can mean it too. The
    backup registers: not reset by note 1 of Table 166 (p. 206) and by p. 1068, but listed for CREG_RST,
    which CORE_RST triggers, in Table 165 (p. 204). On-chip SRAM: nothing is said. The model keeps all
    three unless `--reset-loses` names them; a SYSRESETREQ, which is a PERIPH_RST (p. 203), reaches
    neither the watchdog nor the backup registers whatever is named. SDRAM: its controller is reset, so
    nothing refreshes it and it is lost, although a short reset may leave much of it:
    `--reset-rules sdram=kept`. Lost memory reads 0xA5, or random with `--ram-at-power-on random:SEED`.
16. **Where the M4 starts after a PERIPH_RST**: M4MEMMAP is in CREG, which is not reset (Table 166), so
    the core could fetch its vectors from there and not from the boot ROM. Model: the boot ROM and the
    loader; `--reset-rules sysreset=memmap` the other.
17. **The unit's own loader** (`--loader`): which copy it takes, what it checks, whether it falls back,
    what it does with word 0x18 of the image, and in which state it leaves clocks, card and WDTOF are
    not known (spec 02 §4.1, §4.2). Default: record 0, or record 1 when that is not whole; the clocks of
    spec 02 §3; the rest untouched. Whether it starts at all after a watchdog reset is not known
    either: `after-watchdog=hang`.
    Also not known: what it does with a copy that the card cannot read (`unreadable=stop`, else as with
    any copy it does not accept), whether it reads again after an error (the model does not), whether it leaves
    interrupts enabled or pending, SysTick or the watchdog on (`reg=`, `primask=`), the M0 running (`m0=`), and the
    core clock (`clocks=`). The boot ROM before it leaves 96 MHz (UM10503 §12.2.1).
18. **RAM the boot ROM and the loader use**: UM10503 §6.4.5.7 gives it for the ISP only. The model
    overwrites nothing unless `--boot-overwrites` names a range.
19. **SRAM at power-on**: undefined on a chip. Model: zeros, or random by a seed
    (`--ram-at-power-on`). SDRAM likewise.
20. **SDRAM size**: 64 MiB assumed. `--sdram-size` takes another; whether an access behind the end
    faults or wraps round depends on how the EMC is set up, so that is part of the option.
21. **An access that never ends** (`--bad-access ...=hang`): an assumed fault, for tests of the firmware; UM10503
    says of no block how an access to it can fail to end. Model: the core stands at the access, a buffered write too,
    takes no interrupt and no fault, and only its own reset frees it (M0APP_RST for the M0). The next access
    hangs it again, and so after a reset of the block in the RGU and after one of the chip, unless `until=reset`. The bus
    is not blocked for the other core or the DMA, and the block itself goes on with what it was told before: a real
    one may do neither. An instruction with several bus accesses (LDM, LDRD, an unaligned or a bit-band access) counts each.
22. **A broken USB0** (`--usb0`): `no-clock`, `in-reset` and `prime-stuck` are assumed in the same way.
    `in-reset` takes no further write to USBCMD; `prime-stuck` leaves alone what was primed before it began.
## sharc

PGR = SHARC Processor Programming Reference rev 2.4, HWR = ADSP-214xx Hardware Reference rev 1.1.
Each item: question, source, choice made.

1. **#rnd32** PGR 3-37 says "default mode (RND32 = 1) ... 40-bit"; table A-1 (A-5) says RND32 = 1
   rounds to 32 bits and MODE1 resets to 0. Model: table A-1.
2. **#abs-flags** ABS Rx: PGR 11-14 sets AN/AC from result/carry; table 3-2 shows AN = AC = 0.
   Model: 11-14 (differs only for 0x80000000 without ALUSAT).
3. **#avg-trunc** Fixed (Rx+Ry)/2 rounding (PGR 11-6) "nearest or truncation": direction for
   negative odd sums not stated. Model: TRUNC = 1 toward zero, TRUNC = 0 nearest even.
4. **#mv-bits** Multiplier MV for fractional results: PGR 11-50 says 33 (signed) / 32 (unsigned)
   upper bits; table A-6 (A-18) says 17 / 16 (the bits above MR1). Model: table A-6. Integer: 49/48.
5. **#mul-round** Multiplier rounding (R modifier, RND): ties go to the even value, for fixed-point
   products too (PGR 3-39). Not specified: MR0 of the rounded 80-bit result. Model: cleared.
6. **#mn** MN "result negative": model bit 79 of the 80-bit result, also for Rn destinations.
7. **#shift-y** LSHIFT/ASHIFT/ROT/BSET/... "by the 32-bit value in Ry" (PGR 11-56) versus the 8-bit
   SHF8 field (PGR 3-23 fig. 3-4). Model: SHF8 (low 8 bits of the fixed field, signed).
8. **#lshift-sv** SV of LSHIFT/ASHIFT: PGR 11-56 "shifted left by more than 0"; table A-6
   "significant bits shifted out". Model: 11-56 (SV = shift count > 0).
9. **#fpack-round** FPACK rounding mode not stated (PGR 11-77). Model: nearest even. The 16-bit
   result is sign-extended into the 32-bit field (#fpack-ext, PGR 3-29 "extends").
10. **#bffwrp-field** `BFFWRP = Rn` register form: which register field holds Rn is not drawn
    (PGR 11-89, table 12-11). Model (sharc-isa and core): the Rx field (bits 7-4).
11. **#recips** RECIPS/RSQRTS seed ROM tables not published (PGR 11-41, 11-43: "8-bit"/"4-bit
    accurate", the index bits and the seed exponent only). Exact hardware tables are unknown
    until probed on silicon. The simulator delegates both seeds to `sharc_isa::seed::{recips,
    rsqrts}` in `open-sharc-toolchain`, which satisfies PGR 11-41 and 11-43 (RECIPS entry =
    2/(a+b) to 23 fraction bits, |seed*x - 1| <= 1/257 < 2^-8; RSQRTS error < 2^-4 with
    exponents -e-1 and -floor(e/2)-1). `open-sharc-toolchain` v0.4.0 uses a 4-bit
    interval-midpoint RSQRTS table; a 7-bit lower-endpoint truncation formula was also
    observed to match the Analog Devices CCES 2.12.1 simulator on ADSP-21371 and ADSP-21489
    (observed with CCES 2.12.1, not in a public manual, not confirmed on hardware). Simulator
    tests assert only the public PGR 11-43 bound and pass with either table.
12. **#cond14** Condition code 14 is BM on ADSP-21368/2146x and SF on ADSP-214xx (PGR table 10-4
    footnote); the ADSP-21469 is both. Model: SF (bit FIFO).
13. **#loop-early** Counter loops: hardware decrements CURLCNTR and pops the loop stack when the
    last instruction is fetched (PGR 4-46, 4-68). Model: at the end of the last instruction;
    differs for reads of CURLCNTR/LADDR in the last four instructions and for NOT LCE branch
    latency (PGR 4-52). The example on PGR 4-52 is itself inconsistent with LCE = CURLCNTR==1.
14. **#arith-loop** Arithmetic DO UNTIL: terminate after the last instruction iff the condition
    holds on the status after the instruction executed three instructions earlier. Derived from
    PGR 4-53 (table 4-15 and example), 4-58 (1/2/3-instruction loops) and loader manual 5-32
    ("condition within the last three instructions -> one final pass"); matches all of them.
15. **#idle-db** PGR 4-22 says an IDLE in a delay slot stays idle until the branch completes;
    the loader manual FINAL_INIT (5-31) relies on IDLE waking, slot 2 (IMASK = 0) executing, and
    the interrupt then being serviced with the branch target pushed. Model: loader manual
    (an interrupt recognized during the slots is serviced after them regardless of later mask
    writes). The slot instruction executes from the pipeline as fetched before IDLE (table 4-12).
16. **#lw-odd** Forced LW at an odd normal-word address: listing 6-1 accesses the aligned pair,
    fig. 7-9 says "two successive rows". Model: aligned pair, U64MA if MODE2.U64MAE. In external
    memory the ADSP-214xx has no LW access (HWR 4-170); what it does there is not stated.
    Model: the ADSP-2146x halts. The SHARC+ manuals name no such restriction: LW works there.
17. **#px-imdw** PX transfers on normal-word addresses are 48-bit regardless of IMDW (PGR 2-11).
    Non-data registers in a 40-bit (IMDW) block: model uses 32-bit accesses.
18. **#imm-ext** VISA <data7> (15b) and <data16> (16b, 17b) extension not stated (PGR 9-56..9-62).
    Model: sign extension.
19. **#t6-nomove** Type 6 without data move: PGR 10-11 draws the move form twice. Model: opcode
    000 00010; the same form was seen in the maker's DSP image; not verified on a unit.
20. **#dual-same-reg** Dual add/subtract with Ra = Rs: which result is kept is not stated. Model:
    the subtraction.
21. **#simd-uncompl-store** SIMD store of a register without complement (PGR 2-13, 6-4, 4-104;
    PRM 7-4): DAG registers (`I`, `M`, `L`, `B`) are shared by PEx and PEy, so a SIMD store
    writes the pre-modify DAG value to both PEx's address and PEy's implicit slot (suppressed
    by long-word accesses and SHARC+ IMDW blocks). Other uncomplemented registers (sequencer,
    system) perform the explicit store only.
22. **#ustat-px** `PX = USTAT1` loads PX1 = USTAT1 and PX2 = USTAT2 (PGR 2-16, in the SIMD
    section). Model: not modelled; PX = USTAT1 duplicates USTAT1 into both halves.
23. **#stkyy-reset** STKYy reset value shown as 0x05400000 (stack empty bits) although the stack
    bits live only in STKYx (PGR A-23). Model: STKYx carries them; STKYy holds only PE flags.
24. **#inf-av** Float operations with an infinite operand and infinite result: AV (overflow) not
    stated. Model: AV only for overflow produced by rounding a finite result.
25. **#revpid** REVPID value of the part (PGR A-46, HWR 24-31): reads 0.
26. **#circ-l0** With CBUFEN set and L = 0 (the sharc-cc stack pointer I7), PGR 6-23 gives the
    circular update equations without saying whether a zero length wraps (which would also set
    CB7S/raise CB7I on every update). Model: L = 0 is a linear buffer, for post-modify and MODIFY.
27. **#fetch-block** (sharc-wcet item 1) A DM-bus data access to the internal block the sequencer
    fetches from: PGR 4-83 ("Block Conflicts": multiple accesses to the block from which the
    instructions are executed; "block conflicts are not cached") and 7-20 rule 1 (DM before PM,
    the PM access in the second cycle) imply one extra cycle; neither gives the cycle or which
    fetch. Model: one cycle when the DM access's block equals the block of the fetch of n+2 (the
    sequential fetch, as for the PM-bus conflict of 4-80), internal code only, whatever the cache
    holds. HWR rev 1.1 states only the DMA case (3-43).
28. **#clip-minimum** Rn = CLIP Rx BY Ry (PGR 11-22) speaks of the absolute value of an operand,
    which 32 bits do not hold for 0x80000000; it does not say what happens then. For ABS (11-14) the
    manual names an overflow there. Model: the magnitude is 2^31, so CLIP 0x80000000 BY y gives -|y|.
    If the magnitude wraps on the chip, the result is 0x80000000. Software should not depend on it.
11. **Bus masters and the 0x0 shadow window**: UM10503 does not say whether GPDMA, SD/MMC
    IDMAC, LCD and USB see the 0x0000_0000 shadow. Model: they see it through M4MEMMAP (a firmware
    may enable the LCD while UPBASE is still 0; seen in the maker's firmware, by our conclusion in
    a run in the simulator).
12. **DSP link-port pairing**: DSP 1 LP1 -> DSP 2 LP0 and DSP 2 LP1 -> DSP 1 LP0, the natural
    wiring spec 03 §5 gives (LP0 receives, LP1 transmits); which ports are really connected
    is UNVERIFIED.


## sharc: SHARC+ core (ADSP-2156x, `plus` module)

Sources: SHARC+ Core Programming Reference rev 1.5 ("PRM"), ADSP-2156x data sheet rev D
("DS-2156x"). The SHARC+ core is selected with `Sharc::set_cpu`; the ADSP-2146x is unchanged.

1. **#sp-dag-stall DAG load-to-use stalls**: PRM table 4-38 gives 4 cycles (5 with a
   condition set just before); table 4-44 lists ADSP-SC58x with the 5-stage parts (2 cycles,
   same register number in the same DAG). Model: table 4-38, as the shared machine model
   (sharc-isa `machine::SharcPlus`).
2. **Stall rules not modelled yet**: table 4-42 rows on returns into loop ends,
   loop-stack changes before branches and CALL/RTS targets; table 4-35 row 3 (conditional store
   to load) and the DMA block conflict beyond the 2146x model; SREG/SYSCTL effect latency
   (table 4-42 rows 6-7 are charged as instruction costs from the shared model, 5 per
   MODE1/MODE2/CMMR_SYSCTL write and 0 for PEYEN alone, not as a distance-dependent stall);
   the 0-4 stalls of a core MMR access (table 4-43); the "+1 with sign extension"
   notes of tables 4-38/4-40; ASTAT writes as condition source (+1); the
   restricted-sequence interrupt RINSEQI.
3. **Overlapping stalls**: the tables give each hazard alone. Model: an instruction waits for
   its latest operand (the stalls of different causes overlap, they do not add); flushes add.
4. **64-bit float, PRM silent**: the AF flag (model: set, as for 40-bit float ALU operations);
   multiply rounding and overflow (model: as additions, MODE1.TRUNC, +/-infinity or NORM.MAX);
   the payload of a NaN result of a multiply with a positive NaN input (model: all ones with
   the sign cleared, PRM 23-2 gives only the sign); the MR register after a 64-bit multiply
   ("not valid", PRM 23-2; model: unchanged); `-0` results of exact cancellation (model: +0).
5. **Byte space**: modelled for L1, L2 and DMC0 (DS-2156x tables 2, 3, 6: byte address = 4 x
   normal word address in L1/L2; DMC0 byte 0x80000000 + 4k = normal word 0x10000000 + k) and the
   system MMRs (figure 4, 0x30000000-0x3FFFFFFF: SEC0 and DMC0 registers, aligned 32-bit words;
   other SMMRs read 0, reported): byte, short, normal and long-word accesses at the alignments of
   PRM table 6-13 (unaligned SISD accesses span words), SIMD pairs at the next location (PRM 7-4
   item 5); 40-bit (PX or IMDW) normal-word accesses (table 6-3, read as: the 48-bit location of
   the byte address's normal word; the table's `3/2 x ... << 2 + wordoffset` formula only works
   with the word offset counted in shorts); bit-reversed accesses of I0/I8 (table 6-2: space
   test on the reversed index, modifier and length scaled down). Not modelled (reported): `(bw)`/`(sw)`
   accesses in byte space to a block with IMDW (table 6-3 rows 3-6 add "+ 2" bytes, unclear), 40-bit
   accesses off a normal-word boundary, DMC0 bytes 0xA0000000-0xBFFFFFFF (no word alias), the
   mapped I/O windows (table 5). Model choice for table 6-2's `MODIFY (nw)` bit-reverse row,
   which scales the modifier down but the length up (`Ln << 2`): not used (MODIFY scaling of a
   bit-reversed index follows the unscaled MODIFY path). ILAD (PRM table 6-12) is raised for
   `(bw)`/`(sw)` outside byte space (the access is then a normal-word access: "the access
   ignores the size information", 6-10), `(lw)` in short-word space, MODIFY `(sw)` outside byte
   space and `(nw)` in long/short-word space, B2W/W2B in long/short-word space and B2W of a byte
   address without a word equivalent. A word pointer's B2W and a byte pointer's W2B keep the
   value (table 6-4). The unaligned-access interrupt IICDI (table 6-13, MODE2.U64MAE) and the
   illegal-opcode interrupt are reported, not raised.
6. **#sp-ivt Vector table location**: PRM table 30-8 p. 30-12 prints the L1 IVT address as
   "0x900000"; model: ISA 0x90000, the start of L1 block 0 (as the toolchain's
   mem/adsp21569.mem). With EIVT alone it is in L3, ISA 0x400000 (table 30-8 p. 30-11); with
   both bits, which table 4-47 leaves out, L1 ("regardless of the booting mode", 4-73). Without
   either the table is in the L2 boot ROM (table 4-47), not modelled: the L1 address is used,
   and a program that writes such a value is reported. Interrupts the 2146x has and the 2156x does not (IRQ
   pins, peripheral P0I-P18I, SPERRI) are not latched on a SHARC+ core. The SEC behind SECI is
   modelled (#sp-sec).
7. **Exclusive accesses** on the ADSP-2156x: PRM 9-4 documents semaphores for the SC57x/SC58x/
   SC59x only, and 9-5 says a failed exclusive access sets AZ while table 4-20 says success
   sets it. Model: a plain access that succeeds (AZ set), reported.

8. **#sp-btb BTB details**: the set index (model: low 7 bits of the branch address), a new
   entry's counter (model: 2 after a taken branch, 1 after a not-taken one), RTS (model: the
   hardware return prediction is always right, 2/0), the masking rules of PRM 4-13 other than
   3b (branches in the last three loop instructions) and JUMP (CI). SHBTB_CFG resets to 0 (table
   31-1), and its DIS bit "disables BTB operation" (table 31-2), while PRM 4-12 says the BTB is
   "disabled by clearing the SHBTB_CFG.DIS bit"; model: enabled at reset, DIS disables it. Table 4-4 row 5 ("Conditional Taken Taken HIT 6/4") is read as a wrong predicted
   target (PRM 4-11: found at M1, F1-D2 flushed).
9. **#sp-l2-latency L2 access time**: not published. Searched: ADSP-2156x Hardware Reference
   L2 chapter ("Read/Write Latency and Throughput" p. 8-5: only +2 SYSCLK for a sub-word ECC
   access and the DMA rate under conflict), EE-447 (placement advice, no cycle counts), the
   DS-2156x timing tables. Model: `plus::ext::MemTiming`, every estimate in that one struct and
   marked ESTIMATE (REQ-SIM-107): uncached read 20 core cycles (data and instruction), posted
   write 4, line fill or write-back 40, system MMR read 20 / write 4. Core MMRs other than
   CMMR_SYSCTL (#sp-sysctl), SHBTB_CFG, SHL1C_CFG and SHDBG_SECI_ID read 0 (reported).
10. **#sp-caches L1 caches**: modelled (PRM chapter 8): I-cache and DM/PM caches, 2-way,
    64-byte lines, LRU, sizes from SHL1C_CFG, way locking, write-back data caches, cross-check
    hits (2 cycles), full invalidation and write-back invalidation by SHL1C_CFG (invalidation
    "about 32 cycles", PRM 8-12; write-back of each dirty line at the line write-back time). The
    I-cache keeps its own copy of each line (stale code until ICAINV). A fetch looks up the lines
    of six bytes (an ISA word or three VISA parcels; a VISA instruction shorter than three parcels
    at a line end may fill the next line early). Not modelled: range registers (range locking,
    non-cacheable and write-through ranges, range invalidation and the FLUSH instruction, which
    sharc-isa does not decode), the type-1 rule for both buses missing on one line (p. 8-8), the
    eight-cycle misaligned data hit (p. 8-8), the prefetch buffer (PFB, 8-13; its CMMR_SYSCTL bits
    are kept and reported), the
    cache fast ISR option (FISREN), the PFM counters other than the I-cache hit/miss counts kept
    in `ICache`, the twelve-instruction rule after an SHL1C_CFG write (8-9), the D-caches being
    allowed only together with the I-cache (enabling them alone is accepted), the L1 space the
    caches take (the toolchain's mem/adsp21569.mem leaves it out), 40-bit data in the D-caches
    ("D-cache does not support 40-bit floating point data", 8-7: cached like other data).
11. **#sp-dmc-latency DDR3 behind DMC0**: the DDR3 timing comes from DMC_TR0/TR1/MR/MR1 (CL,
    AL, tRCD, tRP, tREF, tRFC) once DMC_STAT.INITDONE is set; the crossbar round trip
    (`MemTiming::dmc_fabric`, ESTIMATE 30 core cycles), DCLK (`dclk_hz`, ESTIMATE 500 MHz) and the
    timing before initialisation (`ddr_default`, ESTIMATE DDR3-1066: CL 7, tRCD 7, tRP 7, tREF
    3900, tRFC 130 DCLK; reported) are estimates. Refresh is placed at the end of each tREF
    interval (estimate). A word costs one BL8 burst (4 DCLK), a line four; reads add CL + AL,
    posted writes cost `l2_write` and open their row. HWR conflicts: table 9-3's caption says
    bank interleaving is DMC_CTL.ADDRMODE = 1, the register description and 9-9 say 0; model: 0
    = bank interleaving (table 9-3), 1 = page interleaving (table 9-4). The 4 Gbit rows the
    tables leave out follow the neighbours (bank 28:26). DMC_CTL commands complete at once. Not
    modelled: the efficiency controller, read data buffer, priorities, postponed refresh,
    closed-page per bank, self-refresh and power-down. DMC size: `SysMem::with_dmc_bytes`
    (default 512 MByte).
12. **#sp-sec SEC0**: the interrupt part (HWR chapter 6) for the one SHARC+ core: SSI
    (SCTL/SSTAT), SCI 0 (CCTL, CSTAT, CPND, CACT, CPMSK, CGMSK, CPLVL, CSID), GCTL, RAISE, END;
    acknowledge through SEC_CSID0 or SHDBG_SECI_ID. Model choices: SEC_CPMSK blocks sources whose
    priority value is above the mask ("mask interrupts below the specified level"; reset 0xFF
    passes all); SEC_CGMSK masks a source whose GRP bits meet the mask; the request is a level
    re-latched into IRPTL.SECI while SECI is neither latched nor in service; a higher-priority
    source arriving before the acknowledge does not replace SEC_CSID. Not modelled: SECI
    self-nesting (MODE2.SNEN, PRM 4-74), the fault interface, locks, NMI/WFI options, CHID,
    edge/level source sensitivity (every assertion latches), the delay of the SEC path.
13. **#sp-pm-conflict PM-bus / instruction-fetch conflict** (REQ-SIM-108): the SHARC+ keeps the
    SHARC instruction-conflict cache: 32 entries, 16 sets by address bits 3-0, two entries, LRU,
    MODE2.CADIS/CAFRZ (PRM pp. 4-48..4-50, figure 4-9; table 1-1 "Conflict cache 32 entries:
    Yes" for ADSP-SC5xx/215xx; DS-2156x "Instruction Conflict Cache"), and a miss costs one stall
    (table 4-35 row 1). Only the distance changes with the 11-stage pipeline: the access
    conflicts with the fetch of n+5 (text p. 4-48), not n+2. Ambiguities: (a) table 4-19 labels
    the instruction after the PM access "n", which would make the fetch n+6; the text and the
    note under the table ("stores the fetched instruction (n+5)") are followed. (b) The table
    assumes sequential execution; F1 matches the fetch address against the cache (table 4-1), so
    the model takes n+5 on the fetched path: through pending delay slots and back to the top of
    the innermost loop while it goes back (counter loops by their count; arithmetic and FOREVER
    loops are taken to go back); branches not yet resolved and outer loops are looked through
    sequentially. (c) Table 1-1 "Conflict cache ext. instruction fetch: No": code outside L1
    has no conflict (as for the ADSP-2146x model, internal code only). (d) Under VISA the F1
    fetch is a 48-bit word of up to three parcels (table 4-1 note); the model counts five
    instructions. (e) The DM-bus fetch-block conflict (#fetch-block) uses the same n+5 fetch on
    the SHARC+ (PRM 7-13: core DM access priority 2 over instruction fetch priority 4; the PRM
    gives no cycle). The 1-cycle miss stall itself is not ambiguous, so the conflict stays
    (conservative); the biquad reference's 34 PM accesses per 40-instruction loop exceed the
    cache under every reading.
14. **#sp-xfer Register transfer of a fresh two-cycle result** (REQ-SIM-109): PRM table 4-43 row
    1 delays a floating-point compute or multiplier result moved to "any register outside the
    relevant PE" by one cycle. Model: a transfer to a data register of the same PE (R to R, S to
    S) is not delayed; to the other PE (R to S, S to R, the `Rd <-> Sc` swap) or out of the
    register file it is. The result tracking is shared by both PEs (PEx numbering), so in SISD
    a transfer from Sn after a compute wrote Rn is delayed too (conservative).
15. **#sp-sysctl CMMR_SYSCTL** (0x30024, reset 0; PRM table 30-8 pp. 30-10..30-12): modelled are
    IMDWBLK0-3 (bits 9-12: 40-bit data-register accesses to L1 block 0-3), IIVT and EIVT
    (#sp-ivt). SRST, the prefetch buffer bits (13-16), ACC_INT_EN, DIS_CCLKG, L1_SD_EN and
    SMCFIFO read back and are reported when set. Model choices where the PRM is silent or
    unclear: (a) reserved bits read 0 and setting one is reported. (b) Effect latency: the PRM
    states one cycle for SRST only and shows one NOP after an IMDW change (6-21); model: every
    IMDW bit acts from the second instruction after the write, and that instruction's five
    stalls (table 4-42, "SREG or SYSCTL update to N+2 instruction") are charged to the write.
    Whether they also hit an instruction that does not access memory is not stated. (c) "SIMD
    accesses to a bank with the IMDW bit set results in the explicit access occurring
    irrespective of the size of the access only" (6-22, 7-8 item 6): applied to normal-word and
    byte space, for every register; short-word space keeps its implicit access, as the text only
    names extended-precision accesses "in normal word space". A broadcast load still loads both
    registers. (d) Byte pointers in a 40-bit block: 7-7 item 1 scales modifiers by 6 ("6 bytes
    per word"), table 6-3 by 4 (`mod << 2`); model: 4, table 6-3. (e) The names "IMDWBLK0 and
    IMDWBLK3" on 7-4, 7-7 and 7-10 are read as the range 0 to 3 of table 30-8. (f) Registers
    outside the data register file move 32 bits in a 40-bit block, as #px-imdw.

## armv7m

ARM ARM = Armv7-M ARM DDI 0403E.e; each entry: the question, then the model's choice.

1. **Local exclusive monitor address check** (A3.4.4: IMPLEMENTATION DEFINED whether the
   address is compared). Model: STREX passes only for the address and size of the last LDREX.
2. **Cortex-M4 CCR.STKALIGN** (ARM ARM B1.5.7: RW or RAO). Model: RW, reset 1.
3. **VTOR implemented bits** (Cortex-M4 GUG table 4-16: TBLOFF holds offset bits [29:7]).
   Model: mask 0x3FFF_FF80 on M3/M4; the Cortex-M0 has no VTOR (vector base =
   `Config::reset_vtor`, remapping is the SoC's).
4. **CPUID of the LPC4350 M4 and LPC40xx parts**: the TRM gives r0p0 0x410FC240; parts ship
   r0p1. Model: 0x410FC241 (M4), 0x412FC231 (M3 r2p1), 0x410CC200 (M0); configurable.
5. **LDM/STM interruption** (B1.5.10): IMPLEMENTATION DEFINED. Model: never interrupted, ICI
   bits never written; an EXC_RETURN with non-zero ICI restarts the instruction.
6. **Late arrival** (B1.5.11): IMPLEMENTATION DEFINED conditions. Model: the highest-priority
   pending exception at the end of stacking is taken with that entry (inputs change only
   between `step` slices).
7. **WFE wake-up by an interrupt** (B1.5.18 "preempts any currently active exceptions"):
   compared with the active exceptions' priority only (PRIMASK/BASEPRI ignored, like WFI).
8. **ICSR.VECTPENDING** (B3.2.4): highest-priority pending enabled exception, masks ignored.
9. **SP[1:0]** (A5.1.3: SBZP, writing non-zero UNPREDICTABLE, reads zero). Model: always zero,
   a non-zero write is reported.
10. **Stacked return address with bit 0 set** (B1.5.8 PopStack UNPREDICTABLE): bit 0 ignored
    as observed on M3/M4 (RTOS task start); reported as info.
11. **Buffered store faults**: store bus errors are imprecise unless ACTLR.DISDEFWBUF, the
    target is Strongly-ordered (MPU TEX/C/B = 0) or the access is stacking. CCR.BFHFNMIGN at priority -1 or -2
    ignores precise ones only (B1.5.15): BFSR and BFAR record them, and the instruction goes on; the value read
    is UNKNOWN on a unit and 0 here. The imprecise one of a buffered store becomes pending there too.
12. **SysTick external reference** (B3.3.3): SoC-specific. Model: one tick every
    `Config::systick_ext_div` core cycles; 0 = no reference (counter stops with CLKSOURCE=0).
13. **ACTLR.DISFPCA / DISOOFP** (Cortex-M4 TRM 4.3.1): stored, no effect.
14. **Sleep-on-exit** (B1.5.8 pseudocode `NestedActivation == 0` cannot be true for a valid
    return): model sleeps when returning to Thread with no exception left active; the frame is
    unstacked first (re-stacked identically on wake-up).
15. **FPB breakpoint with halting debug and DebugMonitor both disabled** (C1.5:
    IMPLEMENTATION DEFINED whether it is generated). Model: generated, taken like BKPT
    (DebugMonitor if enabled and of sufficient priority, else HardFault with HFSR.DEBUGEVT,
    lockup at priority < 0); same for the Armv6-M BPU (escalates to HardFault).
16. **FPB flash patch remap** (FP_COMPn REPLACE = 00, literal comparators): not modelled; an
    enabled remap comparator is reported and ignored.
17. **DWT matching details**: unaligned accesses are compared over all their bytes (C1.8.1
    permits stopping at the word boundary); vector reads and debugger accesses never match;
    data value match is inexact (C1.8.1 DataValueMatch) on comparator 1 only (Cortex-M4 TRM
    9.2); DWT_MASK holds 5 bits and debugger-allocated watchpoints use at most 32 KiB; PC match
    is modelled for ranges up to 4 KiB. Trace packet, CMPMATCH and cycle-count functions are
    reported and have no effect. The DWT generates events only with DEMCR.TRCENA set.
18. **Watchpoint and PC-match halt point** (C1.8.1: asynchronous, IMPLEMENTATION DEFINED
    return address): Debug state is entered right after the instruction that matched.
19. **Debug units across reset**: FPB, DWT comparators, DEMCR and DHCSR.C_DEBUGEN survive
    `Cpu::reset` (local/system reset); only `Cpu::new` is a power-on reset.

## helixlt-sim (eMMC cut images, `emmc_cut.rs`)

`--emmc-write-log` + `emmc-cut` rebuild what the card model holds after a cut. The card model,
and so the cut images, treat every 512-byte sector as written atomically and independently.
Real eMMC differs in ways no public document specifies per device (JESD84-B50 §6.6.25 defines
only what reliable write guarantees):

1. **Page size.** NAND programs pages of 4-16 KiB; a cut can damage the whole page a sector
   shares with neighbours written in the same or an earlier command. Not modelled: only
   sector N is torn.
2. **Paired pages (MLC/TLC).** Programming an upper page can corrupt the lower page of the same
   cells, written earlier, possibly by a command that had completed long before. Not modelled:
   writes < N are always intact.
3. **FTL metadata.** A cut during the device's mapping-table update can roll back or lose
   recently completed writes, or make unrelated logical sectors read stale data. Not modelled.
4. **Reliable write** (CMD23 bit 31, §6.6.25): the device guarantees old-or-new per sector (or
   per the whole transfer with EXT_CSD WR_REL_SET). The card model accepts the flag and ignores
   it; the log does not record it, so a test cannot restrict tear modes to the guaranteed ones.
5. **Tearing granularity.** `--tear partial@K` keeps bytes 0..K new and the rest old,
   `partial-old@K` the reverse; the real granularity (bytes, ECC chunks, pages), the order in
   which a sector's bytes are programmed, and the content of a torn sector (old, new, erased,
   uncorrectable ECC read error) are unknown. `emmc-cut` offers no read-error mode, since an
   image cannot hold one; `run --emmc-read-error` injects it (item 8).
6. **Cache and power-off notification** (EXT_CSD CACHE_CTRL, POWER_OFF_NOTIFICATION): the model
   has no cache, so a completed write is always durable.
7. **Erase under power loss**: a logged erase is applied whole or not at all.
8. **Uncorrectable read errors** (`run --emmc-read-error`). The standard defines
   DEVICE_ECC_FAILED (card status bit 21, found during execution, so reported in the next
   response) and, for an error during a multiple-block read, that the device stops sending and
   waits in the data state for CMD12. Kind `timeout` does the same for a single-block read, where
   devices may differ; `timeout-tran` is the device that returns to the transfer state by itself.
   UM10503 §21.7.2 has the host controller send its auto-stop after all bytes are transferred
   and leaves the stop after a data error to the software (§21.7.4.6); whether it still sends one
   after a data read time-out is not said, and the controller model sets auto-command-done
   without the card seeing a CMD12. `timeout-tran` covers that case too. Unknown per device: whether
   it reports ECC_FAILED or only the general ERROR bit, whether it sends the uncorrected data
   with a good CRC (then no error is visible at all), how long it retries first (the model:
   not at all), whether a write heals the sector, and whether a whole page (4-16 KiB) fails
   together; use `+COUNT` for that. The host's data time-out comes after TMOUT[31:8] card clocks.
   What "the card does not answer" assumes about the card, for a single-block read (CMD17):
   - It answers the command itself with a good R1 (state tran, no error), and only the data block is missing.
     A card that is silent altogether gives RTO instead.
   - It never sends the start bit, however long the host waits. The standard gives the card ten times its
     typical access time to finish or give up (JESD84-A43 §7.7.2); a card may also recover the data late.
   - It stays in the data state, answers every CMD13 there (R1 with CURRENT_STATE = 5, READY_FOR_DATA = 1), and
     leaves it only with CMD12, CMD0, a reset or a power cycle. JESD84-A43 says "remain in the Data State" for an
     error during a multiple block read only. For errors found during execution it says in general that "the
     execution is terminated" (§7.12), and for CMD17 that the card returns to the transfer state after the
     transfer. Neither settles a single block that never comes. **Firmware that polls CMD13 for the transfer state
     without a limit and without CMD12 hangs or goes on by this assumption alone** (seen with the maker's
     firmware in the simulator). A measurement needs a card
     with a sector that it cannot read.
   - DEVICE_ECC_FAILED is in the first R1 after the time-out, and only there.

## helixlt-sim (verdict, `verdict.rs`)

1. **Stopping PC hooks shift core timing.** With `Cpu::add_pc_hook` on two adjacent instructions
   of a loop (`nop; b`), the host M4 ran about 0.5 % fewer cycles in the same simulated time than
   a plain run (1 845 270 vs 1 854 360 cycles in 10 ms); with one hook per loop the counts were
   equal. The cause was not found (a slice that ends one instruction after a resume, then
   re-aligned to the clock grid, is the suspect). `--verdict` therefore uses the counting bit
   (`add_pc_count`), which never stops the core and leaves the timing unchanged; the stopping
   hook is still used by the panel IAP HLE and the test harness.
2. **Fault detection is sampled.** HardFault and the fault handlers (IPSR 3-6, Armv7-M ARM B1.5.2)
   are seen by sampling IPSR after every main-loop step (at most 1 ms apart). A handler that
   returns or resets the chip within one step is missed unless the rules name its address.
3. **"Configured" is read from the bus.** `usb-configured` is the status stage of a
   SET_CONFIGURATION with a non-zero value (USB 2.0 §9.4.7) on the run's USB host, not the
   firmware's own state; a device that accepts the request and then fails is still counted.
4. **USB/IP runs are not bit-reproducible after enumeration.** The USB/IP client's requests reach
   the simulated bus at times set by the client's wall clock, so two runs of the same update
   differ in simulated times from the first client request on (contents of the service exchange
   and of every eMMC write stay identical). Equivalence checks of two configurations therefore
   compare the run before the first client request byte for byte, and the exchange and written
   data after it by content; a fully deterministic check uses the scripted USB host.

