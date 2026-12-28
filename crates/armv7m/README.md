# armv7m

Interpreters for the Arm M-profile cores of the Helix LT: Cortex-M4F (LPC4350 host M4, LPC407x
panel), Cortex-M3 (LPC177x/178x panel) and Cortex-M0 (LPC4350 M0 coprocessor).

Sources: Armv7-M Architecture Reference Manual ARM DDI 0403E.e; Armv6-M Architecture Reference
Manual ARM DDI 0419E; Cortex-M4 TRM ARM DDI 0439B; Cortex-M0 TRM ARM DDI 0432C; Cortex-M4
Devices Generic User Guide ARM DUI 0553A. Code comments cite sections.

## Modelled

- **Instruction set**: every Armv7E-M Thumb/Thumb-2 encoding (A5.2, A5.3) including DSP/SIMD
  (parallel add/sub, saturating, halving, SMLAxy/SMLAD/SMMLA families, USADA8, PKH, SEL),
  bit-field, extend, exclusive (LDREX/STREX with a local monitor), IT blocks, table branch.
  Armv6-M as a strict subset (everything else UNDEFINED -> HardFault). UNPREDICTABLE encodings
  execute their natural behaviour and are reported (`Cpu::diags`).
- **FPv4-SP**: all single-precision instructions, bit-exact soft float following the ARM ARM
  pseudocode (FPRound with all four rounding modes, flush-to-zero for inputs (IDC) and outputs
  (UFC), default NaN, NaN propagation order, all cumulative flags, fused VFMA family, half
  precision with AHP). FPv5 and double-precision arithmetic are UNDEFINED. VLDM/VSTM/VMOV with
  D registers (D0-D15).
- **Memory access**: unaligned LDR/STR/LDRH/STRH split into the byte/halfword transfers the M4
  makes (TRM 3.3.2), UNALIGNED faults for MemA accesses and with CCR.UNALIGN_TRP, bit-band
  aliases (M3/M4) as read or read-modify-write of the target, PPB handled in the core, every bus
  access issued exactly once (no replay), wait cycles from the bus added.
- **Exception model**: NVIC (configurable IRQ count and priority bits, level and pulse
  inputs), SCB (VTOR, AIRCR with PRIGROUP, SYSRESETREQ, VECTRESET, VECTCLRACTIVE, SCR, CCR,
  SHPR, SHCSR, CFSR/HFSR/MMFAR/BFAR/DFSR), priority escalation, lockup, PRIMASK/FAULTMASK/
  BASEPRI/BASEPRI_MAX, MSP/PSP/CONTROL rules, entry with 8-byte realignment, return with all
  integrity checks (INVPC), tail-chaining, late arrival (highest pending exception at the end of
  stacking), derived exceptions on stacking/unstacking and vector read, imprecise BusFault for
  buffered stores (ACTLR.DISDEFWBUF), CCR.BFHFNMIGN, lazy FP stacking (FPCCR, FPCAR, FPDSCR,
  PreserveFPState with its fault rules), sleep-on-exit.
- **Power and events**: WFI (wakes ignoring PRIMASK), WFE with the Event Register, SEV (local
  event + `Bus::send_event` = TXEV), `Cpu::event_in` (RXEV), SEVONPEND, SLEEPDEEP reported via
  `Bus::sleep`.
- **System timer and MPU**: SysTick (core clock, or an external reference with
  `Config::systick_ext_div`), PMSAv7 MPU checks (regions, subregions, AP, XN, PRIVDEFENA,
  HFNMIENA), default-map XN regions.
- **Debug/observability**: DWT CYCCNT/EXCCNT/SLEEPCNT/FOLDCNT, ITM stimulus ports
  (`Bus::itm_write`), instruction trace (`Cpu::set_trace`: cycles, pc, disassembly, changed
  registers), GDB remote stub (`gdb` module; registers incl. D0-D15/FPSCR/MSP/PSP/masks,
  memory, software/hardware breakpoints, watchpoints, step, continue, Ctrl-C), PC hooks for
  high-level ROM emulation, snapshot/restore of the complete state.
- **Breakpoint and watchpoint units** (`debug.rs`): FPB (M3/M4, 6 instruction comparators)
  and BPU (M0, 4) breakpoints, DWT comparators (M4 4, M0 2) with address masks, PC match and
  (comparator 1) data value match, DWT_FUNCTION.MATCHED; debug events halt with
  DHCSR.C_DEBUGEN (`StopReason::Breakpoint` before the instruction, `Watchpoint`/`Halted`
  after it, DFSR, DHCSR.S_HALT), else go to DebugMonitor or HardFault per C1.5. gdb `Z1`
  programs a free FPB comparator and `Z2`-`Z4` a DWT comparator the way a probe does, so their
  number, the Code-region limit and the power-of-two ranges are those of silicon; `Z0` stays an
  unlimited simulator breakpoint.
- **Polling-loop detection** (`poll.rs`): `set_poll_detect`, `StopReason::Polling`,
  `poll_loop`, `skip_poll` let the board skip iterations of a loop spinning on one peripheral
  register, with exactly the state executing them gives.

## Not modelled (reported where software can observe it)

- DCRSR register transfer, vector catch, halting/monitor stepping (DHCSR.C_STEP,
  DEMCR.MON_STEP), FPB flash patch remap, DWT trace packets/CMPMATCH/cycle-count match. Writes
  that enable them produce a diagnostic.
- TPIU, ETM, ROM table (0xE004_0000 and up go to the bus; the board decides).
- Interruptible LDM/STM continuation (EPSR.ICI): load/store multiple instructions are never
  interrupted (allowed by B1.5.10); interrupt latency is therefore up to the LDM/STM length
  longer than on silicon.
- The M4 write buffer is not timed (stores complete immediately); only its fault behaviour
  (imprecise BusFault) is modelled.
- Unprivileged access to the ITM is subject to ITM_TPR; other ITM/DWT trace output formatting.

## Timing (REQ-SIM-010)

Cycle counts follow Cortex-M4 TRM tables 3-1, 3-2, 7-1 (Cortex-M0 TRM table 3-1 for the M0)
for zero wait states, plus the wait cycles the bus returns. Effects not modelled exactly, with
the maximum error they introduce:

| effect | model | bound |
|---|---|---|
| branch pipeline refill P (1..3) | 1 for a word-aligned target, 2 otherwise | <= 2 cycles per taken branch |
| load/store pipelining (TRM 3.3.2) | LDR 1 cycle after a load/store without address dependency, STR imm 1 | <= 1 cycle per access |
| SDIV/UDIV early termination (2..12) | 2 + quotient bits / 4 | <= 3 cycles per divide |
| Cortex-M3 long multiply (3..5) | 3 when both operands < 2^16, else 5 | <= 2 cycles |
| MRS/MSR/CPS (1 or 2) | MRS 1, MSR 2, CPS 1 | 1 cycle |
| barriers (1+B) | DMB/DSB 1, ISB 3 | memory-system dependent |
| VDIV/VSQRT out-of-order completion | 14 cycles charged at once | <= 13 cycles if followed by integer code |
| lazy FP preservation, FP frame stacking | 17 cycles | a few cycles |
| exception entry/return/tail-chain | 12/12/6 (M0: 16/16/6) + stacking wait states | late-arrival and pipeline effects, a few cycles |
| instruction fetch wait states | wait of the first fetch, cached with the decoded instruction | depends on the flash accelerator model of the board |
| bus contention (other masters, DMA, multi-layer matrix) | not modelled (board) | board-dependent |
| IT folding | IT costs 0 after a 16-bit instruction (ACTLR.DISFOLD = 0) | 1 cycle |

## Testing

- Unit tests in `src/*` (ALU helpers, FP arithmetic incl. a 200k-case cross-check against host
  IEEE arithmetic in round-to-nearest), `tests/instructions.rs` (hand-computed results from the
  A7.7 pseudocode), `tests/exceptions.rs` (exception model), GDB stub test.
- Differential testing against Unicorn runs outside this repository (dev-only oracle); its
  known deviations (Unicorn ignores MemA alignment, executes NEON/FPv5 on Cortex-M4, has no
  bit-band, skips FP-context creation after a condition-failed FP instruction in an IT block)
  were resolved against the ARM ARM in favour of this crate.

## Speed

Three tiers, all observably identical (same bus accesses, issued once, same cycles, same stop
and interrupt points): a predecoded per-instruction cache (tracing, `step_instruction`, MPU
on), a block cache (up to 64 predecoded ops, IT resolved at build time, invalidated by stores
into code lines and by `Bus::code_stable` = false), and with feature `jit` a Cranelift tier
for blocks run 16 times (`Cpu::jit_threshold`).

The JIT compiles data processing with flags, register shifts, bit-field, extend, multiply
and long multiply, saturation, loads/stores incl. LDRD/STRD and LDM/STM/PUSH/POP, branches
incl. BX/BLX and POP {pc}, and IT blocks of data-processing ops; everything else runs through
an interpreter helper inside the compiled block. Memory goes through the bus's direct
regions (`Bus::direct_region`: plain RAM/flash without a bus call); an access outside them is
done by the interpreter and compiled code continues in the next block. A block that branches
to its own start loops inside compiled code, and blocks continue directly in the compiled
block of their successor (tail calls through chain cells and a computed-target table), with
the dispatcher's checks (cycle limit incl. timer deadline, attention, polling detection).

`cargo bench -p armv7m --features jit` (host perf counters, independent of machine load):
mixed loop 640 MIPS, ALU 1100-1350, loads 830, a two-instruction loop 340-410, calls and
returns 200; interpreter-only about 60-80. `tests/jit.rs` compares the JIT and the
interpreter on random programs (targeted encodings per compiled class, calls, returns, IT
blocks, self-loops, split/read-only/wait-state regions) at random slice boundaries, and is
mutation-checked per class; the Unicorn differential tester also runs through blocks and JIT.
`Cpu::set_profile`/`profile` count instructions by kind and tier (what the fast tiers miss);
`ARMV7M_JIT_DUMP=1` prints the compiled code.

## Use

```rust
use armv7m::{Config, Cpu, FlatBus};
let mut bus = FlatBus::new(0, 0x1000);           // or the board's Bus implementation
let mut cpu = Cpu::new(Config::cortex_m4f(53, 3));
cpu.reset(&mut bus);
let used = cpu.step(&mut bus, 1000);            // cycles; see cpu.stop_reason()
```

`examples/gdbserver.rs` runs a raw image under the GDB stub.
