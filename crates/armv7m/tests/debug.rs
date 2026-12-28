// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! FPB/BPU breakpoints and DWT watchpoints: debugger allocation limits, halting, DebugMonitor
//! and HardFault routing (Armv7-M ARM C1.5, C1.8, C1.11; Armv6-M ARM C1.5, C1.7, C1.8).
mod common;
use common::*;

/// movs r0,#1 ; movs r1,#2 ; movw r2,#0x1000 ; str r0,[r2] ; ldr r3,[r2] ; adds r1,#1 ; b .
/// (0x200, 0x202, 0x204, 0x208 str, 0x20a ldr, 0x20c adds, 0x20e b)
const MAIN: &[u8] = &[
    0x01, 0x20, 0x02, 0x21, 0x41, 0xf2, 0x00, 0x02, 0x10, 0x60, 0x13, 0x68, 0x01, 0x31, 0xfe, 0xe7,
];
/// (at 0x200) movs r0,#0 ; movw r2,#0x1000 ; 0x206: adds r0,#1 ; str r0,[r2] ; cmp r0,#200 ; bne 0x206 ; b .
const LOOP: &[u8] = &[
    0x00, 0x20, 0x41, 0xf2, 0x00, 0x02, 0x01, 0x30, 0x10, 0x60, 0xc8, 0x28, 0xfb, 0xd1, 0xfe, 0xe7,
];
/// adds r5,#1 ; movw r1,#0x2000 ; movt r1,#0xe000 ; movs r3,#2 ; str r3,[r1] ; bx lr
/// (DebugMonitor handler: counts and disables the FPB)
const MON: &[u8] = &[
    0x01, 0x35, 0x42, 0xf2, 0x00, 0x01, 0xce, 0xf2, 0x00, 0x01, 0x02, 0x23, 0x0b, 0x60, 0x70, 0x47,
];
/// movs r0,#1 ; movs r1,#2 ; adds r1,#1 ; b .   (Armv6-M)
const MAIN0: &[u8] = &[0x01, 0x20, 0x02, 0x21, 0x01, 0x31, 0xfe, 0xe7];

const DFSR: u32 = 0xE000_ED30;
const DHCSR: u32 = 0xE000_EDF0;
const DEMCR: u32 = 0xE000_EDFC;
const HFSR: u32 = 0xE000_ED2C;
const FP_CTRL: u32 = 0xE000_2000;
const FP_COMP0: u32 = 0xE000_2008;
const DWT_COMP0: u32 = 0xE000_1020;
const DWT_FUNCTION0: u32 = 0xE000_1028;

fn main_m4() -> M {
    let mut m = M::m4();
    m.load(0x200, MAIN)
        .load(0x500, MON)
        .vector(12, 0x500)
        .reset();
    m
}

/// Run with `step` (block cache, JIT if enabled) until a stop other than the budget.
fn run(m: &mut M, budget: u64) -> StopReason {
    let mut used = 0;
    while used < budget {
        used += m.cpu.step(&mut m.bus, (budget - used).min(37));
        let r = m.cpu.stop_reason();
        if r != StopReason::Budget {
            return r;
        }
    }
    StopReason::Budget
}

/// Inserting a hardware breakpoint programs an FPB comparator and enables the unit.
// TRLC-LINKS: REQ-SIM-008
#[test]
fn fpb_breakpoint_programs_the_comparator() {
    let mut m = main_m4();
    assert!(m.cpu.hw_breakpoint(0x20a, true));
    assert_eq!(
        (m.ppb_r(FP_COMP0), m.ppb_r(FP_CTRL) & 1),
        (0x8000_0209, 1),
        "upper halfword of word 0x208, FPB enabled"
    );
    // removing frees the comparator
    assert!(m.cpu.hw_breakpoint(0x20a, false));
    assert_eq!(m.ppb_r(FP_COMP0) & 1, 0);
}

/// The main program halted at a hardware breakpoint on 0x20a.
fn halted_at_breakpoint() -> M {
    let mut m = main_m4();
    assert!(m.cpu.hw_breakpoint(0x20a, true));
    assert_eq!(run(&mut m, 100), StopReason::Breakpoint(0x20a));
    m
}

/// A hardware breakpoint halts before the instruction (DFSR.BKPT, DHCSR.S_HALT).
// TRLC-LINKS: REQ-SIM-008
#[test]
fn fpb_breakpoint_halts_before_the_instruction() {
    let mut m = halted_at_breakpoint();
    assert_eq!((m.cpu.pc(), m.r(3)), (0x20a, 0), "not executed");
    assert_eq!(m.ppb_r(DFSR) & 2, 2);
    assert_eq!(
        m.ppb_r(DHCSR) & 0x2_0003,
        0x2_0003,
        "C_DEBUGEN, C_HALT, S_HALT"
    );
}

/// Continuing from a hardware breakpoint executes the instruction and runs on.
// TRLC-LINKS: REQ-SIM-008
#[test]
fn fpb_breakpoint_resume_executes_the_instruction() {
    let mut m = halted_at_breakpoint();
    assert_eq!(run(&mut m, 50), StopReason::Budget);
    assert_eq!((m.r(3), m.cpu.pc()), (1, 0x20e));
    assert_eq!(m.ppb_r(DHCSR) & 0x2_0002, 0);
}

/// The debugger gets as many hardware breakpoints as silicon has (M4), in the Code region
/// only.
// TRLC-LINKS: REQ-SIM-008
#[test]
fn hardware_breakpoint_limits() {
    let mut m = main_m4();
    for k in 0..6 {
        assert!(m.cpu.hw_breakpoint(0x1000 + 4 * k, true));
    }
    assert!(
        !m.cpu.hw_breakpoint(0x2000, true),
        "M4 has 6 instruction comparators"
    );
    let again = m.cpu.hw_breakpoint(0x1000, true);
    assert!(
        again && m.cpu.hw_breakpoint(0x1000, false),
        "re-insert, remove"
    );
    assert!(
        !m.cpu.hw_breakpoint(0x2000_0000, true),
        "FPB matches the Code region only"
    );
    assert!(m.cpu.hw_breakpoint(0x1FFF_FFFE, true));
}

/// The M0 BPU has 4 comparators.
// TRLC-LINKS: REQ-SIM-008
#[test]
fn hardware_breakpoint_limits_m0() {
    let mut m0 = M::m0();
    for k in 0..4 {
        assert!(m0.cpu.hw_breakpoint(0x1000 + 4 * k, true));
    }
    assert!(
        !m0.cpu.hw_breakpoint(0x2000, true),
        "M0 has 4 BPU comparators"
    );
    assert_eq!(m0.ppb_r(FP_CTRL), 0x41, "BP_CTRL NUM_CODE 4, enabled");
}

/// Armv6-M BPU breakpoint, halting.
// TRLC-LINKS: REQ-SIM-008
#[test]
fn bpu_breakpoint_on_m0() {
    let mut m = M::m0();
    m.load(0x200, MAIN0).reset();
    assert!(m.cpu.hw_breakpoint(0x204, true));
    assert_eq!(run(&mut m, 100), StopReason::Breakpoint(0x204));
    assert_eq!(m.r(1), 2);
    let after = run(&mut m, 20);
    assert_eq!((after, m.r(1)), (StopReason::Budget, 3));
}

/// A breakpoint inserted into code that already runs from the block cache (and the JIT)
/// still hits.
// TRLC-LINKS: REQ-SIM-008
#[test]
fn breakpoint_in_hot_code() {
    let mut m = M::m4();
    m.load(0x200, LOOP).reset();
    for _ in 0..10 {
        m.cpu.step(&mut m.bus, 40);
    }
    let r0 = m.r(0);
    assert!(r0 > 20 && r0 < 200, "{r0}");
    assert!(m.cpu.hw_breakpoint(0x208, true));
    assert_eq!(run(&mut m, 100), StopReason::Breakpoint(0x208));
    let r = m.r(0);
    assert_eq!(m.bus.read32(0x1000), r - 1, "the store has not executed");
    let again = run(&mut m, 100);
    assert_eq!((again, m.r(0)), (StopReason::Breakpoint(0x208), r + 1));
    assert!(m.cpu.hw_breakpoint(0x208, false));
    let done = run(&mut m, 2000);
    assert_eq!((done, m.bus.read32(0x1000)), (StopReason::Budget, 200));
}

/// A write watchpoint halts after the store, reporting the data address; DWT_FUNCTION.MATCHED
/// is set and clears on read.
// TRLC-LINKS: REQ-SIM-008
#[test]
fn dwt_write_watchpoint_halts_after_the_store() {
    let mut m = main_m4();
    assert!(m.cpu.hw_watchpoint((0x1000, 4), 1, true));
    assert_eq!(m.ppb_r(DEMCR) & (1 << 24), 1 << 24, "TRCENA");
    assert_eq!(run(&mut m, 100), StopReason::Watchpoint(0x1000));
    assert_eq!(
        (m.cpu.pc(), m.bus.read32(0x1000), m.ppb_r(DFSR) & 4),
        (0x20a, 1, 4),
        "after the store, DFSR.DWTTRAP"
    );
    let function = (m.ppb_r(DWT_FUNCTION0), m.ppb_r(DWT_FUNCTION0));
    assert_eq!(function, ((1 << 24) | 6, 6), "MATCHED clears on read");
}

/// A load does not hit a write watchpoint.
// TRLC-LINKS: REQ-SIM-008
#[test]
fn dwt_write_watchpoint_ignores_reads() {
    let mut m = main_m4();
    assert!(m.cpu.hw_watchpoint((0x1000, 4), 1, true));
    assert_eq!(run(&mut m, 100), StopReason::Watchpoint(0x1000));
    assert_eq!(run(&mut m, 30), StopReason::Budget);
    assert_eq!(m.r(3), 1);
}

/// A read watchpoint on a byte of the word halts after the load.
// TRLC-LINKS: REQ-SIM-008
#[test]
fn dwt_read_watchpoint_halts_after_the_load() {
    let mut m = main_m4();
    assert!(m.cpu.hw_watchpoint((0x1002, 1), 2, true));
    assert_eq!(run(&mut m, 100), StopReason::Watchpoint(0x1000));
    assert_eq!((m.cpu.pc(), m.r(3)), (0x20c, 1), "after the load");
}

/// The debugger gets 4 (M4) / 2 (M0) watchpoints, each a power-of-two aligned range.
// TRLC-LINKS: REQ-SIM-008
#[test]
fn hardware_watchpoint_limits() {
    let mut m = main_m4();
    assert!(
        !m.cpu.hw_watchpoint((0x1000, 3), 1, true),
        "length not a power of two"
    );
    assert!(!m.cpu.hw_watchpoint((0x1002, 4), 1, true), "not aligned");
    for k in 0..4 {
        assert!(m.cpu.hw_watchpoint((0x1000 + 0x10 * k, 16), 3, true));
    }
    assert!(!m.cpu.hw_watchpoint((0x2000, 4), 1, true));
    assert_eq!(m.ppb_r(DWT_COMP0 + 4), 4, "MASK = log2(16)");
    let mut m0 = M::m0();
    assert!(m0.cpu.hw_watchpoint((0x1000, 4), 1, true));
    assert!(m0.cpu.hw_watchpoint((0x1004, 4), 1, true));
    assert!(!m0.cpu.hw_watchpoint((0x1008, 4), 1, true));
}

/// Without a debugger a firmware-programmed FPB breakpoint is taken like BKPT: HardFault
/// (HFSR.DEBUGEVT), or DebugMonitor when DEMCR.MON_EN is set.
// TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
#[test]
fn fpb_breakpoint_without_debugger() {
    let mut m = main_m4();
    m.vector(3, 0x100);
    m.ppb_w(FP_COMP0, 0x8000_0209);
    m.ppb_w(FP_CTRL, 3);
    m.run_to(0x100, 100);
    assert_eq!(m.cpu.st.ipsr, 3);
    assert_eq!(m.ppb_r(HFSR), 1 << 31);
    assert_eq!(
        m.rd32(m.r(13) + 24),
        0x20a,
        "return address: the breakpointed instruction"
    );

    let mut m = main_m4();
    m.ppb_w(FP_COMP0, 0x8000_0209);
    m.ppb_w(FP_CTRL, 3);
    m.ppb_w(DEMCR, 1 << 16);
    m.run_to(0x20e, 200);
    assert_eq!(m.r(5), 1, "monitor ran once");
    assert_eq!(m.r(3), 1, "the instruction ran after the monitor returned");
    assert_eq!(m.ppb_r(DFSR) & 2, 2);
    assert_eq!(m.ppb_r(HFSR), 0);
}

/// Without a debugger a DWT watchpoint pends DebugMonitor (after the access) when enabled,
/// and is otherwise ignored.
// TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
#[test]
fn dwt_watchpoint_without_debugger() {
    let mut m = main_m4();
    m.ppb_w(DEMCR, (1 << 24) | (1 << 16));
    m.ppb_w(DWT_COMP0, 0x1000);
    m.ppb_w(DWT_FUNCTION0, 6);
    m.run_to(0x20e, 200);
    assert_eq!(m.r(5), 1, "one monitor entry for the store");
    assert_eq!(m.ppb_r(DFSR) & 4, 4);

    let mut m = main_m4();
    m.ppb_w(DEMCR, 1 << 24);
    m.ppb_w(DWT_COMP0, 0x1000);
    m.ppb_w(DWT_FUNCTION0, 7);
    m.run_to(0x20e, 200);
    assert_eq!(m.r(5), 0);
    assert_eq!(m.ppb_r(DWT_FUNCTION0) >> 24, 1, "MATCHED is still set");
    assert_eq!(m.ppb_r(DFSR), 0);

    // no TRCENA: the DWT is disabled
    let mut m = main_m4();
    m.ppb_w(DEMCR, 1 << 16);
    m.ppb_w(DWT_COMP0, 0x1000);
    m.ppb_w(DWT_FUNCTION0, 6);
    m.run_to(0x20e, 200);
    assert_eq!(m.r(5), 0);
}

/// DWT PC match halts after the matched instruction; data value match on comparator 1.
// TRLC-LINKS: REQ-SIM-008
#[test]
fn dwt_pc_match_and_data_value_match() {
    let mut m = main_m4();
    m.cpu.set_halting_debug(true);
    m.ppb_w(DEMCR, 1 << 24);
    m.ppb_w(DWT_COMP0, 0x20a);
    m.ppb_w(DWT_FUNCTION0, 4);
    assert_eq!(run(&mut m, 100), StopReason::Halted(0x20a));
    assert_eq!(m.cpu.pc(), 0x20c);
    assert_eq!(m.r(3), 1);

    // comparator 1: word value 1 on writes
    let mut m = main_m4();
    m.cpu.set_halting_debug(true);
    m.ppb_w(DEMCR, 1 << 24);
    m.ppb_w(DWT_COMP0 + 0x10, 1);
    m.ppb_w(DWT_FUNCTION0 + 0x10, 0x100 | (2 << 10) | (1 << 12) | 6);
    assert_eq!(run(&mut m, 100), StopReason::Watchpoint(0x1000));
    assert_eq!(m.cpu.pc(), 0x20a);
    // value 2 does not match
    let mut m = main_m4();
    m.cpu.set_halting_debug(true);
    m.ppb_w(DEMCR, 1 << 24);
    m.ppb_w(DWT_COMP0 + 0x10, 2);
    m.ppb_w(DWT_FUNCTION0 + 0x10, 0x100 | (2 << 10) | (1 << 12) | 6);
    assert_eq!(run(&mut m, 100), StopReason::Budget);
    // DATAVMATCH is RAZ/WI on comparator 0
    m.ppb_w(DWT_FUNCTION0, 0x105);
    assert_eq!(m.ppb_r(DWT_FUNCTION0), 5);
}

/// The FPB and DWT comparators survive a system reset (debug power domain) but halting
/// state does not.
// TRLC-LINKS: REQ-SIM-008
#[test]
fn comparators_survive_system_reset() {
    let mut m = main_m4();
    assert!(m.cpu.hw_breakpoint(0x20a, true));
    assert_eq!(run(&mut m, 100), StopReason::Breakpoint(0x20a));
    m.reset();
    assert_eq!(m.ppb_r(DHCSR) & 3, 1);
    assert_eq!(run(&mut m, 100), StopReason::Breakpoint(0x20a));
}

/// Counted addresses are noted once per execution with the cycle count before the instruction,
/// never stop the core, leave its timing unchanged, and are not counted twice when a stopping
/// hook at the same address resumes.
// TRLC-LINKS: REQ-SIM-043
#[test]
fn counted_pcs_do_not_stop_or_double_count() {
    let plain = {
        let mut m = M::m4();
        m.load(0x200, LOOP).reset();
        m.run_to(0x20e, 100_000);
        m.cpu.cycles()
    };
    let mut m = M::m4();
    m.load(0x200, LOOP).reset();
    m.cpu.add_pc_count(0x206);
    m.cpu.add_pc_count(0x208);
    m.run_to(0x20e, 100_000);
    assert_eq!(m.cpu.cycles(), plain, "counting does not change the timing");
    let c = m.cpu.take_pc_counts();
    assert_eq!(c.len(), 400);
    assert!(c.windows(2).all(|w| w[0].1 < w[1].1), "cycles increase");
    assert!(m.cpu.take_pc_counts().is_empty(), "taken");

    let mut m = M::m4();
    m.load(0x200, LOOP).reset();
    m.cpu.add_pc_count(0x206);
    m.cpu.add_pc_hook(0x206);
    let mut stops = 0;
    loop {
        match run(&mut m, 100_000) {
            StopReason::PcHook(0x206) => stops += 1,
            r => panic!("{r:?}"),
        }
        if stops == 200 {
            break;
        }
    }
    assert_eq!(
        m.cpu.take_pc_counts().len(),
        199,
        "the stopped instruction is not counted yet"
    );
    run(&mut m, 50);
    assert_eq!(m.cpu.take_pc_counts().len(), 1, "counted once on resume");
}
