// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! The result of a run does not depend on how it is cut into `step` calls: exception entry
//! is decided at each instruction boundary by priority (Armv7-M ARM B1.5.4 "Exception
//! priorities and preemption", B1.5.11 late arrival, B1.5.12 tail-chaining), whatever the
//! step budgets. Here SysTick wraps while the program keeps setting ICSR.PENDSVSET.
mod common;
use common::*;

/// ldr r3, =0xE000E000 ; movs r0, #50 ; str r0, [r3, #0x14] ; movs r0, #0 ;
/// str r0, [r3, #0x18] ; movs r0, #7 ; str r0, [r3, #0x10] ; cpsie i ;
/// mov.w r2, #0x10000000 ; loop: str r2, [r3, #3332] (ICSR.PENDSVSET) ; {nop x k} ;
/// adds r6, #1 ; b loop
const MAIN: [&[u8]; 4] = [
    &[
        0x06, 0x4b, 0x32, 0x20, 0x58, 0x61, 0x00, 0x20, 0x98, 0x61, 0x07, 0x20, 0x18, 0x61, 0x62,
        0xb6, 0x4f, 0xf0, 0x80, 0x52, 0xc3, 0xf8, 0x04, 0x2d, 0x01, 0x36, 0xfb, 0xe7, 0x00, 0xe0,
        0x00, 0xe0,
    ],
    &[
        0x07, 0x4b, 0x32, 0x20, 0x58, 0x61, 0x00, 0x20, 0x98, 0x61, 0x07, 0x20, 0x18, 0x61, 0x62,
        0xb6, 0x4f, 0xf0, 0x80, 0x52, 0xc3, 0xf8, 0x04, 0x2d, 0x00, 0xbf, 0x01, 0x36, 0xfa, 0xe7,
        0x00, 0xbf, 0x00, 0xe0, 0x00, 0xe0,
    ],
    &[
        0x07, 0x4b, 0x32, 0x20, 0x58, 0x61, 0x00, 0x20, 0x98, 0x61, 0x07, 0x20, 0x18, 0x61, 0x62,
        0xb6, 0x4f, 0xf0, 0x80, 0x52, 0xc3, 0xf8, 0x04, 0x2d, 0x00, 0xbf, 0x00, 0xbf, 0x01, 0x36,
        0xf9, 0xe7, 0x00, 0xe0, 0x00, 0xe0,
    ],
    &[
        0x08, 0x4b, 0x32, 0x20, 0x58, 0x61, 0x00, 0x20, 0x98, 0x61, 0x07, 0x20, 0x18, 0x61, 0x62,
        0xb6, 0x4f, 0xf0, 0x80, 0x52, 0xc3, 0xf8, 0x04, 0x2d, 0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf,
        0x01, 0x36, 0xf8, 0xe7, 0x00, 0xbf, 0x00, 0xe0, 0x00, 0xe0,
    ],
];
/// movw r0, #0x1ffc ; ldr r1, [r0] ; adds r1, #4 ; str r1, [r0] ; movs r3, #14 ;
/// str r3, [r0, r1] ; bx lr   (appends 14; the SysTick handler appends 15)
const PENDSV: &[u8] = &[
    0x41, 0xf6, 0xfc, 0x70, 0x01, 0x68, 0x04, 0x31, 0x01, 0x60, 0x0e, 0x23, 0x43, 0x50, 0x70, 0x47,
];
const SYSTICK: &[u8] = &[
    0x41, 0xf6, 0xfc, 0x70, 0x01, 0x68, 0x04, 0x31, 0x01, 0x60, 0x0f, 0x23, 0x43, 0x50, 0x70, 0x47,
];

const SHPR3: u32 = 0xE000_ED20;
const TOTAL: u64 = 30_000;

#[derive(Clone, Copy, Debug)]
enum Tier {
    Instr,
    Block,
    #[cfg(feature = "jit")]
    Jit,
}

fn machine(k: usize, shpr3: u32, tier: Tier) -> M {
    let mut m = M::m4();
    m.load(0x200, MAIN[k])
        .load(0x300, PENDSV)
        .load(0x340, SYSTICK)
        .vector(14, 0x300)
        .vector(15, 0x340)
        .reset();
    m.ppb_w(SHPR3, shpr3);
    m.cpu.jit_enabled = false;
    match tier {
        // the per-instruction path (as with tracing)
        Tier::Instr => m.cpu.set_trace(Some(Box::new(|_: &TraceRec| {}))),
        Tier::Block => {}
        #[cfg(feature = "jit")]
        Tier::Jit => m.cpu.jit_enabled = true,
    }
    m
}

/// Run to TOTAL cycles with the given budgets (cycled); the observable result.
fn run((k, shpr3): (usize, u32), tier: Tier, budgets: &[u64]) -> (State, Vec<u32>) {
    let mut m = machine(k, shpr3, tier);
    let mut i = 0;
    while m.cpu.st.cycles < TOTAL {
        let b = budgets[i % budgets.len()].min(TOTAL - m.cpu.st.cycles);
        m.cpu.step(&mut m.bus, b);
        i += 1;
    }
    let n = m.rd32(0x1FFC) / 4;
    let log = (1..=n).map(|j| m.rd32(0x1FFC + 4 * j)).collect();
    (m.cpu.snapshot(), log)
}

fn tiers() -> Vec<Tier> {
    vec![
        Tier::Instr,
        Tier::Block,
        #[cfg(feature = "jit")]
        Tier::Jit,
    ]
}

// TRLC-LINKS: REQ-SIM-001, REQ-SIM-005, REQ-SIM-007
#[test]
fn exception_choice_does_not_depend_on_step_budgets() {
    let mut rng = 0x1234_5678_9abc_def1u64;
    let mut random = vec![];
    for _ in 0..200 {
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        random.push(1 + (rng >> 40) % 97);
    }
    let patterns: Vec<Vec<u64>> = vec![vec![1000], vec![1], vec![7], vec![23], random];
    // SysTick above, equal to and below PendSV in priority
    for shpr3 in [0x4080_0000u32, 0x8080_0000, 0xC080_0000] {
        for k in 0..MAIN.len() {
            check_all_tiers((k, shpr3), &patterns);
        }
    }
}

/// Every tier and budget pattern gives the per-instruction result of program `k`.
fn check_all_tiers((k, shpr3): (usize, u32), patterns: &[Vec<u64>]) {
    let reference = run((k, shpr3), Tier::Instr, &patterns[0]);
    let rlog = &reference.1;
    assert!(
        rlog.contains(&14) && rlog.contains(&15),
        "both handlers ran"
    );
    for tier in tiers() {
        for p in patterns {
            let what = format!("k {k} shpr3 {shpr3:#x} {tier:?} budgets {:?}", &p[..1]);
            assert_same_run(&run((k, shpr3), tier, p), &reference, &what);
        }
    }
}

/// Same exception order, counters, registers and NVIC state.
fn assert_same_run((s, log): &(State, Vec<u32>), (rs, rlog): &(State, Vec<u32>), what: &str) {
    assert_eq!(log, rlog, "{what}: exception order");
    assert_eq!(
        (s.cycles, s.instret),
        (rs.cycles, rs.instret),
        "{what}: cycles, instret"
    );
    assert_eq!(s.r, rs.r, "{what}: registers");
    assert_eq!(
        (&s.nvic.pending, &s.nvic.active),
        (&rs.nvic.pending, &rs.nvic.active),
        "{what}: pending, active"
    );
}

/// The case found in the board: PENDSVSET written while SysTick (higher priority) falls due
/// during PendSV's stacking. SysTick takes that entry (late arrival, B1.5.11); the PendSV
/// handler follows once SysTick returns (tail-chain, B1.5.12).
// TRLC-LINKS: REQ-SIM-005
#[test]
fn systick_due_during_pendsv_stacking_arrives_late() {
    for budgets in [vec![1000u64], vec![1]] {
        let mut m = machine(1, 0x4080_0000, Tier::Block);
        while m.cpu.st.cycles < 120 {
            m.cpu.step(&mut m.bus, budgets[0]);
        }
        // PendSV for the first PENDSVSET; at the second SysTick arrives late, then PendSV
        let log: Vec<u32> = (0..3).map(|j| m.rd32(0x2000 + 4 * j)).collect();
        assert_eq!(log, [14, 15, 14], "budgets {budgets:?}");
    }
}
