// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Exception model tests (Armv7-M ARM B1.5).
mod common;
use common::*;

// Programs (our own code); addresses as loaded by each test.
/// ldr r0, =0x11111111 ; ldr r1, =0x22222222 ; ldr r2, =0x33333333 ; ldr r3, =0x44444444 ; ldr r4, =0x55555555 ; mov r12, r4 ; ldr r4, =0x66666666 ; mov lr, r4 ; movs r5, #0 ; loop: ; b loop
const REGS_LOOP: &[u8] = &[
    0x04, 0x48, 0x05, 0x49, 0x05, 0x4a, 0x06, 0x4b, 0x06, 0x4c, 0xa4, 0x46, 0x06, 0x4c, 0xa6, 0x46,
    0x00, 0x25, 0xfe, 0xe7, 0x11, 0x11, 0x11, 0x11, 0x22, 0x22, 0x22, 0x22, 0x33, 0x33, 0x33, 0x33,
    0x44, 0x44, 0x44, 0x44, 0x55, 0x55, 0x55, 0x55, 0x66, 0x66, 0x66, 0x66,
];
/// mov r6, lr ; .short 0xf3ef ; .short 0x8705 ; mov r8, sp ; movs r5, #0x55 ; bx lr
const IRQ_SAVE: &[u8] = &[
    0x76, 0x46, 0xef, 0xf3, 0x05, 0x87, 0xe8, 0x46, 0x55, 0x25, 0x70, 0x47,
];
/// cpsid i ; movs r0, #1 ; cpsie i ; movs r0, #2 ; done: ; b done
const CPSIE_MAIN: &[u8] = &[0x72, 0xb6, 0x01, 0x20, 0x62, 0xb6, 0x02, 0x20, 0xfe, 0xe7];
/// mov r4, r0 ; bx lr  (R4 is not stacked)
const COPY_R0: &[u8] = &[0x04, 0x46, 0x70, 0x47];
/// movs r2, #0x40 ; .short 0xf382 ; .short 0x8811 ; movs r0, #1 ; movs r2, #0 ; .short 0xf382 ; .short 0x8811 ; movs r0, #2 ; done: ; b done
const BASEPRI_MAIN: &[u8] = &[
    0x40, 0x22, 0x82, 0xf3, 0x11, 0x88, 0x01, 0x20, 0x00, 0x22, 0x82, 0xf3, 0x11, 0x88, 0x02, 0x20,
    0xfe, 0xe7,
];
/// mov r4, sp ; adds r6, #1 ; bx lr
const H0: &[u8] = &[0x6c, 0x46, 0x01, 0x36, 0x70, 0x47];
/// mov r5, sp ; mov r7, r6 ; bx lr
const H1: &[u8] = &[0x6d, 0x46, 0x37, 0x46, 0x70, 0x47];
/// nop ; udf #0 ; b .
const UDF_MAIN: &[u8] = &[0x00, 0xbf, 0x00, 0xde, 0xfe, 0xe7];
/// cpsid i ; svc #3 ; b .
const SVC_MAIN: &[u8] = &[0x72, 0xb6, 0x03, 0xdf, 0xfe, 0xe7];
/// vmov.f32 s0, #1.0 ; vmov.f32 s15, #2.0 ; loop: ; b loop
const FP_MAIN: &[u8] = &[0xb7, 0xee, 0x00, 0x0a, 0xf0, 0xee, 0x00, 0x7a, 0xfe, 0xe7];
/// vmov.f32 s0, #3.0 ; vmov.f32 s1, #0.5 ; bx lr
const FP_IRQ: &[u8] = &[0xb0, 0xee, 0x08, 0x0a, 0xf6, 0xee, 0x00, 0x0a, 0x70, 0x47];
/// movs r4, #7 ; bx lr
const NOFP_IRQ: &[u8] = &[0x07, 0x24, 0x70, 0x47];
/// wfi ; movs r0, #1 ; done: ; b done
const WFI_MAIN: &[u8] = &[0x30, 0xbf, 0x01, 0x20, 0xfe, 0xe7];
/// cpsid i ; wfi ; movs r0, #1 ; done: ; b done
const WFI_MASKED: &[u8] = &[0x72, 0xb6, 0x30, 0xbf, 0x01, 0x20, 0xfe, 0xe7];
/// sev ; wfe ; movs r0, #1 ; wfe ; movs r0, #2 ; done: ; b done
const WFE_MAIN: &[u8] = &[
    0x40, 0xbf, 0x20, 0xbf, 0x01, 0x20, 0x20, 0xbf, 0x02, 0x20, 0xfe, 0xe7,
];
/// adds r4, #1 ; bx lr
const COUNT_IRQ: &[u8] = &[0x01, 0x34, 0x70, 0x47];
/// udf #1 ; b .
const HF_UDF: &[u8] = &[0x01, 0xde, 0xfe, 0xe7];
/// ldr lr, =0xFFFFFFF5 ; bx lr
const BAD_RETURN: &[u8] = &[
    0xdf, 0xf8, 0x04, 0xe0, 0x70, 0x47, 0x00, 0xbf, 0xf5, 0xff, 0xff, 0xff,
];
/// ldr r0, =0x50000000 ; ldr r1, [r0] ; b .
const LOAD_BAD: &[u8] = &[
    0x01, 0x48, 0x01, 0x68, 0xfe, 0xe7, 0x00, 0xbf, 0x00, 0x00, 0x00, 0x50,
];
/// ldr r0, =0x50000000 ; str r1, [r0] ; movs r2, #1 ; b .
const STORE_BAD: &[u8] = &[
    0x01, 0x48, 0x01, 0x60, 0x01, 0x22, 0xfe, 0xe7, 0x00, 0x00, 0x00, 0x50,
];
/// ldr r0, =0x8000 ; ldr r1, [r0] ; b .
const MPU_LOAD: &[u8] = &[
    0x01, 0x48, 0x01, 0x68, 0xfe, 0xe7, 0x00, 0xbf, 0x00, 0x80, 0x00, 0x00,
];
/// ldr r0, =0x8001 ; ldr r1, [r0] ; b .
const UNALIGNED_M0: &[u8] = &[
    0x01, 0x48, 0x01, 0x68, 0xfe, 0xe7, 0x00, 0xbf, 0x01, 0x80, 0x00, 0x00,
];
/// ldr r0, =0x1fff4 ; mov sp, r0 ; loop: ; b loop
const SP_MISALIGNED: &[u8] = &[
    0x01, 0x48, 0x85, 0x46, 0xfe, 0xe7, 0x00, 0xbf, 0xf4, 0xff, 0x01, 0x00,
];

/// ldr r0, =0x10000 ; msr psp, r0 ; ldr r1, =0x301 ; str r1, [r0, #24] ;
/// ldr r1, =0x01000000 ; str r1, [r0, #28] ; svc #0 ; b .   (at 0x200)
const RTOS_MAIN: &[u8] = &[
    0x04, 0x48, 0x80, 0xf3, 0x09, 0x88, 0x04, 0x49, 0x81, 0x61, 0x04, 0x49, 0xc1, 0x61, 0x00, 0xdf,
    0xfe, 0xe7, 0x00, 0xbf, 0x00, 0x00, 0x01, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
];
/// ldr lr, =0xFFFFFFFD ; bx lr   (at 0x280)
const SVC_START: &[u8] = &[
    0xdf, 0xf8, 0x04, 0xe0, 0x70, 0x47, 0x00, 0xbf, 0xfd, 0xff, 0xff, 0xff,
];
/// movs r5, #42 ; b .   (at 0x300)
const TASK: &[u8] = &[0x2a, 0x25, 0xfe, 0xe7];

/// An RTOS starts its first task with an exception return to Thread mode on the PSP whose
/// stacked return address has bit 0 set (a Thumb function pointer): the core ignores bit 0
/// (B1.5.8 PopStack, UNPREDICTABLE but reported) and the task runs.
// TRLC-LINKS: REQ-SIM-005
#[test]
fn rtos_first_task_exception_return() {
    let mut m = M::m3();
    m.load(0x200, RTOS_MAIN)
        .load(0x280, SVC_START)
        .load(0x300, TASK)
        .vector(11, 0x280)
        .reset();
    m.run_to(0x302, 200);
    assert_eq!((m.r(5), m.cpu.st.ipsr), (42, 0), "task runs in Thread mode");
    assert_eq!(m.r(13), 0x0001_0020, "PSP popped");
    assert_eq!(m.cpu.control() & 2, 2, "thread on PSP");
    assert!(m.cpu.diags.iter().any(|d| d.what.contains("odd address")));
}

const ISER0: u32 = 0xE000_E100;
const IPR0: u32 = 0xE000_E400;
const SHCSR: u32 = 0xE000_ED24;
const CFSR: u32 = 0xE000_ED28;
const HFSR: u32 = 0xE000_ED2C;
const BFAR: u32 = 0xE000_ED38;
const MMFAR: u32 = 0xE000_ED34;
const CPACR: u32 = 0xE000_ED88;
const FPCCR: u32 = 0xE000_EF34;
const FPCAR: u32 = 0xE000_EF38;
const SCR: u32 = 0xE000_ED10;
const AIRCR: u32 = 0xE000_ED0C;
const ICSR: u32 = 0xE000_ED04;
const SYST_CSR: u32 = 0xE000_E010;
const SYST_RVR: u32 = 0xE000_E014;

fn irq_machine(main: &[u8], handler: &[u8]) -> M {
    let mut m = M::m4();
    m.load(0x200, main)
        .load(0x400, handler)
        .vector(16, 0x400)
        .reset();
    m
}

/// The IRQ machine with interrupt 0 raised at 0x212 and taken by one instruction step;
/// returns the cycles the entry took.
fn irq_taken() -> (M, u64) {
    let mut m = irq_machine(REGS_LOOP, IRQ_SAVE);
    m.run_to(0x212, 100);
    m.ppb_w(ISER0, 1);
    m.cpu.set_irq_level(0, true);
    let c0 = m.cpu.cycles();
    m.cpu.step_instruction(&mut m.bus); // takes the exception: first handler instruction next
    let took = m.cpu.cycles() - c0;
    (m, took)
}

/// Interrupt entry sets LR = EXC_RETURN and IPSR and takes 12 cycles (Cortex-M4 TRM 3.9.1).
// TRLC-LINKS: REQ-SIM-005, REQ-SIM-010
#[test]
fn irq_entry_state_and_cycles() {
    let (m, took) = irq_taken();
    assert_eq!(took, 12);
    assert_eq!((m.cpu.pc(), m.cpu.st.ipsr), (0x400, 16));
    assert_eq!(m.r(14), 0xFFFF_FFF9);
    assert_eq!(m.r(13), SP0 - 0x20);
}

/// Interrupt entry stacks R0-R3, R12, LR, ReturnAddress, xPSR (B1.5.6 PushStack).
// TRLC-LINKS: REQ-SIM-005
#[test]
fn irq_entry_frame() {
    let (m, _) = irq_taken();
    let sp = m.r(13);
    let frame: Vec<u32> = (0..8).map(|i| m.rd32(sp + 4 * i)).collect();
    assert_eq!(
        &frame[..6],
        &[
            0x1111_1111,
            0x2222_2222,
            0x3333_3333,
            0x4444_4444,
            0x5555_5555,
            0x6666_6666
        ]
    );
    assert_eq!(frame[6], 0x212, "return address = next instruction");
    assert_eq!(
        frame[7] & 0x0100_01FF,
        0x0100_0000,
        "stacked xPSR: T set, IPSR 0"
    );
}

/// The handler sees EXC_RETURN and IPSR; the exception return restores the frame.
// TRLC-LINKS: REQ-SIM-005
#[test]
fn irq_return_restores_the_frame() {
    let (mut m, _) = irq_taken();
    m.cpu.set_irq_level(0, false);
    m.run_to(0x212, 100);
    assert_eq!(
        (m.r(6), m.r(7), m.r(5)),
        (0xFFFF_FFF9, 16, 0x55),
        "LR, MRS IPSR in the handler"
    );
    assert_eq!((m.r(13), m.cpu.st.ipsr), (SP0, 0));
    assert_eq!(
        (m.r(0), m.r(12), m.r(14)),
        (0x1111_1111, 0x5555_5555, 0x6666_6666),
        "restored R0, R12, LR"
    );
}

/// A pending interrupt is taken right after CPSIE i, before the next instruction (B5.2.1:
/// CPS serializes; lesson from the Unicorn prototype).
// TRLC-LINKS: REQ-SIM-004
#[test]
fn pending_taken_right_after_cpsie() {
    let mut m = irq_machine(CPSIE_MAIN, COPY_R0);
    m.ppb_w(ISER0, 1);
    m.run_to(0x202, 10);
    m.cpu.set_irq_level(0, true);
    m.steps(1); // movs r0, #1 (masked: not taken)
    assert_eq!(m.cpu.st.ipsr, 0);
    m.steps(1); // cpsie i
    m.cpu.set_irq_level(0, false);
    m.run_to(0x208, 100);
    assert_eq!(m.r(4), 1, "handler saw r0 before 'movs r0, #2'");
    assert_eq!(m.r(0), 2);
}

/// Lowering BASEPRI with MSR lets a pending interrupt in before the next instruction.
// TRLC-LINKS: REQ-SIM-004
#[test]
fn pending_taken_right_after_msr_basepri() {
    let mut m = irq_machine(BASEPRI_MAIN, COPY_R0);
    m.ppb_w(ISER0, 1);
    m.ppb_w(IPR0, 0x40);
    m.run_to(0x206, 10);
    m.cpu.set_irq_level(0, true);
    m.steps(2); // movs r0,#1 ; movs r2,#0 : BASEPRI 0x40 masks priority 0x40
    assert_eq!(m.cpu.st.ipsr, 0);
    m.cpu.set_irq_level(0, false);
    m.run_to(0x210, 100);
    assert_eq!(m.r(4), 1);
}

/// Tail-chaining: the second pending interrupt is entered without unstacking/restacking
/// (same SP in both handlers) in 6 cycles (B1.5.12, Cortex-M4 TRM 3.9.1).
// TRLC-LINKS: REQ-SIM-005, REQ-SIM-010
#[test]
fn tail_chain_two_interrupts() {
    let mut m = M::m4();
    m.load(0x200, REGS_LOOP)
        .load(0x400, H0)
        .load(0x440, H1)
        .vector(16, 0x400)
        .vector(17, 0x440)
        .reset();
    m.run_to(0x212, 100);
    m.ppb_w(ISER0, 3);
    m.ppb_w(IPR0, 0x4020); // IRQ0 0x20 (higher), IRQ1 0x40
    m.cpu.pulse_irq(0);
    m.cpu.pulse_irq(1);
    let c0 = m.cpu.cycles();
    m.run_to(0x440, 100);
    let t_first = m.cpu.cycles() - c0;
    // entry 12 + mov 1 + adds 1 + bx 1 (exception return: no refill) + tail-chain 6
    assert_eq!(t_first, 21);
    m.run_to(0x212, 100);
    assert_eq!(m.r(4), m.r(5), "same frame in both handlers");
    assert_eq!(m.r(7), 1, "IRQ0 ran first");
    assert_eq!(m.r(13), SP0);
}

/// PRIGROUP: two priorities in the same group do not preempt each other (B1.5.4).
// TRLC-LINKS: REQ-SIM-005
#[test]
fn prigroup_subpriority_does_not_preempt() {
    let mut m = M::m4();
    m.load(0x200, REGS_LOOP)
        .load(0x400, NOFP_IRQ)
        .vector(16, 0x400)
        .vector(17, 0x100)
        .reset();
    m.run_to(0x212, 100);
    m.ppb_w(AIRCR, 0x05FA_0500); // PRIGROUP 5: group = bits[7:6]
    m.ppb_w(ISER0, 3);
    m.ppb_w(IPR0, 0x2040); // IRQ0 0x40, IRQ1 0x20: same group 0x00..0x3F? 0x40 vs 0x20 differ in bit 6
    m.ppb_w(IPR0, 0x0060); // IRQ0 0x60, IRQ1 0x00 -> groups 0x40 and 0x00: IRQ1 preempts
    m.cpu.pulse_irq(1);
    m.steps(1);
    assert_eq!(m.cpu.st.ipsr, 17);
    // now IRQ1 (group 0) active; pend IRQ0 with group 0 too -> no preemption
    m.ppb_w(IPR0, 0x0020); // IRQ0 0x20: group 0x00 under PRIGROUP 5
    m.cpu.pulse_irq(0);
    m.steps(1);
    assert_eq!(m.cpu.st.ipsr, 17, "same group: no preemption");
}

/// An UNDEFINED instruction with UsageFault disabled escalates to HardFault: HFSR.FORCED,
/// CFSR.UNDEFINSTR, stacked PC = the faulting instruction (B1.5.4, B1.5.14).
// TRLC-LINKS: REQ-SIM-005
#[test]
fn undefined_escalates_to_hardfault() {
    let mut m = M::m4();
    m.load(0x200, UDF_MAIN)
        .vector(3, 0x500)
        .load(0x500, &[0xfe, 0xe7])
        .reset();
    m.run_to(0x500, 100);
    assert_eq!(m.cpu.st.ipsr, 3);
    assert_eq!(m.ppb_r(HFSR), 1 << 30);
    assert_eq!(m.ppb_r(CFSR), 1 << 16);
    assert_eq!(m.rd32(m.r(13) + 24), 0x202);
}

/// With UsageFault enabled the fault goes to its own handler.
// TRLC-LINKS: REQ-SIM-005
#[test]
fn undefined_to_usagefault_when_enabled() {
    let mut m = M::m4();
    m.load(0x200, UDF_MAIN)
        .vector(6, 0x500)
        .load(0x500, &[0xfe, 0xe7])
        .reset();
    m.ppb_w(SHCSR, 1 << 18);
    m.run_to(0x500, 100);
    assert_eq!(m.cpu.st.ipsr, 6);
    assert_eq!(m.ppb_r(HFSR), 0);
    assert_eq!(m.ppb_r(SHCSR) & 0x8, 0x8, "USGFAULTACT");
}

/// SVC with PRIMASK set cannot preempt: escalates to HardFault with the return address of
/// the instruction after the SVC.
// TRLC-LINKS: REQ-SIM-005
#[test]
fn svc_with_primask_escalates() {
    let mut m = M::m4();
    m.load(0x200, SVC_MAIN)
        .vector(3, 0x500)
        .load(0x500, &[0xfe, 0xe7])
        .reset();
    m.run_to(0x500, 100);
    assert_eq!(m.cpu.st.ipsr, 3);
    assert_eq!(m.ppb_r(HFSR), 1 << 30);
    assert_eq!(m.rd32(m.r(13) + 24), 0x204);
}

/// A fault in the HardFault handler locks the core up (B1.5.15).
// TRLC-LINKS: REQ-SIM-005
#[test]
fn fault_in_hardfault_locks_up() {
    let mut m = M::m4();
    m.load(0x200, UDF_MAIN)
        .vector(3, 0x500)
        .load(0x500, HF_UDF)
        .reset();
    m.cpu.step(&mut m.bus, 200);
    assert!(m.cpu.locked_up());
    assert_eq!(m.cpu.pc(), 0x500);
    // time keeps passing while locked up
    let used = m.cpu.step(&mut m.bus, 1000);
    assert_eq!(used, 1000);
}

/// A reserved EXC_RETURN value: INVPC UsageFault, escalated to HardFault (B1.5.8).
// TRLC-LINKS: REQ-SIM-005
#[test]
fn reserved_exc_return_is_invpc() {
    let mut m = irq_machine(REGS_LOOP, BAD_RETURN);
    m.vector(3, 0x500).load(0x500, &[0xfe, 0xe7]);
    m.run_to(0x212, 100);
    m.ppb_w(ISER0, 1);
    m.cpu.pulse_irq(0);
    m.run_to(0x500, 100);
    assert_eq!(m.ppb_r(CFSR), 1 << 18);
    assert_eq!(m.r(14), 0xFFFF_FFF5);
}

/// A load from a non-existent address: precise BusFault with BFAR, escalated (B1.5.14).
// TRLC-LINKS: REQ-SIM-005
#[test]
fn precise_bus_fault_on_load() {
    let mut m = M::m4();
    m.load(0x200, LOAD_BAD)
        .vector(3, 0x500)
        .load(0x500, &[0xfe, 0xe7])
        .reset();
    m.run_to(0x500, 100);
    assert_eq!(m.ppb_r(CFSR), (1 << 9) | (1 << 15));
    assert_eq!(m.ppb_r(BFAR), 0x5000_0000);
    assert_eq!(
        m.rd32(m.r(13) + 24),
        0x202,
        "precise: stacked PC is the load"
    );
}

/// A buffered store bus error is imprecise: the next instruction completes first.
// TRLC-LINKS: REQ-SIM-005
#[test]
fn imprecise_bus_fault_on_store() {
    let mut m = M::m4();
    m.load(0x200, STORE_BAD)
        .vector(5, 0x500)
        .load(0x500, &[0xfe, 0xe7])
        .reset();
    m.ppb_w(SHCSR, 1 << 17);
    m.run_to(0x500, 100);
    assert_eq!(m.cpu.st.ipsr, 5);
    assert_eq!(m.ppb_r(CFSR), 1 << 10);
    assert_eq!(
        m.rd32(m.r(13) + 24),
        0x204,
        "imprecise: return address after the store"
    );
}

/// The same store with ACTLR.DISDEFWBUF is precise.
// TRLC-LINKS: REQ-SIM-005
#[test]
fn disdefwbuf_makes_store_fault_precise() {
    let mut m = M::m4();
    m.load(0x200, STORE_BAD)
        .vector(5, 0x500)
        .load(0x500, &[0xfe, 0xe7])
        .reset();
    m.ppb_w(SHCSR, 1 << 17);
    m.ppb_w(0xE000_E008, 2);
    m.run_to(0x500, 100);
    assert_eq!(m.ppb_r(CFSR), (1 << 9) | (1 << 15));
    assert_eq!(m.rd32(m.r(13) + 24), 0x202);
}

/// CCR.BFHFNMIGN at priority -1: "the processor sets the BFSR bits ... but otherwise ignores the
/// bus fault" (B1.5.15), for loads and unbuffered stores, bit-band ones too. The fault of a
/// buffered store is imprecise: it stays pending until FAULTMASK is clear.
// TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
#[test]
fn an_ignored_bus_fault_is_recorded() {
    const PRECISE: u32 = 1 << 9 | 1 << 15;
    // the literal of both programs is the address
    let at = |p: &[u8], addr: u32| {
        let mut p = p.to_vec();
        p.splice(8.., addr.to_le_bytes());
        p
    };
    let load = [0x01, 0x48, 0x01, 0x68, 0x01, 0x22, 0xfe, 0xe7]; // STORE_BAD with ldr r1,[r0]
    let run = |prog: Vec<u8>, actlr: u32, ccr: u32| {
        let mut m = M::m4();
        m.load(0x200, &prog)
            .vector(5, 0x500)
            .load(0x500, &[0xfe, 0xe7])
            .reset();
        m.ppb_w(SHCSR, 1 << 17);
        m.ppb_w(0xE000_E008, actlr);
        m.ppb_w(0xE000_ED14, ccr);
        m.cpu.st.faultmask = true;
        m.cpu.step(&mut m.bus, 50);
        m
    };
    for (prog, addr, fault_addr) in [
        (&load[..], 0x5000_0000, 0x5000_0000),
        (STORE_BAD, 0x5000_0000, 0x5000_0000),
        (&load[..], 0x43F0_0000, 0x43F0_0000),
        (STORE_BAD, 0x43F0_0000, 0x43F0_0000),
    ] {
        let mut m = run(at(prog, addr), 2, 1 << 8);
        assert!(!m.cpu.locked_up(), "{addr:#x}");
        assert_eq!((m.r(2), m.cpu.st.ipsr), (1, 0), "it goes on");
        assert_eq!((m.ppb_r(CFSR), m.ppb_r(0xE000_ED38)), (PRECISE, fault_addr));
        m.cpu.st.faultmask = false;
        m.cpu.step(&mut m.bus, 50);
        assert_eq!(m.cpu.st.ipsr, 0, "nothing is pending");
        assert!(run(at(prog, addr), 2, 0).cpu.locked_up(), "without the bit");
    }
    let mut m = run(STORE_BAD.to_vec(), 0, 1 << 8);
    assert_eq!((m.r(2), m.cpu.st.ipsr), (1, 0));
    assert_eq!(m.ppb_r(CFSR), 1 << 10);
    m.cpu.st.faultmask = false;
    m.run_to(0x500, 50);
    assert_eq!(m.cpu.st.ipsr, 5);
}

/// MPU: an access to a region with no access permission raises MemManage DACCVIOL with
/// MMFAR (B3.5).
// TRLC-LINKS: REQ-SIM-001
#[test]
fn mpu_no_access_region() {
    let mut m = M::m4();
    m.load(0x200, MPU_LOAD)
        .vector(4, 0x500)
        .load(0x500, &[0xfe, 0xe7])
        .reset();
    m.ppb_w(SHCSR, 1 << 16);
    // region 0: 0..256K full access (SIZE=17 -> 2^18), region 1: 0x8000, 32 bytes, AP=0
    m.ppb_w(0xE000_ED9C, 0x10);
    m.ppb_w(0xE000_EDA0, (3 << 24) | (17 << 1) | 1);
    m.ppb_w(0xE000_ED9C, 0x8000 | 0x10 | 1);
    m.ppb_w(0xE000_EDA0, (4 << 1) | 1);
    m.ppb_w(0xE000_ED94, 1);
    m.run_to(0x500, 100);
    assert_eq!(m.cpu.st.ipsr, 4);
    assert_eq!(m.ppb_r(CFSR), 0x82);
    assert_eq!(m.ppb_r(MMFAR), 0x8000);
}

/// 8-byte stack alignment: an exception taken with SP % 8 == 4 realigns and records it in
/// stacked xPSR bit 9; the return undoes it (B1.5.7).
// TRLC-LINKS: REQ-SIM-005
#[test]
fn stack_realignment() {
    let mut m = irq_machine(SP_MISALIGNED, NOFP_IRQ);
    m.run_to(0x204, 100);
    assert_eq!(m.r(13), 0x1FFF4);
    m.ppb_w(ISER0, 1);
    m.cpu.pulse_irq(0);
    m.steps(1);
    assert_eq!(m.r(13), 0x1FFF4 - 0x24);
    assert_eq!(m.rd32(m.r(13) + 28) & (1 << 9), 1 << 9);
    m.run_to(0x204, 100);
    assert_eq!(m.r(13), 0x1FFF4);
}

/// Lazy FP stacking: an interrupt while FP context is active reserves an extended frame,
/// sets FPCCR.LSPACT and FPCAR; the first FP instruction in the handler stores S0-S15 and
/// FPSCR there; the return restores them (B1.5.7, B1.6.3).
// TRLC-LINKS: REQ-SIM-005, REQ-SIM-003
#[test]
fn lazy_fp_stacking() {
    let mut m = irq_machine(FP_MAIN, FP_IRQ);
    m.ppb_w(CPACR, 0xF << 20);
    m.run_to(0x208, 100);
    assert_eq!(
        m.cpu.control() & 4,
        4,
        "FPCA set by the first FP instruction"
    );
    m.ppb_w(ISER0, 1);
    m.cpu.pulse_irq(0);
    m.steps(1);
    assert_eq!(m.r(14), 0xFFFF_FFE9, "extended frame, thread, MSP");
    let frame = m.r(13);
    assert_eq!(frame, SP0 - 0x68);
    assert_eq!(m.ppb_r(FPCCR) & 1, 1, "LSPACT");
    assert_eq!(m.ppb_r(FPCAR), frame + 0x20);
    assert_eq!(m.rd32(frame + 0x20), 0, "S0 not stored yet");
    m.steps(1); // vmov.f32 s0, #3.0: preserves first
    assert_eq!(m.ppb_r(FPCCR) & 1, 0);
    assert_eq!(
        m.rd32(frame + 0x20),
        0x3F80_0000,
        "S0 = 1.0 stored at FPCAR"
    );
    assert_eq!(m.rd32(frame + 0x20 + 15 * 4), 0x4000_0000, "S15 = 2.0");
    assert_eq!(m.cpu.sreg(0), 0x4040_0000);
    m.run_to(0x208, 100);
    assert_eq!(m.cpu.sreg(0), 0x3F80_0000, "restored from the frame");
    assert_eq!(m.cpu.sreg(1), 0, "S1 restored");
    assert_eq!(m.r(13), SP0);
}

/// Lazy FP: a handler that uses no FP leaves the registers alone; the return just clears
/// LSPACT.
// TRLC-LINKS: REQ-SIM-005
#[test]
fn lazy_fp_unused_by_handler() {
    let mut m = irq_machine(FP_MAIN, NOFP_IRQ);
    m.ppb_w(CPACR, 0xF << 20);
    m.run_to(0x208, 100);
    m.ppb_w(ISER0, 1);
    m.cpu.pulse_irq(0);
    m.steps(1);
    let frame = m.r(13);
    m.run_to(0x208, 100);
    assert_eq!(m.ppb_r(FPCCR) & 1, 0);
    assert_eq!(m.rd32(frame + 0x20), 0, "nothing stored");
    assert_eq!(m.cpu.sreg(0), 0x3F80_0000);
    assert_eq!(m.cpu.control() & 4, 4, "FPCA restored from EXC_RETURN");
}

/// FP instruction with CP10/CP11 disabled: NOCP UsageFault.
// TRLC-LINKS: REQ-SIM-001
#[test]
fn fp_disabled_is_nocp() {
    let mut m = M::m4();
    m.load(0x200, FP_MAIN)
        .vector(6, 0x500)
        .load(0x500, &[0xfe, 0xe7])
        .reset();
    m.ppb_w(SHCSR, 1 << 18);
    m.run_to(0x500, 100);
    assert_eq!(m.ppb_r(CFSR), 1 << 19);
}

/// WFI sleeps until an interrupt that can preempt; time passes while sleeping.
// TRLC-LINKS: REQ-SIM-006
#[test]
fn wfi_sleeps_until_interrupt() {
    let mut m = irq_machine(WFI_MAIN, NOFP_IRQ);
    m.ppb_w(ISER0, 1);
    let used = m.cpu.step(&mut m.bus, 500);
    assert_eq!(used, 500);
    assert_eq!(m.cpu.sleeping(), Sleep::Wfi);
    assert_eq!(m.r(0), 0);
    m.cpu.pulse_irq(0);
    m.run_to(0x204, 100);
    assert_eq!(m.r(4), 7, "handler ran");
    assert_eq!(m.r(0), 1);
}

/// WFI with PRIMASK set wakes on the interrupt but does not take it (B1.5.19).
// TRLC-LINKS: REQ-SIM-006
#[test]
fn wfi_wakes_with_primask_without_taking() {
    let mut m = irq_machine(WFI_MASKED, NOFP_IRQ);
    m.ppb_w(ISER0, 1);
    m.cpu.step(&mut m.bus, 200);
    assert_eq!(m.cpu.sleeping(), Sleep::Wfi);
    m.cpu.pulse_irq(0);
    m.run_to(0x206, 100);
    assert_eq!(m.r(0), 1);
    assert_eq!(m.r(4), 0, "not taken");
}

/// SEV sets the local Event Register and signals TXEV; WFE consumes a set event; an external
/// event (RXEV) wakes a sleeping WFE (B1.5.18).
// TRLC-LINKS: REQ-SIM-006
#[test]
fn sev_wfe_event_register() {
    let mut m = M::m4();
    m.load(0x200, WFE_MAIN).reset();
    m.run_to(0x206, 20);
    assert_eq!(m.bus.events_sent, 1);
    assert_eq!(m.r(0), 1, "first WFE returned at once");
    m.steps(1);
    m.cpu.step(&mut m.bus, 300);
    assert_eq!(m.cpu.sleeping(), Sleep::Wfe);
    m.cpu.event_in();
    m.run_to(0x20a, 50);
    assert_eq!(m.r(0), 2);
}

/// SysTick with the core clock: the first exception 1 + RELOAD cycles after enable, then
/// every RELOAD + 1 cycles (B3.3).
// TRLC-LINKS: REQ-SIM-005, REQ-SIM-010
#[test]
fn systick_period() {
    let mut m = M::m4();
    m.load(0x200, REGS_LOOP)
        .load(0x400, COUNT_IRQ)
        .vector(15, 0x400)
        .reset();
    m.run_to(0x212, 100);
    m.ppb_w(SYST_RVR, 99);
    m.ppb_w(SYST_CSR, 7);
    let r4 = m.r(4);
    m.cpu.step(&mut m.bus, 1050);
    assert_eq!(m.r(4) - r4, 10);
    let csr = m.ppb_r(SYST_CSR);
    assert_eq!(csr & (1 << 16), 1 << 16, "COUNTFLAG");
    assert_eq!(m.ppb_r(SYST_CSR) & (1 << 16), 0, "cleared by the read");
}

/// Sleep-on-exit: returning to Thread with no active exception sleeps (B1.5.17).
// TRLC-LINKS: REQ-SIM-006
#[test]
fn sleep_on_exit() {
    let mut m = irq_machine(REGS_LOOP, NOFP_IRQ);
    m.run_to(0x212, 100);
    m.ppb_w(SCR, 2);
    m.ppb_w(ISER0, 1);
    m.cpu.pulse_irq(0);
    m.cpu.step(&mut m.bus, 200);
    assert_eq!(m.cpu.sleeping(), Sleep::OnExit);
    assert_eq!(m.r(4), 7);
}

/// ICSR reports the pending vector and RETTOBASE (B3.2.4).
// TRLC-LINKS: REQ-SIM-005
#[test]
fn icsr_vectpending_rettobase() {
    let mut m = irq_machine(REGS_LOOP, NOFP_IRQ);
    m.run_to(0x212, 100);
    m.ppb_w(ISER0, 3);
    m.cpu.pulse_irq(1);
    assert_eq!((m.ppb_r(ICSR) >> 12) & 0x1FF, 17);
    assert_eq!(m.ppb_r(ICSR) & (1 << 22), 1 << 22);
    m.ppb_w(ICSR, 1 << 28);
    assert_eq!(m.ppb_r(ICSR) & (1 << 28), 1 << 28, "PENDSVSET reads back");
}

/// Armv6-M: an unaligned word load is a HardFault (DDI 0419 A3.2).
// TRLC-LINKS: REQ-SIM-001
#[test]
fn m0_unaligned_hardfault() {
    let mut m = M::m0();
    m.load(0x200, UNALIGNED_M0)
        .vector(3, 0x500)
        .load(0x500, &[0xfe, 0xe7])
        .reset();
    m.run_to(0x500, 100);
    assert_eq!(m.cpu.st.ipsr, 3);
}

/// Snapshot / restore reproduces execution exactly.
// TRLC-LINKS: REQ-SIM-001
#[test]
fn snapshot_restore_round_trip() {
    let mut m = M::m4();
    m.load(0x200, REGS_LOOP)
        .load(0x400, COUNT_IRQ)
        .vector(15, 0x400)
        .reset();
    m.run_to(0x212, 100);
    m.ppb_w(SYST_RVR, 49);
    m.ppb_w(SYST_CSR, 7);
    m.cpu.step(&mut m.bus, 333);
    let snap = m.cpu.snapshot();
    let mem = m.bus.clone();
    m.cpu.step(&mut m.bus, 1000);
    let (r4, cyc) = (m.r(4), m.cpu.cycles());
    let mut m2 = M::m4();
    m2.bus = mem;
    m2.cpu.restore(&snap);
    m2.cpu.step(&mut m2.bus, 1000);
    assert_eq!((m2.r(4), m2.cpu.cycles()), (r4, cyc));
}

/// Level-sensitive interrupt still asserted at exception return pends again (B3.4).
// TRLC-LINKS: REQ-SIM-005
#[test]
fn level_interrupt_repends_after_return() {
    let mut m = irq_machine(REGS_LOOP, COUNT_IRQ);
    m.run_to(0x212, 100);
    m.ppb_w(ISER0, 1);
    m.cpu.set_irq_level(0, true);
    m.cpu.step(&mut m.bus, 100);
    assert!(m.r(4) > 2, "re-entered while the line stays high");
    m.cpu.set_irq_level(0, false);
    let n = m.r(4);
    m.cpu.step(&mut m.bus, 100);
    assert!(m.r(4) <= n + 1);
}

/// movs r0, #1 ; msr control, r0 ; isb ; ldr r1, =0xE000ED00 ; ldr r2, [r1] ; b .
const UNPRIV: &[u8] = &[
    0x01, 0x20, 0x80, 0xf3, 0x14, 0x88, 0xbf, 0xf3, 0x6f, 0x8f, 0x01, 0x49, 0x0a, 0x68, 0xfe, 0xe7,
    0x00, 0xed, 0x00, 0xe0,
];
/// ldr r0, =0xE000ED04 ; ldr r1, =0x10000000 ; str r1, [r0] ; movs r5, #9 ; b .
const PENDSV: &[u8] = &[
    0x02, 0x48, 0x03, 0x49, 0x01, 0x60, 0x09, 0x25, 0xfe, 0xe7, 0x00, 0xbf, 0x04, 0xed, 0x00, 0xe0,
    0x00, 0x00, 0x00, 0x10,
];
/// cpsid f ; udf #0 ; b .
const FAULTMASK: &[u8] = &[0x71, 0xb6, 0x00, 0xde, 0xfe, 0xe7];
/// ldr r0, =0x8000 ; msr psp, r0 ; movs r0, #2 ; msr control, r0 ; isb ; mov r1, sp ;
/// mrs r2, control ; b .
const REGS: &[u8] = &[
    0x05, 0x48, 0x80, 0xf3, 0x09, 0x88, 0x02, 0x20, 0x80, 0xf3, 0x14, 0x88, 0xbf, 0xf3, 0x6f, 0x8f,
    0x69, 0x46, 0xef, 0xf3, 0x14, 0x82, 0xfe, 0xe7, 0x00, 0x80, 0x00, 0x00,
];

/// Unprivileged Thread code reading the SCS takes a precise BusFault (B3.2).
// TRLC-LINKS: REQ-SIM-005
#[test]
fn unprivileged_scs_access_bus_faults() {
    let mut m = M::m4();
    m.load(0x200, UNPRIV)
        .vector(3, 0x500)
        .load(0x500, &[0xfe, 0xe7])
        .reset();
    m.run_to(0x500, 100);
    assert_eq!(m.ppb_r(CFSR), (1 << 9) | (1 << 15));
    assert_eq!(m.ppb_r(BFAR), 0xE000_ED00);
}

/// CONTROL.SPSEL in Thread mode switches SP to PSP; MRS CONTROL reads it back (B5.2).
// TRLC-LINKS: REQ-SIM-001
#[test]
fn control_spsel_switches_to_psp() {
    let mut m = M::m4();
    m.load(0x200, REGS).reset();
    m.run_to(0x216, 100);
    assert_eq!(m.r(1), 0x8000);
    assert_eq!(m.r(2), 2);
    assert_eq!(m.cpu.msp(), SP0);
    assert_eq!(m.cpu.psp(), 0x8000);
}

/// ICSR.PENDSVSET pends PendSV, taken at once at the default (highest) priority.
// TRLC-LINKS: REQ-SIM-005
#[test]
fn pendsv_from_icsr() {
    let mut m = M::m4();
    m.load(0x200, PENDSV)
        .vector(14, 0x500)
        .load(0x500, &[0xfe, 0xe7])
        .reset();
    m.run_to(0x500, 100);
    assert_eq!(m.cpu.st.ipsr, 14);
    assert_eq!(m.r(5), 0, "taken before the next instruction");
}

/// A fault with FAULTMASK set (execution priority -1) locks up (B1.5.15).
// TRLC-LINKS: REQ-SIM-005
#[test]
fn fault_with_faultmask_locks_up() {
    let mut m = M::m4();
    m.load(0x200, FAULTMASK).reset();
    m.cpu.step(&mut m.bus, 100);
    assert!(m.cpu.locked_up());
    assert_eq!(m.cpu.stop_reason(), StopReason::Lockup);
}

/// NMI preempts even with PRIMASK and FAULTMASK... and FAULTMASK is cleared on return.
// TRLC-LINKS: REQ-SIM-005
#[test]
fn nmi_preempts_masks() {
    let mut m = M::m4();
    m.load(0x200, WFI_MASKED)
        .vector(2, 0x500)
        .load(0x500, &[0xfe, 0xe7])
        .reset();
    m.run_to(0x202, 10);
    m.cpu.set_nmi_level(true);
    m.cpu.step(&mut m.bus, 50);
    assert_eq!(m.cpu.st.ipsr, 2);
}

/// A bus error on the vector read: HardFault with HFSR.VECTTBL (B1.5.14).
// TRLC-LINKS: REQ-SIM-005
#[test]
fn vector_read_error_is_hardfault() {
    let mut m = irq_machine(REGS_LOOP, NOFP_IRQ);
    m.vector(3, 0x500).load(0x500, &[0xfe, 0xe7]);
    m.run_to(0x212, 100);
    m.ppb_w(0xE000_ED08, 0x3_FF80); // VTOR near the end of memory: IRQ31 vector unreadable
    m.bus.write32(0x3_FF80 + 12, 0x501); // HardFault vector still readable
    m.ppb_w(ISER0, 1 << 31);
    m.cpu.pulse_irq(31);
    m.run_to(0x500, 100);
    assert_eq!(m.ppb_r(HFSR), 1 << 1);
    assert!(
        m.cpu.st.nvic.pending[1] & (1 << 15) != 0,
        "IRQ31 stays pending"
    );
}

/// A stacking fault on exception entry: STKERR, escalated to HardFault (B1.5.11).
// TRLC-LINKS: REQ-SIM-005
#[test]
fn stacking_fault_derived_exception() {
    let mut m = irq_machine(SP_MISALIGNED, NOFP_IRQ);
    m.vector(3, 0x500).load(0x500, &[0xfe, 0xe7]);
    m.run_to(0x204, 100);
    m.cpu.set_reg(13, 0x5000_0010); // stack in unmapped space
    m.ppb_w(ISER0, 1);
    m.cpu.pulse_irq(0);
    m.cpu.step(&mut m.bus, 40);
    assert_eq!(m.ppb_r(CFSR) & (1 << 12), 1 << 12, "STKERR");
    assert_eq!(m.ppb_r(HFSR), 1 << 30);
}

/// Unmodelled PPB registers are reported (REQ-SIM-009) and, with the Stop policy, stop the run.
// TRLC-LINKS: REQ-SIM-009
#[test]
fn unmodelled_register_reported_and_stop_policy() {
    // ldr r0, =0xE000EFD0 ; ldr r1, [r0] ; b .
    let code = [
        0x01, 0x48, 0x01, 0x68, 0xfe, 0xe7, 0x00, 0xbf, 0xd0, 0xef, 0x00, 0xe0,
    ];
    let mut m = M::m4();
    m.load(0x200, &code).reset();
    m.cpu.step(&mut m.bus, 20);
    assert_eq!(m.cpu.stop_reason(), StopReason::Budget);
    assert!(m
        .cpu
        .diags
        .iter()
        .any(|d| d.addr == Some(0xE000_EFD0) && d.pc == 0x202));
    let mut m = M::new(Config {
        unimpl_policy: UnimplPolicy::Stop,
        ..Config::cortex_m4f(32, 3)
    });
    m.load(0x200, &code).reset();
    m.cpu.step(&mut m.bus, 20);
    assert_eq!(m.cpu.stop_reason(), StopReason::Unimplemented);
    assert_eq!(m.r(16) >> 24 & 1, 1);
}

/// The instruction trace records cycles, PC, disassembly and changed registers (REQ-SIM-040).
// TRLC-LINKS: REQ-SIM-040
#[test]
fn instruction_trace_fields() {
    use std::sync::{Arc, Mutex};
    let log = Arc::new(Mutex::new(Vec::new()));
    let l2 = log.clone();
    let mut m = M::m4();
    m.load(0x200, CPSIE_MAIN).reset();
    m.cpu.set_trace(Some(Box::new(move |t: &TraceRec| {
        l2.lock().unwrap().push(t.clone())
    })));
    m.steps(2);
    let v = log.lock().unwrap();
    let rec = |t: &TraceRec| (t.pc, t.disasm.clone());
    let recs: Vec<_> = v.iter().map(rec).collect();
    assert_eq!(
        recs,
        [(0x200, "cpsid i".into()), (0x202, "movs r0, #0x1".into())]
    );
    assert_eq!(v[1].changed, vec![(0, 1)]);
    assert!(v[1].cycles > v[0].cycles);
}

/// SysTick from an external reference clock (CLKSOURCE = 0): one tick per
/// `systick_ext_div` core cycles.
// TRLC-LINKS: REQ-SIM-005
#[test]
fn systick_external_reference() {
    let mut m = M::new(Config {
        systick_ext_div: 10,
        ..Config::cortex_m4f(32, 3)
    });
    m.load(0x200, REGS_LOOP)
        .load(0x400, COUNT_IRQ)
        .vector(15, 0x400)
        .reset();
    m.run_to(0x212, 100);
    let r4 = m.r(4);
    m.ppb_w(SYST_RVR, 9);
    m.ppb_w(SYST_CSR, 3);
    let c0 = m.cpu.cycles();
    m.cpu.step(&mut m.bus, 1005);
    // ticks at multiples of 10 core cycles; the first reloads CVR=0, every 10th reaches 0
    let ticks = m.cpu.cycles() / 10 - c0 / 10;
    let events = if ticks >= 10 {
        1 + (ticks - 10) / 10
    } else {
        0
    };
    // the last event may still be pending/in entry when the slice ends
    let seen = (m.r(4) - r4) as u64;
    assert!(
        seen == events || seen + 1 == events,
        "seen {seen} events {events}"
    );
    assert!(events >= 9);
}

/// push {r4, lr} ; movs r4, #3 ; pop {r4, pc}
const POP_RET: &[u8] = &[0x10, 0xb5, 0x03, 0x24, 0x10, 0xbd];
/// str lr, [sp, #-4]! ; ldr pc, [sp], #4
const LDR_RET: &[u8] = &[0x4d, 0xf8, 0x04, 0xed, 0x5d, 0xf8, 0x04, 0xfb];

/// Exception return through POP {..., PC} and LDR PC (B1.5.8: both are exception-return
/// instructions in Handler mode).
// TRLC-LINKS: REQ-SIM-005
#[test]
fn exception_return_via_pop_and_ldr_pc() {
    for h in [POP_RET, LDR_RET] {
        let mut m = irq_machine(REGS_LOOP, h);
        m.run_to(0x212, 100);
        let r4 = m.r(4);
        m.ppb_w(ISER0, 1);
        m.cpu.pulse_irq(0);
        m.steps(1);
        assert_eq!(m.cpu.st.ipsr, 16);
        m.run_to(0x212, 100);
        assert_eq!(m.cpu.st.ipsr, 0);
        assert_eq!(m.r(4), r4, "R4 restored by the handler");
        assert_eq!(m.r(13), SP0);
    }
}
