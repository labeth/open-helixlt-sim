// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Polling-loop detection and skipping give exactly the state of executing the iterations.
use armv7m::*;

/// ldr r0, =0x40000000 ; loop: ldr r1, [r0] ; tst r1, #1 ; beq loop ; movs r5, #7 ; b .
const POLL: &[u8] = &[
    0x03, 0x48, 0x01, 0x68, 0x11, 0xf0, 0x01, 0x0f, 0xfb, 0xd0, 0x07, 0x25, 0xfe, 0xe7, 0x00, 0xbf,
    0x00, 0x00, 0x00, 0x40,
];

/// RAM plus a status register at 0x4000_0000 whose bit 0 becomes 1 at cycle `ready_at`.
struct Dev {
    ram: FlatBus,
    ready_at: u64,
    reads: u64,
    /// Like a board bus without the fast paths: code not stable, no direct regions.
    plain: bool,
    /// Wait cycles of a status read (sets the loop period).
    wait: u32,
}
impl Bus for Dev {
    fn read(&mut self, a: u32, s: Size, at: Attr) -> ReadResult {
        if a == 0x4000_0000 {
            self.reads += 1;
            return Ok(((at.cycle >= self.ready_at) as u32, self.wait));
        }
        self.ram.read(a, s, at)
    }
    fn write(&mut self, (a, s, v): (u32, Size, u32), at: Attr) -> WriteResult {
        self.ram.write((a, s, v), at)
    }
    fn code_stable(&self, a: u32) -> bool {
        !self.plain && a < 0x4000_0000
    }
    fn direct_region(&mut self, a: u32) -> Option<DirectRegion> {
        if self.plain {
            None
        } else {
            self.ram.direct_region(a)
        }
    }
}

thread_local! {
    static WAIT: std::cell::Cell<u32> = const { std::cell::Cell::new(1) };
}

fn machine(ready_at: u64) -> (Cpu, Dev) {
    machine_p(ready_at, false)
}

fn machine_p(ready_at: u64, plain: bool) -> (Cpu, Dev) {
    let mut ram = FlatBus::new(0, 0x1_0000);
    ram.write32(0, 0x8000);
    ram.write32(4, 0x201);
    ram.load(0x200, POLL);
    let mut bus = Dev {
        ram,
        ready_at,
        reads: 0,
        plain,
        wait: WAIT.with(|w| w.get()),
    };
    let mut cpu = Cpu::new(Config::cortex_m4f(8, 3));
    cpu.reset(&mut bus);
    cpu.add_pc_hook(0x20c);
    (cpu, bus)
}

// TRLC-LINKS: REQ-SIM-001, REQ-SIM-007
#[test]
fn skipping_a_polling_loop_matches_executing_it() {
    // loop periods 6..9 cycles (status read wait 1..4), every phase of the ready time
    for wait in 1..=4 {
        WAIT.with(|w| w.set(wait));
        for ready in 10_000..10_016 {
            check(ready);
        }
    }
}

/// The detected polling loop is the expected one; skip it towards `ready` (never past it:
/// the next read is executed at its time). Returns whether time was skipped.
fn skip_detected_loop(b: &mut Cpu, ready: u64) -> bool {
    let pl = b.poll_loop().unwrap();
    assert_eq!((pl.head_pc, pl.addr, pl.value), (0x202, 0x4000_0000, 0));
    let skipped = b.skip_poll(ready) > 0;
    let landed = b.cycles();
    assert!(
        !skipped || landed <= ready,
        "landed at {landed} past {ready}"
    );
    skipped
}

/// Polling detection skips the wait of a polling loop exactly: same time, instructions and
/// registers as without it, with far fewer bus reads.
fn check(ready: u64) {
    let (mut a, mut ba) = machine(ready);
    a.step(&mut ba, 100_000);
    assert_eq!(a.stop_reason(), StopReason::PcHook(0x20c));
    assert_eq!(a.reg(5), 7);

    let (mut b, mut bb) = machine(ready);
    b.set_poll_detect(true);
    let mut skips = 0;
    loop {
        b.step(&mut bb, 100_000);
        match b.stop_reason() {
            StopReason::Polling => skips += skip_detected_loop(&mut b, ready) as u32,
            StopReason::PcHook(0x20c) => break,
            r => panic!("{r:?}"),
        }
    }
    assert_eq!((skips, b.reg(5)), (1, 7));
    assert_eq!(
        (b.cycles(), b.st.instret),
        (a.cycles(), a.st.instret),
        "same time, same instruction count"
    );
    assert_eq!(b.snapshot().r, a.snapshot().r);
    assert!(
        bb.reads < 10 && ba.reads > 1000,
        "{} {}",
        bb.reads,
        ba.reads
    );
}

/// The same with a bus that offers no fast paths (code not cacheable, RAM through `read`).
// TRLC-LINKS: REQ-SIM-001
#[test]
fn polling_detected_on_a_plain_bus() {
    let (mut b, mut bb) = machine_p(5_000, true);
    b.set_poll_detect(true);
    let mut seen = false;
    for _ in 0..100 {
        b.step(&mut bb, 200);
        if b.stop_reason() == StopReason::Polling {
            seen = true;
            break;
        }
    }
    assert!(seen);
}

/// A loop on a RAM word is not a polling loop (another master or an interrupt could change
/// it unseen), also when the loop runs as compiled code.
// TRLC-LINKS: REQ-SIM-001
#[test]
fn ram_loop_is_not_polling() {
    let (mut b, mut bb) = machine(u64::MAX);
    // the literal: poll RAM word 0x1000 instead of the status register
    bb.ram.write32(0x210, 0x1000);
    b.set_poll_detect(true);
    for _ in 0..2000 {
        b.step(&mut bb, 200);
        assert_ne!(b.stop_reason(), StopReason::Polling);
    }
    #[cfg(feature = "jit")]
    assert!(b.jit_functions() > 0, "the loop ran compiled");
}

/// Detection works on a loop that runs as compiled code.
// TRLC-LINKS: REQ-SIM-001
#[test]
fn polling_detected_in_compiled_code() {
    let (mut b, mut bb) = machine(u64::MAX);
    b.set_poll_detect(true);
    let mut seen = 0;
    for _ in 0..2000 {
        b.step(&mut bb, 200);
        if b.stop_reason() == StopReason::Polling {
            seen += 1;
            let p = b.poll_loop().unwrap();
            assert_eq!((p.addr, p.value, p.instructions), (0x4000_0000, 0, 3));
            b.set_poll_detect(true);
        }
    }
    assert!(seen > 10, "{seen}");
}
