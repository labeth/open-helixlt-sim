// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Every architectural access reaches the bus exactly once (no replay), including around
//! interrupts (lesson from the Unicorn prototype, which restarted instructions in MMIO hooks).
use armv7m::*;

/// RAM below 0x4000_0000, a counting "FIFO" register at 0x4000_0000.
struct Bus2 {
    ram: FlatBus,
    fifo_reads: u32,
    fifo_writes: Vec<u32>,
}
impl Bus for Bus2 {
    fn read(&mut self, a: u32, s: Size, at: Attr) -> ReadResult {
        if a == 0x4000_0000 {
            self.fifo_reads += 1;
            return Ok((self.fifo_reads, 0));
        }
        self.ram.read(a, s, at)
    }
    fn write(&mut self, (a, s, v): (u32, Size, u32), at: Attr) -> WriteResult {
        if a == 0x4000_0000 {
            self.fifo_writes.push(v);
            return Ok(0);
        }
        self.ram.write((a, s, v), at)
    }
    fn code_stable(&self, a: u32) -> bool {
        a < 0x4000_0000
    }
}

/// ldr r0, =0x40000000 ; ldr r1, [r0] ; str r1, [r0] ; ldr r2, [r0] ; str r2, [r0] ; b .
const PROG: &[u8] = &[
    0x03, 0x48, 0x01, 0x68, 0x01, 0x60, 0x02, 0x68, 0x02, 0x60, 0xfe, 0xe7, 0x00, 0xbf, 0x00, 0xbf,
    0x00, 0x00, 0x00, 0x40,
];

// TRLC-LINKS: REQ-SIM-007
#[test]
fn mmio_accesses_happen_once_with_interrupts_between() {
    let mut ram = FlatBus::new(0, 0x4_0000);
    ram.write32(0, 0x2_0000);
    ram.write32(4, 0x201);
    ram.write32(64, 0x301); // IRQ0 handler
    ram.load(0x300, &[0x70, 0x47]); // bx lr
    ram.load(0x200, PROG);
    let mut bus = Bus2 {
        ram,
        fifo_reads: 0,
        fifo_writes: vec![],
    };
    let mut cpu = Cpu::new(Config::cortex_m4f(8, 3));
    cpu.reset(&mut bus);
    cpu.debug_write(&mut bus, (0xE000_E100, Size::B32), 1);
    run_with_interrupts(&mut cpu, &mut bus, 60);
    assert_eq!(cpu.pc(), 0x20a);
    assert_eq!((bus.fifo_reads, &bus.fifo_writes[..]), (2, &[1, 2][..]));
    assert_eq!((cpu.reg(1), cpu.reg(2)), (1, 2));
}

/// Step `n` instructions with an interrupt before every other Thread-mode instruction (taken,
/// returned, then the instruction).
fn run_with_interrupts(cpu: &mut Cpu, bus: &mut Bus2, n: usize) {
    let mut pend = true;
    for _ in 0..n {
        let thread = cpu.st.ipsr == 0;
        if thread && pend {
            cpu.pulse_irq(0);
        }
        pend ^= thread;
        cpu.step_instruction(bus);
    }
}
