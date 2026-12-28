// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Test harness: a flat memory machine with a vector table at 0. Programs are our own Thumb
//! code, assembled once (assembly shown next to each byte array).
#![allow(dead_code)]

pub use armv7m::*;

pub const MEM: usize = 0x4_0000;
pub const SP0: u32 = 0x2_0000;
pub const VT: u32 = 0;

pub struct M {
    pub cpu: Cpu,
    pub bus: FlatBus,
}

impl M {
    pub fn new(cfg: Config) -> Self {
        let mut bus = FlatBus::new(0, MEM);
        bus.write32(0, SP0);
        bus.write32(4, 0x201);
        // Default handlers: an infinite loop at 0x100 for every vector.
        for n in 2..64 {
            bus.write32(4 * n, 0x101);
        }
        bus.load(0x100, &[0xfe, 0xe7]); // b .
        M {
            cpu: Cpu::new(cfg),
            bus,
        }
    }
    pub fn m4() -> Self {
        Self::new(Config::cortex_m4f(32, 3))
    }
    pub fn m3() -> Self {
        Self::new(Config::cortex_m3(32, 3))
    }
    pub fn m0() -> Self {
        Self::new(Config::cortex_m0(32))
    }
    pub fn load(&mut self, addr: u32, code: &[u8]) -> &mut Self {
        self.bus.load(addr, code);
        self
    }
    pub fn vector(&mut self, n: u32, handler: u32) -> &mut Self {
        self.bus.write32(4 * n, handler | 1);
        self
    }
    pub fn reset(&mut self) -> &mut Self {
        self.cpu.reset(&mut self.bus);
        self
    }
    /// Run until PC reaches `stop` (a hook) or `budget` cycles pass; returns cycles used.
    pub fn run_to(&mut self, stop: u32, budget: u64) -> u64 {
        self.cpu.add_pc_hook(stop);
        let mut used = 0;
        while used < budget {
            used += self.cpu.step(&mut self.bus, budget - used);
            match self.cpu.stop_reason() {
                StopReason::PcHook(a) if a == stop => break,
                StopReason::Budget => break,
                StopReason::PcHook(_) => continue,
                r => panic!("unexpected stop {r:?} at pc {:#x}", self.cpu.pc()),
            }
        }
        self.cpu.remove_pc_hook(stop);
        assert_eq!(
            self.cpu.pc(),
            stop,
            "did not reach {stop:#x}; pc {:#x} ipsr {}",
            self.cpu.pc(),
            self.cpu.st.ipsr
        );
        used
    }
    /// Execute `n` instructions.
    pub fn steps(&mut self, n: usize) {
        for _ in 0..n {
            self.cpu.step_instruction(&mut self.bus);
        }
    }
    pub fn r(&self, n: usize) -> u32 {
        self.cpu.reg(n)
    }
    pub fn rd32(&self, a: u32) -> u32 {
        self.bus.read32(a)
    }
    /// Write a PPB register as the core would (privileged).
    pub fn ppb_w(&mut self, a: u32, v: u32) {
        assert!(self.cpu.debug_write(&mut self.bus, (a, Size::B32), v));
    }
    pub fn ppb_r(&mut self, a: u32) -> u32 {
        self.cpu.debug_read(&mut self.bus, a, Size::B32).unwrap()
    }
}
