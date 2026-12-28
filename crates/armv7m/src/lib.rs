// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Exact interpreters for the Arm M-profile cores of the Helix LT: Cortex-M4F (Armv7E-M with
//! the DSP extension and FPv4-SP), Cortex-M3 (Armv7-M) and Cortex-M0 (Armv6-M), with the
//! NVIC, System Control Block, SysTick, MPU, DWT/ITM basics, the full exception model
//! (tail-chaining, late arrival, lazy FP stacking, fault escalation, lockup), WFI/WFE/SEV,
//! and a GDB remote stub.
//!
//! Sources: Armv7-M Architecture Reference Manual (ARM DDI 0403E.e), Armv6-M Architecture
//! Reference Manual (ARM DDI 0419E), Cortex-M4 TRM (ARM DDI 0439B), Cortex-M0 TRM
//! (ARM DDI 0432C). See README.md for what is and is not modelled.
//!
//! ```
//! use armv7m::{Config, Cpu, FlatBus};
//! let mut bus = FlatBus::new(0, 0x1000);
//! bus.write32(0, 0x800);        // initial SP
//! bus.write32(4, 0x101);        // reset vector (Thumb)
//! bus.load(0x100, &[0x01, 0x20, 0xfe, 0xe7]); // movs r0, #1; b .
//! let mut cpu = Cpu::new(Config::cortex_m4f(32, 3));
//! cpu.reset(&mut bus);
//! cpu.step(&mut bus, 10);
//! assert_eq!(cpu.reg(0), 1);
//! ```

pub mod alu;
mod block;
pub mod bus;
pub mod config;
mod cpu;
pub mod debug;
pub mod decode;
pub mod disasm;
mod exc;
mod exec;
pub mod fpu;
pub mod gdb;
mod jit;
mod poll;
mod scs;
mod vfp;

pub use bus::{
    Attr, Bus, BusFault, DirectRegion, FlatBus, Kind, ReadResult, ResetRequest, Size, WriteResult,
};
pub use config::{Arch, Config, Timing, UnimplPolicy};
pub use cpu::{Cpu, Diag, Sleep, State, StopReason, TraceFn, TraceRec};
pub use exc::*;
pub use poll::PollLoop;

#[cfg(test)]
mod send_check {
    fn is_send<T: Send>() {}
    // TRLC-LINKS: REQ-SIM-001
    #[test]
    fn cpu_is_send() {
        is_send::<crate::Cpu>();
    }
}
