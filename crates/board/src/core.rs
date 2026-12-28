// ENGMODEL-OWNER-UNIT: FU-BOARD
//! What the chip glue needs from an Arm core, as a trait so the glue is independent of the
//! core crate's exact API (the armv7m adapter implements it) and testable with a trivial core.

pub use armv7m::bus::{
    Attr, Bus, BusFault, DirectRegion, Kind, ReadResult, ResetRequest, Size, WriteResult,
};
use sim_core::Ps;

/// Why a slice of core execution ended (beyond using up its budget).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum CoreStop {
    Budget,
    /// The bus asked for a yield (a peripheral access changed something time-critical).
    Yield,
    /// A PC hook address was reached (HLE entry points such as an IAP ROM routine).
    PcHook(u32),
    Breakpoint(u32),
    Watchpoint(u32),
    /// The core requested a system reset (AIRCR.SYSRESETREQ).
    ResetRequested,
    Lockup,
    /// An instruction the model does not implement: the run must stop (reported loudly).
    Unimplemented,
    /// The core is spinning on one bus read (poll-loop detection is on); see
    /// [`ArmCore::poll_read`] and [`ArmCore::skip_poll`].
    Polling,
    Other,
}

/// An Arm Cortex-M core as the board drives it.
/// Serialisable state (feature `snapshot`); empty otherwise.
#[cfg(feature = "snapshot")]
pub trait SnapState: serde::Serialize + serde::de::DeserializeOwned {}
#[cfg(feature = "snapshot")]
impl<T: serde::Serialize + serde::de::DeserializeOwned> SnapState for T {}
#[cfg(not(feature = "snapshot"))]
pub trait SnapState {}
#[cfg(not(feature = "snapshot"))]
impl<T> SnapState for T {}

pub trait ArmCore: Clone + Send + SnapState + 'static {
    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
    /// After a snapshot load (`self` = loaded): keep the loaded architectural state but take the
    /// run-time setup (hooks, caches, detectors) of the `live` core it replaces.
    fn reattach(&mut self, _live: &mut Self) {}
    /// Take the reset exception: SP and PC from the vector table at VTOR's reset value.
    fn reset<B: Bus>(&mut self, bus: &mut B);
    /// Start at `pc` (Thumb bit set) with main stack `sp`, as an HLE loader does.
    fn start(&mut self, pc: u32, sp: u32);
    /// Execute for up to `budget` cycles; returns cycles used (may overshoot by one
    /// instruction or exception entry) and why it stopped.
    fn step<B: Bus>(&mut self, bus: &mut B, budget: u64) -> (u64, CoreStop);
    fn set_irq(&mut self, n: u32, level: bool);
    fn set_nmi(&mut self, level: bool);
    /// RXEV: an event from outside (the other core's SEV), wakes WFE.
    fn event_in(&mut self);
    /// Asleep in WFI/WFE with nothing pending: time can be skipped to the next event.
    fn sleeping(&self) -> bool;
    fn pc(&self) -> u32;
    fn reg(&self, n: u32) -> u32;
    fn set_reg(&mut self, n: u32, v: u32);
    fn instructions(&self) -> u64;
    // TRLC-LINKS: REQ-SIM-020
    /// Turn poll-loop detection on or off.
    fn set_poll_detect(&mut self, _on: bool) {}
    // TRLC-LINKS: REQ-SIM-020
    /// The (address, size) the detected poll loop reads.
    fn poll_read(&self) -> Option<(u32, u8)> {
        None
    }
    // TRLC-LINKS: REQ-SIM-020
    /// Skip whole poll-loop iterations whose read would come before absolute cycle `until`;
    /// returns the cycles skipped (the core accounts them as executed).
    fn skip_poll(&mut self, _until: u64) -> u64 {
        0
    }
    // TRLC-LINKS: REQ-SIM-020
    /// Asleep with nothing to do: `Some(wake)` where `wake` is the absolute cycle at which the
    /// core wakes on its own (SysTick), or None if only an interrupt or event can wake it.
    /// Not idle: None. Used for idle fast-forward.
    fn idle_wake(&self) -> Option<Option<u64>> {
        None
    }
    // TRLC-LINKS: REQ-SIM-010, REQ-SIM-021
    /// The core's cycle counter, the base of `Attr::cycle`.
    fn cycles(&self) -> u64 {
        0
    }
    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-030
    /// Write a register of the core itself (NVIC, SysTick, SCB), as a program that ran on it
    /// before did. False: the core has none.
    fn write_own(&mut self, _addr: u32, _v: u32) -> bool {
        false
    }
    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-030
    /// Set PRIMASK: no interrupt is taken.
    fn mask_interrupts(&mut self) {}
    /// Code memory at `addr..addr+len` was written by something other than the core.
    fn invalidate_code(&mut self, addr: u32, len: u32);
    fn add_pc_hook(&mut self, addr: u32);
    // TRLC-LINKS: REQ-SIM-043
    /// Executions of counted addresses since the last call: (address, core cycle count before
    /// the instruction). Cores without counting have none.
    fn take_pc_counts(&mut self) -> Vec<(u32, u64)> {
        Vec::new()
    }
    // TRLC-LINKS: REQ-SIM-005
    /// Fault injection: a HardFault becomes pending; true when the core locks up instead.
    fn inject_hardfault(&mut self) -> bool {
        false
    }
    // TRLC-LINKS: REQ-SIM-042
    /// The core's whole architectural state as text, for comparing two runs.
    fn state_text(&self) -> String {
        String::new()
    }
    // TRLC-LINKS: REQ-SIM-043
    /// Stop on BKPT (debug halt) instead of taking the architectural exception; the board uses
    /// it for semihosting.
    fn set_halt_on_bkpt(&mut self, _on: bool) {}
}

/// A core that does nothing (a chip whose firmware is not run, or before a core model
/// exists): always asleep, never executes.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct NoCore {
    regs: [u32; 23],
}

impl ArmCore for NoCore {
    // TRLC-LINKS: REQ-SIM-017
    fn reset<B: Bus>(&mut self, _bus: &mut B) {}
    // TRLC-LINKS: REQ-SIM-017
    fn start(&mut self, pc: u32, sp: u32) {
        self.regs[15] = pc;
        self.regs[13] = sp;
    }
    // TRLC-LINKS: REQ-SIM-017
    fn step<B: Bus>(&mut self, _bus: &mut B, budget: u64) -> (u64, CoreStop) {
        (budget, CoreStop::Budget)
    }
    // TRLC-LINKS: REQ-SIM-017
    fn set_irq(&mut self, _n: u32, _level: bool) {}
    // TRLC-LINKS: REQ-SIM-017
    fn set_nmi(&mut self, _level: bool) {}
    // TRLC-LINKS: REQ-SIM-017
    fn event_in(&mut self) {}
    // TRLC-LINKS: REQ-SIM-017
    fn sleeping(&self) -> bool {
        true
    }
    // TRLC-LINKS: REQ-SIM-017
    fn pc(&self) -> u32 {
        self.regs[15]
    }
    // TRLC-LINKS: REQ-SIM-017
    fn reg(&self, n: u32) -> u32 {
        self.regs.get(n as usize).copied().unwrap_or(0)
    }
    // TRLC-LINKS: REQ-SIM-017
    fn set_reg(&mut self, n: u32, v: u32) {
        if let Some(r) = self.regs.get_mut(n as usize) {
            *r = v;
        }
    }
    // TRLC-LINKS: REQ-SIM-017
    fn instructions(&self) -> u64 {
        0
    }
    // TRLC-LINKS: REQ-SIM-017
    fn invalidate_code(&mut self, _addr: u32, _len: u32) {}
    // TRLC-LINKS: REQ-SIM-017
    fn add_pc_hook(&mut self, _addr: u32) {}
}

/// A test core that performs a fixed list of bus writes, one per cycle, then sleeps. It lets
/// the chip glue be tested without an instruction-set model.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ScriptCore {
    pub ops: std::collections::VecDeque<(u32, u32)>,
    pub reads: Vec<(u32, u32)>,
    regs: [u32; 23],
    done: u64,
    pub irqs: u64,
}

impl ScriptCore {
    // TRLC-LINKS: REQ-SIM-021
    /// One scripted access: an odd address reads `a - 1` (the value is kept in `reads`), an
    /// even one writes `v`.
    fn bus_op<B: Bus>(&mut self, bus: &mut B, (a, v): (u32, u32)) {
        if a & 1 == 0 {
            let _ = bus.write((a, Size::B32, v), Attr::new(Kind::Data, true));
            return;
        }
        if let Ok((r, _)) = bus.read(a - 1, Size::B32, Attr::new(Kind::Data, true)) {
            self.reads.push((a - 1, r));
        }
    }
    // TRLC-LINKS: REQ-SIM-021
    pub fn writes(ops: &[(u32, u32)]) -> Self {
        ScriptCore {
            ops: ops.iter().copied().collect(),
            ..Default::default()
        }
    }
}

impl ArmCore for ScriptCore {
    // TRLC-LINKS: REQ-SIM-021
    fn reset<B: Bus>(&mut self, _bus: &mut B) {}
    // TRLC-LINKS: REQ-SIM-021
    fn start(&mut self, pc: u32, sp: u32) {
        self.regs[15] = pc;
        self.regs[13] = sp;
    }
    // TRLC-LINKS: REQ-SIM-021
    fn step<B: Bus>(&mut self, bus: &mut B, budget: u64) -> (u64, CoreStop) {
        let mut used = 0;
        while used < budget {
            let Some(op) = self.ops.pop_front() else {
                return (budget, CoreStop::Budget);
            };
            used += 1;
            self.done += 1;
            self.bus_op(bus, op);
            if bus.yield_requested() {
                return (used, CoreStop::Yield);
            }
        }
        (used, CoreStop::Budget)
    }
    // TRLC-LINKS: REQ-SIM-021
    fn set_irq(&mut self, n: u32, level: bool) {
        if level {
            self.irqs |= 1 << n;
        } else {
            self.irqs &= !(1 << n);
        }
    }
    // TRLC-LINKS: REQ-SIM-021
    fn set_nmi(&mut self, _level: bool) {}
    // TRLC-LINKS: REQ-SIM-021
    fn event_in(&mut self) {}
    // TRLC-LINKS: REQ-SIM-021
    fn sleeping(&self) -> bool {
        self.ops.is_empty()
    }
    // TRLC-LINKS: REQ-SIM-021
    fn pc(&self) -> u32 {
        self.regs[15]
    }
    // TRLC-LINKS: REQ-SIM-021
    fn reg(&self, n: u32) -> u32 {
        self.regs.get(n as usize).copied().unwrap_or(0)
    }
    // TRLC-LINKS: REQ-SIM-021
    fn set_reg(&mut self, n: u32, v: u32) {
        if let Some(r) = self.regs.get_mut(n as usize) {
            *r = v;
        }
    }
    // TRLC-LINKS: REQ-SIM-021
    fn instructions(&self) -> u64 {
        self.done
    }
    // TRLC-LINKS: REQ-SIM-021
    fn invalidate_code(&mut self, _addr: u32, _len: u32) {}
    // TRLC-LINKS: REQ-SIM-021
    fn add_pc_hook(&mut self, _addr: u32) {}
}

/// The armv7m interpreter as an [`ArmCore`]. Cloning goes through the core's snapshot
/// (`armv7m::Cpu` itself holds a decode cache and a trace hook).
pub struct Armv7mCore {
    pub cpu: armv7m::Cpu,
    cfg: armv7m::Config,
    poll_detect: bool,
}

// Snapshot files (feature `snapshot`): the configuration and the architectural state
// (`Cpu::snapshot`); a load builds a core from them, and `reattach` moves it onto the live one.
#[cfg(feature = "snapshot")]
impl serde::Serialize for Armv7mCore {
    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
    fn serialize<S: serde::Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        (
            &self.cfg,
            self.cpu.snapshot(),
            self.cpu.debug_halt_on_bkpt,
            self.poll_detect,
        )
            .serialize(s)
    }
}
#[cfg(feature = "snapshot")]
impl<'de> serde::Deserialize<'de> for Armv7mCore {
    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let (cfg, st, bk, pd): (armv7m::Config, armv7m::State, bool, bool) =
            serde::Deserialize::deserialize(d)?;
        let mut c = Armv7mCore::new(cfg);
        c.cpu.restore(&st);
        c.cpu.debug_halt_on_bkpt = bk;
        c.set_poll_detect(pd);
        Ok(c)
    }
}

impl Armv7mCore {
    // TRLC-LINKS: REQ-SIM-031
    pub fn new(cfg: armv7m::Config) -> Self {
        Armv7mCore {
            cpu: armv7m::Cpu::new(cfg.clone()),
            cfg,
            poll_detect: false,
        }
    }
}

// TRLC-LINKS: REQ-SIM-010, REQ-SIM-021
/// The board's view of why the armv7m core ended its slice: the slice ends normally, the bus
/// asked for a yield, a poll loop was found, or the run must stop.
fn core_stop(r: armv7m::StopReason) -> CoreStop {
    use armv7m::StopReason as S;
    match r {
        S::Budget | S::Stepped => CoreStop::Budget,
        S::Yield => CoreStop::Yield,
        S::Polling => CoreStop::Polling,
        S::Unimplemented => CoreStop::Unimplemented,
        _ => debug_or_fault_stop(r),
    }
}

// TRLC-LINKS: REQ-SIM-010, REQ-SIM-021
/// [`core_stop`] for the debug stops (PC hook, breakpoint, watchpoint), reset requests, lockup
/// and anything else.
fn debug_or_fault_stop(r: armv7m::StopReason) -> CoreStop {
    use armv7m::StopReason as S;
    match r {
        S::PcHook(a) => CoreStop::PcHook(a),
        S::Breakpoint(a) => CoreStop::Breakpoint(a),
        S::Watchpoint(a) => CoreStop::Watchpoint(a),
        S::ResetRequested => CoreStop::ResetRequested,
        S::Lockup => CoreStop::Lockup,
        _ => CoreStop::Other,
    }
}

impl Clone for Armv7mCore {
    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
    fn clone(&self) -> Self {
        let mut cpu = armv7m::Cpu::new(self.cfg.clone());
        cpu.restore(&self.cpu.snapshot());
        cpu.debug_halt_on_bkpt = self.cpu.debug_halt_on_bkpt;
        cpu.set_poll_detect(self.poll_detect);
        Armv7mCore {
            cpu,
            cfg: self.cfg.clone(),
            poll_detect: self.poll_detect,
        }
    }
}

/// Nothing: the core's own registers are not on its bus.
struct NoBus;

impl Bus for NoBus {
    // TRLC-LINKS: REQ-SIM-030
    fn read(&mut self, _addr: u32, _size: Size, _attr: Attr) -> ReadResult {
        Err(BusFault)
    }
    // TRLC-LINKS: REQ-SIM-030
    fn write(&mut self, _access: (u32, Size, u32), _attr: Attr) -> WriteResult {
        Err(BusFault)
    }
}

impl ArmCore for Armv7mCore {
    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-030
    fn write_own(&mut self, addr: u32, v: u32) -> bool {
        self.cpu.debug_write(&mut NoBus, (addr, Size::B32), v)
    }
    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-030
    fn mask_interrupts(&mut self) {
        self.cpu.set_reg(19, 1);
    }
    // TRLC-LINKS: REQ-SIM-031
    fn reset<B: Bus>(&mut self, bus: &mut B) {
        self.cpu.reset(bus);
    }
    // TRLC-LINKS: REQ-SIM-031
    fn start(&mut self, pc: u32, sp: u32) {
        self.cpu.set_reg(17, sp); // MSP
        self.cpu.set_reg(13, sp);
        self.cpu.set_pc(pc);
    }
    // TRLC-LINKS: REQ-SIM-010, REQ-SIM-021
    fn step<B: Bus>(&mut self, bus: &mut B, budget: u64) -> (u64, CoreStop) {
        let used = self.cpu.step(bus, budget);
        (used, core_stop(self.cpu.stop_reason()))
    }
    // TRLC-LINKS: REQ-SIM-004
    fn set_irq(&mut self, n: u32, level: bool) {
        self.cpu.set_irq_level(n, level);
    }
    // TRLC-LINKS: REQ-SIM-004
    fn set_nmi(&mut self, level: bool) {
        self.cpu.set_nmi_level(level);
    }
    // TRLC-LINKS: REQ-SIM-006
    fn event_in(&mut self) {
        self.cpu.event_in();
    }
    // TRLC-LINKS: REQ-SIM-006
    fn sleeping(&self) -> bool {
        // A sleeping core still runs its SysTick: the board keeps stepping it and the core
        // skips the idle cycles itself.
        false
    }
    // TRLC-LINKS: REQ-SIM-043
    fn pc(&self) -> u32 {
        self.cpu.pc()
    }
    // TRLC-LINKS: REQ-SIM-043
    fn reg(&self, n: u32) -> u32 {
        self.cpu.reg(n as usize)
    }
    // TRLC-LINKS: REQ-SIM-043
    fn set_reg(&mut self, n: u32, v: u32) {
        if n == 15 {
            self.cpu.set_pc(v);
        } else {
            self.cpu.set_reg(n as usize, v);
        }
    }
    // TRLC-LINKS: REQ-SIM-010, REQ-SIM-021
    fn instructions(&self) -> u64 {
        self.cpu.cycles()
    }
    // TRLC-LINKS: REQ-SIM-010, REQ-SIM-021
    fn cycles(&self) -> u64 {
        self.cpu.cycles()
    }
    // TRLC-LINKS: REQ-SIM-020
    fn idle_wake(&self) -> Option<Option<u64>> {
        self.cpu
            .is_sleeping_idle()
            .then(|| self.cpu.wake_deadline())
    }
    // TRLC-LINKS: REQ-SIM-001
    fn invalidate_code(&mut self, addr: u32, len: u32) {
        self.cpu.invalidate_code(addr, len);
    }
    // TRLC-LINKS: REQ-SIM-014
    fn add_pc_hook(&mut self, addr: u32) {
        self.cpu.add_pc_hook(addr);
    }
    // TRLC-LINKS: REQ-SIM-043
    fn take_pc_counts(&mut self) -> Vec<(u32, u64)> {
        self.cpu.take_pc_counts()
    }
    // TRLC-LINKS: REQ-SIM-005
    fn inject_hardfault(&mut self) -> bool {
        self.cpu.inject_hardfault()
    }
    // TRLC-LINKS: REQ-SIM-042
    fn state_text(&self) -> String {
        format!("{:#?}", self.cpu.snapshot())
    }
    // TRLC-LINKS: REQ-SIM-043
    fn set_halt_on_bkpt(&mut self, on: bool) {
        self.cpu.debug_halt_on_bkpt = on;
    }
    // TRLC-LINKS: REQ-SIM-020
    fn set_poll_detect(&mut self, on: bool) {
        self.poll_detect = on;
        self.cpu.set_poll_detect(on);
    }
    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
    fn reattach(&mut self, live: &mut Self) {
        let st = self.cpu.snapshot();
        let bk = self.cpu.debug_halt_on_bkpt;
        std::mem::swap(self, live);
        self.cpu.restore(&st);
        self.cpu.debug_halt_on_bkpt = bk;
    }
    // TRLC-LINKS: REQ-SIM-020
    fn poll_read(&self) -> Option<(u32, u8)> {
        self.cpu.poll_loop().map(|p| (p.addr, p.size.bytes() as u8))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn skip_poll(&mut self, until: u64) -> u64 {
        self.cpu.skip_poll(until)
    }
}

// TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
/// A core's time on the absolute grid of its clock: clock edge K (counted from time 0) is at
/// `Clock::cycles_to_ps(K)`, and the core's own cycle counter is K minus a fixed offset. Every
/// time of the core (its local time, the time of each bus access, the cycle a slice must reach)
/// comes from this one formula, so it never depends on where the board ended the core's slices
/// (no sum of rounded per-slice steps, no grid restarted at a slice boundary).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct CoreGrid {
    /// K - core cycle count.
    off: i128,
    /// Clock the offset was set for (0: none yet).
    hz: u64,
}

impl CoreGrid {
    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
    /// Time of core cycle count `cyc`.
    pub fn time(&self, clock: &sim_core::clock::Clock, cyc: u64) -> Ps {
        clock.cycles_to_ps((cyc as i128 + self.off).max(0) as u64)
    }
    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
    /// The core cycle count at the first clock edge at or after `t`.
    pub fn cycle_at(&self, clock: &sim_core::clock::Clock, t: Ps) -> u64 {
        (clock.ps_to_cycles(t) as i128 - self.off).max(0) as u64
    }
    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
    /// Line the grid up with a core whose cycle count is `cyc` at time `t` (after a clock
    /// change, or when the core's time was moved without it executing, e.g. while asleep):
    /// returns the core's time, `t` itself or the first clock edge after it.
    pub fn align(&mut self, clock: &sim_core::clock::Clock, cyc: u64, t: Ps) -> Ps {
        if self.hz == clock.hz && self.time(clock, cyc) == t {
            return t;
        }
        let k = clock.ps_to_cycles(t);
        self.hz = clock.hz;
        self.off = k as i128 - cyc as i128;
        clock.cycles_to_ps(k)
    }
    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
    /// Offset for a bus that turns access cycles into times (see `time`).
    pub fn offset(&self) -> i128 {
        self.off
    }
}

/// The longest single non-interruptible step of a board Arm core, in core cycles: what a core
/// can run past the time it was asked to run to by finishing its last step (`Chip::max_overrun`).
/// The board's buses charge no wait states (SRAM, flash and peripherals answer in the access
/// cycle), so a step takes its base cycles:
/// - Cortex-M4F (host M4, panel LPC4088): VLDM/VSTM/VPUSH/VPOP of 32 single-precision registers,
///   1 + N = 33 cycles (ARM DDI 0439B, Cortex-M4 TRM, FPU instruction timing); integer LDM/STM
///   of 16 registers is 1 + N = 17 (Table 3-1), exception entry 12 cycles (§3.3.2 latency).
/// - Cortex-M0 (host M0): exception entry 16 cycles, LDM/STM at most 1 + 8 (ARM DDI 0432C,
///   Cortex-M0 TRM).
///
/// The largest is 33.
pub const MAX_ATOMIC_CYCLES: u64 = 33;

#[cfg(test)]
mod grid_tests {
    use super::*;
    use sim_core::clock::Clock;

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
    /// Whatever the slices, the core's times are the same clock edges.
    #[test]
    fn grid_times_do_not_depend_on_slicing() {
        let c = Clock::new(204_000_000);
        for slice in [100_000u64, 1_234_567, 10_000_000] {
            let mut g = CoreGrid::default();
            let (mut t, mut cyc) = (g.align(&c, 0, 3_333), 0u64);
            assert_eq!(t, c.cycles_to_ps(1));
            while t < 50_000_000 {
                let target = g.cycle_at(&c, t + slice);
                cyc = target;
                t = g.time(&c, cyc);
                // a re-align at its own time changes nothing
                assert_eq!(g.align(&c, cyc, t), t);
            }
            assert_eq!(t, c.cycles_to_ps(c.ps_to_cycles(t)));
            // asleep: the time moved without cycles; the core goes to the next edge
            let moved = g.align(&c, cyc, t + 1);
            assert_eq!(moved, c.cycles_to_ps(c.ps_to_cycles(t + 1)));
            assert_eq!(g.time(&c, cyc), moved);
        }
    }
}
