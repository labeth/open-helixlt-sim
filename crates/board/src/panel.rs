// ENGMODEL-OWNER-UNIT: FU-BOARD
//! The panel controller as a board chip: an LPC177x/LPC407x (crate `lpc40xx`) with its Arm
//! core, and the parts that sit only on the panel (spec 06 §5, §6: switches, encoders, touch
//! controller, LED rings). Pins that leave the panel (spec 06 §2.2: UART0, RESET, P2.10, P3.0)
//! are board ports; everything else stays inside this chip.

use crate::core::{
    ArmCore, Attr, Bus, BusFault, CoreStop, DirectRegion, Kind, ReadResult, Size, WriteResult,
};
use crate::cosim::{Chip, ChipCounters, Drive, Io, Port, PortKind, Signal, SignalIn};
use crate::panel_parts::PanelParts;
use crate::tracked::Tracked;
use lpc40xx::{CoreEvent, Lpc40xx, WireFrame};
use sim_core::clock::Clock;
use sim_core::Ps;

// TRLC-LINKS: REQ-SIM-017
/// Board port of panel pin `Pp.n`.
pub fn pin_port(port: u8, pin: u8) -> Port {
    Port::pin(port as u32 * 32 + pin as u32)
}
pub const RESET_PORT: Port = Port::new(PortKind::Pin, 1000);
// TRLC-LINKS: REQ-SIM-017
pub fn uart_port(n: usize) -> Port {
    Port::new(PortKind::Uart, n as u32)
}

// TRLC-LINKS: REQ-SIM-017
/// Parse `"P2.10"`.
pub fn parse_pin(name: &str) -> Option<(u8, u8)> {
    let (p, n) = name.strip_prefix('P')?.split_once('.')?;
    Some((p.parse().ok()?, n.parse().ok()?))
}

/// Pins that are board nets (spec 06 §2.2); the rest are panel-local.
const BOARD_PINS: [(u8, u8); 4] = [(0, 2), (0, 3), (2, 10), (3, 0)];

/// The IAP ROM entry (UM10470 §37.8, UM10562 §38.8: `IAP_LOCATION 0x1FFF1FF1`).
pub const IAP_ENTRY: u32 = 0x1FFF_1FF0;

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "snapshot", serde(bound = ""))]
// TRLC-LINKS: REQ-SIM-017
pub struct PanelChip<C: ArmCore> {
    pub mcu: Tracked<Lpc40xx>,
    /// Switches, encoders, touch controller and LED multiplexer (spec 06 §5, §6).
    pub parts: Tracked<PanelParts>,
    pub core: C,
    now: Ps,
    /// Core held (RESET low or ROM ISP running instead of user code).
    held: bool,
    /// Pending reset of the core from the vector table.
    reset_core: bool,
    /// Cycle-to-time base of the current clock: (time, core cycle) when the rate was set.
    clock: Clock,
    cycles: u64,
    irqs: u64,
    /// What the board pins drive, to send only changes.
    driven: [Drive; 4],
    pub instructions: u64,
    pub stop: Option<CoreStop>,
    /// Poll-loop fast-forward (default on); cycles skipped so far.
    pub poll_ff: bool,
    pub polls_skipped: u64,
    /// The core's clock grid (`CoreGrid`): its time does not depend on the board's slices.
    #[cfg_attr(feature = "snapshot", serde(default))]
    grid: crate::core::CoreGrid,
    /// The MCU rests ([`PanelChip::mcu_rests`]) and its time is behind `now`.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    behind: bool,
}

struct PanelBus<'a> {
    mcu: &'a mut Tracked<Lpc40xx>,
    parts: &'a mut Tracked<PanelParts>,
    now: Ps,
    base_cycle: u64,
    /// The core's clock grid offset (`CoreGrid::offset`), None outside a board slice.
    grid_off: Option<i128>,
    clock: Clock,
    cclk: u64,
    pc: u32,
    yield_req: bool,
    /// The core read or wrote through the MCU (registers or memory outside its direct
    /// regions) during the slice.
    touched: bool,
}

// TRLC-LINKS: REQ-SIM-017
fn size_bytes(s: Size) -> u8 {
    s.bytes() as u8
}

impl PanelBus<'_> {
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    fn at(&self, attr: &Attr) -> Ps {
        match self.grid_off {
            Some(o) => self
                .clock
                .cycles_to_ps((attr.cycle as i128 + o).max(0) as u64)
                .max(self.now),
            None => {
                self.now
                    + self
                        .clock
                        .cycles_to_ps(attr.cycle.saturating_sub(self.base_cycle))
            }
        }
    }
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    /// A PLL or interrupt change ends the slice (the board re-reads the clock and IRQ lines).
    fn check(&mut self) {
        if self.mcu.cclk_hz() != self.cclk {
            self.yield_req = true;
        }
    }
}

impl Bus for PanelBus<'_> {
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    fn read(&mut self, addr: u32, size: Size, attr: Attr) -> ReadResult {
        let t = self.at(&attr);
        self.touched = true;
        let r = self
            .mcu
            .read(&mut **self.parts, (t, self.pc), (addr, size_bytes(size)))
            .map_err(|_| BusFault);
        if attr.kind == Kind::Data && addr >= 0x4000_0000 {
            // A read can clear a flag (UART RBR, IIR) and so an interrupt line.
            self.yield_req = true;
        }
        self.check();
        r
    }
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    fn write(&mut self, (addr, size, value): (u32, Size, u32), attr: Attr) -> WriteResult {
        let t = self.at(&attr);
        self.touched = true;
        let r = self
            .mcu
            .write(
                &mut **self.parts,
                (t, self.pc),
                (addr, size_bytes(size), value),
            )
            .map_err(|_| BusFault);
        self.check();
        if addr >= 0x2000_0000 {
            // A peripheral (or GPIO) write may change pins or interrupt lines.
            self.yield_req = true;
        }
        r
    }
    // TRLC-LINKS: REQ-SIM-001
    fn code_stable(&self, addr: u32) -> bool {
        // Flash and local SRAM; flash only changes through IAP, which the board reports.
        addr < 0x0008_0000 || (0x1000_0000..0x1001_0000).contains(&addr)
    }
    // TRLC-LINKS: REQ-SIM-001
    fn direct_region(&mut self, addr: u32) -> Option<DirectRegion> {
        // Flash (read-only: a store keeps the slow path and its diagnostic), local SRAM and
        // peripheral SRAM, all zero wait in the lpc40xx model.
        use lpc40xx::flash::{PSRAM_BASE, SRAM_BASE};
        let m = &mut self.mcu.quietly().mem;
        let (base, buf, writable) = if (addr as usize) < m.flash.len() {
            (0, &mut m.flash, false)
        } else if addr >= SRAM_BASE && ((addr - SRAM_BASE) as usize) < m.sram.len() {
            (SRAM_BASE, &mut m.sram, true)
        } else if addr >= PSRAM_BASE && ((addr - PSRAM_BASE) as usize) < m.psram.len() {
            (PSRAM_BASE, &mut m.psram, true)
        } else {
            return None;
        };
        // SAFETY: the memory vectors are never resized while the core runs, and nothing but
        // this bus touches them during the core's step (the DirectRegion contract).
        Some(unsafe {
            DirectRegion::new((base, buf.len() as u32), buf.as_mut_ptr(), (writable, 0))
        })
    }
    // TRLC-LINKS: REQ-SIM-021
    fn yield_requested(&mut self) -> bool {
        std::mem::take(&mut self.yield_req)
    }
}

impl<C: ArmCore> PanelChip<C> {
    // TRLC-LINKS: REQ-SIM-017
    pub fn new(mcu: Lpc40xx, mut core: C) -> Self {
        core.set_poll_detect(true);
        let hz = mcu.cclk_hz().max(1);
        PanelChip {
            mcu: Tracked::new(mcu),
            parts: Tracked::default(),
            core,
            now: 0,
            held: true,
            reset_core: false,
            clock: Clock::new(hz),
            cycles: 0,
            irqs: 0,
            driven: [Drive::Release; 4],
            instructions: 0,
            stop: None,
            poll_ff: true,
            polls_skipped: 0,
            grid: Default::default(),
            behind: false,
        }
    }

    // TRLC-LINKS: REQ-SIM-021
    /// The MCU has nothing to do however long it takes, as in reset: no core runs, no event is
    /// to come. (The ISP handler of the boot ROM looks at its UART in every step.)
    fn mcu_rests(&self, mcu_next: Option<Ps>) -> bool {
        mcu_next.is_none() && !self.executing() && self.mcu.mode != lpc40xx::Mode::Isp
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Bring an MCU that rested to the chip's time, before anything happens to it.
    fn catch_up(&mut self) {
        if std::mem::take(&mut self.behind) {
            self.mcu.advance(&mut *self.parts, self.now);
        }
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
    /// The chip as it is saved: with the MCU at the chip's time.
    #[cfg(feature = "snapshot")]
    fn caught_up(&self) -> std::borrow::Cow<'_, Self> {
        if !self.behind {
            return std::borrow::Cow::Borrowed(self);
        }
        let mut c = self.clone();
        c.catch_up();
        std::borrow::Cow::Owned(c)
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    fn handle_core_events(&mut self) {
        for e in self.mcu.take_core_events() {
            match e {
                CoreEvent::Hold { .. } => self.held = true,
                CoreEvent::Reset { .. } => {
                    self.held = false;
                    self.reset_core = true;
                }
                CoreEvent::Go { pc, sp, .. } => {
                    self.held = false;
                    self.core.start(pc | 1, sp);
                }
            }
        }
        if self.reset_core {
            self.reset_core = false;
            let (clock, cclk, base_cycle) = (self.clock, self.mcu.cclk_hz(), self.core.cycles());
            let mut bus = PanelBus {
                mcu: &mut self.mcu,
                parts: &mut self.parts,
                now: self.now,
                base_cycle,
                grid_off: None,
                clock,
                cclk,
                pc: 0,
                yield_req: false,
                touched: false,
            };
            self.core.reset(&mut bus);
        }
    }

    // TRLC-LINKS: REQ-SIM-017
    fn emit(&mut self, io: &mut Io<'_>) {
        for ev in self.mcu.take_pin_changes() {
            self.emit_pin(ev, io);
        }
        for n in 0..4 {
            for f in self.mcu.take_uart_tx(n) {
                let c = f.to_uart_char();
                io.send(
                    uart_port(n),
                    crate::parts::uart_char_end(&c),
                    Signal::Uart(c),
                );
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-017
    /// A panel-local pin goes to the panel parts; a board pin is driven onto its net when its
    /// drive changes.
    fn emit_pin(&mut self, ev: lpc40xx::PinEvent, io: &mut Io<'_>) {
        let Some(k) = BOARD_PINS.iter().position(|&p| p == (ev.port, ev.pin)) else {
            self.parts.mcu_drive(ev.at, (ev.port, ev.pin), ev.drive);
            return;
        };
        let d = board_drive(ev.drive);
        if self.driven[k] != d {
            self.driven[k] = d;
            io.set_drive(pin_port(ev.port, ev.pin), ev.at, d);
        }
    }

    // TRLC-LINKS: REQ-SIM-017
    /// Levels the panel parts drive (switches, encoders, touch CHANGE) onto the MCU pads.
    fn apply_parts(&mut self) {
        // unchanged since the last time, with nothing due: they drive what they drove
        if self.parts.settled() && self.parts.next_event().is_none_or(|t| t > self.now) {
            return;
        }
        let changes = self.parts.advance(self.now);
        self.parts.settle();
        if !changes.is_empty() {
            self.catch_up();
        }
        for (at, port, pin, lvl) in changes {
            self.mcu.set_input(&mut *self.parts, at, (port, pin, lvl));
        }
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-023
    /// Script inputs (spec 06 §5): switch 0-19, encoder 0-7 by detents (one quadrature cycle
    /// per detent, UNVERIFIED), touch sensor 0-11.
    pub fn press_switch(&mut self, at: Ps, n: usize, pressed: bool) {
        if n < 20 {
            if pressed {
                self.parts.inputs.press(at, n)
            } else {
                self.parts.inputs.release(at, n)
            }
        }
    }
    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-023
    pub fn turn_encoder(&mut self, at: Ps, n: usize, detents: i32) {
        if n < 8 {
            // 250 µs sampling (spec 06 §4.2): one Gray edge per ms is well within it.
            self.parts
                .inputs
                .turn((at, sim_core::PS_PER_MS), n, detents);
        }
    }
    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-023
    pub fn touch(&mut self, at: Ps, k: usize, on: bool) {
        if k < 12 {
            self.parts.touch.touch(at, k, on);
        }
    }

    // TRLC-LINKS: REQ-SIM-017
    fn sync_irqs(&mut self) {
        let l = self.mcu.irq_lines();
        let ch = l ^ self.irqs;
        if ch == 0 {
            return;
        }
        for n in (0..64).filter(|n| ch >> n & 1 != 0) {
            self.core.set_irq(n, l >> n & 1 != 0);
        }
        self.irqs = l;
    }

    // TRLC-LINKS: REQ-SIM-012
    fn set_clock(&mut self) {
        let hz = self.mcu.cclk_hz().max(1);
        if hz != self.clock.hz {
            self.clock = Clock::new(hz);
        }
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-017
    /// The RESET net; a floating RESET reads high (internal pull-up, UM10470 §3.4).
    fn reset_input(&mut self, at: Ps, sig: &Signal) {
        let low = match sig {
            Signal::Level(l) => *l == Some(false),
            Signal::Weak(v) => !*v,
            _ => return,
        };
        self.mcu.set_reset_pin(at, low);
        self.handle_core_events();
    }

    // TRLC-LINKS: REQ-SIM-017
    /// A board pin net or the UART channel.
    fn port_input(&mut self, at: Ps, port: Port, sig: &Signal) {
        let pin = ((port.index / 32) as u8, (port.index % 32) as u8);
        match (port.kind, sig) {
            // Only a pull on the net: the pad's own pull decides.
            (PortKind::Pin, Signal::Weak(_)) => {
                self.mcu
                    .set_input(&mut *self.parts, at, (pin.0, pin.1, None))
            }
            (PortKind::Pin, Signal::Level(l)) => {
                self.mcu.set_input(&mut *self.parts, at, (pin.0, pin.1, *l))
            }
            (PortKind::Uart, Signal::Uart(c)) => {
                let f = WireFrame::from_uart_char(c);
                self.mcu.uart_rx(&mut *self.parts, port.index as usize, f);
            }
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-021
    /// The core executes: not held in reset or ISP, not sleeping, not stopped.
    fn executing(&self) -> bool {
        !self.held && !self.core.sleeping() && self.stop.is_none()
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Nothing executes: peripheral time only, up to `t`.
    fn idle_until(&mut self, t: Ps, mcu_next: Option<Ps>) {
        // Without an event before t the MCU has nothing to do; it catches up on its next
        // access or event. (`mcu_next`: the MCU's next event, unchanged since the caller
        // asked.)
        if mcu_next.is_none_or(|e| e <= t) {
            self.mcu.advance(&mut *self.parts, t);
        }
        self.now = t;
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008, REQ-SIM-021
    /// Time of the core's current cycle on its clock grid, after the slice start `t0`.
    fn core_time(&self, t0: Ps) -> Ps {
        self.grid.time(&self.clock, self.core.cycles()).max(t0 + 1)
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008, REQ-SIM-021
    /// Run the core towards `target` (one slice), then bring the MCU to the core's time.
    fn run_core(&mut self, (target, until): (Ps, Ps), mcu_next: Option<Ps>) {
        self.set_clock();
        // the core's times on the absolute grid of its clock (see `CoreGrid`)
        let cyc0 = self.core.cycles();
        self.now = self.grid.align(&self.clock, cyc0, self.now);
        let budget = self
            .grid
            .cycle_at(&self.clock, target.max(self.now))
            .saturating_sub(cyc0)
            .max(1);
        let (t0, cclk) = (self.now, self.mcu.cclk_hz());
        let mut bus = PanelBus {
            mcu: &mut self.mcu,
            parts: &mut self.parts,
            now: t0,
            base_cycle: cyc0,
            grid_off: Some(self.grid.offset()),
            clock: self.clock,
            cclk,
            pc: self.core.pc(),
            yield_req: false,
            touched: false,
        };
        let (used, why) = self.core.step(&mut bus, budget);
        let touched = bus.touched;
        self.cycles += used;
        // a core may end its last instruction past `until` (the board measures lateness from
        // `until`, see cosim::Fabric::reached)
        self.now = self.core_time(t0);
        let changed = self.after_stop(why, until, (target, t0));
        // Like `idle_until`: an MCU the core did not access, with its next event still ahead,
        // has nothing to do; it catches up at its next access, input or event.
        if touched || changed || mcu_next.is_none_or(|e| e <= self.now) {
            self.mcu.advance(&mut *self.parts, self.now);
        }
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-021
    /// What the board does when a core slice ends for `why`; true if that changed the MCU.
    fn after_stop(&mut self, why: CoreStop, until: Ps, (target, t0): (Ps, Ps)) -> bool {
        match why {
            CoreStop::PcHook(IAP_ENTRY) => self.iap_call(until),
            CoreStop::ResetRequested => {
                self.mcu
                    .system_reset(self.now, lpc40xx::syscon::ResetCause::SysReset);
            }
            CoreStop::Breakpoint(_) | CoreStop::Unimplemented | CoreStop::Lockup => {
                self.stop = Some(why);
                return false;
            }
            CoreStop::Polling if self.poll_ff => {
                self.skip_polls(target, t0);
                return false;
            }
            _ => return false,
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-014
    /// The core called the IAP ROM entry: run the command, return to LR.
    fn iap_call(&mut self, until: Ps) {
        let (r0, r1) = (self.core.reg(0), self.core.reg(1));
        let c = self.mcu.iap(self.now, r0, r1);
        self.now = (self.now + self.clock.cycles_to_ps(c)).min(until);
        let lr = self.core.reg(14);
        self.core.set_reg(15, lr);
        // Flash may have changed (UM10470 §37.8 IAP copy/erase).
        self.core.invalidate_code(0, 0x0008_0000);
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Poll-loop fast-forward: the core spins on a register whose value cannot change before
    /// the next MCU/panel event; skip whole iterations up to it.
    fn skip_polls(&mut self, target: Ps, t0: Ps) {
        let Some((a, sz)) = self.core.poll_read() else {
            return;
        };
        if !(self.mcu.read_is_pure(a, sz) && target > self.now) {
            return;
        }
        let c = self.grid.cycle_at(&self.clock, target);
        let sk = self.core.skip_poll(c);
        self.cycles += sk;
        self.polls_skipped += sk;
        self.now = self.core_time(t0);
    }
}

// TRLC-LINKS: REQ-SIM-021
/// The earlier of two optional event times.
fn earliest(a: Option<Ps>, b: Option<Ps>) -> Option<Ps> {
    match (a, b) {
        (Some(a), Some(b)) => Some(a.min(b)),
        (a, b) => a.or(b),
    }
}

// TRLC-LINKS: REQ-SIM-017
/// Board net drive of a panel MCU pin.
fn board_drive(d: lpc40xx::Drive) -> Drive {
    match d {
        lpc40xx::Drive::Low => Drive::Strong(false),
        lpc40xx::Drive::High => Drive::Strong(true),
        lpc40xx::Drive::Released => Drive::Release,
        // A PWM on a board pin is not expected (spec 06 §2.2 lines are GPIO/UART).
        lpc40xx::Drive::Pwm { .. } => Drive::Strong(true),
    }
}

impl<C: ArmCore> Chip for PanelChip<C> {
    // TRLC-LINKS: REQ-SIM-021
    fn name(&self) -> &str {
        "panel"
    }
    // TRLC-LINKS: REQ-SIM-021
    fn now(&self) -> Ps {
        self.now
    }

    // TRLC-LINKS: REQ-SIM-021
    fn run(&mut self, until: Ps, io: &mut Io<'_>) {
        while self.now < until {
            if !self.mcu.settled() {
                self.handle_core_events();
            }
            self.apply_parts();
            let mcu_next = self.mcu.next_event();
            let rests = self.mcu_rests(mcu_next);
            if !rests {
                self.catch_up();
            }
            let lim = earliest(mcu_next, self.parts.next_event())
                .map_or(until, |t| t.clamp(self.now, until));
            let target = if lim > self.now { lim } else { until };
            if self.executing() {
                self.run_core((target, until), mcu_next);
            } else if rests {
                (self.now, self.behind) = (target, true);
            } else {
                self.idle_until(target, mcu_next);
            }
            if !self.mcu.settled() {
                self.sync_irqs();
                self.emit(io);
                if !self.mcu.has_core_events() {
                    self.mcu.settle();
                }
            }
        }
        self.instructions = self.core.instructions();
    }

    // TRLC-LINKS: REQ-SIM-021
    fn max_overrun(&self) -> Ps {
        // one longest non-interruptible step of the core (`core::MAX_ATOMIC_CYCLES`); at the
        // 12 MHz boot clock that is 2.75 µs
        self.clock
            .cycles_to_ps(crate::core::MAX_ATOMIC_CYCLES)
            .max(crate::cosim::LATE_CALL_PS)
    }
    // TRLC-LINKS: REQ-SIM-021
    fn next_event(&self) -> Option<Ps> {
        if self.executing() {
            return Some(self.now);
        }
        earliest(self.mcu.next_event(), self.parts.next_event())
    }

    // TRLC-LINKS: REQ-SIM-017
    fn input(&mut self, SignalIn { at, port, sig }: SignalIn<'_>, io: &mut Io<'_>) {
        self.catch_up();
        if port == RESET_PORT {
            self.reset_input(at, sig);
        } else {
            self.port_input(at, port, sig);
        }
        self.sync_irqs();
        self.emit(io);
    }

    // TRLC-LINKS: REQ-SIM-021
    fn port_by_name(&self, name: &str) -> Option<Port> {
        match name {
            "RESET" => Some(RESET_PORT),
            "UART0" => Some(uart_port(0)),
            n => parse_pin(n).map(|(p, q)| pin_port(p, q)),
        }
    }

    // TRLC-LINKS: REQ-SIM-021
    fn halted(&self) -> bool {
        matches!(
            self.stop,
            Some(CoreStop::Breakpoint(_) | CoreStop::Watchpoint(_) | CoreStop::Other)
        )
    }

    fn counters(&self) -> ChipCounters {
        ChipCounters {
            instructions: self.instructions,
            cycles: self.cycles,
        }
    }

    crate::impl_chip_any!();
    // TRLC-LINKS: REQ-SIM-020
    #[cfg(feature = "snapshot")]
    fn save(&self) -> Result<Vec<u8>, String> {
        crate::cosim::save_state(&*self.caught_up())
    }
    // TRLC-LINKS: REQ-SIM-020
    #[cfg(feature = "snapshot")]
    fn save_text(&self) -> Result<String, String> {
        crate::cosim::state_text(Chip::name(self), &*self.caught_up())
    }
    // TRLC-LINKS: REQ-SIM-020
    #[cfg(feature = "snapshot")]
    fn load(&mut self, data: &[u8]) -> Result<(), String> {
        let mut n: Self = crate::cosim::load_state(data)?;
        n.core.reattach(&mut self.core);
        *self = n;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::NoCore;
    use crate::cosim::{Board, NetKind, Pull};
    use crate::parts::{Terminal, TERM_UART};
    use lpc40xx::{Config, Part};

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-017
    /// With P2.10 held low at reset the ROM enters UART ISP (UM10470 §37.3); its autobaud
    /// answer to "?" is "Synchronized". No core is needed for that path.
    #[test]
    fn isp_answers_through_the_board() {
        let mut b = Board::new();
        let host = b.add(Box::new(Terminal::new("host", 57_600)));
        let mut mcu = Lpc40xx::new(Part::Lpc1774, Config::default());
        mcu.power_on(0, true);
        let panel = b.add(Box::new(PanelChip::new(mcu, NoCore::default())));
        b.connect(
            "uart",
            NetKind::Channel,
            &[(host, TERM_UART), (panel, uart_port(0))],
        );
        let reset = b.connect("reset", NetKind::Wire(Pull::Down), &[(panel, RESET_PORT)]);
        let isp = b.connect(
            "isp",
            NetKind::Wire(Pull::Down),
            &[(panel, pin_port(2, 10))],
        );
        b.power_on();
        b.run_until(sim_core::PS_PER_MS);
        b.force_net(reset, b.now(), Some(true));
        let _ = isp;
        b.run_until(10 * sim_core::PS_PER_MS);
        b.get_mut::<Terminal>(host).unwrap().type_bytes(b"?");
        b.run_until(30 * sim_core::PS_PER_MS);
        let t: &Terminal = b.get(host).unwrap();
        assert!(t.text().starts_with("Synchronized"), "{:?}", t.text());
    }
}

/// Debugger access for the panel core: memory through the MCU where a read has no side
/// effect, run control by core state.
pub mod debug {
    use super::*;
    use crate::core::Armv7mCore;

    struct DebugBus<'a> {
        mcu: &'a mut Tracked<Lpc40xx>,
        parts: &'a mut Tracked<PanelParts>,
        now: Ps,
    }
    impl Bus for DebugBus<'_> {
        // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
        fn read(&mut self, addr: u32, size: Size, _attr: Attr) -> ReadResult {
            let n = size_bytes(size);
            if !self.mcu.read_is_pure(addr, n) {
                return Err(BusFault);
            }
            self.mcu
                .read(&mut **self.parts, (self.now, 0), (addr, n))
                .map_err(|_| BusFault)
        }
        // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
        fn write(&mut self, (addr, size, value): (u32, Size, u32), _attr: Attr) -> WriteResult {
            // memory only (flash/SRAM): never peripheral registers from the debugger
            if addr >= 0x2009_8000 {
                return Err(BusFault);
            }
            self.mcu
                .write(
                    &mut **self.parts,
                    (self.now, 0),
                    (addr, size_bytes(size), value),
                )
                .map_err(|_| BusFault)
        }
    }

    impl PanelChip<Armv7mCore> {
        // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
        pub fn with_gdb_target<R>(
            &mut self,
            f: impl FnOnce(&mut dyn armv7m::gdb::GdbTarget) -> R,
        ) -> R {
            let mut bus = DebugBus {
                mcu: &mut self.mcu,
                parts: &mut self.parts,
                now: self.now,
            };
            let mut t = armv7m::gdb::CpuTarget {
                cpu: &mut self.core.cpu,
                bus: &mut bus,
            };
            f(&mut t)
        }
        // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
        pub fn debug_halt(&mut self) {
            if self.stop.is_none() {
                self.stop = Some(CoreStop::Other);
            }
        }
        // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
        pub fn debug_resume(&mut self) {
            self.stop = None;
        }
        // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
        pub fn debug_stopped(&self) -> Option<CoreStop> {
            self.stop
        }
        // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
        /// One instruction on the stopped core.
        pub fn debug_step(&mut self) -> armv7m::StopReason {
            let (clock, cclk, base_cycle) = (self.clock, self.mcu.cclk_hz(), self.core.cycles());
            let mut bus = PanelBus {
                mcu: &mut self.mcu,
                parts: &mut self.parts,
                now: self.now,
                base_cycle,
                grid_off: None,
                clock,
                cclk,
                pc: self.core.pc(),
                yield_req: false,
                touched: false,
            };
            let r = self.core.cpu.step_instruction(&mut bus);
            self.now += self.clock.cycles_to_ps(self.core.cycles() - base_cycle);
            r
        }
    }
}
