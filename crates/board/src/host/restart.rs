// ENGMODEL-OWNER-UNIT: FU-BOARD
//! A unit that starts again within a run: chip resets by source, the resident loader as a
//! program that takes time, power cycles, and faults of the cores on demand. The choices are
//! those of [`HostModel`]; what the manual leaves open is in docs/open-questions.md, board.
//! A start after a reset takes the image from the eMMC as it is then, so a firmware that wrote
//! a new one there is replaced by it.

use super::*;
use crate::hostmodel::{
    is_core_register, BadAccess, BadSpot, CardLeft, Check, FirstImage, LoaderClocks, LoaderModel,
    ResetModel, ScriptLoader, Wdtof, Word18,
};
use crate::storage;
use lpc43xx::reset::{whole_m4, ExtReset, WdtCause};
use lpc43xx::rgu::ResetOut;
use lpc43xx::usb::UsbFaults;
use std::sync::Arc;

const RESET_CTRL0: u32 = 0x4005_3100;
/// The 64 backup registers (UM10503 Table 872).
const REGFILE: u32 = 0x4004_1000;
/// What memory reads that has lost its contents, without a seed for random ones.
const LOST: u8 = 0xA5;
/// RESET_CTRL1 bit 24: M0APP held in reset (spec 02 §5).
pub(super) const HOLD_M0: Write = (0x4005_3104, 1 << 24, 0);

/// A register write of the loader: address, value, wait after it in µs.
pub(super) type Write = (u32, u32, u64);

const CGU: u32 = 0x4005_0000;
/// PLL1_CTRL of spec 02 §3: crystal, M = 17, DIRECT = 204 MHz; before it /2 = 102 MHz.
pub(super) const SPEC_PLL1: (u32, u32) = (0x0610_08C0, 0x0610_0800);

// TRLC-LINKS: REQ-SIM-012, REQ-SIM-030
/// The register writes for the clocks `c`.
fn clocks_of(c: LoaderClocks) -> Vec<Write> {
    match c {
        LoaderClocks::Spec => clock_writes(SPEC_PLL1),
        LoaderClocks::Reset => Vec::new(),
        LoaderClocks::Pll1(mhz) => lpc43xx::clocks::pll1_ctrl(mhz)
            .map(clock_writes)
            .unwrap_or_default(),
        LoaderClocks::Rom => vec![
            (CGU + 0x044, 0x010F_0800, 500), // PLL1_CTRL: IRC, M = 16, /2 = 96 MHz
            (CGU + 0x06C, 0x0900_0800, 0),   // BASE_M4_CLK = PLL1
        ],
    }
}

// TRLC-LINKS: REQ-SIM-030
/// The loader's clock set-up (spec 02 §3). UM10503 Table 150 offsets; CLK_SEL 9 = PLL1,
/// 0x0C = IDIVA; bit 11 AUTOBLOCK. Waits: crystal start-up 250 µs and the ≥ 50 µs at 102 MHz
/// before DIRECT that spec 02 §3 asks for (PLL lock time is in the CGU model). `pll1`: PLL1_CTRL
/// at the end, and the value for the step before.
pub(super) fn clock_writes((full, half): (u32, u32)) -> Vec<Write> {
    let mut seq: Vec<Write> = vec![
        (CGU + 0x018, 0, 250),          // XTAL_OSC_CTRL: oscillator on
        (CGU + 0x044, half, 500),       // PLL1_CTRL
        (CGU + 0x06C, 0x0900_0800, 50), // BASE_M4_CLK = PLL1
        (CGU + 0x044, full, 100),
        (CGU + 0x048, 0x0900_0804, 10), // IDIVA_CTRL: PLL1 / 2
        (CGU + 0x070, 0x0C00_0800, 0),  // BASE_SPIFI_CLK = IDIVA
        (CGU + 0x088, 0x0900_0000, 0),  // BASE_LCD_CLK as spec 02 §3 / 07 §1.1
    ];
    // APB1, APB3, SDIO, SSP0, SSP1, UART0-3 from PLL1 (spec 02 §3 table).
    for off in [
        0x080u32, 0x084, 0x090, 0x094, 0x098, 0x09C, 0x0A0, 0x0A4, 0x0A8,
    ] {
        seq.push((CGU + off, 0x0900_0800, 0));
    }
    seq
}

// TRLC-LINKS: REQ-SIM-030
/// Every register write of the loader `l`, in order.
fn loader_writes(l: &LoaderModel) -> Vec<Write> {
    let mut seq = clocks_of(l.clocks);
    seq.push(HOLD_M0);
    for name in &l.clocks_off {
        // CLK_xxx_CFG with RUN = 0 (UM10503 Table 156)
        let regs = lpc43xx::reset::branch_registers(name);
        seq.extend(regs.into_iter().map(|(a, _)| (a, 0, 0)));
    }
    seq.extend(l.regs.iter().map(|&(a, v)| (a, v, 0)));
    seq
}

/// An image, its word 0x18, its name and where it came from.
type Choice = (Arc<LoadImage>, u32, String, FirstImage);

/// The loader on its way.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Boot {
    /// When its next step is due.
    at: Ps,
    /// Its next register write.
    step: usize,
}

/// Where the host is between a reset and the start of an image.
#[derive(Clone, Copy, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(super) struct Progress {
    boot: Option<Boot>,
    resets: u32,
    starts: u32,
    power_cycles: u32,
    /// The M4's cycle count at the last machine-state record.
    pub(super) dumped: Option<u64>,
    /// An image has been started and its first instruction is next: record the state.
    pub(super) state_due: bool,
}

/// Why the chip was reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Cause {
    Watchdog(WdtCause),
    /// An RGU output written by software.
    Rgu(u8),
    /// SYSRESETREQ of the M4 (true) or the M0.
    SysReset(bool),
    Pin,
}

impl Cause {
    // TRLC-LINKS: REQ-SIM-042
    fn text(self) -> String {
        match self {
            Cause::Watchdog(w) => format!("watchdog {}", w.name()),
            Cause::Rgu(out::CORE) => "CORE_RST by software".into(),
            Cause::Rgu(out::PERIPH) => "PERIPH_RST by software".into(),
            Cause::Rgu(out::MASTER) => "MASTER_RST by software".into(),
            Cause::Rgu(_) => "M4_RST by software".into(),
            Cause::SysReset(true) => "SYSRESETREQ of the m4".into(),
            Cause::SysReset(false) => "SYSRESETREQ of the m0".into(),
            Cause::Pin => "reset pin".into(),
        }
    }
    // TRLC-LINKS: REQ-SIM-016
    /// The reset leaves CREG (M4MEMMAP) alone (UM10503 Table 166).
    fn keeps_memmap(self) -> bool {
        match self {
            Cause::Rgu(o) => o != out::CORE,
            Cause::SysReset(_) => true,
            _ => false,
        }
    }
}

/// A reset a script asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum ScriptedReset {
    /// A time-out, also when the watchdog is not running.
    Watchdog,
    /// CORE_RST in the RGU.
    Core,
    Pin,
    SysReset,
}

/// A core fault on demand.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum CoreFault {
    /// The core executes nothing until its next reset.
    Hang,
    /// A HardFault exception (a lockup at HardFault priority).
    HardFault,
    Lockup,
    /// The core executes nothing for this time, then goes on where it was.
    HangFor(Ps),
}

impl<C: ArmCore> HostChip<C> {
    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-030
    /// Set the options of the host, before the run starts: `given` is the image started in
    /// place of the card's records. With random RAM the memories are filled now.
    pub fn set_model(&mut self, m: HostModel, given: Option<LoadImage>) {
        if let Some(r) = &m.reset {
            self.chip.set_reset_options(r.chip);
        }
        self.chip.set_timing(m.timing);
        self.chip.p.usb[0].refuse_flushes(m.flushes_refused);
        let spot = |&what: &BadAccess| BadSpot {
            what,
            seen: 0,
            struck: 0,
            over: false,
        };
        self.bad = m.bad_accesses.iter().map(spot).collect();
        self.model = m;
        self.break_usb0();
        self.given = given.map(Arc::new);
        if self.model.ram_seed.is_some() {
            self.fill_ram(true);
        }
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-030, REQ-SIM-118
    /// Give the chip the faults of USB0 that are in force: at the beginning and after resets.
    fn break_usb0(&mut self) {
        let f = self.model.usb0;
        if !f.any() {
            return;
        }
        let reset = self.m4_resets.last().copied().filter(|_| f.until_reset);
        let goes_on = |since: Ps| reset.is_none_or(|r| r <= since);
        self.chip.p.usb[0].set_faults(UsbFaults {
            in_reset: f.in_reset && goes_on(0),
            primes_stick: f.primes_stick.filter(|&t| goes_on(t)),
        });
        let now = self.now_();
        self.chip.set_usb0_clock_dead(now, f.no_clock && goes_on(0));
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-030
    pub fn model(&self) -> &HostModel {
        &self.model
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Start through the loader model at the first step of the run (instead of
    /// [`Self::load_resident`]).
    pub fn start_by_loader(&mut self) {
        self.reset_cores(true);
        let at = self.now_() + self.loader().delay;
        self.restart.boot = Some(Boot { at, step: 0 });
    }

    // TRLC-LINKS: REQ-SIM-117
    /// Words that the host's bus sees before the first instruction, for memory and for registers.
    pub fn poke(&mut self, words: &[(u32, u32)]) {
        for &(addr, v) in words {
            if !self.mem.write_bytes(addr, &v.to_le_bytes()) {
                self.loader_write(self.chip.now(), (addr, v, 0));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-117
    /// How often an image was started again.
    pub fn restarts(&self) -> u32 {
        self.restart.starts.saturating_sub(1)
    }

    // TRLC-LINKS: REQ-SIM-030, REQ-SIM-117
    /// The start by [`Self::load_resident`] counts as the first.
    pub fn note_resident_start(&mut self) {
        let (now, pc) = (self.now_(), self.m4.pc());
        self.started(now, format!("resident loader pc={pc:#010x}"));
    }

    // TRLC-LINKS: REQ-SIM-030
    fn loader(&self) -> LoaderModel {
        self.model.loader.clone().unwrap_or_default()
    }

    // TRLC-LINKS: REQ-SIM-021
    /// The next thing to happen without a core: a chip event or a step of the loader.
    pub(super) fn next_due(&self) -> Option<Ps> {
        self.due_with(self.chip.next_event())
    }

    // TRLC-LINKS: REQ-SIM-021, REQ-SIM-030
    /// [`Self::next_due`] with the chip's next event.
    pub(super) fn due_with(&self, chip: Option<Ps>) -> Option<Ps> {
        let hang = |s| match s {
            CoreState::HungUntil(t) => Some(t),
            _ => None,
        };
        let boot = self.restart.boot.map(|b| b.at);
        [chip, boot, hang(self.s4), hang(self.s0)]
            .into_iter()
            .flatten()
            .min()
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-023
    /// A core whose hang ([`CoreFault::HangFor`]) is over goes on. Its time has kept up with
    /// the chip's, its cycle counter has not.
    pub(super) fn end_hangs(&mut self) {
        for m4 in [true, false] {
            let CoreState::HungUntil(end) = self.state(m4) else {
                continue;
            };
            if self.core_time(m4) >= end {
                self.set_state(m4, CoreState::Running);
                let (core, pc, at) = (core_name(m4), self.core(m4).pc(), self.core_time(m4));
                self.log
                    .event(at, format!("the {core} goes on at pc={pc:#010x}"));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-021
    pub(super) fn boot_due(&self) -> bool {
        self.restart.boot.is_some_and(|b| b.at <= self.now_())
    }

    // TRLC-LINKS: REQ-SIM-018
    /// The controller sees a card that took hold of DAT0 or let it go.
    pub(super) fn card_line(&mut self) {
        if let Some((at, busy)) = self.emmc_faults.dat0.take() {
            let now = self.chip.now().max(at);
            self.chip.sd_dat0_busy(now, busy);
        }
    }

    // ---- memory

    // TRLC-LINKS: REQ-SIM-030
    /// A seed for random contents that differs from start to start.
    fn seed(&self) -> u64 {
        let p = &self.restart;
        let n = u64::from(p.resets) + u64::from(p.power_cycles);
        (self.model.ram_seed.unwrap_or(0)).wrapping_add(n.wrapping_mul(0xD6E8_FEB8_6659_FD93))
    }

    // TRLC-LINKS: REQ-SIM-030
    fn random(&self) -> Contents {
        Contents::Random(self.seed())
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Power-on contents: random by the seed, else zero. `sram`: the on-chip RAM too.
    fn fill_ram(&mut self, sram: bool) {
        let with = self
            .model
            .ram_seed
            .map_or(Contents::Bytes(0), |_| self.random());
        if sram {
            self.fill_sram(with);
        }
        self.fill_sdram(with);
    }

    // TRLC-LINKS: REQ-SIM-030
    fn fill_sram(&mut self, with: Contents) {
        let m = &mut self.mem;
        for (k, b) in [&mut m.sram1, &mut m.sram2, &mut m.ahb]
            .into_iter()
            .enumerate()
        {
            fill(b, with, k as u64);
        }
        self.mem.dma_dirty = vec![(0, u32::MAX)];
    }

    // TRLC-LINKS: REQ-SIM-030
    fn fill_sdram(&mut self, with: Contents) {
        fill(&mut self.mem.sdram, with, 3);
        self.mem.dma_dirty = vec![(0, u32::MAX)];
    }

    // ---- resets

    // TRLC-LINKS: REQ-SIM-016
    /// With resets that go on: handle one that reached the M4. False if none did.
    pub(super) fn restart_after(&mut self, resets: &[ResetOut]) -> bool {
        let cause = match self.chip.take_watchdog_cause() {
            Some(w) => Cause::Watchdog(w),
            None => match resets.iter().find(|r| whole_m4(r)) {
                Some(r) => Cause::Rgu(r.output),
                None => return false,
            },
        };
        self.chip_was_reset(cause);
        true
    }

    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-038
    /// Core stops that a run with these options does not end at. False: as usual.
    pub(super) fn model_stop(&mut self, m4: bool, why: CoreStop, reset_req: bool) -> bool {
        if let CoreStop::PcHook(a) = why {
            if m4 && self.model.dump_pcs.contains(&a) {
                self.dump(&format!("m4 at {a:#010x}"));
            }
            return true;
        }
        if why == CoreStop::Lockup && self.model.lockup_goes_on {
            self.lockup(m4);
            return true;
        }
        let Some(r) = self.model.reset.filter(|_| reset_req) else {
            return false;
        };
        if m4 || r.m0_sysreset {
            let now = self.now_();
            self.chip.external_reset(now, ExtReset::SysReset);
            self.chip_was_reset(Cause::SysReset(m4));
        } else {
            let now = self.now_();
            self.log.event(now, "SYSRESETREQ of the m0 ignored");
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-038
    fn lockup(&mut self, m4: bool) {
        let (core, pc) = (core_name(m4), self.core(m4).pc());
        let on = self.model.lockup_goes_on;
        self.set_state(
            m4,
            if on {
                CoreState::Hung
            } else {
                CoreState::Stopped(CoreStop::Lockup)
            },
        );
        let now = self.now_();
        self.log.event(now, format!("lockup: {core} pc={pc:#010x}"));
    }

    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-030
    /// The chip's blocks have been reset: the cores follow, and the unit starts again.
    fn chip_was_reset(&mut self, cause: Cause) {
        let r = self.model.reset.unwrap_or_default();
        let now = self.now_();
        self.restart.resets += 1;
        let n = self.restart.resets;
        let flag = u8::from(self.chip.p.wwdt.wdtof());
        self.log
            .event(now, format!("reset {n}: {} wdtof={flag}", cause.text()));
        self.reset_cores(cause != Cause::Rgu(out::M4));
        if self.emmc.as_ref().is_some_and(Emmc::stuck_busy) {
            self.emmc_faults.dat0 = Some((now, true)); // the card was not reset
        }
        if n > r.max {
            self.log
                .event(now, format!("no start left after {} restarts", r.max));
            self.s4 = CoreState::Stopped(CoreStop::ResetRequested);
            return;
        }
        self.lose(&r, cause.keeps_memmap());
        if matches!(cause, Cause::Watchdog(_)) && self.loader().hangs_after_watchdog {
            self.restart.boot = None;
            let t = "loader: starts nothing after a watchdog reset until the power is cut";
            self.log.event(now, t);
            return;
        }
        if cause.keeps_memmap() {
            self.m0_after_periph(&r);
            if r.from_memmap && self.chip.m4_memmap() != ROM.0 {
                return self.start_at_memmap();
            }
        }
        self.boot_again(now);
    }

    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-030, REQ-SIM-117
    /// Memory that a reset clears, and after one of the whole chip the backup registers (the
    /// watchdog's flag is the chip's: [`lpc43xx::reset::ResetOptions::clear_wdtof`]).
    fn lose(&mut self, r: &ResetModel, is_partial: bool) {
        let with = self
            .model
            .ram_seed
            .map_or(Contents::Bytes(LOST), |_| self.random());
        if r.loses.local_sram {
            self.fill_sram(with);
        }
        if !r.sdram_kept {
            self.fill_sdram(with);
        }
        if r.loses.backup_registers && !is_partial {
            let all: Vec<_> = (0..64).map(|n| (REGFILE + 4 * n, 0)).collect();
            self.poke(&all);
        }
    }

    // TRLC-LINKS: REQ-SIM-016
    /// Both cores (or the M4 alone) take reset and are held.
    fn reset_cores(&mut self, both: bool) {
        let now = self.now_();
        self.m4_resets.push(now);
        for b in &mut self.bad {
            b.over |= b.what.until_reset && now > b.what.from;
        }
        self.t4 = now;
        self.reset_core(true);
        if both {
            self.t0 = now;
            self.reset_core(false);
        }
        self.break_usb0();
    }

    // TRLC-LINKS: REQ-SIM-016
    /// The vector fetch goes to the boot ROM area (read as zeros): the loader sets the stack
    /// and the entry.
    fn reset_core(&mut self, m4: bool) {
        self.reset_core_at(m4, ROM.0);
        self.set_state(m4, CoreState::Held);
    }

    // TRLC-LINKS: REQ-SIM-016
    fn reset_core_at(&mut self, m4: bool, shadow: u32) {
        // the interrupt lines the core still shows from before are gone with the blocks
        let lines = if m4 { self.irq4 } else { u64::from(self.irq0) };
        for n in changed_lines(lines, 64) {
            self.core_mut(m4).set_irq(n, false);
        }
        if m4 {
            self.irq4 = 0;
        } else {
            self.irq0 = 0;
        }
        let mut fake = Vec::new();
        let mut bus = ResetBus {
            mem: &mut self.mem,
            shadow,
            faults: &mut fake,
        };
        let core = if m4 { &mut self.m4 } else { &mut self.m0 };
        core.reset(&mut bus);
        self.sync_irqs();
    }

    // TRLC-LINKS: REQ-SIM-016
    /// The M0 after a reset that leaves the RGU alone: held, or, if it was released, running
    /// again from M0APPMEMMAP.
    fn m0_after_periph(&mut self, r: &ResetModel) {
        if !r.m0_restarts {
            let now = self.chip.now();
            self.loader_write(now, HOLD_M0);
        } else if !self.chip.m0_held() {
            self.reset_core_at(false, self.chip.m0app_memmap());
            self.s0 = CoreState::Running;
            let now = self.now_();
            self.log.event(now, "m0 runs again from M0APPMEMMAP");
        }
    }

    // TRLC-LINKS: REQ-SIM-016
    fn start_at_memmap(&mut self) {
        let m = self.chip.m4_memmap();
        self.reset_core_at(true, m);
        self.s4 = CoreState::Running;
        let now = self.now_();
        let pc = self.m4.pc();
        self.started(now, format!("M4MEMMAP {m:#010x} pc={pc:#010x}"));
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-030
    /// The boot ROM and the loader run again from `at` on.
    fn boot_again(&mut self, at: Ps) {
        if self.spifi.is_some() && self.model.loader.is_none() && self.given.is_none() {
            self.rom_boot_pending = true;
            self.log.event(at, "boot ROM: from SPIFI");
            return;
        }
        if let Some(l) = self.next_loader.take() {
            self.model.loader = Some(*l);
            self.script_keys.1 = self.script_keys.0.take();
            self.log.event(at, "loader: from here on the script's");
        }
        let at = at + self.loader().delay;
        self.restart.boot = Some(Boot { at, step: 0 });
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-030
    /// Another loader model for the starts that a later reset or power cycle leads to. Until
    /// then nothing changes: the reset finds the unit as it is. Err: the boot ROM starts it.
    pub fn set_next_loader(&mut self, l: ScriptLoader) -> Result<(), String> {
        if self.spifi.is_some() {
            return Err("a unit with a SPIFI flash has no loader model".into());
        }
        self.next_loader = Some(Box::new(l.model));
        self.script_keys.0 = Some(l.keys);
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-030, REQ-SIM-117
    /// Record the state of the board, the M4 being about to execute the first instruction of a
    /// start. It does not have the loader's options, so that two loader models can be
    /// compared by what they leave behind, nor the lines that wait to be printed.
    pub(super) fn record_start(&mut self, io: &mut Io<'_>) {
        self.restart.state_due = false;
        let options = (self.model.loader.take(), self.next_loader.take());
        let events = std::mem::take(&mut self.log.events);
        let access = self.log.access.take();
        let dumps = std::mem::take(&mut self.dumps);
        let mut done = self.log.injections.clone();
        done.retain(|i| !i.sets_the_loader());
        let injections = std::mem::replace(&mut self.log.injections, done);
        #[cfg(feature = "snapshot")]
        let text = Chip::save_text(self).and_then(|t| io.board_text(t));
        #[cfg(not(feature = "snapshot"))]
        let text = {
            let _ = io;
            Err("a build without the `snapshot` feature".into())
        };
        (self.model.loader, self.next_loader) = options;
        self.log.events = events;
        self.log.access = access;
        self.log.injections = injections;
        self.dumps = dumps;
        self.states.push(StartState {
            at: self.now_(),
            start: self.restart.starts,
            loader: self.script_keys.1.clone(),
            text,
        });
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-023
    /// Take the unit's power away for `off` and give it back: chip, card and RAM (on-chip RAM
    /// kept if `keep_sram`: a cut too short to lose it) start as at power-on. The other chips
    /// of the board are not touched.
    pub fn power_cycle(&mut self, off: Ps, keep_sram: bool) {
        let now = self.now_();
        self.chip.external_reset(now, ExtReset::PowerOn);
        if let Some(r) = &self.model.reset {
            self.chip.set_reset_options(r.chip);
        }
        self.restart.power_cycles += 1;
        self.fill_ram(!keep_sram);
        if let Some(e) = self.emmc.as_mut() {
            e.power_cycle();
        }
        self.emmc_faults.dat0 = Some((now, false));
        self.reset_cores(true);
        let n = self.restart.power_cycles;
        let sram = if keep_sram { "kept" } else { "lost" };
        let ms = off as f64 / sim_core::PS_PER_MS as f64;
        self.log.event(
            now,
            format!("power cycle {n}: off for {ms} ms, on-chip SRAM {sram}"),
        );
        self.boot_again(now + off);
    }

    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-023
    /// A reset from a script. Err: the run has no restart ([`HostModel::reset`]).
    pub fn scripted_reset(&mut self, r: ScriptedReset) -> Result<(), String> {
        if self.model.reset.is_none() {
            return Err("a scripted reset needs --chip-restarts".into());
        }
        let now = self.now_();
        self.log.event(now, format!("injected: reset {r:?}"));
        match r {
            ScriptedReset::Watchdog => self.chip.force_watchdog_reset(now),
            ScriptedReset::Core => self.loader_write(now, (RESET_CTRL0, 1, 0)),
            ScriptedReset::Pin => {
                self.chip.external_reset(now, ExtReset::Pin);
                self.chip_was_reset(Cause::Pin);
            }
            ScriptedReset::SysReset => {
                self.chip.external_reset(now, ExtReset::SysReset);
                self.chip_was_reset(Cause::SysReset(true));
            }
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-023
    /// A fault of a core now. Err: the core was not running, nothing happened.
    pub fn inject_core_fault(&mut self, m4: bool, f: CoreFault) -> Result<(), String> {
        let (core, pc, now) = (core_name(m4), self.core(m4).pc(), self.now_());
        if self.state(m4) != CoreState::Running {
            let t = format!("core fault {f:?} did not fire: the {core} is not running");
            self.log.event(now, t.clone());
            return Err(t);
        }
        self.log.event(
            now,
            format!("injected: {f:?} of the {core} at pc={pc:#010x}"),
        );
        match f {
            CoreFault::Hang => self.set_state(m4, CoreState::Hung),
            CoreFault::HangFor(t) => {
                let end = self.core_time(m4).max(now).saturating_add(t);
                self.set_state(m4, CoreState::HungUntil(end));
            }
            CoreFault::Lockup => self.lockup(m4),
            CoreFault::HardFault => {
                if self.core_mut(m4).inject_hardfault() {
                    self.lockup(m4);
                }
            }
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-023
    /// The card gets stuck busy now, or is let go. Err: no card.
    pub fn card_busy(&mut self, on: bool) -> Result<(), String> {
        let now = self.now_();
        self.emmc.as_mut().ok_or("no card")?.set_stuck_busy(now, on);
        self.emmc_faults.dat0 = Some((now, on));
        let how = if on { "stuck busy" } else { "no longer busy" };
        self.log.event(now, format!("injected: the card is {how}"));
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-061
    /// USB0 endpoint `ep` is disabled in the device controller. Err: it was not enabled.
    pub fn disable_usb_endpoint(&mut self, ep: u8) -> Result<(), String> {
        let now = self.now_();
        if !self.chip.p.usb[0].disable_endpoint(ep) {
            let t = format!("USB0 endpoint {ep:#04x} was not enabled: nothing happened");
            self.log.event(now, t.clone());
            return Err(t);
        }
        self.chip.invalidate();
        self.log
            .event(now, format!("injected: USB0 endpoint {ep:#04x} disabled"));
        Ok(())
    }

    // ---- the loader

    // TRLC-LINKS: REQ-SIM-030
    pub(super) fn loader_write(&mut self, at: Ps, (addr, v, _): Write) {
        let mut ext = lpc43xx::chip::NoExt;
        let now = self.chip.now().max(at);
        self.chip
            .write(&Access::m4(now), (addr, 4, v), (&mut ext, &mut self.mem));
        // a loader that works waits for the watchdog's clock domain
        self.chip.p.wwdt.finish_sync();
        self.forget_pin_writes();
    }

    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-030
    /// A reset that this run does not restart from ends the loader too: no image follows.
    pub(super) fn stop_boot(&mut self) {
        self.restart.boot = None;
    }

    // TRLC-LINKS: REQ-SIM-030
    /// One step of the loader: a register write, or at the end the image.
    pub(super) fn boot_step(&mut self, io: &mut Io<'_>) {
        let Some(b) = self.restart.boot else { return };
        let l = self.loader();
        let writes = loader_writes(&l);
        if let Some(&w) = writes.get(b.step) {
            if is_core_register(w.0) {
                self.leave_in_core(true, (w.0, w.1));
            } else {
                self.loader_write(b.at, w);
            }
            let step = b.step + 1;
            let after = if step == writes.len() { l.reg_delay } else { 0 };
            self.restart.boot = Some(Boot {
                at: b.at + w.2 * PS_PER_US + after,
                step,
            });
        } else {
            self.restart.boot = None;
            self.catch_up(b.at, io);
            self.leave_card(l.card, io);
            self.load_and_start(&l);
        }
        self.sync_irqs();
        self.emit(io);
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-030
    /// The card as the loader leaves it (JESD84-B50 §6.4: identification, then CMD7).
    fn leave_card(&mut self, c: CardLeft, io: &mut Io<'_>) {
        const RCA: u32 = 1 << 16;
        if c == CardLeft::Untouched {
            return;
        }
        let at = self.chip.now();
        let end = self.with_sd_card(io, |card| {
            card.command(at, 0, 0);
            let mut t = at;
            if c == CardLeft::Transfer {
                for _ in 0..1000 {
                    let r = card.command(t, 1, 0x40FF_8080).resp;
                    if matches!(r, sim_core::sd::SdResponse::R48(o) if o >> 31 != 0) {
                        break;
                    }
                    t += sim_core::PS_PER_MS;
                }
                for (idx, arg) in [(2, 0), (3, RCA), (7, RCA)] {
                    card.command(t, idx, arg);
                }
            }
            t
        });
        // the identification took time
        self.catch_up(end.unwrap_or(at), io);
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Overwrite what the boot ROM and the loader overwrite, load an acceptable copy, start it.
    fn load_and_start(&mut self, l: &LoaderModel) {
        let now = self.chip.now();
        let seed = self.seed();
        for o in self.model.overwrites.clone() {
            let ok = self.mem.write_bytes(o.addr, &o.bytes(seed));
            let (a, n) = (o.addr, o.len);
            let how = if ok { "overwritten" } else { "is not RAM" };
            self.log
                .event(now, format!("loader: {a:#010x}+{n:#x} {how}"));
        }
        let Some((img, word, what, from)) = self.choose(l) else {
            return;
        };
        self.leave_m0(l);
        for s in &img.segments {
            if !self.mem.write_bytes(s.addr, &s.data) {
                let a = s.addr;
                let t = format!("loader: section at {a:#010x} is not RAM: nothing started");
                self.log.event(now, t);
                return;
            }
        }
        let sp = match l.word_18 {
            Word18::Stack => word,
            _ => crate::assemble::sp_for(&img),
        };
        if let Word18::Clear(n) = l.word_18 {
            let ok = self.mem.write_bytes(word, &vec![0; n as usize]);
            let how = if ok { "cleared" } else { "is not RAM" };
            self.log
                .event(now, format!("loader: word 0x18 {word:#010x}+{n:#x} {how}"));
        }
        self.mem.dma_dirty = vec![(0, u32::MAX)];
        match l.wdtof {
            Wdtof::Keep => {}
            Wdtof::Clear => self.chip.p.wwdt.force_wdtof(false),
            Wdtof::Set => self.chip.p.wwdt.force_wdtof(true),
        }
        if self.restart.starts == 0 {
            self.log.first_image = Some(from);
        }
        self.start_m4(&img, sp, &what);
        if l.masks_interrupts {
            self.m4.mask_interrupts();
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    fn start_m4(&mut self, img: &LoadImage, sp: u32, what: &str) {
        let now = self.chip.now();
        self.t4 = now;
        self.t0 = self.t0.max(now);
        self.m4.start(img.entry | 1, sp);
        self.s4 = CoreState::Running;
        let pc = img.entry & !1;
        self.started(now, format!("{what} pc={pc:#010x} sp={sp:#010x}"));
    }

    // TRLC-LINKS: REQ-SIM-042
    fn started(&mut self, now: Ps, what: String) {
        self.restart.starts += 1;
        let n = self.restart.starts;
        let flag = u8::from(self.chip.p.wwdt.wdtof());
        let text = format!("start {n}: {what} wdtof={flag}");
        self.chip.diag().new_start();
        self.log.event(now, text.clone());
        if self.model.dump_starts {
            self.dump(&text);
        }
        self.restart.state_due = self.model.state_starts;
    }

    // TRLC-LINKS: REQ-SIM-030
    /// The image to start, its word 0x18 and its name; None when nothing can be started. A given
    /// image is the first to start, and later the one for a unit without one in its eMMC.
    fn choose(&mut self, l: &LoaderModel) -> Option<Choice> {
        let given = |g: Arc<LoadImage>| (g, 0, "given image".into(), FirstImage::Given);
        if self.restart.starts == 0 || self.emmc.is_none() {
            if let Some(g) = self.given.clone() {
                return Some(given(g));
            }
        }
        if self.given.is_some() && self.card_is_blank() {
            return self.given.clone().map(given);
        }
        self.choose_copy(l)
    }

    // TRLC-LINKS: REQ-SIM-030
    /// The card can be read and has nothing where the headers of both host copies are. A card
    /// that cannot be read, or has a damaged copy, is not blank: a unit would not start then.
    /// The loader has no part in this, so it is no access that a fault could strike.
    fn card_is_blank(&mut self) -> bool {
        let Some(e) = self.emmc.as_mut() else {
            return true;
        };
        let bad: Vec<u64> = e
            .read_error_sectors()
            .filter(|(_, s)| s.healed_at.is_none())
            .map(|(lba, _)| lba)
            .collect();
        if e.stuck_busy() || self.emmc_faults.cut || self.emmc_faults.fail_reads {
            return false;
        }
        let was = trace::reads_for(e, Reader::Sim("blank-check"));
        let blank = [0, 1].into_iter().all(|n| {
            let mut h = [0u8; storage::SECTOR];
            let lba = storage::partition(n).map_or(0, |p| u64::from(p.0));
            if let Some(s) = e.store(Partition::User) {
                s.read(lba * storage::SECTOR as u64, &mut h);
            }
            !bad.contains(&lba) && (h.iter().all(|&b| b == 0) || h.iter().all(|&b| b == 0xFF))
        });
        trace::reads_for(e, was);
        self.account_card(0);
        blank
    }

    // TRLC-LINKS: REQ-SIM-030
    fn choose_copy(&mut self, l: &LoaderModel) -> Option<Choice> {
        let now = self.chip.now();
        let order = if l.fallback {
            vec![l.first, 1 - l.first]
        } else {
            vec![l.first]
        };
        for n in order {
            let img = match self.read_copy(n, l.check) {
                Ok(i) => i,
                Err(e) => {
                    let (Refused::Unreadable(why) | Refused::NotValid(why)) = &e;
                    let t = format!("loader: copy {n} refused: {why}");
                    self.log.event(now, t);
                    if l.stops_at_unreadable && matches!(e, Refused::Unreadable(_)) {
                        let t = "loader: gives up, as a copy cannot be read";
                        self.log.event(now, t);
                        return None;
                    }
                    continue;
                }
            };
            return match crate::image::host_image_sections(&img) {
                Ok(h) => {
                    let crc = crc32fast::hash(&img);
                    let what = format!("copy {n} crc32={crc:#010x}");
                    let from = FirstImage::Copy(n, Arc::new(img));
                    Some((Arc::new(h.load), h.header_word_18, what, from))
                }
                Err(e) => {
                    let t = format!("loader: copy {n} accepted but not startable ({e})");
                    self.log.event(now, t);
                    None
                }
            };
        }
        self.log.event(now, "loader: no acceptable copy");
        None
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Host copy `n` from the card, if it passes `check`.
    fn read_copy(&mut self, n: u32, check: Check) -> Result<Vec<u8>, Refused> {
        let (hdr, cap) = storage::partition(n).ok_or("no such record")?;
        let mut h = [0u8; storage::SECTOR];
        self.loader_reads(u64::from(hdr), &mut h)
            .map_err(|e| Refused::Unreadable(format!("its header: {e}")))?;
        let mut rd = |_: u64, b: &mut [u8]| b.copy_from_slice(&h[..b.len()]);
        let ph = storage::read_header(&mut rd, n).ok_or("no such record")?;
        if !ph.valid(cap) {
            return Err("bad storage header".into());
        }
        let len = ph.size as usize;
        let mut img = vec![0u8; len.next_multiple_of(storage::SECTOR)];
        self.loader_reads(u64::from(hdr) + 1, &mut img)
            .map_err(Refused::Unreadable)?;
        img.truncate(len);
        if check >= Check::Crc && crc32fast::hash(&img) != ph.crc {
            return Err("storage CRC".into());
        }
        if check >= Check::Image {
            crate::image::parse_host_image(&img).map_err(|e| Refused::NotValid(e.to_string()))?;
        }
        Ok(img)
    }
}

/// Why the loader does not take a copy.
enum Refused {
    Unreadable(String),
    NotValid(String),
}

impl From<&str> for Refused {
    // TRLC-LINKS: REQ-SIM-030
    fn from(why: &str) -> Self {
        Refused::NotValid(why.into())
    }
}

/// What a memory is filled with.
#[derive(Clone, Copy)]
enum Contents {
    Bytes(u8),
    Random(u64),
}

// TRLC-LINKS: REQ-SIM-030
/// Fill memory number `n`.
fn fill(b: &mut [u8], with: Contents, n: u64) {
    match with {
        Contents::Random(s) => crate::hostmodel::random_fill(b, s.wrapping_add(n)),
        Contents::Bytes(v) => b.fill(v),
    }
}
