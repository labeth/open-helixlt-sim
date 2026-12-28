// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! System control block at 0x400F_C000 (UM10562 chapter 3, Table 9; flash accelerator
//! FLASHCFG from chapter 4, Table 49). Clocks: IRC 12 MHz, main oscillator (optional crystal),
//! PLL0 (main) and PLL1 (alt), CCLK / PCLK / EMC / USB / SPIFI dividers; PCONP; RSID; external
//! interrupts EINT0-3; reset control.

use crate::bus::{lane_merge, lane_read};
use crate::diag::Diag;
use sim_core::{Ps, PS_PER_US};

/// IRC nominal frequency (UM10562 §3.8.1: 12 MHz, trimmed to ±1 %).
pub const IRC_HZ: u64 = 12_000_000;

#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct SysconOptions {
    /// Crystal on XTAL1/XTAL2, if any (the Helix LT panel does not use one: spec 06 §1.1).
    pub xtal_hz: Option<u64>,
    /// PLL lock time after a feed that enables or changes a PLL. The manuals give none; the
    /// firmware polls PLOCK, so the value only shifts timing.
    pub pll_lock_ps: Ps,
    /// Main oscillator start-up time after OSCEN (no figure in UM10562 §3.8.2.1 for the
    /// status flag; board-dependent).
    pub osc_start_ps: Ps,
}

impl Default for SysconOptions {
    // TRLC-LINKS: REQ-SIM-008
    fn default() -> Self {
        SysconOptions {
            xtal_hz: None,
            pll_lock_ps: 100 * PS_PER_US,
            osc_start_ps: 1000 * PS_PER_US,
        }
    }
}

/// Reset causes (RSID bits, Table 28).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum ResetCause {
    PowerOn,
    External,
    Watchdog,
    Brownout,
    SysReset,
    Lockup,
}

#[derive(Clone, Copy, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Pll {
    con: u32,
    cfg: u32,
    /// Values in effect after the last valid feed.
    act_con: u32,
    act_cfg: u32,
    lock_at: Option<Ps>,
    feed_aa: bool,
}

impl Pll {
    // TRLC-LINKS: REQ-SIM-012
    fn enabled(&self) -> bool {
        self.act_con & 1 != 0
    }
    // TRLC-LINKS: REQ-SIM-012
    fn locked(&self, now: Ps) -> bool {
        self.enabled() && self.lock_at.is_some_and(|t| now >= t)
    }
    // TRLC-LINKS: REQ-SIM-012
    fn m(&self) -> u64 {
        (self.act_cfg & 0x1F) as u64 + 1
    }
    // TRLC-LINKS: REQ-SIM-012
    fn p(&self) -> u64 {
        1 << ((self.act_cfg >> 5) & 3)
    }
    // TRLC-LINKS: REQ-SIM-012
    fn stat(&self, now: Ps) -> u32 {
        let mut v = self.act_cfg & 0x7F;
        if self.enabled() {
            v |= 1 << 8;
        }
        if self.locked(now) {
            v |= 1 << 10;
        }
        v
    }
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Syscon {
    pub opts: SysconOptions,
    flashcfg: u32,
    pll: [Pll; 2],
    pcon: u32,
    pub pconp: u32,
    pconp1: u32,
    pboost: u32,
    emcclksel: u32,
    cclksel: u32,
    usbclksel: u32,
    clksrcsel: u32,
    pclksel: u32,
    spificlksel: u32,
    extint: u32,
    extmode: u32,
    extpolar: u32,
    eint_level: [bool; 4],
    rsid: u32,
    rstcon0: u32,
    rstcon1: u32,
    emcdlyctl: u32,
    emccal: u32,
    scs: u32,
    osc_ready_at: Option<Ps>,
    lcd_cfg: u32,
    cansleepclr: u32,
    canwakeflags: u32,
    dmacreqsel: u32,
    clkoutcfg: u32,
    matrix_arb: u32,
    /// Set when a register write changed a clock; the chip re-reads the clock tree.
    pub clocks_changed: bool,
    /// Pending peripheral resets requested through RSTCON0/1 (bit masks), taken by the chip.
    pub reset_request: (u32, u32),
}

/// Readable registers (Table 9): word offset and value at a time.
type SysconRead = (u32, fn(&Syscon, Ps) -> u32);
const SYSCON_READS: [SysconRead; 35] = [
    (0x000, |s, _| s.flashcfg),
    (0x080, |s, _| s.pll[0].con),
    (0x084, |s, _| s.pll[0].cfg),
    (0x088, |s, now| s.pll[0].stat(now)),
    (0x0A0, |s, _| s.pll[1].con),
    (0x0A4, |s, _| s.pll[1].cfg),
    (0x0A8, |s, now| s.pll[1].stat(now)),
    (0x08C, |_, _| 0),
    (0x0AC, |_, _| 0),
    (0x0C0, |s, _| s.pcon),
    (0x0C4, |s, _| s.pconp),
    (0x0C8, |s, _| s.pconp1),
    (0x100, |s, _| s.emcclksel),
    (0x104, |s, _| s.cclksel),
    (0x108, |s, _| s.usbclksel),
    (0x10C, |s, _| s.clksrcsel),
    (0x110, |s, _| s.cansleepclr),
    (0x114, |s, _| s.canwakeflags),
    (0x140, |s, _| s.extint),
    (0x148, |s, _| s.extmode),
    (0x14C, |s, _| s.extpolar),
    (0x180, |s, _| s.rsid),
    (0x188, |s, _| s.matrix_arb),
    (0x1A0, |s, now| {
        (s.scs & 0x3F) | if s.osc_ready(now) { 0x40 } else { 0 }
    }),
    (0x1A8, |s, _| s.pclksel),
    (0x1B0, |s, _| s.pboost),
    (0x1B4, |s, _| s.spificlksel),
    (0x1B8, |s, _| s.lcd_cfg),
    (0x1C0, |_, _| 0x100), // USB_NEED_CLK reset value 1; no USB activity modelled here
    (0x1C4, |s, _| s.dmacreqsel),
    (0x1C8, |s, _| s.clkoutcfg),
    (0x1CC, |s, _| s.rstcon0),
    (0x1D0, |s, _| s.rstcon1),
    (0x1DC, |s, _| s.emcdlyctl),
    (0x1E0, |s, _| s.emccal),
];

/// Stored values a narrow write merges into; other offsets merge into 0.
type SysconRaw = (u32, fn(&Syscon) -> u32);
const SYSCON_RAW: [SysconRaw; 25] = [
    (0x000, |s| s.flashcfg),
    (0x080, |s| s.pll[0].con),
    (0x084, |s| s.pll[0].cfg),
    (0x0A0, |s| s.pll[1].con),
    (0x0A4, |s| s.pll[1].cfg),
    (0x0C0, |s| s.pcon & 0x1F),
    (0x0C4, |s| s.pconp),
    (0x0C8, |s| s.pconp1),
    (0x100, |s| s.emcclksel),
    (0x104, |s| s.cclksel),
    (0x108, |s| s.usbclksel),
    (0x10C, |s| s.clksrcsel),
    (0x148, |s| s.extmode),
    (0x14C, |s| s.extpolar),
    (0x188, |s| s.matrix_arb),
    (0x1A0, |s| s.scs),
    (0x1A8, |s| s.pclksel),
    (0x1B0, |s| s.pboost),
    (0x1B4, |s| s.spificlksel),
    (0x1B8, |s| s.lcd_cfg),
    (0x1C4, |s| s.dmacreqsel),
    (0x1C8, |s| s.clkoutcfg),
    (0x1CC, |s| s.rstcon0),
    (0x1D0, |s| s.rstcon1),
    (0x1DC, |s| s.emcdlyctl),
];

/// Writable registers (Table 9): word offset and handler.
type SysconWrite = (u32, fn(&mut Syscon, (Ps, &mut Diag), u32));
const SYSCON_WRITES: [SysconWrite; 32] = [
    (0x000, Syscon::write_flashcfg),
    (0x080, |s, _, v| s.pll[0].con = v & 1),
    (0x084, |s, _, v| s.pll[0].cfg = v & 0x7F),
    (0x0A0, |s, _, v| s.pll[1].con = v & 1),
    (0x0A4, |s, _, v| s.pll[1].cfg = v & 0x7F),
    (0x08C, |s, cx, v| s.write_feed(0, cx, v)),
    (0x0AC, |s, cx, v| s.write_feed(1, cx, v)),
    (0x0C0, Syscon::write_pcon),
    (0x0C4, |s, _, v| s.pconp = v),
    (0x0C8, |s, _, v| s.pconp1 = v & 0x8),
    (0x100, |s, _, v| {
        s.set_clock_reg(|s| &mut s.emcclksel, v & 1)
    }),
    (0x104, |s, _, v| {
        s.set_clock_reg(|s| &mut s.cclksel, v & 0x11F)
    }),
    (0x108, |s, _, v| {
        s.set_clock_reg(|s| &mut s.usbclksel, v & 0x31F)
    }),
    (0x10C, Syscon::write_clksrcsel),
    (0x110, |s, _, v| s.cansleepclr &= !(v & 6)),
    (0x114, |s, _, v| s.canwakeflags &= !(v & 6)),
    (0x140, Syscon::write_extint),
    (0x148, |s, _, v| s.extmode = v & 0xF),
    (0x14C, |s, _, v| s.extpolar = v & 0xF),
    (0x180, |s, _, v| s.rsid &= !(v & 0x3F)),
    (0x188, |s, _, v| s.matrix_arb = v),
    (0x1A0, Syscon::write_scs),
    (0x1A8, |s, _, v| {
        s.set_clock_reg(|s| &mut s.pclksel, v & 0x1F)
    }),
    (0x1B0, Syscon::write_pboost),
    (0x1B4, |s, _, v| s.spificlksel = v & 0x31F),
    (0x1B8, |s, _, v| s.lcd_cfg = v & 0x1F),
    (0x1C4, |s, _, v| s.dmacreqsel = v & 0xFFFF),
    (0x1C8, Syscon::write_clkoutcfg),
    (0x1CC, Syscon::write_rstcon0),
    (0x1D0, Syscon::write_rstcon1),
    (0x1DC, |s, _, v| s.emcdlyctl = v & 0x1F1F_1F1F),
    (0x1E0, Syscon::write_emccal),
];

impl Syscon {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(opts: SysconOptions) -> Self {
        let mut s = Syscon {
            opts,
            flashcfg: 0,
            pll: [Pll::default(); 2],
            pcon: 0,
            pconp: 0,
            pconp1: 0,
            pboost: 0,
            emcclksel: 0,
            cclksel: 0,
            usbclksel: 0,
            clksrcsel: 0,
            pclksel: 0,
            spificlksel: 0,
            extint: 0,
            extmode: 0,
            extpolar: 0,
            eint_level: [false; 4],
            rsid: 0,
            rstcon0: 0,
            rstcon1: 0,
            emcdlyctl: 0,
            emccal: 0,
            scs: 0,
            osc_ready_at: None,
            lcd_cfg: 0,
            cansleepclr: 0,
            canwakeflags: 0,
            dmacreqsel: 0,
            clkoutcfg: 0,
            matrix_arb: 0,
            clocks_changed: true,
            reset_request: (0, 0),
        };
        s.reset(ResetCause::PowerOn);
        s
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self, cause: ResetCause) {
        let keep_scs = self.scs & 0b1010;
        self.reset_registers();
        match cause {
            ResetCause::PowerOn => self.power_on_reset(1),
            ResetCause::Brownout => self.power_on_reset(1 << 3),
            ResetCause::External => self.warm_reset(keep_scs, 1 << 1),
            ResetCause::Watchdog => self.warm_reset(keep_scs, 1 << 2),
            ResetCause::SysReset => self.warm_reset(keep_scs, 1 << 4),
            ResetCause::Lockup => self.warm_reset(keep_scs, 1 << 5),
        }
        self.clocks_changed = true;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Register reset values common to every reset cause.
    fn reset_registers(&mut self) {
        self.flashcfg = 0x303A;
        self.pll = [Pll::default(); 2];
        self.pcon &= 0xF00; // flags survive non-POR resets (Table 14 notes)
        self.pconp = 0x0408_829E;
        self.pconp1 = 0x8;
        self.pboost = 0x3;
        self.emcclksel = 0;
        self.cclksel = 0x01;
        self.usbclksel = 0;
        self.clksrcsel = 0;
        self.pclksel = 0x04;
        self.spificlksel = 0;
        self.extint = 0;
        self.extmode = 0;
        self.extpolar = 0;
        self.rstcon0 = 0;
        self.rstcon1 = 0;
        self.emcdlyctl = 0x210;
        self.emccal = 0x1F00;
        // Table 33 gives bit reset values EMCSC = 1, MCIPWRAL = 1 (0x09); Table 9 says 0.
        self.scs = 0x09;
        self.osc_ready_at = None;
        self.lcd_cfg = 0;
        self.cansleepclr = 0;
        self.canwakeflags = 0;
        self.dmacreqsel = 0;
        self.clkoutcfg = 0;
        self.matrix_arb = 0x0001_000D; // Table 7 field reset values (PRI_ICODE 1, PRI_DCODE 3)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Power-on and brown-out reset: PCON flags cleared, RSID holds only this cause.
    fn power_on_reset(&mut self, rsid: u32) {
        self.pcon = 0;
        self.rsid = rsid;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Other resets keep SCS bits 1 and 3 and add their RSID flag.
    fn warm_reset(&mut self, keep_scs: u32, rsid_bit: u32) {
        self.scs = (self.scs & !0b1010) | keep_scs;
        self.rsid |= rsid_bit;
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn read_pconp1(&self) -> u32 {
        self.pconp1
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn rsid(&self) -> u32 {
        self.rsid
    }

    // ------------------------------------------------------------ clock tree

    // TRLC-LINKS: REQ-SIM-012
    fn osc_ready(&self, now: Ps) -> bool {
        self.scs & 0x20 != 0
            && self.opts.xtal_hz.is_some()
            && self.osc_ready_at.is_some_and(|t| now >= t)
    }

    // TRLC-LINKS: REQ-SIM-012
    /// sysclk: IRC or main oscillator (CLKSRCSEL, Table 22).
    pub fn sysclk(&self, now: Ps) -> u64 {
        if self.clksrcsel & 1 != 0 {
            if self.osc_ready(now) {
                self.opts.xtal_hz.unwrap_or(0)
            } else {
                0
            }
        } else {
            IRC_HZ
        }
    }

    // TRLC-LINKS: REQ-SIM-012
    fn pll_in(&self, n: usize, now: Ps) -> u64 {
        if n == 0 {
            self.sysclk(now)
        } else if self.osc_ready(now) {
            // §3.10: the Alt PLL takes the main oscillator only.
            self.opts.xtal_hz.unwrap_or(0)
        } else {
            0
        }
    }

    // TRLC-LINKS: REQ-SIM-012
    /// PLL output (M × input, §3.10.4) when enabled and locked, else 0.
    pub fn pll_out(&self, n: usize, now: Ps) -> u64 {
        let p = &self.pll[n];
        if p.locked(now) {
            self.pll_in(n, now) * p.m()
        } else {
            0
        }
    }

    // TRLC-LINKS: REQ-SIM-012
    fn div_src(&self, sel: u32, now: Ps) -> u64 {
        if sel & 0x100 != 0 {
            self.pll_out(0, now)
        } else {
            self.sysclk(now)
        }
    }

    // TRLC-LINKS: REQ-SIM-012
    /// CPU clock (CCLKSEL, Table 20). 0 = no clock.
    pub fn cclk(&self, now: Ps) -> u64 {
        let d = (self.cclksel & 0x1F) as u64;
        if d == 0 {
            return 0;
        }
        self.div_src(self.cclksel, now) / d
    }

    // TRLC-LINKS: REQ-SIM-012
    /// APB peripheral clock (PCLKSEL, Table 23): the same base clock as the CPU divider.
    pub fn pclk(&self, now: Ps) -> u64 {
        let d = (self.pclksel & 0x1F) as u64;
        if d == 0 {
            return 0;
        }
        self.div_src(self.cclksel, now) / d
    }

    // TRLC-LINKS: REQ-SIM-012
    pub fn emcclk(&self, now: Ps) -> u64 {
        self.cclk(now) >> (self.emcclksel & 1)
    }

    // TRLC-LINKS: REQ-SIM-012
    pub fn usbclk(&self, now: Ps) -> u64 {
        let d = (self.usbclksel & 0x1F) as u64;
        if d == 0 {
            return 0;
        }
        let src = match (self.usbclksel >> 8) & 3 {
            0 => self.sysclk(now),
            1 => self.pll_out(0, now),
            2 => self.pll_out(1, now),
            _ => 0,
        };
        src / d
    }

    // TRLC-LINKS: REQ-SIM-012
    /// Next time a clock-relevant state changes on its own (PLL lock, oscillator ready).
    pub fn next_event(&self, now: Ps) -> Option<Ps> {
        let locks = self
            .pll
            .iter()
            .filter(|p| p.enabled())
            .filter_map(|p| p.lock_at);
        locks.chain(self.osc_ready_at).filter(|&t| t > now).min()
    }

    // TRLC-LINKS: REQ-SIM-012
    /// PLL0 lock interrupt (IRQ 16) and PLL1 lock (IRQ 32): asserted while locked (§3.3.1.4).
    pub fn plock_irq(&self, n: usize, now: Ps) -> bool {
        self.pll[n].locked(now)
    }

    // TRLC-LINKS: REQ-SIM-012
    /// Check the clock tree against the manual's limits; called when it changes.
    pub fn check_clocks(&self, now: Ps, diag: &mut Diag) {
        let cclk = self.cclk(now);
        self.check_cclk_limit((now, &mut *diag), cclk);
        self.check_flash_timing((now, &mut *diag), cclk);
        self.check_dividers((now, &mut *diag));
        self.check_plls((now, diag));
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-009
    /// CCLK must not exceed 100 MHz, or 120 MHz with PBOOST on (Table 18).
    fn check_cclk_limit(&self, (now, diag): (Ps, &mut Diag), cclk: u64) {
        let max = if self.boost() {
            120_000_000
        } else {
            100_000_000
        };
        if cclk > max {
            diag.danger(
                now,
                "syscon.cclk.max",
                format!(
                    "CCLK {cclk} Hz exceeds {max} Hz (PBOOST {:#x}, UM10562 Table 18)",
                    self.pboost
                ),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-012
    fn boost(&self) -> bool {
        self.pboost & 3 == 3
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-009
    /// Table 49: FLASHTIM + 1 clocks; 20 MHz per clock with boost off; 4 clocks to 120 MHz
    /// with boost on.
    fn check_flash_timing(&self, (now, diag): (Ps, &mut Diag), cclk: u64) {
        let clocks = ((self.flashcfg >> 12) & 0xF) as u64 + 1;
        let ok = (self.boost() && clocks >= 4) || cclk <= clocks * 20_000_000;
        if !ok {
            diag.danger(now, "syscon.flashtim", format!(
                "FLASHTIM {} ({} clocks) too short for CCLK {} Hz (UM10562 Table 49): a real part may misread flash",
                clocks - 1, clocks, cclk));
        }
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-009
    /// CCLKDIV 0, CCLKSEL on an unlocked PLL0 and unsupported PCLKDIV values are reported.
    fn check_dividers(&self, (now, diag): (Ps, &mut Diag)) {
        if self.cclksel & 0x1F == 0 {
            diag.danger(
                now,
                "syscon.cclk.off",
                "CCLKDIV = 0: the CPU clock is stopped (Table 20)",
            );
        }
        if self.cclksel & 0x100 != 0 && !self.pll[0].locked(now) {
            diag.warn(now, "syscon.cclk.unlocked",
                "CCLKSEL selects PLL0 while it is not enabled and locked (§3.10.6 step 5); the model stops the clock");
        }
        if self.pclksel & 0x1F > 4 {
            diag.warn(
                now,
                "syscon.pclkdiv",
                format!("PCLKDIV {} not supported (Table 23)", self.pclksel & 0x1F),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-009
    /// Enabled PLLs must keep input, FCCO and output inside the §3.10.4 limits.
    fn check_plls(&self, (now, diag): (Ps, &mut Diag)) {
        for (n, p) in self.pll.iter().enumerate().filter(|(_, p)| p.enabled()) {
            let fin = self.pll_in(n, now);
            let fcco = fin * p.m() * 2 * p.p();
            let fout = fin * p.m();
            if !pll_in_range(fin, fcco, fout) {
                diag.warn(
                    now,
                    &format!("syscon.pll{n}.range"),
                    format!(
                        "PLL{n}: in {fin} Hz, FCCO {fcco} Hz, out {fout} Hz outside §3.10.4 limits"
                    ),
                );
            }
        }
    }

    // ------------------------------------------------------------ external interrupts

    // TRLC-LINKS: REQ-SIM-008
    /// Input level of the EINTn function (after pin inversion), with `selected` = the pin is
    /// configured for EINTn. Sets EXTINT per EXTMODE/EXTPOLAR (§3.3.4).
    pub fn eint_input(&mut self, n: usize, level: bool, selected: bool) {
        let old = self.eint_level[n];
        self.eint_level[n] = level;
        if !selected {
            return;
        }
        let bit = 1 << n;
        let pol = self.extpolar & bit != 0;
        if self.extmode & bit != 0 {
            if old != level && level == pol {
                self.extint |= bit;
            }
        } else if level == pol {
            self.extint |= bit;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn eint_irq(&self, n: usize) -> bool {
        self.extint & (1 << n) != 0
    }

    // ------------------------------------------------------------ registers

    // TRLC-LINKS: REQ-SIM-008
    /// Every access in 0x400F_C000-0x400F_FFFF other than the second feed write breaks a feed
    /// sequence (§3.3.1.5).
    fn break_feed(&mut self, off: u32) {
        for (n, p) in self.pll.iter_mut().enumerate() {
            if off != 0x8C + 0x20 * n as u32 {
                p.feed_aa = false;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn read(&mut self, now: Ps, off: u32, size: u8) -> Option<u32> {
        self.break_feed(off);
        let &(_, get) = SYSCON_READS.iter().find(|r| r.0 == off & !3)?;
        Some(lane_read(get(self, now), off, size))
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn write(
        &mut self,
        (now, diag): (Ps, &mut Diag),
        (off, size): (u32, u8),
        value: u32,
    ) -> bool {
        self.break_feed(off);
        let w = off & !3;
        let v = lane_merge(self.read_raw(w), (off, size), value);
        let Some(&(_, set)) = SYSCON_WRITES.iter().find(|r| r.0 == w) else {
            return false;
        };
        set(self, (now, diag), v);
        true
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// FLASHCFG: flash access time; bits 11:0 must keep their reset value.
    fn write_flashcfg(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        if v & 0xFFF != 0x03A {
            diag.warn(
                now,
                "syscon.flashcfg.low",
                format!("FLASHCFG written {v:#x}: bits 11:0 must keep 0x03A (Table 49)"),
            );
        }
        self.flashcfg = v & 0xFFFF;
        self.clocks_changed = true;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// PLLnFEED: 0xAA then 0x55 activates PLLnCON/PLLnCFG (§3.3.1.5); anything else breaks it.
    fn write_feed(&mut self, n: usize, ctx: (Ps, &mut Diag), v: u32) {
        let b = v & 0xFF;
        let p = &mut self.pll[n];
        if b == 0xAA {
            p.feed_aa = true;
            return;
        }
        let complete = b == 0x55 && p.feed_aa;
        p.feed_aa = false;
        if complete {
            self.feed_complete(n, ctx);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// A completed feed: the written values become active; a changed or new enable relocks.
    fn feed_complete(&mut self, n: usize, (now, diag): (Ps, &mut Diag)) {
        let lock_ps = self.opts.pll_lock_ps;
        let p = &mut self.pll[n];
        let changed = p.con != p.act_con || p.cfg != p.act_cfg;
        p.act_con = p.con;
        p.act_cfg = p.cfg;
        if p.act_con & 1 == 0 {
            p.lock_at = None;
        } else if changed || p.lock_at.is_none() {
            p.lock_at = Some(now + lock_ps);
        }
        diag.trace(
            now,
            format!("PLL{n} feed: con {:#x} cfg {:#x}", p.act_con, p.act_cfg),
        );
        self.clocks_changed = true;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// PCON: power mode bits; flags 11:8 are write-1-to-clear (Table 14).
    fn write_pcon(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        self.pcon = (v & 0x1F) | (self.pcon & 0xF00 & !(v & 0xF00));
        if v & 3 != 0 {
            diag.unimpl(
                now,
                "syscon.pcon.pm",
                format!(
                    "PCON PM bits {:#x}: reduced power modes not modelled beyond WFI sleep",
                    v & 3
                ),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// CLKSRCSEL: sysclk source; changing it under an enabled PLL0 is reported.
    fn write_clksrcsel(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        if self.pll[0].enabled() && (v & 1) != self.clksrcsel {
            diag.warn(now, "syscon.clksrc.pll",
                "CLKSRCSEL changed while PLL0 is enabled (§3.3.3.2: only safe when PLL0 is not used)");
        }
        self.clksrcsel = v & 1;
        self.clocks_changed = true;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// EXTINT: write 1 to clear, except a level-sensitive input still active (Table 25).
    fn write_extint(&mut self, _ctx: (Ps, &mut Diag), v: u32) {
        for n in (0..4).filter(|n| v & (1 << n) != 0) {
            if !self.eint_level_active(n) {
                self.extint &= !(1 << n);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// EINTn is level sensitive and its input is at the active level.
    fn eint_level_active(&self, n: usize) -> bool {
        let bit = 1 << n;
        self.extmode & bit == 0 && self.eint_level[n] == (self.extpolar & bit != 0)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// SCS: OSCEN starts the main oscillator, which is ready after the start-up time.
    fn write_scs(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        let was_on = self.scs & 0x20 != 0;
        self.scs = v & 0x3F;
        let on = self.scs & 0x20 != 0;
        if on && !was_on {
            self.osc_ready_at = Some(now + self.opts.osc_start_ps);
            if self.opts.xtal_hz.is_none() {
                diag.warn(
                    now,
                    "syscon.osc.none",
                    "OSCEN set but the board has no crystal: OSCSTAT stays 0",
                );
            }
        } else if !on {
            self.osc_ready_at = None;
        }
        self.clocks_changed = true;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// PBOOST: only 0 and 3 are allowed (Table 18).
    fn write_pboost(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        let b = v & 3;
        if b != 0 && b != 3 {
            diag.warn(
                now,
                "syscon.pboost",
                format!("PBOOST {b}: not allowed (Table 18)"),
            );
        }
        self.pboost = b;
        self.clocks_changed = true;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// CLKOUTCFG: the clock output pin is not modelled.
    fn write_clkoutcfg(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        self.clkoutcfg = v & 0x3FF;
        if v & 0x100 != 0 {
            diag.unimpl(
                now,
                "syscon.clkout",
                "CLKOUT enabled: clock output pin not modelled",
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// RSTCON0: a rising bit requests the reset of its block.
    fn write_rstcon0(&mut self, _ctx: (Ps, &mut Diag), v: u32) {
        let rise = v & !self.rstcon0;
        self.rstcon0 = v;
        self.reset_request.0 |= rise;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// RSTCON1: a rising bit requests the reset of its block.
    fn write_rstcon1(&mut self, _ctx: (Ps, &mut Diag), v: u32) {
        let rise = v & !self.rstcon1;
        self.rstcon1 = v & 7;
        self.reset_request.1 |= rise & 7;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// EMCCAL: calibration completes after 32 IRC clocks (2.7 µs); the result is the typical
    /// room-temperature value 0x86 (§3.3.6.2).
    fn write_emccal(&mut self, _ctx: (Ps, &mut Diag), v: u32) {
        if v & 0x4000 != 0 {
            self.emccal = 0x8000 | 0x86;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Stored register value that a narrow write merges into (0 for write-only and status).
    fn read_raw(&self, w: u32) -> u32 {
        SYSCON_RAW
            .iter()
            .find(|r| r.0 == w)
            .map_or(0, |&(_, get)| get(self))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Store a clock selection register and note that the clock tree changed.
    fn set_clock_reg(&mut self, reg: fn(&mut Syscon) -> &mut u32, v: u32) {
        *reg(self) = v;
        self.clocks_changed = true;
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-014
    /// Set the ISP handler's clock state (UM10470 §37.7.8: CPU from the 12 MHz IRC, PLLs off).
    pub fn rom_isp_clocks(&mut self) {
        self.pll = [Pll::default(); 2];
        self.cclksel = 1;
        self.pclksel = 1;
        self.clksrcsel = 0;
        self.clocks_changed = true;
    }
}

// TRLC-LINKS: REQ-SIM-012
/// PLL input, FCCO and output inside the §3.10.4 limits.
fn pll_in_range(fin: u64, fcco: u64, fout: u64) -> bool {
    let fin_ok = (10_000_000..=25_000_000).contains(&fin);
    let fcco_ok = (156_000_000..=320_000_000).contains(&fcco);
    fin_ok && fcco_ok && (9_750_000..=160_000_000).contains(&fout)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diag::Severity;

    fn d() -> Diag {
        let mut d = Diag::new();
        d.echo = false;
        d
    }

    // TRLC-LINKS: REQ-SIM-012
    #[test]
    fn spec06_clock_setup_gives_96mhz() {
        // spec 06 §1.1 sequence, UM10562 §3.10.6
        let mut s = Syscon::new(SysconOptions::default());
        let mut dg = d();
        assert_eq!(s.cclk(0), 12_000_000);
        assert_eq!(s.pclk(0), 3_000_000);
        s.write((0, &mut dg), (0x1A0, 4), 5);
        s.write((0, &mut dg), (0x10C, 4), 0);
        s.write((0, &mut dg), (0x84, 4), 7);
        s.write((0, &mut dg), (0x80, 4), 1);
        s.write((0, &mut dg), (0x8C, 4), 0xAA);
        s.write((0, &mut dg), (0x8C, 4), 0x55);
        s.write((0, &mut dg), (0x104, 4), 1);
        s.write((0, &mut dg), (0x1A8, 4), 1);
        assert_eq!(s.read(0, 0x88, 4).unwrap() & 0x400, 0);
        let t = s.opts.pll_lock_ps;
        assert_eq!(s.read(t, 0x88, 4).unwrap(), 0x507);
        s.write((t, &mut dg), (0x104, 4), 0x101);
        assert_eq!(s.cclk(t), 96_000_000);
        assert_eq!(s.pclk(t), 96_000_000);
        s.check_clocks(t, &mut dg);
        assert!(
            dg.at_least(Severity::Warn).next().is_none(),
            "{:?}",
            dg.reports
        );
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn broken_feed_has_no_effect() {
        let mut s = Syscon::new(SysconOptions::default());
        let mut dg = d();
        s.write((0, &mut dg), (0x84, 4), 7);
        s.write((0, &mut dg), (0x80, 4), 1);
        s.write((0, &mut dg), (0x8C, 4), 0xAA);
        s.read(0, 0x104, 4); // any access in the block in between
        s.write((0, &mut dg), (0x8C, 4), 0x55);
        assert_eq!(s.read(1 << 40, 0x88, 4).unwrap(), 0);
    }

    // TRLC-LINKS: REQ-SIM-012
    #[test]
    fn flashtim_check() {
        let mut s = Syscon::new(SysconOptions::default());
        let mut dg = d();
        s.write((0, &mut dg), (0x1B0, 4), 0); // boost off
        s.write((0, &mut dg), (0x84, 4), 7);
        s.write((0, &mut dg), (0x80, 4), 1);
        s.write((0, &mut dg), (0x8C, 4), 0xAA);
        s.write((0, &mut dg), (0x8C, 4), 0x55);
        let t = s.opts.pll_lock_ps;
        s.write((t, &mut dg), (0x104, 4), 0x101);
        s.check_clocks(t, &mut dg);
        assert!(dg.has("syscon.flashtim"));
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn rsid_accumulates() {
        let mut s = Syscon::new(SysconOptions::default());
        assert_eq!(s.rsid(), 1);
        s.reset(ResetCause::External);
        assert_eq!(s.rsid(), 3);
        let mut dg = d();
        s.write((0, &mut dg), (0x180, 4), 3);
        assert_eq!(s.rsid(), 0);
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn eint_level_flag_cannot_clear_while_active() {
        let mut s = Syscon::new(SysconOptions::default());
        let mut dg = d();
        s.eint_input(0, false, true); // low-active level (EXTPOLAR 0, EXTMODE 0)
        assert!(s.eint_irq(0));
        s.write((0, &mut dg), (0x140, 4), 1);
        assert!(s.eint_irq(0));
        s.eint_input(0, true, true);
        s.write((0, &mut dg), (0x140, 4), 1);
        assert!(!s.eint_irq(0));
    }
}
