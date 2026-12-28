// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Clock Generation Unit (UM10503 ch. 12) and Clock Control Units CCU1/CCU2 (ch. 13).
//!
//! The CGU turns the clock sources (IRC 12 MHz, crystal, 32 kHz, GP_CLKIN, ENET clocks) into
//! PLL0USB, PLL0AUDIO, PLL1, integer dividers IDIVA..E and the base clocks; the CCUs gate base
//! clocks into branch clocks. [`ClockTree`] holds all three blocks and answers "what frequency
//! does this branch run at", which the chip glue pushes into the peripherals after every change
//! (see [`ClockTree::generation`]).
//!
//! Frequencies are modelled exactly from the register values (UM10503 §12.7.4.3, §12.7.6.8);
//! PLL lock and the start of the crystal are configurable delays ([`ChipTiming`]). Lock loss, autoblocking glitches and the
//! analogue limits (CCO range) are checked and reported, not simulated.

use crate::bus::{lane_merge, lane_read, Access, Peripheral};
use crate::diag::Diag;
use crate::timing::{ChipTiming, FreqMon};
use sim_core::{Ps, PS_PER_S};
use std::collections::HashMap;
use std::sync::OnceLock;

/// CLK_SEL values (UM10503 Table 138 ff.).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum ClkSrc {
    Osc32k,
    Irc,
    EnetRx,
    EnetTx,
    GpClkin,
    Xtal,
    Pll0Usb,
    Pll0Audio,
    Pll1,
    IdivA,
    IdivB,
    IdivC,
    IdivD,
    IdivE,
}

impl ClkSrc {
    // TRLC-LINKS: REQ-SIM-012
    pub fn from_sel(sel: u32) -> Option<ClkSrc> {
        CLK_SEL.iter().find(|e| e.0 == sel).map(|e| e.1)
    }
}

/// CLK_SEL codes of the clock sources (UM10503 Table 138 ff.).
const CLK_SEL: [(u32, ClkSrc); 14] = [
    (0x00, ClkSrc::Osc32k),
    (0x01, ClkSrc::Irc),
    (0x02, ClkSrc::EnetRx),
    (0x03, ClkSrc::EnetTx),
    (0x04, ClkSrc::GpClkin),
    (0x06, ClkSrc::Xtal),
    (0x07, ClkSrc::Pll0Usb),
    (0x08, ClkSrc::Pll0Audio),
    (0x09, ClkSrc::Pll1),
    (0x0C, ClkSrc::IdivA),
    (0x0D, ClkSrc::IdivB),
    (0x0E, ClkSrc::IdivC),
    (0x0F, ClkSrc::IdivD),
    (0x10, ClkSrc::IdivE),
];

/// Integer dividers: control register and DIV field width (UM10503 Tables 136, 137).
const IDIV: [(ClkSrc, u32, u32); 5] = [
    (ClkSrc::IdivA, 0x048, 2),
    (ClkSrc::IdivB, 0x04C, 4),
    (ClkSrc::IdivC, 0x050, 4),
    (ClkSrc::IdivD, 0x054, 4),
    (ClkSrc::IdivE, 0x058, 8),
];

/// Base clocks, numbered as CGU output stages (UM10503 Table 121: stage n at 0x05C + 4n).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
#[repr(u8)]
pub enum Base {
    Safe = 0,
    Usb0 = 1,
    Periph = 2,
    Usb1 = 3,
    M4 = 4,
    Spifi = 5,
    Spi = 6,
    PhyRx = 7,
    PhyTx = 8,
    Apb1 = 9,
    Apb3 = 10,
    Lcd = 11,
    Adchs = 12,
    Sdio = 13,
    Ssp0 = 14,
    Ssp1 = 15,
    Uart0 = 16,
    Uart1 = 17,
    Uart2 = 18,
    Uart3 = 19,
    Out = 20,
    Audio = 25,
    CguOut0 = 26,
    CguOut1 = 27,
}

impl Base {
    pub const ALL: [Base; 24] = [
        Base::Safe,
        Base::Usb0,
        Base::Periph,
        Base::Usb1,
        Base::M4,
        Base::Spifi,
        Base::Spi,
        Base::PhyRx,
        Base::PhyTx,
        Base::Apb1,
        Base::Apb3,
        Base::Lcd,
        Base::Adchs,
        Base::Sdio,
        Base::Ssp0,
        Base::Ssp1,
        Base::Uart0,
        Base::Uart1,
        Base::Uart2,
        Base::Uart3,
        Base::Out,
        Base::Audio,
        Base::CguOut0,
        Base::CguOut1,
    ];
    // TRLC-LINKS: REQ-SIM-012
    pub fn offset(self) -> u32 {
        0x05C + 4 * self as u32
    }
}

/// External clock inputs of the chip (board facts).
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ExtClocks {
    pub xtal_hz: u64,
    pub osc32k_hz: u64,
    pub gp_clkin_hz: u64,
    pub enet_rx_hz: u64,
    pub enet_tx_hz: u64,
}

impl Default for ExtClocks {
    // TRLC-LINKS: REQ-SIM-012
    fn default() -> Self {
        ExtClocks {
            xtal_hz: 12_000_000,
            osc32k_hz: 32_768,
            gp_clkin_hz: 0,
            enet_rx_hz: 0,
            enet_tx_hz: 0,
        }
    }
}

/// IRC frequency (LPC4350 data sheet: 12 MHz internal RC oscillator).
pub const IRC_HZ: u64 = 12_000_000;

// --- PLL0 coefficient encodings (UM10503 §12.6.3.3, §12.6.3.4: code given in the manual) ---

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
fn mdec_new(msel: u32) -> u32 {
    match msel {
        0 => 0xFFFF_FFFF,
        1 => 0x18003,
        2 => 0x10003,
        _ => {
            let mut x: u32 = 0x4000;
            for _ in msel..=(1 << 15) {
                x = (((x ^ (x >> 1)) & 1) << 14) | ((x >> 1) & 0xFFFF);
            }
            x
        }
    }
}
// TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
fn ndec_new(nsel: u32) -> u32 {
    match nsel {
        0 => 0xFFFF_FFFF,
        1 => 0x302,
        2 => 0x202,
        _ => {
            let mut x: u32 = 0x80;
            for _ in nsel..=(1 << 8) {
                x = (((x ^ (x >> 2) ^ (x >> 3) ^ (x >> 4)) & 1) << 7) | ((x >> 1) & 0xFF);
            }
            x
        }
    }
}
// TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
fn pdec_new(psel: u32) -> u32 {
    match psel {
        0 => 0xFFFF_FFFF,
        1 => 0x62,
        2 => 0x42,
        _ => {
            let mut x: u32 = 0x10;
            for _ in psel..=(1 << 5) {
                x = (((x ^ (x >> 2)) & 1) << 4) | ((x >> 1) & 0x3F);
            }
            x
        }
    }
}

struct DecTables {
    m: HashMap<u32, u32>,
    n: HashMap<u32, u32>,
    p: HashMap<u32, u32>,
}

// TRLC-LINKS: REQ-SIM-012
fn dec_tables() -> &'static DecTables {
    static T: OnceLock<DecTables> = OnceLock::new();
    T.get_or_init(|| {
        // TRLC-LINKS: REQ-SIM-012
        // The encoders step an LFSR (max - sel + 1) times from a seed, so one walk down from
        // sel = max to 3 visits every code; 1 and 2 are special-cased by the manual.
        fn walk(
            (max, seed): (u32, u32),
            step: fn(u32) -> u32,
            (one, two): (u32, u32),
        ) -> HashMap<u32, u32> {
            let mut t = HashMap::new();
            t.insert(one, 1);
            t.insert(two, 2);
            let mut x = seed;
            for sel in (3..=max).rev() {
                x = step(x);
                t.entry(x).or_insert(sel);
            }
            t
        }
        let m = walk(
            (1 << 15, 0x4000),
            |x| (((x ^ (x >> 1)) & 1) << 14) | ((x >> 1) & 0xFFFF),
            (0x18003, 0x10003),
        );
        let n = walk(
            (1 << 8, 0x80),
            |x| (((x ^ (x >> 2) ^ (x >> 3) ^ (x >> 4)) & 1) << 7) | ((x >> 1) & 0xFF),
            (0x302, 0x202),
        );
        let p = walk(
            (1 << 5, 0x10),
            |x| (((x ^ (x >> 2)) & 1) << 4) | ((x >> 1) & 0x3F),
            (0x62, 0x42),
        );
        DecTables { m, n, p }
    })
}

// TRLC-LINKS: REQ-SIM-012
/// Decode MDEC (17 bits) to M, or None for a code the encoder never produces.
pub fn decode_m(mdec: u32) -> Option<u32> {
    dec_tables().m.get(&(mdec & 0x1FFFF)).copied()
}
// TRLC-LINKS: REQ-SIM-012
pub fn decode_n(ndec: u32) -> Option<u32> {
    dec_tables().n.get(&(ndec & 0x3FF)).copied()
}
// TRLC-LINKS: REQ-SIM-012
pub fn decode_p(pdec: u32) -> Option<u32> {
    dec_tables().p.get(&(pdec & 0x7F)).copied()
}
// TRLC-LINKS: REQ-SIM-012
/// Encoders, exported for tests and for firmware-side helpers (boot ROM HLE).
pub fn encode_m(m: u32) -> u32 {
    mdec_new(m)
}
// TRLC-LINKS: REQ-SIM-012
pub fn encode_n(n: u32) -> u32 {
    ndec_new(n)
}
// TRLC-LINKS: REQ-SIM-012
pub fn encode_p(p: u32) -> u32 {
    pdec_new(p)
}

// Register offsets (UM10503 Table 121).
const FREQ_MON: u32 = 0x014;
const XTAL_OSC_CTRL: u32 = 0x018;
const PLL0USB_STAT: u32 = 0x01C;
const PLL0USB_CTRL: u32 = 0x020;
const PLL0AUDIO_STAT: u32 = 0x02C;
const PLL0AUDIO_CTRL: u32 = 0x030;
const PLL0AUDIO_FRAC: u32 = 0x03C;
const PLL1_STAT: u32 = 0x040;
const PLL1_CTRL: u32 = 0x044;
/// PLL0USB, PLL0AUDIO and PLL1 control registers, in lock_at order.
const PLL_CTRLS: [u32; 3] = [PLL0USB_CTRL, PLL0AUDIO_CTRL, PLL1_CTRL];
const IDIVA_CTRL: u32 = 0x048;
const IDIVE_CTRL: u32 = 0x058;
const BASE_SAFE: u32 = 0x05C;
const CGU_END: u32 = 0x0CC;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Pll {
    Pll0Usb,
    Pll0Audio,
    Pll1,
}

/// The Clock Generation Unit.
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Cgu {
    regs: Vec<u32>,
    pub ext: ExtClocks,
    /// Time at which each PLL (USB, AUDIO, 1) reaches lock after its last power-up.
    lock_at: [Option<Ps>; 3],
    timing: ChipTiming,
    /// When the crystal, switched on, has settled.
    xtal_at: Option<Ps>,
    xtal_runs: bool,
    /// Whether the input of each PLL has a clock.
    fed: [bool; 3],
    /// The frequency measurement in progress: its end (None: never) and FREQ_MON then.
    measuring: Option<(Option<Ps>, u32)>,
    /// Counts what changed without a register write ([`ClockTree::generation`]).
    settled: u64,
    diag: Diag,
}

impl Cgu {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub fn new(ext: ExtClocks, diag: Diag) -> Self {
        let mut c = Cgu {
            regs: vec![0; (CGU_END / 4 + 1) as usize],
            ext,
            lock_at: [None; 3],
            timing: ChipTiming::default(),
            xtal_at: None,
            xtal_runs: false,
            fed: [false; 3],
            measuring: None,
            settled: 0,
            diag,
        };
        c.reset();
        c
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Register values after a chip reset (UM10503 Table 121, column "reset value").
    pub fn reset(&mut self) {
        for r in self.regs.iter_mut() {
            *r = 0;
        }
        let set = |s: &mut Self, off: u32, v: u32| s.regs[(off / 4) as usize] = v;
        set(self, XTAL_OSC_CTRL, 0x0000_0005);
        set(self, PLL0USB_CTRL, 0x0100_0003);
        set(self, 0x024, 0x05F8_5B6A);
        set(self, 0x028, 0x000B_1002);
        set(self, PLL0AUDIO_CTRL, 0x0100_4003);
        set(self, 0x034, 0x05F8_5B6A);
        set(self, 0x038, 0x000B_1002);
        set(self, PLL0AUDIO_FRAC, 0x0020_0000);
        set(self, PLL1_CTRL, 0x0100_0003);
        for off in (IDIVA_CTRL..=IDIVE_CTRL).step_by(4) {
            set(self, off, 0x0100_0000);
        }
        for b in Base::ALL {
            set(self, b.offset(), 0x0100_0000);
        }
        set(self, Base::Usb0.offset(), 0x0700_0000);
        set(self, Base::Periph.offset(), 0x0700_0000);
        self.lock_at = [None; 3];
        (self.xtal_at, self.xtal_runs, self.measuring) = (None, false, None);
        self.fed = self.inputs();
    }

    // TRLC-LINKS: REQ-SIM-012
    pub fn set_timing(&mut self, t: ChipTiming) {
        self.timing = t;
    }

    // TRLC-LINKS: REQ-SIM-012
    fn inputs(&self) -> [bool; 3] {
        PLL_CTRLS.map(|c| self.source_of_ctrl(c).is_some())
    }

    // TRLC-LINKS: REQ-SIM-012
    /// A powered PLL whose input has just got its clock starts to lock only now.
    fn follow_inputs(&mut self, now: Ps) {
        let fed = self.inputs();
        for (i, &ctrl) in PLL_CTRLS.iter().enumerate() {
            if fed[i] && !self.fed[i] && self.reg(ctrl) & 1 == 0 {
                self.lock_at[i] = Some(now + self.timing.pll_lock);
            }
        }
        self.fed = fed;
    }

    // TRLC-LINKS: REQ-SIM-012
    /// What time alone brings: the crystal has settled, a measurement is done.
    pub fn settle(&mut self, now: Ps) {
        if let Some(t) = self.xtal_at.filter(|&t| t <= now) {
            self.xtal_at = None;
            self.xtal_runs = true;
            self.settled += 1;
            self.follow_inputs(t);
        }
        if let Some((_, v)) = self.measuring.filter(|m| m.0.is_some_and(|t| t <= now)) {
            self.measuring = None;
            self.regs[(FREQ_MON / 4) as usize] = v;
        }
    }

    // TRLC-LINKS: REQ-SIM-012
    /// XTAL_OSC_CTRL.ENABLE (0 = on, UM10503 Table 123) was changed.
    fn switch_crystal(&mut self, now: Ps) {
        self.xtal_runs = false;
        let on = self.reg(XTAL_OSC_CTRL) & 1 == 0;
        self.xtal_at = self.timing.crystal.filter(|_| on).map(|t| now + t);
    }

    // TRLC-LINKS: REQ-SIM-012
    pub fn reg(&self, off: u32) -> u32 {
        self.regs.get((off / 4) as usize).copied().unwrap_or(0)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Set a register as the boot ROM would leave it (HLE), bypassing write side effects except
    /// that a powered PLL counts as locked immediately.
    pub fn preset(&mut self, off: u32, v: u32) {
        self.regs[(off / 4) as usize] = v;
        if off == XTAL_OSC_CTRL {
            (self.xtal_at, self.xtal_runs) = (None, v & 1 == 0);
        }
        if let Some(i) = PLL_CTRLS.iter().position(|&c| c == off) {
            self.lock_at[i] = if v & 1 == 0 { Some(0) } else { None };
        }
        self.fed = self.inputs();
    }

    // TRLC-LINKS: REQ-SIM-012
    fn pll_index(p: Pll) -> usize {
        match p {
            Pll::Pll0Usb => 0,
            Pll::Pll0Audio => 1,
            Pll::Pll1 => 2,
        }
    }
    // TRLC-LINKS: REQ-SIM-012
    fn pll_ctrl(p: Pll) -> u32 {
        match p {
            Pll::Pll0Usb => PLL0USB_CTRL,
            Pll::Pll0Audio => PLL0AUDIO_CTRL,
            Pll::Pll1 => PLL1_CTRL,
        }
    }

    // TRLC-LINKS: REQ-SIM-012
    /// The next change after `now` without a register write: a PLL locks, the crystal has
    /// settled, a measurement is done.
    pub fn next_lock(&self, now: Ps) -> Option<Ps> {
        self.lock_at
            .iter()
            .flatten()
            .copied()
            .chain(self.xtal_at)
            .chain(self.measuring.and_then(|m| m.0))
            .filter(|&t| t > now)
            .min()
    }

    // TRLC-LINKS: REQ-SIM-012
    /// LOCK status bit at time `now`.
    pub fn pll_locked(&self, p: Pll, now: Ps) -> bool {
        let pd = self.reg(Self::pll_ctrl(p)) & 1 != 0;
        !pd && self.lock_at[Self::pll_index(p)].is_some_and(|t| now >= t)
            && self.source_of_ctrl(Self::pll_ctrl(p)).is_some()
    }

    // TRLC-LINKS: REQ-SIM-012
    fn source_of_ctrl(&self, off: u32) -> Option<u64> {
        let sel = (self.reg(off) >> 24) & 0x1F;
        ClkSrc::from_sel(sel).and_then(|s| self.source_hz_depth(s, 0))
    }

    // TRLC-LINKS: REQ-SIM-012
    /// Frequency of a clock source, or None if it is stopped/powered down/not configured.
    pub fn source_hz(&self, s: ClkSrc) -> Option<u64> {
        self.source_hz_depth(s, 0)
    }

    // TRLC-LINKS: REQ-SIM-012
    fn source_hz_depth(&self, s: ClkSrc, depth: u32) -> Option<u64> {
        // A source chain longer than PLL -> IDIV -> PLL -> IDIV cannot be built without a loop.
        if depth > 6 {
            return None;
        }
        match s {
            ClkSrc::Pll1 => self.pll1_hz(depth),
            ClkSrc::Pll0Usb => self.pll0_hz(PLL0USB_CTRL, false, depth),
            ClkSrc::Pll0Audio => self.pll0_hz(PLL0AUDIO_CTRL, true, depth),
            ClkSrc::IdivA | ClkSrc::IdivB | ClkSrc::IdivC | ClkSrc::IdivD | ClkSrc::IdivE => {
                self.idiv_hz(s, depth)
            }
            _ => self.input_hz(s),
        }
    }

    // TRLC-LINKS: REQ-SIM-012
    /// The IRC and the external inputs (0 Hz = not present).
    fn input_hz(&self, s: ClkSrc) -> Option<u64> {
        let f = match s {
            ClkSrc::Irc => IRC_HZ,
            ClkSrc::Osc32k => self.ext.osc32k_hz,
            ClkSrc::EnetRx => self.ext.enet_rx_hz,
            ClkSrc::EnetTx => self.ext.enet_tx_hz,
            ClkSrc::GpClkin => self.ext.gp_clkin_hz,
            ClkSrc::Xtal => self.xtal_hz(),
            _ => 0,
        };
        (f != 0).then_some(f)
    }

    // TRLC-LINKS: REQ-SIM-012
    /// The crystal, once it is on and has settled.
    fn xtal_hz(&self) -> u64 {
        if self.xtal_runs {
            self.ext.xtal_hz
        } else {
            0
        }
    }

    // TRLC-LINKS: REQ-SIM-012
    /// An integer divider IDIVA..E: its source / (IDIV + 1), None when powered down.
    fn idiv_hz(&self, s: ClkSrc, depth: u32) -> Option<u64> {
        let &(_, off, bits) = IDIV.iter().find(|e| e.0 == s)?;
        let v = self.reg(off);
        if v & 1 != 0 {
            return None;
        }
        let div = ((v >> 2) & ((1 << bits) - 1)) as u64 + 1;
        let src = ClkSrc::from_sel((v >> 24) & 0x1F)?;
        self.source_hz_depth(src, depth + 1).map(|f| f / div)
    }

    // TRLC-LINKS: REQ-SIM-012
    /// PLL1 output (UM10503 §12.7.6.8 equations 1-5, Table 134).
    fn pll1_hz(&self, depth: u32) -> Option<u64> {
        let v = self.reg(PLL1_CTRL);
        if v & 1 != 0 {
            return None;
        }
        let fin = ClkSrc::from_sel((v >> 24) & 0x1F)
            .and_then(|s| self.source_hz_depth(s, depth + 1))? as u128;
        let bypass = v & 2 != 0;
        let fbsel = v & (1 << 6) != 0;
        let direct = v & (1 << 7) != 0;
        let p2 = 2u128 << ((v >> 8) & 3); // 2 x P with P = 1, 2, 4, 8
        let n = ((v >> 12) & 3) as u128 + 1;
        let m = ((v >> 16) & 0xFF) as u128 + 1;
        let f = if bypass {
            // Input clock sent to the post-divider (or straight out in direct mode).
            if direct {
                fin
            } else {
                fin / p2
            }
        } else if direct || fbsel {
            m * fin / n
        } else {
            m * fin / (n * p2)
        };
        Some(f as u64)
    }

    // TRLC-LINKS: REQ-SIM-012
    /// PLL0USB / PLL0AUDIO output (UM10503 §12.7.4.3 modes 1a-1d; fractional divider §12.6.4.5).
    fn pll0_hz(&self, ctrl_off: u32, audio: bool, depth: u32) -> Option<u64> {
        let v = self.reg(ctrl_off);
        // Powered down, or CLKEN (bit 4) gating the output (UM10503 Table 125).
        if v & 1 != 0 || v & (1 << 4) == 0 {
            return None;
        }
        let fin = ClkSrc::from_sel((v >> 24) & 0x1F)
            .and_then(|s| self.source_hz_depth(s, depth + 1))? as f64;
        let directo = v & (1 << 3) != 0;
        let npdiv = self.reg(ctrl_off + 8);
        let p = if directo { 1 } else { decode_p(npdiv & 0x7F)? };
        let post = |f: f64| if directo { f } else { f / (2 * p) as f64 };
        if v & 2 != 0 {
            return Some(post(fin).round() as u64);
        }
        let fcco = self.pll0_fcco((ctrl_off, audio), fin)?;
        Some(post(fcco).round() as u64)
    }

    // TRLC-LINKS: REQ-SIM-012
    /// PLL0 CCO frequency 2 x M x Fin / N.
    fn pll0_fcco(&self, (ctrl_off, audio): (u32, bool), fin: f64) -> Option<f64> {
        let v = self.reg(ctrl_off);
        let npdiv = self.reg(ctrl_off + 8);
        let n = if v & (1 << 2) != 0 {
            1
        } else {
            decode_n((npdiv >> 12) & 0x3FF)?
        };
        // SEL_EXT = 0 with the modulator powered: M comes from the fractional divider.
        let m = if audio && v & (1 << 13) == 0 && v & (1 << 14) == 0 {
            let fr = self.reg(PLL0AUDIO_FRAC) & 0x3F_FFFF;
            (fr >> 15) as f64 + (fr & 0x7FFF) as f64 / 32768.0
        } else {
            decode_m(self.reg(ctrl_off + 4) & 0x1FFFF)? as f64
        };
        Some(2.0 * m * fin / n as f64)
    }

    // TRLC-LINKS: REQ-SIM-012
    /// Frequency of a base clock, None if powered down or its source is stopped.
    pub fn base_hz(&self, b: Base) -> Option<u64> {
        let v = self.reg(b.offset());
        if b != Base::Safe && v & 1 != 0 {
            return None;
        }
        let src = if b == Base::Safe {
            ClkSrc::Irc
        } else {
            ClkSrc::from_sel((v >> 24) & 0x1F)?
        };
        self.source_hz(src)
    }

    // TRLC-LINKS: REQ-SIM-012
    /// A write to FREQ_MON (UM10503 §12.6.1, Table 122): RCNT 8:0 counts the IRC down, FCNT 22:9
    /// the selected clock up, MEAS 23 starts both and reads 1 until one of them is at its end.
    fn freq_mon(&mut self, now: Ps, v: u32) -> u32 {
        self.measuring = None;
        if v & (1 << 23) == 0 {
            return v;
        }
        let rcnt = (v & 0x1FF) as u64;
        let f = ClkSrc::from_sel((v >> 24) & 0x1F)
            .and_then(|s| self.source_hz(s))
            .unwrap_or(0);
        let FreqMon::Percent(p) = self.timing.freq_mon else {
            self.measuring = Some((None, v));
            return v;
        };
        let f = f * u64::from(p) / 100;
        let full = rcnt * f / IRC_HZ;
        // cycles of the IRC until the first counter is at its end
        let (fcnt, cycles) = if full > 0x3FFF {
            (0x3FFF, 0x3FFF * IRC_HZ / f)
        } else {
            (full, rcnt)
        };
        self.diag.info(
            now,
            "CGU",
            format!("FREQ_MON: sel {:#x} -> FCNT {fcnt}", (v >> 24) & 0x1F),
        );
        let counts = u32::try_from(fcnt << 9 | (rcnt - cycles)).unwrap_or(0);
        let done = (v & 0x1F00_0000) | counts;
        let end = now + (cycles * PS_PER_S).div_ceil(IRC_HZ);
        self.measuring = Some((Some(end), done));
        v & !0x7F_FE00
    }

    // TRLC-LINKS: REQ-SIM-012
    fn check_pll1(&self, now: Ps) {
        let v = self.reg(PLL1_CTRL);
        if v & 3 != 0 {
            return;
        }
        // PLL1 CCO range 156-320 MHz (LPC4350 data sheet, PLL1 characteristics).
        if let Some(fin) = self.source_of_ctrl(PLL1_CTRL) {
            let p2 = 2u64 << ((v >> 8) & 3);
            let n = ((v >> 12) & 3) as u64 + 1;
            let m = ((v >> 16) & 0xFF) as u64 + 1;
            let direct = v & (1 << 7) != 0;
            let fbsel = v & (1 << 6) != 0;
            let fcco = if direct {
                m * fin / n
            } else if fbsel {
                p2 * m * fin / n
            } else {
                m * fin / n
            };
            if !(156_000_000..=320_000_000).contains(&fcco) {
                self.diag.misuse(
                    now,
                    "CGU",
                    format!("PLL1 CCO {fcco} Hz outside 156-320 MHz"),
                );
            }
        }
    }
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
/// CGU registers software may write (status registers and BASE_SAFE are read-only).
fn cgu_writable(o: u32) -> bool {
    (FREQ_MON..=CGU_END).contains(&o)
        && !matches!(o, PLL0USB_STAT | PLL0AUDIO_STAT | PLL1_STAT | BASE_SAFE)
}

// TRLC-LINKS: REQ-SIM-012
/// A write to `o` changed PLL i's dividers (the PLL has to re-acquire lock).
fn divider_change(i: usize, (o, old, v): (u32, u32, u32)) -> bool {
    let ctrl = PLL_CTRLS[i];
    match i {
        0 => [ctrl + 4, ctrl + 8].contains(&o),
        1 => [ctrl + 4, ctrl + 8, PLL0AUDIO_FRAC].contains(&o),
        _ => o == ctrl && (old ^ v) & 0x00FF_F3C0 != 0,
    }
}

impl Cgu {
    // TRLC-LINKS: REQ-SIM-012
    /// PLL i after a write of `v` (was `old`) to offset `o`: power-down drops the lock; power-up,
    /// a source change or a divider change restarts it.
    fn update_lock(&mut self, i: usize, (o, old, v): (u32, u32, u32), now: Ps) {
        let ctrl = PLL_CTRLS[i];
        if o == ctrl {
            self.ctrl_lock(i, (old, v), now);
        }
        if divider_change(i, (o, old, v)) && self.reg(ctrl) & 1 == 0 && old != v {
            self.lock_at[i] = Some(now + self.timing.pll_lock);
        }
    }

    // TRLC-LINKS: REQ-SIM-012
    fn ctrl_lock(&mut self, i: usize, (old, v): (u32, u32), now: Ps) {
        if v & 1 != 0 {
            self.lock_at[i] = None;
            return;
        }
        let src_change = (old ^ v) & 0x1F00_0000 != 0;
        if old & 1 != 0 || self.lock_at[i].is_none() || src_change {
            self.lock_at[i] = Some(now + self.timing.pll_lock);
        }
    }
}

// TRLC-LINKS: REQ-SIM-012, REQ-SIM-008
impl Peripheral for Cgu {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        self.settle(a.now);
        let o = off & !3;
        let v = match o {
            PLL0USB_STAT => self.pll_locked(Pll::Pll0Usb, a.now) as u32,
            PLL0AUDIO_STAT => self.pll_locked(Pll::Pll0Audio, a.now) as u32,
            PLL1_STAT => self.pll_locked(Pll::Pll1, a.now) as u32,
            _ if o <= CGU_END => self.reg(o),
            _ => {
                self.diag
                    .misuse(a.now, "CGU", format!("read of reserved offset {off:#x}"));
                0
            }
        };
        lane_read(v, off, size)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn write(&mut self, a: &Access, (off, size): (u32, u8), value: u32) {
        let o = off & !3;
        if !cgu_writable(o) {
            self.diag.misuse(
                a.now,
                "CGU",
                format!("write to read-only/reserved offset {off:#x}"),
            );
            return;
        }
        self.settle(a.now);
        let old = self.reg(o);
        let mut v = lane_merge(old, (off, size), value);
        if o == FREQ_MON {
            v = self.freq_mon(a.now, v);
        }
        if o == XTAL_OSC_CTRL && (old ^ v) & 3 == 3 {
            // "Do not change the BYPASS and ENABLE bits in one write-action" (Table 123).
            self.diag.misuse(
                a.now,
                "CGU",
                "XTAL_OSC_CTRL: ENABLE and BYPASS changed in one write",
            );
        }
        self.regs[(o / 4) as usize] = v;
        if o == XTAL_OSC_CTRL && (old ^ v) & 1 != 0 {
            self.switch_crystal(a.now);
        }
        for i in 0..3 {
            self.update_lock(i, (o, old, v), a.now);
        }
        self.follow_inputs(a.now);
        if o == PLL1_CTRL {
            self.check_pll1(a.now);
        }
    }
}

// ------------------------------------------------------------------------------------------
// CCU1 / CCU2

/// A branch clock: which CCU, the CFG register offset, and the base clock feeding it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Branch {
    pub ccu: u8,
    pub off: u16,
    pub base: Base,
    pub name: &'static str,
}

macro_rules! branches {
    ($($id:ident = $ccu:literal, $off:literal, $base:ident;)*) => {
        /// Branch clocks (UM10503 Tables 154, 155).
        pub mod branch {
            use super::{Base, Branch};
            $(pub const $id: Branch = Branch { ccu: $ccu, off: $off, base: Base::$base, name: stringify!($id) };)*
            pub const ALL: &[Branch] = &[$($id),*];
        }
    };
}

branches! {
    APB3_BUS = 1, 0x100, Apb3;
    APB3_I2C1 = 1, 0x108, Apb3;
    APB3_DAC = 1, 0x110, Apb3;
    APB3_ADC0 = 1, 0x118, Apb3;
    APB3_ADC1 = 1, 0x120, Apb3;
    APB3_CAN0 = 1, 0x128, Apb3;
    APB1_BUS = 1, 0x200, Apb1;
    APB1_MOTOCON = 1, 0x208, Apb1;
    APB1_I2C0 = 1, 0x210, Apb1;
    APB1_I2S = 1, 0x218, Apb1;
    APB1_CAN1 = 1, 0x220, Apb1;
    SPIFI = 1, 0x300, Spifi;
    M4_BUS = 1, 0x400, M4;
    M4_SPIFI = 1, 0x408, M4;
    M4_GPIO = 1, 0x410, M4;
    M4_LCD = 1, 0x418, M4;
    M4_ETHERNET = 1, 0x420, M4;
    M4_USB0 = 1, 0x428, M4;
    M4_EMC = 1, 0x430, M4;
    M4_SDIO = 1, 0x438, M4;
    M4_DMA = 1, 0x440, M4;
    M4_M4CORE = 1, 0x448, M4;
    M4_SCT = 1, 0x468, M4;
    M4_USB1 = 1, 0x470, M4;
    M4_EMCDIV = 1, 0x478, M4;
    M4_FLASHA = 1, 0x480, M4;
    M4_FLASHB = 1, 0x488, M4;
    M4_M0APP = 1, 0x490, M4;
    M4_ADCHS = 1, 0x498, M4;
    M4_EEPROM = 1, 0x4A0, M4;
    M4_WWDT = 1, 0x500, M4;
    M4_USART0 = 1, 0x508, M4;
    M4_UART1 = 1, 0x510, M4;
    M4_SSP0 = 1, 0x518, M4;
    M4_TIMER0 = 1, 0x520, M4;
    M4_TIMER1 = 1, 0x528, M4;
    M4_SCU = 1, 0x530, M4;
    M4_CREG = 1, 0x538, M4;
    M4_RITIMER = 1, 0x600, M4;
    M4_USART2 = 1, 0x608, M4;
    M4_USART3 = 1, 0x610, M4;
    M4_TIMER2 = 1, 0x618, M4;
    M4_TIMER3 = 1, 0x620, M4;
    M4_SSP1 = 1, 0x628, M4;
    M4_QEI = 1, 0x630, M4;
    PERIPH_BUS = 1, 0x700, Periph;
    PERIPH_CORE = 1, 0x710, Periph;
    PERIPH_SGPIO = 1, 0x718, Periph;
    USB0 = 1, 0x800, Usb0;
    USB1 = 1, 0x900, Usb1;
    SPI = 1, 0xA00, Spi;
    ADCHS = 1, 0xB00, Adchs;
    AUDIO = 2, 0x100, Audio;
    APB2_USART3 = 2, 0x200, Uart3;
    APB2_USART2 = 2, 0x300, Uart2;
    APB0_UART1 = 2, 0x400, Uart1;
    APB0_USART0 = 2, 0x500, Uart0;
    APB2_SSP1 = 2, 0x600, Ssp1;
    APB0_SSP0 = 2, 0x700, Ssp0;
    SDIO = 2, 0x800, Sdio;
}

/// One Clock Control Unit.
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Ccu {
    pub which: u8,
    pm: u32,
    /// CFG value per branch, indexed by CFG offset / 8 (None = no branch at that offset).
    cfg: Vec<Option<u32>>,
    /// A branch that never runs, for tests, and how often its status was read.
    dead: Option<u16>,
    dead_reads: u32,
    diag: Diag,
}

impl Ccu {
    // TRLC-LINKS: REQ-SIM-012
    #[inline]
    fn get(&self, off: u16) -> Option<u32> {
        if off & 7 != 0 {
            return None;
        }
        self.cfg.get(off as usize / 8).copied().flatten()
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub fn new(which: u8, diag: Diag) -> Self {
        let mut c = Ccu {
            which,
            pm: 0,
            cfg: vec![None; 0x170],
            dead: None,
            dead_reads: 0,
            diag,
        };
        c.reset();
        c
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub fn reset(&mut self) {
        self.pm = 0;
        self.cfg.iter_mut().for_each(|c| *c = None);
        // "all branch clocks are in Run mode after reset" (UM10503 §13.5.3).
        for b in branch::ALL.iter().filter(|b| b.ccu == self.which) {
            self.cfg[b.off as usize / 8] = Some(1);
        }
    }
    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-118
    /// Fault for tests: `branch` of this unit never runs, whatever CFG says; None: all do.
    pub fn set_dead(&mut self, branch: Option<u16>) {
        self.dead = branch;
    }
    // TRLC-LINKS: REQ-SIM-118
    /// How often the status of a dead branch was read.
    pub fn dead_reads(&self) -> u32 {
        self.dead_reads
    }
    // TRLC-LINKS: REQ-SIM-012
    /// Effective run state of a branch (the STAT register's RUN bit).
    pub fn running(&self, off: u16) -> bool {
        let Some(c) = self.get(off) else {
            return false;
        };
        if self.dead == Some(off) {
            return false;
        }
        // PD in the PM register switches off clocks that have WAKEUP set (Table 156).
        c & 1 != 0 && !(self.pm & 1 != 0 && c & 4 != 0)
    }
    // TRLC-LINKS: REQ-SIM-012
    pub fn cfg(&self, off: u16) -> u32 {
        self.get(off).unwrap_or(0)
    }
    // TRLC-LINKS: REQ-SIM-012
    /// Wake-up event: the hardware clears PD (§13.5.3 "switched on when a wake-up event is
    /// detected").
    pub fn wakeup(&mut self) {
        self.pm &= !1;
    }
    // TRLC-LINKS: REQ-SIM-012
    fn base_stat(&self) -> u32 {
        let bits: &[(Base, u32)] = if self.which == 1 {
            &[
                (Base::Apb3, 0),
                (Base::Apb1, 1),
                (Base::Spifi, 2),
                (Base::M4, 3),
                (Base::Periph, 6),
                (Base::Usb0, 7),
                (Base::Usb1, 8),
                (Base::Spi, 9),
            ]
        } else {
            &[
                (Base::Uart3, 1),
                (Base::Uart2, 2),
                (Base::Uart1, 3),
                (Base::Uart0, 4),
                (Base::Ssp1, 5),
                (Base::Ssp0, 6),
            ]
        };
        let mut v = 0;
        for &(base, bit) in bits {
            if branch::ALL
                .iter()
                .any(|b| b.ccu == self.which && b.base == base && self.running(b.off))
            {
                v |= 1 << bit;
            }
        }
        v
    }
}

impl Ccu {
    // TRLC-LINKS: REQ-SIM-012
    fn name(&self) -> &'static str {
        if self.which == 1 {
            "CCU1"
        } else {
            "CCU2"
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// CLK_xxx_CFG / CLK_xxx_STAT; STAT: RUN reflects the effective state, AUTO/WAKEUP mirror
    /// CFG (Table 162).
    fn branch_reg(&self, o: u32) -> Option<u32> {
        let cfg_off = (o & !7) as u16;
        let cfg = self.get(cfg_off)?;
        Some(if o & 4 == 0 {
            cfg
        } else {
            (cfg & 6) | self.running(cfg_off) as u32
        })
    }
}

// TRLC-LINKS: REQ-SIM-012, REQ-SIM-008
impl Peripheral for Ccu {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        let o = off & !3;
        if self.dead.is_some_and(|d| u32::from(d) + 4 == o) {
            self.dead_reads += 1;
        }
        let v = match o {
            0x000 => Some(self.pm),
            0x004 => Some(self.base_stat()),
            _ => self.branch_reg(o),
        };
        let v = v.unwrap_or_else(|| {
            self.diag.misuse(
                a.now,
                self.name(),
                format!("read of reserved offset {off:#x}"),
            );
            0
        });
        lane_read(v, off, size)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn write(&mut self, a: &Access, (off, size): (u32, u8), value: u32) {
        let o = off & !3;
        if o == 0 {
            self.pm = lane_merge(self.pm, (off, size), value) & 1;
            return;
        }
        let cfg_off = (o & !7) as u16;
        let old = match self.get(cfg_off) {
            Some(c) if o & 4 == 0 => c,
            _ => {
                self.diag.misuse(
                    a.now,
                    self.name(),
                    format!("write to read-only/reserved offset {off:#x}"),
                );
                return;
            }
        };
        // Only RUN/AUTO/WAKEUP exist, plus DIV on CLK_M4_EMCDIV (Table 160).
        let emcdiv = self.which == 1 && cfg_off == branch::M4_EMCDIV.off;
        let v = lane_merge(old, (off, size), value) & if emcdiv { 0xE7 } else { 0x7 };
        if emcdiv && (v >> 5) > 1 {
            self.diag
                .misuse(a.now, self.name(), "CLK_M4_EMCDIV: reserved DIV value");
        }
        self.cfg[cfg_off as usize / 8] = Some(v);
    }
}

/// CGU + CCU1 + CCU2, with the derived branch frequencies.
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ClockTree {
    pub cgu: Cgu,
    pub ccu1: Ccu,
    pub ccu2: Ccu,
    generation: u64,
}

// TRLC-LINKS: REQ-SIM-012
/// PLL1_CTRL for `mhz` from the 12 MHz crystal with AUTOBLOCK, and the value for half of it that
/// goes before (above 110 MHz the clock must not rise in one step, UM10503 §12.2.1). None: PLL1
/// cannot make it with its oscillator at 156-320 MHz (UM10503 §12.7.6), or it is above 204 MHz.
pub fn pll1_ctrl(mhz: u32) -> Option<(u32, u32)> {
    const CRYSTAL: u32 = 0x0600_0800;
    if mhz == 0 || mhz > 204 {
        return None;
    }
    // (oscillator, PSEL and DIRECT for the clock, the same for half of it)
    let posts = [
        (mhz, 0x80, 0x000),
        (mhz * 2, 0x000, 0x100),
        (mhz * 4, 0x100, 0x200),
        (mhz * 8, 0x200, 0x300),
        (mhz * 16, 0x300, 0x300),
    ];
    let dividers = |(cco, full, half): (u32, u32, u32)| {
        let n = (1..=4).find(|n| cco * n % 12 == 0 && (1..=256).contains(&(cco * n / 12)))?;
        let v = CRYSTAL | (cco * n / 12 - 1) << 16 | (n - 1) << 12;
        Some((v | full, v | half))
    };
    let mut fits = posts.into_iter().filter(|p| (156..=320).contains(&p.0));
    fits.find_map(dividers)
}

impl ClockTree {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub fn new(ext: ExtClocks, diag: Diag) -> Self {
        ClockTree {
            cgu: Cgu::new(ext, diag.clone()),
            ccu1: Ccu::new(1, diag.clone()),
            ccu2: Ccu::new(2, diag),
            generation: 0,
        }
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub fn reset(&mut self) {
        self.cgu.reset();
        self.ccu1.reset();
        self.ccu2.reset();
        self.generation += 1;
    }
    // TRLC-LINKS: REQ-SIM-012
    /// Incremented by every register write to the CGU or a CCU: consumers recompute their
    /// clocks when it changes. The crystal's start counts too.
    pub fn generation(&self) -> u64 {
        self.generation + self.cgu.settled
    }
    // TRLC-LINKS: REQ-SIM-012
    pub fn bump(&mut self) {
        self.generation += 1;
    }
    // TRLC-LINKS: REQ-SIM-012
    pub fn base_hz(&self, b: Base) -> Option<u64> {
        self.cgu.base_hz(b)
    }
    // TRLC-LINKS: REQ-SIM-012
    pub fn branch_running(&self, b: Branch) -> bool {
        let ccu = if b.ccu == 1 { &self.ccu1 } else { &self.ccu2 };
        ccu.running(b.off)
    }
    // TRLC-LINKS: REQ-SIM-012
    /// Frequency a branch clock runs at; None if gated or its base clock is off.
    pub fn branch_hz(&self, b: Branch) -> Option<u64> {
        if !self.branch_running(b) {
            return None;
        }
        let f = self.base_hz(b.base)?;
        if b == branch::M4_EMCDIV && (self.ccu1.cfg(b.off) >> 5) & 7 == 1 {
            return Some(f / 2);
        }
        Some(f)
    }
    // TRLC-LINKS: REQ-SIM-012
    /// Frequency of the peripheral clock PCLK of an APB peripheral whose register interface is
    /// clocked by `reg` and whose function clock comes from base `func` via branch `func_branch`
    /// (e.g. USART0: CLK_M4_USART0 + BASE_UART0_CLK via CLK_APB0_USART0). The function clock is
    /// what sets baud rates.
    pub fn func_hz(&self, func_branch: Branch) -> Option<u64> {
        self.branch_hz(func_branch)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tree() -> ClockTree {
        let d = Diag::new();
        d.set_strict(true);
        ClockTree::new(ExtClocks::default(), d)
    }
    fn wr(c: &mut Cgu, (now, off): (Ps, u32), v: u32) {
        c.write(&Access::m4(now), (off, 4), v);
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-008
    #[test]
    fn codec_round_trip() {
        for m in [1u32, 2, 3, 40, 1000, 32768] {
            assert_eq!(decode_m(encode_m(m)), Some(m), "m {m}");
        }
        for n in 1..=256 {
            assert_eq!(decode_n(encode_n(n)), Some(n));
        }
        for p in 1..=32 {
            assert_eq!(decode_p(encode_p(p)), Some(p));
        }
        // Reset values: MDEC 0x5B6A, NDEC 0b1011_0001, PDEC 0b000_0010 must decode.
        assert!(decode_m(0x5B6A).is_some());
        assert!(decode_n(0b1011_0001).is_some());
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-008
    #[test]
    fn reset_irc_everywhere() {
        let t = tree();
        assert_eq!(t.base_hz(Base::M4), Some(IRC_HZ));
        assert_eq!(t.base_hz(Base::Safe), Some(IRC_HZ));
        // BASE_USB0 resets to PLL0USB, which is powered down.
        assert_eq!(t.base_hz(Base::Usb0), None);
        assert_eq!(t.branch_hz(branch::M4_TIMER0), Some(IRC_HZ));
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-008
    #[test]
    fn pll1_values_for_a_clock() {
        for mhz in [12, 48, 60, 72, 96, 100, 108, 120, 180, 204] {
            let (full, half) = pll1_ctrl(mhz).unwrap();
            for (v, want) in [(full, mhz), (half, mhz / 2)] {
                let mut c = Cgu::new(ExtClocks::default(), Diag::new());
                let a = Access::m4(0);
                c.preset(XTAL_OSC_CTRL, 0);
                c.write(&a, (0x44, 4), v);
                let got = c.source_hz(ClkSrc::Pll1);
                let low = mhz == 12 && v == half; // already the largest divider
                assert!(
                    low || got == Some(u64::from(want) * 1_000_000),
                    "{mhz}: {got:?}"
                );
            }
        }
        assert!([0, 1, 9, 97, 205, 208]
            .iter()
            .all(|&m| pll1_ctrl(m).is_none()));
    }

    // TRLC-LINKS: REQ-SIM-012
    #[test]
    fn pll1_204mhz_integer_mode() {
        let mut t = tree();
        let c = &mut t.cgu;
        c.preset(XTAL_OSC_CTRL, 0); // on, and settled
                                    // XTAL 12 MHz, M = 17, N = 1, FBSEL = 1, DIRECT = 1 -> 204 MHz (UM §12.7.6.8 eq. 5).
        let v = (6 << 24) | (16 << 16) | (1 << 7) | (1 << 6);
        wr(c, (1_000, PLL1_CTRL), v);
        assert!(!c.pll_locked(Pll::Pll1, 1_000));
        assert!(c.pll_locked(Pll::Pll1, 1_000 + c.timing.pll_lock));
        wr(c, (2_000, Base::M4.offset()), 9 << 24);
        assert_eq!(t.base_hz(Base::M4), Some(204_000_000));
        let a = Access::m4(1_000 + t.cgu.timing.pll_lock);
        assert_eq!(t.cgu.read(&a, PLL1_STAT, 4), 1);
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-008
    #[test]
    fn pll1_non_integer_mode() {
        let mut t = tree();
        // IRC, M = 32, N = 2, P = 1 (PSEL 0), FBSEL 0: Fcco = 192 MHz, Fout = 96 MHz (eq. 3/4).
        let v = (1 << 24) | (31 << 16) | (1 << 12);
        wr(&mut t.cgu, (0, PLL1_CTRL), v);
        assert_eq!(t.cgu.source_hz(ClkSrc::Pll1), Some(96_000_000));
        // Integer mode, M = 16: Fout = 96 MHz, Fcco = 2P x Fout = 192 MHz (eq. 1/2).
        let v = (1 << 24) | (15 << 16) | (1 << 12) | (1 << 6);
        wr(&mut t.cgu, (0, PLL1_CTRL), v);
        assert_eq!(t.cgu.source_hz(ClkSrc::Pll1), Some(96_000_000));
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-008
    #[test]
    fn pll0usb_480mhz() {
        let mut t = tree();
        let c = &mut t.cgu;
        c.preset(XTAL_OSC_CTRL, 0);
        // Mode 1a: DIRECTI = DIRECTO = 1, Fout = 2*M*Fin = 480 MHz with M = 20 from 12 MHz.
        wr(c, (0, 0x024), encode_m(20));
        wr(
            c,
            (0, PLL0USB_CTRL),
            (6 << 24) | (1 << 4) | (1 << 3) | (1 << 2),
        );
        assert_eq!(c.source_hz(ClkSrc::Pll0Usb), Some(480_000_000));
        wr(c, (0, Base::Usb0.offset()), 7 << 24);
        assert_eq!(t.base_hz(Base::Usb0), Some(480_000_000));
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-008
    #[test]
    fn pll0audio_fractional() {
        let mut t = tree();
        let c = &mut t.cgu;
        // Mode 1d with N = 1 (DIRECTI), P = 8: M = 16 + 0.384 ... uses the FRAC word.
        let fr = (16 << 15) | (0.384 * 32768.0) as u32;
        wr(c, (0, PLL0AUDIO_FRAC), fr);
        wr(c, (0, 0x038), encode_p(8));
        wr(c, (0, PLL0AUDIO_CTRL), (1 << 24) | (1 << 4) | (1 << 2));
        let m = 16.0 + ((0.384 * 32768.0) as u32) as f64 / 32768.0;
        let want = (2.0 * m * 12e6 / 16.0).round() as u64;
        assert_eq!(c.source_hz(ClkSrc::Pll0Audio), Some(want));
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-008
    #[test]
    fn idiv_and_base() {
        let mut t = tree();
        // IDIVB = IRC / 4, BASE_UART0 from IDIVB.
        wr(&mut t.cgu, (0, 0x04C), (1 << 24) | (3 << 2));
        wr(&mut t.cgu, (0, Base::Uart0.offset()), 0x0D << 24);
        assert_eq!(t.branch_hz(branch::APB0_USART0), Some(3_000_000));
        // Power down the base clock.
        wr(&mut t.cgu, (0, Base::Uart0.offset()), (0x0D << 24) | 1);
        assert_eq!(t.branch_hz(branch::APB0_USART0), None);
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-008
    #[test]
    fn idiv_loop_is_stopped() {
        let mut t = tree();
        // IDIVA from PLL1, PLL1 from IDIVA: a loop, must not recurse forever.
        wr(&mut t.cgu, (0, 0x048), 0x09 << 24);
        wr(&mut t.cgu, (0, PLL1_CTRL), 0x0C << 24);
        assert_eq!(t.cgu.source_hz(ClkSrc::Pll1), None);
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-008
    #[test]
    fn ccu_gating_and_stat() {
        let mut t = tree();
        let a = Access::m4(0);
        let o = branch::M4_TIMER0.off as u32;
        assert_eq!(t.ccu1.read(&a, o + 4, 4), 1);
        t.ccu1.write(&a, (o, 4), 0);
        assert_eq!(t.ccu1.read(&a, o + 4, 4), 0);
        assert_eq!(t.branch_hz(branch::M4_TIMER0), None);
        // Wake-up clocks stop when PD is set.
        t.ccu1.write(&a, (o, 4), 5);
        assert!(t.branch_running(branch::M4_TIMER0));
        t.ccu1.write(&a, (0, 4), 1);
        assert!(!t.branch_running(branch::M4_TIMER0));
        t.ccu1.wakeup();
        assert!(t.branch_running(branch::M4_TIMER0));
        // BASE_STAT bit 3 (M4) still 1 since other M4 branches run.
        assert_eq!(t.ccu1.read(&a, 4, 4) & 8, 8);
        // EMC divider.
        t.ccu1
            .write(&a, (branch::M4_EMCDIV.off as u32, 4), 1 | (1 << 5));
        assert_eq!(t.branch_hz(branch::M4_EMCDIV), Some(IRC_HZ / 2));
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-008
    #[test]
    fn freq_mon_counts() {
        let mut t = tree();
        let rd = |t: &mut ClockTree, now: Ps| t.cgu.read(&Access::m4(now), FREQ_MON, 4);
        // Measure IRC against itself: FCNT = RCNT, after RCNT cycles of the IRC.
        let start = (1 << 24) | (1 << 23) | 0x180;
        let end = (0x180 * PS_PER_S).div_ceil(IRC_HZ);
        wr(&mut t.cgu, (0, FREQ_MON), start);
        assert_eq!(t.cgu.next_lock(0), Some(end), "polling MEAS may skip to it");
        assert_eq!(rd(&mut t, end - 1) >> 23 & 1, 1);
        assert_eq!(rd(&mut t, end), (1 << 24) | 0x180 << 9);
        // by option a wrong count, or none
        for (mode, fcnt) in [(FreqMon::Percent(50), Some(0xC0)), (FreqMon::Never, None)] {
            t.cgu.set_timing(ChipTiming {
                freq_mon: mode,
                ..Default::default()
            });
            wr(&mut t.cgu, (end, FREQ_MON), start);
            let v = rd(&mut t, end + PS_PER_S);
            assert_eq!((v >> 23 & 1 == 0).then_some(v >> 9 & 0x3FFF), fcnt);
        }
    }

    // TRLC-LINKS: REQ-SIM-012
    /// UM10503 §12.6.1: the measurement also ends when FCNT is full; RCNT then shows the rest.
    #[test]
    fn a_fast_clock_fills_the_counter_first() {
        let mut t = tree();
        t.cgu.preset(XTAL_OSC_CTRL, 0);
        t.cgu.preset(PLL0USB_CTRL + 4, encode_m(20));
        t.cgu
            .preset(PLL0USB_CTRL, 6 << 24 | 1 << 4 | 1 << 3 | 1 << 2);
        wr(&mut t.cgu, (0, FREQ_MON), 7 << 24 | 1 << 23 | 0x1FF);
        let v = t.cgu.read(&Access::m4(PS_PER_S), FREQ_MON, 4);
        // 480 MHz: 16383 counts are 409 cycles of the IRC
        assert_eq!((v >> 9 & 0x3FFF, v & 0x1FF), (0x3FFF, 0x1FF - 409));
    }

    // TRLC-LINKS: REQ-SIM-012
    /// The crystal is off after a reset (Table 123). A PLL set up before it is on gets no clock and
    /// does not lock; its time to lock begins when the crystal has settled.
    #[test]
    fn a_pll_waits_for_the_crystal() {
        let mut t = tree();
        let settle = ChipTiming::default().crystal.unwrap();
        let lock = ChipTiming::default().pll_lock;
        wr(&mut t.cgu, (0, PLL0USB_CTRL + 4), encode_m(20));
        wr(
            &mut t.cgu,
            (0, PLL0USB_CTRL),
            6 << 24 | 1 << 4 | 1 << 3 | 1 << 2,
        );
        wr(&mut t.cgu, (0, Base::Usb0.offset()), 7 << 24);
        let state = |t: &mut ClockTree, now: Ps| {
            let l = t.cgu.read(&Access::m4(now), PLL0USB_STAT, 4);
            (l == 1, t.base_hz(Base::Usb0).is_some())
        };
        assert_eq!(state(&mut t, PS_PER_S), (false, false), "crystal off");
        let on = PS_PER_S;
        wr(&mut t.cgu, (on, XTAL_OSC_CTRL), 4);
        let g = t.generation();
        assert_eq!(t.cgu.next_lock(on), Some(on + settle));
        assert_eq!(state(&mut t, on + settle - 1), (false, false));
        assert_eq!(state(&mut t, on + settle), (false, true));
        assert_ne!(t.generation(), g, "the blocks get their clocks");
        assert_eq!(t.cgu.next_lock(on + settle), Some(on + settle + lock));
        assert_eq!(state(&mut t, on + settle + lock), (true, true));
        wr(&mut t.cgu, (2 * on, XTAL_OSC_CTRL), 5);
        assert_eq!(state(&mut t, 2 * on), (false, false), "off again");
        t.cgu.set_timing(ChipTiming {
            crystal: None,
            ..Default::default()
        });
        wr(&mut t.cgu, (2 * on, XTAL_OSC_CTRL), 4);
        assert_eq!(state(&mut t, 9 * on), (false, false), "a dead crystal");
    }
}
