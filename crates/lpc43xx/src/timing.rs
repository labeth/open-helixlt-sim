// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Times that the chip takes where a program could think that a register acts at once, and
//! measurements that go wrong. Defaults follow UM10503 where it gives a time.

use crate::chip::Lpc4350;
use sim_core::{Ps, PS_PER_US};

/// Which writes to the watchdog wait for its clock domain: three cycles of the 12 MHz WDCLK.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum WdtSync {
    /// None: every write acts at once.
    None,
    /// Those that UM10503 §37.6 names: MOD, with its flag WDTOF, and TC.
    #[default]
    Manual,
    /// WINDOW too, of which §37.6 says nothing.
    All,
}

/// What a frequency measurement of the CGU gives (FREQ_MON, UM10503 §12.6.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum FreqMon {
    /// So many per cent of the real count.
    Percent(u32),
    /// MEAS stays 1.
    Never,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ChipTiming {
    pub watchdog: WdtSync,
    /// From XTAL_OSC_CTRL.ENABLE = 0 to a crystal clock; None: it never starts.
    pub crystal: Option<Ps>,
    /// From the power-up of a PLL, a change of its dividers or the start of its input to LOCK.
    pub pll_lock: Ps,
    pub freq_mon: FreqMon,
}

impl Default for ChipTiming {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// UM10503 gives no time for the crystal ("wait for the crystal to stabilize", §12.8.2) and
    /// none for a PLL: docs/open-questions.md, lpc43xx.
    fn default() -> Self {
        ChipTiming {
            watchdog: WdtSync::Manual,
            crystal: Some(250 * PS_PER_US),
            pll_lock: 50 * PS_PER_US,
            freq_mon: FreqMon::Percent(100),
        }
    }
}

impl Lpc4350 {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub fn set_timing(&mut self, t: ChipTiming) {
        self.p.wwdt.sync = t.watchdog;
        self.p.clocks.cgu.set_timing(t);
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-118
    /// Fault for tests: CLK_M4_USB0 runs (`is_dead` false) or never does, from `now` on.
    pub fn set_usb0_clock_dead(&mut self, now: Ps, is_dead: bool) {
        let b = crate::clocks::branch::M4_USB0.off;
        self.p.clocks.ccu1.set_dead(is_dead.then_some(b));
        self.p.clocks.bump();
        self.sync_clocks(now);
    }
}
