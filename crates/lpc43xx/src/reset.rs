// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Chip resets by source (UM10503 §14.3.1): what each resets, and the choices the manual leaves
//! open. With the default [`ResetOptions`] the chip behaves as it does without this module; the
//! options are for runs that go on after a reset (docs/open-questions.md, lpc43xx).

use crate::chip::Lpc4350;
use crate::rgu::{out, ResetOut};
use sim_core::Ps;

/// What writing 0 to WDTOF does.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Write0 {
    /// It clears the flag at the next feed: "a watchdog feed must be performed before any changes to
    /// the WDMOD register take effect" (§37.7.1).
    #[default]
    Feed,
    /// It clears the flag without a feed: Table 902 names none.
    Clear,
    /// Nothing, against Table 902: for software that must not rely on it.
    Ignore,
}

/// Choices for chip resets where UM10503 is silent or contradicts itself.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ResetOptions {
    /// Resets follow Tables 165-167 fully: BUS_RST and SCU_RST belong to PERIPH_RST, a chip
    /// reset also resets the GPDMA and the RGU and holds the M0 again, and a second 0xAA in a
    /// feed sequence is a feed error (§37.7.3).
    pub full: bool,
    /// A watchdog or CORE_RST reset clears WDTOF (the text of §37.7.1) instead of keeping it
    /// (Table 902 "only after external reset", §37.5).
    pub clear_wdtof: bool,
    /// A feed that puts WDRESET into effect while WDTOF is still set resets the chip at once (a
    /// reading of Table 902, WDTOF: "causes a chip reset if WDRESET = 1").
    pub armed_wdtof_resets: bool,
    /// Writing 1 to WDTOF sets it. Table 902 only says that writing 0 clears it.
    pub write_sets_wdtof: bool,
    pub wdtof_write0: Write0,
    /// The RGU's registers go on over a chip reset and record its cause, instead of taking
    /// their reset values (Table 166: the RGU is reset).
    pub rgu_keeps_cause: bool,
}

/// Why the watchdog reset the chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum WdtCause {
    Timeout,
    /// 0xAA was not followed by 0x55 (§37.7.3).
    FeedError,
    /// A feed above WINDOW (§37.7.6).
    EarlyFeed,
    /// TC written under WDPROTECT (§37.7.2).
    ProtectedTc,
    /// [`ResetOptions::armed_wdtof_resets`].
    ArmedFlag,
}

impl WdtCause {
    // TRLC-LINKS: REQ-SIM-008
    pub fn name(self) -> &'static str {
        match self {
            WdtCause::Timeout => "time-out",
            WdtCause::FeedError => "feed error",
            WdtCause::EarlyFeed => "early feed",
            WdtCause::ProtectedTc => "protected TC write",
            WdtCause::ArmedFlag => "WDTOF set when WDRESET took effect",
        }
    }
}

/// A reset that does not come from the RGU's registers or the watchdog.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExtReset {
    /// Power-on: everything (Table 166 priority 0).
    PowerOn,
    /// The reset pin (priority 1).
    Pin,
    /// SYSRESETREQ of a core: PERIPH_RST (§14.3), which leaves RTC, CREG, WWDT and RGU alone.
    SysReset,
}

impl Lpc4350 {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-016
    /// Reset the chip's blocks at `now`; the caller resets the cores. Reset outputs not yet
    /// taken are part of it, and it is not reported by [`Lpc4350::take_resets`] itself.
    pub fn external_reset(&mut self, now: Ps, r: ExtReset) {
        let o = match r {
            ExtReset::SysReset => out::PERIPH,
            _ => out::CORE,
        };
        if self.p.reset_outputs(now, o) {
            self.gpdma.reset();
        }
        match r {
            ExtReset::PowerOn => self.p.power_on(now),
            ExtReset::Pin => self.p.wwdt.reset(false),
            ExtReset::SysReset => self.p.rgu.hardware_reset(out::PERIPH),
        }
        self.sync_clocks(now);
        self.invalidate();
        self.take_resets();
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Fault injection: a watchdog time-out reset at `now`, also when the watchdog is not
    /// running.
    pub fn force_watchdog_reset(&mut self, now: Ps) {
        self.p.wwdt.force_timeout();
        self.p.watchdog_reset(now);
        if self.p.wwdt.opts.full {
            self.gpdma.reset();
        }
        self.sync_clocks(now);
        self.invalidate();
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The choices for chip resets ([`ResetOptions`]).
    pub fn set_reset_options(&mut self, o: ResetOptions) {
        self.p.wwdt.opts = o;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Why the watchdog reset the chip, once per reset.
    pub fn take_watchdog_cause(&mut self) -> Option<WdtCause> {
        self.p.take_watchdog_cause()
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-012
    /// The stopped register-interface clock of the peripheral at `addr`: the block would not
    /// answer an access. None when it runs, or nothing with a clock is mapped there.
    pub fn unclocked(&self, addr: u32) -> Option<&'static str> {
        self.p.unclocked(addr)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The card holds DAT0 low from `now` on, or lets go of it: STATUS.DATA_BUSY of the SD/MMC
    /// controller follows (Table 373).
    pub fn sd_dat0_busy(&mut self, now: Ps, busy: bool) {
        self.p.sdmmc.hold_busy(now, busy);
        self.invalidate();
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A reset of the chip or of the M4 that the board has not taken yet.
    pub fn reset_waiting(&self) -> bool {
        self.p.resets().iter().any(whole_m4)
    }
}

// TRLC-LINKS: REQ-SIM-041
/// The non-volatile memory behind `addr` (UM10503 Table 4 and 5): the SPIFI registers and
/// memory windows, the OTP and the EEPROM controller.
pub fn nonvolatile(addr: u32) -> Option<&'static str> {
    match addr & !0xFFF {
        0x4000_3000 => Some("spifi"),
        0x4004_5000 => Some("otp"),
        0x4000_E000 => Some("eeprom"),
        _ => crate::spifi::window_offset(addr).map(|_| "spifi-window"),
    }
}

/// The registers of USART0 (UM10503 Table 5).
const USART0: u32 = 0x4008_1000;
/// Those of the watchdog (UM10503 Table 901).
const WWDT: u32 = 0x4008_0000;

// TRLC-LINKS: REQ-SIM-041
/// What an access log records at `addr`: every access to a [`nonvolatile`] memory or to the
/// watchdog, and the traffic of USART0, by which the flash of another chip may be programmed: all its writes and the
/// reads of received data (RBR), not the polling of its status.
pub fn logged(addr: u32, write: bool) -> Option<&'static str> {
    let traffic = addr & !0xFFF == USART0 && (write || addr & !3 == USART0);
    let watchdog = addr & !0xFFF == WWDT;
    nonvolatile(addr)
        .or(traffic.then_some("usart0"))
        .or(watchdog.then_some("wwdt"))
}

// TRLC-LINKS: REQ-SIM-012
/// The clock control registers (address of CLK_xxx_CFG, name) of the branch clocks of block
/// `name`: `spifi` is both CLK_SPIFI and CLK_M4_SPIFI (Tables 154, 155).
pub fn branch_registers(name: &str) -> Vec<(u32, &'static str)> {
    let n = name.to_ascii_uppercase();
    crate::clocks::branch::ALL
        .iter()
        .filter(|b| b.name == n || b.name.rsplit_once('_').is_some_and(|(_, l)| l == n))
        .map(|b| {
            let ccu = if b.ccu == 1 { 0x4005_1000 } else { 0x4005_2000 };
            (ccu + u32::from(b.off), b.name)
        })
        .collect()
}

// TRLC-LINKS: REQ-SIM-016
/// The output resets the M4 (Table 165: directly, or as part of the tree above it).
pub fn whole_m4(r: &ResetOut) -> bool {
    r.active && matches!(r.output, out::CORE | out::PERIPH | out::MASTER | out::M4)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::{Access, FlatMem};
    use crate::chip::NoExt;
    use crate::clocks::ExtClocks;
    use sim_core::PS_PER_MS;

    const WWDT: u32 = 0x4008_0000;
    const RGU: u32 = 0x4005_3000;
    const TIMER0_PR: u32 = 0x4008_400C;
    const M4MEMMAP: u32 = 0x4004_3100;
    const CREG0: u32 = 0x4004_3004;
    const SFS_P0_0: u32 = 0x4008_6000;

    struct Rig {
        c: Lpc4350,
        m: FlatMem,
    }

    impl Rig {
        /// A chip whose resets go by the manual, with one register changed in each group of
        /// Table 166, the M0 released and a 1 ms watchdog running.
        fn new(o: ResetOptions) -> Self {
            let mut r = Rig {
                c: Lpc4350::new(ExtClocks::default()),
                m: FlatMem::new(0x1000_0000, 0x1_0000),
            };
            r.c.set_reset_options(ResetOptions { full: true, ..o });
            for (a, v) in [
                (TIMER0_PR, 7),
                (SFS_P0_0, 0x47),
                (M4MEMMAP, 0x1000_0000),
                (CREG0, 0x3),
                (RGU + 0x104, 0),
                (WWDT + 4, 3000),
                (WWDT, 3),
                (WWDT + 8, 0xAA),
                (WWDT + 8, 0x55),
            ] {
                r.w(0, a, v);
                r.c.p.wwdt.finish_sync();
            }
            r.c.take_resets();
            r
        }
        fn w(&mut self, t: Ps, a: u32, v: u32) {
            self.c
                .write(&Access::m4(t), (a, 4, v), (&mut NoExt, &mut self.m));
        }
        fn r(&mut self, t: Ps, a: u32) -> u32 {
            self.c
                .read(&Access::m4(t), (a, 4), (&mut NoExt, &mut self.m))
        }
        /// (TIMER0 reset, SCU reset, CREG reset but for CREG0, CREG0 reset, watchdog stopped,
        /// M0 held)
        fn scope(&mut self, t: Ps) -> [bool; 6] {
            [
                self.r(t, TIMER0_PR) == 0,
                self.r(t, SFS_P0_0) == 0,
                self.r(t, M4MEMMAP) == 0x1040_0000,
                self.r(t, CREG0) != 0x3,
                self.r(t, WWDT) & 3 == 0,
                self.c.m0_held(),
            ]
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-016
    /// Table 166, by source. The M0 stays released over a PERIPH_RST: its hold bit is in the
    /// RGU, which that does not reset.
    #[test]
    fn scope_of_each_reset_source() {
        let t = PS_PER_MS / 2;
        let mut got = Vec::new();
        for e in [ExtReset::PowerOn, ExtReset::Pin, ExtReset::SysReset] {
            let mut r = Rig::new(ResetOptions::default());
            r.c.external_reset(t, e);
            got.push(r.scope(t));
        }
        for v in [1, 2] {
            // CORE_RST and PERIPH_RST by RESET_CTRL0; bit 12 keeps the M0SUB held
            let mut r = Rig::new(ResetOptions::default());
            r.w(t, RGU + 0x100, v | 1 << 12);
            assert!(r.c.reset_waiting());
            got.push(r.scope(t));
        }
        let mut r = Rig::new(ResetOptions::default());
        r.c.run_until(PS_PER_MS, &mut NoExt, &mut r.m);
        assert_eq!(r.c.take_watchdog_cause(), Some(WdtCause::Timeout));
        got.push(r.scope(PS_PER_MS));
        let core = [true, true, true, false, true, true];
        let periph = [true, true, false, false, false, false];
        assert_eq!(got, [[true; 6], core, periph, core, periph, core]);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A running watchdog goes on over SYSRESETREQ and still resets the chip at its time.
    #[test]
    fn watchdog_runs_on_over_sysresetreq() {
        let mut r = Rig::new(ResetOptions::default());
        r.c.external_reset(PS_PER_MS / 2, ExtReset::SysReset);
        r.c.run_until(PS_PER_MS - 1_000_000, &mut NoExt, &mut r.m);
        assert_eq!(r.c.take_watchdog_cause(), None);
        r.c.run_until(PS_PER_MS, &mut NoExt, &mut r.m);
        assert_eq!(r.c.take_watchdog_cause(), Some(WdtCause::Timeout));
    }

    // TRLC-LINKS: REQ-SIM-008
    /// WDTOF after a watchdog reset kept or cleared by option, always cleared by the pin and
    /// at power-on (Table 902); the RGU status at its reset values or naming the cause.
    #[test]
    fn flags_after_a_watchdog_reset() {
        for clear_wdtof in [false, true] {
            for rgu_keeps_cause in [false, true] {
                let mut r = Rig::new(ResetOptions {
                    clear_wdtof,
                    rgu_keeps_cause,
                    ..Default::default()
                });
                let t = PS_PER_MS;
                r.w(0, RGU + 0x110, 0); // clear RESET_STATUS0
                r.c.run_until(t, &mut NoExt, &mut r.m);
                assert_eq!(r.r(t, WWDT) & 4 != 0, !clear_wdtof);
                let want = if rgu_keeps_cause { 1 << 8 } else { 0x5555_0050 };
                assert_eq!(r.r(t, RGU + 0x110), want, "RESET_STATUS0");
                r.c.external_reset(t, ExtReset::Pin);
                assert_eq!(r.r(t, WWDT) & 4, 0);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Without the options a watchdog reset leaves the M0's hold bit and the RGU as before.
    #[test]
    fn default_options_keep_the_old_scope() {
        let mut r = Rig::new(ResetOptions::default());
        r.c.set_reset_options(ResetOptions::default());
        r.c.run_until(PS_PER_MS, &mut NoExt, &mut r.m);
        assert!(!r.c.m0_held());
        assert_eq!(r.r(PS_PER_MS, WWDT) & 4, 4);
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-012
    #[test]
    fn unclocked_names_the_stopped_clock() {
        let mut r = Rig::new(ResetOptions::default());
        assert_eq!(r.c.unclocked(TIMER0_PR), None);
        let ccu = 0x4005_1000 + u32::from(crate::clocks::branch::M4_TIMER0.off);
        r.w(0, ccu, 0);
        assert!(r.c.unclocked(TIMER0_PR).is_some());
        assert_eq!(r.c.unclocked(0x4009_9999), None, "nothing mapped");
    }

    // TRLC-LINKS: REQ-SIM-012
    #[test]
    fn branch_registers_by_block() {
        assert_eq!(
            branch_registers("spifi"),
            vec![(0x4005_1300, "SPIFI"), (0x4005_1408, "M4_SPIFI")]
        );
        assert_eq!(branch_registers("SDIO").len(), 2);
        assert_eq!(branch_registers("m4_usb0"), vec![(0x4005_1428, "M4_USB0")]);
        assert!(branch_registers("nothing").is_empty());
    }

    // TRLC-LINKS: REQ-SIM-041
    #[test]
    fn nonvolatile_blocks() {
        for (a, n) in [
            (0x4000_3014, Some("spifi")),
            (0x4004_5010, Some("otp")),
            (0x4000_E000, Some("eeprom")),
            (0x1400_0000, Some("spifi-window")),
            (0x4000_4000, None),
            (0x1000_0000, None),
        ] {
            assert_eq!(nonvolatile(a), n, "{a:#x}");
        }
        assert_eq!(logged(0x4004_5010, false), Some("otp"));
        assert_eq!(logged(USART0, false), Some("usart0"), "received data");
        assert_eq!(logged(USART0 + 0x14, false), None, "its status");
        assert_eq!(logged(USART0 + 0x0C, true), Some("usart0"));
        assert_eq!(logged(0x4008_2000, true), None, "UART1");
    }
}
