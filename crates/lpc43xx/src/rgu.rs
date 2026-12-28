// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Reset Generation Unit (UM10503 ch. 14).
//!
//! Software resets are written to RESET_CTRL0/1; each set bit activates reset output n
//! (CTRL0 bit n = output n, CTRL1 bit n = output 32 + n, Table 167). The RGU does not reset
//! anything itself: it queues [`ResetOut`] events that the chip glue applies to the blocks (and
//! to the cores, through the board). M0APP_RST (output 56) and M0SUB_RST (12) are level
//! controls: they stay active until software writes 0 (Tables 168, 169).

use crate::bus::{lane_read, Access, Peripheral};
use crate::diag::Diag;

/// Reset output numbers (UM10503 Table 167).
pub mod out {
    pub const CORE: u8 = 0;
    pub const PERIPH: u8 = 1;
    pub const MASTER: u8 = 2;
    pub const WWDT: u8 = 4;
    pub const CREG: u8 = 5;
    pub const BUS: u8 = 8;
    pub const SCU: u8 = 9;
    pub const M0SUB: u8 = 12;
    pub const M4: u8 = 13;
    pub const LCD: u8 = 16;
    pub const USB0: u8 = 17;
    pub const USB1: u8 = 18;
    pub const DMA: u8 = 19;
    pub const SDIO: u8 = 20;
    pub const EMC: u8 = 21;
    pub const ETHERNET: u8 = 22;
    pub const FLASHA: u8 = 25;
    pub const EEPROM: u8 = 27;
    pub const GPIO: u8 = 28;
    pub const FLASHB: u8 = 29;
    pub const TIMER0: u8 = 32;
    pub const TIMER1: u8 = 33;
    pub const TIMER2: u8 = 34;
    pub const TIMER3: u8 = 35;
    pub const RITIMER: u8 = 36;
    pub const SCT: u8 = 37;
    pub const MOTOCONPWM: u8 = 38;
    pub const QEI: u8 = 39;
    pub const ADC0: u8 = 40;
    pub const ADC1: u8 = 41;
    pub const DAC: u8 = 42;
    pub const UART0: u8 = 44;
    pub const UART1: u8 = 45;
    pub const UART2: u8 = 46;
    pub const UART3: u8 = 47;
    pub const I2C0: u8 = 48;
    pub const I2C1: u8 = 49;
    pub const SSP0: u8 = 50;
    pub const SSP1: u8 = 51;
    pub const I2S: u8 = 52;
    pub const SPIFI: u8 = 53;
    pub const CAN1: u8 = 54;
    pub const CAN0: u8 = 55;
    pub const M0APP: u8 = 56;
    pub const SGPIO: u8 = 57;
    pub const SPI: u8 = 58;
    pub const ADCHS: u8 = 60;
}

/// Writable software reset bits (Tables 168/169; WWDT_RST and CREG_RST "have no effect").
const CTRL0_MASK: u32 = 0b0011_1010_0111_1111_0011_0000_0000_0111;
const CTRL1_MASK: u32 = 0b0001_0111_1111_1111_1111_0111_1111_1111;

// TRLC-LINKS: REQ-SIM-008
/// Which reset generator drives an output (Table 167 "reset source"): the outputs below CORE in
/// the hierarchy follow it when a parent fires (Table 166).
pub fn parent(o: u8) -> Option<u8> {
    use out::*;
    match o {
        CORE => None,
        PERIPH | WWDT | CREG | BUS | SCU => Some(CORE),
        MASTER => Some(PERIPH),
        M0SUB | M4 | LCD | USB0 | USB1 | DMA | SDIO | EMC | ETHERNET | M0APP => Some(MASTER),
        _ => Some(PERIPH),
    }
}

/// A reset output pulse (or level change for the M0 resets) for the chip glue to apply.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ResetOut {
    pub output: u8,
    /// true = reset asserted. Pulsed outputs are reported once with `active = true` and are
    /// released at once; M0APP/M0SUB are reported on both edges.
    pub active: bool,
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Rgu {
    /// RESET_STATUS0..3: 2 bits per output (Table 170 ff.).
    status: [u32; 4],
    /// RESET_EXT_STATn (n = output number), only for implemented ones.
    #[cfg_attr(feature = "snapshot", serde(with = "sim_core::snap::arr"))]
    ext_stat: [u32; 64],
    m0app_held: bool,
    m0sub_held: bool,
    pending: Vec<ResetOut>,
    diag: Diag,
}

impl Rgu {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(diag: Diag) -> Self {
        let mut r = Rgu {
            status: [0; 4],
            ext_stat: [0; 64],
            m0app_held: true,
            m0sub_held: true,
            pending: vec![],
            diag,
        };
        r.power_on();
        r
    }

    // TRLC-LINKS: REQ-SIM-008
    /// State after a power-on reset (Table 167 reset values).
    pub fn power_on(&mut self) {
        self.status = [0x5555_0050, 0x5555_5555, 0x5555_5555, 0x5555_5555];
        self.ext_stat = [0; 64];
        for o in 0..64u8 {
            self.ext_stat[o as usize] = match parent(o) {
                Some(out::CORE) => 1 << 1,
                Some(out::PERIPH) => 1 << 2,
                Some(out::MASTER) => 1 << 3,
                _ => 0,
            };
        }
        self.ext_stat[out::PERIPH as usize] = 0;
        self.ext_stat[out::MASTER as usize] = 1 << 2;
        self.m0app_held = true;
        self.m0sub_held = true;
        self.pending.clear();
    }

    // TRLC-LINKS: REQ-SIM-016
    pub fn m0app_held(&self) -> bool {
        self.m0app_held
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Reset events produced since the last call.
    pub fn take_pending(&mut self) -> Vec<ResetOut> {
        std::mem::take(&mut self.pending)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Record a reset caused by a hardware input (watchdog, reset pin) for output `o` and its
    /// children: status 01 (Table 170).
    pub fn hardware_reset(&mut self, o: u8) {
        self.set_status(o, 1);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The M0 cores are held in reset again (M0APP_RST and M0SUB_RST reset to 1).
    pub fn hold_m0(&mut self) {
        self.m0app_held = true;
        self.m0sub_held = true;
    }

    // TRLC-LINKS: REQ-SIM-008
    fn set_status(&mut self, o: u8, code: u32) {
        let (w, sh) = ((o / 16) as usize, 2 * (o % 16) as u32);
        self.status[w] = (self.status[w] & !(3 << sh)) | (code << sh);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// All outputs below `o` in the hierarchy, including `o`.
    pub fn subtree(o: u8) -> Vec<u8> {
        (0..64u8)
            .filter(|&c| {
                let mut x = Some(c);
                while let Some(v) = x {
                    if v == o {
                        return true;
                    }
                    x = parent(v);
                }
                false
            })
            .collect()
    }

    // TRLC-LINKS: REQ-SIM-008
    fn software(&mut self, now: sim_core::Ps, reg: u8, value: u32) {
        let mask = if reg == 0 { CTRL0_MASK } else { CTRL1_MASK };
        if value & !mask != 0 {
            self.diag.misuse(
                now,
                "RGU",
                format!(
                    "RESET_CTRL{reg}: write to reserved/no-effect bits {:#x}",
                    value & !mask
                ),
            );
        }
        let base = 32 * reg;
        for bit in 0..32u8 {
            let o = base + bit;
            let set = (value & mask) >> bit & 1 != 0;
            if matches!(o, out::M0APP | out::M0SUB) {
                self.hold_core(o, set);
            } else if set {
                self.soft_reset(o);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// M0APP_RST / M0SUB_RST: the core is held in reset while the bit is set.
    fn hold_core(&mut self, o: u8, set: bool) {
        let held = if o == out::M0APP {
            &mut self.m0app_held
        } else {
            &mut self.m0sub_held
        };
        if *held == set {
            return;
        }
        *held = set;
        self.pending.push(ResetOut {
            output: o,
            active: set,
        });
        if set {
            let (w, sh) = ((o / 16) as usize, 2 * (o % 16) as u32);
            self.status[w] = (self.status[w] & !(3 << sh)) | (3 << sh);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A software reset of output `o` and its subtree (the subtree's external status records
    /// the source).
    fn soft_reset(&mut self, o: u8) {
        self.set_status(o, 3);
        for c in Self::subtree(o) {
            if c != o {
                self.ext_stat[c as usize] |= 1 << ext_source_bit(c);
            }
        }
        self.pending.push(ResetOut {
            output: o,
            active: true,
        });
    }

    // TRLC-LINKS: REQ-SIM-008
    fn active_status(&self, w: usize) -> u32 {
        // RESET_ACTIVE_STATUS: 1 = reset not active (Tables 174, 175).
        let mut v = 0xFFFF_FFFFu32;
        if w == 0 && self.m0sub_held {
            v &= !(1 << out::M0SUB);
        }
        if w == 1 && self.m0app_held {
            v &= !(1 << (out::M0APP - 32));
        }
        v
    }
}

// TRLC-LINKS: REQ-SIM-008
/// The RESET_EXT_STAT bit recording a reset by the parent of output `c` (1 core, 2 peripheral,
/// 3 master).
fn ext_source_bit(c: u8) -> u32 {
    match parent(c) {
        Some(out::CORE) => 1,
        Some(out::PERIPH) => 2,
        _ => 3,
    }
}

// TRLC-LINKS: REQ-SIM-016, REQ-SIM-008
impl Peripheral for Rgu {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        let o = off & !3;
        let v = match o {
            0x100 | 0x104 => 0, // write-only
            0x110..=0x11C => self.status[((o - 0x110) / 4) as usize],
            0x150 => self.active_status(0),
            0x154 => self.active_status(1),
            0x400..=0x4FC => self.ext_stat[((o - 0x400) / 4) as usize],
            _ => {
                self.diag
                    .misuse(a.now, "RGU", format!("read of reserved offset {off:#x}"));
                0
            }
        };
        lane_read(v, off, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, size): (u32, u8), value: u32) {
        let o = off & !3;
        if size != 4 {
            self.diag
                .misuse(a.now, "RGU", format!("{size}-byte write to {off:#x}"));
        }
        match o {
            0x100 => self.software(a.now, 0, value),
            0x104 => self.software(a.now, 1, value),
            0x110..=0x11C => self.status[((o - 0x110) / 4) as usize] = value,
            0x400..=0x4FC => {
                // Write 0 to clear (Tables 176-180); only the documented flag bits exist.
                let i = ((o - 0x400) / 4) as usize;
                self.ext_stat[i] &= value;
            }
            _ => self.diag.misuse(
                a.now,
                "RGU",
                format!("write to reserved/read-only offset {off:#x}"),
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rgu() -> Rgu {
        let d = Diag::new();
        d.set_strict(true);
        Rgu::new(d)
    }

    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-008
    #[test]
    fn m0_release_and_hold() {
        let mut r = rgu();
        let a = Access::m4(0);
        assert!(r.m0app_held());
        assert_eq!(r.read(&a, 0x154, 4) & (1 << 24), 0);
        r.write(&a, (0x104, 4), 0);
        assert!(!r.m0app_held());
        assert_eq!(r.read(&a, 0x154, 4) & (1 << 24), 1 << 24);
        assert_eq!(
            r.take_pending(),
            vec![ResetOut {
                output: out::M0APP,
                active: false
            }]
        );
        r.write(&a, (0x104, 4), 1 << 24);
        assert!(r.m0app_held());
        assert_eq!(
            r.take_pending(),
            vec![ResetOut {
                output: out::M0APP,
                active: true
            }]
        );
        // Writing other CTRL1 bits with bit 24 clear releases it again (level control).
        r.write(&a, (0x104, 4), 1 << 0);
        assert!(!r.m0app_held());
        let p = r.take_pending();
        assert!(p.contains(&ResetOut {
            output: out::TIMER0,
            active: true
        }));
    }

    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-008
    #[test]
    fn pulse_and_status() {
        let mut r = rgu();
        let a = Access::m4(0);
        r.write(&a, (0x114, 4), 0);
        r.write(&a, (0x100, 4), 1 << out::DMA);
        // Writing CTRL0 also writes M0SUB_RST (bit 12) = 0: M0SUB released.
        let p = r.take_pending();
        assert!(p.contains(&ResetOut {
            output: out::DMA,
            active: true
        }));
        assert!(p.contains(&ResetOut {
            output: out::M0SUB,
            active: false
        }));
        // Output 19 is in RESET_STATUS1 bits 7:6; 11 = activated by software (Table 171).
        assert_eq!(r.read(&a, 0x114, 4), 3 << 6);
    }

    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-008
    #[test]
    fn subtree_of_core() {
        let s = Rgu::subtree(out::PERIPH);
        assert!(s.contains(&out::UART0) && s.contains(&out::MASTER) && s.contains(&out::M4));
        assert!(!s.contains(&out::CREG));
    }
}
