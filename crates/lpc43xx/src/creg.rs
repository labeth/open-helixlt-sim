// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Configuration registers (UM10503 ch. 10) and the inter-core event latches (ch. 2).
//!
//! - M4MEMMAP / M0APPMEMMAP: the shadow (alias) of address 0 for each core (Tables 95, 107).
//!   The board's memory map reads [`Creg::m4_memmap`] / [`Creg::m0app_memmap`].
//! - TXEV: an SEV on one core sets a latch that is an interrupt to the other core (M4 IRQ 1
//!   "M0APP", M0APP IRQ 1 "M4CORE"; Tables 75, 76) and is cleared by writing 0 to the
//!   M4TXEVENT / M0APPTXEVENT register of the sending core (Tables 102, 106; §2.4).
//! - DMAMUX: GPDMA peripheral request selection (Table 97), read by the GPDMA glue.
//! - CREG6: EMC clock divider select (bit 16), I2S clock inputs, SCT output mode.

use crate::bus::{lane_merge, lane_read, Access, Master, Peripheral};
use crate::diag::Diag;

pub const CHIPID_LPC4350: u32 = 0x5906_002B;

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Creg {
    pub creg0: u32,
    m4memmap: u32,
    creg5: u32,
    pub dmamux: u32,
    flashcfga: u32,
    flashcfgb: u32,
    etbcfg: u32,
    pub creg6: u32,
    m0submemmap: u32,
    m0appmemmap: u32,
    usb0fladj: u32,
    usb1fladj: u32,
    pub chipid: u32,
    /// TXEV from the M4, latched for the M0APP (interrupt M0APP #1).
    m4_txev: bool,
    /// TXEV from the M0APP, latched for the M4 (interrupt M4 #1).
    m0app_txev: bool,
    m0sub_txev: bool,
    diag: Diag,
}

impl Creg {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(diag: Diag) -> Self {
        let mut c = Creg {
            creg0: 0,
            m4memmap: 0,
            creg5: 0,
            dmamux: 0,
            flashcfga: 0,
            flashcfgb: 0,
            etbcfg: 0,
            creg6: 0,
            m0submemmap: 0,
            m0appmemmap: 0,
            usb0fladj: 0,
            usb1fladj: 0,
            chipid: CHIPID_LPC4350,
            m4_txev: false,
            m0app_txev: false,
            m0sub_txev: false,
            diag,
        };
        c.power_on();
        c
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Power-on values (Table 93 first reset column; CREG0 from the Table 94 bit defaults).
    pub fn power_on(&mut self) {
        self.creg0 = 0x0000_0F2C;
        self.reset();
    }

    // TRLC-LINKS: REQ-SIM-008
    /// CREG_RST / CORE_RST: everything except CREG0, which "maintains its value during reset
    /// for partial resets" (Table 166 note 2).
    pub fn reset(&mut self) {
        self.m4memmap = 0x1040_0000; // boot ROM
        self.creg5 = 0;
        self.dmamux = 0;
        self.flashcfga = 0x8000_F03A;
        self.flashcfgb = 0x8000_F03A;
        self.etbcfg = 1;
        self.creg6 = 0;
        self.m0submemmap = 0x1840_0000;
        self.m0appmemmap = 0x2000_0000;
        self.usb0fladj = 0x20;
        self.usb1fladj = 0x20;
        self.m4_txev = false;
        self.m0app_txev = false;
        self.m0sub_txev = false;
    }

    // TRLC-LINKS: REQ-SIM-016
    pub fn m4_memmap(&self) -> u32 {
        self.m4memmap & 0xFFFF_F000
    }
    // TRLC-LINKS: REQ-SIM-016
    pub fn m0app_memmap(&self) -> u32 {
        self.m0appmemmap & 0xFFFF_F000
    }
    // TRLC-LINKS: REQ-SIM-016
    pub fn set_m4_memmap(&mut self, v: u32) {
        self.m4memmap = v & 0xFFFF_F000;
    }
    // TRLC-LINKS: REQ-SIM-016
    pub fn set_m0app_memmap(&mut self, v: u32) {
        self.m0appmemmap = v & 0xFFFF_F000;
    }

    // TRLC-LINKS: REQ-SIM-006, REQ-SIM-016
    /// The core `from` executed SEV (or its TXEV output pulsed).
    pub fn txev(&mut self, from: Master) {
        match from {
            Master::M4 => self.m4_txev = true,
            Master::M0App => self.m0app_txev = true,
            Master::Dma => {}
        }
    }
    // TRLC-LINKS: REQ-SIM-016
    /// M4 NVIC input 1 (M0APP): latched TXEV of the M0APP.
    pub fn irq_to_m4(&self) -> bool {
        self.m0app_txev
    }
    // TRLC-LINKS: REQ-SIM-016
    /// M0APP NVIC input 1 (M4CORE): latched TXEV of the M4.
    pub fn irq_to_m0app(&self) -> bool {
        self.m4_txev
    }
    // TRLC-LINKS: REQ-SIM-061
    /// USB0 PHY powered (CREG0 bit 5 USB0PHY: 0 = enabled, Table 94).
    pub fn usb0_phy_powered(&self) -> bool {
        self.creg0 & (1 << 5) == 0
    }
    // TRLC-LINKS: REQ-SIM-008
    /// DMAMUX selection 0..3 for GPDMA peripheral line `n` (Table 97).
    pub fn dmamux_sel(&self, n: u8) -> u8 {
        ((self.dmamux >> (2 * n as u32)) & 3) as u8
    }
    // TRLC-LINKS: REQ-SIM-012
    /// CREG6 bit 16 EMC_CLK_SEL: EMC clock = BASE_M4_CLK / 2 (Table 101).
    pub fn emc_clk_div2(&self) -> bool {
        self.creg6 & (1 << 16) != 0
    }
}

// TRLC-LINKS: REQ-SIM-016, REQ-SIM-008
impl Peripheral for Creg {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        let v = self.reg_value(off & !3).unwrap_or_else(|| {
            self.diag
                .misuse(a.now, "CREG", format!("read of reserved offset {off:#x}"));
            0
        });
        lane_read(v, off, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, size): (u32, u8), value: u32) {
        let o = off & !3;
        let m = |old: u32| lane_merge(old, (off, size), value);
        if let Some(r) = PLAIN.iter().find(|r| r.0 == o) {
            let f = (r.1)(self);
            *f = m(*f) & r.2;
        } else if let Some(t) = TXEV.iter().find(|t| t.0 == o) {
            // TXEVCLR: 0 clears the event, 1 has no effect (Tables 102, 105, 106).
            if m(0) & 1 == 0 {
                *(t.1)(self) = false;
            }
        } else if o == 0x118 {
            self.write_creg5(m);
        } else {
            self.diag.misuse(
                a.now,
                "CREG",
                format!("write to reserved/read-only offset {off:#x}"),
            );
        }
    }
}

/// The CREG registers read and written as stored: offset, field, writable bits.
type PlainReg = (u32, fn(&mut Creg) -> &mut u32, u32);
const PLAIN: [PlainReg; 11] = [
    // Bit 4 and bits 31:18 are reserved.
    (0x004, |c| &mut c.creg0, 0x0003_FFEF),
    (0x100, |c| &mut c.m4memmap, 0xFFFF_F000),
    (0x11C, |c| &mut c.dmamux, !0),
    (0x120, |c| &mut c.flashcfga, !0),
    (0x124, |c| &mut c.flashcfgb, !0),
    (0x128, |c| &mut c.etbcfg, 1),
    (0x12C, |c| &mut c.creg6, !0),
    (0x308, |c| &mut c.m0submemmap, 0xFFFF_F000),
    (0x404, |c| &mut c.m0appmemmap, 0xFFFF_F000),
    (0x500, |c| &mut c.usb0fladj, 0x3F),
    (0x600, |c| &mut c.usb1fladj, 0x3F),
];

/// The TXEV registers (M4TXEVENT, M0SUBTXEVENT, M0APPTXEVENT): offset, event flag.
type TxevReg = (u32, fn(&mut Creg) -> &mut bool);
const TXEV: [TxevReg; 3] = [
    (0x130, |c| &mut c.m4_txev),
    (0x314, |c| &mut c.m0sub_txev),
    (0x400, |c| &mut c.m0app_txev),
];

impl Creg {
    // TRLC-LINKS: REQ-SIM-008
    /// The value of the register at word offset `o`, None for a reserved offset.
    fn reg_value(&mut self, o: u32) -> Option<u32> {
        if let Some(r) = PLAIN.iter().find(|r| r.0 == o) {
            return Some(*(r.1)(self));
        }
        if let Some(t) = TXEV.iter().find(|t| t.0 == o) {
            return Some(*(t.1)(self) as u32);
        }
        match o {
            0x118 => Some(self.creg5),
            0x200 => Some(self.chipid),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-016
    /// CREG5 write through the lane merge `m`: the JTAG disable bits can only be set; a reset
    /// clears them (§10.4.3 remark).
    fn write_creg5(&mut self, m: impl Fn(u32) -> u32) {
        self.creg5 |= m(self.creg5) & (7 << 10);
        self.creg5 = (self.creg5 & (7 << 10)) | (m(self.creg5) & !(7 << 10));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-008
    #[test]
    fn events_cross_and_clear() {
        let d = Diag::new();
        d.set_strict(true);
        let mut c = Creg::new(d);
        let a = Access::m4(0);
        assert!(!c.irq_to_m0app());
        c.txev(Master::M4);
        assert!(c.irq_to_m0app() && !c.irq_to_m4());
        c.write(&a, (0x130, 4), 1); // no effect
        assert!(c.irq_to_m0app());
        c.write(&a, (0x130, 4), 0);
        assert!(!c.irq_to_m0app());
        c.txev(Master::M0App);
        assert!(c.irq_to_m4());
        assert_eq!(c.read(&a, 0x400, 4), 1);
        c.write(&a, (0x400, 4), 0);
        assert!(!c.irq_to_m4());
    }

    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-008
    #[test]
    fn memmaps_and_reset() {
        let d = Diag::new();
        let mut c = Creg::new(d);
        let a = Access::m4(0);
        assert_eq!(c.m4_memmap(), 0x1040_0000);
        assert_eq!(c.m0app_memmap(), 0x2000_0000);
        c.write(&a, (0x404, 4), 0x1008_0123);
        assert_eq!(c.m0app_memmap(), 0x1008_0000);
        c.write(&a, (0x004, 4), 0);
        assert!(c.usb0_phy_powered());
        c.reset();
        assert_eq!(c.m0app_memmap(), 0x2000_0000);
        assert!(c.usb0_phy_powered(), "CREG0 survives partial resets");
        assert_eq!(c.read(&a, 0x200, 4), CHIPID_LPC4350);
    }
}
