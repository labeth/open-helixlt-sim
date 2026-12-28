// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! GPIO ports (AHB, 0x2009_8000) and GPIO interrupts (APB, 0x4002_8000): UM10562 chapter 8.
//!
//! Port registers (Table 93), per port p at 0x20·p: DIR +0x00, MASK +0x10, PIN +0x14, SET
//! +0x18, CLR +0x1C. All are byte, halfword and word accessible (§8.2.1). Writes to PIN/SET/CLR
//! only affect bits whose MASK bit is 0; a PIN read returns 0 in masked bits (§8.5.1.2). SET
//! reads back the output latch (§8.5.1.4). The latch is kept for every pin; it reaches the pad
//! only for pins with FUNC = GPIO and DIR = 1 (the chip resolves pads, see `pins`).
//!
//! Interrupts (Table 94): ports 0 and 2, rising/falling edge enables, status, clear; edges are
//! detected on the pin's digital input whatever its function (§8.2.2). One NVIC line (IRQ 38).

use crate::bus::{lane_mask, lane_read};

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Gpio {
    pub dir: [u32; 6],
    pub mask: [u32; 6],
    pub latch: [u32; 6],
    /// Interrupt state for port 0 and port 2 (index 0 and 1).
    enr: [u32; 2],
    enf: [u32; 2],
    statr: [u32; 2],
    statf: [u32; 2],
}

/// What a register write changed, for the chip to re-resolve the pads.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct PortChange {
    pub port: usize,
}

impl Default for Gpio {
    // TRLC-LINKS: REQ-SIM-008
    fn default() -> Self {
        Self::new()
    }
}

impl Gpio {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new() -> Self {
        Gpio {
            dir: [0; 6],
            mask: [0; 6],
            latch: [0; 6],
            enr: [0; 2],
            enf: [0; 2],
            statr: [0; 2],
            statf: [0; 2],
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Port register read; `pin_value(port)` is the digital input of all 32 pins.
    pub fn read(&self, off: u32, size: u8, pin_value: impl Fn(usize) -> u32) -> Option<u32> {
        let port = (off >> 5) as usize;
        if port >= 6 {
            return None;
        }
        let v = match off & 0x1C {
            0x00 => self.dir[port],
            0x10 => self.mask[port],
            0x14 => pin_value(port) & !self.mask[port],
            0x18 => self.latch[port],
            // CLR is write-only (Table 93); reads return 0 here.
            0x1C => 0,
            _ => return None,
        };
        Some(lane_read(v, off, size))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Port register write; returns the port whose outputs may have changed.
    pub fn write(&mut self, off: u32, size: u8, value: u32) -> Option<PortChange> {
        let port = (off >> 5) as usize;
        if port >= 6 {
            return None;
        }
        let lanes = lane_mask(off, size);
        let v = (value << (8 * (off & 3))) & lanes;
        let um = lanes & !self.mask[port];
        match off & 0x1C {
            0x00 => self.dir[port] = (self.dir[port] & !lanes) | v,
            0x10 => {
                self.mask[port] = (self.mask[port] & !lanes) | v;
                return None;
            }
            0x14 => self.latch[port] = (self.latch[port] & !um) | (v & um),
            0x18 => self.latch[port] |= v & um,
            0x1C => self.latch[port] &= !(v & um),
            _ => return None,
        }
        Some(PortChange { port })
    }

    // TRLC-LINKS: REQ-SIM-008
    fn idx(port: usize) -> Option<usize> {
        match port {
            0 => Some(0),
            2 => Some(1),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Digital input of `port` changed from `old` to `new` (all 32 pins).
    pub fn edges(&mut self, port: usize, old: u32, new: u32) {
        if let Some(i) = Self::idx(port) {
            let rise = !old & new;
            let fall = old & !new;
            self.statr[i] |= rise & self.enr[i];
            self.statf[i] |= fall & self.enf[i];
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        (self.statr[0] | self.statf[0] | self.statr[1] | self.statf[1]) != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn int_read(&self, off: u32, size: u8) -> Option<u32> {
        let o = off & !3;
        let v = if o == 0x80 {
            // IntStatus: P0Int bit 0, P2Int bit 2.
            (((self.statr[0] | self.statf[0]) != 0) as u32)
                | ((((self.statr[1] | self.statf[1]) != 0) as u32) << 2)
        } else {
            let (p, r) = int_reg(o)?;
            self.int_reg_value(p, r)
        };
        Some(lane_read(v, off, size))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The interrupt register at offset `r` of port block `p` (IOxIntClr reads 0).
    fn int_reg_value(&self, p: usize, r: u32) -> u32 {
        match r {
            0x0 => self.statr[p],
            0x4 => self.statf[p],
            0x8 => 0,
            0xC => self.enr[p],
            _ => self.enf[p],
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn int_write(&mut self, off: u32, size: u8, value: u32) -> bool {
        let lanes = lane_mask(off, size);
        let v = (value << (8 * (off & 3))) & lanes;
        let o = off & !3;
        if o == 0x80 {
            return true;
        }
        let Some((p, r)) = int_reg(o) else {
            return false;
        };
        match r {
            0x8 => {
                self.statr[p] &= !v;
                self.statf[p] &= !v;
            }
            0xC => self.enr[p] = (self.enr[p] & !lanes) | v,
            0x10 => self.enf[p] = (self.enf[p] & !lanes) | v,
            _ => {}
        }
        true
    }
}

// TRLC-LINKS: REQ-SIM-008
/// The GPIO interrupt port block (0: port 0 at 0x84, 1: port 2 at 0xA4) and register offset in
/// it (StatR 0, StatF 4, Clr 8, EnR 0xC, EnF 0x10) of word offset `o`.
fn int_reg(o: u32) -> Option<(usize, u32)> {
    match o {
        0x84..=0x94 => Some((0, o - 0x84)),
        0xA4..=0xB4 => Some((1, o - 0xA4)),
        _ => None,
    }
}
