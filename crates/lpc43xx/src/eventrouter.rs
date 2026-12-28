// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Event router (UM10503 ch. 9): wake-up and interrupt combiner for 22 event inputs
//! (Table 80). Each input is detected as LOW/HIGH level or falling/rising edge by HILO/EDGE
//! (Table 84); STATUS holds the detections, ENABLE selects which raise the event-router
//! interrupt (M4 IRQ 42, M0 IRQ 23) and the wake-up output to the PMU/CCUs.
//! A level detection cannot be cleared while the level is present (Table 84 note).

use crate::bus::{lane_read, Access, Peripheral};
use crate::diag::Diag;

/// Event input numbers (Table 80).
pub mod input {
    pub const WAKEUP0: u8 = 0;
    pub const WAKEUP1: u8 = 1;
    pub const WAKEUP2: u8 = 2;
    pub const WAKEUP3: u8 = 3;
    pub const ATIMER: u8 = 4;
    pub const RTC: u8 = 5;
    pub const BOD: u8 = 6;
    pub const WWDT: u8 = 7;
    pub const ETH: u8 = 8;
    pub const USB0: u8 = 9;
    pub const USB1: u8 = 10;
    pub const SDMMC: u8 = 11;
    pub const CAN: u8 = 12;
    pub const TIM2: u8 = 13;
    pub const TIM6: u8 = 14;
    pub const QEI: u8 = 15;
    pub const TIM14: u8 = 16;
    pub const RESET: u8 = 19;
    pub const BOD_RESET: u8 = 20;
    pub const DPD: u8 = 21;
}

/// Implemented inputs: 0-16 and 19-21.
const VALID: u32 = 0x0003_FFFF & !(3 << 17) | (7 << 19);

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct EventRouter {
    hilo: u32,
    edge: u32,
    enable: u32,
    status: u32,
    /// Current level of each input.
    level: u32,
    diag: Diag,
}

impl EventRouter {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(diag: Diag) -> Self {
        // STATUS resets to 0x03FD_FFFF (Table 88); inputs start LOW, so with the default LOW-level
        // detection the implemented bits stay set until reconfigured.
        EventRouter {
            hilo: 0,
            edge: 0,
            enable: 0,
            status: 0x03FD_FFFF,
            level: 0,
            diag,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self) {
        let (l, d) = (self.level, self.diag.clone());
        *self = EventRouter::new(d);
        self.level = l;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Detections that are currently active by level.
    fn level_active(&self) -> u32 {
        let lvl = !self.edge & VALID;
        let hi = self.hilo & self.level;
        let lo = !self.hilo & !self.level;
        lvl & (hi | lo)
    }

    /// An event input changed level.
    // TRLC-LINKS: REQ-SIM-008
    pub fn set_input(&mut self, n: u8, high: bool) {
        let bit = 1u32 << n;
        let old = self.level & bit != 0;
        if high {
            self.level |= bit;
        } else {
            self.level &= !bit;
        }
        if self.edge & bit != 0 && old != high {
            let rising = self.hilo & bit != 0;
            if rising == high {
                self.status |= bit;
            }
        }
        self.status |= self.level_active();
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn status(&self) -> u32 {
        self.status
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Event-router interrupt / wake-up output.
    pub fn irq(&self) -> bool {
        self.status & self.enable != 0
    }
}

impl Peripheral for EventRouter {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        let v = match off & !3 {
            0x000 => self.hilo,
            0x004 => self.edge,
            0xFE0 => self.status,
            0xFE4 => self.enable,
            0xFD8 | 0xFDC | 0xFE8 | 0xFEC => 0,
            _ => {
                self.diag.misuse(
                    a.now,
                    "EVENTROUTER",
                    format!("read of reserved offset {off:#x}"),
                );
                0
            }
        };
        lane_read(v, off & 3, size)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, _size): (u32, u8), value: u32) {
        let v = value & VALID;
        match off & !3 {
            0x000 => self.hilo = v,
            0x004 => self.edge = v,
            0xFD8 => self.enable &= !v,
            0xFDC => self.enable |= v,
            0xFE8 => self.status &= !value,
            0xFEC => self.status |= v,
            _ => {
                self.diag.misuse(
                    a.now,
                    "EVENTROUTER",
                    format!("write to reserved/read-only offset {off:#x}"),
                );
                return;
            }
        }
        // Level detections re-assert at once.
        self.status |= self.level_active();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn edge_and_level_detection() {
        let mut e = EventRouter::new(Diag::new());
        let a = Access::m4(0);
        assert_eq!(e.read(&a, 0xFE0, 4), 0x03FD_FFFF);
        // WAKEUP0 rising edge, RTC high level.
        e.write(&a, (0x000, 4), 1 | (1 << 5));
        e.write(&a, (0x004, 4), 1);
        e.write(&a, (0xFE8, 4), 0xFFFF_FFFF);
        assert_eq!(e.status() & 0x21, 0);
        e.write(&a, (0xFDC, 4), 0x21);
        e.set_input(input::WAKEUP0, true);
        assert!(e.irq());
        e.write(&a, (0xFE8, 4), 1);
        assert!(!e.irq());
        e.set_input(input::RTC, true);
        e.write(&a, (0xFE8, 4), 1 << 5);
        assert!(e.irq(), "high level still present: cannot clear");
        e.set_input(input::RTC, false);
        e.write(&a, (0xFE8, 4), 1 << 5);
        assert!(!e.irq());
    }
}
