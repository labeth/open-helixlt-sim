// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! System Control Unit: pin configuration (UM10503 ch. 16).
//!
//! Holds the SFS registers of every pin, SFSUSB, SFSI2C0, ENAIO0..2, EMCDELAYCLK, SDDELAY and
//! PINTSEL0/1 (the GPIO pin interrupt selection, Tables 201/202). The electrical meaning
//! (pull-up, pull-down, repeater, input buffer) is evaluated by the GPIO model through the
//! accessors here.

use crate::bus::{lane_merge, lane_read, Access, Peripheral};
use crate::diag::Diag;
use crate::pins::{self, PinId, PINS};

/// Resistor configuration of a pad (EPD/EPUN, Table 188).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Pull {
    Up,
    Down,
    /// Both enabled: the pad keeps its last driven level (bus keeper).
    Repeater,
    None,
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Scu {
    sfs: Vec<u32>,
    pub sfsusb: u32,
    pub sfsi2c0: u32,
    pub enaio: [u32; 3],
    pub emcdelayclk: u32,
    pub sddelay: u32,
    pub pintsel: [u32; 2],
    /// Pins whose SFS register the software has written.
    written: Vec<bool>,
    /// Bumped by every write, so dependants (GPIO levels) know to re-evaluate.
    pub generation: u64,
    diag: Diag,
}

impl Scu {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(diag: Diag) -> Self {
        let mut s = Scu {
            sfs: vec![0; PINS.len()],
            sfsusb: 0,
            sfsi2c0: 0,
            enaio: [0; 3],
            emcdelayclk: 0,
            sddelay: 0,
            pintsel: [0; 2],
            written: vec![false; PINS.len()],
            generation: 0,
            diag,
        };
        s.reset();
        s
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Reset values: all SFS 0 (MODE 0, pull-up on, input buffer off), SFSUSB.USB_ESEA = 1
    /// (Tables 187, 191).
    pub fn reset(&mut self) {
        self.sfs.iter_mut().for_each(|v| *v = 0);
        self.written.fill(false);
        self.sfsusb = 0x02;
        self.sfsi2c0 = 0;
        self.enaio = [0; 3];
        self.emcdelayclk = 0;
        self.sddelay = 0;
        self.pintsel = [0; 2];
        self.generation += 1;
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn sfs(&self, id: PinId) -> u32 {
        self.sfs[id as usize]
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn set_sfs(&mut self, id: PinId, v: u32) {
        self.sfs[id as usize] = v;
        self.generation += 1;
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn mode(&self, id: PinId) -> u8 {
        (self.sfs[id as usize] & 7) as u8
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Name of the signal the pin is muxed to.
    pub fn function(&self, id: PinId) -> &'static str {
        pins::def(id).funcs[self.mode(id) as usize]
    }
    // TRLC-LINKS: REQ-SIM-110
    /// The software has written the pin's SFS register.
    pub fn written(&self, id: PinId) -> bool {
        self.written[id as usize]
    }
    // TRLC-LINKS: REQ-SIM-008
    /// EZI: input buffer enabled.
    pub fn input_enabled(&self, id: PinId) -> bool {
        self.sfs[id as usize] & (1 << 6) != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn pull(&self, id: PinId) -> Pull {
        let v = self.sfs[id as usize];
        let pd = v & (1 << 3) != 0;
        let pu = v & (1 << 4) == 0; // EPUN: 0 = pull-up enabled
        match (pu, pd) {
            (true, true) => Pull::Repeater,
            (true, false) => Pull::Up,
            (false, true) => Pull::Down,
            (false, false) => Pull::None,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Pin interrupt n's GPIO selection (port, bit), PINTSEL0/1 (Tables 201, 202).
    pub fn pint_select(&self, n: usize) -> (u8, u8) {
        let b = (self.pintsel[n / 4] >> (8 * (n % 4))) & 0xFF;
        (((b >> 5) & 7) as u8, (b & 0x1F) as u8)
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Find all pins muxed to a signal (e.g. "U0_TXD"), for wiring checks.
    pub fn pins_with_function(&self, func: &str) -> Vec<PinId> {
        (0..PINS.len() as PinId)
            .filter(|&i| self.function(i) == func)
            .collect()
    }
    // TRLC-LINKS: REQ-SIM-008
    fn sfs_mask(id: PinId) -> u32 {
        if pins::is_high_drive(pins::def(id).name) {
            0x3DF
        } else {
            0xFF
        }
    }
}

// TRLC-LINKS: REQ-SIM-008
impl Peripheral for Scu {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        let o = off & !3;
        let v = if let Some(id) = pins::by_scu_offset(o as u16) {
            self.sfs[id as usize]
        } else if let Some(r) = OTHER.iter().find(|r| r.0 == o) {
            *(r.1)(self)
        } else {
            self.diag
                .misuse(a.now, "SCU", format!("read of reserved offset {off:#x}"));
            0
        };
        lane_read(v, off, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, size): (u32, u8), value: u32) {
        let o = off & !3;
        self.generation += 1;
        if let Some(id) = pins::by_scu_offset(o as u16) {
            let v = lane_merge(self.sfs[id as usize], (off, size), value);
            self.write_sfs(a, id, v);
        } else if let Some(r) = OTHER.iter().find(|r| r.0 == o) {
            let f = (r.1)(self);
            *f = lane_merge(*f, (off, size), value);
        } else {
            self.diag
                .misuse(a.now, "SCU", format!("write to reserved offset {off:#x}"));
        }
    }
}

/// The SCU registers other than the pin SFS registers: offset, field.
type OtherReg = (u32, fn(&mut Scu) -> &mut u32);
const OTHER: [OtherReg; 9] = [
    (0xC80, |s| &mut s.sfsusb),
    (0xC84, |s| &mut s.sfsi2c0),
    (0xC88, |s| &mut s.enaio[0]),
    (0xC8C, |s| &mut s.enaio[1]),
    (0xC90, |s| &mut s.enaio[2]),
    (0xD00, |s| &mut s.emcdelayclk),
    (0xD80, |s| &mut s.sddelay),
    (0xE00, |s| &mut s.pintsel[0]),
    (0xE04, |s| &mut s.pintsel[1]),
];

impl Scu {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// Write the merged value `v` to the SFS register of pin `id`, reporting reserved bits and
    /// reserved functions.
    fn write_sfs(&mut self, a: &Access, id: PinId, v: u32) {
        let m = Self::sfs_mask(id);
        if v & !m != 0 {
            self.diag.misuse(
                a.now,
                "SCU",
                format!("SFS {}: reserved bits {:#x}", pins::def(id).name, v & !m),
            );
        }
        self.sfs[id as usize] = v & m;
        self.written[id as usize] = true;
        // MODE 0 on a pin whose function 0 is reserved is the reset value (software often
        // writes it while setting pulls): only other reserved modes are reported.
        if v & 7 != 0 && pins::def(id).funcs[(v & 7) as usize] == "R" {
            self.diag.misuse(
                a.now,
                "SCU",
                format!(
                    "{}: MODE {} is a reserved function",
                    pins::def(id).name,
                    v & 7
                ),
            );
        }
    }
}
