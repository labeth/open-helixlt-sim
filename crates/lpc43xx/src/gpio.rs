// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! GPIO ports, pin interrupts (PINT) and group interrupts GINT0/1 (UM10503 ch. 18).
//!
//! Pin levels: a pin muxed to its GPIO function with DIR = 1 is driven by the output register;
//! otherwise the level is what the board drives ([`Gpio::set_input`]) or, if nothing drives
//! it, the pad's pull resistor (SCU EPD/EPUN; repeater mode keeps the last level, no pull
//! floats). The GPIO block sees the pad only through the input buffer: with EZI = 0, or when
//! the pin is muxed to another function, the GPIO input reads 0 (UM10503 Table 188 "input
//! buffer ... must be enabled for receiving"; see docs/open-questions.md).
//!
//! The board learns what the chip drives from [`Gpio::take_changes`]: a change of direction
//! propagates the line level (output -> driven level, input -> released).

use crate::bus::{lane_merge, lane_read, Access};
use crate::diag::Diag;
use crate::pins::{self, PinId, PINS};
use crate::scu::{Pull, Scu};
use sim_core::Ps;

/// What the chip does to a pin: drives it high/low, or releases it (None).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct PinChange {
    pub at: Ps,
    pub pin: PinId,
    pub drive: Option<bool>,
}

#[derive(Default, Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct PinInt {
    pub isel: u32,
    pub ienr: u32,
    pub ienf: u32,
    pub rise: u32,
    pub fall: u32,
    last: u32,
}

impl PinInt {
    // TRLC-LINKS: REQ-SIM-008
    /// IST write: edge pins clear both detections; level pins invert the active level.
    fn write_ist(&mut self, v: u32) {
        let edge = v & !self.isel;
        let level = v & self.isel;
        self.rise &= !edge;
        self.fall &= !edge;
        self.ienf ^= level;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// IST: bit n = interrupt n requested (Table 252).
    pub fn ist(&self) -> u32 {
        let edge = (self.rise & self.ienr) | (self.fall & self.ienf);
        let level = self.ienr & !(self.last ^ self.ienf);
        ((edge & !self.isel) | (level & self.isel)) & 0xFF
    }
}

type PintRead = (u32, fn(&PinInt) -> u32);
type PintWrite = (u32, fn(&mut PinInt, u32));

/// PINT registers (Tables 243-252); the set/clear registers are write-only (read 0).
const PINT_READ: [PintRead; 10] = [
    (0x00, |p| p.isel),
    (0x04, |p| p.ienr),
    (0x10, |p| p.ienf),
    (0x1C, |p| p.rise),
    (0x20, |p| p.fall),
    (0x24, PinInt::ist),
    (0x08, |_| 0),
    (0x0C, |_| 0),
    (0x14, |_| 0),
    (0x18, |_| 0),
];

/// PINT writes; RISE/FALL: write 1 clears the edge detection (Tables 250, 251).
const PINT_WRITE: [PintWrite; 10] = [
    (0x00, |p, v| p.isel = v),
    (0x04, |p, v| p.ienr = v),
    (0x08, |p, v| p.ienr |= v),
    (0x0C, |p, v| p.ienr &= !v),
    (0x10, |p, v| p.ienf = v),
    (0x14, |p, v| p.ienf |= v),
    (0x18, |p, v| p.ienf &= !v),
    (0x1C, |p, v| p.rise &= !v),
    (0x20, |p, v| p.fall &= !v),
    (0x24, PinInt::write_ist),
];

// TRLC-LINKS: REQ-SIM-008
/// Register group (DIR, MASK, PIN, MPIN, SET, CLR, NOT) and port of a port-block offset in
/// 0x2000..=0x231F; None for the reserved words above port 7.
fn port_group(off: u32) -> Option<(u32, usize)> {
    let grp = (off - 0x2000) / 0x80;
    let port = (((off - 0x2000) % 0x80) / 4) as usize;
    (port < 8).then_some((grp, port))
}

// TRLC-LINKS: REQ-SIM-008
/// SET (4), CLR (5) or NOT (6) applied to an output register.
fn set_clr_not(grp: u32, out: u32, v: u32) -> u32 {
    match grp {
        4 => out | v,
        5 => out & !v,
        _ => out ^ v,
    }
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct GroupInt {
    pub ctrl: u32,
    pub pol: [u32; 8],
    pub ena: [u32; 8],
    raw: bool,
}

impl Default for GroupInt {
    // TRLC-LINKS: REQ-SIM-008
    fn default() -> Self {
        // PORT_POL reset value is 1 for every bit (Table 254), PORT_ENA 0.
        GroupInt {
            ctrl: 0,
            pol: [0xFFFF_FFFF; 8],
            ena: [0; 8],
            raw: false,
        }
    }
}

impl GroupInt {
    // TRLC-LINKS: REQ-SIM-008
    fn eval(&mut self, inputs: &[u32; 8]) {
        let comb_and = self.ctrl & 2 != 0;
        let mut any = false;
        let mut all = true;
        let mut enabled = false;
        for ((inp, pol), ena) in inputs.iter().zip(&self.pol).zip(&self.ena) {
            let act = !(inp ^ pol) & ena;
            enabled |= *ena != 0;
            any |= act != 0;
            all &= act == *ena;
        }
        let raw = if comb_and { enabled && all } else { any };
        let level = self.ctrl & 4 != 0;
        if raw && (level || !self.raw) {
            self.ctrl |= 1;
        }
        self.raw = raw;
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        self.ctrl & 1 != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    /// CTRL / PORT_POL / PORT_ENA write; false for a reserved offset.
    fn write(&mut self, (off, size): (u32, u8), value: u32) -> bool {
        let o = off & !3;
        match o {
            0x000 => {
                let v = lane_merge(self.ctrl, (off, size), value);
                // INT: write 1 to clear (Table 253).
                let int = if v & 1 != 0 { 0 } else { self.ctrl & 1 };
                self.ctrl = (v & 6) | int;
            }
            0x020..=0x03C => {
                let i = ((o - 0x20) / 4) as usize;
                self.pol[i] = lane_merge(self.pol[i], (off, size), value);
            }
            0x040..=0x05C => {
                let i = ((o - 0x40) / 4) as usize;
                self.ena[i] = lane_merge(self.ena[i], (off, size), value);
            }
            _ => return false,
        }
        true
    }
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Gpio {
    pub out: [u32; 8],
    pub dir: [u32; 8],
    pub mask: [u32; 8],
    /// External drive per pin (board side).
    ext: Vec<Option<bool>>,
    /// Last resolved pad level (for repeater mode and change reports).
    level: Vec<Option<bool>>,
    /// What the chip drove last reported.
    drive: Vec<Option<bool>>,
    changes: Vec<PinChange>,
    pub pint: PinInt,
    pub gint: [GroupInt; 2],
    seen_scu: u64,
    /// Bumped by every refresh (consumers of pad levels can skip work when unchanged).
    pub gen: u64,
    diag: Diag,
}

impl Gpio {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(diag: Diag) -> Self {
        let n = PINS.len();
        Gpio {
            out: [0; 8],
            dir: [0; 8],
            mask: [0; 8],
            ext: vec![None; n],
            level: vec![None; n],
            drive: vec![None; n],
            changes: vec![],
            pint: PinInt::default(),
            gint: [GroupInt::default(), GroupInt::default()],
            seen_scu: u64::MAX,
            gen: 0,
            diag,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// GPIO_RST: port registers to reset values (all 0).
    pub fn reset(&mut self, now: Ps, scu: &Scu) {
        self.out = [0; 8];
        self.dir = [0; 8];
        self.mask = [0; 8];
        self.pint = PinInt::default();
        self.gint = [GroupInt::default(), GroupInt::default()];
        self.refresh(now, scu);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// The level the chip drives on a pin (None = not driving).
    pub fn chip_drive(&self, scu: &Scu, id: PinId) -> Option<bool> {
        let loc = pins::gpio_of(id)?;
        if scu.mode(id) != loc.mode {
            return None;
        }
        let (p, b) = (loc.port as usize, loc.bit);
        if self.dir[p] >> b & 1 != 0 {
            Some(self.out[p] >> b & 1 != 0)
        } else {
            None
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// Resolved pad level: chip drive, else board drive, else pull.
    pub fn pad_level(&self, scu: &Scu, id: PinId) -> Option<bool> {
        if let Some(v) = self.chip_drive(scu, id) {
            return Some(v);
        }
        if let Some(v) = self.ext[id as usize] {
            return Some(v);
        }
        match scu.pull(id) {
            Pull::Up => Some(true),
            Pull::Down => Some(false),
            Pull::Repeater => self.level[id as usize],
            Pull::None => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The GPIO block's input value for a pin (through the input buffer and the mux).
    fn gpio_in(&self, scu: &Scu, id: PinId) -> bool {
        let Some(loc) = pins::gpio_of(id) else {
            return false;
        };
        scu.mode(id) == loc.mode && scu.input_enabled(id) && self.level[id as usize] == Some(true)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Value of a port's PIN register.
    pub fn port_in(&self, scu: &Scu, port: usize) -> u32 {
        (0..32u8)
            .filter(|&b| self.gpio_in_at(scu, (port as u8, b)))
            .fold(0, |v, b| v | 1 << b)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The GPIO input of port/bit (false where no pin carries it).
    fn gpio_in_at(&self, scu: &Scu, (port, bit): (u8, u8)) -> bool {
        pins::pin_of_gpio(port, bit).is_some_and(|id| self.gpio_in(scu, id))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// Board drives (or releases) a pin.
    pub fn set_input(&mut self, (now, scu): (Ps, &Scu), id: PinId, level: Option<bool>) {
        self.ext[id as usize] = level;
        self.refresh(now, scu);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// Changes of the chip's drive on pins since the last call.
    pub fn take_changes(&mut self) -> Vec<PinChange> {
        std::mem::take(&mut self.changes)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Re-evaluate pad levels, chip drive and interrupt inputs (after any GPIO, SCU or input
    /// change).
    pub fn refresh(&mut self, now: Ps, scu: &Scu) {
        self.seen_scu = scu.generation;
        self.gen += 1;
        self.update_pads(now, scu);
        // Pin interrupts: inputs selected by PINTSEL (UM10503 §18.6.4.1).
        let now_bits = (0..8)
            .filter(|&n| self.gpio_in_at(scu, scu.pint_select(n)))
            .fold(0u32, |v, n| v | 1 << n);
        let p = &mut self.pint;
        p.rise |= now_bits & !p.last;
        p.fall |= !now_bits & p.last & 0xFF;
        p.last = now_bits;
        let inputs: [u32; 8] = std::array::from_fn(|port| self.port_in(scu, port));
        for g in self.gint.iter_mut() {
            g.eval(&inputs);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// Chip drive (reporting changes) and resolved level of every pad.
    fn update_pads(&mut self, now: Ps, scu: &Scu) {
        for i in 0..PINS.len() {
            let id = i as PinId;
            let d = self.chip_drive(scu, id);
            if d != self.drive[i] {
                self.drive[i] = d;
                self.changes.push(PinChange {
                    at: now,
                    pin: id,
                    drive: d,
                });
            }
            self.level[i] = self.pad_level(scu, id);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Refresh only if the SCU changed since the last evaluation.
    pub fn sync_scu(&mut self, now: Ps, scu: &Scu) {
        if self.seen_scu != scu.generation {
            self.refresh(now, scu);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn pint_irq(&self, n: usize) -> bool {
        self.pint.ist() >> n & 1 != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn gint_irq(&self, n: usize) -> bool {
        self.gint[n].irq()
    }

    // --- register blocks; each needs the SCU for pin state ---

    // TRLC-LINKS: REQ-SIM-008
    /// GPIO port block (base 0x400F 4000, Table 242).
    pub fn port_read(&mut self, (a, scu): (&Access, &Scu), off: u32, size: u8) -> u32 {
        self.sync_scu(a.now, scu);
        let v = match off {
            // Byte pin registers B0..B255: one byte per pin (Table 256).
            0x0000..=0x00FF => return self.pin_bit(scu, off),
            // Word pin registers W0..W255: 0 or 0xFFFF_FFFF (Table 257).
            0x1000..=0x13FF => Some(self.pin_bit(scu, (off - 0x1000) / 4).wrapping_neg()),
            0x2000..=0x231F => self.port_group_read(scu, off),
            _ => None,
        };
        let Some(v) = v else {
            self.diag
                .misuse(a.now, "GPIO", format!("read of reserved offset {off:#x}"));
            return 0;
        };
        lane_read(v, off, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// GPIO input of pin number n (port n / 32, bit n % 32) as 0 or 1.
    fn pin_bit(&self, scu: &Scu, n: u32) -> u32 {
        (self.port_in(scu, (n / 32) as usize) >> (n % 32)) & 1
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DIR/MASK/PIN/MPIN/SET reads (Tables 258-262); CLR and NOT are write-only (read 0).
    fn port_group_read(&self, scu: &Scu, off: u32) -> Option<u32> {
        let (grp, port) = port_group(off)?;
        Some(match grp {
            2 => self.port_in(scu, port),
            3 => self.port_in(scu, port) & !self.mask[port],
            0 => self.dir[port],
            1 => self.mask[port],
            // SET reads the output register (Table 262).
            4 => self.out[port],
            _ => 0,
        })
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn port_write(&mut self, (a, scu): (&Access, &Scu), (off, size): (u32, u8), value: u32) {
        let ok = match off {
            // A byte pin write sets the output from bit 0 (Table 256).
            0x0000..=0x00FF => self.set_out_bit(off, value & 1),
            // Word pin: any non-zero value sets the output (Table 257).
            0x1000..=0x13FF => self.set_out_bit((off - 0x1000) / 4, (value != 0) as u32),
            0x2000..=0x231F => self.port_group_write((off, size), value),
            _ => false,
        };
        if !ok {
            self.diag
                .misuse(a.now, "GPIO", format!("write to reserved offset {off:#x}"));
            return;
        }
        self.refresh(a.now, scu);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Output bit of pin number n (port n / 32, bit n % 32) set to `v` (0 or 1).
    fn set_out_bit(&mut self, n: u32, v: u32) -> bool {
        let (port, bit) = ((n / 32) as usize, n % 32);
        self.out[port] = (self.out[port] & !(1 << bit)) | (v << bit);
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DIR/MASK/PIN/MPIN/SET/CLR/NOT writes (Tables 258-264); false for a reserved offset.
    fn port_group_write(&mut self, os: (u32, u8), value: u32) -> bool {
        let Some((grp, port)) = port_group(os.0) else {
            return false;
        };
        let v = lane_merge(0, os, value);
        match grp {
            0..=2 => {
                let r = self.port_reg_mut(grp, port);
                *r = lane_merge(*r, os, value);
            }
            3 => {
                let m = !self.mask[port] & lane_merge(0, os, 0xFFFF_FFFF);
                self.out[port] = (self.out[port] & !m) | (v & m);
            }
            4..=6 => self.out[port] = set_clr_not(grp, self.out[port], v),
            _ => return false,
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DIR, MASK or PIN (the output register) of a port.
    fn port_reg_mut(&mut self, grp: u32, port: usize) -> &mut u32 {
        match grp {
            0 => &mut self.dir[port],
            1 => &mut self.mask[port],
            _ => &mut self.out[port],
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Pin interrupt block (base 0x4008 7000, Table 239).
    pub fn pint_read(&mut self, (a, scu): (&Access, &Scu), off: u32, size: u8) -> u32 {
        self.sync_scu(a.now, scu);
        let o = off & !3;
        let v = match PINT_READ.iter().find(|e| e.0 == o) {
            Some(e) => (e.1)(&self.pint),
            None => {
                self.diag
                    .misuse(a.now, "PINT", format!("read of reserved offset {off:#x}"));
                0
            }
        };
        lane_read(v, off, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn pint_write(&mut self, (a, scu): (&Access, &Scu), (off, size): (u32, u8), value: u32) {
        self.sync_scu(a.now, scu);
        let v = lane_merge(0, (off, size), value) & 0xFF;
        let o = off & !3;
        match PINT_WRITE.iter().find(|e| e.0 == o) {
            Some(e) => (e.1)(&mut self.pint, v),
            None => self
                .diag
                .misuse(a.now, "PINT", format!("write to reserved offset {off:#x}")),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Group interrupt block n (base 0x4008 8000 / 0x4008 9000, Tables 240, 241).
    pub fn gint_read(
        &mut self,
        (a, scu): (&Access, &Scu),
        n: usize,
        (off, size): (u32, u8),
    ) -> u32 {
        self.sync_scu(a.now, scu);
        let g = &self.gint[n];
        let v = match off & !3 {
            0x000 => g.ctrl,
            0x020..=0x03C => g.pol[((off - 0x20) / 4) as usize],
            0x040..=0x05C => g.ena[((off - 0x40) / 4) as usize],
            _ => {
                self.diag
                    .misuse(a.now, "GINT", format!("read of reserved offset {off:#x}"));
                0
            }
        };
        lane_read(v, off, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn gint_write(
        &mut self,
        (a, scu): (&Access, &Scu),
        (n, off, size): (usize, u32, u8),
        value: u32,
    ) {
        if !self.gint[n].write((off, size), value) {
            self.diag
                .misuse(a.now, "GINT", format!("write to reserved offset {off:#x}"));
            return;
        }
        // Re-evaluating after a configuration change: an edge-triggered group must not see
        // a "new" edge from a condition that was already true, so keep raw history.
        self.refresh(a.now, scu);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::Peripheral;

    fn setup() -> (Scu, Gpio) {
        let d = Diag::new();
        d.set_strict(true);
        (Scu::new(d.clone()), Gpio::new(d))
    }
    fn p(name: &str) -> PinId {
        pins::pin(name).unwrap()
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn output_and_direction_propagate() {
        let (mut scu, mut g) = setup();
        let a = Access::m4(10);
        let led = p("P2_9"); // GPIO1[10], MODE 0
        g.refresh(0, &scu);
        g.take_changes();
        g.port_write((&a, &scu), (0x2200 + 4, 4), 1 << 10); // SET1
        assert!(
            g.take_changes().is_empty(),
            "still an input: nothing driven"
        );
        g.port_write((&a, &scu), (0x2004, 4), 1 << 10); // DIR1
        assert_eq!(
            g.take_changes(),
            vec![PinChange {
                at: 10,
                pin: led,
                drive: Some(true)
            }]
        );
        g.port_write((&a, &scu), (0x2284, 4), 1 << 10); // CLR1
        assert_eq!(g.take_changes()[0].drive, Some(false));
        g.port_write((&a, &scu), (0x2004, 4), 0);
        assert_eq!(g.take_changes()[0].drive, None);
        // Muxing the pin away from GPIO releases it as well.
        g.port_write((&a, &scu), (0x2004, 4), 1 << 10);
        g.take_changes();
        let off = pins::def(led).scu_off as u32;
        scu.write(&a, (off, 4), 1);
        g.sync_scu(20, &scu);
        assert_eq!(g.take_changes()[0].drive, None);
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn input_needs_ezi_and_pulls() {
        let (mut scu, mut g) = setup();
        let a = Access::m4(0);
        let pin = p("P0_0"); // GPIO0[0]
        let off = pins::def(pin).scu_off as u32;
        g.refresh(0, &scu);
        // Pull-up at reset, but the input buffer is off: reads 0.
        assert_eq!(g.port_read((&a, &scu), 0x2100, 4) & 1, 0);
        scu.write(&a, (off, 4), 1 << 6); // EZI
        assert_eq!(g.port_read((&a, &scu), 0x2100, 4) & 1, 1);
        g.set_input((0, &scu), pin, Some(false));
        assert_eq!(g.port_read((&a, &scu), 0x0000, 1), 0);
        assert_eq!(g.port_read((&a, &scu), 0x1000, 4), 0);
        g.set_input((0, &scu), pin, None);
        assert_eq!(g.port_read((&a, &scu), 0x1000, 4), 0xFFFF_FFFF);
        // Pull-down only (EPD = 1, EPUN = 1).
        scu.write(&a, (off, 4), (1 << 6) | (1 << 4) | (1 << 3));
        assert_eq!(g.port_read((&a, &scu), 0x2100, 4) & 1, 0);
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn masked_port_and_toggle() {
        let (scu, mut g) = setup();
        let a = Access::m4(0);
        g.port_write((&a, &scu), (0x2080, 4), 0xFFFF_FF00); // MASK0
        g.port_write((&a, &scu), (0x2180, 4), 0x1234_5678); // MPIN0
        assert_eq!(g.out[0], 0x78);
        g.port_write((&a, &scu), (0x2300, 4), 0x0F); // NOT0
        assert_eq!(g.out[0], 0x77);
        assert_eq!(g.port_read((&a, &scu), 0x2200, 4), 0x77);
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn pin_interrupt_edges_and_levels() {
        let (mut scu, mut g) = setup();
        let a = Access::m4(0);
        let pin = p("P1_1"); // GPIO0[8]
        scu.write(&a, (pins::def(pin).scu_off as u32, 4), (1 << 6) | (1 << 4)); // EZI, no pull
        scu.write(&a, (0xE00, 4), 8); // PINTSEL0: INT0 = port 0 pin 8
        g.set_input((0, &scu), pin, Some(false));
        g.pint_write((&a, &scu), (0x08, 4), 1); // SIENR: rising
        g.set_input((0, &scu), pin, Some(true));
        assert!(g.pint_irq(0));
        g.pint_write((&a, &scu), (0x24, 4), 1); // IST clears the edge
        assert!(!g.pint_irq(0));
        // Level mode, high-active.
        g.pint_write((&a, &scu), (0x00, 4), 1);
        g.pint_write((&a, &scu), (0x14, 4), 1);
        assert!(g.pint_irq(0));
        g.pint_write((&a, &scu), (0x24, 4), 1); // invert active level -> low-active
        assert!(!g.pint_irq(0));
        g.set_input((0, &scu), pin, Some(false));
        assert!(g.pint_irq(0));
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn group_interrupt_or_and() {
        let (mut scu, mut g) = setup();
        let a = Access::m4(0);
        for n in ["P0_0", "P0_1"] {
            scu.write(&a, (pins::def(p(n)).scu_off as u32, 4), 1 << 6);
        }
        g.refresh(0, &scu);
        // Pull-ups -> both high. Active-low on bits 0,1.
        g.gint_write((&a, &scu), (0, 0x020, 4), !3);
        g.gint_write((&a, &scu), (0, 0x040, 4), 3);
        assert!(!g.gint_irq(0));
        g.set_input((0, &scu), p("P0_0"), Some(false));
        assert!(g.gint_irq(0), "OR, edge");
        g.gint_write((&a, &scu), (0, 0x000, 4), 1 | 2); // clear INT, AND mode
        assert!(!g.gint_irq(0));
        g.set_input((0, &scu), p("P0_1"), Some(false));
        assert!(g.gint_irq(0), "AND: both active");
    }
}
