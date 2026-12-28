// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! IOCON pin configuration (UM10562 / UM10470 chapter 7).
//!
//! One 32-bit register per pin at 0x4002_C000 + 4·(32·port + pin). The meaning of the bits
//! depends on the pin type:
//!
//! | type | bits (UM10562 Tables 82, 84, 86, 88, 90; UM10470 same numbers) |
//! |---|---|
//! | D | FUNC 2:0, MODE 4:3, HYS 5, INV 6, (8:7 reserved), SLEW 9, OD 10 |
//! | A | FUNC, MODE, (5 reserved), INV 6, ADMODE 7 (0 = analog), FILTER 8 (0 = 10 ns filter on), OD 10, DACEN 16 (P0.26) |
//! | U | FUNC only |
//! | I | FUNC, INV 6, HS 8, HIDRIVE 9 (P5.2/P5.3 only) |
//! | W | as D plus ADMODE 7 (LPC407x) or "must be 1" (UM10470 Table 90), FILTER 8 |
//!
//! MODE: 00 no pull, 01 pull-down, 10 pull-up, 11 repeater (§7.3.2).
//!
//! The family difference that matters for the Helix LT panel is P1.14/P1.16/P1.17: type W on
//! LPC407x/8x (UM10562 Table 77), where bit 7 = 0 selects analog mode and the digital input is
//! disconnected (§7.3.5, §8.5.1.3 "the pin value read in the PINx register is not valid").
//! UM10470 contradicts itself for these pins: Table 77 lists them as type D, §7.4.1.5 lists them
//! as type W whose bit 7 "must be set to 1 for normal operation". See [`IoconOptions`].

use crate::bus::{lane_merge, lane_read};
use crate::diag::Diag;
use crate::part::Family;
use crate::pintab::{PINS_LPC17XX, PINS_LPC40XX};
use sim_core::Ps;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum PinType {
    D,
    A,
    U,
    I,
    W,
}

#[derive(Clone, Copy, Debug)]
pub struct PinInfo {
    pub port: u8,
    pub pin: u8,
    pub ty: PinType,
    /// Reset value as printed in Tables 76-81.
    pub reset: u32,
    /// Function of FUNC = 1..7 (`func[f - 1]`); "" = reserved.
    pub func: [&'static str; 7],
}

/// What the digital input reads while a pin is in analog mode. UM10562 §8.5.1.3 only says the
/// value "is not valid"; the model needs a value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum AnalogRead {
    Zero,
    One,
    /// Read the pin level as if digital.
    PinLevel,
}

#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct IoconOptions {
    /// LPC177x/8x: treat P1.5-7, P1.14, P1.16, P1.17 as type W with bit 7 required to be 1
    /// (UM10470 §7.4.1.5) instead of type D (UM10470 Table 77). Default false (Table 77, which
    /// matches the reset value 0x030 and the data sheet's plain digital pad description).
    pub lpc17xx_w_pins: bool,
    /// LPC407x/8x type W pins on port 1: reset value with ADMODE = 1 (0x0B0, Table 90 bit
    /// reset value) instead of 0x030 (Table 77). Default true.
    pub w_reset_admode_digital: bool,
    /// Digital input value of a pin in analog mode (or a W pin with bit 7 = 0).
    pub analog_read: AnalogRead,
}

impl Default for IoconOptions {
    // TRLC-LINKS: REQ-SIM-008
    fn default() -> Self {
        IoconOptions {
            lpc17xx_w_pins: false,
            w_reset_admode_digital: true,
            analog_read: AnalogRead::Zero,
        }
    }
}

// TRLC-LINKS: REQ-SIM-008
/// Number of pins per port actually present on the die (port 5 has pins 0..4).
pub fn pins_in_port(port: u8) -> u8 {
    if port == 5 {
        5
    } else {
        32
    }
}

// TRLC-LINKS: REQ-SIM-008
pub fn valid_pin(port: u8, pin: u8) -> bool {
    port < 6 && pin < pins_in_port(port)
}

/// Pull resistor setting of a pin (§7.3.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Pull {
    None,
    Down,
    Up,
    Repeater,
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Iocon {
    family: Family,
    pub opts: IoconOptions,
    regs: [[u32; 32]; 6],
    #[cfg_attr(feature = "snapshot", serde(with = "info_ser"))]
    info: [[Option<&'static PinInfo>; 32]; 6],
    /// Effective type (after the UM10470 W/D option).
    ty: [[PinType; 32]; 6],
}

impl Iocon {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(family: Family, opts: IoconOptions) -> Self {
        let table: &'static [PinInfo] = match family {
            Family::Lpc17xx => &PINS_LPC17XX,
            Family::Lpc40xx => &PINS_LPC40XX,
        };
        let mut info = [[None; 32]; 6];
        let mut ty = [[PinType::D; 32]; 6];
        for p in table {
            info[p.port as usize][p.pin as usize] = Some(p);
            ty[p.port as usize][p.pin as usize] = p.ty;
        }
        if family == Family::Lpc17xx && opts.lpc17xx_w_pins {
            for (port, pin) in [(1, 5), (1, 6), (1, 7), (1, 14), (1, 16), (1, 17)] {
                ty[port][pin] = PinType::W;
            }
        }
        let mut s = Iocon {
            family,
            opts,
            regs: [[0; 32]; 6],
            info,
            ty,
        };
        s.reset();
        s
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self) {
        for port in 0..6u8 {
            for pin in 0..pins_in_port(port) {
                self.regs[port as usize][pin as usize] = self.reset_value(port, pin);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn reset_value(&self, port: u8, pin: u8) -> u32 {
        let Some(i) = self.info[port as usize][pin as usize] else {
            return 0;
        };
        let ty = self.ty[port as usize][pin as usize];
        match (self.family, ty) {
            // UM10562 Table 77 says 0x030 for P1.5-7/14/16/17, Table 90 says ADMODE resets to 1.
            (Family::Lpc40xx, PinType::W) if port == 1 && self.opts.w_reset_admode_digital => {
                i.reset | 0x80
            }
            // UM10470 §7.4.1.5: bit 7 resets to 1 on type W pins.
            (Family::Lpc17xx, PinType::W) => i.reset | 0x80,
            _ => i.reset,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn pin_type(&self, port: u8, pin: u8) -> PinType {
        self.ty[port as usize][pin as usize]
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn info(&self, port: u8, pin: u8) -> Option<&'static PinInfo> {
        self.info[port as usize][pin as usize]
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Implemented (read/write) bits of a pin's register.
    fn mask(&self, port: u8, pin: u8) -> u32 {
        match self.ty[port as usize][pin as usize] {
            PinType::D => 0x67F,
            PinType::A => {
                if (port, pin) == (0, 26) {
                    0x10_5DF
                } else {
                    0x05DF
                }
            }
            PinType::U => 0x7,
            PinType::I => {
                if port == 5 {
                    0x347
                } else {
                    0x147
                }
            }
            PinType::W => 0x7FF,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn value(&self, port: u8, pin: u8) -> u32 {
        self.regs[port as usize][pin as usize]
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn func(&self, port: u8, pin: u8) -> u8 {
        (self.value(port, pin) & 7) as u8
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Name of the selected function, "GPIO" for FUNC 0, "" for a reserved FUNC value.
    pub fn func_name(&self, port: u8, pin: u8) -> &'static str {
        self.func_name_at(port, pin, self.func(port, pin).into())
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Name of function `f` of a pin, "GPIO" for FUNC 0, "" for a reserved FUNC value.
    pub fn func_name_at(&self, port: u8, pin: u8, f: u16) -> &'static str {
        if f == 0 {
            return "GPIO";
        }
        self.info(port, pin)
            .map(|i| i.func[usize::from(f) - 1])
            .unwrap_or("")
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn pull(&self, port: u8, pin: u8) -> Pull {
        match self.ty[port as usize][pin as usize] {
            PinType::U | PinType::I => Pull::None,
            _ => match (self.value(port, pin) >> 3) & 3 {
                0 => Pull::None,
                1 => Pull::Down,
                2 => Pull::Up,
                _ => Pull::Repeater,
            },
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn inverted(&self, port: u8, pin: u8) -> bool {
        self.pin_type(port, pin) != PinType::U && self.value(port, pin) & 0x40 != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn open_drain(&self, port: u8, pin: u8) -> bool {
        match self.pin_type(port, pin) {
            // §7.3.8: the I2C pads stay open-drain for any function.
            PinType::I => true,
            PinType::U => false,
            _ => self.value(port, pin) & 0x400 != 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Digital input disconnected: type A with ADMODE = 0, LPC407x type W with ADMODE = 0, or
    /// (option) a UM10470 type W pin whose "must be 1" bit 7 is 0.
    pub fn analog_mode(&self, port: u8, pin: u8) -> bool {
        match self.pin_type(port, pin) {
            PinType::A | PinType::W => self.value(port, pin) & 0x80 == 0,
            _ => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The (port, pin) register at offset `off`, if that pin exists on the part.
    fn decode(&self, off: u32) -> Option<(u8, u8)> {
        let idx = (off >> 2) as usize;
        let (port, pin) = ((idx / 32) as u8, (idx % 32) as u8);
        if !valid_pin(port, pin) || self.info(port, pin).is_none() {
            return None;
        }
        Some((port, pin))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Register read at offset `off` from the IOCON base.
    pub fn read(&self, off: u32, size: u8) -> Option<u32> {
        let (port, pin) = self.decode(off)?;
        Some(lane_read(self.value(port, pin), off, size))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Register write; returns the pin written, or None for an undecoded offset.
    pub fn write(
        &mut self,
        (now, diag): (Ps, &mut Diag),
        (off, size): (u32, u8),
        value: u32,
    ) -> Option<(u8, u8)> {
        let (port, pin) = self.decode(off)?;
        let v = lane_merge(self.value(port, pin), (off, size), value);
        self.warn_reserved((now, &mut *diag), (port, pin), v);
        let nv = v & self.mask(port, pin);
        self.regs[port as usize][pin as usize] = nv;
        self.warn_func((now, &mut *diag), (port, pin), nv);
        self.warn_wpin((now, diag), (port, pin), nv);
        Some((port, pin))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// Reserved bits set in a written value are reported (and dropped by the caller).
    fn warn_reserved(&self, (now, diag): (Ps, &mut Diag), (port, pin): (u8, u8), v: u32) {
        let m = self.mask(port, pin);
        if v & !m != 0 {
            diag.warn(now, &format!("iocon.reserved.P{port}.{pin}"),
                format!(
                    "IOCON P{port}.{pin} (type {:?}) written 0x{v:X}: reserved bits 0x{:X} set (\"only zero should be written\"); ignored",
                    self.pin_type(port, pin),
                    v & !m
                ),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// A FUNC value with no function on this pin is reported.
    fn warn_func(&self, (now, diag): (Ps, &mut Diag), (port, pin): (u8, u8), nv: u32) {
        let f = (nv & 7) as u8;
        if f != 0 && self.func_name(port, pin).is_empty() {
            diag.warn(
                now,
                &format!("iocon.func.P{port}.{pin}"),
                format!("IOCON P{port}.{pin}: FUNC {f} is reserved for this pin"),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// A type-W pin left in analog mode (or with bit 7 clear on LPC17xx) is reported.
    fn warn_wpin(&self, (now, diag): (Ps, &mut Diag), (port, pin): (u8, u8), nv: u32) {
        if self.analog_mode(port, pin) && self.pin_type(port, pin) == PinType::W {
            let why = if self.family == Family::Lpc40xx {
                "ADMODE = 0: analog mode, digital input disconnected (UM10562 Table 90)"
            } else {
                "bit 7 = 0 but UM10470 §7.4.1.5 says it must be 1 for normal operation"
            };
            diag.warn(
                now,
                &format!("iocon.wpin.P{port}.{pin}"),
                format!("IOCON P{port}.{pin} (type W) written 0x{nv:X}: {why}"),
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn reset_values_lpc40xx() {
        let io = Iocon::new(Family::Lpc40xx, IoconOptions::default());
        // (port, pin, reset value): D, W no pull ADMODE digital, A, I, W per Table 90
        let want = [
            (0, 0, 0x30),
            (0, 7, 0xA0),
            (0, 12, 0x1B0),
            (0, 27, 0),
            (1, 14, 0xB0),
        ];
        for (port, pin, v) in want {
            assert_eq!(io.value(port, pin), v, "P{port}.{pin}");
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn pin_types_and_pulls() {
        let io = Iocon::new(Family::Lpc40xx, IoconOptions::default());
        assert_eq!(io.pin_type(1, 14), PinType::W);
        assert_eq!(io.pull(0, 0), Pull::Up);
        let io17 = Iocon::new(Family::Lpc17xx, IoconOptions::default());
        assert_eq!(io17.pin_type(1, 14), PinType::D);
        assert_eq!(io17.value(1, 14), 0x30);
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn p1_14_analog_on_lpc407x_only() {
        let mut d = Diag::new();
        d.echo = false;
        let off = (32 + 14) * 4;
        let mut io = Iocon::new(Family::Lpc40xx, IoconOptions::default());
        io.write((0, &mut d), (off, 4), 0x28);
        assert!(io.analog_mode(1, 14));
        assert_eq!(io.pull(1, 14), Pull::Down);
        assert!(d.has("iocon.wpin.P1.14"));
        let mut io17 = Iocon::new(Family::Lpc17xx, IoconOptions::default());
        io17.write((0, &mut d), (off, 4), 0x28);
        assert!(!io17.analog_mode(1, 14));
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn reserved_bit_on_type_d() {
        let mut d = Diag::new();
        d.echo = false;
        let mut io = Iocon::new(Family::Lpc17xx, IoconOptions::default());
        io.write((0, &mut d), (4, 4), 0xB0); // P0.1, bit 7 reserved
        assert_eq!(io.value(0, 1), 0x30);
        assert!(d.has("iocon.reserved.P0.1"));
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn func_names() {
        let mut d = Diag::new();
        d.echo = false;
        let mut io = Iocon::new(Family::Lpc40xx, IoconOptions::default());
        io.write((0, &mut d), (2 * 4, 4), 0x31);
        assert_eq!(io.func_name(0, 2), "U0_TXD");
        io.write((0, &mut d), ((3 * 32 + 24) * 4, 4), 0x32);
        assert_eq!(io.func_name(3, 24), "PWM1[1]");
        io.write((0, &mut d), (27 * 4, 4), 0x01);
        assert_eq!(io.func_name(0, 27), "I2C0_SDA");
        assert!(io.open_drain(0, 27));
    }
}

/// serde for the pin-table references (feature `snapshot`): each entry is saved as its index in
/// the static pin table (0x8000 set: LPC17xx table) and looked up again on load.
#[cfg(feature = "snapshot")]
mod info_ser {
    use super::{PinInfo, PINS_LPC17XX, PINS_LPC40XX};
    use serde::{Deserialize, Deserializer, Serialize, Serializer};
    type Info = [[Option<&'static PinInfo>; 32]; 6];
    // TRLC-LINKS: REQ-SIM-008
    fn index(p: &'static PinInfo) -> u16 {
        for (tag, t) in [(0u16, &PINS_LPC40XX[..]), (0x8000, &PINS_LPC17XX[..])] {
            if let Some(i) = t.iter().position(|q| std::ptr::eq(q, p)) {
                return tag | i as u16;
            }
        }
        unreachable!("pin info outside the pin tables")
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn serialize<S: Serializer>(a: &Info, s: S) -> Result<S::Ok, S::Error> {
        let v: Vec<Option<u16>> = a.iter().flatten().map(|o| o.map(index)).collect();
        v.serialize(s)
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<Info, D::Error> {
        let v: Vec<Option<u16>> = Vec::deserialize(d)?;
        let mut a: Info = [[None; 32]; 6];
        for (k, o) in v.into_iter().enumerate().take(6 * 32) {
            a[k / 32][k % 32] = match o {
                None => None,
                Some(i) if i & 0x8000 != 0 => PINS_LPC17XX.get((i & 0x7FFF) as usize),
                Some(i) => PINS_LPC40XX.get(i as usize),
            };
        }
        Ok(a)
    }
}
