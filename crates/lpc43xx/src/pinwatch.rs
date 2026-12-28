// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Register writes that drive or reconfigure chosen pins, one record per write and pin
//! ([`crate::chip::Periphs::pin_watch`]): the pin's SFS register (UM10503 §16.4.1-16.4.3), the
//! analogue function selects ENAIO0-2 (§16.4.8), and the GPIO direction and output registers
//! (§18.5.3). A register that names a pin (SFS, a pin
//! register B or W, a 1 written to SET, CLR or NOT) counts with every write; one that holds a
//! whole port (DIR, PIN, MPIN) counts for the pins whose bit changes, because software cannot
//! write one pin there without the others. Not seen: a peripheral that starts to drive a pin that
//! was muxed to it before, and what a reset does.

use crate::bus::{lane_merge, Access, Master};
use crate::gpio::Gpio;
use crate::pins::{self, PinId, PINS};
use crate::scu::Scu;
use sim_core::Ps;
use std::collections::BTreeSet;

const SCU: u32 = 0x4008_6000;
/// ENAIO1 and ENAIO2 follow it.
#[cfg(test)]
const ENAIO0: u32 = SCU + 0xC88;
const GPIO: u32 = 0x400F_4000;

/// A write that touched a watched pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct PinWrite {
    pub at: Ps,
    pub master: Master,
    /// Register address and the value written.
    pub addr: u32,
    pub value: u32,
    pub pin: PinId,
    /// Level that the GPIO drove before and after the write (None: it did not drive).
    pub before: Option<bool>,
    pub after: Option<bool>,
}

/// The pins to watch and the writes not yet taken.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct PinWatch {
    pub pins: BTreeSet<PinId>,
    pub writes: Vec<PinWrite>,
}

/// What a write can change, as it was before: DIR and output of every port, ENAIO0-2, and the
/// levels of the watched pins.
#[derive(Clone, Debug)]
pub(crate) struct Before {
    dir: [u32; 8],
    out: [u32; 8],
    enaio: [u32; 3],
    levels: Vec<Option<bool>>,
}

impl PinWatch {
    // TRLC-LINKS: REQ-SIM-110
    /// To be called before a write to `addr`; None: the write cannot touch a pin.
    pub(crate) fn before(&self, addr: u32, (scu, gpio): (&Scu, &Gpio)) -> Option<Before> {
        if !(SCU..SCU + 0x1000).contains(&addr) && !(GPIO..GPIO + 0x4000).contains(&addr) {
            return None;
        }
        let level = |&p: &PinId| gpio.chip_drive(scu, p);
        Some(Before {
            dir: gpio.dir,
            out: gpio.out,
            enaio: scu.enaio,
            levels: self.pins.iter().map(level).collect(),
        })
    }

    // TRLC-LINKS: REQ-SIM-110
    /// The write of `value` (address and size in `reg`) has been carried out.
    pub(crate) fn after(
        &mut self,
        a: &Access,
        (reg, value): ((u32, u8), u32),
        (b, scu, gpio): (&Before, &Scu, &Gpio),
    ) {
        let touched = touched((reg, value), (b, scu, gpio));
        for (&pin, &before) in self.pins.iter().zip(&b.levels) {
            if touched.contains(&pin) {
                self.writes.push(PinWrite {
                    at: a.now,
                    master: a.master,
                    addr: reg.0,
                    value,
                    pin,
                    before,
                    after: gpio.chip_drive(scu, pin),
                });
            }
        }
    }
}

// TRLC-LINKS: REQ-SIM-110
/// The pins that a write names or changes.
fn touched(
    ((addr, size), value): ((u32, u8), u32),
    (b, scu, gpio): (&Before, &Scu, &Gpio),
) -> Vec<PinId> {
    if addr < GPIO {
        let sfs = u16::try_from((addr - SCU) & !3).ok();
        let sfs = sfs.and_then(pins::by_scu_offset);
        return sfs.map_or_else(|| analogue(b, scu), |p| vec![p]);
    }
    let off = addr - GPIO;
    // Tables 256-264: B and W registers of one pin; DIR, MASK, PIN, MPIN, SET, CLR, NOT per port
    let port = off % 0x80 / 4;
    let named = lane_merge(0, (off, size), value);
    match off {
        0x0000..=0x00FF => port_pins(off / 32, 1 << (off % 32)),
        0x1000..=0x13FF => port_pins((off - 0x1000) / 128, 1 << (off / 4 % 32)),
        0x2200..=0x231F => port_pins(port, named),
        0x2000..=0x21FF => {
            let n = port as usize & 7;
            port_pins(port, (b.dir[n] ^ gpio.dir[n]) | (b.out[n] ^ gpio.out[n]))
        }
        _ => vec![],
    }
}

// TRLC-LINKS: REQ-SIM-110
fn port_pins(port: u32, bits: u32) -> Vec<PinId> {
    let set = (0..32u8).filter(|n| bits >> n & 1 != 0);
    let port = u8::try_from(port).unwrap_or(u8::MAX);
    set.filter_map(|n| pins::pin_of_gpio(port, n)).collect()
}

// TRLC-LINKS: REQ-SIM-110
/// Pins whose bit in ENAIO0 (ADC0), ENAIO1 (ADC1) or ENAIO2 (bit 0: DAC, bit 4: the band gap, at
/// the pin of ADC1_7) changed (Tables 193-198).
fn analogue(b: &Before, scu: &Scu) -> Vec<PinId> {
    let changed = |n: usize| b.enaio[n] ^ scu.enaio[n];
    let bit = |name: &str, adc: usize| {
        let ch = name.rsplit_once('_').and_then(|n| n.1.parse::<u32>().ok());
        ch.is_some_and(|ch| changed(adc) >> ch & 1 != 0)
    };
    let hit = |name: &str| match name {
        "DAC" => changed(2) & 1 != 0,
        "ADC1_7" => bit(name, 1) || changed(2) >> 4 & 1 != 0,
        _ => bit(name, usize::from(name.starts_with("ADC1"))),
    };
    let all = (0..=PinId::MAX).zip(PINS.iter());
    all.filter(|(_, p)| p.analog.is_some_and(hit))
        .map(|(id, _)| id)
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::FlatMem;
    use crate::chip::{Lpc4350, NoExt};
    use crate::clocks::ExtClocks;

    /// The writes that the words of `prog` do to the watched `names`: pin, before, after.
    type Seen = (&'static str, Option<bool>, Option<bool>);

    fn seen(names: &[&str], prog: &[(u32, u8, u32)]) -> Vec<Seen> {
        let mut c = Lpc4350::new(ExtClocks::default());
        let pins = names.iter().map(|n| pins::pin(n).unwrap()).collect();
        c.p.pin_watch = Some(PinWatch {
            pins,
            writes: vec![],
        });
        let mut m = FlatMem::new(0, 4);
        for &w in prog {
            c.write(&Access::m4(5), w, (&mut NoExt, &mut m));
        }
        let writes = c.p.pin_watch.take().unwrap().writes;
        assert!(writes.iter().all(|w| (w.at, w.master) == (5, Master::M4)));
        writes
            .iter()
            .map(|w| (pins::def(w.pin).name, w.before, w.after))
            .collect()
    }

    // TRLC-LINKS: REQ-SIM-110
    /// P1_4 is GPIO0[11] in mode 0, P3_3 has no GPIO in mode 0, P1_0 is GPIO0[4].
    #[test]
    fn registers_that_name_a_pin_count_always() {
        let all = ["P1_4", "P3_3", "P1_0"];
        let sfs = |n: &str| SCU + u32::from(pins::def(pins::pin(n).unwrap()).scu_off);
        let of = |p: &[(u32, u8, u32)]| seen(&all, p);
        assert_eq!(of(&[(sfs("P3_3"), 4, 3)]), [("P3_3", None, None)]);
        assert_eq!(of(&[(sfs("P3_4"), 4, 3)]), [], "not watched");
        assert_eq!(of(&[(GPIO + 11, 1, 0)]), [("P1_4", None, None)]);
        assert_eq!(of(&[(GPIO + 0x1000 + 44, 4, 1)]), [("P1_4", None, None)]);
        for reg in [0x2200, 0x2280, 0x2300] {
            let got = of(&[(GPIO + reg, 4, 1 << 11 | 1 << 5)]);
            assert_eq!(got, [("P1_4", None, None)], "{reg:#x}");
        }
        assert_eq!(of(&[(GPIO + 0x2201, 1, 1 << 3)]).len(), 1, "byte lane");
        assert_eq!(of(&[(GPIO + 0x2204, 4, 1 << 11)]), [], "port 1");
    }

    // TRLC-LINKS: REQ-SIM-110
    #[test]
    fn registers_of_a_port_count_for_the_pins_that_change() {
        let all = ["P1_4", "P1_0"];
        let dir = GPIO + 0x2000;
        let got = seen(
            &all,
            &[
                (dir, 4, 1 << 11),            // P1_4 drives 0
                (dir, 4, 1 << 11 | 1 << 4),   // P1_0 joins it
                (GPIO + 0x2100, 4, 1 << 11),  // PIN: P1_4 goes to 1
                (GPIO + 0x2080, 4, u32::MAX), // MASK: nothing
                (GPIO + 0x2180, 4, 0),        // MPIN: all masked
                (dir, 4, 1 << 4),             // P1_4 lets go
            ],
        );
        let (lo, hi) = (Some(false), Some(true));
        let want = [
            ("P1_4", None, lo),
            ("P1_0", None, lo),
            ("P1_4", lo, hi),
            ("P1_4", hi, None),
        ];
        assert_eq!(got, want);
    }

    // TRLC-LINKS: REQ-SIM-110
    #[test]
    fn analogue_selects_count() {
        let all = ["P4_3", "P4_4", "PF_7", "PF_8"];
        let of = |n: u32, v: u32| {
            let got = seen(&all, &[(ENAIO0 + 4 * n, 4, v)]);
            got.iter().map(|s| s.0).collect::<Vec<_>>()
        };
        assert_eq!(of(0, 1), ["P4_3"]);
        assert_eq!(of(0, 4), ["PF_8"]);
        assert_eq!(of(1, 1 << 7), ["PF_7"]);
        assert_eq!(of(2, 1), ["P4_4"]);
        assert_eq!(of(2, 1 << 4), ["PF_7"]);
        assert_eq!(of(0, 2), Vec::<&str>::new());
    }
}
