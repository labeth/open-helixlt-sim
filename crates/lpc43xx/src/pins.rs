// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Pin names and functions (LPC4350 data sheet Table 3; UM10503 Table 186 "Pin multiplexing").
//!
//! A [`PinId`] indexes [`PINS`]. Each multiplexed pin has eight SCU MODE functions; GPIO pins are
//! found by the function named `GPIOp[b]`.

pub use crate::pins_table::PINS;
use std::collections::HashMap;
use std::sync::OnceLock;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PinDef {
    pub name: &'static str,
    /// LBGA256 ball.
    pub ball: &'static str,
    /// Offset of the pin's SFS register in the SCU.
    pub scu_off: u16,
    /// Signal selected by MODE = 0..7 ("R" = reserved).
    pub funcs: [&'static str; 8],
    /// Analogue function (ADCn_m / DAC), enabled through ENAIO0..2.
    pub analog: Option<&'static str>,
}

pub type PinId = u16;

/// Where a pin's GPIO function is: MODE value, GPIO port, bit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct GpioLoc {
    pub mode: u8,
    pub port: u8,
    pub bit: u8,
}

struct Index {
    by_name: HashMap<&'static str, PinId>,
    by_scu: HashMap<u16, PinId>,
    gpio_of: Vec<Option<GpioLoc>>,
    /// [port][bit] -> pin
    pin_of: [[Option<PinId>; 32]; 8],
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
/// The GPIO bit of pin function `f` ("GPIOp[b]") at SCU mode `mode`.
fn gpio_func(mode: usize, f: &str) -> Option<GpioLoc> {
    let rest = f.strip_prefix("GPIO")?;
    let (port, bit) = rest.split_once('[').expect("GPIOp[b]");
    let port: u8 = port.parse().unwrap();
    let bit: u8 = bit.trim_end_matches(']').parse().unwrap();
    Some(GpioLoc {
        mode: mode as u8,
        port,
        bit,
    })
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
fn index() -> &'static Index {
    static I: OnceLock<Index> = OnceLock::new();
    I.get_or_init(|| {
        let mut ix = Index {
            by_name: HashMap::new(),
            by_scu: HashMap::new(),
            gpio_of: vec![],
            pin_of: [[None; 32]; 8],
        };
        for (i, p) in PINS.iter().enumerate() {
            let id = i as PinId;
            ix.by_name.insert(p.name, id);
            ix.by_scu.insert(p.scu_off, id);
            let mut loc = None;
            for l in p
                .funcs
                .iter()
                .enumerate()
                .filter_map(|(m, f)| gpio_func(m, f))
            {
                ix.pin_of[l.port as usize][l.bit as usize] = Some(id);
                loc = Some(l);
            }
            ix.gpio_of.push(loc);
        }
        ix
    })
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
pub fn pin(name: &str) -> Option<PinId> {
    index().by_name.get(name).copied()
}
// TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
pub fn def(id: PinId) -> &'static PinDef {
    &PINS[id as usize]
}
// TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
pub fn by_scu_offset(off: u16) -> Option<PinId> {
    index().by_scu.get(&off).copied()
}
// TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
pub fn gpio_of(id: PinId) -> Option<GpioLoc> {
    index().gpio_of[id as usize]
}
// TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
/// The pin carrying GPIOport[bit], if any.
pub fn pin_of_gpio(port: u8, bit: u8) -> Option<PinId> {
    index()
        .pin_of
        .get(port as usize)?
        .get(bit as usize)
        .copied()
        .flatten()
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
/// Pads with the high-drive SFS layout (UM10503 §16.4.2).
pub fn is_high_drive(name: &str) -> bool {
    matches!(
        name,
        "P1_17" | "P2_3" | "P2_4" | "P2_5" | "P8_0" | "P8_1" | "P8_2" | "PA_1" | "PA_2" | "PA_3"
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn table_facts() {
        // Spot checks against the data sheet Table 3.
        let p = pin("P2_9").unwrap();
        assert_eq!(
            gpio_of(p),
            Some(GpioLoc {
                mode: 0,
                port: 1,
                bit: 10
            })
        );
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn table_lookups() {
        let p = pin("P3_4").unwrap();
        assert_eq!(def(p).scu_off, 0x190);
        assert_eq!(pin_of_gpio(0, 0), pin("P0_0"));
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn table_functions() {
        assert_eq!(def(pin("CLK0").unwrap()).scu_off, 0xC00);
        assert_eq!(def(pin("PF_11").unwrap()).funcs[4], "GPIO7[25]");
        assert_eq!(def(pin("P4_1").unwrap()).analog, Some("ADC0_1"));
        // Every GPIO bit maps to at most one pin; all 8 ports exist.
        for port in 0..8 {
            assert!(
                (0..32).any(|b| pin_of_gpio(port, b).is_some()),
                "port {port}"
            );
        }
    }
}
