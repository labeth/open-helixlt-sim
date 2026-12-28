// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Which pins the host's software has driven (`helixlt-sim run --driven-pins`): a GPIO set to
//! output, or a pin muxed to a peripheral function that is an output or goes both ways (UM10503
//! Table 188). The direction of the SSP and I2S clocks and word selects follows the block's master
//! or slave setting. A peripheral function counts only where the software wrote the pin's SFS
//! register. Not seen: the outputs of the SGPIO block and of the DAC, and pins without an SFS
//! register.

use crate::pins::{self, PinId, PINS};
use crate::scu::Scu;
use sim_core::driven::{DrivenPin, FirstTimes};

/// Master or slave of the serial blocks, which decides the direction of their pins.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Roles {
    pub ssp_master: [bool; 2],
    pub i2s_rx_slave: [bool; 2],
    pub i2s_tx_slave: [bool; 2],
}

/// What decides which pins are driven, as of the last look.
type Key = (u64, [u32; 8], Roles);

#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Driven {
    key: Option<Key>,
    /// Per pin; the value is the SCU mode.
    first: FirstTimes,
}

/// Endings of the signals that are inputs of the chip.
const INPUTS: [&str; 26] = [
    "R", "_RXD", "_CTS", "_DSR", "_DCD", "_RI", "_RD", "_COL", "_CRS", "_RX_CLK", "_TX_CLK",
    "_RX_DV", "_RX_ER", "_RX_SDA", "_IDX", "_PHA", "_PHB", "_CD", "_WP", "_FAULT", "_VBUS",
    "ULPI_CLK", "ULPI_DIR", "ULPI_NXT", "NMI", "GP_CLKIN",
];

/// Parts of the names of numbered inputs, and of the block whose outputs are not seen.
const NUMBERED: [&str; 6] = ["CTIN_", "_CAP", "ENET_RXD", "ADCTRIG", "MCI", "SGPIO"];

// TRLC-LINKS: REQ-SIM-110
/// Pin function `f` is an output or goes both ways.
fn is_output(f: &str, r: &Roles) -> bool {
    output_by_role(f, r).unwrap_or_else(|| !is_input(f))
}

// TRLC-LINKS: REQ-SIM-110
/// Pin function `f` is an input, or its block's outputs are not seen.
fn is_input(f: &str) -> bool {
    let ending = |&i: &&str| f == i || (i != "R" && f.ends_with(i));
    f == "MCABORT" || INPUTS.iter().any(ending) || NUMBERED.iter().any(|n| f.contains(n))
}

// TRLC-LINKS: REQ-SIM-110
/// The direction of a function that follows the block's master or slave setting.
fn output_by_role(f: &str, r: &Roles) -> Option<bool> {
    if let Some((n, sig)) = f.strip_prefix("SSP").and_then(numbered) {
        return Some(r.ssp_master[n] == (sig != "_MISO"));
    }
    let (n, sig) = f.strip_prefix("I2S").and_then(numbered)?;
    match sig {
        "_RX_SCK" | "_RX_WS" => Some(!r.i2s_rx_slave[n]),
        "_TX_SCK" | "_TX_WS" => Some(!r.i2s_tx_slave[n]),
        _ => None,
    }
}

// TRLC-LINKS: REQ-SIM-110
/// "1_MISO" -> (1, "_MISO"), for the two blocks of a kind.
fn numbered(s: &str) -> Option<(usize, &str)> {
    let n = s
        .starts_with(['0', '1'])
        .then(|| usize::from(s.starts_with('1')))?;
    Some((n, &s[1..]))
}

impl Driven {
    // TRLC-LINKS: REQ-SIM-110
    /// Look at every pin if the mux, a GPIO direction or a role changed since the last look.
    pub fn look(&mut self, now: sim_core::Ps, (scu, dir): (&Scu, &[u32; 8]), roles: Roles) {
        let key = (scu.generation, *dir, roles);
        if self.key == Some(key) {
            return;
        }
        self.key = Some(key);
        for (id, n) in (0..=PinId::MAX).zip(0..PINS.len()) {
            let mode = scu.mode(id);
            let gpio = pins::gpio_of(id).filter(|l| l.mode == mode);
            let drives = match gpio {
                Some(l) => dir[l.port as usize] >> l.bit & 1 != 0,
                None => scu.written(id) && is_output(scu.function(id), &roles),
            };
            if drives {
                self.first.note(n, now, mode.into());
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-110
    /// The pins driven so far.
    pub fn pins(&self) -> Vec<DrivenPin> {
        PINS.iter()
            .enumerate()
            .filter_map(|(id, p)| {
                let (at, mode) = self.first.get(id)?;
                Some(DrivenPin {
                    pin: p.name.to_string(),
                    at,
                    by: p.funcs[mode as usize].to_string(),
                    fight: None,
                })
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Outputs with the roles of the test.
    const OUTPUT_NAMES: &str =
        "U0_TXD SSP0_SCK SSP0_MOSI SSP0_SSEL SSP1_MISO I2S0_TX_SCK I2S1_RX_WS I2S0_TX_SDA \
        I2C1_SDA T0_MAT1 CTOUT_3 EMC_D4 SD_CMD SD_DAT0 LCD_VD3 SPIFI_SIO2 USB0_PPWR USB1_ULPI_D3 \
        ENET_MDC CAN0_TD MCOA0 CGU_OUT1";

    /// Inputs with the roles of the test, and functions whose outputs are not seen.
    const INPUT_NAMES: &str =
        "R U0_RXD U1_CTS SSP0_MISO SSP1_SCK SSP1_MOSI I2S0_RX_SCK I2S1_TX_WS I2S0_RX_SDA T0_CAP1 \
        CTIN_3 SD_CD SD_WP ENET_RXD0 ENET_TX_CLK USB0_PWR_FAULT USB1_VBUS USB1_ULPI_DIR CAN0_RD \
        NMI MCI0 MCABORT QEI_PHA ADCTRIG0 SGPIO4 GP_CLKIN";

    // TRLC-LINKS: REQ-SIM-110
    #[test]
    fn directions_of_the_functions() {
        let r = Roles {
            ssp_master: [true, false],
            i2s_rx_slave: [true, false],
            i2s_tx_slave: [false, true],
        };
        for f in OUTPUT_NAMES.split_whitespace() {
            assert!(is_output(f, &r), "{f}");
        }
        for f in INPUT_NAMES.split_whitespace() {
            assert!(!is_output(f, &r), "{f}");
        }
    }

    // TRLC-LINKS: REQ-SIM-110, REQ-SIM-117
    /// After a reset the pins have their first functions again, some of them outputs of blocks that are off.
    #[test]
    fn a_reset_mux_does_not_drive() {
        use crate::bus::{Access, Peripheral};
        let mut scu = Scu::new(crate::diag::Diag::default());
        let id = pins::pin("PC_1").unwrap();
        let offset = pins::def(id).scu_off as u32;
        scu.write(&Access::m4(5), (offset, 4), 1);
        scu.reset();
        let mut d = Driven::default();
        d.look(1, (&scu, &[0; 8]), Roles::default());
        assert_eq!(d.pins(), vec![]);
        scu.write(&Access::m4(5), (offset, 4), 0);
        d.look(2, (&scu, &[0; 8]), Roles::default());
        assert_eq!(d.pins().len(), 1, "once it is written");
    }

    // TRLC-LINKS: REQ-SIM-110
    #[test]
    fn a_written_mux_and_a_gpio_direction_drive() {
        use crate::bus::{Access, Peripheral};
        let mut scu = Scu::new(crate::diag::Diag::default());
        let mut d = Driven::default();
        let mut dir = [0u32; 8];
        d.look(1, (&scu, &dir), Roles::default());
        assert_eq!(d.pins(), vec![], "reset state, nothing written");
        let id = pins::pin("P1_20").unwrap();
        scu.write(&Access::m4(5), (pins::def(id).scu_off as u32, 4), 1);
        d.look(2, (&scu, &dir), Roles::default());
        assert_eq!(d.pins(), vec![], "a slave's SSEL is an input");
        let master = Roles {
            ssp_master: [true; 2],
            ..Roles::default()
        };
        d.look(3, (&scu, &dir), master);
        dir[0] = 1; // GPIO0[0] = P0_0, mode 0
        d.look(4, (&scu, &dir), master);
        d.look(5, (&scu, &[0; 8]), Roles::default());
        let got: Vec<_> = d.pins().into_iter().map(|p| (p.pin, p.at, p.by)).collect();
        let want = [("P0_0", 4, "GPIO0[0]"), ("P1_20", 3, "SSP1_SSEL")];
        assert_eq!(
            got,
            want.map(|(p, at, by)| (p.to_string(), at, by.to_string()))
        );
    }
}
