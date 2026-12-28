// ENGMODEL-OWNER-UNIT: FU-BOARD
//! The parts on the panel board and their pins on the panel MCU (open-helixlt spec 06 §1.2,
//! §5, §6): 20 switches, 8 encoders, the touch controller on I2C0, the LED multiplexer.

use devices::leds::{ChannelDrive, LedMux, LedMuxConfig};
use devices::panel::{Line, Panel};
use devices::panel_touch::{Qt2120, Qt2120Config};
use sim_core::signal::{I2cEvent, I2cTarget};
use sim_core::Ps;

/// Switch index -> pin (spec 06 §5.1).
pub const SWITCH_PINS: [(u8, u8); 20] = [
    (2, 7),
    (4, 10),
    (2, 9),
    (2, 8),
    (1, 8),
    (1, 9),
    (1, 4),
    (4, 31),
    (1, 15),
    (1, 17),
    (1, 16),
    (4, 25),
    (0, 18),
    (0, 20),
    (2, 11),
    (4, 4),
    (0, 10),
    (0, 0),
    (0, 15),
    (1, 10),
];
/// Encoder -> (A pin, B pin) (spec 06 §5.3).
pub const ENCODER_PINS: [((u8, u8), (u8, u8)); 8] = [
    ((0, 17), (4, 8)),
    ((4, 7), (0, 19)),
    ((5, 2), (0, 21)),
    ((2, 12), (4, 5)),
    ((0, 11), (2, 13)),
    ((0, 1), (4, 3)),
    ((0, 16), (4, 9)),
    ((4, 24), (1, 14)),
];
/// Touch controller reset (active low) and CHANGE line (spec 06 §1.2).
pub const TOUCH_RESET: (u8, u8) = (3, 23);
pub const TOUCH_CHANGE: (u8, u8) = (0, 29);
/// LED row select bits 0-2, driver enable (spec 06 §1.2, §6).
pub const LED_ROWS: [(u8, u8); 3] = [(3, 5), (0, 23), (3, 6)];
pub const LED_ENABLE: (u8, u8) = (0, 12);
/// PWM1[1..6] pins; output k (1-based) drives group (k-1)/3, colour byte c(2 - (k-1)%3)
/// (spec 06 §6: outputs 1-3 = LED s c2, c1, c0; 4-6 = LED s+6 c2, c1, c0).
pub const LED_PWM: [(u8, u8); 6] = [(3, 24), (3, 25), (3, 26), (1, 23), (1, 24), (1, 26)];

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
// TRLC-LINKS: REQ-SIM-017
pub struct PanelParts {
    pub inputs: Panel,
    pub touch: Qt2120,
    pub leds: LedMux,
    change: Option<bool>,
}

impl Default for PanelParts {
    // TRLC-LINKS: REQ-SIM-018
    fn default() -> Self {
        let mut touch = Qt2120::new(Qt2120Config::default());
        touch.power_on(0);
        PanelParts {
            inputs: Panel::new(20, 8),
            touch,
            leds: LedMux::new(LedMuxConfig::spec06()),
            change: None,
        }
    }
}

impl PanelParts {
    // TRLC-LINKS: REQ-SIM-018
    pub fn next_event(&self) -> Option<Ps> {
        match (self.inputs.next_event(), self.touch.next_event()) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Advance to `now`; returns the pad levels the parts drive: (port, pin, level), None =
    /// released (the MCU pull decides).
    pub fn advance(&mut self, now: Ps) -> Vec<(Ps, u8, u8, Option<bool>)> {
        self.inputs.advance(now);
        let mut v = Vec::new();
        for c in self.inputs.take_changes() {
            let (p, lvl) = match c.line {
                // A switch is a contact to ground: pressed pulls low, released lets go.
                Line::Switch(n) => (SWITCH_PINS[n], (!c.high).then_some(false)),
                Line::EncoderA(n) => (ENCODER_PINS[n].0, Some(c.high)),
                Line::EncoderB(n) => (ENCODER_PINS[n].1, Some(c.high)),
            };
            v.push((c.at, p.0, p.1, lvl));
        }
        let ch = self.touch.change_asserted(now).then_some(false);
        if ch != self.change {
            self.change = ch;
            v.push((now, TOUCH_CHANGE.0, TOUCH_CHANGE.1, ch));
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-018
    /// The MCU changed what it drives on a pad.
    pub fn mcu_drive(&mut self, at: Ps, pad: (u8, u8), d: lpc40xx::Drive) {
        let high = matches!(d, lpc40xx::Drive::High);
        if pad == TOUCH_RESET {
            self.touch.set_reset(at, matches!(d, lpc40xx::Drive::Low));
        } else if pad == LED_ENABLE {
            self.leds.enable_line(at, high);
        } else if let Some(b) = LED_ROWS.iter().position(|&x| x == pad) {
            self.leds.row_line(at, b, high);
        } else if let Some(k) = LED_PWM.iter().position(|&x| x == pad) {
            // channel index = colour byte index c0..c2
            self.leds.channel(at, (k / 3, 2 - k % 3), channel_drive(d));
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// An I2C event at `(bus, at)` from the MCU; true when a target acknowledged.
    pub fn i2c(&mut self, (bus, at): (usize, Ps), ev: I2cEvent, out: &mut u8) -> bool {
        if bus != 0 {
            return false;
        }
        // Only the touch controller is on I2C0 (spec 06 §5.2, 7-bit address 0x1C).
        self.touch.event(at, ev, out)
    }
}

// TRLC-LINKS: REQ-SIM-018
/// The LED driver channel state for what the MCU drives on an LED PWM pad.
fn channel_drive(d: lpc40xx::Drive) -> ChannelDrive {
    match d {
        lpc40xx::Drive::Low => ChannelDrive::Low,
        lpc40xx::Drive::High => ChannelDrive::High,
        lpc40xx::Drive::Released => ChannelDrive::Off,
        lpc40xx::Drive::Pwm {
            period_ps, high_ps, ..
        } => ChannelDrive::Pwm { period_ps, high_ps },
    }
}

impl lpc40xx::Ext for PanelParts {
    // TRLC-LINKS: REQ-SIM-018
    fn i2c(&mut self, to: (usize, Ps), ev: I2cEvent, out: &mut u8) -> bool {
        PanelParts::i2c(self, to, ev, out)
    }
}
