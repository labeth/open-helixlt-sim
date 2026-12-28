// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! 12-bit ADC (UM10562 chapter 32, Table 673): software-started and burst conversions on
//! AD0[7:0], 31 ADC clocks per conversion (Table 674 BURST), ADC clock = PCLK / (CLKDIV + 1),
//! global and per-channel data registers with DONE/OVERRUN, STAT, INTEN, TRM.
//!
//! Hardware-triggered starts (START = 2..7) are reported as not modelled. Input voltages are
//! set by the board ([`Adc::set_input`]); the result is round(4095 · V / VREFP), clamped.

use crate::bus::{lane_merge, lane_read};
use crate::diag::Diag;
use sim_core::Ps;

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Adc {
    pclk: u64,
    cr: u32,
    gdr: u32,
    inten: u32,
    dr: [u32; 8],
    trm: u32,
    /// Conversion in progress: (end time, channel).
    busy: Option<(Ps, usize)>,
    /// Input voltages and the reference.
    pub volts: [f64; 8],
    pub vrefp: f64,
    /// Channel input usable (pin in analog mode with the ADC function), set by the chip.
    pub routed: [bool; 8],
}

impl Default for Adc {
    // TRLC-LINKS: REQ-SIM-008
    fn default() -> Self {
        Self::new()
    }
}

impl Adc {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new() -> Self {
        Adc {
            pclk: 0,
            cr: 1,
            gdr: 0,
            inten: 0x100,
            dr: [0; 8],
            trm: 0,
            busy: None,
            volts: [0.0; 8],
            vrefp: 3.3,
            routed: [false; 8],
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self) {
        let (p, v, r, rt) = (self.pclk, self.volts, self.vrefp, self.routed);
        *self = Adc::new();
        self.pclk = p;
        self.volts = v;
        self.vrefp = r;
        self.routed = rt;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub fn set_pclk(&mut self, hz: u64) {
        self.pclk = hz;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    pub fn set_input(&mut self, ch: usize, volts: f64) {
        self.volts[ch] = volts;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// One conversion: 31 ADC clocks.
    pub fn conversion_ps(&self) -> Ps {
        let div = ((self.cr >> 8) & 0xFF) as u128 + 1;
        (31 * div * sim_core::PS_PER_S as u128 / self.pclk.max(1) as u128) as Ps
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sel(&self) -> u32 {
        let s = self.cr & 0xFF;
        if s == 0 {
            1
        } else {
            s
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn operational(&self) -> bool {
        self.cr & (1 << 21) != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    fn start(&mut self, now: Ps, ch: usize) {
        self.busy = Some((now + self.conversion_ps(), ch));
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        let done = self
            .dr
            .iter()
            .enumerate()
            .any(|(i, d)| d & (1 << 31) != 0 && self.inten & (1 << i) != 0);
        done || (self.inten & 0x100 != 0 && self.gdr & (1 << 31) != 0)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub fn next_event(&self) -> Option<Ps> {
        self.busy.map(|b| b.0)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub fn advance(&mut self, now: Ps, diag: &mut Diag) {
        while let Some((t, ch)) = self.busy {
            if t > now {
                break;
            }
            self.busy = None;
            if !self.routed[ch] {
                diag.warn(t, &format!("adc.pin.{ch}"), format!(
                    "ADC channel {ch} converted while its pin is not in analog mode with the ADC function (§32.6.3): result invalid"));
            }
            let v = (self.volts[ch] / self.vrefp * 4095.0)
                .round()
                .clamp(0.0, 4095.0) as u32;
            let old_done = self.dr[ch] & (1 << 31) != 0;
            let overrun = old_done && self.cr & (1 << 16) != 0;
            let word = (1 << 31) | ((overrun as u32) << 30) | ((ch as u32) << 24) | (v << 4);
            self.dr[ch] = word;
            self.gdr = word;
            if self.cr & (1 << 16) != 0 && self.operational() {
                // burst: next selected channel after `ch`
                let sel = self.sel();
                let next = (1..=8)
                    .map(|k| (ch + k) % 8)
                    .find(|c| sel & (1 << c) != 0)
                    .unwrap_or(ch);
                self.start(t, next);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn read(&mut self, (_now, _diag): (Ps, &mut Diag), (off, size): (u32, u8)) -> Option<u32> {
        let w = off & !3;
        let v = match w {
            0x04 => {
                let v = self.gdr;
                self.gdr &= !(3 << 30);
                v
            }
            0x10..=0x2C => {
                let ch = ((w - 0x10) / 4) as usize;
                let v = self.dr[ch];
                self.dr[ch] &= !(3 << 30);
                v
            }
            w => self.plain_reg(w)?,
        };
        Some(lane_read(v, off, size))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Registers whose read has no side effect: CR, INTEN, STAT, TRM.
    fn plain_reg(&self, w: u32) -> Option<u32> {
        match w {
            0x00 => Some(self.cr),
            0x0C => Some(self.inten),
            0x30 => Some(self.stat()),
            0x34 => Some(self.trm),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// STAT: DONE and OVERRUN of each channel and the interrupt flag.
    fn stat(&self) -> u32 {
        let mut s = 0u32;
        for (i, d) in self.dr.iter().enumerate() {
            s |= ((d >> 31) & 1) << i;
            s |= ((d >> 30) & 1) << (8 + i);
        }
        s | ((self.irq() as u32) << 16)
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn write(
        &mut self,
        (now, diag): (Ps, &mut Diag),
        (off, size): (u32, u8),
        value: u32,
    ) -> bool {
        let v = lane_merge(0, (off, size), value);
        match off & !3 {
            0x00 => self.write_cr((now, diag), v),
            0x0C => self.inten = v & 0x1FF,
            0x34 => self.trm = (self.trm & 0xF00) | (v & 0xF0),
            0x04 | 0x10..=0x30 => {}
            _ => return false,
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// CR: channel select, clock divider, burst, power and start (Table 674).
    fn write_cr(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        self.cr = v & 0x0F21_FFFF;
        // DONE is cleared when ADCR is written (Table 675)
        self.gdr &= !(1 << 31);
        self.check_clock((now, &mut *diag), v);
        let start = (v >> 24) & 7;
        if !self.operational() {
            if start != 0 || v & (1 << 16) != 0 {
                diag.warn(
                    now,
                    "adc.pdn",
                    "ADC start with PDN = 0 (power down): ignored",
                );
            }
            return;
        }
        if v & (1 << 16) != 0 {
            self.start_burst((now, diag), start);
        } else {
            self.start_software((now, diag), start);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// The ADC clock (PCLK / (CLKDIV + 1)) must not exceed 12.4 MHz.
    fn check_clock(&self, (now, diag): (Ps, &mut Diag), v: u32) {
        let div = ((v >> 8) & 0xFF) as u64 + 1;
        if self.pclk / div > 12_400_000 {
            diag.warn(
                now,
                "adc.clk",
                format!(
                    "ADC clock {} Hz above 12.4 MHz (Table 674)",
                    self.pclk / div
                ),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// BURST = 1: convert the selected channels in turn (START must be 0).
    fn start_burst(&mut self, (now, diag): (Ps, &mut Diag), start: u32) {
        if start != 0 {
            diag.warn(
                now,
                "adc.burst.start",
                "BURST = 1 with START != 0: conversions will not start (Table 674)",
            );
        } else if self.busy.is_none() {
            let first = self.sel().trailing_zeros() as usize;
            self.start(now, first);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// BURST = 0: START = 1 converts the selected channel now; hardware starts are not modelled.
    fn start_software(&mut self, (now, diag): (Ps, &mut Diag), start: u32) {
        match start {
            0 => {}
            1 => {
                if self.sel().count_ones() != 1 {
                    diag.warn(
                        now,
                        "adc.sel",
                        "software-controlled ADC with more than one SEL bit",
                    );
                }
                if self.busy.is_none() {
                    let ch = self.sel().trailing_zeros() as usize;
                    self.start(now, ch);
                }
            }
            _ => diag.unimpl(
                now,
                "adc.hwstart",
                format!("ADC hardware-triggered start (START = {start}) not modelled"),
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn software_conversion() {
        let mut a = Adc::new();
        let mut dg = Diag::new();
        dg.echo = false;
        a.set_pclk(96_000_000);
        a.routed[2] = true;
        a.set_input(2, 1.65);
        // CLKDIV 7 -> 12 MHz, SEL ch2, PDN, START now
        a.write(
            (0, &mut dg),
            (0, 4),
            (1 << 24) | (1 << 21) | (7 << 8) | (1 << 2),
        );
        let t = a.conversion_ps();
        assert_eq!(t, 31 * 8 * 1_000_000 / 96);
        a.advance(t - 1, &mut dg);
        assert_eq!(a.read((0, &mut dg), (0x18, 4)).unwrap() >> 31, 0);
        a.advance(t, &mut dg);
        assert!(a.irq());
        let d = a.read((t, &mut dg), (0x04, 4)).unwrap();
        assert_eq!(d >> 31, 1);
        assert_eq!((d >> 24) & 7, 2);
        assert_eq!((d >> 4) & 0xFFF, 2048);
    }
}
