// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! 10-bit ADC0/ADC1 (UM10503 ch. 46).
//!
//! The converter clock is PCLK (CLK_APB3_ADCn) / (CLKDIV + 1), at most 4.5 MHz (Table 1109); a
//! software-started conversion takes 11 clocks, a burst conversion 11 - CLKS clocks with
//! 10 - CLKS bits. Software mode (START = 1) converts the lowest selected channel once; burst
//! mode scans the selected channels from the lowest, continuously. Results go to DRn (and GDR),
//! DONE is cleared by reading the register, OVERRUN marks a result overwritten unread (burst,
//! Table 1112). The input is sampled at the end of the conversion: V/VDDA through
//! `Ext::adc_input_mv`. The interrupt (ADINT, Table 1113) is also the DMA request (§46.7.3).
//! Hardware-triggered starts (START 2-6) are reported as not modelled.

use crate::bus::{lane_read, Access, Peripheral};
use crate::chip::Ext;
use crate::diag::Diag;
use sim_core::{Ps, PS_PER_S};

/// Maximum converter clock (Table 1109).
pub const ADC_MAX_CLK_HZ: u64 = 4_500_000;

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Adc {
    pub n: u8,
    #[cfg_attr(
        feature = "snapshot",
        serde(deserialize_with = "sim_core::snap::leak_str")
    )]
    name: sim_core::StaticStr,
    cr: u32,
    inten: u32,
    dr: [u32; 8],
    gdr: u32,
    pclk: Option<u64>,
    /// Analogue reference (VDDA) in mV.
    pub vref_mv: u32,
    /// Conversion in progress: (channel, end time, bits, burst).
    conv: Option<(u8, Ps, u8, bool)>,
    /// Burst mode parked: every selected channel already shows DONE and OVERRUN, so further
    /// conversions change nothing software can see except the values; the stream restarts at
    /// the next register access (keeps a fast burst from flooding the event queue).
    parked: bool,
    warned_clk: bool,
    diag: Diag,
}

impl Adc {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(n: u8, diag: Diag) -> Self {
        Adc {
            n,
            name: if n == 0 { "ADC0" } else { "ADC1" },
            cr: 0,
            inten: 0x100,
            dr: [0; 8],
            gdr: 0,
            pclk: None,
            vref_mv: 3300,
            conv: None,
            parked: false,
            warned_clk: false,
            diag,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self) {
        let (p, v, d, n) = (self.pclk, self.vref_mv, self.diag.clone(), self.n);
        *self = Adc::new(n, d);
        self.pclk = p;
        self.vref_mv = v;
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// CLK_APB3_ADCn.
    pub fn set_clock(&mut self, hz: Option<u64>) {
        self.pclk = hz;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn adc_clk(&self, now: Ps) -> Option<u64> {
        let f = self.pclk? / (((self.cr >> 8) & 0xFF) as u64 + 1);
        if f > ADC_MAX_CLK_HZ && !self.warned_clk {
            self.diag
                .misuse(now, self.name, format!("ADC clock {f} Hz above 4.5 MHz"));
        }
        Some(f)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn next_channel(&self, after: Option<u8>) -> Option<u8> {
        let sel = self.cr & 0xFF;
        if sel == 0 {
            return None;
        }
        let start = after.map_or(0, |c| c + 1);
        (0..8).map(|i| (start + i) % 8).find(|&c| sel >> c & 1 != 0)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn start(&mut self, now: Ps, after: Option<u8>, burst: bool) {
        if self.cr & (1 << 21) == 0 {
            self.diag.misuse(
                now,
                self.name,
                "conversion started with PDN = 0 (powered down)",
            );
            self.conv = None;
            return;
        }
        let Some(ch) = self.next_channel(after) else {
            self.conv = None;
            return;
        };
        let Some(f) = self.adc_clk(now) else {
            self.diag
                .misuse(now, self.name, "conversion started with the ADC clock off");
            return;
        };
        self.warned_clk |= f > ADC_MAX_CLK_HZ;
        let clks = if burst {
            (((self.cr >> 17) & 7) as u64).min(7)
        } else {
            0
        };
        let n = 11 - clks;
        self.conv = Some((ch, now + n * PS_PER_S / f, 10 - clks as u8, burst));
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub fn next_event(&self) -> Option<Ps> {
        self.conv.map(|c| c.1)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub fn advance(&mut self, now: Ps, ext: &mut dyn Ext) {
        for _ in 0..10_000 {
            let Some((ch, end, bits, burst)) = self.conv else {
                return;
            };
            if end > now {
                return;
            }
            self.store_result(ext, ch, bits);
            self.conv = None;
            if burst && self.cr & (1 << 16) != 0 && !self.burst_next(end, ch) {
                return;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Store the result of the conversion of channel `ch` at `bits` resolution in its DR and
    /// in GDR (DONE, OVERRUN).
    fn store_result(&mut self, ext: &mut dyn Ext, ch: u8, bits: u8) {
        let mv = ext.adc_input_mv(self.n, ch) as u64;
        let mut code = ((mv * 1024) / self.vref_mv.max(1) as u64).min(1023) as u32;
        code &= !((1u32 << (10 - bits)) - 1);
        let overrun = self.dr[ch as usize] >> 31 & 1;
        let v = (code << 6) | (1 << 31) | (overrun << 30);
        self.dr[ch as usize] = v;
        self.gdr = (code << 6) | ((ch as u32) << 24) | (1 << 31) | ((self.gdr >> 31) << 30);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Start the next burst conversion after the one of `ch` ending at `end`; false when the
    /// burst parks (every channel saturated with overruns).
    fn burst_next(&mut self, end: Ps, ch: u8) -> bool {
        if self.saturated() {
            self.parked = true;
            return false;
        }
        self.start(end, Some(ch), true);
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    fn saturated(&self) -> bool {
        let sel = (self.cr & 0xFF).max(1);
        let all = |b: u32| (0..8).all(|i| sel >> i & 1 == 0 || self.dr[i] >> b & 1 != 0);
        all(31) && all(30) && self.gdr >> 30 == 3
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn unpark(&mut self, now: Ps) {
        if self.parked {
            self.parked = false;
            if self.cr & (1 << 16) != 0 && self.conv.is_none() {
                self.start(now, None, true);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn done_bits(&self) -> u32 {
        (0..8).fold(0, |m, i| m | ((self.dr[i] >> 31) << i))
    }
    // TRLC-LINKS: REQ-SIM-008
    fn overrun_bits(&self) -> u32 {
        (0..8).fold(0, |m, i| m | (((self.dr[i] >> 30) & 1) << i))
    }
    // TRLC-LINKS: REQ-SIM-008
    /// ADINT (Table 1113); also the DMA request (§46.7.3).
    pub fn irq(&self) -> bool {
        self.done_bits() & self.inten & 0xFF != 0
            || (self.inten & 0x100 != 0 && self.gdr >> 31 != 0)
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn dma_req(&self) -> bool {
        self.irq()
    }
}

impl Peripheral for Adc {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        self.unpark(a.now);
        let v = match off & !3 {
            0x000 => self.cr,
            0x004 => {
                // GDR read clears its DONE (and OVERRUN).
                let v = self.gdr;
                self.gdr &= !(3 << 30);
                v
            }
            0x00C => self.inten,
            0x010..=0x02C => {
                let i = ((off & !3) - 0x10) as usize / 4;
                let v = self.dr[i];
                self.dr[i] &= !(3 << 30);
                v
            }
            0x030 => self.done_bits() | (self.overrun_bits() << 8) | ((self.irq() as u32) << 16),
            _ => {
                self.diag.misuse(
                    a.now,
                    self.name,
                    format!("read of reserved offset {off:#x}"),
                );
                0
            }
        };
        lane_read(v, off & 3, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, _size): (u32, u8), value: u32) {
        self.unpark(a.now);
        match off & !3 {
            0x000 => self.write_cr(a.now, value),
            0x00C => self.inten = value & 0x1FF,
            _ => self.diag.misuse(
                a.now,
                self.name,
                format!("write to reserved/read-only offset {off:#x}"),
            ),
        }
    }
}

impl Adc {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// CR write: clears GDR DONE (Table 1110) and (re)starts conversions per START/BURST.
    fn write_cr(&mut self, now: Ps, value: u32) {
        self.cr = value & 0x0F2F_FFFF;
        // A CR write clears GDR DONE (Table 1110) and (re)starts per START/BURST.
        self.gdr &= !(1 << 31);
        let start = (value >> 24) & 7;
        let burst = value & (1 << 16) != 0;
        if burst && start != 0 {
            self.diag.misuse(
                now,
                self.name,
                "BURST = 1 with START != 0: conversions will not start",
            );
            self.conv = None;
        } else if burst {
            if self.conv.is_none() {
                self.start(now, None, true);
            }
        } else if start == 1 {
            self.start(now, None, false);
        } else if start >= 2 {
            self.diag.unimpl(
                now,
                self.name,
                format!("hardware-triggered start (START = {start}) not modelled"),
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Inputs;
    impl Ext for Inputs {
        fn adc_input_mv(&mut self, _adc: u8, ch: u8) -> u32 {
            [0, 1650, 3300, 825, 0, 0, 0, 3000][ch as usize]
        }
    }

    fn adc() -> Adc {
        let mut a = Adc::new(0, Diag::new());
        a.set_clock(Some(204_000_000));
        a
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    #[test]
    fn out_of_spec_burst_parks_when_saturated() {
        let mut d = adc();
        let a = Access::m4(0);
        // CLKDIV 0 at 204 MHz (out of spec), burst on channel 0. Seen in runs of the maker's
        // firmware in the simulator.
        d.write(&a, (0x000, 4), 1 | (1 << 16) | (1 << 21));
        d.advance(sim_core::PS_PER_MS, &mut Inputs);
        assert_eq!(
            d.next_event(),
            None,
            "no conversion events once DONE+OVERRUN are set"
        );
        assert_eq!(d.read(&Access::m4(sim_core::PS_PER_MS), 0x010, 4) >> 30, 3);
        assert!(
            d.next_event().is_some(),
            "a register access restarts the stream"
        );
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    #[test]
    fn software_conversion_timing_and_value() {
        let mut d = adc();
        let a = Access::m4(0);
        // 204 MHz / 46 = 4.43 MHz; channel 1; PDN; START now.
        d.write(&a, (0x000, 4), 2 | (45 << 8) | (1 << 21) | (1 << 24));
        let end = d.next_event().unwrap();
        assert_eq!(end, 11 * PS_PER_S / (204_000_000 / 46));
        d.advance(end - 1, &mut Inputs);
        assert_eq!(d.read(&a, 0x004, 4) >> 31, 0);
        d.advance(end, &mut Inputs);
        assert!(d.irq(), "global DONE with ADGINTEN (reset value)");
        let g = d.read(&a, 0x004, 4);
        assert_eq!((g >> 31, (g >> 24) & 7, (g >> 6) & 0x3FF), (1, 1, 512));
        assert_eq!(d.read(&a, 0x014, 4) >> 31, 1);
        assert_eq!(d.read(&a, 0x014, 4) >> 31, 0, "DR read clears DONE");
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    #[test]
    fn burst_scan_with_overrun() {
        let (mut d, a) = burst_scanned();
        let st = d.read(&a, 0x030, 4);
        assert_eq!(st & 0xFF, 0x84);
        assert_eq!((st >> 8) & 0x84, 0x84, "results overwritten unread");
        assert!(d.irq());
    }

    fn burst_scanned() -> (Adc, Access) {
        let mut d = adc();
        let a = Access::m4(0);
        d.write(&a, (0x00C, 4), 0x04);
        d.write(
            &a,
            (0x000, 4),
            0b1000_0100 | (45 << 8) | (1 << 16) | (1 << 21),
        );
        d.advance(PS_PER_S / 1000, &mut Inputs);
        (d, a)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    #[test]
    fn burst_scan_results() {
        let (mut d, a) = burst_scanned();
        assert_eq!((d.read(&a, 0x018, 4) >> 6) & 0x3FF, 1023);
        assert_eq!((d.read(&a, 0x02C, 4) >> 6) & 0x3FF, 3000 * 1024 / 3300);
        assert!(d.next_event().is_some(), "burst keeps converting");
    }
}
