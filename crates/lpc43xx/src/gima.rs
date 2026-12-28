// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Global Input Multiplexer Array (UM10503 ch. 17): routes pins and internal signals to the
//! timer capture inputs and the SCT inputs, with optional inversion and rising-edge/single-pulse
//! conditioning (Tables 206-230: INV bit 0, EDGE bit 1, SYNCH bit 2, PULSE bit 3, SELECT 7:4).
//!
//! Sources modelled: CTIN_n / Tn_CAPm pin functions (pad level through the SCU mux), timer
//! match outputs Tn_MATm, the "CTOUT_k or Tn_MATm" lines (SCT output OR timer match). Sources
//! reported as not modelled: SGPIO, USART TX/RX active, I2S MWS. The ADCHS trigger, event router
//! and ADC start multiplexers (0x060-0x074) are stored only.

use crate::bus::{lane_read, Access, Peripheral};
use crate::diag::Diag;

/// Signal names per SELECT value for CAP0_0..CAP3_3 (index 0-15) and CTIN_0..7 (16-23).
const SOURCES: [[&str; 4]; 24] = [
    ["CTIN_0", "SGPIO3", "T0_CAP0", "R"],
    ["CTIN_1", "USART2_TX", "T0_CAP1", "R"],
    ["CTIN_2", "SGPIO3_DIV", "T0_CAP2", "R"],
    ["CTOUT_15|T3_MAT3", "T0_CAP3", "T3_MAT3", "R"],
    ["CTIN_0", "SGPIO12", "T1_CAP0", "R"],
    ["CTIN_3", "USART0_TX", "T1_CAP1", "R"],
    ["CTIN_4", "USART0_RX", "T1_CAP2", "R"],
    ["CTOUT_3|T0_MAT3", "T1_CAP3", "T0_MAT3", "R"],
    ["CTIN_0", "SGPIO12_DIV", "T2_CAP0", "R"],
    ["CTIN_1", "USART2_TX", "I2S1_RX_MWS", "T2_CAP1"],
    ["CTIN_5", "USART2_RX", "I2S1_TX_MWS", "T2_CAP2"],
    ["CTOUT_7|T1_MAT3", "T2_CAP3", "T1_MAT3", "R"],
    ["CTIN_0", "I2S0_RX_MWS", "T3_CAP0", "R"],
    ["CTIN_6", "USART3_TX", "I2S0_TX_MWS", "T3_CAP1"],
    ["CTIN_7", "USART3_RX", "R", "T3_CAP2"],
    ["CTOUT_11|T2_MAT3", "R", "T3_CAP3", "T2_MAT3"],
    ["CTIN_0", "SGPIO3", "SGPIO3_DIV", "R"],
    ["CTIN_1", "USART2_TX", "SGPIO12", "R"],
    ["CTIN_2", "SGPIO12", "SGPIO12_DIV", "R"],
    ["CTIN_3", "USART0_TX", "R", "R"],
    ["CTIN_4", "USART0_RX", "I2S1_RX_MWS1", "I2S1_TX_MWS1"],
    ["CTIN_5", "USART2_RX", "R", "R"],
    ["CTIN_6", "USART3_TX", "I2S0_RX_MWS", "I2S0_TX_MWS"],
    ["CTIN_7", "USART3_RX", "R", "R"],
];

/// Levels of the signals a GIMA output can select, provided by the chip.
pub trait GimaSources {
    /// Pad level of the pin muxed to the named function (e.g. "CTIN_3", "T0_CAP1").
    fn pin_function(&self, func: &str) -> bool;
    /// Timer n match output m (EMR bit).
    fn timer_match(&self, n: usize, m: usize) -> bool;
    /// SCT output k.
    fn sct_out(&self, k: usize) -> bool;
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Gima {
    regs: [u32; 30],
    /// Last raw (pre-conditioning) and conditioned output levels.
    last_raw: [bool; 24],
    pub out: [bool; 24],
    reported: u32,
    /// Bumped by every register write.
    pub version: u64,
    diag: Diag,
}

impl Gima {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(diag: Diag) -> Self {
        Gima {
            regs: [0; 30],
            last_raw: [false; 24],
            out: [false; 24],
            reported: 0,
            version: 0,
            diag,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self) {
        self.regs = [0; 30];
    }

    // TRLC-LINKS: REQ-SIM-008
    fn source(&self, i: usize, src: &dyn GimaSources) -> bool {
        let sel = ((self.regs[i] >> 4) & 0xF) as usize;
        let name = if sel < 4 { SOURCES[i][sel] } else { "R" };
        let tm = |s: &str| -> Option<(usize, usize)> {
            let s = s.strip_prefix('T')?;
            let (n, m) = s.split_once("_MAT")?;
            Some((n.parse().ok()?, m.parse().ok()?))
        };
        if let Some((a, b)) = name.split_once('|') {
            let k: usize = a.trim_start_matches("CTOUT_").parse().unwrap_or(0);
            let (n, m) = tm(b).unwrap_or((0, 0));
            return src.sct_out(k) || src.timer_match(n, m);
        }
        if let Some((n, m)) = tm(name) {
            return src.timer_match(n, m);
        }
        if name.starts_with("CTIN_") || name.contains("_CAP") {
            return src.pin_function(name);
        }
        false
    }

    // TRLC-LINKS: REQ-SIM-009
    fn unmodelled(&mut self, now: sim_core::Ps, i: usize) {
        let sel = ((self.regs[i] >> 4) & 0xF) as usize;
        let name = if sel < 4 { SOURCES[i][sel] } else { "R" };
        let known = name.starts_with("CTIN_") || name.contains("_CAP") || name.contains("_MAT");
        if !known && self.reported >> i & 1 == 0 {
            self.reported |= 1 << i;
            self.diag.unimpl(
                now,
                "GIMA",
                format!("output {i}: source {name} not modelled (reads low)"),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Re-evaluate all outputs; returns the indexes whose conditioned level changed. With EDGE
    /// or PULSE a rising edge of the (inverted) source gives a one-shot high (reported as a
    /// change to high followed by low in the same call: `pulses`).
    pub fn evaluate(&mut self, src: &dyn GimaSources) -> (Vec<(usize, bool)>, Vec<usize>) {
        let mut changes = vec![];
        let mut pulses = vec![];
        for i in 0..24 {
            let r = self.regs[i];
            let raw = self.source(i, src) ^ (r & 1 != 0);
            let rose = raw && !self.last_raw[i];
            self.last_raw[i] = raw;
            if r & 0xA != 0 {
                pulses.extend(rose.then_some(i));
            } else if raw != self.out[i] {
                self.out[i] = raw;
                changes.push((i, raw));
            }
        }
        (changes, pulses)
    }
}

impl Peripheral for Gima {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        let i = (off / 4) as usize;
        if i >= 30 {
            self.diag
                .misuse(a.now, "GIMA", format!("read of reserved offset {off:#x}"));
            return 0;
        }
        lane_read(self.regs[i], off & 3, size)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, _size): (u32, u8), value: u32) {
        let i = (off / 4) as usize;
        if i >= 30 {
            self.diag
                .misuse(a.now, "GIMA", format!("write to reserved offset {off:#x}"));
            return;
        }
        self.regs[i] = value & 0xFF;
        self.version += 1;
        if i < 24 {
            self.unmodelled(a.now, i);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct S {
        ctin3: bool,
        mat: bool,
    }
    impl GimaSources for S {
        fn pin_function(&self, f: &str) -> bool {
            f == "CTIN_3" && self.ctin3
        }
        fn timer_match(&self, n: usize, m: usize) -> bool {
            n == 0 && m == 3 && self.mat
        }
        fn sct_out(&self, _k: usize) -> bool {
            false
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn select_invert_and_pulse() {
        let d = Diag::new();
        d.set_strict(true);
        let mut g = Gima::new(d);
        let a = Access::m4(0);
        // CAP1_1 (index 5) from CTIN_3, inverted.
        g.write(&a, (5 * 4, 4), 1);
        let mut s = S {
            ctin3: true,
            mat: false,
        };
        let (c, _) = g.evaluate(&s);
        // CTIN_3 also feeds the SCT input CTIN_3 (index 19, not inverted).
        assert_eq!(
            c,
            vec![(19, true)],
            "index 5: inverted high = low, unchanged from reset"
        );
        s.ctin3 = false;
        assert_eq!(g.evaluate(&s).0, vec![(5, true), (19, false)]);
        // CAP1_3 (index 7) SELECT 2 = T0_MAT3 with EDGE: one pulse per rising edge.
        g.write(&a, (7 * 4, 4), (2 << 4) | 2);
        s.mat = true;
        assert_eq!(g.evaluate(&s).1, vec![7]);
        assert!(g.evaluate(&s).1.is_empty());
    }
}
