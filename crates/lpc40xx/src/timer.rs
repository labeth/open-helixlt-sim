// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! Timer0-3 (UM10562 chapter 24, Table 534): 32-bit timer/counter with prescaler, four match
//! registers with interrupt/reset/stop, two capture inputs, external match outputs (EMR) and
//! counter mode (CTCR).

use crate::bus::{lane_merge, lane_read};
use crate::counter::{captures_edge, counts_edge, Counter, MatchEvent};
use crate::diag::Diag;
use sim_core::Ps;

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Timer {
    pub index: usize,
    pub c: Counter<4>,
    ir: u32,
    ccr: u32,
    cr: [u32; 2],
    emr: u32,
    ctcr: u32,
    cap_level: [bool; 2],
    matches: Vec<MatchEvent>,
    /// EMR output changed since the chip last looked (MATn.m pins).
    pub mat_changed: bool,
}

/// Readable registers (Table 534): word offset and value.
type TimerRead = (u32, fn(&Timer) -> u32);
const TIMER_READS: [TimerRead; 15] = [
    (0x00, |t| t.ir),
    (0x04, |t| {
        (t.c.enabled as u32) | ((t.c.reset_hold as u32) << 1)
    }),
    (0x08, |t| t.c.tc),
    (0x0C, |t| t.c.pr),
    (0x10, |t| t.c.pc),
    (0x14, |t| t.c.mcr),
    (0x18, |t| t.c.mr[0]),
    (0x1C, |t| t.c.mr[1]),
    (0x20, |t| t.c.mr[2]),
    (0x24, |t| t.c.mr[3]),
    (0x28, |t| t.ccr),
    (0x2C, |t| t.cr[0]),
    (0x30, |t| t.cr[1]),
    (0x3C, |t| t.emr),
    (0x70, |t| t.ctcr),
];

/// Writable registers without diagnostics (Table 534): word offset and store.
type TimerWrite = (u32, fn(&mut Timer, u32));
const TIMER_WRITES: [TimerWrite; 12] = [
    (0x00, |t, v| t.ir &= !(v & 0x3F)),
    (0x04, Timer::write_tcr),
    (0x08, |t, v| t.c.tc = v),
    (0x0C, |t, v| t.c.pr = v),
    (0x10, |t, v| t.c.pc = v),
    (0x14, |t, v| t.c.mcr = v & 0xFFF),
    (0x18, |t, v| t.c.mr[0] = v),
    (0x1C, |t, v| t.c.mr[1] = v),
    (0x20, |t, v| t.c.mr[2] = v),
    (0x24, |t, v| t.c.mr[3] = v),
    (0x28, |t, v| t.ccr = v & 0x3F),
    (0x3C, Timer::write_emr),
];

impl Timer {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(index: usize) -> Self {
        Timer {
            index,
            c: Counter::new(),
            ir: 0,
            ccr: 0,
            cr: [0; 2],
            emr: 0,
            ctcr: 0,
            cap_level: [false; 2],
            matches: Vec::new(),
            mat_changed: false,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self, now: Ps) {
        self.c.reset(now);
        self.ir = 0;
        self.ccr = 0;
        self.cr = [0; 2];
        self.emr = 0;
        self.ctcr = 0;
        self.mat_changed = true;
    }

    // TRLC-LINKS: REQ-SIM-012
    pub fn set_pclk(&mut self, now: Ps, hz: u64) {
        self.c.set_hz(now, hz);
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        self.ir & 0x3F != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn next_event(&self) -> Option<Ps> {
        self.c.next_event()
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn advance(&mut self, now: Ps) {
        self.ir |= self.c.advance(now, &mut self.matches);
        self.apply_emr();
    }

    // TRLC-LINKS: REQ-SIM-008
    fn apply_emr(&mut self) {
        for m in std::mem::take(&mut self.matches) {
            for ch in (0..4).filter(|ch| m.channels & (1 << ch) != 0) {
                self.emr_action(ch);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Apply the EMR external match control of channel `ch` (Table 545) to its output.
    fn emr_action(&mut self, ch: u32) {
        let old = self.emr;
        match (self.emr >> (4 + 2 * ch)) & 3 {
            1 => self.emr &= !(1 << ch),
            2 => self.emr |= 1 << ch,
            3 => self.emr ^= 1 << ch,
            _ => {}
        }
        if old != self.emr {
            self.mat_changed = true;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// External match output m (MATn.m pin level).
    pub fn mat(&self, m: usize) -> bool {
        self.emr & (1 << m) != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    /// CAPn.m input level (from the pin, after IOCON inversion).
    pub fn cap_input(&mut self, now: Ps, m: usize, level: bool) {
        let old = self.cap_level[m];
        self.cap_level[m] = level;
        if old == level {
            return;
        }
        self.advance(now);
        self.count_input(now, (m, level));
        self.capture(now, (m, level));
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Counter mode (CTCR): count the edge on CAPn.m when it is the selected input.
    fn count_input(&mut self, now: Ps, (m, rise): (usize, bool)) {
        if counts_edge(self.ctcr, m, rise) {
            self.c.count_edge(now, &mut self.matches);
            self.apply_emr();
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// CCR capture: load CRm with TC on the enabled edge, with optional interrupt.
    fn capture(&mut self, now: Ps, (m, rise): (usize, bool)) {
        if !captures_edge(self.ccr, m, rise) {
            return;
        }
        self.c.sync(now);
        self.cr[m] = self.c.tc;
        if self.ccr >> (3 * m + 2) & 1 != 0 {
            self.ir |= 1 << (4 + m);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn read(&mut self, (now, _diag): (Ps, &mut Diag), (off, size): (u32, u8)) -> Option<u32> {
        self.advance(now);
        let &(_, get) = TIMER_READS.iter().find(|r| r.0 == off & !3)?;
        Some(lane_read(get(self), off, size))
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn write(
        &mut self,
        (now, diag): (Ps, &mut Diag),
        (off, size): (u32, u8),
        value: u32,
    ) -> bool {
        self.advance(now);
        self.c.sync(now);
        let v = lane_merge(0, (off, size), value);
        match off & !3 {
            0x2C | 0x30 => self.warn_cr_write(now, diag),
            0x70 => self.write_ctcr((now, diag), v),
            w => {
                let Some(&(_, set)) = TIMER_WRITES.iter().find(|r| r.0 == w) else {
                    return false;
                };
                set(self, v);
            }
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// TCR: counter enable and reset.
    fn write_tcr(&mut self, v: u32) {
        self.c.enabled = v & 1 != 0;
        self.c.reset_hold = v & 2 != 0;
        if self.c.reset_hold {
            // synchronous reset on the next PCLK; held while CRST = 1
            self.c.tc = 0;
            self.c.pc = 0;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// EMR: external match control; a changed output level is flagged for the chip.
    fn write_emr(&mut self, v: u32) {
        let old = self.emr & 0xF;
        self.emr = v & 0xFFF;
        if old != self.emr & 0xF {
            self.mat_changed = true;
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// CR0/CR1 are read-only.
    fn warn_cr_write(&self, now: Ps, diag: &mut Diag) {
        diag.warn(
            now,
            &format!("timer{}.cr.wr", self.index),
            format!(
                "Timer{}: write to read-only capture register ignored",
                self.index
            ),
        );
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// CTCR: counter/timer mode and count input select.
    fn write_ctcr(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        self.ctcr = v & 0xF;
        self.c.count_mode = v & 3 != 0;
        if (v >> 2) & 3 >= 2 {
            diag.warn(
                now,
                &format!("timer{}.ctcr", self.index),
                format!(
                    "Timer{}: CTCR CINSEL {} reserved (Table 546)",
                    self.index,
                    (v >> 2) & 3
                ),
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn d() -> Diag {
        let mut d = Diag::new();
        d.echo = false;
        d
    }

    const PCLK_PS: Ps = 10_000; // 100 MHz

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn fig140_reset_and_interrupt() {
        // PR = 2, MR0 = 6, interrupt + reset on match: TC 0..6, period 7 · 3 PCLKs
        let mut t = Timer::new(0);
        let mut dg = d();
        t.set_pclk(0, 100_000_000);
        t.write((0, &mut dg), (0x0C, 4), 2);
        t.write((0, &mut dg), (0x18, 4), 6);
        t.write((0, &mut dg), (0x14, 4), 3);
        t.write((0, &mut dg), (0x04, 4), 1);
        // TC reaches 6 after 6 · 3 PCLKs
        assert_eq!(t.next_event(), Some(18 * PCLK_PS));
        t.advance(18 * PCLK_PS);
        assert_eq!(t.read((18 * PCLK_PS, &mut dg), (0x08, 4)), Some(6));
        assert!(!t.irq());
        t.advance(19 * PCLK_PS);
        assert!(t.irq()); // one PCLK after the match
        assert_eq!(t.read((20 * PCLK_PS, &mut dg), (0x08, 4)), Some(6));
        assert_eq!(t.read((21 * PCLK_PS, &mut dg), (0x08, 4)), Some(0));
        t.write((21 * PCLK_PS, &mut dg), (0, 4), 1);
        // next match one full period (21 PCLKs) later
        assert_eq!(t.next_event(), Some(39 * PCLK_PS));
        t.advance(1000 * PCLK_PS);
        assert_eq!(
            t.read((1000 * PCLK_PS, &mut dg), (0x08, 4)),
            Some(((1000 - 21) / 3 % 7) as u32)
        );
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn fig141_stop_on_match_and_emr_toggle() {
        let mut t = Timer::new(1);
        let mut dg = d();
        t.set_pclk(0, 100_000_000);
        t.write((0, &mut dg), (0x0C, 4), 2);
        t.write((0, &mut dg), (0x1C, 4), 6); // MR1
        t.write((0, &mut dg), (0x14, 4), 0b101 << 3); // MR1 interrupt + stop
        t.write((0, &mut dg), (0x3C, 4), 3 << 6); // toggle EM1
        t.write((0, &mut dg), (0x04, 4), 1);
        t.advance(100 * PCLK_PS);
        assert_eq!(t.read((100 * PCLK_PS, &mut dg), (0x08, 4)), Some(6));
        assert_eq!(t.read((100 * PCLK_PS, &mut dg), (0x04, 4)), Some(0));
        assert_eq!(t.read((100 * PCLK_PS, &mut dg), (0x00, 4)), Some(2));
        assert!(t.mat(1));
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn capture_and_counter_mode() {
        let mut t = Timer::new(2);
        let mut dg = d();
        t.set_pclk(0, 100_000_000);
        t.write((0, &mut dg), (0x28, 4), 0b101); // CAP0 rising + interrupt
        t.write((0, &mut dg), (0x04, 4), 1);
        t.cap_input(50 * PCLK_PS, 0, true);
        assert_eq!(t.read((50 * PCLK_PS, &mut dg), (0x2C, 4)), Some(50));
        assert!(t.irq());
        // counter mode on CAP1 both edges
        let mut c = Timer::new(3);
        c.set_pclk(0, 100_000_000);
        c.write((0, &mut dg), (0x70, 4), 0b0111);
        c.write((0, &mut dg), (0x04, 4), 1);
        for i in 0..5 {
            c.cap_input((10 + i) * PCLK_PS * 10, 1, i % 2 == 0);
        }
        assert_eq!(c.read((1_000_000, &mut dg), (0x08, 4)), Some(5));
    }
}
