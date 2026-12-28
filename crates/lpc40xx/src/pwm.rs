// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! PWM0/1 (UM10562 chapter 26, Table 554): the counter of [`crate::counter`] with seven match
//! registers, shadow registers loaded by LER at a Match 0 event in PWM mode (§26.6.2 PWMEN,
//! §26.6.11), single and double edge outputs (Table 552, §26.4.1/26.4.2) and capture inputs.
//!
//! Outputs are reported per channel as a [`PwmOut`]: a steady level, or a periodic waveform
//! described by period, high time and the time of a rising edge. The flip-flops are updated
//! exactly at every match of their set/reset channels; when the counter cycles on Match 0 the
//! chip reports the waveform instead of each edge. While the counter is stopped an output keeps
//! its flip-flop level.

use crate::bus::{lane_merge, lane_read};
use crate::counter::{captures_edge, counts_edge, Counter, MatchEvent};
use crate::diag::Diag;
use crate::timebase::cycles_ps;
use sim_core::Ps;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum PwmOut {
    Low,
    High,
    /// Periodic: high for `high_ps` out of every `period_ps`, a rising edge at `phase`.
    Wave {
        period_ps: Ps,
        high_ps: Ps,
        phase: Ps,
    },
}

impl PwmOut {
    // TRLC-LINKS: REQ-SIM-008
    /// Fraction of time high.
    pub fn duty(&self) -> f64 {
        match *self {
            PwmOut::Low => 0.0,
            PwmOut::High => 1.0,
            PwmOut::Wave {
                period_ps, high_ps, ..
            } => high_ps as f64 / period_ps as f64,
        }
    }
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Pwm {
    pub index: usize,
    pub c: Counter<7>,
    ir: u32,
    tcr: u32,
    /// Programmed match values (what software reads and writes); `c.mr` holds the active ones.
    shadow: [u32; 7],
    ccr: u32,
    cr: [u32; 2],
    pcr: u32,
    ler: u32,
    ctcr: u32,
    cap_level: [bool; 2],
    matches: Vec<MatchEvent>,
    /// Flip-flop level of each output (index 1..=6), updated at every relevant match.
    ff: [bool; 7],
    /// Time of the last cycle start (Match 0 with reset), for the waveform phase.
    cycle_start: Ps,
    /// Output description changed since the chip last looked.
    pub out_changed: bool,
}

/// Readable registers (Table 554): word offset and value; MRn reads the shadow value.
type PwmRead = (u32, fn(&Pwm) -> u32);
const PWM_READS: [PwmRead; 19] = [
    (0x00, |p| p.ir),
    (0x04, |p| p.tcr),
    (0x08, |p| p.c.tc),
    (0x0C, |p| p.c.pr),
    (0x10, |p| p.c.pc),
    (0x14, |p| p.c.mcr),
    (0x18, |p| p.shadow[0]),
    (0x1C, |p| p.shadow[1]),
    (0x20, |p| p.shadow[2]),
    (0x24, |p| p.shadow[3]),
    (0x28, |p| p.ccr),
    (0x2C, |p| p.cr[0]),
    (0x30, |p| p.cr[1]),
    (0x40, |p| p.shadow[4]),
    (0x44, |p| p.shadow[5]),
    (0x48, |p| p.shadow[6]),
    (0x4C, |p| p.pcr),
    (0x50, |p| p.ler),
    (0x70, |p| p.ctcr),
];

/// Writable registers (Table 554): word offset and handler; CR0/CR1 ignore writes.
type PwmWrite = (u32, fn(&mut Pwm, (Ps, &mut Diag), u32));
const PWM_WRITES: [PwmWrite; 19] = [
    (0x00, |p, _, v| p.ir &= !(v & 0x73F)),
    (0x04, Pwm::write_tcr),
    (0x08, |p, _, v| p.c.tc = v),
    (0x0C, |p, _, v| p.c.pr = v),
    (0x10, |p, _, v| p.c.pc = v),
    (0x14, |p, _, v| p.c.mcr = v & 0x1F_FFFF),
    (0x18, |p, _, v| p.write_mr(0, v)),
    (0x1C, |p, _, v| p.write_mr(1, v)),
    (0x20, |p, _, v| p.write_mr(2, v)),
    (0x24, |p, _, v| p.write_mr(3, v)),
    (0x28, |p, _, v| p.ccr = v & 0x3F),
    (0x2C, |_, _, _| {}),
    (0x30, |_, _, _| {}),
    (0x40, |p, _, v| p.write_mr(4, v)),
    (0x44, |p, _, v| p.write_mr(5, v)),
    (0x48, |p, _, v| p.write_mr(6, v)),
    (0x4C, |p, _, v| p.pcr = v & 0x7E7C),
    (0x50, |p, _, v| p.ler = v & 0x7F),
    (0x70, |p, _, v| {
        p.ctcr = v & 0xF;
        p.c.count_mode = v & 3 != 0;
    }),
];

impl Pwm {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(index: usize) -> Self {
        Pwm {
            index,
            c: Counter::new(),
            ir: 0,
            tcr: 0,
            shadow: [0; 7],
            ccr: 0,
            cr: [0; 2],
            pcr: 0,
            ler: 0,
            ctcr: 0,
            cap_level: [false; 2],
            matches: Vec::new(),
            ff: [false; 7],
            cycle_start: 0,
            out_changed: true,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self, now: Ps) {
        self.c.reset(now);
        let index = self.index;
        let c = self.c.clone();
        *self = Pwm::new(index);
        self.c = c;
        self.cycle_start = now;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub fn set_pclk(&mut self, now: Ps, hz: u64) {
        self.c.set_hz(now, hz);
        self.out_changed = true;
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        self.ir & 0x73F != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn next_event(&self) -> Option<Ps> {
        self.c.next_event()
    }

    // TRLC-LINKS: REQ-SIM-008
    fn pwm_mode(&self) -> bool {
        self.tcr & 8 != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn advance(&mut self, now: Ps) {
        self.update_mask();
        let flags = self.c.advance(now, &mut self.matches);
        // IR bit layout: MR0-3 -> 0-3, MR4-6 -> 8-10
        self.ir |= (flags & 0xF) | ((flags & 0x70) << 4);
        for m in std::mem::take(&mut self.matches) {
            self.on_match(m);
        }
        self.update_mask();
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn tick_ps(&self) -> Ps {
        cycles_ps(self.c.pr as u128 + 1, 1, self.c.tb.hz())
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Set and reset match channels of output n (Table 552).
    fn edges(&self, n: usize) -> (usize, usize) {
        if n >= 2 && self.pcr & (1 << n) != 0 {
            (n - 1, n)
        } else {
            (0, n)
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn output_enabled(&self, n: usize) -> bool {
        self.pcr & (1 << (8 + n)) != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Channels needed as events: Match 0 (shadow load, cycle start) and the set/reset
    /// channels of enabled outputs.
    fn update_mask(&mut self) {
        let mut m = 1u32;
        for n in 1..7 {
            if self.output_enabled(n) {
                let (s, r) = self.edges(n);
                m |= (1 << s) | (1 << r);
            }
        }
        self.c.event_mask = m;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Flip-flop updates for one match event (Table 552; rule 4: clear wins). In PWM mode a
    /// match value of 0 acts at the Match 0 event (§26.4.2 rule 2; §26.4.1 rule 1).
    fn on_match(&mut self, m: MatchEvent) {
        let ch = self.with_zero_matches(m.channels);
        self.update_flip_flops(ch);
        if ch & 1 != 0 {
            self.match0(m.at);
        }
        self.out_changed = true;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// In PWM mode a Match 0 event also acts for every channel whose match value is 0.
    fn with_zero_matches(&self, ch: u32) -> u32 {
        if ch & 1 == 0 || !self.pwm_mode() {
            return ch;
        }
        (1..7)
            .filter(|&c| self.c.mr[c] == 0)
            .fold(ch, |a, c| a | (1 << c))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Set or clear each output's flip-flop from its set/reset channels (clear wins).
    fn update_flip_flops(&mut self, ch: u32) {
        for n in 1..7 {
            let (s, r) = self.edges(n);
            if ch & (1 << r) != 0 {
                self.ff[n] = false;
            } else if ch & (1 << s) != 0 {
                self.ff[n] = true;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Match 0 event: a new cycle starts (MR0R) and latched values take effect in PWM mode.
    fn match0(&mut self, at: Ps) {
        if self.c.mcr & 2 != 0 {
            self.cycle_start = at;
        }
        if self.pwm_mode() && self.ler != 0 {
            self.load_shadows();
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// §26.6.11: latched values take effect at the Match 0 event.
    fn load_shadows(&mut self) {
        for c in 0..7 {
            if self.ler & (1 << c) != 0 {
                self.c.mr[c] = self.shadow[c];
            }
        }
        self.ler = 0;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Output description of channel n (1..=6). A periodic waveform is reported when the
    /// counter cycles on Match 0 (MCR MR0R) with stable match values; otherwise the current
    /// flip-flop level.
    pub fn output(&mut self, now: Ps, n: usize) -> PwmOut {
        if !self.output_enabled(n) {
            return PwmOut::Low;
        }
        self.advance(now);
        match self.cycle() {
            Some(cyc) => self.wave(n, cyc),
            None => self.level(n),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The steady flip-flop level of output n.
    fn level(&self, n: usize) -> PwmOut {
        if self.ff[n] {
            PwmOut::High
        } else {
            PwmOut::Low
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The counter is counting PCLK ticks.
    fn running(&self) -> bool {
        self.c.enabled && !self.c.reset_hold && !self.c.count_mode
    }

    // TRLC-LINKS: REQ-SIM-008
    /// (MR0, first count) of a counter that cycles on Match 0 with stable match values.
    fn cycle(&self) -> Option<(u64, u64)> {
        let on = self.running() && self.c.tb.hz() > 0;
        if !(on && self.c.mcr & 2 != 0 && self.ler == 0) {
            return None;
        }
        let rate = self.c.mr[0] as u64;
        let lo = self.pwm_mode() as u64;
        (rate >= lo).then_some((rate, lo))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Position in ticks from the Match 0 event at which channel `c` matches: Match 0 at 0,
    /// TC = v at v - lo + 1; None when it never matches within the cycle.
    fn pos(&self, c: usize, (rate, lo): (u64, u64)) -> Option<u64> {
        let v = self.c.mr[c] as u64;
        let at_zero = v == rate || (v == 0 && lo == 1);
        if c == 0 || at_zero {
            Some(0)
        } else if (lo..rate).contains(&v) {
            Some(v - lo + 1)
        } else {
            None
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The waveform of output n over one cycle of the counter.
    fn wave(&self, n: usize, (rate, lo): (u64, u64)) -> PwmOut {
        let span = rate - lo + 1;
        let (s, r) = self.edges(n);
        let edges = (self.pos(s, (rate, lo)), self.pos(r, (rate, lo)));
        let (high, first) = self.high_time(n, edges, span);
        let tick = self.tick_ps();
        if high == 0 {
            PwmOut::Low
        } else if high >= span {
            PwmOut::High
        } else {
            PwmOut::Wave {
                period_ps: span * tick,
                high_ps: high * tick,
                phase: self.cycle_start + first * tick,
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// (high ticks, rising edge tick) of output n from its set and reset positions.
    fn high_time(&self, n: usize, edges: (Option<u64>, Option<u64>), span: u64) -> (u64, u64) {
        match edges {
            (Some(a), Some(b)) if a <= b => (b - a, a),
            (Some(a), Some(b)) => (span - (a - b), a),
            (Some(_), None) => (span, 0),
            (None, None) if self.ff[n] => (span, 0),
            (None, _) => (0, 0),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn cap_input(&mut self, now: Ps, m: usize, level: bool) {
        let old = self.cap_level[m];
        self.cap_level[m] = level;
        if old == level {
            return;
        }
        self.advance(now);
        if counts_edge(self.ctcr, m, level) {
            self.c.count_edge(now, &mut self.matches);
        }
        if captures_edge(self.ccr, m, level) {
            self.capture(now, m);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Load CRm with TC, with the optional capture interrupt.
    fn capture(&mut self, now: Ps, m: usize) {
        self.c.sync(now);
        self.cr[m] = self.c.tc;
        if self.ccr >> (3 * m + 2) & 1 != 0 {
            self.ir |= 1 << (4 + m);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn read(&mut self, (now, _diag): (Ps, &mut Diag), (off, size): (u32, u8)) -> Option<u32> {
        self.advance(now);
        let &(_, get) = PWM_READS.iter().find(|r| r.0 == off & !3)?;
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
        self.out_changed = true;
        let Some(&(_, set)) = PWM_WRITES.iter().find(|r| r.0 == off & !3) else {
            return false;
        };
        set(self, (now, diag), v);
        true
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// TCR: counter enable, reset, PWM mode and (PWM0) master disable.
    fn write_tcr(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        let was_running = self.c.enabled;
        self.tcr = v & if self.index == 0 { 0x1B } else { 0x0B };
        self.c.enabled = v & 1 != 0;
        self.c.reset_hold = v & 2 != 0;
        self.c.pwm_mode = v & 8 != 0;
        if self.c.reset_hold {
            self.c.tc = 0;
            self.c.pc = 0;
        }
        if self.c.enabled && !was_running {
            self.cycle_start = now;
        }
        if self.index == 0 && v & 0x10 != 0 {
            diag.unimpl(
                now,
                "pwm0.mdis",
                "PWM0 master disable (PWM0/PWM1 synchronisation) not modelled",
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// MRn: the shadow value; outside PWM mode it takes effect at once.
    fn write_mr(&mut self, ch: usize, v: u32) {
        self.shadow[ch] = v;
        if !self.pwm_mode() {
            self.c.mr[ch] = v;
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

    /// spec 06 §6 PWM1 setup: PR 2, MR0 0xFF, PCR 0x7E00, LER 0x7F, TCR 0x09 at 96 MHz.
    fn led_pwm(mr: [u32; 6]) -> (Pwm, Ps) {
        let mut p = Pwm::new(1);
        let mut dg = d();
        p.set_pclk(0, 96_000_000);
        p.write((0, &mut dg), (0x0C, 4), 2);
        p.write((0, &mut dg), (0x14, 4), 0);
        p.write((0, &mut dg), (0x18, 4), 0xFF);
        for (i, v) in mr.iter().enumerate() {
            let off = if i < 3 {
                0x1C + 4 * i as u32
            } else {
                0x40 + 4 * (i as u32 - 3)
            };
            p.write((0, &mut dg), (off, 4), *v);
        }
        p.write((0, &mut dg), (0x4C, 4), 0x7E00);
        p.write((0, &mut dg), (0x50, 4), 0x7F);
        p.write((0, &mut dg), (0x04, 4), 0x09);
        (p, 0)
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn spec06_led_pwm_without_reset_counts_freely() {
        // MCR = 0 (as spec 06 §6 records): the counter does not cycle. The active MRs are 0
        // until the first Match 0 at TC = 255 latches LER; that event sets every single-edge
        // output, and with no further match the outputs stay high for the rest of the slot.
        let (mut p, _) = led_pwm([10, 0, 0, 0, 0, 0]);
        let tick = 31_250; // 3 PCLKs at 96 MHz
        assert_eq!(p.output(100 * tick, 1), PwmOut::Low);
        assert_eq!(p.output(256 * tick, 1), PwmOut::High);
        assert_eq!(p.output(256 * tick, 2), PwmOut::Low); // MR2 = 0: clear wins at Match 0
        assert_eq!(p.output(70_000 * tick, 1), PwmOut::High);
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn single_edge_duty_with_reset() {
        let mut p = Pwm::new(1);
        let mut dg = d();
        p.set_pclk(0, 100_000_000);
        p.write((0, &mut dg), (0x18, 4), 100); // MR0 rate
        p.write((0, &mut dg), (0x1C, 4), 25);
        p.write((0, &mut dg), (0x14, 4), 2); // reset on MR0
        p.write((0, &mut dg), (0x4C, 4), 1 << 9);
        p.write((0, &mut dg), (0x50, 4), 3);
        p.write((0, &mut dg), (0x04, 4), 0x09);
        // MR1 latched at the first Match 0 (TC 1..100 in PWM mode)
        let o = p.output(5_000_000, 1);
        match o {
            PwmOut::Wave {
                period_ps, high_ps, ..
            } => {
                assert_eq!(period_ps, 100 * 10_000);
                assert_eq!(high_ps, 25 * 10_000);
            }
            _ => panic!("{o:?}"),
        }
        // MR1 = 0: always low (rule 1); MR1 > rate: always high (rule 2)
        p.write((5_000_000, &mut dg), (0x1C, 4), 0);
        p.write((5_000_000, &mut dg), (0x50, 4), 2);
        assert_eq!(p.output(7_000_000, 1), PwmOut::Low);
        p.write((7_000_000, &mut dg), (0x1C, 4), 101);
        p.write((7_000_000, &mut dg), (0x50, 4), 2);
        assert_eq!(p.output(9_000_000, 1), PwmOut::High);
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn match0_interrupt_layout() {
        let mut p = Pwm::new(0);
        let mut dg = d();
        p.set_pclk(0, 100_000_000);
        p.write((0, &mut dg), (0x40, 4), 5); // MR4
        p.write((0, &mut dg), (0x14, 4), 1 << 12); // MR4 interrupt
        p.write((0, &mut dg), (0x04, 4), 1);
        p.advance(1_000_000);
        assert_eq!(p.read((1_000_000, &mut dg), (0, 4)), Some(1 << 8));
        assert!(p.irq());
    }
}
