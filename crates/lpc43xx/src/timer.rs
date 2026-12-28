// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Timer0..3 (UM10503 ch. 31): 32-bit timer/counter with prescaler, four match and four
//! capture channels, external match outputs, match-triggered DMA requests.
//!
//! Counting is exact in PCLK cycles (CLK_M4_TIMERn): at each PCLK edge PC counts up to PR, then
//! TC advances and PC restarts (Tables 784-786). A match with MRnR makes the count after
//! TC == MRn go to 0, so the period is MRn + 1 counts. MRnS stops the counter (TCR.CEN = 0).
//! The state is evaluated lazily: only matches with an action are scheduled as events.
//! DMA: a match on MR0/MR1 raises the timer's DMA request; writing the IR bit (or the DMA
//! servicing it) clears it (Table 782).

use crate::bus::{lane_read, Access, Peripheral};
use crate::diag::Diag;
use sim_core::clock::Clock;
use sim_core::Ps;

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Timer {
    pub n: u8,
    #[cfg_attr(
        feature = "snapshot",
        serde(deserialize_with = "sim_core::snap::leak_str")
    )]
    name: sim_core::StaticStr,
    clock: Option<Clock>,
    ir: u32,
    tcr: u32,
    tc: u32,
    pr: u32,
    pc: u32,
    mcr: u32,
    mr: [u32; 4],
    ccr: u32,
    cr: [u32; 4],
    emr: u32,
    ctcr: u32,
    /// PCLK cycle number up to which (tc, pc) are evaluated.
    at_cycle: u64,
    /// The TC matched a match register with MRnR: the next count goes to 0.
    reset_pending: bool,
    dma_req: [bool; 2],
    cap_in: [bool; 4],
    diag: Diag,
}

impl Timer {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(n: u8, diag: Diag) -> Self {
        Timer {
            n,
            name: ["TIMER0", "TIMER1", "TIMER2", "TIMER3"][n as usize & 3],
            clock: None,
            ir: 0,
            tcr: 0,
            tc: 0,
            pr: 0,
            pc: 0,
            mcr: 0,
            mr: [0; 4],
            ccr: 0,
            cr: [0; 4],
            emr: 0,
            ctcr: 0,
            at_cycle: 0,
            reset_pending: false,
            dma_req: [false; 2],
            cap_in: [false; 4],
            diag,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self, now: Ps) {
        let (c, n, d) = (self.clock, self.n, self.diag.clone());
        *self = Timer::new(n, d);
        self.clock = c;
        self.at_cycle = c.map_or(0, |c| c.edges_by(now));
    }

    // TRLC-LINKS: REQ-SIM-012
    /// Set the timer's PCLK (re-bases the cycle counter at `now`).
    pub fn set_pclk(&mut self, now: Ps, hz: Option<u64>) {
        if self.clock.map(|c| c.hz) == hz {
            return;
        }
        self.advance(now);
        self.clock = hz.map(Clock::new);
        self.at_cycle = self.clock.map_or(0, |c| c.edges_by(now));
    }

    // TRLC-LINKS: REQ-SIM-008
    /// TCR: counter enabled and not held in reset.
    fn tcr_enabled(&self) -> bool {
        self.tcr & 1 != 0 && self.tcr & 2 == 0
    }

    // TRLC-LINKS: REQ-SIM-008
    fn running(&self) -> bool {
        self.tcr_enabled() && self.ctcr & 3 == 0
    }

    // TRLC-LINKS: REQ-SIM-008
    /// (prescale period, cycles from the current PC to the next count).
    fn count_period(&self) -> (u64, u64) {
        let per = self.pr as u64 + 1;
        (per, per - self.pc.min(self.pr) as u64)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Distance in counts from the current TC to the next count at which something happens.
    fn counts_to_event(&self) -> u64 {
        let mut best = u64::MAX;
        for i in 0..4 {
            if (self.mcr >> (3 * i)) & 7 != 0 || (self.emr >> (4 + 2 * i)) & 3 != 0 || i < 2 {
                let d = self.counts_until(self.mr[i]);
                best = best.min(d);
            }
        }
        best
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Counts until TC equals v (1 ..= 2^32), honouring a pending reset.
    fn counts_until(&self, v: u32) -> u64 {
        if self.reset_pending {
            // Next count goes to 0, then up.
            1 + v as u64
        } else {
            let d = v.wrapping_sub(self.tc) as u64;
            if d == 0 {
                1 << 32
            } else {
                d
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// One count event (TC changes), with match processing.
    fn count(&mut self) {
        self.tc = if self.reset_pending {
            0
        } else {
            self.tc.wrapping_add(1)
        };
        self.reset_pending = false;
        for i in 0..4 {
            if self.tc == self.mr[i] {
                self.apply_match(i);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// TC reached MRi: the MCR actions, the DMA request and the external match (Table 791/792).
    fn apply_match(&mut self, i: usize) {
        let m = (self.mcr >> (3 * i)) & 7;
        if m & 1 != 0 {
            self.ir |= 1 << i;
        }
        if i < 2 {
            self.dma_req[i] = true;
        }
        if m & 2 != 0 {
            self.reset_pending = true;
        }
        if m & 4 != 0 {
            self.tcr &= !1;
        }
        self.emr = ext_match_action(self.emr, i);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Advance TC by `n` (>= 1) counts that reach no match (a pending reset restarts at 0).
    fn skip_counts(&mut self, n: u64) {
        self.tc = if self.reset_pending {
            self.reset_pending = false;
            (n - 1) as u32
        } else {
            self.tc.wrapping_add(n as u32)
        };
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Evaluate the counter up to `now`.
    pub fn advance(&mut self, now: Ps) {
        let Some(clk) = self.clock else { return };
        let target = clk.edges_by(now);
        while self.at_cycle < target {
            self.step_towards(target);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// One evaluation step: either reach `target` without a match, or perform the next
    /// interesting count.
    fn step_towards(&mut self, target: u64) {
        if !self.running() {
            self.at_cycle = target;
            return;
        }
        let (per, first) = self.count_period();
        let avail = target - self.at_cycle;
        if avail < first {
            self.pc += avail as u32;
            self.at_cycle = target;
            return;
        }
        // Number of counts we can do before the next interesting count.
        let k_event = self.counts_to_event();
        let k_avail = 1 + (avail - first) / per;
        if k_avail < k_event {
            // Plain counting, no match reached.
            self.skip_counts(k_avail);
            self.at_cycle += first + (k_avail - 1) * per;
            self.pc = (target - self.at_cycle) as u32; // < per
            self.at_cycle = target;
            return;
        }
        // Jump to just before the event count, then do it.
        let pre = k_event - 1;
        if pre > 0 {
            self.skip_counts(pre);
        }
        self.at_cycle += first + pre * per;
        self.pc = 0;
        self.count();
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Time of the next count that changes IR, EMR, TCR or a DMA request.
    pub fn next_event(&self) -> Option<Ps> {
        let clk = self.clock?;
        if !self.running() {
            return None;
        }
        let k = self.counts_to_event();
        let (per, first) = self.count_period();
        let cyc = self.at_cycle + first + (k - 1) * per;
        Some(clk.time_of_edge(cyc))
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        self.ir != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    /// DMA request of match channel 0 or 1.
    pub fn dma_req(&self, m: usize) -> bool {
        self.dma_req[m]
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn dma_done(&mut self, m: usize) {
        self.dma_req[m] = false;
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Capture or counter mode configured (the GIMA inputs matter).
    pub fn capture_used(&self) -> bool {
        self.ccr != 0 || self.ctcr & 3 != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    /// External match outputs EM0..3 (MATn.m pins when muxed).
    pub fn ext_match(&self) -> u32 {
        self.emr & 0xF
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A capture input CAPn.i changed level (from the pin through GIMA).
    pub fn capture_input(&mut self, now: Ps, i: usize, level: bool) {
        self.advance(now);
        let old = self.cap_in[i];
        self.cap_in[i] = level;
        if old == level {
            return;
        }
        self.counter_edge(i, level);
        self.capture_edge(i, level);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Counter mode: count on the selected input's edges (CTCR, Table 793).
    fn counter_edge(&mut self, i: usize, rising: bool) {
        let mode = self.ctcr & 3;
        let selected = ((self.ctcr >> 2) & 3) as usize == i;
        if mode == 0 || !selected || !self.tcr_enabled() {
            return;
        }
        let hit = match mode {
            1 => rising,
            2 => !rising,
            _ => true,
        };
        if hit {
            self.count();
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Capture (CCR, Table 789): bit 3i rising, 3i+1 falling, 3i+2 interrupt.
    fn capture_edge(&mut self, i: usize, rising: bool) {
        let c = (self.ccr >> (3 * i)) & 7;
        let edge = if rising { c & 1 } else { c & 2 };
        if edge == 0 {
            return;
        }
        self.cr[i] = self.tc;
        if c & 4 != 0 {
            self.ir |= 1 << (4 + i);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// IR write: write 1 to clear; clearing MR0/MR1 also drops their DMA request (Table 782).
    fn write_ir(&mut self, value: u32) {
        let v = value & 0xFF;
        self.ir &= !v;
        for m in 0..2 {
            if v >> m & 1 != 0 {
                self.dma_req[m] = false;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// TCR write; CRST: counters reset and held while set (Table 783).
    fn write_tcr(&mut self, value: u32) {
        self.tcr = value & 3;
        if self.tcr & 2 != 0 {
            self.tc = 0;
            self.pc = 0;
            self.reset_pending = false;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write_tc(&mut self, value: u32) {
        self.tc = value;
        self.reset_pending = false;
    }

    // TRLC-LINKS: REQ-SIM-008
    fn reserved(&self, now: Ps, what: &str, off: u32) {
        self.diag
            .misuse(now, self.name, format!("{what} reserved offset {off:#x}"));
    }
}

// TRLC-LINKS: REQ-SIM-008
/// New EMR after a match on channel i: EMCi clears, sets or toggles EMi (Table 791/792).
fn ext_match_action(emr: u32, i: usize) -> u32 {
    match (emr >> (4 + 2 * i)) & 3 {
        1 => emr & !(1 << i),
        2 => emr | 1 << i,
        3 => emr ^ 1 << i,
        _ => emr,
    }
}

type ReadReg = (u32, fn(&Timer) -> u32);
type WriteReg = (u32, fn(&mut Timer, u32));

/// Scalar registers by offset (MR and CR arrays are decoded separately).
const READ_REGS: [ReadReg; 9] = [
    (0x00, |t| t.ir),
    (0x04, |t| t.tcr),
    (0x08, |t| t.tc),
    (0x0C, |t| t.pr),
    (0x10, |t| t.pc),
    (0x14, |t| t.mcr),
    (0x28, |t| t.ccr),
    (0x3C, |t| t.emr),
    (0x70, |t| t.ctcr),
];

/// Writable scalar registers with their masks (Tables 781-793).
const WRITE_REGS: [WriteReg; 9] = [
    (0x00, Timer::write_ir),
    (0x04, Timer::write_tcr),
    (0x08, Timer::write_tc),
    (0x0C, |t, v| t.pr = v),
    (0x10, |t, v| t.pc = v),
    (0x14, |t, v| t.mcr = v & 0xFFF),
    (0x28, |t, v| t.ccr = v & 0xFFF),
    (0x3C, |t, v| t.emr = v & 0xFFF),
    (0x70, |t, v| t.ctcr = v & 0xF),
];

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
impl Peripheral for Timer {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        self.advance(a.now);
        let r = off & !3;
        let v = match r {
            0x18..=0x24 => Some(self.mr[(r - 0x18) as usize / 4]),
            0x2C..=0x38 => Some(self.cr[(r - 0x2C) as usize / 4]),
            _ => READ_REGS.iter().find(|e| e.0 == r).map(|e| (e.1)(self)),
        };
        let v = v.unwrap_or_else(|| {
            self.reserved(a.now, "read of", off);
            0
        });
        lane_read(v, off & 3, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, _size): (u32, u8), value: u32) {
        self.advance(a.now);
        let r = off & !3;
        match r {
            0x18..=0x24 => self.mr[(r - 0x18) as usize / 4] = value,
            0x2C..=0x38 => {
                self.diag
                    .misuse(a.now, self.name, "write to read-only capture register")
            }
            _ => match WRITE_REGS.iter().find(|e| e.0 == r) {
                Some(e) => (e.1)(self, value),
                None => self.reserved(a.now, "write to", off),
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::PS_PER_US;

    fn timer() -> Timer {
        let d = Diag::new();
        d.set_strict(true);
        let mut t = Timer::new(0, d);
        t.set_pclk(0, Some(1_000_000)); // 1 us per cycle
        t
    }
    fn w(t: &mut Timer, (now, off): (Ps, u32), v: u32) {
        t.write(&Access::m4(now), (off, 4), v);
    }
    fn r(t: &mut Timer, now: Ps, off: u32) -> u32 {
        t.read(&Access::m4(now), off, 4)
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn counts_with_prescaler() {
        let mut t = timer();
        w(&mut t, (0, 0x0C), 9); // PR = 9: one count per 10 cycles
        w(&mut t, (0, 0x04), 1);
        assert_eq!(r(&mut t, 95 * PS_PER_US, 0x08), 9);
        assert_eq!(r(&mut t, 95 * PS_PER_US, 0x10), 5);
        assert_eq!(r(&mut t, 100 * PS_PER_US, 0x08), 10);
        w(&mut t, (100 * PS_PER_US, 0x04), 0);
        assert_eq!(r(&mut t, 500 * PS_PER_US, 0x08), 10, "stopped");
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn match_reset_period_and_interrupt() {
        let mut t = timer();
        w(&mut t, (0, 0x18), 4); // MR0 = 4
        w(&mut t, (0, 0x14), 3); // MR0I | MR0R
        w(&mut t, (0, 0x04), 1);
        // TC = 4 after 4 cycles: interrupt.
        assert_eq!(t.next_event(), Some(4 * PS_PER_US));
        t.advance(4 * PS_PER_US);
        assert!(t.irq());
        assert_eq!(r(&mut t, 4 * PS_PER_US, 0x08), 4);
        assert_eq!(r(&mut t, 5 * PS_PER_US, 0x08), 0, "reset on the next count");
        w(&mut t, (5 * PS_PER_US, 0x00), 1);
        assert!(!t.irq());
        // Period MR0 + 1 = 5 counts: next match at 9 us.
        assert_eq!(t.next_event(), Some(9 * PS_PER_US));
        // Jump far ahead: state stays exact.
        assert_eq!(r(&mut t, 1_000_002 * PS_PER_US, 0x08), (1_000_002 - 5) % 5);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn stop_and_external_match() {
        let mut t = timer();
        w(&mut t, (0, 0x1C), 3); // MR1 = 3
        w(&mut t, (0, 0x14), 4 << 3); // MR1S
        w(&mut t, (0, 0x3C), 3 << 6); // EMC1 toggle
        w(&mut t, (0, 0x04), 1);
        t.advance(10 * PS_PER_US);
        assert_eq!(r(&mut t, 10 * PS_PER_US, 0x04), 0);
        assert_eq!(r(&mut t, 10 * PS_PER_US, 0x08), 3);
        assert_eq!(t.ext_match(), 2);
        assert!(t.dma_req(1));
        w(&mut t, (10 * PS_PER_US, 0x00), 2);
        assert!(!t.dma_req(1));
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn capture_and_counter_mode() {
        let mut t = timer();
        w(&mut t, (0, 0x28), 1 | 4); // CAP0 rising, interrupt
        w(&mut t, (0, 0x04), 1);
        t.capture_input(7 * PS_PER_US, 0, true);
        assert_eq!(r(&mut t, 8 * PS_PER_US, 0x2C), 7);
        assert_eq!(r(&mut t, 8 * PS_PER_US, 0x00), 0x10);
        // Counter mode on CAP1 both edges.
        w(&mut t, (8 * PS_PER_US, 0x70), 3 | (1 << 2));
        w(&mut t, (8 * PS_PER_US, 0x04), 2);
        w(&mut t, (8 * PS_PER_US, 0x04), 1);
        t.capture_input(9 * PS_PER_US, 1, true);
        t.capture_input(10 * PS_PER_US, 1, false);
        assert_eq!(r(&mut t, 50 * PS_PER_US, 0x08), 2);
    }
}
