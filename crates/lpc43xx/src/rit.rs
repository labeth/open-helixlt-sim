// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Repetitive Interrupt Timer (UM10503 ch. 34): a 32-bit counter at PCLK (CLK_M4_RITIMER)
//! compared with COMPVAL under MASK; on a match RITINT is set and, with RITENCLR, the counter
//! restarts from 0 on the next clock (Tables 845-848).

use crate::bus::{lane_read, Access, Peripheral};
use crate::diag::Diag;
use sim_core::clock::Clock;
use sim_core::Ps;

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Rit {
    clock: Option<Clock>,
    compval: u32,
    mask: u32,
    ctrl: u32,
    counter: u32,
    at_cycle: u64,
    reset_pending: bool,
    /// Cached next match time (next_masked is not cheap and next_event is called often).
    next_at: Option<Ps>,
    diag: Diag,
}

// TRLC-LINKS: REQ-SIM-008
/// Smallest y >= x with (y & !m) == v (v already masked), or None if none below 2^32.
pub fn next_masked(x: u64, v: u32, m: u32) -> Option<u32> {
    if x > u32::MAX as u64 {
        return None;
    }
    let x = x as u32;
    if x & !m == v {
        return Some(x);
    }
    // Greedy from the top bit, with backtracking to the last free bit where x had 0.
    let mut y = 0u32;
    let mut cand: Option<u32> = None;
    for i in (0..32).rev() {
        let bit = 1u32 << i;
        let xi = x & bit != 0;
        if m & bit != 0 {
            // Setting this free bit to 1 (where x has 0) gives a larger number; rest minimal.
            cand = (!xi).then(|| (y | bit) | (v & (bit - 1))).or(cand);
            y |= x & bit;
            continue;
        }
        let vi = v & bit != 0;
        if vi != xi {
            return vi.then(|| y | bit | (v & (bit - 1))).or(cand);
        }
        y |= v & bit;
    }
    Some(y)
}

impl Rit {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(diag: Diag) -> Self {
        Rit {
            clock: None,
            compval: 0xFFFF_FFFF,
            mask: 0,
            ctrl: 0xC,
            counter: 0,
            at_cycle: 0,
            reset_pending: false,
            next_at: None,
            diag,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self, now: Ps) {
        let (c, d) = (self.clock, self.diag.clone());
        *self = Rit::new(d);
        self.clock = c;
        self.at_cycle = c.map_or(0, |c| c.edges_by(now));
        self.update_next();
    }
    // TRLC-LINKS: REQ-SIM-012
    pub fn set_pclk(&mut self, now: Ps, hz: Option<u64>) {
        if self.clock.map(|c| c.hz) == hz {
            return;
        }
        self.advance(now);
        self.clock = hz.map(Clock::new);
        self.at_cycle = self.clock.map_or(0, |c| c.edges_by(now));
        self.update_next();
    }
    // TRLC-LINKS: REQ-SIM-008
    fn running(&self) -> bool {
        self.ctrl & 8 != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    fn target(&self) -> u32 {
        self.compval & !self.mask
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Counts from now until the counter next equals a match value.
    fn counts_to_match(&self) -> u64 {
        if self.reset_pending {
            // next count -> 0
            return 1 + next_masked(0, self.target(), self.mask).map_or(1 << 32, |y| y as u64);
        }
        let x = self.counter as u64 + 1;
        match next_masked(x, self.target(), self.mask) {
            Some(y) => y as u64 - self.counter as u64,
            None => {
                // Wraps through 0.
                let y = next_masked(0, self.target(), self.mask).unwrap() as u64;
                (1u64 << 32) - self.counter as u64 + y
            }
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    fn count(&mut self) {
        self.counter = if self.reset_pending {
            0
        } else {
            self.counter.wrapping_add(1)
        };
        self.reset_pending = false;
        if self.counter & !self.mask == self.target() {
            self.ctrl |= 1;
            if self.ctrl & 2 != 0 {
                self.reset_pending = true;
            }
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn advance(&mut self, now: Ps) {
        self.advance_inner(now);
        self.update_next();
    }
    // TRLC-LINKS: REQ-SIM-008
    fn advance_inner(&mut self, now: Ps) {
        let Some(clk) = self.clock else { return };
        let target = clk.edges_by(now);
        while self.at_cycle < target {
            if !self.running() {
                self.at_cycle = target;
                return;
            }
            let avail = target - self.at_cycle;
            let k = self.counts_to_match();
            if avail < k {
                self.add_counts(avail);
                self.at_cycle = target;
                return;
            }
            if k > 1 {
                self.add_counts(k - 1);
            }
            self.at_cycle += k;
            self.count();
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Count `n` cycles without a match (after a match-clear the counter restarts at 0).
    fn add_counts(&mut self, n: u64) {
        self.counter = if self.reset_pending {
            self.reset_pending = false;
            (n - 1) as u32
        } else {
            self.counter.wrapping_add(n as u32)
        };
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn next_event(&self) -> Option<Ps> {
        self.next_at
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Recompute the cached next match time after any state change.
    fn update_next(&mut self) {
        self.next_at = self.compute_next();
    }
    // TRLC-LINKS: REQ-SIM-008
    fn compute_next(&self) -> Option<Ps> {
        let clk = self.clock?;
        if !self.running() || self.ctrl & 1 != 0 && self.ctrl & 2 == 0 {
            // A set flag without auto-clear: further matches change nothing visible.
            return None;
        }
        Some(clk.time_of_edge(self.at_cycle + self.counts_to_match()))
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        self.ctrl & 1 != 0
    }
}

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
impl Peripheral for Rit {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        self.advance(a.now);
        let v = match off & !3 {
            0x0 => self.compval,
            0x4 => self.mask,
            0x8 => self.ctrl,
            0xC => self.counter,
            _ => {
                self.diag
                    .misuse(a.now, "RIT", format!("read of reserved offset {off:#x}"));
                0
            }
        };
        lane_read(v, off & 3, size)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, _size): (u32, u8), value: u32) {
        self.advance(a.now);
        match off & !3 {
            0x0 => self.compval = value,
            0x4 => self.mask = value,
            // RITINT: write 1 to clear (Table 847).
            0x8 => self.ctrl = (value & 0xE) | (self.ctrl & 1 & !(value & 1)),
            0xC => {
                self.counter = value;
                self.reset_pending = false;
            }
            _ => self
                .diag
                .misuse(a.now, "RIT", format!("write to reserved offset {off:#x}")),
        }
        self.update_next();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::PS_PER_US;

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn masked_search() {
        assert_eq!(next_masked(5, 8, 0), Some(8));
        assert_eq!(next_masked(9, 8, 0), None);
        // Low 4 bits free, upper fixed to 0x10: 0x10..0x1F.
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn masked_search_free_bits() {
        assert_eq!(next_masked(0x13, 0x10, 0xF), Some(0x13));
        assert_eq!(next_masked(0x05, 0x10, 0xF), Some(0x10));
        assert_eq!(next_masked(0x25, 0x10, 0xF), None);
        // Bit 4 free, others fixed to 0x1: {0x01, 0x11}.
        assert_eq!(next_masked(0x02, 0x01, 0x10), Some(0x11));
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn periodic_with_clear() {
        let d = Diag::new();
        d.set_strict(true);
        let mut r = Rit::new(d);
        r.set_pclk(0, Some(1_000_000));
        let a = Access::m4(0);
        r.write(&a, (0x0, 4), 9);
        r.write(&a, (0x8, 4), 0xA); // RITEN | RITENCLR
        assert_eq!(r.next_event(), Some(9 * PS_PER_US));
        r.advance(9 * PS_PER_US);
        assert!(r.irq());
        r.write(&Access::m4(9 * PS_PER_US), (0x8, 4), 0xB);
        assert!(!r.irq());
        // Period 10 counts (0..9).
        assert_eq!(r.next_event(), Some(19 * PS_PER_US));
        assert_eq!(r.read(&Access::m4(25 * PS_PER_US), 0xC, 4), 5);
    }
}
