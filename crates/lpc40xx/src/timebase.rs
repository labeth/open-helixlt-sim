// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! Exact cycle counting for a clock whose frequency changes at run time (PCLK, CCLK).

use sim_core::{Ps, PS_PER_S};

#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Timebase {
    hz: u64,
    t0: Ps,
    c0: u64,
}

impl Timebase {
    // TRLC-LINKS: REQ-SIM-012
    pub fn new(hz: u64) -> Self {
        Timebase { hz, t0: 0, c0: 0 }
    }
    // TRLC-LINKS: REQ-SIM-012
    pub fn hz(&self) -> u64 {
        self.hz
    }
    // TRLC-LINKS: REQ-SIM-012
    /// Whole cycles completed by time `t` (t >= the last rebase).
    pub fn cycles_at(&self, t: Ps) -> u64 {
        if t <= self.t0 || self.hz == 0 {
            return self.c0;
        }
        // the same quotient in 64 bits when the product fits (a 128-bit division is a
        // library call, and this runs for every peripheral step)
        let dt = t - self.t0;
        match dt.checked_mul(self.hz) {
            Some(p) => self.c0 + p / PS_PER_S,
            None => self.c0 + (dt as u128 * self.hz as u128 / PS_PER_S as u128) as u64,
        }
    }
    // TRLC-LINKS: REQ-SIM-012
    /// Earliest time at which `c` cycles have completed (None if the clock is stopped).
    pub fn time_of(&self, c: u64) -> Option<Ps> {
        if c <= self.c0 {
            return Some(self.t0);
        }
        if self.hz == 0 {
            return None;
        }
        let n = c - self.c0;
        Some(match n.checked_mul(PS_PER_S) {
            Some(d) => self.t0 + d.div_ceil(self.hz),
            None => self.t0 + (n as u128 * PS_PER_S as u128).div_ceil(self.hz as u128) as Ps,
        })
    }
    // TRLC-LINKS: REQ-SIM-012
    pub fn set_hz(&mut self, t: Ps, hz: u64) {
        let t = t.max(self.t0);
        self.c0 = self.cycles_at(t);
        self.t0 = t;
        self.hz = hz;
    }
}

// TRLC-LINKS: REQ-SIM-012
/// Duration of `num/den` cycles of a `hz` clock, in ps (rounded down).
pub fn cycles_ps(num: u128, den: u128, hz: u64) -> Ps {
    if hz == 0 || den == 0 {
        return Ps::MAX / 4;
    }
    (num * PS_PER_S as u128 / (den * hz as u128)) as Ps
}

#[cfg(test)]
mod tests {
    use super::*;
    // TRLC-LINKS: REQ-SIM-012
    // TRLC-LINKS: REQ-SIM-012
    /// The 64-bit fast paths give the 128-bit results, also next to the overflow edge.
    #[test]
    fn fast_paths_match_wide_arithmetic() {
        for hz in [
            1,
            12_000_000,
            96_000_000,
            120_000_000,
            204_000_001,
            u32::MAX as u64,
        ] {
            let tb = Timebase::new(hz);
            let edge = u64::MAX / hz;
            let near = [
                edge - 1,
                edge,
                edge.saturating_add(1),
                edge.saturating_mul(3),
            ];
            for dt in [1, 999, 1_000_000, 3_333_333_333].into_iter().chain(near) {
                let wide = (dt as u128 * hz as u128 / PS_PER_S as u128) as u64;
                assert_eq!(tb.cycles_at(dt), wide, "cycles_at hz {hz} dt {dt}");
            }
            let edge = u64::MAX / PS_PER_S;
            for c in [1, 7, 96, edge - 1, edge, edge + 1, edge * 5]
                .into_iter()
                .filter(|&c| c as u128 * PS_PER_S as u128 / (hz as u128) < Ps::MAX as u128)
            {
                let wide = (c as u128 * PS_PER_S as u128).div_ceil(hz as u128) as Ps;
                assert_eq!(tb.time_of(c), Some(wide), "time_of hz {hz} c {c}");
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-012
    #[test]
    fn rebase_keeps_count() {
        let mut tb = Timebase::new(96_000_000);
        let t = 1_000_000; // 1 µs = 96 cycles
        assert_eq!(tb.cycles_at(t), 96);
        tb.set_hz(t, 12_000_000);
        assert_eq!(tb.cycles_at(t + 1_000_000), 108);
        assert_eq!(tb.time_of(108), Some(t + 1_000_000));
        assert_eq!(tb.time_of(97), Some(t + 83_334));
    }
}
