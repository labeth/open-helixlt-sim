// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! Prescaled 32-bit counter with match registers, shared by Timer0-3 (UM10562 chapter 24) and
//! PWM0/1 (chapter 26).
//!
//! Semantics (§24.6.4-24.6.7, Fig 140/141): the prescale counter PC increments on every PCLK;
//! the PCLK edge at which PC = PR clears PC and increments TC, so TC advances every PR + 1
//! PCLKs. A match occurs when TC becomes equal to MRn. With reset on match, the TC keeps the
//! match value for a full prescale cycle and then returns to 0 (timer mode) or 1 (PWM mode,
//! §26.6.2 "counter resets to 1") instead of incrementing. The match interrupt flag is set one
//! PCLK after the match (Fig 140); stop on match freezes TC and PC at the match (Fig 141).
//!
//! The counter is evaluated lazily: between events TC is a linear function of PCLK cycles.

use crate::timebase::Timebase;
use sim_core::Ps;

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Counter<const N: usize> {
    pub tb: Timebase,
    /// PCLK cycles (Timebase count) at which `tc`/`pc` were last made current.
    base: u64,
    pub tc: u32,
    pub pc: u32,
    pub pr: u32,
    #[cfg_attr(feature = "snapshot", serde(with = "sim_core::snap::arr"))]
    pub mr: [u32; N],
    /// Per channel: (interrupt, reset, stop) on match.
    pub mcr: u32,
    pub enabled: bool,
    pub reset_hold: bool,
    /// PWM mode: reset to 1 instead of 0.
    pub pwm_mode: bool,
    /// Counter mode (CTCR != 0): TC counts external edges, not PCLKs.
    pub count_mode: bool,
    /// Channels whose matches the owner needs as events (EMR actions, PWM edges, shadow
    /// loads). Channels with interrupt/reset/stop bits in MCR are always events.
    pub event_mask: u32,
    /// Pending match flags to raise at a time (one PCLK after the match).
    pending: Vec<(Ps, u32)>,
}

/// A match, reported to the owner for EMR / PWM output / shadow-register handling.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct MatchEvent {
    pub at: Ps,
    /// Channels whose match register equals the new TC.
    pub channels: u32,
}

impl<const N: usize> Counter<N> {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new() -> Self {
        Counter {
            tb: Timebase::new(0),
            base: 0,
            tc: 0,
            pc: 0,
            pr: 0,
            mr: [0; N],
            mcr: 0,
            enabled: false,
            reset_hold: false,
            pwm_mode: false,
            count_mode: false,
            event_mask: 0,
            pending: Vec::new(),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self, now: Ps) {
        let hz = self.tb.hz();
        *self = Counter::new();
        self.tb = Timebase::new(hz);
        self.tb.set_hz(now, hz);
        self.base = self.tb.cycles_at(now);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn mcr_bit(&self, ch: usize, k: u32) -> bool {
        self.mcr >> (3 * ch as u32 + k) & 1 != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    fn running(&self) -> bool {
        let timer_mode = self.enabled && !self.count_mode;
        timer_mode && !self.reset_hold && self.tb.hz() > 0
    }

    // TRLC-LINKS: REQ-SIM-008
    fn reset_value(&self) -> u32 {
        self.pwm_mode as u32
    }

    // TRLC-LINKS: REQ-SIM-008
    /// TC is at a value whose match has reset enabled: the next increment returns to 0/1.
    fn at_reset_point(&self) -> bool {
        (0..N).any(|ch| self.mcr_bit(ch, 1) && self.mr[ch] == self.tc)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Number of TC increments until TC next equals `v`; `reset_point` is
    /// [`Counter::at_reset_point`] (the same for every `v`, so asked once per search).
    fn incs_to(&self, v: u32, reset_point: bool) -> u64 {
        if reset_point {
            let r = self.reset_value();
            if v >= r {
                1 + (v - r) as u64
            } else {
                1 + (v as u64 + (1u64 << 32) - r as u64)
            }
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
    /// Apply `k` >= 1 increments (no match crossed except possibly at the end).
    fn apply_incs(&mut self, k: u64) {
        if self.at_reset_point() {
            self.tc = self.reset_value().wrapping_add((k - 1) as u32);
        } else {
            self.tc = self.tc.wrapping_add(k as u32);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// PCLK cycles until the k-th TC increment from the current state.
    fn cycles_for(&self, k: u64) -> u64 {
        let p = self.pr as u64 + 1;
        (p - self.pc as u64 % p) + (k - 1) * p
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Bring TC/PC up to date at `now` (no events in between: call `advance` first).
    pub fn sync(&mut self, now: Ps) {
        let c = self.tb.cycles_at(now);
        if self.running() && c > self.base {
            let n = c - self.base;
            let p = self.pr as u64 + 1;
            let k = (self.pc as u64 + n) / p;
            self.pc = ((self.pc as u64 + n) % p) as u32;
            if k > 0 {
                self.apply_incs(k);
            }
        }
        self.base = c;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Time of the next match (TC becoming equal to any MRn), if running.
    fn next_match(&self) -> Option<(Ps, u64)> {
        if !self.running() {
            return None;
        }
        let reset_point = self.at_reset_point();
        let k = (0..N)
            .filter(|&ch| self.event_mask & (1 << ch) != 0 || (self.mcr >> (3 * ch)) & 7 != 0)
            .map(|ch| self.incs_to(self.mr[ch], reset_point))
            .min()?;
        let c = self.base + self.cycles_for(k);
        self.tb.time_of(c).map(|t| (t, k))
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn next_event(&self) -> Option<Ps> {
        let mut t = self.next_match().map(|x| x.0);
        for &(p, _) in &self.pending {
            t = Some(t.map_or(p, |x: Ps| x.min(p)));
        }
        t
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn pclk_ps(&self) -> Ps {
        (sim_core::PS_PER_S / self.tb.hz().max(1)).max(1)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Process everything up to `now`; returns the interrupt flags raised and the matches.
    pub fn advance(&mut self, now: Ps, matches: &mut Vec<MatchEvent>) -> u32 {
        let mut irq = 0u32;
        loop {
            let nm = self.next_match();
            let np = self.pending.iter().map(|p| p.0).min();
            let t = [nm.map(|x| x.0), np].into_iter().flatten().min();
            let Some(t) = t else { break };
            if t > now {
                break;
            }
            if np == Some(t) {
                irq |= self.take_pending(t);
                continue;
            }
            let (t, k) = nm.unwrap();
            let c = self.base + self.cycles_for(k);
            self.apply_incs(k);
            self.pc = 0;
            self.base = c;
            self.on_match(t, matches);
        }
        self.sync(now);
        irq
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Remove the interrupt flags due at `t` from the pending list (in order) and return them.
    fn take_pending(&mut self, t: Ps) -> u32 {
        let mut irq = 0;
        let mut i = 0;
        while i < self.pending.len() {
            if self.pending[i].0 == t {
                irq |= self.pending.remove(i).1;
            } else {
                i += 1;
            }
        }
        irq
    }

    // TRLC-LINKS: REQ-SIM-008
    fn on_match(&mut self, t: Ps, matches: &mut Vec<MatchEvent>) {
        let mut chans = 0u32;
        let mut flags = 0u32;
        let mut stop = false;
        for ch in (0..N).filter(|&ch| self.mr[ch] == self.tc) {
            chans |= 1 << ch;
            if self.mcr_bit(ch, 0) {
                flags |= 1 << ch;
            }
            stop |= self.mcr_bit(ch, 2);
        }
        if flags != 0 {
            self.pending.push((t + self.pclk_ps(), flags));
        }
        if stop {
            // TC and PC freeze at the match (Fig 141). The manual clears the enable bit one
            // PCLK later; the model clears it at once (a read in that PCLK sees CEN = 0).
            self.enabled = false;
        }
        matches.push(MatchEvent {
            at: t,
            channels: chans,
        });
    }

    // TRLC-LINKS: REQ-SIM-008
    /// One external count edge in counter mode (§24.6.11): acts as one PCLK of the prescaler.
    pub fn count_edge(&mut self, t: Ps, matches: &mut Vec<MatchEvent>) {
        if !(self.enabled && !self.reset_hold && self.count_mode) {
            return;
        }
        if self.pc >= self.pr {
            self.pc = 0;
            self.apply_incs(1);
            if (0..N).any(|ch| self.mr[ch] == self.tc) {
                self.on_match(t, matches);
            }
        } else {
            self.pc += 1;
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub fn set_hz(&mut self, now: Ps, hz: u64) {
        self.sync(now);
        self.tb.set_hz(now, hz);
        self.base = self.tb.cycles_at(now);
    }
}

impl<const N: usize> Default for Counter<N> {
    // TRLC-LINKS: REQ-SIM-008
    fn default() -> Self {
        Self::new()
    }
}

// TRLC-LINKS: REQ-SIM-008
/// Counter mode (CTCR, Timer Table 546 / PWM): whether a level change to `level` on capture
/// input `m` is a counted edge.
pub fn counts_edge(ctcr: u32, m: usize, level: bool) -> bool {
    let mode = ctcr & 3;
    if mode == 0 || ((ctcr >> 2) & 3) as usize != m {
        return false;
    }
    matches!((mode, level), (3, _) | (1, true) | (2, false))
}

// TRLC-LINKS: REQ-SIM-008
/// Capture control (CCR): whether a level change to `level` on input `m` loads CRm.
pub fn captures_edge(ccr: u32, m: usize, level: bool) -> bool {
    let edge = if level { 0 } else { 1 };
    ccr >> (3 * m + edge) & 1 != 0
}
