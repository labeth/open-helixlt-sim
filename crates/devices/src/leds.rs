// ENGMODEL-OWNER-UNIT: FU-DEVICES
//! Row-multiplexed RGB LED rings (spec 06 §6): an observer that integrates what the panel MCU
//! drives and reports each LED's colour channels as the fraction of time they are lit.
//!
//! Inputs: the row-select lines (binary slot number), an optional driver-enable line, and the
//! colour channel drives of each group (steady level or PWM waveform). In slot s, group g's
//! channels light LED s + g · slots. Brightness of a channel = time lit / time observed,
//! normalised to the multiplex duty (a channel on for its whole slot every frame reads 1.0).
//! Which channel is which colour, and the drive polarity, are board facts (spec 06 §6:
//! UNVERIFIED); [`LedMuxConfig`] makes them explicit.

use sim_core::Ps;

/// A channel drive as the observer needs it (the board converts the MCU's pad drive).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum ChannelDrive {
    Low,
    High,
    Off,
    /// High for `high_ps` of every `period_ps`.
    Pwm {
        period_ps: Ps,
        high_ps: Ps,
    },
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct LedMuxConfig {
    /// Number of row-select lines (slot = binary value, line 0 = bit 0).
    pub row_bits: usize,
    /// Slots used per frame (slot values >= slots light nothing).
    pub slots: usize,
    pub groups: usize,
    pub channels: usize,
    /// A channel lights its LED when driven high (true) or low (false).
    pub active_high: bool,
    /// The driver-enable line must be high for any LED to light (None = no enable line).
    pub enable_active_high: Option<bool>,
}

impl LedMuxConfig {
    // TRLC-LINKS: REQ-SIM-018
    /// spec 06 §6: 3 row lines, 6 slots, 2 groups of 3 channels, active-high channels,
    /// driver enable (P0.12) high = enabled.
    pub fn spec06() -> Self {
        LedMuxConfig {
            row_bits: 3,
            slots: 6,
            groups: 2,
            channels: 3,
            active_high: true,
            enable_active_high: Some(true),
        }
    }
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct LedMux {
    pub cfg: LedMuxConfig,
    rows: Vec<bool>,
    enable: bool,
    drive: Vec<ChannelDrive>,
    last: Ps,
    window_start: Ps,
    /// Lit time per LED and channel in the current window (ps).
    lit: Vec<Vec<u128>>,
}

/// Brightness of one LED: per channel 0.0-1.0.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct LedState {
    pub led: usize,
    pub channels: Vec<f64>,
}

impl LedState {
    // TRLC-LINKS: REQ-SIM-018
    pub fn is_lit(&self, threshold: f64) -> bool {
        self.channels.iter().any(|&c| c > threshold)
    }
}

impl LedMux {
    // TRLC-LINKS: REQ-SIM-018
    pub fn new(cfg: LedMuxConfig) -> Self {
        let leds = cfg.slots * cfg.groups;
        LedMux {
            rows: vec![false; cfg.row_bits],
            enable: cfg.enable_active_high.is_none(),
            drive: vec![ChannelDrive::Off; cfg.groups * cfg.channels],
            last: 0,
            window_start: 0,
            lit: vec![vec![0; cfg.channels]; leds],
            cfg,
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn slot(&self) -> usize {
        self.rows
            .iter()
            .enumerate()
            .map(|(i, &b)| (b as usize) << i)
            .sum()
    }

    // TRLC-LINKS: REQ-SIM-018
    fn duty(&self, d: ChannelDrive) -> (u128, u128) {
        let on = |high: bool| high == self.cfg.active_high;
        match d {
            ChannelDrive::Off => (0, 1),
            ChannelDrive::Low => ((on(false)) as u128, 1),
            ChannelDrive::High => ((on(true)) as u128, 1),
            ChannelDrive::Pwm { period_ps, high_ps } => {
                let h = if self.cfg.active_high {
                    high_ps
                } else {
                    period_ps - high_ps.min(period_ps)
                };
                (h as u128, period_ps.max(1) as u128)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Accumulate the interval [last, t) with the current inputs.
    fn integrate(&mut self, t: Ps) {
        if t <= self.last {
            return;
        }
        let dt = (t - self.last) as u128;
        self.last = t;
        if !self.enable {
            return;
        }
        let s = self.slot();
        if s >= self.cfg.slots {
            return;
        }
        for g in 0..self.cfg.groups {
            let led = s + g * self.cfg.slots;
            for c in 0..self.cfg.channels {
                let (n, d) = self.duty(self.drive[g * self.cfg.channels + c]);
                self.lit[led][c] += dt * n / d;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    pub fn row_line(&mut self, at: Ps, bit: usize, high: bool) {
        self.integrate(at);
        self.rows[bit] = high;
    }

    // TRLC-LINKS: REQ-SIM-018
    pub fn enable_line(&mut self, at: Ps, high: bool) {
        self.integrate(at);
        self.enable = self.cfg.enable_active_high.is_none_or(|a| a == high);
    }

    // TRLC-LINKS: REQ-SIM-018
    pub fn channel(&mut self, at: Ps, (group, ch): (usize, usize), d: ChannelDrive) {
        self.integrate(at);
        self.drive[group * self.cfg.channels + ch] = d;
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Brightness of every LED over [window start, now), normalised to the multiplex duty
    /// (1 / slots). Starts a new window.
    pub fn take_window(&mut self, now: Ps) -> Vec<LedState> {
        self.integrate(now);
        let span = (now.saturating_sub(self.window_start)).max(1) as f64;
        let share = span / self.cfg.slots as f64;
        let out = self
            .lit
            .iter()
            .enumerate()
            .map(|(led, ch)| LedState {
                led,
                channels: ch.iter().map(|&x| (x as f64 / share).min(1.0)).collect(),
            })
            .collect();
        for l in &mut self.lit {
            l.iter_mut().for_each(|x| *x = 0);
        }
        self.window_start = now;
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SLOT: Ps = 2_160_000_000; // 2.16 ms

    /// One multiplex slot `s` at `t`: LED 1 (slot 1, group 0) channel 2 at 50 % PWM, LED 7
    /// (slot 1, group 1) channel 0 on, everything else off.
    fn drive_slot(m: &mut LedMux, t: Ps, s: usize) {
        for b in 0..3 {
            m.row_line(t, b, s >> b & 1 != 0);
        }
        let (pwm, on) = if s == 1 {
            let pwm = ChannelDrive::Pwm {
                period_ps: 8_000_000,
                high_ps: 4_000_000,
            };
            (pwm, ChannelDrive::High)
        } else {
            (ChannelDrive::Low, ChannelDrive::Low)
        };
        m.channel(t, (0, 2), pwm);
        m.channel(t, (1, 0), on);
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn mux_integrates_per_slot() {
        let mut m = LedMux::new(LedMuxConfig::spec06());
        m.enable_line(0, true);
        let mut t = 0;
        for k in 0..60 {
            drive_slot(&mut m, t, k % 6);
            t += SLOT;
        }
        let w = m.take_window(t);
        assert!((w[1].channels[2] - 0.5).abs() < 1e-9);
        assert!((w[7].channels[0] - 1.0).abs() < 1e-9);
        assert!(!w[0].is_lit(0.01));
        // disabled driver: nothing lights
        m.enable_line(t, false);
        m.channel(t, (1, 0), ChannelDrive::High);
        assert!(!m.take_window(t + SLOT)[7].is_lit(0.0));
    }
}
