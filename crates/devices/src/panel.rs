// ENGMODEL-OWNER-UNIT: FU-DEVICES
//! Front-panel inputs: contact switches and quadrature rotary encoders, seen by the panel MCU
//! as line levels (spec 06 §5.1, §5.3).
//!
//! A script of user actions (press, release, hold, turn) is queued with times; the panel turns
//! it into time-ordered line changes that the board applies to the MCU pins. A switch is an
//! active-low contact to ground with the MCU's pull-up (released = line high). An encoder has
//! two lines A and B carrying a 2-bit Gray code s = 2·A + B; one quadrature cycle in the
//! positive direction is 00 → 10 → 11 → 01 → 00 (the direction spec 06 §5.3 counts as +1).
//! Contact bounce can be added per switch.

use sim_core::Ps;
use std::collections::BTreeMap;

/// One input line of the panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Line {
    Switch(usize),
    EncoderA(usize),
    EncoderB(usize),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct LineChange {
    pub at: Ps,
    pub line: Line,
    /// Electrical level (true = high).
    pub high: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Action {
    Switch {
        n: usize,
        pressed: bool,
    },
    /// One Gray-code edge of encoder n (+1 or −1 quarter cycle).
    EncEdge {
        n: usize,
        dir: i8,
    },
}

/// Contact bounce: after each press or release the contact toggles `count` extra times,
/// `interval` apart, before settling.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Bounce {
    pub count: u32,
    pub interval: Ps,
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Panel {
    pressed: Vec<bool>,
    bounce: Vec<Bounce>,
    enc: Vec<u8>,
    queue: BTreeMap<(Ps, u64), Action>,
    seq: u64,
    changes: Vec<LineChange>,
    /// Applied user actions, for test reports: (time, description).
    pub log: Vec<(Ps, String)>,
}

/// Gray sequence for +1 quarter steps: index → state 2A + B.
const GRAY: [u8; 4] = [0b00, 0b10, 0b11, 0b01];

impl Panel {
    // TRLC-LINKS: REQ-SIM-018
    /// `switches` contacts and `encoders` encoders, all released, encoders at state 00.
    pub fn new(switches: usize, encoders: usize) -> Self {
        Panel {
            pressed: vec![false; switches],
            bounce: vec![Bounce::default(); switches],
            enc: vec![0; encoders],
            queue: BTreeMap::new(),
            seq: 0,
            changes: Vec::new(),
            log: Vec::new(),
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    pub fn switches(&self) -> usize {
        self.pressed.len()
    }

    // TRLC-LINKS: REQ-SIM-018
    pub fn encoders(&self) -> usize {
        self.enc.len()
    }

    // TRLC-LINKS: REQ-SIM-018
    pub fn set_bounce(&mut self, n: usize, b: Bounce) {
        self.bounce[n] = b;
    }

    // TRLC-LINKS: REQ-SIM-018
    fn push(&mut self, at: Ps, a: Action) {
        self.queue.insert((at, self.seq), a);
        self.seq += 1;
    }

    // ------------------------------------------------------------ script

    // TRLC-LINKS: REQ-SIM-018
    pub fn press(&mut self, at: Ps, n: usize) {
        assert!(n < self.pressed.len(), "switch {n} does not exist");
        self.push(at, Action::Switch { n, pressed: true });
    }

    // TRLC-LINKS: REQ-SIM-018
    pub fn release(&mut self, at: Ps, n: usize) {
        assert!(n < self.pressed.len(), "switch {n} does not exist");
        self.push(at, Action::Switch { n, pressed: false });
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Press at `at`, release `hold` later.
    pub fn hold(&mut self, at: Ps, n: usize, hold: Ps) {
        self.press(at, n);
        self.release(at + hold, n);
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Turn encoder `n` by `cycles` quadrature cycles (sign = direction), one Gray edge every
    /// `edge` ps starting at `at`. Returns the time of the last edge.
    pub fn turn(&mut self, (at, edge): (Ps, Ps), n: usize, cycles: i32) -> Ps {
        assert!(n < self.enc.len(), "encoder {n} does not exist");
        let dir = if cycles >= 0 { 1 } else { -1 };
        let mut t = at;
        for _ in 0..cycles.unsigned_abs() * 4 {
            self.push(t, Action::EncEdge { n, dir });
            t += edge;
        }
        t.saturating_sub(edge)
    }

    // ------------------------------------------------------------ time

    // TRLC-LINKS: REQ-SIM-018
    pub fn next_event(&self) -> Option<Ps> {
        self.queue.keys().next().map(|k| k.0)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Apply every action due at or before `now`.
    pub fn advance(&mut self, now: Ps) {
        while let Some((&(t, s), &a)) = self.queue.iter().next() {
            if t > now {
                break;
            }
            self.queue.remove(&(t, s));
            self.apply(t, a);
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn apply(&mut self, t: Ps, a: Action) {
        match a {
            Action::Switch { n, pressed } => self.switch(t, n, pressed),
            Action::EncEdge { n, dir } => self.enc_edge(t, n, dir),
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Switch `n` changes state at `t`, followed by its contact bounce.
    fn switch(&mut self, t: Ps, n: usize, pressed: bool) {
        if self.pressed[n] == pressed {
            return;
        }
        self.pressed[n] = pressed;
        self.switch_line(t, n, !pressed);
        self.log.push((
            t,
            format!(
                "switch {n} {}",
                if pressed { "pressed" } else { "released" }
            ),
        ));
        let b = self.bounce[n];
        for k in 0..b.count {
            // bounce toggles the contact, ending in the new state
            let level = if k % 2 == 0 { pressed } else { !pressed };
            self.switch_line(t + (k as Ps + 1) * b.interval, n, level);
        }
        if b.count % 2 == 1 {
            self.switch_line(t + (b.count as Ps + 1) * b.interval, n, !pressed);
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn switch_line(&mut self, at: Ps, n: usize, high: bool) {
        self.changes.push(LineChange {
            at,
            line: Line::Switch(n),
            high,
        });
    }

    // TRLC-LINKS: REQ-SIM-018
    /// One Gray-code step of encoder `n` in direction `dir`: the A and B lines that change.
    fn enc_edge(&mut self, t: Ps, n: usize, dir: i8) {
        let i = GRAY.iter().position(|&g| g == self.enc[n]).unwrap();
        let ni = (i as i32 + dir as i32).rem_euclid(4) as usize;
        let (old, new) = (self.enc[n], GRAY[ni]);
        self.enc[n] = new;
        if (old ^ new) & 2 != 0 {
            self.changes.push(LineChange {
                at: t,
                line: Line::EncoderA(n),
                high: new & 2 != 0,
            });
        }
        if (old ^ new) & 1 != 0 {
            self.changes.push(LineChange {
                at: t,
                line: Line::EncoderB(n),
                high: new & 1 != 0,
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Line changes produced since the last call, in time order.
    pub fn take_changes(&mut self) -> Vec<LineChange> {
        let mut v = std::mem::take(&mut self.changes);
        v.sort_by_key(|c| c.at);
        v
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Current electrical level of a line.
    pub fn level(&self, line: Line) -> bool {
        match line {
            Line::Switch(n) => !self.pressed[n],
            Line::EncoderA(n) => self.enc[n] & 2 != 0,
            Line::EncoderB(n) => self.enc[n] & 1 != 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    pub fn is_pressed(&self, n: usize) -> bool {
        self.pressed[n]
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Encoder state 2·A + B.
    pub fn encoder_state(&self, n: usize) -> u8 {
        self.enc[n]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn switch_press_release_lines() {
        let mut p = Panel::new(20, 8);
        p.hold(1000, 3, 5000);
        assert_eq!(p.next_event(), Some(1000));
        p.advance(1000);
        assert_eq!(
            p.take_changes(),
            vec![LineChange {
                at: 1000,
                line: Line::Switch(3),
                high: false
            }]
        );
        assert!(p.is_pressed(3));
        p.advance(10_000);
        assert_eq!(
            p.take_changes(),
            vec![LineChange {
                at: 6000,
                line: Line::Switch(3),
                high: true
            }]
        );
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn encoder_gray_sequence_and_direction() {
        let mut p = Panel::new(0, 1);
        let last = p.turn((0, 100), 0, 1);
        assert_eq!(last, 300);
        let mut states = vec![];
        for t in [0, 100, 200, 300] {
            p.advance(t);
            states.push(p.encoder_state(0));
        }
        assert_eq!(states, vec![0b10, 0b11, 0b01, 0b00]);
        p.take_changes();
        p.turn((1000, 100), 0, -1);
        p.advance(1000);
        assert_eq!(p.encoder_state(0), 0b01);
        let c = p.take_changes();
        assert_eq!(
            c,
            vec![LineChange {
                at: 1000,
                line: Line::EncoderB(0),
                high: true
            }]
        );
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn bounce_ends_in_new_state() {
        let mut p = Panel::new(1, 0);
        p.set_bounce(
            0,
            Bounce {
                count: 3,
                interval: 10,
            },
        );
        p.press(0, 0);
        p.advance(0);
        let c = p.take_changes();
        let levels: Vec<bool> = c.iter().map(|x| x.high).collect();
        assert_eq!(levels, vec![false, true, false, true, false]);
        assert!(!c.last().unwrap().high);
    }
}
