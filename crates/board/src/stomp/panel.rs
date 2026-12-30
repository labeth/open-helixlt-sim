// ENGMODEL-OWNER-UNIT: FU-BOARD
//! Front-panel I2C0 stand-in for the HX Stomp (`docs/stomp-sim.md`, UM10503 ch. 45).
//!
//! Delivers 6-byte front-panel packets to LPC4350 `I2C0` slave `0x40` (framing observed in
//! simulation from the maker's firmware; not verified on a real unit).

use crate::cosim::{Chip, Io, Port, PortKind, Request, Response, SignalIn};
use sim_core::signal::I2cEvent;
use sim_core::{Ps, PS_PER_MS, PS_PER_US};

/// A timed front-panel input event delivered by [`StompPanelStandIn`] to LPC4350 `I2C0`
/// (slave 7-bit address `0x40`; framing observed in simulation, UNVERIFIED on hardware).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StompPanelEvent {
    /// Button/switch press (`pressed = true`) or release (`pressed = false`).
    /// Wire IDs: `0..=2` knobs 1..3, `3` upper knob, `4` lower knob, `5` PAGE_L, `6` VIEW,
    /// `7` ACTION, `8` PAGE_R, `9..=11` FS1..3 press, `12..=14` FS1..3 touch.
    Button { at: Ps, code: u8, pressed: bool },
    /// Rotary encoder turn (`code` `0..=4`: knobs 1..5; `delta` signed clicks).
    Encoder { at: Ps, code: u8, delta: i8 },
    /// Master Volume knob (`level` `0..=100`, percentage).
    Volume { at: Ps, level: u8 },
}

impl StompPanelEvent {
    // TRLC-LINKS: REQ-SIM-120
    fn at(&self) -> Ps {
        match *self {
            StompPanelEvent::Button { at, .. }
            | StompPanelEvent::Encoder { at, .. }
            | StompPanelEvent::Volume { at, .. } => at,
        }
    }

    // TRLC-LINKS: REQ-SIM-120
    fn packet(&self) -> [u8; 6] {
        let (typ, id, val) = match *self {
            StompPanelEvent::Button { code, pressed, .. } => (0u8, code, u8::from(pressed)),
            StompPanelEvent::Encoder { code, delta, .. } => (1u8, code, delta as u8),
            StompPanelEvent::Volume { level, .. } => (2u8, 0u8, level),
        };
        let sum = typ.wrapping_add(id).wrapping_add(val);
        [6, !sum, typ, 0, id, val]
    }
}

/// Stand-in for the HX Stomp front-panel coprocessor (I2C master sending 6-byte control
/// packets to LPC4350 `I2C0` slave `0x40`).
#[derive(Clone, Debug)]
pub struct StompPanelStandIn {
    now: Ps,
    steps: Vec<(Ps, I2cEvent)>,
    idx: usize,
    retries: u32,
    pub packets_sent: usize,
    pub acks: usize,
    pub nacks: usize,
}

const PANEL_I2C_PORT: Port = Port::new(PortKind::I2c, 0);
const PANEL_I2C_STEP_PS: Ps = 60 * PS_PER_US;
const PANEL_I2C_MAX_RETRIES: u32 = 250;

impl StompPanelStandIn {
    // TRLC-LINKS: REQ-SIM-120
    pub fn new(mut events: Vec<StompPanelEvent>) -> Self {
        events.sort_by_key(|e| e.at());
        let mut steps = Vec::with_capacity(events.len() * 8);
        let mut cursor = 0u64;
        for ev in events {
            let mut t = ev.at().max(cursor);
            steps.push((
                t,
                I2cEvent::Start {
                    addr7: 0x40,
                    read: false,
                },
            ));
            for b in ev.packet() {
                t += PANEL_I2C_STEP_PS;
                steps.push((t, I2cEvent::Write(b)));
            }
            t += PANEL_I2C_STEP_PS;
            steps.push((t, I2cEvent::Stop));
            cursor = t + 2 * PS_PER_MS;
        }
        StompPanelStandIn {
            now: 0,
            steps,
            idx: 0,
            retries: 0,
            packets_sent: 0,
            acks: 0,
            nacks: 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-120
    fn shift_after_stop(&mut self, stop_idx: usize) {
        let min_next = self.steps[stop_idx].0 + 2 * PS_PER_MS;
        let Some(next) = self.steps.get(stop_idx + 1) else {
            return;
        };
        if next.0 < min_next {
            let shift = min_next - next.0;
            for s in &mut self.steps[stop_idx + 1..] {
                s.0 += shift;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-120
    fn backoff_clock_stretch(&mut self) {
        self.retries += 1;
        for k in self.idx..self.steps.len() {
            let is_stop = matches!(self.steps[k].1, I2cEvent::Stop);
            self.steps[k].0 += PANEL_I2C_STEP_PS;
            if is_stop {
                self.shift_after_stop(k);
                break;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-120
    fn advance_step(&mut self, ev: I2cEvent, ack: Option<bool>) {
        match ack {
            Some(true) => self.acks += 1,
            Some(false) => self.nacks += 1,
            None => {}
        }
        self.retries = 0;
        if ack.is_some() && matches!(ev, I2cEvent::Stop) {
            self.packets_sent += 1;
        }
        self.idx += 1;
    }

    // TRLC-LINKS: REQ-SIM-120
    fn dispatch_event(&mut self, t: Ps, ev: I2cEvent, io: &mut Io<'_>) {
        match io.call(PANEL_I2C_PORT, t, &Request::I2c(ev)) {
            Response::I2c { ack: true, .. } => self.advance_step(ev, Some(true)),
            Response::I2c { ack: false, .. } if self.retries < PANEL_I2C_MAX_RETRIES => {
                self.backoff_clock_stretch();
            }
            Response::I2c { ack: false, .. } => self.advance_step(ev, Some(false)),
            _ => self.advance_step(ev, None),
        }
    }
}

impl Chip for StompPanelStandIn {
    // TRLC-LINKS: REQ-SIM-120
    fn name(&self) -> &str {
        "stomp-panel-standin"
    }

    // TRLC-LINKS: REQ-SIM-120
    fn now(&self) -> Ps {
        self.now
    }

    // TRLC-LINKS: REQ-SIM-120
    fn run(&mut self, until: Ps, io: &mut Io<'_>) {
        while let Some(&(t, ev)) = self.steps.get(self.idx) {
            if t > until {
                break;
            }
            self.now = t;
            self.dispatch_event(t, ev, io);
        }
        self.now = until;
    }

    // TRLC-LINKS: REQ-SIM-120
    fn next_event(&self) -> Option<Ps> {
        self.steps.get(self.idx).map(|&(t, _)| t)
    }

    // TRLC-LINKS: REQ-SIM-120
    fn input(&mut self, _: SignalIn<'_>, _io: &mut Io<'_>) {}

    // TRLC-LINKS: REQ-SIM-120
    fn port_by_name(&self, name: &str) -> Option<Port> {
        (name == "I2C0").then_some(PANEL_I2C_PORT)
    }

    crate::impl_chip_any!();
}
