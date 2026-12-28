// ENGMODEL-OWNER-UNIT: FU-BOARD
//! Small board parts that are not chips: the host-read switch multiplexer (open-helixlt spec
//! 02 §8.6, spec 10 §3.4), a UART terminal (consoles, MIDI DIN, the digital-link control port),
//! and an observer for outputs whose purpose the specs leave open (spec 02 §8.7).

use crate::cosim::{Chip, Io, Port, PortKind, Signal, SignalIn};
use sim_core::signal::UartChar;
use sim_core::Ps;

/// The footswitch multiplexer: three select lines from the host choose value i (0-7); sense
/// line A is low while switch i is closed, sense line B while switch i + 6 is closed (i < 6).
/// The toe switch has its own line. Switches are contacts to ground: an open switch releases
/// the line (the board pull-up makes it high). (Spec 10 §3.4.) Event index of switch k is 32 + k, the
/// toe switch is 44: origin not recorded.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct SwitchMux {
    now: Ps,
    sel: [Option<bool>; 3],
    /// Contacts 0-11 (footswitches 1-12) and 12 (toe).
    pub closed: [bool; 13],
    out: [Option<bool>; 3],
}

pub const MUX_SEL: [u32; 3] = [0, 1, 2];
pub const MUX_A: u32 = 3;
pub const MUX_B: u32 = 4;
pub const MUX_TOE: u32 = 5;

impl SwitchMux {
    // TRLC-LINKS: REQ-SIM-018
    fn select(&self) -> Option<usize> {
        let mut v = 0;
        for (i, s) in self.sel.iter().enumerate() {
            v |= (s.unwrap_or(false) as usize) << i;
            // A floating select line leaves the mux address undefined.
            s.as_ref()?;
        }
        Some(v)
    }
    // TRLC-LINKS: REQ-SIM-018
    fn update(&mut self, at: Ps, io: &mut Io<'_>) {
        let sel = self.select();
        let a = sel.is_some_and(|i| i < 6 && self.closed[i]);
        let b = sel.is_some_and(|i| i < 6 && self.closed[i + 6]);
        let t = self.closed[12];
        for (k, (port, low)) in [(MUX_A, a), (MUX_B, b), (MUX_TOE, t)]
            .into_iter()
            .enumerate()
        {
            let d = low.then_some(false);
            if self.out[k] != d {
                self.out[k] = d;
                io.drive(Port::pin(port), at, d);
            }
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    /// Close or open contact `k` (0-11 footswitches, 12 toe), from outside the board.
    pub fn set(&mut self, (k, closed): (usize, bool), at: Ps, io: &mut Io<'_>) {
        if k < self.closed.len() {
            self.closed[k] = closed;
            self.update(at.max(self.now), io);
        }
    }
}

impl Chip for SwitchMux {
    // TRLC-LINKS: REQ-SIM-021
    fn name(&self) -> &str {
        "swmux"
    }
    // TRLC-LINKS: REQ-SIM-021
    fn now(&self) -> Ps {
        self.now
    }
    // TRLC-LINKS: REQ-SIM-021
    fn run(&mut self, until: Ps, _io: &mut Io<'_>) {
        self.now = until;
    }
    // TRLC-LINKS: REQ-SIM-021
    fn next_event(&self) -> Option<Ps> {
        None
    }
    // TRLC-LINKS: REQ-SIM-021
    fn time_only(&self) -> bool {
        true
    }
    // TRLC-LINKS: REQ-SIM-018
    fn input(&mut self, SignalIn { at, port, sig }: SignalIn<'_>, io: &mut Io<'_>) {
        let l = match sig {
            Signal::Level(l) => *l,
            Signal::Weak(v) => Some(*v),
            _ => return,
        };
        if port.kind == PortKind::Pin {
            if let Some(i) = MUX_SEL.iter().position(|&p| p == port.index) {
                self.sel[i] = l;
                self.update(at, io);
            }
        }
    }
    // TRLC-LINKS: REQ-SIM-021
    fn port_by_name(&self, name: &str) -> Option<Port> {
        Some(Port::pin(match name {
            "SEL0" => 0,
            "SEL1" => 1,
            "SEL2" => 2,
            "A" => MUX_A,
            "B" => MUX_B,
            "TOE" => MUX_TOE,
            _ => return None,
        }))
    }
    crate::impl_chip_any!();
    crate::impl_chip_save!();
}

/// A UART at the far end of a line: collects what the chip sends, sends bytes typed or
/// scripted from outside at its own baud rate (8N1).
#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Terminal {
    name: String,
    now: Ps,
    pub baud: u32,
    /// Bytes received from the chip, with the time of their start bit.
    pub received: Vec<(Ps, u8)>,
    /// Bytes not yet taken by `take_text`.
    unread: Vec<u8>,
    /// Bytes waiting to be sent, and when the line is free again.
    pending: std::collections::VecDeque<u8>,
    free_at: Ps,
    pub framing_errors: u64,
}

pub const TERM_UART: Port = Port::new(PortKind::Uart, 0);

impl Terminal {
    // TRLC-LINKS: REQ-SIM-023
    pub fn new(name: &str, baud: u32) -> Self {
        Terminal {
            name: name.into(),
            now: 0,
            baud,
            received: vec![],
            unread: vec![],
            pending: Default::default(),
            free_at: 0,
            framing_errors: 0,
        }
    }
    // TRLC-LINKS: REQ-SIM-011
    fn char_ps(&self) -> Ps {
        10 * sim_core::PS_PER_S / self.baud as u64
    }
    // TRLC-LINKS: REQ-SIM-023
    /// Queue bytes to send to the chip (from the user or a script).
    pub fn type_bytes(&mut self, b: &[u8]) {
        self.pending.extend(b.iter().copied());
    }
    // TRLC-LINKS: REQ-SIM-023
    /// Received bytes since the last call.
    pub fn take_bytes(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.unread)
    }
    // TRLC-LINKS: REQ-SIM-023
    /// All received text so far, lossily decoded.
    pub fn text(&self) -> String {
        self.received.iter().map(|&(_, b)| b as char).collect()
    }
}

impl Chip for Terminal {
    // TRLC-LINKS: REQ-SIM-021
    fn name(&self) -> &str {
        &self.name
    }
    // TRLC-LINKS: REQ-SIM-021
    fn now(&self) -> Ps {
        self.now
    }
    // TRLC-LINKS: REQ-SIM-021
    fn run(&mut self, until: Ps, io: &mut Io<'_>) {
        while !self.pending.is_empty() {
            let at = self.free_at.max(self.now);
            if at > until {
                break;
            }
            let b = self.pending.pop_front().unwrap();
            io.send(
                TERM_UART,
                at,
                Signal::Uart(UartChar {
                    at,
                    data: b as u16,
                    bits: 8,
                    framing_error: false,
                    // 8N1: ten bit times per character .
                    bit_ps: sim_core::PS_PER_S / self.baud as u64,
                    parity: None,
                    stop_bits: 1,
                }),
            );
            self.free_at = at + self.char_ps();
        }
        self.now = until;
    }
    // TRLC-LINKS: REQ-SIM-021
    fn next_event(&self) -> Option<Ps> {
        (!self.pending.is_empty()).then(|| self.free_at.max(self.now))
    }
    // TRLC-LINKS: REQ-SIM-023
    fn input(&mut self, SignalIn { at, sig, .. }: SignalIn<'_>, _io: &mut Io<'_>) {
        if let Signal::Uart(c) = sig {
            if c.framing_error || c.bits != 8 {
                self.framing_errors += 1;
            }
            self.received.push((at, c.data as u8));
            self.unread.push(c.data as u8);
        }
    }
    // TRLC-LINKS: REQ-SIM-021
    fn port_by_name(&self, name: &str) -> Option<Port> {
        matches!(name, "UART" | "DIN").then_some(TERM_UART)
    }
    crate::impl_chip_any!();
    crate::impl_chip_save!();
}

/// Records the level history of wires whose purpose is unknown (spec 02 §8.7) or that only
/// matter to an observer (EXT AMP contacts, display power, the MIDI enable).
#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Observer {
    name: String,
    now: Ps,
    pins: Vec<String>,
    pub history: Vec<(Ps, usize, Option<bool>)>,
}

impl Observer {
    // TRLC-LINKS: REQ-SIM-018
    pub fn new(name: &str, pins: &[&str]) -> Self {
        Observer {
            name: name.into(),
            now: 0,
            pins: pins.iter().map(|s| s.to_string()).collect(),
            history: vec![],
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn level(&self, pin: &str) -> Option<bool> {
        let i = self.pins.iter().position(|p| p == pin)?;
        self.history
            .iter()
            .rev()
            .find(|h| h.1 == i)
            .and_then(|h| h.2)
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn pin_names(&self) -> &[String] {
        &self.pins
    }
}

impl Chip for Observer {
    // TRLC-LINKS: REQ-SIM-021
    fn name(&self) -> &str {
        &self.name
    }
    // TRLC-LINKS: REQ-SIM-021
    fn now(&self) -> Ps {
        self.now
    }
    // TRLC-LINKS: REQ-SIM-021
    fn run(&mut self, until: Ps, _io: &mut Io<'_>) {
        self.now = until;
    }
    // TRLC-LINKS: REQ-SIM-021
    fn next_event(&self) -> Option<Ps> {
        None
    }
    // TRLC-LINKS: REQ-SIM-021
    fn time_only(&self) -> bool {
        true
    }
    // TRLC-LINKS: REQ-SIM-018
    fn input(&mut self, SignalIn { at, port, sig }: SignalIn<'_>, _io: &mut Io<'_>) {
        match sig {
            Signal::Level(l) => self.history.push((at, port.index as usize, *l)),
            Signal::Weak(v) => self.history.push((at, port.index as usize, Some(*v))),
            _ => {}
        }
    }
    // TRLC-LINKS: REQ-SIM-021
    fn port_by_name(&self, name: &str) -> Option<Port> {
        self.pins
            .iter()
            .position(|p| p == name)
            .map(|i| Port::pin(i as u32))
    }
    crate::impl_chip_any!();
    crate::impl_chip_save!();
}

// TRLC-LINKS: REQ-SIM-011
/// The time a UART character's last stop bit ends (start bit, data bits, parity, stop bits).
pub fn uart_char_end(c: &UartChar) -> Ps {
    let bits = 1 + c.bits as u64 + c.parity.is_some() as u64 + c.stop_bits.max(1) as u64;
    c.at + bits * c.bit_ps
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The host chip with the mux sense lines A (P8_0) and B (PC_1) on board pull-ups, and a
    /// stand-in driving the three select lines.
    struct MuxRig {
        b: Board,
        h: crate::cosim::ChipId,
        m: crate::cosim::ChipId,
        s: crate::cosim::ChipId,
        sel: Vec<Port>,
    }

    impl MuxRig {
        fn new() -> Self {
            use crate::helix::Absent;
            use crate::host::{pin_port, HostChip};
            use lpc43xx::pins;
            let mut b = Board::new();
            let h = b.add(Box::new(HostChip::new(
                lpc43xx::chip::Lpc4350::new(Default::default()),
                (
                    crate::core::NoCore::default(),
                    crate::core::NoCore::default(),
                ),
                1 << 20,
            )));
            let m = b.add(Box::new(SwitchMux::default()));
            let s = b.add(Box::new(Absent::new("sel")));
            let sel: Vec<Port> = {
                let a = b.get_mut::<Absent>(s).unwrap();
                (0..3).map(|k| a.declare(&format!("S{k}"))).collect()
            };
            for k in 0..3 {
                b.connect(
                    &format!("sel{k}"),
                    NetKind::Wire(Pull::None),
                    &[(s, sel[k]), (m, Port::pin(MUX_SEL[k]))],
                );
            }
            for (net, pin, port) in [("a", "P8_0", MUX_A), ("b", "PC_1", MUX_B)] {
                let p = pin_port(pins::pin(pin).unwrap());
                b.connect(
                    net,
                    NetKind::Wire(Pull::Up),
                    &[(m, Port::pin(port)), (h, p)],
                );
            }
            // the firmware's set-up: GPIO function, input buffer on, pad pull-up and pull-down
            // off (UM10503 SFS: EPUN = 1, EZI = 1), so only the board pull holds a released line
            {
                let host = b.get_mut::<HostChip<crate::core::NoCore>>(h).unwrap();
                for p in ["P8_0", "PC_1"] {
                    let id = pins::pin(p).unwrap();
                    let mode = pins::gpio_of(id).unwrap().mode as u32;
                    host.chip.p.scu.set_sfs(id, mode | 1 << 4 | 1 << 6);
                }
                host.chip.invalidate();
            }
            b.power_on();
            MuxRig { b, h, m, s, sel }
        }

        /// Drive select value `v` at `at` and run 5 us; then the host's levels of lines A, B.
        fn read(&mut self, v: usize, at: Ps) -> (Option<bool>, Option<bool>) {
            let sel = self.sel.clone();
            self.b.with_chip(self.s, |_, io| {
                for (k, &p) in sel.iter().enumerate() {
                    io.drive(p, at, Some(v >> k & 1 != 0));
                }
            });
            self.b.run_until(at + 5 * sim_core::PS_PER_US);
            let host: &crate::host::HostChip<crate::core::NoCore> = self.b.get(self.h).unwrap();
            let level = |p: &str| {
                let id = lpc43xx::pins::pin(p).unwrap();
                host.chip.p.gpio.pad_level(&host.chip.p.scu, id)
            };
            (level("P8_0"), level("PC_1"))
        }
    }

    // TRLC-LINKS: REQ-SIM-017
    /// Spec 10 §3.4: the sense lines are active low and the board pull-up holds them high when
    /// a switch is open. With no switch closed the host reads both lines high (released) for
    /// every select value.
    #[test]
    fn host_reads_mux_lines_released_when_open() {
        let mut r = MuxRig::new();
        let us = sim_core::PS_PER_US;
        for v in 0..6 {
            let got = r.read(v, (10 + 10 * v as Ps) * us);
            assert_eq!(got, (Some(true), Some(true)), "select {v}");
        }
    }

    // TRLC-LINKS: REQ-SIM-017
    /// Spec 10 §3.4: a single closed footswitch pulls only its line low while its select value
    /// is set (footswitch 3 = contact 2 on line A at select 2).
    #[test]
    fn host_reads_closed_mux_switch_active_low() {
        let mut r = MuxRig::new();
        let us = sim_core::PS_PER_US;
        r.read(0, 10 * us);
        r.b.with_chip(r.m, |c, io| {
            let mux = c.as_any_mut().downcast_mut::<SwitchMux>().unwrap();
            mux.set((2, true), 100 * us, io);
        });
        for v in 0..6 {
            let got = r.read(v, (110 + 10 * v as Ps) * us);
            assert_eq!(got, (Some(v != 2), Some(true)), "select {v}");
        }
    }
    use crate::cosim::{Board, NetKind, Pull};

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn mux_reads_switch_by_select() {
        let mut b = Board::new();
        let host = b.add(Box::new(Observer::new(
            "host",
            &["s0", "s1", "s2", "a", "b", "toe"],
        )));
        let mux = b.add(Box::new(SwitchMux::default()));
        for (i, n) in ["SEL0", "SEL1", "SEL2"].iter().enumerate() {
            b.connect(
                n,
                NetKind::Wire(Pull::None),
                &[
                    (host, Port::pin(i as u32)),
                    (mux, SwitchMux::default().port_by_name(n).unwrap()),
                ],
            );
        }
        b.connect(
            "A",
            NetKind::Wire(Pull::Up),
            &[(mux, Port::pin(MUX_A)), (host, Port::pin(3))],
        );
        b.connect(
            "B",
            NetKind::Wire(Pull::Up),
            &[(mux, Port::pin(MUX_B)), (host, Port::pin(4))],
        );
        b.power_on();
        // close footswitch 8 (contact 7 = select 1 on line B)
        b.with_chip(mux, |c, io| {
            c.as_any_mut()
                .downcast_mut::<SwitchMux>()
                .unwrap()
                .set((7, true), 0, io)
        });
        // host selects 1
        b.with_chip(host, |_, io| {
            io.drive(Port::pin(0), 10, Some(true));
            io.drive(Port::pin(1), 10, Some(false));
            io.drive(Port::pin(2), 10, Some(false));
        });
        b.run_until(1_000_000);
        assert_eq!(b.net("B").unwrap().level(), Some(false));
        assert_eq!(b.net("A").unwrap().level(), Some(true));
        b.with_chip(host, |_, io| io.drive(Port::pin(0), 2_000_000, Some(false)));
        b.run_until(3_000_000);
        assert_eq!(b.net("B").unwrap().level(), Some(true));
    }

    // TRLC-LINKS: REQ-SIM-011
    #[test]
    fn terminal_sends_at_baud() {
        let mut b = Board::new();
        let o = b.add(Box::new(Terminal::new("rx", 115_200)));
        let t = b.add(Box::new(Terminal::new("tx", 115_200)));
        b.connect("u", NetKind::Channel, &[(o, TERM_UART), (t, TERM_UART)]);
        b.get_mut::<Terminal>(t).unwrap().type_bytes(b"hi");
        b.run_until(sim_core::PS_PER_MS);
        let rx: &Terminal = b.get(o).unwrap();
        assert_eq!(rx.text(), "hi");
        let dt = rx.received[1].0 - rx.received[0].0;
        assert_eq!(dt, 10 * sim_core::PS_PER_S / 115_200);
    }
}
