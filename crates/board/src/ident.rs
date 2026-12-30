// ENGMODEL-OWNER-UNIT: FU-BOARD
//! Identity device on the host's 2-wire bus (P2_3 data, P2_4 clock). The specs do not
//! describe it. The start-up transactions were seen in runs of the maker's firmware in the
//! simulator; the origin of the pins, the framing and the answers is not recorded. The serial
//! number is the 32-bit one of spec 11 §2, which leaves open where a unit stores it.
//!
//! Only the start-up reads are modelled: a status/configuration byte, then four bytes of
//! serial number at the location that byte selects. The device answers them as a sealed part
//! (configuration byte 0x00) holding the board's serial number. Every other command, address
//! or extra byte is not acknowledged and is counted ([`IdentStats`]); write and verify-type
//! commands are never accepted (a firmware must never send them).
//!
//! Bus framing (open-drain data with a board pull-up, clock driven by the host): START (data
//! falls while the clock is high), bytes MSB first with the bit sampled on the rising clock
//! edge and a ninth clock for the acknowledge (receiver pulls data low), STOP (data rises
//! while the clock is high). A read is START, command, [address], then data bytes from the
//! device, which the host acknowledges except for the last one, STOP.
//! Commands (UNVERIFIED on hardware): `0xBE` reads the configuration byte;
//! `0xBD` + address `0x10` reads the serial of a sealed part, `0xB1` + address `0x2A` that of
//! an unsealed one (little-endian, 4 bytes).

use crate::cosim::{Chip, Io, Port, Signal, SignalIn};
use sim_core::Ps;

/// Configuration byte of a sealed part (low three bits 0).
pub const CONFIG_SEALED: u8 = 0x00;
const CMD_CONFIG: u8 = 0xBE;
const CMD_SERIAL_SEALED: (u8, u8) = (0xBD, 0x10);
const CMD_SERIAL_UNSEALED: (u8, u8) = (0xB1, 0x2A);

/// Host pins of the bus: clock, data (origin not recorded).
pub const HOST_PINS: [&str; 2] = ["P2_4", "P2_3"];

pub const IDENT_SCL: u32 = 0;
pub const IDENT_SDA: u32 = 1;

/// What the host asked of the device.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct IdentStats {
    /// Bytes delivered for the modelled reads.
    pub reads: u64,
    /// Commands, addresses or extra bytes that are not modelled (not acknowledged, or read as
    /// 0xFF past the end of a modelled field).
    pub unsupported: u64,
    /// The first of them: (time, command, address or 0xFFFF if none yet).
    pub first_unsupported: Option<(Ps, u8, u16)>,
}

/// How a transaction ended for the device.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum TxnOutcome {
    /// Every byte was a modelled one.
    #[default]
    Ok,
    /// The command byte was not acknowledged.
    CmdRefused,
    /// The address byte was not acknowledged.
    AddrRefused,
    /// The host read past the modelled field (0xFF delivered).
    Overrun,
    /// START and STOP without a command byte.
    Empty,
}

impl TxnOutcome {
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-021
    pub fn name(self) -> &'static str {
        match self {
            TxnOutcome::Ok => "ok",
            TxnOutcome::CmdRefused => "cmd_refused",
            TxnOutcome::AddrRefused => "addr_refused",
            TxnOutcome::Overrun => "overrun",
            TxnOutcome::Empty => "empty",
        }
    }
}

/// One transaction from START to STOP (or the next START): command and address bytes the
/// host sent (whether acknowledged or not), data bytes the device delivered, and the outcome.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct IdentTxn {
    pub start: Ps,
    pub cmd: Option<u8>,
    pub addr: Option<u8>,
    pub len: u32,
    pub outcome: TxnOutcome,
}

/// Bound of [`IdentDevice::txns`].
pub const TXNS_MAX: usize = 4096;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Phase {
    /// Waiting for START (or ignoring the rest of a refused transaction).
    Idle,
    /// Receiving bit `n` (0-7) of a byte from the host; 8 = the acknowledge clock.
    Rx { n: u8, byte: u8, ack: bool },
    /// Sending bit `n` of `byte`; 8 = the host's acknowledge clock.
    Tx { n: u8, byte: u8 },
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct IdentDevice {
    now: Ps,
    scl: bool,
    sda: bool,
    /// Our drive on the data line: Some(false) pulls it low, None releases it.
    out: Option<bool>,
    phase: Phase,
    cmd: Option<u8>,
    /// Bytes still to send for the current read, the next one first.
    data: Vec<u8>,
    pub serial: u32,
    pub config: u8,
    pub stats: IdentStats,
    /// The transaction in progress.
    txn: Option<IdentTxn>,
    /// Finished transactions since power-on (at most [`TXNS_MAX`]; the run report groups them
    /// by site). Saved in snapshots, like [`Self::stats`], so a run resumed from a snapshot
    /// reports sites that add up to its `ident:` counts.
    pub txns: Vec<IdentTxn>,
    /// Transactions not kept because [`TXNS_MAX`] was reached.
    pub txns_dropped: u64,
    /// Optional extra `(cmd, addr, response_bytes)` read entries (empty on Helix LT).
    #[cfg_attr(feature = "snapshot", serde(default))]
    pub extra_reads: Vec<(u8, u8, Vec<u8>)>,
    /// When true, accept any address on command `0xB1` not matched above and return zero bytes
    /// (used by HX Stomp board stand-in; false on Helix LT).
    #[cfg_attr(feature = "snapshot", serde(default))]
    pub allow_any_b1: bool,
}

impl IdentDevice {
    // TRLC-LINKS: REQ-SIM-018
    pub fn new(serial: u32) -> Self {
        IdentDevice {
            now: 0,
            scl: true,
            sda: true,
            out: None,
            phase: Phase::Idle,
            cmd: None,
            data: vec![],
            serial,
            config: CONFIG_SEALED,
            stats: IdentStats::default(),
            txn: None,
            txns: Vec::new(),
            txns_dropped: 0,
            extra_reads: Vec::new(),
            allow_any_b1: false,
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    fn drive(&mut self, at: Ps, low: bool, io: &mut Io<'_>) {
        let d = low.then_some(false);
        if self.out != d {
            self.out = d;
            io.drive(Port::pin(IDENT_SDA), at, d);
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    fn end_txn(&mut self) {
        if let Some(mut t) = self.txn.take() {
            if t.cmd.is_none() {
                t.outcome = TxnOutcome::Empty;
            }
            if self.txns.len() < TXNS_MAX {
                self.txns.push(t);
            } else {
                self.txns_dropped += 1;
            }
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    fn txn_outcome(&mut self, o: TxnOutcome) {
        if let Some(t) = self.txn.as_mut() {
            if t.outcome == TxnOutcome::Ok {
                t.outcome = o;
            }
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    fn unsupported(&mut self, at: Ps, addr: Option<u8>) {
        self.stats.unsupported += 1;
        let cmd = self.cmd.unwrap_or(0);
        let a = addr.map_or(0xFFFF, u16::from);
        self.stats.first_unsupported.get_or_insert((at, cmd, a));
    }
    // TRLC-LINKS: REQ-SIM-018
    /// A byte from the host is complete: Some(true) acknowledges it, and a read then follows.
    fn byte_in(&mut self, at: Ps, b: u8) -> bool {
        match self.cmd {
            None => self.command_byte(at, b),
            Some(c) => self.address_byte(at, c, b),
        }
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-018
    /// The first byte of a transaction: the configuration read and the two serial-read
    /// commands are acknowledged, anything else is refused and counted.
    fn command_byte(&mut self, at: Ps, b: u8) -> bool {
        self.cmd = Some(b);
        if let Some(t) = self.txn.as_mut() {
            t.cmd = Some(b);
        }
        match b {
            CMD_CONFIG => {
                self.data = vec![self.config];
                true
            }
            c if c == CMD_SERIAL_SEALED.0
                || c == CMD_SERIAL_UNSEALED.0
                || self.extra_reads.iter().any(|(ec, _, _)| *ec == c) =>
            {
                true
            }
            _ => {
                self.unsupported(at, None);
                self.txn_outcome(TxnOutcome::CmdRefused);
                false
            }
        }
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-018
    /// Data bytes returned for `(c, b)`, or `None` if the address is not modelled.
    fn lookup_address(&self, c: u8, b: u8) -> Option<Vec<u8>> {
        if (c, b) == CMD_SERIAL_SEALED || (c, b) == CMD_SERIAL_UNSEALED {
            return Some(self.serial.to_le_bytes().to_vec());
        }
        if let Some((_, _, bytes)) = self
            .extra_reads
            .iter()
            .find(|(ec, ea, _)| *ec == c && *ea == b)
        {
            return Some(bytes.clone());
        }
        (self.allow_any_b1 && c == CMD_SERIAL_UNSEALED.0).then(|| vec![0u8; 8])
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-018
    /// The address byte after command `c`: the serial locations are acknowledged (the serial
    /// is then read little-endian), any other address is refused and counted.
    fn address_byte(&mut self, at: Ps, c: u8, b: u8) -> bool {
        if let Some(t) = self.txn.as_mut() {
            t.addr.get_or_insert(b);
        }
        if let Some(bytes) = self.lookup_address(c, b) {
            self.data = bytes;
            true
        } else {
            self.unsupported(at, Some(b));
            self.txn_outcome(TxnOutcome::AddrRefused);
            false
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    fn next_data(&mut self, at: Ps) -> u8 {
        if let Some(t) = self.txn.as_mut() {
            t.len += 1;
        }
        if self.data.is_empty() {
            self.unsupported(at, None);
            self.txn_outcome(TxnOutcome::Overrun);
            0xFF
        } else {
            self.stats.reads += 1;
            self.data.remove(0)
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    fn reading(&self) -> bool {
        self.cmd == Some(CMD_CONFIG) || (self.cmd.is_some() && !self.data.is_empty())
    }
    // TRLC-LINKS: REQ-SIM-018
    fn clock(&mut self, at: Ps, rising: bool, io: &mut Io<'_>) {
        match self.phase {
            Phase::Rx { n, byte, ack } => self.rx_clock((at, rising), (n, byte, ack), io),
            Phase::Tx { n, byte } => self.tx_clock((at, rising), (n, byte), io),
            Phase::Idle => {}
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    /// A clock edge while receiving: bits are sampled on rising edges; after the eighth the
    /// device answers with its acknowledge, which it releases at the end of the ninth clock.
    fn rx_clock(
        &mut self,
        (at, rising): (Ps, bool),
        (n, byte, ack): (u8, u8, bool),
        io: &mut Io<'_>,
    ) {
        match (n, rising) {
            (0..=7, true) => {
                let byte = byte << 1 | self.sda as u8;
                self.phase = Phase::Rx {
                    n: n + 1,
                    byte,
                    ack,
                };
            }
            (8, false) if self.out.is_none() => self.answer_byte(at, byte, io),
            (8, false) if ack => self.ack_clock_end(at, io),
            _ => {}
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    /// Eighth falling edge: answer with the acknowledge for the ninth clock (or go idle when
    /// the byte is refused).
    fn answer_byte(&mut self, at: Ps, byte: u8, io: &mut Io<'_>) {
        let ack = self.byte_in(at, byte);
        self.phase = Phase::Rx {
            n: 8,
            byte,
            ack: true,
        };
        if ack {
            self.drive(at, true, io);
        } else {
            self.phase = Phase::Idle;
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    /// End of the acknowledge clock: release the line, then send the first data byte of a read
    /// or receive the next byte.
    fn ack_clock_end(&mut self, at: Ps, io: &mut Io<'_>) {
        self.drive(at, false, io);
        if self.reading() {
            self.send_next(at, io);
        } else {
            self.phase = Phase::Rx {
                n: 0,
                byte: 0,
                ack: false,
            };
        }
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-018
    /// Present the MSB of the next data byte.
    fn send_next(&mut self, at: Ps, io: &mut Io<'_>) {
        let b = self.next_data(at);
        self.drive(at, b & 0x80 == 0, io);
        self.phase = Phase::Tx { n: 0, byte: b };
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-018
    /// A clock edge while sending: the next bit on each falling edge, the host's acknowledge
    /// sampled on the ninth rising edge, the next byte after it.
    fn tx_clock(&mut self, (at, rising): (Ps, bool), (n, byte): (u8, u8), io: &mut Io<'_>) {
        match (n, rising) {
            (0..=7, false) => {
                // bit n was sampled on the rising edge: present the next one
                let n = n + 1;
                // n == 8: release for the host's acknowledge
                self.drive(at, n < 8 && byte << n & 0x80 == 0, io);
                self.phase = Phase::Tx { n, byte };
            }
            (8, true) => {
                // not acknowledged: the host wants no more
                self.phase = if self.sda {
                    Phase::Idle
                } else {
                    Phase::Tx { n: 9, byte }
                };
            }
            (9, false) => self.send_next(at, io),
            _ => {}
        }
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-021
    /// A data line change while the clock is high and the device is not driving: START (data
    /// falls; also a repeated START) or STOP (data rises).
    fn data_edge(&mut self, at: Ps, l: bool) {
        self.sda = l;
        if !self.scl || self.out.is_some() {
            return;
        }
        self.end_txn();
        self.cmd = None;
        self.data.clear();
        if l {
            self.phase = Phase::Idle;
        } else {
            self.txn = Some(IdentTxn {
                start: at,
                ..IdentTxn::default()
            });
            self.phase = Phase::Rx {
                n: 0,
                byte: 0,
                ack: false,
            };
        }
    }
}

impl Chip for IdentDevice {
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-021
    fn name(&self) -> &str {
        "ident"
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-021
    fn now(&self) -> Ps {
        self.now
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-021
    fn run(&mut self, until: Ps, _io: &mut Io<'_>) {
        self.now = until;
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-021
    fn next_event(&self) -> Option<Ps> {
        None
    }
    // TRLC-LINKS: REQ-SIM-021
    fn time_only(&self) -> bool {
        true
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-021
    fn input(&mut self, SignalIn { at, port, sig }: SignalIn<'_>, io: &mut Io<'_>) {
        let l = match sig {
            Signal::Level(l) => l.unwrap_or(true),
            Signal::Weak(v) => *v,
            _ => return,
        };
        match port.index {
            IDENT_SCL if l != self.scl => {
                self.scl = l;
                self.clock(at, l, io);
            }
            IDENT_SDA if l != self.sda => self.data_edge(at, l),
            _ => {}
        }
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-021
    fn port_by_name(&self, name: &str) -> Option<Port> {
        Some(Port::pin(match name {
            "SCL" => IDENT_SCL,
            "SDA" => IDENT_SDA,
            _ => return None,
        }))
    }
    crate::impl_chip_any!();
    crate::impl_chip_save!();
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cosim::{Board, ChipId, NetKind, Pull};
    use crate::helix::Absent;
    use sim_core::PS_PER_US;

    /// A bit-banging host on the two lines, as the module doc describes the bus.
    struct Host {
        b: Board,
        h: ChipId,
        d: ChipId,
        scl: Port,
        sda: Port,
        t: Ps,
    }

    impl Host {
        fn new(serial: u32) -> Self {
            let mut b = Board::new();
            let d = b.add(Box::new(IdentDevice::new(serial)));
            let h = b.add(Box::new(Absent::new("host")));
            let scl = b.get_mut::<Absent>(h).unwrap().declare("SCL");
            let sda = b.get_mut::<Absent>(h).unwrap().declare("SDA");
            b.connect(
                "clk",
                NetKind::Wire(Pull::None),
                &[(h, scl), (d, Port::pin(IDENT_SCL))],
            );
            b.connect(
                "dat",
                NetKind::Wire(Pull::Up),
                &[(h, sda), (d, Port::pin(IDENT_SDA))],
            );
            b.power_on();
            let mut s = Host {
                b,
                h,
                d,
                scl,
                sda,
                t: 0,
            };
            s.set(true, None);
            s
        }
        /// Drive the clock and the data line (None = released, the pull-up holds it high).
        fn set(&mut self, clk: bool, dat: Option<bool>) {
            self.t += 2 * PS_PER_US;
            let (t, scl, sda) = (self.t, self.scl, self.sda);
            self.b.with_chip(self.h, |_, io| {
                io.drive(scl, t, Some(clk));
                io.drive(sda, t, dat.filter(|v| !v));
            });
            self.b.run_until(self.t + PS_PER_US);
        }
        /// The data line as the host reads it.
        fn data(&self) -> bool {
            let a: &Absent = self.b.get(self.h).unwrap();
            a.received
                .iter()
                .rev()
                .find(|r| r.1 == "SDA")
                .is_none_or(|r| match &r.2 {
                    Signal::Level(l) => l.unwrap_or(true),
                    Signal::Weak(v) => *v,
                    _ => true,
                })
        }
        fn start(&mut self) {
            self.set(true, None);
            self.set(true, Some(false));
            self.set(false, Some(false));
        }
        fn stop(&mut self) {
            self.set(false, Some(false));
            self.set(true, Some(false));
            self.set(true, None);
        }
        /// Send a byte; true if the device acknowledged it.
        fn send(&mut self, b: u8) -> bool {
            for i in (0..8).rev() {
                let v = Some(b >> i & 1 == 1);
                self.set(false, v);
                self.set(true, v);
                self.set(false, v);
            }
            self.set(false, None);
            self.set(true, None);
            let ack = !self.data();
            self.set(false, None);
            ack
        }
        fn recv(&mut self, last: bool) -> u8 {
            let mut b = 0u8;
            for _ in 0..8 {
                self.set(false, None);
                self.set(true, None);
                b = b << 1 | self.data() as u8;
                self.set(false, None);
            }
            let a = if last { None } else { Some(false) };
            self.set(false, a);
            self.set(true, a);
            self.set(false, a);
            self.set(false, None);
            b
        }
        fn read(&mut self, cmd: u8, addr: Option<u8>, n: usize) -> Option<Vec<u8>> {
            self.start();
            if !self.send(cmd) {
                self.stop();
                return None;
            }
            if let Some(a) = addr {
                if !self.send(a) {
                    self.stop();
                    return None;
                }
            }
            let v = (0..n).map(|k| self.recv(k + 1 == n)).collect();
            self.stop();
            Some(v)
        }
        fn stats(&self) -> IdentStats {
            self.b.get::<IdentDevice>(self.d).unwrap().stats.clone()
        }
    }

    // TRLC-LINKS: REQ-SIM-017
    /// The start-up reads: configuration byte (sealed), then the serial at the
    /// sealed location, little-endian; the unsealed location gives the same serial.
    #[test]
    fn start_up_reads() {
        let mut h = Host::new(1_234_567);
        assert_eq!(h.read(0xBE, None, 1), Some(vec![CONFIG_SEALED]));
        assert_eq!(
            h.read(0xBD, Some(0x10), 4),
            Some(1_234_567u32.to_le_bytes().to_vec())
        );
        assert_eq!(
            h.read(0xB1, Some(0x2A), 4),
            Some(1_234_567u32.to_le_bytes().to_vec())
        );
        assert_eq!(
            h.stats(),
            IdentStats {
                reads: 9,
                unsupported: 0,
                first_unsupported: None
            }
        );
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Anything else is refused (no acknowledge) and counted: write and verify-type commands,
    /// other addresses, reading past a field.
    #[test]
    fn other_commands_are_refused_and_counted() {
        let mut h = Host::new(7);
        assert_eq!(h.read(0xBA, Some(0x00), 1), None);
        assert_eq!(h.read(0xB0, Some(0x10), 1), None);
        assert_eq!(h.read(0xBD, Some(0x11), 1), None);
        assert_eq!(h.read(0xBE, None, 2), Some(vec![CONFIG_SEALED, 0xFF]));
        let s = h.stats();
        assert_eq!(s.unsupported, 4, "{s:?}");
        assert_eq!(
            s.first_unsupported.map(|f| (f.1, f.2)),
            Some((0xBA, 0xFFFF))
        );
        let t: Vec<_> =
            h.b.get::<IdentDevice>(h.d)
                .unwrap()
                .txns
                .iter()
                .map(|t| (t.cmd, t.addr, t.len, t.outcome))
                .collect();
        assert_eq!(
            t,
            vec![
                (Some(0xBA), None, 0, TxnOutcome::CmdRefused),
                (Some(0xB0), None, 0, TxnOutcome::CmdRefused),
                (Some(0xBD), Some(0x11), 0, TxnOutcome::AddrRefused),
                (Some(0xBE), None, 2, TxnOutcome::Overrun),
            ],
            "one record per transaction"
        );
    }

    // TRLC-LINKS: REQ-SIM-020
    /// A snapshot keeps the finished transactions with the counts, so a resumed run reports
    /// sites that add up to its `ident:` line.
    #[cfg(feature = "snapshot")]
    #[test]
    fn transactions_survive_a_snapshot() {
        let mut h = Host::new(7);
        assert_eq!(h.read(0xBA, Some(0x00), 1), None);
        assert_eq!(h.read(0xBE, None, 1), Some(vec![CONFIG_SEALED]));
        let d = h.b.get::<IdentDevice>(h.d).unwrap();
        assert_eq!(d.txns.len(), 2);
        let data = Chip::save(d).unwrap();
        let mut n = IdentDevice::new(0);
        Chip::load(&mut n, &data).unwrap();
        assert_eq!(n.txns, d.txns);
        assert_eq!(n.stats, d.stats);
        assert_eq!(n.txns_dropped, d.txns_dropped);
    }
}
