// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! I2C0/I2C1 bus interfaces (UM10503 ch. 45), master mode.
//!
//! The LPC I2C state machine: software sets STA/STO/AA in CONSET, clears SI through CONCLR, and
//! the interface performs the next bus action, then sets SI with a status code in STAT
//! (master transmitter 0x08/0x10/0x18/0x20/0x28/0x30, master receiver 0x40/0x48/0x50/0x58,
//! idle 0xF8). Bus actions take bit time = (SCLH + SCLL) PCLK cycles (§45.7.5): START and STOP
//! one bit time, an address or data byte with its acknowledge nine. The targets are reached
//! through `Ext::i2c_target(bus, addr7)` as `sim_core::signal::I2cTarget`; an address nobody
//! answers is not acknowledged. Slave mode: the interface is an `I2cTarget` for an external
//! master (own addresses ADR0-3 with MASK0-3, general call), status codes 0x60/0x68/0x70/0x80/
//! 0x88/0x90/0x98/0xA0/0xA8/0xB8/0xC0/0xC8 (Tables 1093, 1094). The model answers each bus event
//! from the current AA/DAT at once: clock stretching while SI is set is not modelled (the
//! external master is not held off). Monitor mode and arbitration loss are not modelled.

use crate::bus::{lane_read, Access, Peripheral};
use crate::chip::Ext;
use crate::diag::Diag;
use sim_core::signal::{I2cEvent, I2cTarget};
use sim_core::{Ps, PS_PER_S};

const AA: u32 = 1 << 2;
const SI: u32 = 1 << 3;
const STO: u32 = 1 << 4;
const STA: u32 = 1 << 5;
const I2EN: u32 = 1 << 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Action {
    Start,
    /// STOP, then a START if `restart`.
    Stop {
        restart: bool,
    },
    /// Address byte in DAT.
    Address,
    Write,
    Read {
        ack: bool,
    },
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct I2c {
    pub bus: u8,
    #[cfg_attr(
        feature = "snapshot",
        serde(deserialize_with = "sim_core::snap::leak_str")
    )]
    name: sim_core::StaticStr,
    conset: u32,
    stat: u32,
    dat: u32,
    adr: [u32; 4],
    mask: [u32; 4],
    sclh: u32,
    scll: u32,
    mmctrl: u32,
    data_buffer: u32,
    pclk: Option<u64>,
    pending: Option<(Ps, Action)>,
    /// Address of the target in the current transfer.
    addr7: u8,
    diag: Diag,
}

impl I2c {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(bus: u8, diag: Diag) -> Self {
        I2c {
            bus,
            name: if bus == 0 { "I2C0" } else { "I2C1" },
            conset: 0,
            stat: 0xF8,
            dat: 0,
            adr: [0; 4],
            mask: [0; 4],
            sclh: 4,
            scll: 4,
            mmctrl: 0,
            data_buffer: 0,
            pclk: None,
            pending: None,
            addr7: 0,
            diag,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self) {
        let (p, b, d) = (self.pclk, self.bus, self.diag.clone());
        *self = I2c::new(b, d);
        self.pclk = p;
    }
    // TRLC-LINKS: REQ-SIM-012
    /// I2C_PCLK: CLK_APB1_I2C0 / CLK_APB3_I2C1.
    pub fn set_clock(&mut self, hz: Option<u64>) {
        self.pclk = hz;
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// SCL bit rate in Hz.
    pub fn bit_hz(&self) -> Option<u64> {
        let d = (self.sclh + self.scll) as u64;
        if d == 0 {
            return None;
        }
        Some(self.pclk? / d)
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn bit_ps(&self) -> Ps {
        self.bit_hz().map_or(10_000_000, |f| PS_PER_S / f.max(1))
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        self.conset & SI != 0 && self.conset & I2EN != 0
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub fn next_event(&self) -> Option<Ps> {
        self.pending.map(|p| p.0)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Decide the next bus action after software cleared SI or set STA.
    fn kick(&mut self, now: Ps) {
        let busy = self.conset & SI != 0 || self.pending.is_some();
        if self.conset & I2EN == 0 || busy {
            return;
        }
        if let Some((d, a)) = self.next_action() {
            self.pending = Some((now + d, a));
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The bus action (and its duration) the current state and CONSET call for.
    fn next_action(&mut self) -> Option<(Ps, Action)> {
        let b = self.bit_ps();
        match self.stat {
            0xF8 => self.idle_action(b),
            0x08 | 0x10 => Some((9 * b, Action::Address)),
            0x18 | 0x20 | 0x28 | 0x30 => {
                Some(self.stop_or_start(b).unwrap_or((9 * b, Action::Write)))
            }
            0x40 | 0x50 => Some((
                9 * b,
                Action::Read {
                    ack: self.conset & AA != 0,
                },
            )),
            0x48 | 0x58 => self.stop_or_start(b),
            // Slave: after a STOP/repeated START (0xA0) the interface returns to idle; other
            // slave states wait for the external master (§45.10.4-45.10.5).
            0xA0 => {
                self.stat = 0xF8;
                None
            }
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Idle: STA starts; STO in the idle state just clears (no bus action).
    fn idle_action(&mut self, b: Ps) -> Option<(Ps, Action)> {
        if self.conset & STA != 0 {
            return Some((b, Action::Start));
        }
        self.conset &= !STO;
        None
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// STO (then a START if STA too) or a repeated START, if requested.
    fn stop_or_start(&self, b: Ps) -> Option<(Ps, Action)> {
        let sta = self.conset & STA != 0;
        if self.conset & STO != 0 {
            Some((b, Action::Stop { restart: sta }))
        } else if sta {
            Some((b, Action::Start))
        } else {
            None
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub fn advance(&mut self, now: Ps, ext: &mut dyn Ext) {
        for _ in 0..64 {
            let Some((at, act)) = self.pending else {
                return;
            };
            if at > now {
                return;
            }
            self.pending = None;
            self.perform(at, act, ext);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The bus action ends at `at`: the targets see it, STAT and SI follow.
    fn perform(&mut self, at: Ps, act: Action, ext: &mut dyn Ext) {
        match act {
            Action::Start => {
                // A repeated START from a data state gives 0x10, from idle 0x08.
                self.stat = if self.stat == 0xF8 { 0x08 } else { 0x10 };
                self.conset |= SI;
            }
            Action::Stop { restart } => self.send_stop(at, restart, ext),
            Action::Address => self.send_address(at, ext),
            Action::Write => {
                let ack = self.bus_event(ext, (at, I2cEvent::Write(self.dat as u8)), &mut 0);
                self.stat = if ack { 0x28 } else { 0x30 };
                self.conset |= SI;
            }
            Action::Read { ack } => self.receive_byte(at, ack, ext),
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// STOP on the bus (idle 0xF8, no SI); a pending STA follows as a START.
    fn send_stop(&mut self, at: Ps, restart: bool, ext: &mut dyn Ext) {
        self.bus_event(ext, (at, I2cEvent::Stop), &mut 0);
        self.conset &= !STO;
        self.stat = 0xF8;
        if restart {
            self.pending = Some((at + self.bit_ps(), Action::Start));
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// An event to the addressed target; false (not acknowledged) if nobody answers.
    fn bus_event(&self, ext: &mut dyn Ext, (at, ev): (Ps, I2cEvent), out: &mut u8) -> bool {
        ext.i2c_target(self.bus, self.addr7)
            .is_some_and(|t| t.event(at, ev, out))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// SLA+R/W from DAT: 0x18/0x20 (write) or 0x40/0x48 (read) by the acknowledge.
    fn send_address(&mut self, at: Ps, ext: &mut dyn Ext) {
        let sla = self.dat as u8;
        self.addr7 = sla >> 1;
        let read = sla & 1 != 0;
        let start = I2cEvent::Start {
            addr7: self.addr7,
            read,
        };
        let ack = self.bus_event(ext, (at, start), &mut 0);
        self.stat = match (read, ack) {
            (false, true) => 0x18,
            (false, false) => 0x20,
            (true, true) => 0x40,
            (true, false) => 0x48,
        };
        self.conset |= SI;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// A data byte from the target (0xFF if nobody drives the bus), then ACK or NACK.
    fn receive_byte(&mut self, at: Ps, ack: bool, ext: &mut dyn Ext) {
        let mut out = 0xFF;
        self.bus_event(ext, (at, I2cEvent::Read { ack }), &mut out);
        self.dat = out as u32;
        self.data_buffer = out as u32;
        self.stat = if ack { 0x50 } else { 0x58 };
        self.conset |= SI;
    }
}

impl Peripheral for I2c {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        let o = off & !3;
        let v = match o {
            0x020..=0x028 => Some(self.adr[((o - 0x1C) / 4) as usize]),
            0x030..=0x03C => Some(self.mask[((o - 0x30) / 4) as usize]),
            _ => READ_REGS.iter().find(|e| e.0 == o).map(|e| (e.1)(self)),
        };
        let v = v.unwrap_or_else(|| {
            self.diag.misuse(
                a.now,
                self.name,
                format!("read of reserved offset {off:#x}"),
            );
            0
        });
        lane_read(v, off & 3, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, _size): (u32, u8), value: u32) {
        let o = off & !3;
        match o {
            0x020..=0x028 => self.adr[((o - 0x1C) / 4) as usize] = value & 0xFF,
            0x030..=0x03C => self.mask[((o - 0x30) / 4) as usize] = value & 0xFE,
            _ => {
                let Some(e) = WRITE_REGS.iter().find(|e| e.0 == o) else {
                    self.diag.misuse(
                        a.now,
                        self.name,
                        format!("write to reserved/read-only offset {off:#x}"),
                    );
                    return;
                };
                (e.1)(self, a.now, value);
            }
        }
        self.kick(a.now);
    }
}

impl I2c {
    // TRLC-LINKS: REQ-SIM-008
    /// Own address match (ADRn with MASKn, Table 1089/1092); general call if ADRn bit 0.
    fn own(&self, addr7: u8) -> Option<bool> {
        for i in 0..4 {
            let a = (self.adr[i] >> 1) as u8;
            let m = (self.mask[i] >> 1) as u8;
            if (addr7 ^ a) & !m & 0x7F == 0 && self.adr[i] & 0xFE != 0 {
                return Some(false);
            }
            if addr7 == 0 && self.adr[i] & 1 != 0 {
                return Some(true);
            }
        }
        None
    }
    // TRLC-LINKS: REQ-SIM-008
    fn slave_si(&mut self, stat: u32) {
        self.stat = stat;
        self.conset |= SI;
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Addressed as a slave (Tables 1093, 1094).
    fn in_slave(&self) -> bool {
        matches!(
            self.stat,
            0x60 | 0x68
                | 0x70
                | 0x78
                | 0x80
                | 0x88
                | 0x90
                | 0x98
                | 0xA8
                | 0xB0
                | 0xB8
                | 0xC0
                | 0xC8
        )
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// START with an address from the external master: own address (0x60/0xA8) or general
    /// call (0x70) when AA is set and the interface is free.
    fn slave_start(&mut self, addr7: u8, read: bool) -> bool {
        if self.in_slave() {
            // Repeated START while addressed: 0xA0 first.
            self.slave_si(0xA0);
        }
        let free = self.stat == 0xF8 || self.stat == 0xA0;
        if self.conset & AA == 0 || !free {
            return false;
        }
        let Some(stat) = slave_address_stat(self.own(addr7), read) else {
            return false;
        };
        self.dat = ((addr7 as u32) << 1) | u32::from(read);
        self.data_buffer = self.dat;
        self.slave_si(stat);
        true
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// A data byte from the external master, acknowledged by AA.
    fn slave_write(&mut self, b: u8) -> bool {
        let (ack, nack) = match self.stat {
            0x60 | 0x80 => (0x80, 0x88),
            0x70 | 0x90 => (0x90, 0x98),
            _ => return false,
        };
        let aa = self.conset & AA != 0;
        self.dat = b as u32;
        self.data_buffer = self.dat;
        self.slave_si(if aa { ack } else { nack });
        aa
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The external master reads DAT; 0xC8: last byte sent with AA = 0 but the master
    /// acknowledged.
    fn slave_read(&mut self, ack: bool, out: &mut u8) -> bool {
        if !matches!(self.stat, 0xA8 | 0xB0 | 0xB8) {
            *out = 0xFF;
            return false;
        }
        *out = self.dat as u8;
        self.slave_si(match (ack, self.conset & AA != 0) {
            (true, true) => 0xB8,
            (true, false) => 0xC8,
            (false, _) => 0xC0,
        });
        true
    }
    // TRLC-LINKS: REQ-SIM-008
    /// CONCLR: AAC, SIC, STAC, I2ENC (Table 1086); disabling aborts any bus action.
    fn write_conclr(&mut self, value: u32) {
        self.conset &= !(value & (AA | SI | STA | I2EN));
        if value & I2EN != 0 {
            self.pending = None;
            self.stat = 0xF8;
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    fn write_mmctrl(&mut self, now: Ps, value: u32) {
        self.mmctrl = value & 7;
        if value & 1 != 0 {
            self.diag
                .unimpl(now, self.name, "monitor mode not modelled");
        }
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// SCLH/SCLL below the minimum while enabled is reported.
    fn check_scl(&self, now: Ps) {
        if self.sclh + self.scll < 8 && self.conset & I2EN != 0 {
            self.diag.misuse(
                now,
                self.name,
                "SCLH + SCLL below the minimum of 8 (§45.7.5)",
            );
        }
    }
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
/// Slave status after an address match: own SLA+W 0x60, general call 0x70, own SLA+R 0xA8
/// (`own`: Some(general call)); None when not addressed.
fn slave_address_stat(own: Option<bool>, read: bool) -> Option<u32> {
    match (own?, read) {
        (false, false) => Some(0x60),
        (true, false) => Some(0x70),
        (false, true) => Some(0xA8),
        (true, true) => None,
    }
}

type ReadReg = (u32, fn(&I2c) -> u32);
type WriteReg = (u32, fn(&mut I2c, Ps, u32));

/// Scalar registers (Table 1083); ADR1-3 and MASK0-3 are decoded separately.
const READ_REGS: [ReadReg; 9] = [
    (0x000, |i| i.conset),
    (0x004, |i| i.stat),
    (0x008, |i| i.dat),
    (0x00C, |i| i.adr[0]),
    (0x010, |i| i.sclh),
    (0x014, |i| i.scll),
    (0x018, |_| 0),
    (0x01C, |i| i.mmctrl),
    (0x02C, |i| i.data_buffer),
];

/// Writable scalar registers; CONSET cannot set SI.
const WRITE_REGS: [WriteReg; 7] = [
    (0x000, |i, _, v| i.conset |= v & (AA | STO | STA | I2EN)),
    (0x008, |i, _, v| i.dat = v & 0xFF),
    (0x00C, |i, _, v| i.adr[0] = v & 0xFF),
    (0x010, |i, now, v| {
        i.sclh = v & 0xFFFF;
        i.check_scl(now);
    }),
    (0x014, |i, now, v| {
        i.scll = v & 0xFFFF;
        i.check_scl(now);
    }),
    (0x018, |i, _, v| i.write_conclr(v)),
    (0x01C, I2c::write_mmctrl),
];

impl I2c {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Clock stretching (UM10503 §45.10.4): while SI is set in a slave state (or at 0xA0
    /// STOP/repeated-START), the hardware holds SCL low until software clears SI.
    fn is_clock_stretching(&self) -> bool {
        self.conset & SI != 0 && (self.in_slave() || self.stat == 0xA0)
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn slave_stop(&mut self) -> bool {
        if self.in_slave() {
            self.slave_si(0xA0);
        }
        true
    }
}

// TRLC-LINKS: REQ-SIM-008
impl I2cTarget for I2c {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn event(&mut self, _at: Ps, ev: I2cEvent, out: &mut u8) -> bool {
        if self.conset & I2EN == 0 || self.is_clock_stretching() {
            return false;
        }
        match ev {
            I2cEvent::Start { addr7, read } => self.slave_start(addr7, read),
            I2cEvent::Write(b) => self.slave_write(b),
            I2cEvent::Read { ack } => self.slave_read(ack, out),
            I2cEvent::Stop => self.slave_stop(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::signal::I2cTarget;

    /// A target at 0x50 with a register pointer (EEPROM-like).
    struct Eeprom {
        ptr: u8,
        mem: [u8; 256],
        first: bool,
        log: Vec<I2cEvent>,
    }
    impl I2cTarget for Eeprom {
        fn event(&mut self, _at: Ps, ev: I2cEvent, out: &mut u8) -> bool {
            self.log.push(ev);
            match ev {
                I2cEvent::Start { .. } => {
                    self.first = true;
                    true
                }
                I2cEvent::Write(b) => {
                    if self.first {
                        self.ptr = b;
                        self.first = false;
                    } else {
                        self.mem[self.ptr as usize] = b;
                        self.ptr = self.ptr.wrapping_add(1);
                    }
                    true
                }
                I2cEvent::Read { .. } => {
                    *out = self.mem[self.ptr as usize];
                    self.ptr = self.ptr.wrapping_add(1);
                    true
                }
                I2cEvent::Stop => true,
            }
        }
    }
    struct E(Eeprom);
    impl Ext for E {
        fn i2c_target(&mut self, bus: u8, addr7: u8) -> Option<&mut dyn I2cTarget> {
            (bus == 0 && addr7 == 0x50).then_some(&mut self.0 as &mut dyn I2cTarget)
        }
    }

    fn run(i: &mut I2c, e: &mut E, t: &mut Ps) -> u32 {
        let n = i.next_event().expect("bus action pending");
        *t = n;
        i.advance(n, e);
        i.read(&Access::m4(n), 0x004, 4)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    #[test]
    fn master_write_then_read_with_repeated_start() {
        let mut i = I2c::new(0, Diag::new());
        i.set_clock(Some(12_000_000));
        let mut e = E(Eeprom {
            ptr: 0,
            mem: [0; 256],
            first: false,
            log: vec![],
        });
        e.0.mem[0x11] = 0xAB;
        let mut t = 0;
        let w = |i: &mut I2c, (t, o): (Ps, u32), v: u32| i.write(&Access::m4(t), (o, 4), v);
        w(&mut i, (0, 0x010), 60);
        w(&mut i, (0, 0x014), 60); // 100 kHz
        assert_eq!(i.bit_hz(), Some(100_000));
        w(&mut i, (0, 0x000), I2EN | STA);
        assert_eq!(run(&mut i, &mut e, &mut t), 0x08);
        assert_eq!(t, 10_000_000, "START takes one bit time");
        assert!(i.irq());
        w(&mut i, (t, 0x008), 0xA0);
        w(&mut i, (t, 0x018), STA | SI);
        assert_eq!(run(&mut i, &mut e, &mut t), 0x18);
        w(&mut i, (t, 0x008), 0x10);
        w(&mut i, (t, 0x018), SI);
        assert_eq!(run(&mut i, &mut e, &mut t), 0x28);
        // Repeated start, SLA+R, read two bytes (ACK, then NACK), STOP.
        w(&mut i, (t, 0x000), STA);
        w(&mut i, (t, 0x018), SI);
        assert_eq!(run(&mut i, &mut e, &mut t), 0x10);
        w(&mut i, (t, 0x008), 0xA1);
        w(&mut i, (t, 0x018), STA | SI);
        assert_eq!(run(&mut i, &mut e, &mut t), 0x40);
        e.0.ptr = 0x11;
        w(&mut i, (t, 0x000), AA);
        w(&mut i, (t, 0x018), SI);
        assert_eq!(run(&mut i, &mut e, &mut t), 0x50);
        assert_eq!(i.read(&Access::m4(t), 0x008, 4), 0xAB);
        w(&mut i, (t, 0x018), AA | SI);
        assert_eq!(run(&mut i, &mut e, &mut t), 0x58);
        w(&mut i, (t, 0x000), STO);
        w(&mut i, (t, 0x018), SI);
        assert_eq!(run(&mut i, &mut e, &mut t), 0xF8);
        assert_eq!(i.read(&Access::m4(t), 0x000, 4) & STO, 0);
        assert_eq!(*e.0.log.last().unwrap(), I2cEvent::Stop);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    #[test]
    fn slave_receive_and_transmit() {
        let d = Diag::new();
        let mut i = I2c::new(0, d);
        let a = Access::m4(0);
        i.write(&a, (0x00C, 4), 0x42 << 1); // own address 0x42
        i.write(&a, (0x000, 4), I2EN | AA);
        let mut b = 0u8;
        assert!(i.event(
            0,
            I2cEvent::Start {
                addr7: 0x42,
                read: false
            },
            &mut b
        ));
        assert_eq!(i.read(&a, 0x004, 4), 0x60);
        i.write(&a, (0x018, 4), SI);
        assert!(i.event(1, I2cEvent::Write(0x5A), &mut b));
        assert_eq!((i.read(&a, 0x004, 4), i.read(&a, 0x008, 4)), (0x80, 0x5A));
        i.write(&a, (0x018, 4), SI);
        assert!(i.event(2, I2cEvent::Stop, &mut b));
        assert_eq!(i.read(&a, 0x004, 4), 0xA0);
        i.write(&a, (0x018, 4), SI);
        assert_eq!(i.read(&a, 0x004, 4), 0xF8);
        // Read by the master: DAT goes out.
        assert!(
            !i.event(
                3,
                I2cEvent::Start {
                    addr7: 0x43,
                    read: true
                },
                &mut b
            ),
            "other address"
        );
        assert!(i.event(
            3,
            I2cEvent::Start {
                addr7: 0x42,
                read: true
            },
            &mut b
        ));
        assert_eq!(i.read(&a, 0x004, 4), 0xA8);
        i.write(&a, (0x008, 4), 0x77);
        i.write(&a, (0x018, 4), SI);
        assert!(i.event(4, I2cEvent::Read { ack: false }, &mut b));
        assert_eq!((b, i.read(&a, 0x004, 4)), (0x77, 0xC0));
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    #[test]
    fn slave_clock_stretching_holds_dat() {
        let mut i = I2c::new(0, Diag::new());
        let a = Access::m4(0);
        i.write(&a, (0x00C, 4), 0x42 << 1);
        i.write(&a, (0x000, 4), I2EN | AA);
        let mut b = 0u8;
        assert!(i.event(
            0,
            I2cEvent::Start {
                addr7: 0x42,
                read: false
            },
            &mut b
        ));
        i.write(&a, (0x018, 4), SI);
        assert!(i.event(1, I2cEvent::Write(0x5A), &mut b));
        // While SI is set, another incoming byte is held off and must not clobber DAT.
        assert!(!i.event(2, I2cEvent::Write(0x99), &mut b));
        assert_eq!((i.read(&a, 0x004, 4), i.read(&a, 0x008, 4)), (0x80, 0x5A));
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    #[test]
    fn absent_address_is_nacked() {
        let mut i = I2c::new(0, Diag::new());
        i.set_clock(Some(12_000_000));
        let mut e = E(Eeprom {
            ptr: 0,
            mem: [0; 256],
            first: false,
            log: vec![],
        });
        let mut t = 0;
        i.write(&Access::m4(0), (0x000, 4), I2EN | STA);
        run(&mut i, &mut e, &mut t);
        i.write(&Access::m4(t), (0x008, 4), 0x42 << 1);
        i.write(&Access::m4(t), (0x018, 4), STA | SI);
        assert_eq!(run(&mut i, &mut e, &mut t), 0x20);
    }
}
