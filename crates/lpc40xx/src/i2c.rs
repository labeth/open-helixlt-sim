// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! I2C0-2 bus interfaces (UM10562 chapter 22, UM10470 chapter 22): master transmitter and
//! master receiver with the status codes of Tables 507, 508 and 511, and bus timing from
//! SCLH/SCLL (§22.8.11: bit rate = PCLK / (SCLH + SCLL)).
//!
//! Timing: an address or data byte plus its acknowledge takes 9 SCL periods; a START, repeated
//! START or STOP condition is modelled as one SCL period (the manual gives no figure; a real
//! controller needs between ½ and 1 period, plus slew and stretching). SI is set when the
//! action completes. Targets answer at transaction level through `sim_core::signal::I2cTarget`.
//!
//! Slave modes (Tables 509, 510) are reached only when another master addresses this chip; the
//! Helix LT has no second master, so they are reported as not modelled if firmware enables an
//! own address. Monitor mode is not modelled either.

use crate::bus::{lane_merge, lane_read};
use crate::diag::Diag;
use crate::ext::Ext;
use sim_core::signal::I2cEvent;
use sim_core::Ps;

const AA: u32 = 1 << 2;
const SI: u32 = 1 << 3;
const STO: u32 = 1 << 4;
const STA: u32 = 1 << 5;
const I2EN: u32 = 1 << 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Pending {
    /// START (or repeated START) completes; `repeated` selects status 0x10.
    Start { repeated: bool },
    /// Address byte + ACK completes.
    Address,
    /// Data byte transmitted + ACK received.
    TxData,
    /// Data byte received + ACK/NACK returned.
    RxData { ack: bool },
    /// STOP completes; `then_start` = STA was also set.
    Stop { then_start: bool },
}

/// One completed bus event, recorded for traces and tests.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct BusRecord {
    pub at: Ps,
    pub ev: I2cEvent,
    pub acked: bool,
    pub data: u8,
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct I2c {
    pub index: usize,
    pclk: u64,
    con: u32,
    stat: u32,
    dat: u32,
    adr: [u32; 4],
    mask: [u32; 4],
    sclh: u32,
    scll: u32,
    mmctrl: u32,
    data_buffer: u32,
    /// Bus owned by this master (after START, until STOP).
    master: bool,
    reading: bool,
    /// A target acknowledged the address.
    selected: bool,
    pending: Option<(Ps, Pending)>,
    /// The SDA/SCL functions are routed to pins (checked by the chip at each START).
    pub routed: bool,
    pub record: Vec<BusRecord>,
    pub keep_record: bool,
}

/// Readable registers other than CONCLR (Table 491): word offset and value.
type I2cRead = (u32, fn(&I2c) -> u32);
const I2C_READS: [I2cRead; 15] = [
    (0x00, |i| i.con & 0x7C),
    (0x04, |i| i.stat),
    (0x08, |i| i.dat),
    (0x0C, |i| i.adr[0]),
    (0x10, |i| i.sclh),
    (0x14, |i| i.scll),
    (0x1C, |i| i.mmctrl),
    (0x20, |i| i.adr[1]),
    (0x24, |i| i.adr[2]),
    (0x28, |i| i.adr[3]),
    (0x2C, |i| i.data_buffer),
    (0x30, |i| i.mask[0]),
    (0x34, |i| i.mask[1]),
    (0x38, |i| i.mask[2]),
    (0x3C, |i| i.mask[3]),
];

/// Writable registers (Table 491): word offset and handler; DATA_BUFFER ignores writes.
type I2cWrite = (u32, fn(&mut I2c, (Ps, &mut Diag), u32));
const I2C_WRITES: [I2cWrite; 16] = [
    (0x00, I2c::write_conset),
    (0x04, I2c::write_stat),
    (0x08, I2c::write_dat),
    (0x0C, |i, _, v| i.adr[0] = v & 0xFF),
    (0x10, I2c::write_sclh),
    (0x14, I2c::write_scll),
    (0x18, I2c::write_conclr),
    (0x1C, I2c::write_mmctrl),
    (0x20, |i, _, v| i.adr[1] = v & 0xFF),
    (0x24, |i, _, v| i.adr[2] = v & 0xFF),
    (0x28, |i, _, v| i.adr[3] = v & 0xFF),
    (0x2C, |_, _, _| {}),
    (0x30, |i, _, v| i.mask[0] = v & 0xFE),
    (0x34, |i, _, v| i.mask[1] = v & 0xFE),
    (0x38, |i, _, v| i.mask[2] = v & 0xFE),
    (0x3C, |i, _, v| i.mask[3] = v & 0xFE),
];

impl I2c {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(index: usize) -> Self {
        I2c {
            index,
            pclk: 0,
            con: 0,
            stat: 0xF8,
            dat: 0,
            adr: [0; 4],
            mask: [0; 4],
            sclh: 4,
            scll: 4,
            mmctrl: 0,
            data_buffer: 0,
            master: false,
            reading: false,
            selected: false,
            pending: None,
            routed: true,
            record: Vec::new(),
            keep_record: true,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Register reset (Table 491).
    pub fn reset(&mut self) {
        let (index, pclk, routed) = (self.index, self.pclk, self.routed);
        *self = I2c::new(index);
        self.pclk = pclk;
        self.routed = routed;
    }

    // TRLC-LINKS: REQ-SIM-012
    pub fn set_pclk(&mut self, hz: u64) {
        self.pclk = hz;
    }

    /// One SCL period in ps.
    // TRLC-LINKS: REQ-SIM-011
    pub fn scl_period_ps(&self) -> Ps {
        let cyc = (self.sclh.max(4) + self.scll.max(4)) as u128;
        (cyc * sim_core::PS_PER_S as u128 / self.pclk.max(1) as u128) as Ps
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        self.con & SI != 0
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub fn next_event(&self) -> Option<Ps> {
        self.pending.map(|(t, _)| t)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn rec(&mut self, at: Ps, ev: I2cEvent, (acked, data): (bool, u8)) {
        if self.keep_record && self.record.len() < 100_000 {
            self.record.push(BusRecord {
                at,
                ev,
                acked,
                data,
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn set_si(&mut self, stat: u32) {
        self.stat = stat;
        self.con |= SI;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn schedule(&mut self, now: Ps, periods: u64, p: Pending) {
        self.pending = Some((now + periods * self.scl_period_ps(), p));
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Start whatever the control bits ask for, at `now` (SI is clear).
    fn kick(&mut self, now: Ps, diag: &mut Diag) {
        if self.con & I2EN == 0 || self.con & SI != 0 || self.pending.is_some() {
            return;
        }
        if self.con & STO != 0 {
            self.kick_stop(now);
        } else if self.con & STA != 0 {
            let repeated = self.master;
            self.schedule(now, 1, Pending::Start { repeated });
        } else {
            self.kick_byte(now, diag);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// STO set: a master sends STOP; otherwise the controller recovers with an internal STOP.
    fn kick_stop(&mut self, now: Ps) {
        let then_start = self.con & STA != 0;
        if self.master {
            self.schedule(now, 1, Pending::Stop { then_start });
            return;
        }
        // not addressed slave / bus error recovery: internal STOP only (§22.9.6.2)
        self.con &= !STO;
        self.stat = 0xF8;
        if then_start {
            self.schedule(now, 1, Pending::Start { repeated: false });
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// SI cleared without STA/STO: shift the next byte the current state calls for.
    fn kick_byte(&mut self, now: Ps, diag: &mut Diag) {
        match self.stat {
            0x08 | 0x10 => self.schedule(now, 9, Pending::Address),
            0x18 | 0x20 | 0x28 | 0x30 => self.schedule(now, 9, Pending::TxData),
            0x40 | 0x50 => {
                let ack = self.con & AA != 0;
                self.schedule(now, 9, Pending::RxData { ack });
            }
            0xF8 => {}
            s => {
                diag.warn(now, &format!("i2c{}.state.{s:x}", self.index), format!(
                    "I2C{}: SI cleared in state {s:#04x} without STA/STO; Tables 507/508 define no action", self.index));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub fn advance(&mut self, ext: &mut dyn Ext, now: Ps, diag: &mut Diag) {
        while let Some((t, p)) = self.pending {
            if t > now {
                break;
            }
            self.pending = None;
            self.complete((ext, &mut *diag), t, p);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn complete(&mut self, (ext, diag): (&mut dyn Ext, &mut Diag), t: Ps, p: Pending) {
        match p {
            Pending::Start { repeated } => self.start_done(t, repeated, diag),
            Pending::Address => self.address_done(ext, t),
            Pending::TxData => self.tx_done(ext, t),
            Pending::RxData { ack } => self.rx_done(ext, t, ack),
            Pending::Stop { then_start } => self.stop_done(ext, t, then_start),
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// START or repeated START is on the bus: status 0x08 / 0x10.
    fn start_done(&mut self, t: Ps, repeated: bool, diag: &mut Diag) {
        if !self.routed {
            diag.warn(
                t,
                &format!("i2c{}.pins", self.index),
                format!(
                    "I2C{} START with SDA/SCL not routed to pins by IOCON: no target can answer",
                    self.index
                ),
            );
        }
        self.master = true;
        self.selected = false;
        self.set_si(if repeated { 0x10 } else { 0x08 });
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The address byte in DAT was sent: status 0x18/0x20 (write) or 0x40/0x48 (read).
    fn address_done(&mut self, ext: &mut dyn Ext, t: Ps) {
        let addr7 = ((self.dat >> 1) & 0x7F) as u8;
        let read = self.dat & 1 != 0;
        self.reading = read;
        let mut o = 0u8;
        let acked =
            self.routed && ext.i2c((self.index, t), I2cEvent::Start { addr7, read }, &mut o);
        self.selected = acked;
        self.rec(t, I2cEvent::Start { addr7, read }, (acked, self.dat as u8));
        self.data_buffer = self.dat & 0xFF;
        self.set_si(match (read, acked) {
            (false, true) => 0x18,
            (false, false) => 0x20,
            (true, true) => 0x40,
            (true, false) => 0x48,
        });
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A data byte was sent: status 0x28 (ACK) or 0x30 (NACK).
    fn tx_done(&mut self, ext: &mut dyn Ext, t: Ps) {
        let b = self.dat as u8;
        let mut o = 0u8;
        let acked = self.selected && ext.i2c((self.index, t), I2cEvent::Write(b), &mut o);
        self.rec(t, I2cEvent::Write(b), (acked, b));
        self.data_buffer = b as u32;
        self.set_si(if acked { 0x28 } else { 0x30 });
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A data byte was received: status 0x50 (ACK returned) or 0x58 (NACK returned).
    fn rx_done(&mut self, ext: &mut dyn Ext, t: Ps, ack: bool) {
        let mut o = 0xFFu8; // released SDA reads as 1s
        if self.selected {
            ext.i2c((self.index, t), I2cEvent::Read { ack }, &mut o);
        }
        self.rec(t, I2cEvent::Read { ack }, (ack, o));
        self.dat = o as u32;
        self.data_buffer = o as u32;
        self.set_si(if ack { 0x50 } else { 0x58 });
    }

    // TRLC-LINKS: REQ-SIM-008
    /// STOP is on the bus: the bus is free (status 0xF8), optionally followed by a START.
    fn stop_done(&mut self, ext: &mut dyn Ext, t: Ps, then_start: bool) {
        if self.routed {
            // every target sees the STOP (sim-core I2cTarget::event Stop)
            let mut o = 0u8;
            ext.i2c((self.index, t), I2cEvent::Stop, &mut o);
        }
        self.selected = false;
        self.rec(t, I2cEvent::Stop, (true, 0));
        self.master = false;
        self.con &= !STO;
        self.stat = 0xF8;
        if then_start {
            self.schedule(t, 1, Pending::Start { repeated: false });
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn read(&mut self, (now, diag): (Ps, &mut Diag), (off, size): (u32, u8)) -> Option<u32> {
        let w = off & !3;
        if w == 0x18 {
            diag.warn(
                now,
                &format!("i2c{}.conclr.rd", self.index),
                format!("I2C{}: read of write-only CONCLR", self.index),
            );
            return Some(0);
        }
        let &(_, get) = I2C_READS.iter().find(|r| r.0 == w)?;
        Some(lane_read(get(self), off, size))
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn write(
        &mut self,
        (now, diag): (Ps, &mut Diag),
        (off, size): (u32, u8),
        value: u32,
    ) -> bool {
        let v = lane_merge(0, (off, size), value);
        let Some(&(_, set)) = I2C_WRITES.iter().find(|r| r.0 == off & !3) else {
            return false;
        };
        set(self, (now, diag), v);
        true
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// CONSET: set control bits and start what they ask for.
    fn write_conset(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        self.con |= v & 0x7C;
        if self.con & I2EN == 0 {
            self.con &= !STO;
        }
        if v & AA != 0 && self.adr.iter().any(|a| a & 0xFE != 0 || a & 1 != 0) {
            diag.unimpl(now, &format!("i2c{}.slave", self.index), format!(
                "I2C{}: slave address enabled with AA; slave modes are not modelled (no other master on the bus)",
                self.index));
        }
        self.kick(now, diag);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// STAT is read-only.
    fn write_stat(&mut self, (now, diag): (Ps, &mut Diag), _v: u32) {
        diag.warn(
            now,
            &format!("i2c{}.stat.wr", self.index),
            format!("I2C{}: write to read-only STAT ignored", self.index),
        );
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// DAT: the next byte to send (only while SI is set).
    fn write_dat(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        if self.pending.is_some() {
            diag.warn(
                now,
                &format!("i2c{}.dat.busy", self.index),
                format!(
                    "I2C{}: DAT written while a byte is shifting (§22.8.4: only while SI is set)",
                    self.index
                ),
            );
        }
        self.dat = v & 0xFF;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// SCLH: SCL high time in PCLKs.
    fn write_sclh(&mut self, ctx: (Ps, &mut Diag), v: u32) {
        self.sclh = v & 0xFFFF;
        self.check_scl(ctx);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// SCLL: SCL low time in PCLKs.
    fn write_scll(&mut self, ctx: (Ps, &mut Diag), v: u32) {
        self.scll = v & 0xFFFF;
        self.check_scl(ctx);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// SCLH and SCLL must each be at least 4.
    fn check_scl(&self, (now, diag): (Ps, &mut Diag)) {
        if self.sclh < 4 || self.scll < 4 {
            diag.warn(
                now,
                &format!("i2c{}.scl", self.index),
                format!("I2C{}: SCLH/SCLL must each be >= 4 (§22.8.11)", self.index),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// CONCLR: clear control bits; clearing I2EN drops the bus state, clearing SI continues.
    fn write_conclr(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        self.con &= !(v & 0x6C);
        if v & I2EN != 0 {
            // disabled: not addressed slave, bus status lost (§22.8.1)
            self.master = false;
            self.pending = None;
            self.stat = 0xF8;
            self.con &= !STO;
        }
        if v & SI != 0 {
            self.kick(now, diag);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// MMCTRL: monitor mode control (monitor mode is not modelled).
    fn write_mmctrl(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        self.mmctrl = v & 7;
        if v & 1 != 0 {
            diag.unimpl(
                now,
                &format!("i2c{}.monitor", self.index),
                format!("I2C{} monitor mode not modelled", self.index),
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::signal::I2cTarget;

    struct One<'a>(&'a mut Regs);
    impl Ext for One<'_> {
        fn i2c(&mut self, (_bus, at): (usize, Ps), ev: I2cEvent, out: &mut u8) -> bool {
            self.0.event(at, ev, out)
        }
    }

    /// Register-file target like a touch controller.
    struct Regs {
        mem: [u8; 32],
        ptr: usize,
        first: bool,
        addr: u8,
    }
    impl I2cTarget for Regs {
        fn event(&mut self, _at: Ps, ev: I2cEvent, out: &mut u8) -> bool {
            match ev {
                I2cEvent::Start { addr7, read } => {
                    self.first = !read;
                    addr7 == self.addr
                }
                I2cEvent::Write(b) => {
                    if self.first {
                        self.ptr = b as usize;
                        self.first = false;
                    } else {
                        self.mem[self.ptr] = b;
                        self.ptr += 1;
                    }
                    true
                }
                I2cEvent::Read { .. } => {
                    *out = self.mem[self.ptr];
                    self.ptr += 1;
                    true
                }
                I2cEvent::Stop => true,
            }
        }
    }

    fn d() -> Diag {
        let mut d = Diag::new();
        d.echo = false;
        d
    }

    /// Test bench: one controller, its peer, the time and the diagnostics.
    struct Bench<E: Ext> {
        i: I2c,
        x: E,
        now: Ps,
        dg: Diag,
    }

    impl<E: Ext> Bench<E> {
        fn new(index: usize, x: E, pclk: u64) -> Self {
            let mut i = I2c::new(index);
            i.set_pclk(pclk);
            Bench {
                i,
                x,
                now: 0,
                dg: d(),
            }
        }

        fn w(&mut self, off: u32, v: u32) {
            self.i.write((self.now, &mut self.dg), (off, 4), v);
        }

        fn r(&mut self, off: u32) -> Option<u32> {
            self.i.read((self.now, &mut self.dg), (off, 4))
        }

        fn wait_si(&mut self) -> u32 {
            while self.i.con & SI == 0 {
                self.now = self.i.next_event().expect("bus idle");
                self.i.advance(&mut self.x, self.now, &mut self.dg);
            }
            self.i.stat
        }

        /// Load DAT, clear `clr` (SI and maybe STA) in CONCLR and wait for the next state.
        fn byte(&mut self, dat: u32, clr: u32) -> u32 {
            self.w(0x08, dat);
            self.w(0x18, clr);
            self.wait_si()
        }
    }

    fn touch_regs() -> Regs {
        let mut tgt = Regs {
            mem: [0; 32],
            ptr: 0,
            first: true,
            addr: 0x1C,
        };
        tgt.mem[3] = 0x21;
        tgt
    }

    /// 400 kHz bus at PCLK 96 MHz.
    fn fast(tgt: &mut Regs) -> Bench<One<'_>> {
        let mut b = Bench::new(0, One(tgt), 96_000_000);
        b.w(0x10, 120);
        b.w(0x14, 120);
        b
    }

    // TRLC-LINKS: REQ-SIM-011
    #[test]
    fn start_and_address_timing() {
        let mut tgt = touch_regs();
        let mut b = fast(&mut tgt);
        assert_eq!(b.i.scl_period_ps(), 2_500_000); // 400 kHz
        b.w(0x00, I2EN | STA);
        assert_eq!(b.wait_si(), 0x08);
        assert_eq!(b.now, 2_500_000);
        let t0 = b.now;
        assert_eq!(b.byte(0x1C << 1, STA | SI), 0x18);
        assert_eq!(b.now - t0, 9 * 2_500_000);
    }

    // TRLC-LINKS: REQ-SIM-011
    #[test]
    fn register_write_then_stop() {
        let mut tgt = touch_regs();
        let mut b = fast(&mut tgt);
        b.w(0x00, I2EN | STA);
        b.wait_si();
        b.byte(0x1C << 1, STA | SI);
        assert_eq!(b.byte(0x10, SI), 0x28);
        assert_eq!(b.byte(0x14, SI), 0x28);
        b.w(0x00, STO);
        b.w(0x18, SI);
        b.now = b.i.next_event().unwrap();
        b.i.advance(&mut b.x, b.now, &mut b.dg);
        assert_eq!(b.i.stat, 0xF8);
        assert_eq!(b.i.con & (STO | SI), 0);
        assert_eq!(b.x.0.mem[0x10], 0x14);
    }

    // TRLC-LINKS: REQ-SIM-011
    #[test]
    fn register_read_with_repeated_start() {
        let mut tgt = touch_regs();
        let mut b = fast(&mut tgt);
        b.w(0x00, I2EN | STA);
        b.wait_si();
        b.byte(0x1C << 1, STA | SI);
        assert_eq!(b.byte(3, SI), 0x28);
        b.w(0x00, STA);
        b.w(0x18, SI);
        assert_eq!(b.wait_si(), 0x10);
        assert_eq!(b.byte((0x1C << 1) | 1, STA | SI), 0x40);
        b.w(0x18, AA | SI); // NACK the only byte
        assert_eq!(b.wait_si(), 0x58);
        assert_eq!(b.r(0x08), Some(0x21));
        assert!(b.i.irq());
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn nack_on_unknown_address() {
        let mut b = Bench::new(1, crate::ext::NoExt, 12_000_000);
        b.w(0x00, I2EN | STA);
        b.wait_si();
        assert_eq!(b.byte(0x50 << 1 | 1, STA | SI), 0x48);
        assert_eq!(b.r(0x04), Some(0x48));
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn reset_values() {
        let mut b = Bench::new(0, crate::ext::NoExt, 12_000_000);
        assert_eq!(b.r(0x04), Some(0xF8));
        assert_eq!(b.r(0x10), Some(4));
    }
}
