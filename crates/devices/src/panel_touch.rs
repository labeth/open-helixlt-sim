// ENGMODEL-OWNER-UNIT: FU-DEVICES
//! 12-key capacitive touch controller with the Microchip AT42QT2120 register map and I2C
//! protocol (data sheet 9634E, June 2012: §5 register map Table 5-1, §4 I2C, §2 operation),
//! as used for the footswitch touch sensors (spec 06 §5.2: address 0x1C, part UNVERIFIED).
//!
//! Modelled: register file with the data sheet defaults; address pointer (initialised to 0,
//! auto-increment, returns to the last written address after a read: §4.4); write range check
//! (writes outside 6-51 are NACKed: §4.3 note); key detection on 16 ms acquisitions with the
//! detect integrator DI (§2.2, §5.13); AKS groups, GUARD and EN key control bits (§5.17); the
//! CHANGE line (asserted on status change, released when the changed status bytes are read,
//! §2.6, §4.5); hardware reset (≥ 2 µs), soft reset (reg 7) and calibration (reg 6) with their
//! timings (§2.7, §2.8, §6). Analog signals are idealised: an untouched key has signal =
//! reference = `reference_counts`, a touched key adds `touch_delta` counts.
//!
//! Choices where the data sheet is silent are listed in docs/open-questions.md (devices).

use sim_core::signal::{I2cEvent, I2cTarget};
use sim_core::{Ps, PS_PER_MS};

pub const ADDR: u8 = 0x1C;
const NREG: usize = 100;
const ACQ_PS: Ps = 16 * PS_PER_MS;

#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Qt2120Config {
    /// Register 1 (high nibble major, low nibble minor). The data sheet gives no value.
    pub firmware_version: u8,
    /// Time from power-up / reset release to CHANGE first asserting and I2C being answered
    /// (§2.6: CHANGE low 85 ms after power-up or reset).
    pub boot_ps: Ps,
    /// Calibration length: 15 acquisition bursts (§2.8) at 16 ms.
    pub calib_ps: Ps,
    pub reference_counts: u16,
    pub touch_delta: u16,
    /// Answer I2C before `boot_ps` has elapsed (false = NACK, as after a soft reset §2.7).
    pub answer_while_booting: bool,
}

impl Default for Qt2120Config {
    // TRLC-LINKS: REQ-SIM-018
    fn default() -> Self {
        Qt2120Config {
            firmware_version: 0x15,
            boot_ps: 85 * PS_PER_MS,
            calib_ps: 15 * ACQ_PS,
            reference_counts: 600,
            touch_delta: 50,
            answer_while_booting: false,
        }
    }
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Qt2120 {
    pub cfg: Qt2120Config,
    #[cfg_attr(feature = "snapshot", serde(with = "sim_core::snap::arr"))]
    regs: [u8; NREG],
    ptr: usize,
    last_written_ptr: usize,
    first_write: bool,
    addressed: bool,
    reading: bool,
    /// Touch input per key (the finger), and the integrator count toward the other state.
    touched: [bool; 12],
    detect: [bool; 12],
    integ: [u8; 12],
    /// Status bytes as last read by the host (regs 2..5) and the CHANGE line.
    last_read: [u8; 4],
    change: bool,
    /// Reset pin held low.
    in_reset: bool,
    ready_at: Ps,
    calib_until: Ps,
    next_acq: Ps,
    soft_reset_at: Option<Ps>,
    pub log: Vec<(Ps, String)>,
}

impl Qt2120 {
    // TRLC-LINKS: REQ-SIM-018
    pub fn new(cfg: Qt2120Config) -> Self {
        let mut q = Qt2120 {
            cfg,
            regs: [0; NREG],
            ptr: 0,
            last_written_ptr: 0,
            first_write: false,
            addressed: false,
            reading: false,
            touched: [false; 12],
            detect: [false; 12],
            integ: [0; 12],
            last_read: [0; 4],
            change: false,
            in_reset: false,
            ready_at: 0,
            calib_until: 0,
            next_acq: 0,
            soft_reset_at: None,
            log: Vec::new(),
        };
        q.power_on(0);
        q
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Power-up or reset release at `at`: registers to their defaults (Table 5-1 "Comms
    /// default"), pointer 0, calibration after boot.
    pub fn power_on(&mut self, at: Ps) {
        self.regs = [0; NREG];
        self.regs[0] = 0x3E;
        self.regs[1] = self.cfg.firmware_version;
        self.regs[8] = 1; // LP
        self.regs[9] = 20; // TTD
        self.regs[10] = 5; // ATD
        self.regs[11] = 4; // DI
        self.regs[12] = 255; // TRD
        self.regs[13] = 25; // DHT
        for r in 16..28 {
            self.regs[r] = 10; // DTHR
        }
        self.ptr = 0;
        self.last_written_ptr = 0;
        self.detect = [false; 12];
        self.integ = [0; 12];
        self.last_read = [0; 4];
        self.ready_at = at + self.cfg.boot_ps;
        self.calib_until = self.ready_at + self.cfg.calib_ps;
        self.next_acq = self.ready_at;
        // CHANGE asserts once at the end of the boot time (§2.6)
        self.change = false;
        self.soft_reset_at = None;
        self.update_status_regs();
    }

    // TRLC-LINKS: REQ-SIM-018
    /// RESET pin (active low, min 2 µs: §6 Table 6-x).
    pub fn set_reset(&mut self, at: Ps, low: bool) {
        if low && !self.in_reset {
            self.in_reset = true;
            self.log.push((at, "reset asserted".into()));
        } else if !low && self.in_reset {
            self.in_reset = false;
            self.log.push((at, "reset released".into()));
            self.power_on(at);
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Finger on (true) or off key `k` at `at`.
    pub fn touch(&mut self, at: Ps, k: usize, on: bool) {
        self.run_to(at);
        self.touched[k] = on;
    }

    // TRLC-LINKS: REQ-SIM-018
    /// CHANGE line: true = asserted (pulled low).
    pub fn change_asserted(&mut self, at: Ps) -> bool {
        self.run_to(at);
        self.change
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Time of the next acquisition or state change (for the board to update CHANGE).
    pub fn next_event(&self) -> Option<Ps> {
        if self.in_reset {
            return None;
        }
        Some(
            self.soft_reset_at
                .map_or(self.next_acq, |s| s.min(self.next_acq)),
        )
    }

    // TRLC-LINKS: REQ-SIM-018
    fn calibrating(&self, t: Ps) -> bool {
        t < self.calib_until
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Key status bit of key k honouring GUARD (§5.17: a guard key never shows).
    fn key_ctl(&self, k: usize) -> u8 {
        self.regs[28 + k]
    }

    // TRLC-LINKS: REQ-SIM-018
    fn update_status_regs(&mut self) {
        let ks = self.key_status();
        self.regs[3] = ks as u8;
        self.regs[4] = (ks >> 8) as u8;
        let calib = self.calib_until > self.next_acq.saturating_sub(ACQ_PS);
        self.regs[2] = ((ks != 0) as u8) | if calib { 0x80 } else { 0 };
        self.fill_signal_regs();
        let now = [self.regs[2], self.regs[3], self.regs[4], self.regs[5]];
        if now != self.last_read {
            self.change = true;
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Key status bits (regs 3, 4): keys in detect that are not GUARD keys.
    fn key_status(&self) -> u16 {
        (0..12)
            .filter(|&k| self.detect[k] && self.key_ctl(k) & 0x10 == 0)
            .fold(0u16, |ks, k| ks | 1 << k)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Signal and reference registers (16-bit, MSB first).
    fn fill_signal_regs(&mut self) {
        let r = self.cfg.reference_counts;
        for k in 0..12 {
            let s = if self.touched[k] {
                r + self.cfg.touch_delta
            } else {
                r
            };
            self.regs[52 + 2 * k] = (s >> 8) as u8;
            self.regs[53 + 2 * k] = s as u8;
            self.regs[76 + 2 * k] = (r >> 8) as u8;
            self.regs[77 + 2 * k] = r as u8;
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Run acquisitions up to `t`.
    fn run_to(&mut self, t: Ps) {
        if self.in_reset {
            return;
        }
        loop {
            if self.soft_reset_due(t) {
                continue;
            }
            if self.next_acq > t {
                break;
            }
            self.acquisition_step();
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// A pending soft reset falls due by `t` before the next acquisition: perform it.
    fn soft_reset_due(&mut self, t: Ps) -> bool {
        let next = self.next_acq;
        let Some(s) = self.soft_reset_at.filter(|&s| s <= t && s <= next) else {
            return false;
        };
        self.soft_reset_at = None;
        self.power_on(s);
        true
    }

    // TRLC-LINKS: REQ-SIM-018
    /// The acquisition at `next_acq`, and the time of the one after it.
    fn acquisition_step(&mut self) {
        let at = self.next_acq;
        if at == self.ready_at {
            // CHANGE asserts at the end of boot
            self.change = true;
        }
        self.acquire(at);
        let lp = self.regs[8].max(1) as Ps;
        let any = self.touched.iter().any(|&x| x) || self.detect.iter().any(|&x| x);
        // LP drops to 1 during calibration, touch and integration (§2.3)
        self.next_acq = at
            + if any || self.calibrating(at) {
                ACQ_PS
            } else {
                lp * ACQ_PS
            };
    }

    // TRLC-LINKS: REQ-SIM-018
    fn acquire(&mut self, at: Ps) {
        if self.calibrating(at) {
            self.update_status_regs();
            return;
        }
        let di = self.regs[11].max(1);
        for k in 0..12 {
            self.integrate_key(at, k, di);
        }
        self.update_status_regs();
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Detect integrator of key `k` (DI acquisitions in a row to change state).
    fn integrate_key(&mut self, at: Ps, k: usize, di: u8) {
        let ctl = self.key_ctl(k);
        // EN = 1: output (keys 2-11) or disabled (keys 0, 1): not sensing
        let sensing = ctl & 1 == 0;
        let want = sensing && self.touched[k] && self.regs[16 + k] != 0;
        if want == self.detect[k] || want && self.aks_blocked(k, ctl) {
            self.integ[k] = 0;
            return;
        }
        self.integ[k] += 1;
        if self.integ[k] >= di {
            self.integ[k] = 0;
            self.detect[k] = want;
            self.log.push((
                at,
                format!("key {k} {}", if want { "detect" } else { "release" }),
            ));
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// AKS: a key cannot enter detect while another key of its group is in detect.
    fn aks_blocked(&self, k: usize, ctl: u8) -> bool {
        let group = (ctl >> 2) & 3;
        group != 0
            && (0..12).any(|j| j != k && self.detect[j] && (self.key_ctl(j) >> 2) & 3 == group)
    }

    // TRLC-LINKS: REQ-SIM-018
    fn answering(&self, at: Ps) -> bool {
        !self.in_reset && self.booted(at) && self.soft_reset_at.is_none()
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Boot time over (or configured to answer while booting).
    fn booted(&self, at: Ps) -> bool {
        self.cfg.answer_while_booting || at >= self.ready_at
    }

    // TRLC-LINKS: REQ-SIM-018
    fn write_reg(&mut self, at: Ps, r: usize, v: u8) -> bool {
        if !(6..=51).contains(&r) {
            return false;
        }
        self.regs[r] = v;
        match r {
            6 if v != 0 => {
                self.calib_until = at + self.cfg.calib_ps;
                self.log.push((at, "calibrate".into()));
            }
            7 if v != 0 => {
                // watchdog reset after 125 ms; NACK for ~200 ms (§2.7)
                self.soft_reset_at = Some(at + 125 * PS_PER_MS);
                self.log.push((at, "soft reset".into()));
            }
            8 if v != 0 => {
                self.next_acq = self.next_acq.min(at + ACQ_PS);
            }
            _ => {}
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-018
    pub fn reg(&self, r: usize) -> u8 {
        self.regs[r]
    }

    // TRLC-LINKS: REQ-SIM-018
    /// I2C START (or repeated START) with address `addr7`: ACK when it is ours and we answer.
    fn i2c_start(&mut self, at: Ps, addr7: u8, read: bool) -> bool {
        if addr7 != ADDR || !self.answering(at) {
            self.addressed = false;
            return false;
        }
        self.addressed = true;
        self.reading = read;
        self.first_write = !read;
        true
    }

    // TRLC-LINKS: REQ-SIM-018
    /// A written byte: the first sets the address pointer (§4.4: ACKed only below 0x63), the
    /// rest write registers.
    fn i2c_write(&mut self, at: Ps, b: u8) -> bool {
        if !self.addressed || self.reading {
            return false;
        }
        if !self.first_write {
            let ok = self.write_reg(at, self.ptr, b);
            self.ptr += ok as usize;
            return ok;
        }
        self.first_write = false;
        if (b as usize) >= 99 {
            return false;
        }
        self.ptr = b as usize;
        self.last_written_ptr = self.ptr;
        true
    }

    // TRLC-LINKS: REQ-SIM-018
    /// A read byte at the pointer (auto-increment); reading status bytes 2-5 records them.
    fn i2c_read(&mut self, out: &mut u8) -> bool {
        if !self.addressed || !self.reading {
            *out = 0xFF;
            return false;
        }
        let r = self.ptr;
        *out = if r < NREG { self.regs[r] } else { 0 };
        if (2..=5).contains(&r) {
            self.last_read[r - 2] = self.regs[r];
        }
        self.ptr += 1;
        true
    }

    // TRLC-LINKS: REQ-SIM-018
    fn i2c_stop(&mut self) {
        if self.addressed && self.reading {
            // §4.4: the pointer returns to the last written address after a read
            self.ptr = self.last_written_ptr;
            // CHANGE is released once every status byte that differs from the previous
            // read has been read; if the status reverted, any read releases it (§2.6)
            let now = [self.regs[2], self.regs[3], self.regs[4], self.regs[5]];
            if now == self.last_read {
                self.change = false;
            }
        }
        self.addressed = false;
    }
}

impl I2cTarget for Qt2120 {
    // TRLC-LINKS: REQ-SIM-018
    fn event(&mut self, at: Ps, ev: I2cEvent, out: &mut u8) -> bool {
        self.run_to(at);
        match ev {
            I2cEvent::Start { addr7, read } => self.i2c_start(at, addr7, read),
            I2cEvent::Write(b) => self.i2c_write(at, b),
            I2cEvent::Read { .. } => self.i2c_read(out),
            I2cEvent::Stop => {
                self.i2c_stop();
                true
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rd(q: &mut Qt2120, at: Ps, r: u8) -> u8 {
        let mut o = 0;
        assert!(q.event(
            at,
            I2cEvent::Start {
                addr7: ADDR,
                read: false
            },
            &mut o
        ));
        assert!(q.event(at, I2cEvent::Write(r), &mut o));
        q.event(at, I2cEvent::Stop, &mut o);
        assert!(q.event(
            at,
            I2cEvent::Start {
                addr7: ADDR,
                read: true
            },
            &mut o
        ));
        q.event(at, I2cEvent::Read { ack: false }, &mut o);
        q.event(at, I2cEvent::Stop, &mut 0);
        o
    }

    /// Write register `r` = `v` in one I2C transaction; true when the data byte was ACKed.
    fn wr(q: &mut Qt2120, at: Ps, (r, v): (u8, u8)) -> bool {
        let mut o = 0;
        q.event(
            at,
            I2cEvent::Start {
                addr7: ADDR,
                read: false,
            },
            &mut o,
        );
        q.event(at, I2cEvent::Write(r), &mut o);
        let ok = q.event(at, I2cEvent::Write(v), &mut o);
        q.event(at, I2cEvent::Stop, &mut o);
        ok
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn boot_defaults_and_id() {
        let mut q = Qt2120::new(Qt2120Config::default());
        let mut o = 0;
        assert!(
            !q.event(
                PS_PER_MS,
                I2cEvent::Start {
                    addr7: ADDR,
                    read: true
                },
                &mut o
            ),
            "NACK while booting"
        );
        let t = 100 * PS_PER_MS;
        assert_eq!(rd(&mut q, t, 0), 0x3E);
        assert_eq!(rd(&mut q, t, 11), 4);
        assert_eq!(rd(&mut q, t, 16), 10);
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn calibrates_after_boot() {
        let mut q = Qt2120::new(Qt2120Config::default());
        assert!(
            rd(&mut q, 100 * PS_PER_MS, 2) & 0x80 != 0,
            "calibrating after boot"
        );
        assert!(rd(&mut q, 400 * PS_PER_MS, 2) & 0x80 == 0);
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn touch_detect_with_integrator_and_change_line() {
        let mut q = Qt2120::new(Qt2120Config::default());
        let t0 = 500 * PS_PER_MS;
        // clear CHANGE by reading the status bytes
        for r in 2..6 {
            rd(&mut q, t0, r);
        }
        assert!(!q.change_asserted(t0));
        assert!(wr(&mut q, t0, (0x10, 0x14)));
        assert!(
            !wr(&mut q, t0, (0x02, 0x01)),
            "write outside 6-51 is NACKed"
        );
        q.touch(t0, 5, true);
        // DI = 4 acquisitions of 16 ms
        assert_eq!(rd(&mut q, t0 + 40 * PS_PER_MS, 3), 0);
        let t1 = t0 + 70 * PS_PER_MS;
        assert!(q.change_asserted(t1));
        assert_eq!(rd(&mut q, t1, 3), 1 << 5);
        assert_eq!(rd(&mut q, t1, 2) & 1, 1);
        rd(&mut q, t1, 4);
        rd(&mut q, t1, 5);
        assert!(!q.change_asserted(t1));
        q.touch(t1, 5, false);
        assert_eq!(rd(&mut q, t1 + 80 * PS_PER_MS, 3), 0);
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn pointer_returns_to_last_written_address() {
        let mut q = Qt2120::new(Qt2120Config::default());
        let t = 500 * PS_PER_MS;
        let mut o = 0;
        rd(&mut q, t, 16);
        // bare read restarts at 16
        q.event(
            t,
            I2cEvent::Start {
                addr7: ADDR,
                read: true,
            },
            &mut o,
        );
        q.event(t, I2cEvent::Read { ack: true }, &mut o);
        let a = o;
        q.event(t, I2cEvent::Read { ack: false }, &mut o);
        q.event(t, I2cEvent::Stop, &mut o);
        assert_eq!((a, o), (10, 10));
        q.event(
            t,
            I2cEvent::Start {
                addr7: ADDR,
                read: true,
            },
            &mut o,
        );
        q.event(t, I2cEvent::Read { ack: false }, &mut o);
        assert_eq!(q.ptr, 17);
        q.event(t, I2cEvent::Stop, &mut o);
        assert_eq!(q.ptr, 16);
    }
}
