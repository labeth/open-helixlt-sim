// ENGMODEL-OWNER-UNIT: FU-USBIP
//! End to end: the LPC43xx USB0 controller model, driven by a small device controller driver
//! written here from UM10503 §24.10 (polling, tripwire setup handling, ATDTW queueing), with
//! the test device's descriptors; the test host enumerates it and runs class, bulk and iso
//! traffic through the controller's dQH/dTD engine.

use lpc43xx::bus::{Access, DmaBus, FlatMem, Peripheral};
use lpc43xx::diag::Diag;
use lpc43xx::usb::{FixedClocks, UsbController, UsbInstance, UsbPortRef};
use sim_core::usb::{UsbDevicePort, UsbSpeed};
use sim_core::{Ps, PS_PER_MS, PS_PER_US};
use usbip::host::{HostConfig, UrbStatus};
use usbip::testdev;
use usbip::testhost::{HostError, SimTarget, TestHost};

const RAM: u32 = 0x2000_0000;
const EPLIST: u32 = RAM;
const TD: u32 = RAM + 0x1000;
const BUF: u32 = RAM + 0x4000;
// Register offsets (UM10503 Table 458).
const USBCMD: u32 = 0x140;
const USBSTS: u32 = 0x144;
const USBINTR: u32 = 0x148;
const DEVICEADDR: u32 = 0x154;
const EPLISTADDR: u32 = 0x158;
const PORTSC1: u32 = 0x184;
const OTGSC: u32 = 0x1A4;
const USBMODE: u32 = 0x1A8;
const SETUPSTAT: u32 = 0x1AC;
const PRIME: u32 = 0x1B0;
const FLUSH: u32 = 0x1B4;
const STAT: u32 = 0x1B8;
const COMPLETE: u32 = 0x1BC;
const EPCTRL: u32 = 0x1C0;

const ACTIVE: u32 = 0x80;
const IOC: u32 = 1 << 15;
const ISO_RING: usize = 4;

fn bit(ep: usize, din: bool) -> u32 {
    1 << (ep + if din { 16 } else { 0 })
}

#[derive(Default)]
struct Dcd {
    hs: bool,
    /// Pending control OUT data stage: the setup it belongs to.
    out_setup: Option<[u8; 8]>,
    sample_rate: u32,
    iso_bytes: u32,
    iso_on: bool,
    iso_next: usize,
    setups: u32,
    resets: u32,
}

struct World {
    c: UsbController,
    mem: FlatMem,
    clk: FixedClocks,
    now: Ps,
    d: Dcd,
    diag: Diag,
    polls: u64,
}

impl World {
    fn new() -> Self {
        let diag = Diag::new();
        let mut w = World {
            c: UsbController::new(UsbInstance::Usb0, diag.clone()),
            mem: FlatMem::new(RAM, 0x10000),
            clk: FixedClocks::good(),
            now: 0,
            d: Dcd {
                sample_rate: 48_000,
                ..Default::default()
            },
            diag,
            polls: 0,
        };
        w.init();
        w
    }
    fn r(&mut self, off: u32) -> u32 {
        self.c.advance(self.now, &mut self.mem);
        self.c.read(&Access::m4(self.now), off, 4)
    }
    fn w(&mut self, off: u32, v: u32) {
        self.c.advance(self.now, &mut self.mem);
        self.c.write(&Access::m4(self.now), (off, 4), v);
    }
    fn m(&mut self, a: u32) -> u32 {
        self.mem.read_u32(a).unwrap()
    }
    fn s(&mut self, a: u32, v: u32) {
        self.mem.write_u32(a, v).unwrap()
    }
    fn qh(ep: usize, din: bool) -> u32 {
        EPLIST + (2 * ep as u32 + din as u32) * 0x40
    }
    fn init_qh(&mut self, (ep, din): (usize, bool), maxp: u32, extra: u32) {
        let q = Self::qh(ep, din);
        self.s(q, (maxp << 16) | extra);
        self.s(q + 8, 1);
        self.s(q + 0xC, 0);
    }

    /// §24.10.1 device initialization.
    fn init(&mut self) {
        self.w(USBCMD, 2); // controller reset
        self.w(USBMODE, 0x2 | 0x8); // device mode, setup lockout off (tripwire)
        self.init_qh((0, false), 64, 1 << 15); // IOS
        self.init_qh((0, true), 64, 0);
        self.w(EPLISTADDR, EPLIST);
        self.w(OTGSC, 1 << 3);
        self.w(USBINTR, 0x0000_0147);
        self.w(USBCMD, 1); // ITC = 0, Run
    }

    /// Build a dTD (§24.10.11.2).
    fn dtd(&mut self, td: u32, len: u32, buf: u32) {
        self.s(td, 1);
        self.s(td + 4, (len << 16) | IOC | ACTIVE);
        for k in 0..5u32 {
            self.s(td + 8 + 4 * k, buf + 0x1000 * k);
        }
    }

    /// Prime a single dTD on an empty endpoint (§24.10.11.3, list empty).
    fn start(&mut self, ep: usize, din: bool, td: u32) {
        let q = Self::qh(ep, din);
        self.s(q + 8, td);
        let t = self.m(q + 0xC) & !0xC0;
        self.s(q + 0xC, t);
        self.w(PRIME, bit(ep, din));
        while self.r(PRIME) & bit(ep, din) != 0 {}
    }

    /// Append a dTD to a possibly running list (§24.10.11.3 with ATDTW).
    fn append(&mut self, (ep, din): (usize, bool), tail: u32, td: u32) {
        self.s(tail, td);
        if self.r(PRIME) & bit(ep, din) != 0 {
            return;
        }
        let st = loop {
            let c = self.r(USBCMD);
            self.w(USBCMD, c | (1 << 14));
            let st = self.r(STAT) & bit(ep, din);
            if self.r(USBCMD) & (1 << 14) != 0 {
                break st;
            }
        };
        let c = self.r(USBCMD);
        self.w(USBCMD, c & !(1 << 14));
        if st == 0 {
            self.start(ep, din, td);
        }
    }

    fn ep0_in(&mut self, data: &[u8], wlen: usize) {
        let n = data.len().min(wlen);
        self.mem.dma_write(BUF, &data[..n]).unwrap();
        self.dtd(TD, n as u32, BUF);
        self.start(0, true, TD);
        self.dtd(TD + 0x20, 0, BUF + 0x400);
        self.start(0, false, TD + 0x20);
    }

    fn ep0_status_in(&mut self) {
        self.dtd(TD, 0, BUF);
        self.start(0, true, TD);
    }

    fn stall0(&mut self) {
        self.w(EPCTRL, 0x0001_0001);
    }

    fn poll(&mut self) {
        self.polls += 1;
        let sts = self.r(USBSTS);
        self.w(USBSTS, sts);
        if sts & 0x40 != 0 {
            // URI (§24.10.3).
            let s = self.r(SETUPSTAT);
            self.w(SETUPSTAT, s);
            let c = self.r(COMPLETE);
            self.w(COMPLETE, c);
            while self.r(PRIME) != 0 {}
            self.w(FLUSH, 0xFFFF_FFFF);
            self.d.iso_on = false;
            self.d.resets += 1;
        }
        if sts & 0x4 != 0 {
            self.d.hs = self.r(PORTSC1) & (1 << 9) != 0;
        }
        let ss = self.r(SETUPSTAT);
        if ss & 1 != 0 {
            let setup = self.read_setup();
            self.d.setups += 1;
            self.handle_setup(setup);
        }
        let done = self.r(COMPLETE);
        if done != 0 {
            self.w(COMPLETE, done);
            self.completions(done);
        }
    }

    /// Tripwire setup read (§24.10.8.1.2).
    fn read_setup(&mut self) -> [u8; 8] {
        self.w(SETUPSTAT, 1);
        let b = loop {
            if let Some(b) = self.try_read_setup() {
                break b;
            }
        };
        let c = self.r(USBCMD);
        self.w(USBCMD, c & !(1 << 13));
        while self.r(SETUPSTAT) & 1 != 0 {}
        b
    }

    /// One tripwire attempt: set SUTW, copy the setup buffer, check SUTW is still set.
    fn try_read_setup(&mut self) -> Option<[u8; 8]> {
        let c = self.r(USBCMD);
        self.w(USBCMD, c | (1 << 13));
        let mut b = [0u8; 8];
        self.mem
            .dma_read(Self::qh(0, false) + 0x28, &mut b)
            .unwrap();
        (self.r(USBCMD) & (1 << 13) != 0).then_some(b)
    }

    fn handle_setup(&mut self, s: [u8; 8]) {
        // Previous stages may still be primed (§24.10.10.2 step 3).
        self.w(FLUSH, 0x0001_0001);
        while self.r(FLUSH) != 0 {}
        let (bm, req) = (s[0], s[1]);
        let val = u16::from_le_bytes([s[2], s[3]]);
        let idx = u16::from_le_bytes([s[4], s[5]]);
        let wlen = u16::from_le_bytes([s[6], s[7]]) as usize;
        match (bm, req) {
            (0x80, 6) => self.get_descriptor(val, wlen),
            (0x80, 0) => self.ep0_in(&[1, 0], wlen),
            (0x00, _) => self.device_request(req, val),
            (0x01, 11) => self.set_interface(idx, val),
            (0xA1 | 0x21, _) => self.clock_request(s),
            _ => self.stall0(),
        }
    }

    /// SET_ADDRESS and SET_CONFIGURATION; other host-to-device requests stall.
    fn device_request(&mut self, req: u8, val: u16) {
        match req {
            // USBADRA: the address takes effect after the status IN (Table 474).
            5 => self.w(DEVICEADDR, ((val as u32) << 25) | (1 << 24)),
            9 => self.configure(val as u8),
            _ => return self.stall0(),
        }
        self.ep0_status_in();
    }

    fn get_descriptor(&mut self, val: u16, wlen: usize) {
        let (t, i) = ((val >> 8) as u8, val as u8);
        let d = match t {
            1 => Some(testdev::device_descriptor()),
            2 => Some(testdev::descriptors(self.d.hs)),
            3 => testdev::string_descriptor(i),
            6 => Some(testdev::qualifier_descriptor()),
            _ => None,
        };
        match d {
            Some(d) => self.ep0_in(&d, wlen),
            None => self.stall0(),
        }
    }

    /// SET_INTERFACE: interface 2 switches the iso ring; alt 0 elsewhere is accepted.
    fn set_interface(&mut self, idx: u16, val: u16) {
        if idx == 2 {
            self.set_iso(val == 1);
        } else if val != 0 {
            return self.stall0();
        }
        self.ep0_status_in();
    }

    /// UAC2 SAM_FREQ_CONTROL on the clock source: GET CUR, GET RANGE, SET CUR (4 bytes).
    fn clock_request(&mut self, s: [u8; 8]) {
        let clock = ((testdev::CLOCK_ID as u16) << 8) | 1;
        let val = u16::from_le_bytes([s[2], s[3]]);
        let idx = u16::from_le_bytes([s[4], s[5]]);
        let wlen = u16::from_le_bytes([s[6], s[7]]) as usize;
        if idx != clock || val != 0x0100 {
            return self.stall0();
        }
        match (s[0], s[1]) {
            (0xA1, 1) => {
                let f = self.d.sample_rate.to_le_bytes();
                self.ep0_in(&f, wlen);
            }
            (0xA1, 2) => {
                let mut v = 1u16.to_le_bytes().to_vec();
                for x in [48_000u32, 48_000, 0] {
                    v.extend(x.to_le_bytes());
                }
                self.ep0_in(&v, wlen);
            }
            (0x21, 1) if wlen == 4 => {
                self.d.out_setup = Some(s);
                self.dtd(TD + 0x20, 4, BUF + 0x400);
                self.start(0, false, TD + 0x20);
            }
            _ => self.stall0(),
        }
    }

    fn configure(&mut self, v: u8) {
        if v != 1 {
            return;
        }
        let bulk = if self.d.hs { 512 } else { 64 };
        let iso = if self.d.hs { 64 } else { 384 };
        for ep in [1usize, 3] {
            self.init_qh((ep, false), bulk, 0);
            self.init_qh((ep, true), bulk, 0);
            // Bulk both directions, toggles reset (Table 505).
            self.w(
                EPCTRL + 4 * ep as u32,
                (1 << 23) | (1 << 22) | (2 << 18) | (1 << 7) | (1 << 6) | (2 << 2),
            );
            self.rx(ep);
        }
        self.init_qh((2, false), iso, 1 << 30);
        self.w(EPCTRL + 8, (2 << 18) | (1 << 7) | (1 << 6) | (1 << 2));
    }

    fn rx(&mut self, ep: usize) {
        let td = TD + 0x40 + 0x40 * ep as u32;
        let buf = BUF + 0x1000 + 0x2000 * ep as u32;
        self.dtd(td, 0x1000, buf);
        self.start(ep, false, td);
    }

    fn set_iso(&mut self, on: bool) {
        if on && !self.d.iso_on {
            self.start_iso_ring();
        }
        if !on && self.d.iso_on {
            self.w(FLUSH, bit(2, false));
        }
        self.d.iso_on = on;
    }

    /// A ring of ISO_RING linked dTDs on EP2 OUT, primed.
    fn start_iso_ring(&mut self) {
        let len = if self.d.hs { 64 } else { 384 };
        for k in 0..ISO_RING {
            let td = TD + 0x400 + 0x20 * k as u32;
            self.dtd(td, len, BUF + 0x9000 + 0x200 * k as u32);
            if k + 1 < ISO_RING {
                self.s(td, td + 0x20);
            }
        }
        self.start(2, false, TD + 0x400);
        self.d.iso_next = 0;
    }

    fn completions(&mut self, done: u32) {
        if done & 1 != 0 {
            self.ep0_out_done();
        }
        for ep in [1usize, 3] {
            if done & bit(ep, false) != 0 {
                self.bulk_echo(ep);
            }
        }
        if done & bit(2, false) != 0 {
            self.retire_iso();
        }
    }

    /// The OUT data stage of SET CUR sample rate arrived: take it, then the status IN.
    fn ep0_out_done(&mut self) {
        if self.d.out_setup.take().is_none() {
            return;
        }
        let mut f = [0u8; 4];
        self.mem.dma_read(BUF + 0x400, &mut f).unwrap();
        self.d.sample_rate = u32::from_le_bytes(f);
        self.ep0_status_in();
    }

    /// A bulk OUT finished: echo it on the IN side, then receive again.
    fn bulk_echo(&mut self, ep: usize) {
        let td = TD + 0x40 + 0x40 * ep as u32;
        let left = (self.m(td + 4) >> 16) & 0x7FFF;
        let n = (0x1000 - left) as usize;
        let mut d = vec![0u8; n];
        self.mem
            .dma_read(BUF + 0x1000 + 0x2000 * ep as u32, &mut d)
            .unwrap();
        let tin = td + 0x20;
        let bin = BUF + 0x2000 + 0x2000 * ep as u32;
        self.mem.dma_write(bin, &d).unwrap();
        self.dtd(tin, n as u32, bin);
        self.start(ep, true, tin);
        self.rx(ep);
    }

    /// Retire finished iso dTDs in order and re-append them at the tail (ATDTW).
    fn retire_iso(&mut self) {
        loop {
            let k = self.d.iso_next;
            let td = TD + 0x400 + 0x20 * k as u32;
            let tok = self.m(td + 4);
            if tok & ACTIVE != 0 {
                return;
            }
            let len = if self.d.hs { 64 } else { 384 };
            self.d.iso_bytes += len - ((tok >> 16) & 0x7FFF);
            self.dtd(td, len, BUF + 0x9000 + 0x200 * k as u32);
            let tail = TD + 0x400 + 0x20 * ((k + ISO_RING - 1) % ISO_RING) as u32;
            self.append((2, false), tail, td);
            self.d.iso_next = (k + 1) % ISO_RING;
        }
    }
}

impl SimTarget for World {
    fn run_to(&mut self, t: Ps) {
        // The "CPU" polls the controller every 5 µs.
        while self.now < t {
            self.now = (self.now + 5 * PS_PER_US).min(t);
            self.c.advance(self.now, &mut self.mem);
            self.poll();
        }
    }
    fn with_port(&mut self, f: &mut dyn FnMut(&mut dyn UsbDevicePort)) {
        let mut p = UsbPortRef {
            ctrl: &mut self.c,
            mem: &mut self.mem,
            clocks: &self.clk,
        };
        f(&mut p);
    }
}

fn th(hs: bool) -> TestHost<World> {
    let w = World::new();
    w.diag.set_strict(false);
    TestHost::new(
        w,
        HostConfig {
            high_speed: hs,
            ..Default::default()
        },
    )
}

/// No controller diagnostics above Info.
fn assert_no_notes(h: &TestHost<World>) {
    let notes: Vec<_> = h
        .sim
        .diag
        .snapshot()
        .into_iter()
        .filter(|n| n.sev != lpc43xx::diag::Severity::Info)
        .collect();
    assert!(notes.is_empty(), "{notes:?}");
}

// TRLC-LINKS: REQ-SIM-061, REQ-SIM-062
#[test]
fn enumerates_through_the_controller_hs_and_fs() {
    for hs in [true, false] {
        let mut h = th(hs);
        let info = h.enumerate(7, 500 * PS_PER_MS).unwrap();
        let speed = if hs { UsbSpeed::High } else { UsbSpeed::Full };
        assert_eq!(info.speed, Some(speed));
        assert_eq!(info.device, testdev::device_descriptor());
        assert_eq!(info.config, testdev::descriptors(hs));
        let product = info.string(1);
        assert_eq!(product.as_deref(), Some("open-helixlt"));
        assert_eq!(info.qualifier, Some(testdev::qualifier_descriptor()));
        assert!(
            info.other_speed.is_none(),
            "DCD stalls other-speed configuration"
        );
        h.set_configuration(1).unwrap();
        assert_eq!(h.sim.d.resets, 1);
        assert_no_notes(&h);
    }
}

// TRLC-LINKS: REQ-SIM-061, REQ-SIM-062
#[test]
fn class_bulk_and_iso_through_the_controller() {
    let mut h = th(true);
    h.enumerate(7, 500 * PS_PER_MS).unwrap();
    h.set_configuration(1).unwrap();
    assert_eq!(h.uac2_get_sample_rate(1, 0x10).unwrap(), 48_000);
    assert_eq!(
        h.uac2_get_sample_rate_range(1, 0x10).unwrap(),
        vec![(48_000, 48_000, 0)]
    );
    h.uac2_set_sample_rate(1, 0x10, 44_100).unwrap();
    assert_eq!(h.sim.d.sample_rate, 44_100);
    assert_eq!(h.uac2_get_sample_rate(1, 0x10).unwrap(), 44_100);
    assert_eq!(
        h.control_in((0x80, 6, 0x0A00, 0).into(), 9),
        Err(HostError::Status(UrbStatus::Stall))
    );
    // Vendor bulk echo: 1500 bytes (short end) and 1024 bytes (ZLP end, ZLT = 0 on IN).
    let msg: Vec<u8> = (0..1500u32).map(|i| (i ^ (i >> 8)) as u8).collect();
    assert_eq!(h.vendor_exchange((0x01, 0x81), &msg, 4096).unwrap(), msg);
    let mut u = usbip::host::Urb::bulk_out(1, vec![0x5A; 1024]);
    u.zero_packet = true;
    assert_eq!(h.transfer(u).unwrap().status, UrbStatus::Ok);
    assert_eq!(h.bulk_in(0x81, 4096).unwrap(), vec![0x5A; 1024]);
    // MIDI events echoed on EP3.
    let ev = [[0x09, 0x90, 64, 1], [0x08, 0x80, 64, 0]];
    h.midi_send(0x03, &ev).unwrap();
    assert_eq!(h.midi_recv(0x83, 8).unwrap(), ev.to_vec());
    // Iso OUT on alt 1: 48 microframes of 64 bytes.
    h.set_interface(2, 1).unwrap();
    let pk: Vec<Vec<u8>> = (0..48).map(|i| vec![i as u8; 64]).collect();
    h.iso_out(0x02, pk).unwrap();
    let t = h.now + 2 * PS_PER_MS;
    h.step_to(t);
    // The ring of 4 dTDs is re-queued after each SOF; at least most packets land.
    assert!(
        h.sim.d.iso_bytes >= 40 * 64,
        "iso bytes {}",
        h.sim.d.iso_bytes
    );
    assert_no_notes(&h);
}

// TRLC-LINKS: REQ-SIM-061
/// A bus reset (UM10503 §24.10.3) flushes primed endpoints without completing them: the dTD
/// keeps its Active bit and ENDPTCOMPLETE stays clear, and endpoints 1..n are disabled, so
/// a driver that waits for the completion waits for ever.
#[test]
fn a_bus_reset_flushes_without_completion() {
    let mut h = th(true);
    h.enumerate(7, 500 * PS_PER_MS).unwrap();
    h.set_configuration(1).unwrap();
    let w = &mut h.sim;
    let done = w.r(COMPLETE);
    w.w(COMPLETE, done);
    let td = TD + 0xF00;
    w.dtd(td, 8, BUF);
    w.start(1, true, td);
    assert_ne!(w.r(STAT) & bit(1, true), 0);
    let now = w.now;
    let mut p = UsbPortRef {
        ctrl: &mut w.c,
        mem: &mut w.mem,
        clocks: &w.clk,
    };
    p.bus_reset_start(now, true);
    assert_eq!((w.r(STAT), w.r(COMPLETE)), (0, 0));
    assert_ne!(w.m(td + 4) & ACTIVE, 0);
    assert_eq!(w.r(EPCTRL + 4) & (1 << 7 | 1 << 23), 0);
}

// TRLC-LINKS: REQ-SIM-061, REQ-SIM-062
/// An endpoint disabled behind the driver's back: the host's transfer on it gets no answer,
/// the others go on.
#[test]
fn a_disabled_endpoint_does_not_answer() {
    let mut h = th(true);
    h.sim.diag.set_strict(false);
    h.enumerate(7, 500 * PS_PER_MS).unwrap();
    h.set_configuration(1).unwrap();
    assert!(h.sim.c.disable_endpoint(0x01));
    assert!(!h.sim.c.disable_endpoint(0x01), "it is off already");
    assert!(h.bulk_out(0x01, b"lost").is_err());
    h.midi_send(0x03, &[[0x09, 0x90, 64, 1]]).unwrap();
}
