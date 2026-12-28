// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Controller tests: a minimal device controller driver written here from UM10503 §24.10 (dQH /
//! dTD setup, priming) drives the registers; the tests act as the host through `UsbPortRef`.

use super::*;
use crate::bus::FlatMem;

const RAM: u32 = 0x2000_0000;
const EPLIST: u32 = RAM;
const TDS: u32 = RAM + 0x1000;
const BUF: u32 = RAM + 0x4000;

/// A dTD to build: transfer length, buffer, interrupt on complete, next link (1 terminates),
/// MultO.
struct Td {
    len: u32,
    buf: u32,
    ioc: bool,
    next: u32,
    multo: u32,
}

impl Td {
    // TRLC-LINKS: REQ-SIM-061
    /// A single terminated dTD with IOC.
    fn new(len: u32, buf: u32) -> Td {
        Td {
            len,
            buf,
            ioc: true,
            next: 1,
            multo: 0,
        }
    }
}

struct H {
    c: UsbController,
    mem: FlatMem,
    clk: FixedClocks,
    t: Ps,
    diag: Diag,
}

// TRLC-LINKS: REQ-SIM-061
fn acc(t: Ps) -> Access {
    Access::m4(t)
}

impl H {
    // TRLC-LINKS: REQ-SIM-061
    fn new(inst: UsbInstance) -> Self {
        let diag = Diag::new();
        H {
            c: UsbController::new(inst, diag.clone()),
            mem: FlatMem::new(RAM, 0x10000),
            clk: FixedClocks::good(),
            t: 0,
            diag,
        }
    }
    // TRLC-LINKS: REQ-SIM-061
    fn sync(&mut self) {
        self.c.advance(self.t, &mut self.mem);
    }
    // TRLC-LINKS: REQ-SIM-061
    fn r(&mut self, off: u32) -> u32 {
        self.sync();
        self.c.read(&acc(self.t), off, 4)
    }
    // TRLC-LINKS: REQ-SIM-061
    fn w(&mut self, off: u32, v: u32) {
        self.sync();
        self.c.write(&acc(self.t), (off, 4), v);
        self.sync();
    }
    // TRLC-LINKS: REQ-SIM-061
    fn us(&mut self, n: u64) {
        self.t += n * PS_PER_US;
        self.sync();
    }
    // TRLC-LINKS: REQ-SIM-061
    fn port(&mut self) -> UsbPortRef<'_> {
        UsbPortRef {
            ctrl: &mut self.c,
            mem: &mut self.mem,
            clocks: &self.clk,
        }
    }
    // TRLC-LINKS: REQ-SIM-061
    fn m32(&mut self, a: u32) -> u32 {
        self.mem.read_u32(a).unwrap()
    }
    // TRLC-LINKS: REQ-SIM-061
    fn s32(&mut self, a: u32, v: u32) {
        self.mem.write_u32(a, v).unwrap()
    }
    // TRLC-LINKS: REQ-SIM-061
    fn qh(ep: usize, dir_in: bool) -> u32 {
        EPLIST + (2 * ep as u32 + dir_in as u32) * 0x40
    }
    // TRLC-LINKS: REQ-SIM-061
    /// dQH init per §24.10.10.1.
    fn init_qh(&mut self, (ep, dir_in): (usize, bool), maxp: u32, extra: u32) {
        let q = Self::qh(ep, dir_in);
        self.s32(q, (maxp << 16) | extra);
        self.s32(q + 8, 1);
        self.s32(q + 0xC, 0);
    }
    // TRLC-LINKS: REQ-SIM-061
    /// dTD build per §24.10.11.2.
    fn dtd(&mut self, td: u32, d: Td) {
        self.s32(td, d.next);
        let ioc = if d.ioc { TOK_IOC } else { 0 };
        self.s32(td + 4, (d.len << 16) | ioc | (d.multo << 10) | TOK_ACTIVE);
        for k in 0..5 {
            let first = if k == 0 { d.buf & 0xFFF } else { 0 };
            self.s32(td + 8 + 4 * k, (d.buf & 0xFFFF_F000) + 0x1000 * k + first);
        }
    }
    // TRLC-LINKS: REQ-SIM-061
    /// Link `td` into an empty queue and prime (§24.10.11.3 "linked list is empty").
    fn queue(&mut self, ep: usize, dir_in: bool, td: u32) {
        let q = Self::qh(ep, dir_in);
        self.s32(q + 8, td);
        let t = self.m32(q + 0xC) & !(TOK_ACTIVE | TOK_HALTED);
        self.s32(q + 0xC, t);
        self.w(ENDPTPRIME, ep_bit(ep, dir_in));
    }
    // TRLC-LINKS: REQ-SIM-061
    /// Device init (§24.10.1) and connect; then the host resets the port.
    fn bring_up(&mut self, hs: bool) {
        self.w(USBMODE, 0x2 | MODE_SLOM);
        self.init_qh((0, false), 64, CAP_IOS);
        self.init_qh((0, true), 64, 0);
        self.w(ENDPOINTLISTADDR, EPLIST);
        self.w(USBCMD, 0); // ITC = 0: immediate interrupts
        self.w(USBINTR, 0x1_01C7);
        if self.c.instance() == UsbInstance::Usb0 {
            self.w(OTGSC, 1 << 3);
        } else {
            self.w(PORTSC1, PSC_PTS);
        }
        let t = self.t;
        self.port().set_vbus(t, true);
        self.w(USBCMD, CMD_RS);
        let t = self.t;
        assert_eq!(self.port().pullup(t), Some(UsbSpeed::Full));
        self.port().bus_reset_start(t, hs);
        self.us(10_000);
        let t = self.t;
        let sp = self.port().bus_reset_end(t);
        assert!(sp.is_some());
        let s = self.r(USBSTS);
        self.w(USBSTS, s);
    }
    // TRLC-LINKS: REQ-SIM-061
    fn setup(&mut self, pkt: [u8; 8]) -> Option<Handshake> {
        let t = self.t;
        self.port().setup(
            UsbToken {
                at: t,
                addr: 0,
                ep: 0,
            },
            pkt,
        )
    }
    // TRLC-LINKS: REQ-SIM-061
    fn input(&mut self, ep: u8, max: usize) -> Option<InResponse> {
        let t = self.t;
        self.port().input(UsbToken { at: t, addr: 0, ep }, max)
    }
    // TRLC-LINKS: REQ-SIM-061
    fn out(&mut self, ep: u8, pid: DataPid, d: &[u8]) -> Option<Handshake> {
        let t = self.t;
        self.port().out(UsbToken { at: t, addr: 0, ep }, pid, d)
    }
    // TRLC-LINKS: REQ-SIM-061
    fn sof(&mut self, frame: u16) {
        let t = self.t;
        self.port().sof(t, frame);
    }
}

// TRLC-LINKS: REQ-SIM-061
fn data(pid: DataPid, d: &[u8]) -> Option<InResponse> {
    Some(InResponse::Data(pid, d.to_vec()))
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn reset_values() {
    let mut h = H::new(UsbInstance::Usb0);
    // CAPLENGTH, HCSPARAMS, HCCPARAMS, DCIVERSION, DCCPARAMS (Table 459).
    let caps = [CAPLENGTH, HCSPARAMS, HCCPARAMS, DCIVERSION, DCCPARAMS].map(|o| h.r(o));
    assert_eq!(caps, [0x0100_0040, 0x0001_0011, 0x6, 1, 0x186]);
    // USBCMD ITC = 8; port enabled; ENDPTCTRL0 enabled; OTGSC IDPU = 1 and ID high
    // (B-device); BURSTSIZE.
    let ops = [
        h.r(USBCMD),
        h.r(PORTSC1) & PSC_PE,
        h.r(ENDPTCTRL0),
        h.r(OTGSC) & 0x1FF,
        h.r(BURSTSIZE),
    ];
    assert_eq!(ops, [0x0008_0000, PSC_PE, 0x0080_0080, 0x120, 0x1010]);
    let mut u1 = H::new(UsbInstance::Usb1);
    assert_eq!((u1.r(DCCPARAMS), u1.r(HCCPARAMS)), (0x184, 0x5));
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn attach_needs_run_vbus_clock_and_phy() {
    let mut h = H::new(UsbInstance::Usb0);
    h.w(USBMODE, 2);
    h.w(USBCMD, CMD_RS);
    let t = h.t;
    assert_eq!(h.port().pullup(t), None, "no VBUS");
    h.port().set_vbus(t, true);
    assert_eq!(h.port().pullup(t), Some(UsbSpeed::Full));
    h.clk.usb0_hz = Some(12_000_000);
    assert_eq!(h.port().pullup(t), None, "BASE_USB0_CLK not 480 MHz");
    assert!(h.diag.snapshot().iter().any(|n| n.msg.contains("480 MHz")));
    h.clk = FixedClocks::good();
    h.clk.phy = false;
    assert_eq!(h.port().pullup(t), None, "CREG0 USB0PHY powered down");
    h.clk = FixedClocks::good();
    h.w(USBCMD, 0);
    assert_eq!(h.port().pullup(t), None, "Run/Stop = 0");
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn bus_reset_and_speed() {
    let mut h = H::new(UsbInstance::Usb0);
    h.w(USBMODE, 2);
    h.w(USBINTR, STS_URI | STS_PCI);
    h.w(USBCMD, CMD_RS);
    h.w(ENDPTCTRL0 + 4, 0x0088_0088);
    let t = h.t;
    h.port().set_vbus(t, true);
    h.port().bus_reset_start(t, true);
    assert_ne!(h.r(USBSTS) & STS_URI, 0);
    assert_ne!(h.r(PORTSC1) & PSC_PR, 0);
    assert_eq!(
        h.r(ENDPTCTRL0 + 4) & 0x0080_0080,
        0,
        "endpoints 1..5 disabled by reset"
    );
    assert!(h.c.irq());
    h.w(USBSTS, STS_URI);
    h.us(10_000);
    let t = h.t;
    assert_eq!(h.port().bus_reset_end(t), Some(UsbSpeed::High));
    let p = h.r(PORTSC1);
    assert_eq!(p & (PSC_PR | PSC_HSP | PSC_CCS), PSC_HSP | PSC_CCS);
    assert_eq!((p >> 26) & 3, 2);
    assert_ne!(h.r(USBSTS) & STS_PCI, 0);
    // PFSC forces full speed (Table 484).
    h.w(PORTSC1, PSC_PFSC);
    let t = h.t;
    h.port().bus_reset_start(t, true);
    assert_eq!(h.port().bus_reset_end(t), Some(UsbSpeed::Full));
    assert_eq!(h.r(PORTSC1) & (PSC_HSP | (3 << 26)), 0);
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn setup_packet_lands_in_dqh() {
    let mut h = H::new(UsbInstance::Usb0);
    h.bring_up(true);
    let pkt = [0x80, 6, 0, 1, 0, 0, 18, 0];
    assert_eq!(h.setup(pkt), Some(Handshake::Ack));
    let q = H::qh(0, false);
    let mut b = [0u8; 8];
    h.mem.dma_read(q + 0x28, &mut b).unwrap();
    assert_eq!(b, pkt);
    assert_eq!(h.r(ENDPTSETUPSTAT), 1);
    assert_ne!(h.r(USBSTS) & STS_UI, 0, "IOS set");
    assert!(h.c.irq());
    // Tripwire mode (SLOM = 1): a second setup overwrites and clears SUTW.
    h.w(USBCMD, CMD_RS | CMD_SUTW);
    assert_eq!(h.setup([0x00, 9, 1, 0, 0, 0, 0, 0]), Some(Handshake::Ack));
    assert_eq!(h.r(USBCMD) & CMD_SUTW, 0);
    // Setup lockout (SLOM = 0): ignored while ENDPTSETUPSTAT is set.
    h.c.mode &= !MODE_SLOM;
    assert_eq!(h.setup(pkt), None);
    h.w(ENDPTSETUPSTAT, 1);
    assert_eq!(h.setup(pkt), Some(Handshake::Ack));
}

// TRLC-LINKS: REQ-SIM-061
/// GET_DESCRIPTOR setup received, one 64-byte IN dTD queued on EP0 (not yet primed).
fn control_in_queued() -> (H, Vec<u8>) {
    let mut h = H::new(UsbInstance::Usb0);
    h.bring_up(true);
    h.setup([0x80, 6, 0, 2, 0, 0, 0xFF, 0]);
    let payload: Vec<u8> = (0..64u8).collect();
    h.mem.dma_write(BUF, &payload).unwrap();
    h.dtd(TDS, Td::new(64, BUF));
    h.queue(0, true, TDS);
    (h, payload)
}

// TRLC-LINKS: REQ-SIM-061
/// The IN dTD primed after the setup was acknowledged.
fn control_in_primed() -> (H, Vec<u8>) {
    let (mut h, payload) = control_in_queued();
    h.w(ENDPTSETUPSTAT, 1);
    h.w(ENDPTPRIME, 1 << 16);
    (h, payload)
}

// TRLC-LINKS: REQ-SIM-061
/// The IN data stage sent (64 bytes and the zero-length packet).
fn control_in_sent() -> H {
    let (mut h, _) = control_in_primed();
    h.input(0, 64);
    h.input(0, 64);
    h
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn control_in_prime_fails_while_setup_pending() {
    // Prime fails while the setup is pending (§24.10.8.2).
    let (mut h, _) = control_in_queued();
    assert_eq!((h.r(ENDPTPRIME), h.r(ENDPTSTAT)), (0, 0));
    h.w(ENDPTSETUPSTAT, 1);
    h.w(ENDPTPRIME, 1 << 16);
    assert_eq!(h.r(ENDPTSTAT), 1 << 16);
}

// TRLC-LINKS: REQ-SIM-061, REQ-SIM-118
#[test]
fn a_flush_can_be_refused() {
    // §24.10.11.5: ENDPTFLUSH reads 0 and ENDPTSTAT still shows the endpoint primed; its data goes
    // out, and the flush after the refused ones works. A flush of nothing is not counted.
    let (mut h, payload) = control_in_primed();
    h.c.refuse_flushes(2);
    h.w(ENDPTFLUSH, 1 << 17);
    assert_eq!(h.c.flushes_to_refuse(), 2);
    for left in [1, 0] {
        h.w(ENDPTFLUSH, 1 << 16);
        assert_eq!((h.r(ENDPTFLUSH), h.r(ENDPTSTAT)), (0, 1 << 16));
        assert_eq!(h.c.flushes_to_refuse(), left);
    }
    assert_eq!(h.input(0, 64), data(DataPid::Data1, &payload));
    h.w(ENDPTFLUSH, 1 << 16);
    assert_eq!(h.r(ENDPTSTAT), 0);
}

// TRLC-LINKS: REQ-SIM-061, REQ-SIM-118
#[test]
fn a_prime_can_stick() {
    let queued = |after: Ps| {
        let (mut h, _) = control_in_queued();
        h.w(ENDPTSETUPSTAT, 1);
        h.c.set_faults(UsbFaults {
            primes_stick: Some(h.t + after),
            ..Default::default()
        });
        h
    };
    let mut h = queued(10 * PS_PER_US);
    h.w(ENDPTPRIME, 1 << 16);
    assert_eq!((h.r(ENDPTPRIME), h.r(ENDPTSTAT)), (0, 1 << 16), "before it");
    h.us(20);
    assert_eq!((h.r(ENDPTPRIME), h.r(ENDPTSTAT)), (0, 1 << 16), "it stays");
    assert_eq!(h.c.struck().primes, 0);
    let mut h = queued(0);
    for bits in [1 << 16, 1, 1 << 18] {
        h.w(ENDPTPRIME, bits);
        h.us(1000);
        assert_eq!((h.r(ENDPTPRIME), h.r(ENDPTSTAT)), (bits, 0));
        assert_eq!(h.c.next_event().filter(|&t| t <= h.t), None);
        h.c.refuse_flushes(1);
        h.w(ENDPTFLUSH, bits);
        assert_eq!(h.r(ENDPTPRIME), bits, "refused");
        h.w(ENDPTFLUSH, bits);
        assert_eq!(h.r(ENDPTPRIME), 0);
    }
    assert_eq!(h.c.struck().primes, 3);
    h.c.set_faults(UsbFaults::default());
    h.w(ENDPTPRIME, 1 << 16);
    assert_eq!((h.r(ENDPTPRIME), h.r(ENDPTSTAT)), (0, 1 << 16));
}

// TRLC-LINKS: REQ-SIM-061, REQ-SIM-118
#[test]
fn a_controller_reset_can_last_for_ever() {
    let (mut h, _) = control_in_primed();
    h.c.set_faults(UsbFaults {
        in_reset: true,
        ..Default::default()
    });
    assert_eq!(h.r(USBCMD) & CMD_RST, 0, "only once it is written");
    h.w(USBCMD, CMD_RST);
    h.us(5000);
    h.w(USBMODE, 2);
    h.w(USBCMD, CMD_RS);
    assert_eq!(h.r(USBCMD) & (CMD_RST | CMD_RS), CMD_RST);
    assert_eq!((h.r(USBMODE) & 3, h.r(ENDPTSTAT)), (2, 0));
    assert!(!h.c.running());
    assert_eq!(h.c.struck().in_reset, 1);
    h.c.chip_reset();
    assert_eq!(h.r(USBCMD) & CMD_RST, 0);
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn control_in_transfer_with_zlt() {
    // 64 bytes with maxp 64 and ZLT = 0: 64 then a zero-length packet (Table 507).
    let (mut h, payload) = control_in_primed();
    let first = (h.input(0, 64), h.r(ENDPTCOMPLETE));
    assert_eq!(first, (data(DataPid::Data1, &payload), 0));
    let zlp = (h.input(0, 64), h.r(ENDPTCOMPLETE));
    assert_eq!(zlp, (data(DataPid::Data0, &[]), 1 << 16));
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn control_in_dtd_retired() {
    let mut h = control_in_sent();
    assert_eq!(h.r(ENDPTSTAT), 0);
    assert_eq!(
        h.m32(TDS + 4) & 0xFFFF_00FF,
        0,
        "dTD retired: Total_bytes 0, not active"
    );
    assert_ne!(h.r(USBSTS) & STS_UI, 0);
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn unprimed_in_naks_and_naki_needs_naken() {
    // Not primed: NAK and ENDPTNAK; NAKI only with NAKEN.
    let mut h = control_in_sent();
    assert_eq!(h.input(0, 64), Some(InResponse::Nak));
    assert_eq!((h.r(ENDPTNAK), h.r(USBSTS) & STS_NAKI), (1 << 16, 0));
    h.w(ENDPTNAKEN, 1 << 16);
    assert_ne!(h.r(USBSTS) & STS_NAKI, 0);
    h.w(ENDPTNAK, 1 << 16);
    assert_eq!(h.r(USBSTS) & STS_NAKI, 0);
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn control_status_out_nyet_at_high_speed() {
    // Status stage OUT, DATA1 zero-length; NYET at high speed when the dTD completes.
    let mut h = control_in_sent();
    h.dtd(TDS + 0x20, Td::new(0, BUF));
    h.queue(0, false, TDS + 0x20);
    assert_eq!(h.out(0, DataPid::Data1, &[]), Some(Handshake::Nyet));
    assert_eq!(h.r(ENDPTCOMPLETE) & 1, 1);
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn zlt_disabled_sends_no_zero_length_packet() {
    let mut h = H::new(UsbInstance::Usb0);
    h.bring_up(true);
    h.init_qh((0, true), 64, CAP_ZLT);
    h.dtd(
        TDS,
        Td {
            ioc: false,
            ..Td::new(64, BUF)
        },
    );
    h.queue(0, true, TDS);
    assert!(matches!(h.input(0, 64), Some(InResponse::Data(_, d)) if d.len() == 64));
    assert_eq!(h.r(ENDPTSTAT), 0, "retired after one packet (Table 508)");
    assert_eq!(h.r(USBSTS) & STS_UI, 0, "no IOC, no short packet: no UI");
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn staged_device_address() {
    let mut h = H::new(UsbInstance::Usb0);
    h.bring_up(true);
    h.setup([0, 5, 7, 0, 0, 0, 0, 0]);
    h.w(ENDPTSETUPSTAT, 1);
    h.w(DEVICEADDR, (7 << 25) | (1 << 24));
    assert_eq!(h.r(DEVICEADDR), 1 << 24, "staged, USBADR still 0");
    h.dtd(TDS, Td::new(0, BUF));
    h.queue(0, true, TDS);
    assert_eq!(h.input(0, 64), data(DataPid::Data1, &[]));
    assert_eq!(h.r(DEVICEADDR), 7 << 25);
    let t = h.t;
    assert_eq!(
        h.port().setup(
            UsbToken {
                at: t,
                addr: 0,
                ep: 0
            },
            [0; 8]
        ),
        None,
        "address 0 no longer answered"
    );
    assert_eq!(
        h.port().setup(
            UsbToken {
                at: t,
                addr: 7,
                ep: 0
            },
            [0x80, 0, 0, 0, 0, 0, 2, 0]
        ),
        Some(Handshake::Ack)
    );
}

// TRLC-LINKS: REQ-SIM-061
/// Enable EP1 bulk OUT/IN with maxp 512.
fn bulk_ep1(h: &mut H) {
    h.init_qh((1, false), 512, 0);
    h.init_qh((1, true), 512, 0);
    h.w(
        ENDPTCTRL0 + 4,
        (1 << 23) | (1 << 22) | (2 << 18) | (1 << 7) | (1 << 6) | (2 << 2),
    );
}

// TRLC-LINKS: REQ-SIM-061
/// EP1 bulk OUT with two linked 1024-byte dTDs queued.
fn bulk_out_queued() -> H {
    let mut h = H::new(UsbInstance::Usb0);
    h.bring_up(true);
    bulk_ep1(&mut h);
    h.dtd(
        TDS,
        Td {
            next: TDS + 0x20,
            ..Td::new(1024, BUF)
        },
    );
    h.dtd(TDS + 0x20, Td::new(1024, BUF + 0x800));
    h.queue(1, false, TDS);
    h
}

// TRLC-LINKS: REQ-SIM-061
/// One 512-byte packet, its retry, then a 3-byte short packet.
fn bulk_out_short_packet() -> (H, Option<Handshake>) {
    let mut h = bulk_out_queued();
    let a = vec![0xAAu8; 512];
    h.out(1, DataPid::Data0, &a);
    h.out(1, DataPid::Data0, &a);
    let hs = h.out(1, DataPid::Data1, &[1, 2, 3]);
    (h, hs)
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn bulk_out_toggle_mismatch_is_acked_and_discarded() {
    let mut h = bulk_out_queued();
    let a = vec![0xAAu8; 512];
    assert_eq!(h.out(1, DataPid::Data0, &a), Some(Handshake::Ack));
    // Retry of the same packet (toggle mismatch): ACKed and discarded.
    assert_eq!(h.out(1, DataPid::Data0, &a), Some(Handshake::Ack));
    assert_eq!((h.m32(H::qh(1, false) + 0xC) >> 16) & 0x7FFF, 512);
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn bulk_out_short_packet_and_queue_advance() {
    // Short packet ends the dTD; UI; the queue advances to the second dTD.
    let (mut h, hs) = bulk_out_short_packet();
    assert_eq!(hs, Some(Handshake::Nyet));
    let tok = h.m32(TDS + 4);
    assert_eq!(((tok >> 16) & 0x7FFF, tok & TOK_ACTIVE), (1024 - 515, 0));
    let next = (h.m32(H::qh(1, false) + 4), h.r(ENDPTSTAT));
    assert_eq!(next, (TDS + 0x20, 1 << 1));
    let mut b = [0u8; 4];
    h.mem.dma_read(BUF + 511, &mut b).unwrap();
    assert_eq!(b, [0xAA, 1, 2, 3]);
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn bulk_out_long_packet_halts_and_flushes() {
    // Long packet: buffer error, halted, endpoint flushed, UEI, NAK.
    let (mut h, _) = bulk_out_short_packet();
    let long = vec![0u8; 600];
    assert_eq!(h.out(1, DataPid::Data0, &long), Some(Handshake::Nak));
    let err = h.m32(TDS + 0x24) & (TOK_HALTED | TOK_BUFERR);
    let flushed = (h.r(ENDPTSTAT), h.r(USBSTS) & STS_UEI != 0);
    assert_eq!((err, flushed), (TOK_HALTED | TOK_BUFERR, (0, true)));
    assert_eq!(
        h.m32(H::qh(1, false) + 4),
        TDS + 0x20,
        "dQH left on the dTD in error"
    );
}

/// The controller stores the leading data of an IN packet in its TX FIFO when it loads the
/// dTD (§24.10.6.1): a buffer rewritten after the prime does not change the packet already
/// fetched, and a dTD linked behind it (§24.10.11.3) is fetched when the queue advances.
// TRLC-LINKS: REQ-SIM-061
#[test]
fn bulk_in_leading_data_fetched_at_dtd_load() {
    let mut h = H::new(UsbInstance::Usb0);
    h.bring_up(true);
    bulk_ep1(&mut h);
    h.mem.dma_write(BUF, &[0xA1; 16]).unwrap();
    h.dtd(TDS, Td::new(16, BUF));
    h.queue(1, true, TDS);
    // Firmware reuses the buffer for the next message and links a second dTD behind the
    // primed one (non-empty list: ATDTW tripwire, ENDPTSTAT still set, no re-prime).
    h.mem.dma_write(BUF, &[0xB2; 16]).unwrap();
    h.dtd(TDS + 0x20, Td::new(16, BUF));
    h.s32(TDS, TDS + 0x20);
    let c = h.r(USBCMD);
    h.w(USBCMD, c | CMD_ATDTW);
    assert_ne!(h.r(ENDPTSTAT) & (1 << 17), 0);
    assert_eq!(h.input(1, 512), data(DataPid::Data0, &[0xA1; 16]));
    assert_eq!(h.input(1, 512), data(DataPid::Data1, &[0xB2; 16]));
    assert_eq!(h.input(1, 512), Some(InResponse::Nak));
    // Multi-packet dTD: packet 1 is fetched at load, packet 2 behind it once packet 1 went.
    h.mem.dma_write(BUF, &[0x11; 1024]).unwrap();
    h.dtd(TDS, Td::new(1024, BUF));
    h.queue(1, true, TDS);
    h.mem.dma_write(BUF, &[0x22; 1024]).unwrap();
    assert_eq!(h.input(1, 512), data(DataPid::Data0, &[0x11; 512]));
    h.mem.dma_write(BUF + 512, &[0x33; 512]).unwrap();
    assert_eq!(h.input(1, 512), data(DataPid::Data1, &[0x22; 512]));
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn bulk_in_stall_and_ping() {
    let mut h = H::new(UsbInstance::Usb0);
    h.bring_up(true);
    bulk_ep1(&mut h);
    let t = h.t;
    assert_eq!(
        h.port().ping(UsbToken {
            at: t,
            addr: 0,
            ep: 1
        }),
        Some(Handshake::Nak)
    );
    let c = h.r(ENDPTCTRL0 + 4);
    h.w(ENDPTCTRL0 + 4, c | (1 << 16) | 1);
    assert_eq!(h.input(1, 512), Some(InResponse::Stall));
    let t = h.t;
    assert_eq!(
        h.port().ping(UsbToken {
            at: t,
            addr: 0,
            ep: 1
        }),
        Some(Handshake::Stall)
    );
    let c = h.r(ENDPTCTRL0 + 4);
    h.w(ENDPTCTRL0 + 4, c & !((1 << 16) | 1));
    h.dtd(TDS, Td::new(700, BUF));
    h.queue(1, true, TDS);
    assert!(matches!(h.input(1, 512), Some(InResponse::Data(DataPid::Data0, d)) if d.len() == 512));
    assert!(matches!(h.input(1, 512), Some(InResponse::Data(DataPid::Data1, d)) if d.len() == 188));
    assert_eq!(h.r(ENDPTCOMPLETE), 1 << 17);
    // Data toggle reset (TXR).
    let c = h.r(ENDPTCTRL0 + 4);
    h.w(ENDPTCTRL0 + 4, c | (1 << 22));
    h.dtd(TDS, Td::new(1, BUF));
    h.queue(1, true, TDS);
    assert!(matches!(
        h.input(1, 512),
        Some(InResponse::Data(DataPid::Data0, _))
    ));
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn control_stall_cleared_by_setup_and_held_while_setupstat() {
    let mut h = H::new(UsbInstance::Usb0);
    h.bring_up(true);
    h.setup([0x80, 6, 0, 0x0F, 0, 0, 5, 0]);
    h.w(ENDPTCTRL0, 0x0001_0001);
    assert_eq!(
        h.r(ENDPTCTRL0) & 0x0001_0001,
        0,
        "stall cleared while ENDPTSETUPSTAT set"
    );
    h.w(ENDPTSETUPSTAT, 1);
    h.w(ENDPTCTRL0, 0x0001_0001);
    assert_eq!(h.input(0, 64), Some(InResponse::Stall));
    assert_eq!(h.setup([0x80, 6, 0, 1, 0, 0, 18, 0]), Some(Handshake::Ack));
    assert_eq!(h.r(ENDPTCTRL0) & 0x0001_0001, 0);
}

// TRLC-LINKS: REQ-SIM-061
/// EP2 iso IN and OUT with the given MULT and maxp.
fn iso_ep2(h: &mut H, mult: u32, maxp: u32) {
    h.init_qh((2, true), maxp, mult << 30);
    h.init_qh((2, false), maxp, mult << 30);
    h.w(ENDPTCTRL0 + 8, (1 << 23) | (1 << 18) | (1 << 7) | (1 << 2));
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn iso_in_waits_for_sof_and_counts_pids() {
    let mut h = H::new(UsbInstance::Usb0);
    h.bring_up(true);
    iso_ep2(&mut h, 3, 8);
    h.sof(100);
    // Example 1 of §24.9.2.1: MULT 3, maxp 8, 15 bytes: DATA2 8, DATA1 7, DATA0 0.
    let d: Vec<u8> = (1..=15).collect();
    h.mem.dma_write(BUF, &d).unwrap();
    h.dtd(TDS, Td::new(15, BUF));
    h.queue(2, true, TDS);
    assert_eq!(
        h.r(ENDPTSTAT),
        1 << 18,
        "prime completes, delivery waits for SOF"
    );
    assert_eq!(h.input(2, 24), data(DataPid::Data0, &[]));
    h.us(125);
    h.sof(100);
    let pkts = [h.input(2, 24), h.input(2, 24), h.input(2, 24)];
    let want = [
        data(DataPid::Data2, &d[..8]),
        data(DataPid::Data1, &d[8..]),
        data(DataPid::Data0, &[]),
    ];
    assert_eq!(pkts, want);
    // ENDPTCOMPLETE and FRAME_N.
    let done = (h.r(ENDPTCOMPLETE), h.m32(TDS + 0xC) & 0x7FF);
    assert_eq!(done, (1 << 18, 100));
    // Example 2: MultO = 2: DATA1 8, DATA0 7.
    h.dtd(
        TDS,
        Td {
            multo: 2,
            ..Td::new(15, BUF)
        },
    );
    h.queue(2, true, TDS);
    h.us(125);
    h.sof(100);
    assert_eq!(h.input(2, 24), data(DataPid::Data1, &d[..8]));
    assert_eq!(h.input(2, 24), data(DataPid::Data0, &d[8..]));
    // Fulfillment error: one of three transactions, then the next SOF.
    h.dtd(TDS, Td::new(15, BUF));
    h.queue(2, true, TDS);
    h.us(125);
    h.sof(101);
    h.input(2, 24);
    h.us(125);
    h.sof(101);
    assert_eq!(h.m32(TDS + 4) & TOK_XACTERR, TOK_XACTERR);
    assert_ne!(h.r(USBSTS) & STS_UEI, 0);
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn iso_out_mdata_sequence_and_unprimed_drop() {
    let mut h = H::new(UsbInstance::Usb0);
    h.bring_up(true);
    iso_ep2(&mut h, 2, 16);
    assert_eq!(
        h.out(2, DataPid::Data0, &[1; 16]),
        None,
        "unprimed iso OUT ignored"
    );
    h.dtd(TDS, Td::new(64, BUF));
    h.queue(2, false, TDS);
    h.us(125);
    h.sof(5);
    assert_eq!(h.out(2, DataPid::MData, &[7; 16]), None);
    assert_eq!(h.r(ENDPTCOMPLETE), 0);
    h.out(2, DataPid::Data1, &[8; 10]);
    assert_eq!(h.r(ENDPTCOMPLETE), 1 << 2);
    assert_eq!((h.m32(TDS + 4) >> 16) & 0x7FFF, 64 - 26);
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn frindex_follows_sof() {
    let mut h = H::new(UsbInstance::Usb0);
    h.bring_up(true);
    h.sof(0x123);
    assert_eq!(h.r(FRINDEX), 0x123 << 3);
    h.sof(0x123);
    h.sof(0x123);
    assert_eq!(h.r(FRINDEX), (0x123 << 3) | 2);
    h.sof(0x124);
    assert_eq!(h.r(FRINDEX), 0x124 << 3);
    assert_ne!(h.r(USBSTS) & STS_SRI, 0);
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn sri_substitute_before_connect() {
    let mut h = H::new(UsbInstance::Usb0);
    h.w(USBMODE, 2);
    h.w(USBCMD, CMD_RS);
    h.us(900);
    assert_eq!(h.r(USBSTS) & STS_SRI, 0);
    h.us(200);
    assert_ne!(
        h.r(USBSTS) & STS_SRI,
        0,
        "SRI every 1 ms in the prelude to connect (Table 467)"
    );
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn suspend_resume_and_remote_wakeup() {
    let mut h = H::new(UsbInstance::Usb0);
    h.bring_up(true);
    let t = h.t;
    h.port().suspend(t);
    assert_ne!(h.r(PORTSC1) & PSC_SUSP, 0);
    assert_ne!(h.r(USBSTS) & STS_SLI, 0);
    assert_eq!(h.setup([0; 8]), None, "suspended: no response");
    h.w(PORTSC1, PSC_PHCD);
    let t = h.t;
    h.port().resume(t, false);
    assert_ne!(h.r(PORTSC1) & PSC_FPR, 0);
    assert_eq!(h.r(PORTSC1) & PSC_PHCD, 0, "PHCD cleared on resume");
    assert_ne!(h.r(USBSTS) & STS_PCI, 0);
    h.us(20_000);
    let t = h.t;
    h.port().resume(t, true);
    let p = h.r(PORTSC1);
    assert_eq!(p & (PSC_SUSP | PSC_FPR), 0);
    assert_eq!(h.r(USBSTS) & STS_SLI, 0);
    // Remote wakeup: software drives resume with FPR after >= 5 ms of suspend.
    let t = h.t;
    h.port().suspend(t);
    let t = h.t;
    assert!(!h.port().remote_wakeup(t));
    h.us(6000);
    h.w(PORTSC1, PSC_FPR);
    let t = h.t;
    assert!(h.port().remote_wakeup(t));
    assert!(!h.diag.snapshot().iter().any(|n| n.msg.contains("5 ms")));
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn interrupt_threshold_limits_rate() {
    let mut h = H::new(UsbInstance::Usb0);
    h.bring_up(true);
    h.w(USBCMD, CMD_RS | (8 << 16)); // ITC = 8 microframes = 1 ms
    h.setup([0; 8]);
    assert!(h.c.irq(), "first interrupt at once");
    h.w(USBSTS, STS_UI);
    h.w(ENDPTSETUPSTAT, 1);
    h.us(100);
    h.setup([0; 8]);
    assert_ne!(h.r(USBSTS) & STS_UI, 0, "status set at once");
    assert!(!h.c.irq(), "line held until the next threshold");
    assert!(h.c.next_event().is_some());
    h.us(900);
    assert!(h.c.irq());
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn otgsc_vbus_debounce_and_interrupts() {
    let mut h = H::new(UsbInstance::Usb0);
    h.w(OTGSC, (1 << 3) | (1 << 27));
    let t = h.t;
    h.port().set_vbus(t, true);
    assert_eq!(h.r(OTGSC) & (1 << 11), 0, "1 ms debounce");
    h.us(1000);
    let v = h.r(OTGSC);
    assert_ne!(v & (1 << 11), 0, "BSV");
    assert_ne!(v & (1 << 19), 0, "BSVIS");
    assert!(h.c.irq());
    h.w(OTGSC, (1 << 3) | (1 << 27) | (1 << 19));
    assert!(!h.c.irq());
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn usb1_full_speed_phy_and_ulpi_viewport() {
    let mut h = H::new(UsbInstance::Usb1);
    h.w(USBMODE, 2);
    h.w(USBCMD, CMD_RS);
    let t = h.t;
    h.port().set_vbus(t, true);
    assert_eq!(h.port().pullup(t), None, "PTS reserved: no PHY selected");
    h.w(PORTSC1, PSC_PTS);
    assert_eq!(h.port().pullup(t), Some(UsbSpeed::Full));
    h.port().bus_reset_start(t, true);
    assert_eq!(
        h.port().bus_reset_end(t),
        Some(UsbSpeed::Full),
        "on-chip PHY is full speed only"
    );
    h.w(ENDPTCTRL0 + 4 * 4, 0x0080_0080);
    assert!(
        h.diag
            .snapshot()
            .iter()
            .any(|n| n.msg.contains("reserved offset")),
        "ENDPTCTRL4 does not exist"
    );
    // ULPI PHY: HS capable, viewport read of the vendor ID.
    h.c.attach_ulpi(Box::new(GenericUlpiPhy::new(0x0424, 0x0007)));
    h.w(PORTSC1, 2 << 30);
    assert_ne!(h.r(ULPIVIEWPORT) & (1 << 27), 0, "ULPISS");
    h.w(ULPIVIEWPORT, (1 << 30) | (0x01 << 16));
    let v = h.r(ULPIVIEWPORT);
    assert_eq!(v & (1 << 30), 0);
    assert_eq!((v >> 8) & 0xFF, 0x04);
    let t = h.t;
    h.port().bus_reset_start(t, true);
    assert_eq!(h.port().bus_reset_end(t), Some(UsbSpeed::High));
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn controller_reset_keeps_otg_and_detaches() {
    let mut h = H::new(UsbInstance::Usb0);
    h.bring_up(true);
    h.w(PORTSC1, 1 << 14);
    h.w(USBCMD, CMD_RST);
    assert_eq!(h.r(USBCMD), 0x0008_0000);
    assert_eq!(h.r(USBMODE), 0);
    assert_eq!(h.r(OTGSC) & 0xFF, 1 << 3, "OTGSC survives USBCMD.RST");
    assert_eq!(h.r(PORTSC1) & PSC_PIC, 1 << 14);
    let t = h.t;
    assert_eq!(h.port().pullup(t), None);
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn ep0_in_longer_than_wlength_is_flagged() {
    let mut h = H::new(UsbInstance::Usb0);
    h.bring_up(true);
    // A class request asking for 2 bytes; the driver primes a 14-byte reply (a firmware bug).
    h.setup([0xA1, 0x02, 0x00, 0x01, 0x01, 0x10, 2, 0]);
    h.w(ENDPTSETUPSTAT, 1);
    h.dtd(TDS, Td::new(14, BUF));
    h.queue(0, true, TDS);
    let n = h.diag.snapshot();
    assert!(
        n.iter()
            .any(|x| x.sev == crate::diag::Severity::Misuse && x.msg.contains("wLength 2")),
        "{n:?}"
    );
    // The hardware still sends it: the host sees more than it asked for.
    assert!(matches!(h.input(0, 64), Some(InResponse::Data(_, d)) if d.len() == 14));
    // Within wLength (and a trailing zero-length dTD) is fine.
    let mut g = H::new(UsbInstance::Usb0);
    g.bring_up(true);
    g.setup([0x80, 6, 0, 1, 0, 0, 18, 0]);
    g.w(ENDPTSETUPSTAT, 1);
    g.dtd(TDS, Td::new(18, BUF));
    g.queue(0, true, TDS);
    g.input(0, 64);
    g.dtd(TDS, Td::new(0, BUF));
    g.queue(0, true, TDS);
    assert!(!g.diag.snapshot().iter().any(|x| x.msg.contains("wLength")));
}

// TRLC-LINKS: REQ-SIM-061
#[test]
fn snapshot_by_clone_is_independent() {
    let mut h = H::new(UsbInstance::Usb1);
    h.c.attach_ulpi(Box::new(GenericUlpiPhy::new(1, 2)));
    h.w(USBMODE, 2);
    let snap = h.c.clone();
    h.w(USBMODE, 0);
    h.w(USBCMD, CMD_RST);
    assert_eq!(h.r(USBMODE), 0);
    h.c = snap;
    assert_eq!(h.r(USBMODE), 2);
    h.w(PORTSC1, 2 << 30);
    h.w(ULPIVIEWPORT, (1 << 30) | (0x02 << 16));
    assert_eq!(
        (h.r(ULPIVIEWPORT) >> 8) & 0xFF,
        2,
        "cloned PHY keeps its registers"
    );
}
