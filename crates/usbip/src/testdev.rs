// ENGMODEL-OWNER-UNIT: FU-USBIP
//! A behavioural USB device written from USB 2.0 ch. 9, USB Audio 2.0 and USB MIDI 1.0, with our
//! own descriptors (vendor 0x1209 = pid.codes, product 0x0001 = its test PID). It lets the host
//! and the USB/IP server be tested without a chip model:
//!
//! - interface 0: vendor class, bulk 0x01 OUT / 0x81 IN: every OUT transfer (ended by a short
//!   packet) is echoed back as one IN transfer;
//! - interfaces 1 and 2 (with an IAD): UAC2 audio control with clock source 0x10 (48 kHz or
//!   44.1 kHz, CUR/RANGE of SAM_FREQ, CLOCK_VALID), and a streaming interface with an iso OUT
//!   endpoint 0x02 on alternate setting 1;
//! - interface 3: MIDI streaming, bulk 0x03 OUT / 0x83 IN: event packets are echoed.
//!
//! [`descriptors`] gives the byte layout; [`ModelDevice`] implements the bus side.

use sim_core::usb::{DataPid, Handshake, InResponse, UsbDevicePort, UsbSpeed, UsbToken};
use sim_core::Ps;
use std::collections::VecDeque;

pub const VID: u16 = 0x1209;
pub const PID: u16 = 0x0001;
pub const CLOCK_ID: u8 = 0x10;

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// Device descriptor (USB 2.0 Table 9-8): class EF/02/01 (interface association, IAD ECN).
pub fn device_descriptor() -> Vec<u8> {
    vec![
        18,
        1,
        0x00,
        0x02,
        0xEF,
        0x02,
        0x01,
        64,
        VID as u8,
        (VID >> 8) as u8,
        PID as u8,
        (PID >> 8) as u8,
        0x00,
        0x01,
        1,
        2,
        3,
        1,
    ]
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
pub fn qualifier_descriptor() -> Vec<u8> {
    vec![10, 6, 0x00, 0x02, 0xEF, 0x02, 0x01, 64, 1, 0]
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// Configuration descriptor set for the given speed.
pub fn descriptors(hs: bool) -> Vec<u8> {
    let bulk: u16 = if hs { 512 } else { 64 };
    let iso: u16 = if hs { 64 } else { 384 };
    let mut v: Vec<u8> = vec![9, 2, 0, 0, 4, 1, 0, 0xC0, 50];
    v.extend(vendor_interface(bulk));
    v.extend(audio_control_interface());
    v.extend(audio_streaming_interface(iso));
    v.extend(midi_interface(bulk));
    let n = v.len() as u16;
    v[2] = n as u8;
    v[3] = (n >> 8) as u8;
    v
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// Interface 0: vendor bulk, endpoints 0x81 and 0x01 of `bulk` bytes.
fn vendor_interface(bulk: u16) -> Vec<u8> {
    let (bl, bh) = (bulk as u8, (bulk >> 8) as u8);
    let mut v = vec![9, 4, 0, 0, 2, 0xFF, 0, 0, 0];
    v.extend([7, 5, 0x81, 2, bl, bh, 0]);
    v.extend([7, 5, 0x01, 2, bl, bh, 0]);
    v
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// The IAD of interfaces 1-2 (audio, UAC2 protocol, IP version 0x20) and interface 1, audio
/// control (UAC2 §4.7): clock source, input terminal, output terminal.
fn audio_control_interface() -> Vec<u8> {
    let mut v = vec![8, 0x0B, 1, 2, 1, 0, 0x20, 0];
    v.extend([9, 4, 1, 0, 0, 1, 1, 0x20, 0]);
    let ac_total: u16 = 9 + 8 + 17 + 12;
    v.extend([
        9,
        0x24,
        1,
        0x00,
        0x02,
        0x08,
        ac_total as u8,
        (ac_total >> 8) as u8,
        0,
    ]);
    // Clock source: internal programmable, frequency read/write, validity read.
    v.extend([8, 0x24, 0x0A, CLOCK_ID, 0x03, 0x07, 0, 0]);
    // Input terminal 1 (USB streaming), 2 channels, clock 0x10.
    v.extend([
        17, 0x24, 0x02, 1, 0x01, 0x01, 0, CLOCK_ID, 2, 3, 0, 0, 0, 0, 0, 0, 0,
    ]);
    // Output terminal 2 (speaker) fed by terminal 1.
    v.extend([12, 0x24, 0x03, 2, 0x01, 0x03, 0, 1, CLOCK_ID, 0, 0, 0]);
    v
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// Interface 2: audio streaming, alt 0 (no endpoint) and alt 1 (iso OUT 0x02 of `iso` bytes).
fn audio_streaming_interface(iso: u16) -> Vec<u8> {
    let mut v = vec![9, 4, 2, 0, 0, 1, 2, 0x20, 0];
    v.extend([9, 4, 2, 1, 1, 1, 2, 0x20, 0]);
    v.extend([16, 0x24, 1, 1, 0, 1, 1, 0, 0, 0, 2, 3, 0, 0, 0, 0]);
    v.extend([6, 0x24, 2, 1, 4, 24]);
    v.extend([7, 5, 0x02, 0x09, iso as u8, (iso >> 8) as u8, 1]);
    v.extend([8, 0x25, 1, 0, 0, 0, 0, 0]);
    v
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// Interface 3: MIDI streaming (USB MIDI 1.0 §6), bulk endpoints 0x03 and 0x83.
fn midi_interface(bulk: u16) -> Vec<u8> {
    let (bl, bh) = (bulk as u8, (bulk >> 8) as u8);
    let mut v = vec![9, 4, 3, 0, 2, 1, 3, 0, 0];
    let ms_total: u16 = 7 + 6 + 9 + 9 + 5 + 9 + 5;
    v.extend([
        7,
        0x24,
        1,
        0x00,
        0x01,
        ms_total as u8,
        (ms_total >> 8) as u8,
    ]);
    v.extend([6, 0x24, 2, 1, 1, 0]); // MIDI IN jack, embedded, id 1
    v.extend([9, 0x24, 3, 1, 2, 1, 1, 1, 0]); // MIDI OUT jack, embedded, id 2, source jack 1
    v.extend([9, 5, 0x03, 2, bl, bh, 0, 0, 0]);
    v.extend([5, 0x25, 1, 1, 1]);
    v.extend([9, 5, 0x83, 2, bl, bh, 0, 0, 0]);
    v.extend([5, 0x25, 1, 1, 2]);
    v
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
pub fn string_descriptor(i: u8) -> Option<Vec<u8>> {
    let s = match i {
        0 => return Some(vec![4, 3, 0x09, 0x04]),
        1 => "open-helixlt",
        2 => "Test device",
        3 => "0001",
        _ => return None,
    };
    let mut v = vec![0, 3];
    for u in s.encode_utf16() {
        v.extend(u.to_le_bytes());
    }
    v[0] = v.len() as u8;
    Some(v)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Ctl {
    Idle,
    /// IN data stage with the reply; then OUT status.
    InData,
    /// OUT data stage collecting `wLength` bytes; then IN status.
    OutData,
    /// Waiting for the IN status (zero-length) of a no-data or OUT-data request.
    InStatus,
    /// Waiting for the OUT status of an IN request.
    OutStatus,
}

/// What an interface-0 handler wants after one complete bulk OUT transfer on EP 0x01.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct VendorReply {
    /// IN transfers to queue on EP 0x81, in order (each ends with a short or zero-length
    /// packet).
    pub transfers: Vec<Vec<u8>>,
    /// Drop off the bus (pull-up off) right after this transfer.
    pub disconnect: bool,
}

/// Interface-0 handler: called with each complete bulk OUT transfer on EP 0x01.
pub type VendorHandler = Box<dyn FnMut(&[u8]) -> VendorReply + Send>;

/// The test device, bus side.
pub struct ModelDevice {
    vendor: Option<VendorHandler>,
    vid: u16,
    pid: u16,
    /// Drop off the bus after this many more EP1 packets (OUT or IN), to cut power in the
    /// middle of a transfer. `None` = never.
    pub disconnect_after_packets: Option<u32>,
    vbus: bool,
    pub connected: bool,
    speed: Option<UsbSpeed>,
    host_hs: bool,
    addr: u8,
    pending_addr: Option<u8>,
    pub config: u8,
    pub alt: [u8; 4],
    suspended: bool,
    pub remote_wakeup_enabled: bool,
    pub wake_request: bool,
    setup: [u8; 8],
    ctl: Ctl,
    reply: Vec<u8>,
    sent: usize,
    out_buf: Vec<u8>,
    in_toggle: [DataPid; 16],
    out_toggle: [DataPid; 16],
    halted: [bool; 32],
    pub sample_rate: u32,
    vendor_rx: Vec<u8>,
    vendor_tx: VecDeque<Vec<u8>>,
    vendor_tx_off: usize,
    midi_tx: VecDeque<u8>,
    pub iso_bytes: usize,
    pub iso_packets: usize,
    pub frame: u16,
    pub sofs: u64,
}

impl Default for ModelDevice {
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn default() -> Self {
        ModelDevice {
            vendor: None,
            vid: VID,
            pid: PID,
            disconnect_after_packets: None,
            vbus: false,
            connected: true,
            speed: None,
            host_hs: false,
            addr: 0,
            pending_addr: None,
            config: 0,
            alt: [0; 4],
            suspended: false,
            remote_wakeup_enabled: false,
            wake_request: false,
            setup: [0; 8],
            ctl: Ctl::Idle,
            reply: Vec::new(),
            sent: 0,
            out_buf: Vec::new(),
            in_toggle: [DataPid::Data0; 16],
            out_toggle: [DataPid::Data0; 16],
            halted: [false; 32],
            sample_rate: 48_000,
            vendor_rx: Vec::new(),
            vendor_tx: VecDeque::new(),
            vendor_tx_off: 0,
            midi_tx: VecDeque::new(),
            iso_bytes: 0,
            iso_packets: 0,
            frame: 0,
            sofs: 0,
        }
    }
}

impl ModelDevice {
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    pub fn new() -> Self {
        Self::default()
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// Replace the interface-0 echo with `h`.
    pub fn with_vendor(mut self, h: VendorHandler) -> Self {
        self.vendor = Some(h);
        self
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// Present another idVendor/idProduct in the device descriptor.
    pub fn with_ids(mut self, vid: u16, pid: u16) -> Self {
        self.vid = vid;
        self.pid = pid;
        self
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// Pull-up off: the host sees a disconnect at its next slot. `plug_back` reconnects.
    pub fn unplug(&mut self) {
        self.connected = false;
        self.reset_state();
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    pub fn plug_back(&mut self) {
        self.connected = true;
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn device_desc(&self) -> Vec<u8> {
        let mut d = device_descriptor();
        d[8..10].copy_from_slice(&self.vid.to_le_bytes());
        d[10..12].copy_from_slice(&self.pid.to_le_bytes());
        d
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn count_ep1_packet(&mut self) {
        if let Some(n) = self.disconnect_after_packets.as_mut() {
            *n = n.saturating_sub(1);
            if *n == 0 {
                self.disconnect_after_packets = None;
                self.connected = false;
                self.reset_state();
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn hs(&self) -> bool {
        self.speed == Some(UsbSpeed::High)
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn bulk_maxp(&self) -> usize {
        if self.hs() {
            512
        } else {
            64
        }
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn ep_ok(&self, ep: u8) -> bool {
        ep == 0 || (self.config == 1 && matches!(ep, 1..=3))
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// Chapter 9 and class requests. Returns the IN reply, `Some(empty)` for OUT/no-data
    /// requests accepted, or `None` to STALL.
    fn request(&mut self, s: [u8; 8], data: &[u8]) -> Option<Vec<u8>> {
        let (bm, req) = (s[0], s[1]);
        let val = u16::from_le_bytes([s[2], s[3]]);
        let idx = u16::from_le_bytes([s[4], s[5]]);
        match bm {
            0x80 => self.device_in(req, val),
            0x00 => self.device_out(req, val),
            0x81 | 0x01 => self.interface_request((bm, req), (val, idx)),
            0x82 | 0x02 => self.endpoint_request((bm, req), (val, idx)),
            // UAC2 §5.2.2 requests to the clock source on interface 1.
            0xA1 | 0x21 if idx == ((CLOCK_ID as u16) << 8) | 1 => {
                self.clock_request((bm, req), val, data)
            }
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// Standard device-to-host device requests: GET_STATUS, GET_DESCRIPTOR, GET_CONFIGURATION.
    fn device_in(&mut self, req: u8, val: u16) -> Option<Vec<u8>> {
        match req {
            0 => Some(vec![
                0x01 | if self.remote_wakeup_enabled { 2 } else { 0 },
                0,
            ]),
            6 => self.descriptor((val >> 8) as u8, val as u8),
            8 => Some(vec![self.config]),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// The descriptor of type `t`, index `i` (USB 2.0 §9.4.3).
    fn descriptor(&self, t: u8, i: u8) -> Option<Vec<u8>> {
        match t {
            1 => Some(self.device_desc()),
            2 if i == 0 => Some(descriptors(self.hs())),
            3 => string_descriptor(i),
            6 => Some(qualifier_descriptor()),
            7 if i == 0 => {
                let mut d = descriptors(!self.hs());
                d[1] = 7;
                Some(d)
            }
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// Standard host-to-device device requests: CLEAR/SET_FEATURE (remote wakeup),
    /// SET_ADDRESS (taking effect after the status stage), SET_CONFIGURATION.
    fn device_out(&mut self, req: u8, val: u16) -> Option<Vec<u8>> {
        match req {
            1 | 3 if val == 1 => self.remote_wakeup_enabled = req == 3,
            5 => self.pending_addr = Some((val & 0x7F) as u8),
            9 if val <= 1 => {
                self.config = val as u8;
                self.alt = [0; 4];
                self.in_toggle = [DataPid::Data0; 16];
                self.out_toggle = [DataPid::Data0; 16];
                self.halted = [false; 32];
            }
            _ => return None,
        }
        Some(vec![])
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// Interface requests: GET_STATUS, GET_INTERFACE and SET_INTERFACE (alt 0 anywhere, alt 1
    /// on the streaming interface 2, which resets its data toggle).
    fn interface_request(
        &mut self,
        (bm, req): (u8, u8),
        (val, idx): (u16, u16),
    ) -> Option<Vec<u8>> {
        let configured = self.config == 1 && idx < 4;
        match (bm, req) {
            (0x81, 0) => Some(vec![0, 0]),
            (0x81, 10) if configured => Some(vec![self.alt[idx as usize]]),
            (0x01, 11) if configured => {
                if !matches!((idx, val), (_, 0) | (2, 1)) {
                    return None;
                }
                self.alt[idx as usize] = val as u8;
                if idx == 2 {
                    self.out_toggle[2] = DataPid::Data0;
                }
                Some(vec![])
            }
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// Endpoint requests: GET_STATUS, CLEAR_FEATURE and SET_FEATURE (ENDPOINT_HALT); clearing a
    /// halt resets the endpoint's data toggle (USB 2.0 §9.4.5).
    fn endpoint_request(&mut self, (bm, req): (u8, u8), (val, idx): (u16, u16)) -> Option<Vec<u8>> {
        let ep = idx as u8;
        match (bm, req) {
            (0x82, 0) => return Some(vec![self.halted[ep_index(ep)] as u8, 0]),
            (0x02, 1) if val == 0 => {
                self.halted[ep_index(ep)] = false;
                let t = if ep & 0x80 != 0 {
                    &mut self.in_toggle
                } else {
                    &mut self.out_toggle
                };
                t[(ep & 0xF) as usize] = DataPid::Data0;
            }
            (0x02, 3) if val == 0 => self.halted[ep_index(ep)] = true,
            _ => return None,
        }
        Some(vec![])
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// UAC2 clock source requests: CUR and RANGE of the sample frequency, the validity control,
    /// and SET CUR of the frequency (44.1 or 48 kHz).
    fn clock_request(&mut self, (bm, r): (u8, u8), val: u16, data: &[u8]) -> Option<Vec<u8>> {
        let cs = (val >> 8) as u8;
        match (bm, r, cs) {
            (0xA1, 0x01, 0x01) => Some(self.sample_rate.to_le_bytes().to_vec()),
            (0xA1, 0x02, 0x01) => Some(clock_ranges()),
            (0xA1, 0x01, 0x02) => Some(vec![1]),
            (0x21, 0x01, 0x01) if data.len() == 4 => self.set_sample_rate(data),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// SET CUR of the sample frequency: 44.1 or 48 kHz accepted, anything else stalls.
    fn set_sample_rate(&mut self, data: &[u8]) -> Option<Vec<u8>> {
        let f = u32::from_le_bytes([data[0], data[1], data[2], data[3]]);
        if f == 44_100 || f == 48_000 {
            self.sample_rate = f;
            Some(vec![])
        } else {
            None
        }
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// Bus reset or power loss: the device returns to the Default state with every endpoint
    /// other than EP0 unconfigured and its buffered data gone (USB 2.0 §9.1.1.3, §9.1.1.4).
    fn reset_state(&mut self) {
        self.vendor_rx.clear();
        self.vendor_tx.clear();
        self.vendor_tx_off = 0;
        self.midi_tx.clear();
        self.out_buf.clear();
        self.addr = 0;
        self.pending_addr = None;
        self.config = 0;
        self.alt = [0; 4];
        self.ctl = Ctl::Idle;
        self.in_toggle = [DataPid::Data0; 16];
        self.out_toggle = [DataPid::Data0; 16];
        self.halted = [false; 32];
        self.suspended = false;
        self.remote_wakeup_enabled = false;
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn addressed(&self, addr: u8) -> bool {
        self.attached() && self.awake() && addr == self.addr
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// VBUS present and the pull-up on.
    fn attached(&self) -> bool {
        self.vbus && self.connected
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// Out of bus reset (a speed is set) and not suspended.
    fn awake(&self) -> bool {
        self.speed.is_some() && !self.suspended
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// Run the request of a control transfer without an IN data stage: the status stage
    /// follows, or EP0 stalls.
    fn no_data_stage(&mut self, s: [u8; 8], data: &[u8]) {
        match self.request(s, data) {
            Some(_) => self.ctl = Ctl::InStatus,
            None => self.stall_ep0(),
        }
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// Protocol stall of EP0: the control transfer ends, the next IN is stalled.
    fn stall_ep0(&mut self) {
        self.ctl = Ctl::Idle;
        self.halted[16] = true;
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// An OUT packet on EP0: the data stage (the request runs once wLength bytes or a short
    /// packet arrived) or the status stage of an IN transfer.
    fn out_ep0(&mut self, pid: DataPid, data: &[u8]) -> Handshake {
        match self.ctl {
            Ctl::OutData => {
                self.out_buf.extend_from_slice(data);
                self.out_toggle[0] = pid.toggled();
                let wlen = u16::from_le_bytes([self.setup[6], self.setup[7]]) as usize;
                if self.out_buf.len() >= wlen || data.len() < 64 {
                    let d = std::mem::take(&mut self.out_buf);
                    self.no_data_stage(self.setup, &d);
                }
                Handshake::Ack
            }
            Ctl::OutStatus | Ctl::InData => {
                self.ctl = Ctl::Idle;
                Handshake::Ack
            }
            _ => Handshake::Stall,
        }
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// A packet on the vendor bulk OUT endpoint: a short packet ends the message, which goes
    /// to the vendor handler (or is echoed).
    fn out_vendor(&mut self, data: &[u8]) {
        self.vendor_rx.extend_from_slice(data);
        if data.len() < self.bulk_maxp() {
            let msg = std::mem::take(&mut self.vendor_rx);
            self.vendor_message(msg);
        }
        self.count_ep1_packet();
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// A complete vendor message: the handler's reply transfers are queued (and it may unplug
    /// the device); without a handler the message is echoed.
    fn vendor_message(&mut self, msg: Vec<u8>) {
        let Some(h) = self.vendor.as_mut() else {
            self.vendor_tx.push_back(msg);
            return;
        };
        let r = h(&msg);
        self.vendor_tx.extend(r.transfers);
        if r.disconnect {
            self.connected = false;
            self.reset_state();
        }
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// An iso OUT packet: counted while the streaming interface is in alt 1.
    fn out_iso(&mut self, data: &[u8]) {
        if self.alt[2] == 1 {
            self.iso_bytes += data.len();
            self.iso_packets += 1;
        }
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// A new (not duplicate) packet on bulk OUT endpoint `ep`: vendor or MIDI.
    fn out_bulk(&mut self, ep: u8, pid: DataPid, data: &[u8]) {
        self.out_toggle[ep as usize] = pid.toggled();
        match ep {
            1 => self.out_vendor(data),
            3 => self.midi_tx.extend(data.iter().copied()),
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// The next IN packet of endpoint `ep` of at most `maxp` bytes.
    fn in_packet(&mut self, ep: u8, maxp: usize) -> InPacket {
        match ep {
            0 => self.in_ep0(maxp),
            1 => self.in_vendor(maxp),
            3 => self.in_midi(maxp),
            _ => Err(None),
        }
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// The next EP0 IN packet: data stage or status stage (where a new address takes effect).
    fn in_ep0(&mut self, maxp: usize) -> InPacket {
        match self.ctl {
            Ctl::InData => Ok(self.in_data_packet(maxp)),
            Ctl::InStatus => {
                self.ctl = Ctl::Idle;
                if let Some(a) = self.pending_addr.take() {
                    self.addr = a;
                }
                Ok(Vec::new())
            }
            _ => Err(Some(InResponse::Nak)),
        }
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// The next packet of the IN data stage; a short packet or wLength reached ends it.
    fn in_data_packet(&mut self, maxp: usize) -> Vec<u8> {
        let end = (self.sent + maxp).min(self.reply.len());
        let p = self.reply[self.sent..end].to_vec();
        self.sent = end;
        let wlen = u16::from_le_bytes([self.setup[6], self.setup[7]]) as usize;
        if p.len() < maxp || self.sent >= wlen {
            self.ctl = Ctl::OutStatus;
        }
        p
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// The next packet of the vendor bulk IN endpoint (a message ends with a short packet);
    /// counts towards a scripted disconnect.
    fn in_vendor(&mut self, maxp: usize) -> InPacket {
        if self.vendor_tx.is_empty() {
            return Err(Some(InResponse::Nak));
        }
        if self.disconnect_after_packets.is_some() {
            self.count_ep1_packet();
            if !self.connected {
                return Err(None);
            }
        }
        let Some(msg) = self.vendor_tx.front() else {
            return Err(Some(InResponse::Nak));
        };
        let end = (self.vendor_tx_off + maxp).min(msg.len());
        let p = msg[self.vendor_tx_off..end].to_vec();
        self.vendor_tx_off = end;
        if p.len() < maxp {
            self.vendor_tx.pop_front();
            self.vendor_tx_off = 0;
        }
        Ok(p)
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// The next MIDI IN packet: whole 4-byte events up to `maxp`.
    fn in_midi(&mut self, maxp: usize) -> InPacket {
        if self.midi_tx.is_empty() {
            return Err(Some(InResponse::Nak));
        }
        let n = (self.midi_tx.len() / 4 * 4).min(maxp / 4 * 4);
        Ok(self.midi_tx.drain(..n).collect())
    }
}

/// An IN packet, or what to answer instead (None: no answer).
type InPacket = Result<Vec<u8>, Option<InResponse>>;

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// RANGE of the sample frequency: wNumSubRanges then (dMIN, dMAX, dRES) per subrange (UAC2
/// Table 5-7), one subrange per supported rate.
fn clock_ranges() -> Vec<u8> {
    let mut v = 2u16.to_le_bytes().to_vec();
    for f in [44_100u32, 48_000] {
        v.extend(f.to_le_bytes());
        v.extend(f.to_le_bytes());
        v.extend(0u32.to_le_bytes());
    }
    v
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
fn ep_index(ep: u8) -> usize {
    (ep & 0xF) as usize + if ep & 0x80 != 0 { 16 } else { 0 }
}

impl UsbDevicePort for ModelDevice {
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn set_vbus(&mut self, _at: Ps, on: bool) {
        self.vbus = on;
        if !on {
            self.speed = None;
            self.reset_state();
        }
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn pullup(&mut self, _at: Ps) -> Option<UsbSpeed> {
        (self.vbus && self.connected).then_some(UsbSpeed::Full)
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn bus_reset_start(&mut self, _at: Ps, host_hs: bool) {
        self.host_hs = host_hs;
        self.speed = None;
        self.reset_state();
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn bus_reset_end(&mut self, _at: Ps) -> Option<UsbSpeed> {
        if !(self.vbus && self.connected) {
            return None;
        }
        let s = if self.host_hs {
            UsbSpeed::High
        } else {
            UsbSpeed::Full
        };
        self.speed = Some(s);
        Some(s)
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn sof(&mut self, _at: Ps, frame: u16) {
        self.frame = frame;
        self.sofs += 1;
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn suspend(&mut self, _at: Ps) {
        self.suspended = true;
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn resume(&mut self, _at: Ps, end: bool) {
        if end {
            self.suspended = false;
            self.wake_request = false;
        }
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn remote_wakeup(&mut self, _at: Ps) -> bool {
        self.suspended && self.remote_wakeup_enabled && self.wake_request
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn setup(&mut self, UsbToken { addr, ep, .. }: UsbToken, pkt: [u8; 8]) -> Option<Handshake> {
        if !self.addressed(addr) || ep != 0 {
            return None;
        }
        self.setup = pkt;
        self.sent = 0;
        self.out_buf.clear();
        self.halted[0] = false;
        self.halted[16] = false;
        self.in_toggle[0] = DataPid::Data1;
        self.out_toggle[0] = DataPid::Data1;
        let wlen = u16::from_le_bytes([pkt[6], pkt[7]]) as usize;
        if pkt[0] & 0x80 != 0 {
            match self.request(pkt, &[]) {
                Some(mut r) => {
                    r.truncate(wlen);
                    self.reply = r;
                    self.ctl = Ctl::InData;
                }
                None => self.stall_ep0(),
            }
        } else if wlen > 0 {
            self.ctl = Ctl::OutData;
        } else {
            self.no_data_stage(pkt, &[]);
        }
        Some(Handshake::Ack)
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn out(
        &mut self,
        UsbToken { addr, ep, .. }: UsbToken,
        pid: DataPid,
        data: &[u8],
    ) -> Option<Handshake> {
        if !self.addressed(addr) || !self.ep_ok(ep) {
            return None;
        }
        if ep == 2 {
            self.out_iso(data);
            return None; // iso: no handshake
        }
        if self.halted[ep as usize] {
            return Some(Handshake::Stall);
        }
        if pid != self.out_toggle[ep as usize] {
            return Some(Handshake::Ack); // duplicate
        }
        if ep == 0 {
            return Some(self.out_ep0(pid, data));
        }
        self.out_bulk(ep, pid, data);
        Some(Handshake::Ack)
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn ping(&mut self, UsbToken { addr, ep, .. }: UsbToken) -> Option<Handshake> {
        if !self.addressed(addr) || !self.ep_ok(ep) {
            return None;
        }
        if self.halted[ep as usize] {
            return Some(Handshake::Stall);
        }
        Some(Handshake::Ack)
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn input(&mut self, UsbToken { addr, ep, .. }: UsbToken, max: usize) -> Option<InResponse> {
        if !self.addressed(addr) || !self.ep_ok(ep) {
            return None;
        }
        let i = ep as usize;
        if self.halted[16 + i] {
            return Some(InResponse::Stall);
        }
        let maxp = if ep == 0 { 64 } else { self.bulk_maxp() }.min(max);
        let pkt = match self.in_packet(ep, maxp) {
            Ok(p) => p,
            Err(r) => return r,
        };
        let pid = self.in_toggle[i];
        self.in_toggle[i] = pid.toggled();
        Some(InResponse::Data(pid, pkt))
    }
}
