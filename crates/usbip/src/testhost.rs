// ENGMODEL-OWNER-UNIT: FU-USBIP
//! Blocking test host: runs the simulation until each transfer completes, so tests and checks
//! read like a host driver ("get the device descriptor", "set 48 kHz").
//!
//! The simulation is reached through [`SimTarget`]: `run_to` advances everything except the
//! host (CPU cores, peripherals, the device controller), `with_port` lends the device end of
//! the cable. The loop alternates the two at the host's slot times, so the device side never
//! runs ahead of the bus.

use crate::desc;
use crate::host::{Completion, HostConfig, Urb, UrbKind, UrbStatus, UsbHost};
use sim_core::usb::{UsbDevicePort, UsbSpeed};
use sim_core::{Ps, PS_PER_MS};

/// The simulated world as the test host needs it.
pub trait SimTarget {
    /// Advance everything except the host to time `t`.
    fn run_to(&mut self, t: Ps);
    /// Lend the device end of the cable.
    fn with_port(&mut self, f: &mut dyn FnMut(&mut dyn UsbDevicePort));
}

/// A plain device model as its own world (no time-dependent behaviour besides the bus).
pub struct DeviceOnly<D: UsbDevicePort>(pub D);

impl<D: UsbDevicePort> SimTarget for DeviceOnly<D> {
    // TRLC-LINKS: REQ-SIM-062
    fn run_to(&mut self, _t: Ps) {}
    // TRLC-LINKS: REQ-SIM-062
    fn with_port(&mut self, f: &mut dyn FnMut(&mut dyn UsbDevicePort)) {
        f(&mut self.0)
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum HostError {
    /// The transfer ended with this status.
    Status(UrbStatus),
    /// Not done within the simulated-time limit.
    Timeout { what: String, at: Ps },
}

impl std::fmt::Display for HostError {
    // TRLC-LINKS: REQ-SIM-062
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            HostError::Status(s) => write!(f, "transfer failed: {s:?}"),
            HostError::Timeout { what, at } => write!(f, "timeout ({what}) at {at} ps"),
        }
    }
}

impl std::error::Error for HostError {}

pub type Result<T> = std::result::Result<T, HostError>;

/// What enumeration found.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct DeviceInfo {
    pub speed: Option<UsbSpeed>,
    pub address: u8,
    pub device: Vec<u8>,
    pub config: Vec<u8>,
    /// Device qualifier, or `None` if the device stalled the request.
    pub qualifier: Option<Vec<u8>>,
    /// Other-speed configuration, or `None` if stalled.
    pub other_speed: Option<Vec<u8>>,
    /// (index, descriptor) for every string index the descriptors reference, plus 0.
    pub strings: Vec<(u8, Option<Vec<u8>>)>,
}

impl DeviceInfo {
    // TRLC-LINKS: REQ-SIM-062
    pub fn vid_pid(&self) -> (u16, u16) {
        (
            u16::from_le_bytes([self.device[8], self.device[9]]),
            u16::from_le_bytes([self.device[10], self.device[11]]),
        )
    }
    // TRLC-LINKS: REQ-SIM-062
    pub fn string(&self, i: u8) -> Option<String> {
        self.strings
            .iter()
            .find(|(k, _)| *k == i)
            .and_then(|(_, d)| d.as_ref())
            .and_then(|d| desc::string_text(d))
    }
}

pub struct TestHost<S: SimTarget> {
    pub sim: S,
    pub host: UsbHost,
    pub now: Ps,
    /// Per-transfer limit in simulated time (default 1 s, as Linux's USB_CTRL_GET_TIMEOUT is 5 s
    /// of wall time).
    pub timeout: Ps,
    completions: Vec<Completion>,
}

/// The fields of a SETUP packet besides wLength (USB 2.0 §9.3).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Setup {
    /// bmRequestType.
    pub request_type: u8,
    /// bRequest.
    pub request: u8,
    /// wValue.
    pub value: u16,
    /// wIndex.
    pub index: u16,
}

impl From<(u8, u8, u16, u16)> for Setup {
    // TRLC-LINKS: REQ-SIM-062
    /// (bmRequestType, bRequest, wValue, wIndex).
    fn from((request_type, request, value, index): (u8, u8, u16, u16)) -> Self {
        Setup {
            request_type,
            request,
            value,
            index,
        }
    }
}

impl Setup {
    // TRLC-LINKS: REQ-SIM-062
    /// The 8-byte SETUP packet with wLength `len` (little-endian fields).
    pub fn packet(self, len: u16) -> [u8; 8] {
        let mut s = [0u8; 8];
        s[0] = self.request_type;
        s[1] = self.request;
        s[2..4].copy_from_slice(&self.value.to_le_bytes());
        s[4..6].copy_from_slice(&self.index.to_le_bytes());
        s[6..8].copy_from_slice(&len.to_le_bytes());
        s
    }

    // TRLC-LINKS: REQ-SIM-062
    /// The same request with bit 7 of bmRequestType set (device-to-host).
    pub fn device_to_host(self) -> Self {
        Setup {
            request_type: self.request_type | 0x80,
            ..self
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// The same request with bit 7 of bmRequestType clear (host-to-device).
    pub fn host_to_device(self) -> Self {
        Setup {
            request_type: self.request_type & 0x7F,
            ..self
        }
    }
}

impl<S: SimTarget> TestHost<S> {
    // TRLC-LINKS: REQ-SIM-062
    pub fn new(sim: S, cfg: HostConfig) -> Self {
        TestHost {
            sim,
            host: UsbHost::new(cfg),
            now: 0,
            timeout: 1000 * PS_PER_MS,
            completions: Vec::new(),
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Advance to `t`: the world first, then the host's slots up to `t`.
    pub fn step_to(&mut self, t: Ps) {
        while self.now < t {
            let next = self.host.next_event().unwrap_or(t).clamp(self.now, t);
            self.sim.run_to(next);
            let h = &mut self.host;
            self.sim.with_port(&mut |p| h.advance(next, p));
            self.completions.extend(self.host.take_completions());
            if next == self.now && self.host.next_event() == Some(next) {
                // Defensive: the host must make progress at each step.
                break;
            }
            self.now = next;
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Run until `cond` or until `limit` of simulated time passes.
    pub fn run_until(&mut self, limit: Ps, mut cond: impl FnMut(&Self) -> bool) -> bool {
        let end = self.now + limit;
        while self.now < end {
            if cond(self) {
                return true;
            }
            let next = self
                .host
                .next_event()
                .map_or(end, |t| t.max(self.now + 1))
                .min(end);
            self.step_to(next);
        }
        cond(self)
    }

    // TRLC-LINKS: REQ-SIM-062
    pub fn plug(&mut self) {
        let (h, t) = (&mut self.host, self.now);
        self.sim.with_port(&mut |p| h.plug(t, p));
    }

    // TRLC-LINKS: REQ-SIM-062
    pub fn unplug(&mut self) {
        let (h, t) = (&mut self.host, self.now);
        self.sim.with_port(&mut |p| h.unplug(t, p));
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Plug in and wait until the port is enabled (connect, debounce, reset, recovery).
    pub fn wait_enabled(&mut self, limit: Ps) -> Result<UsbSpeed> {
        if self.host.next_event().is_none() {
            self.plug();
        }
        if !self.run_until(limit, |s| s.host.enabled()) {
            return Err(HostError::Timeout {
                what: format!("port enable ({:?})", self.host.port_state()),
                at: self.now,
            });
        }
        Ok(self.host.speed().unwrap())
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Submit and wait for completion.
    pub fn transfer(&mut self, urb: Urb) -> Result<Completion> {
        let what = format!("ep {:02x} {:?}", urb.ep, urb.kind);
        let id = self.host.submit(urb);
        self.completions.extend(self.host.take_completions());
        let limit = self.timeout;
        let ok = self.run_until(limit, |s| s.completions.iter().any(|c| c.id == id));
        if !ok {
            self.host.cancel(id);
            self.completions.extend(self.host.take_completions());
            self.completions.retain(|c| c.id != id);
            return Err(HostError::Timeout { what, at: self.now });
        }
        let i = self.completions.iter().position(|c| c.id == id).unwrap();
        Ok(self.completions.remove(i))
    }

    // TRLC-LINKS: REQ-SIM-062
    fn ok(c: Completion) -> Result<Completion> {
        if c.status == UrbStatus::Ok {
            Ok(c)
        } else {
            Err(HostError::Status(c.status))
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Control transfer with an IN data stage of up to `len` bytes (bmRequestType bit 7 set).
    pub fn control_in(&mut self, s: Setup, len: u16) -> Result<Vec<u8>> {
        let pkt = s.device_to_host().packet(len);
        let c = self.transfer(Urb::control(pkt, Vec::new()))?;
        Ok(Self::ok(c)?.data)
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Control transfer with `data` as OUT data stage (bmRequestType bit 7 clear).
    pub fn control_out(&mut self, s: Setup, data: &[u8]) -> Result<()> {
        let pkt = s.host_to_device().packet(data.len() as u16);
        Self::ok(self.transfer(Urb::control(pkt, data.to_vec()))?).map(|_| ())
    }

    // TRLC-LINKS: REQ-SIM-062
    /// GET_DESCRIPTOR of (type, index) with language id `lang`, `len` bytes.
    pub fn get_descriptor(
        &mut self,
        (typ, index): (u8, u8),
        lang: u16,
        len: u16,
    ) -> Result<Vec<u8>> {
        self.control_in(
            (0x80, 6, (typ as u16) << 8 | index as u16, lang).into(),
            len,
        )
    }

    // TRLC-LINKS: REQ-SIM-062
    pub fn set_configuration(&mut self, v: u8) -> Result<()> {
        self.control_out((0x00, 9, v as u16, 0).into(), &[])
    }

    // TRLC-LINKS: REQ-SIM-062
    pub fn set_interface(&mut self, iface: u8, alt: u8) -> Result<()> {
        self.control_out((0x01, 11, alt as u16, iface as u16).into(), &[])
    }

    // TRLC-LINKS: REQ-SIM-062
    pub fn clear_halt(&mut self, ep: u8) -> Result<()> {
        self.control_out((0x02, 1, 0, ep as u16).into(), &[])
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Enumerate like a USB 2.0 host (§9.1.2): 64-byte device descriptor read at address 0, a
    /// port reset is not repeated, SET_ADDRESS, 2 ms recovery (§9.2.6.3), full device
    /// descriptor, configuration header then all of it, qualifier and other-speed (may stall),
    /// language IDs and every referenced string. Does not set a configuration.
    pub fn enumerate(&mut self, address: u8, limit: Ps) -> Result<DeviceInfo> {
        let speed = self.wait_enabled(limit)?;
        self.get_descriptor((1, 0), 0, 64)?;
        self.control_out((0x00, 5, address as u16, 0).into(), &[])?;
        let t = self.now + 2 * PS_PER_MS;
        self.step_to(t);
        let device = self.get_descriptor((1, 0), 0, 18)?;
        let head = self.get_descriptor((2, 0), 0, 9)?;
        let total = u16::from_le_bytes([head[2], head[3]]);
        let config = self.get_descriptor((2, 0), 0, total)?;
        let qualifier = self.get_descriptor((6, 0), 0, 10).ok();
        let other_speed = self.get_descriptor((7, 0), 0, total).ok();
        let mut info = DeviceInfo {
            speed: Some(speed),
            address,
            device: device.clone(),
            config: config.clone(),
            qualifier,
            other_speed,
            strings: Vec::new(),
        };
        let s0 = self.get_descriptor((3, 0), 0, 255).ok();
        let lang = s0
            .as_ref()
            .filter(|d| d.len() >= 4)
            .map_or(0x0409, |d| u16::from_le_bytes([d[2], d[3]]));
        info.strings.push((0, s0));
        let mut idx: Vec<u8> = vec![device[14], device[15], device[16], config[6]];
        for d in desc::walk(&config) {
            match d[1] {
                4 if d.len() >= 9 => idx.push(d[8]),
                0x0B if d.len() >= 8 => idx.push(d[7]),
                _ => {}
            }
        }
        idx.sort_unstable();
        idx.dedup();
        for i in idx.into_iter().filter(|&i| i != 0) {
            let s = self.get_descriptor((3, i), lang, 255).ok();
            info.strings.push((i, s));
        }
        Ok(info)
    }

    // TRLC-LINKS: REQ-SIM-062
    pub fn bulk_out(&mut self, ep: u8, data: &[u8]) -> Result<usize> {
        Ok(Self::ok(self.transfer(Urb::bulk_out(ep, data.to_vec()))?)?.actual)
    }

    // TRLC-LINKS: REQ-SIM-062
    pub fn bulk_in(&mut self, ep: u8, len: usize) -> Result<Vec<u8>> {
        Ok(Self::ok(self.transfer(Urb::bulk_in(ep, len))?)?.data)
    }

    // TRLC-LINKS: REQ-SIM-062
    pub fn interrupt_in(&mut self, ep: u8, len: usize) -> Result<Vec<u8>> {
        Ok(Self::ok(self.transfer(Urb::interrupt_in(ep, len))?)?.data)
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Iso IN: one packet per service interval; returns the completion with per-packet results.
    pub fn iso_in(&mut self, ep: u8, packets: Vec<usize>) -> Result<Completion> {
        Self::ok(self.transfer(Urb::iso_in(ep, packets))?)
    }

    // TRLC-LINKS: REQ-SIM-062
    pub fn iso_out(&mut self, ep: u8, packets: Vec<Vec<u8>>) -> Result<Completion> {
        Self::ok(self.transfer(Urb {
            kind: UrbKind::Iso {
                packets: packets.iter().map(|p| p.len()).collect(),
            },
            ..Urb::iso_out(ep, packets)
        })?)
    }

    // ------------------------------------------------------------ class requests

    // TRLC-LINKS: REQ-SIM-062
    /// UAC2 GET CUR of SAM_FREQ_CONTROL on a clock source (UAC2 §5.2.5.1.1): Hz.
    pub fn uac2_get_sample_rate(&mut self, iface: u8, clock: u8) -> Result<u32> {
        let d = self.control_in(
            (0xA1, 0x01, 0x0100, (clock as u16) << 8 | iface as u16).into(),
            4,
        )?;
        if d.len() < 4 {
            return Err(HostError::Status(UrbStatus::Babble));
        }
        Ok(u32::from_le_bytes([d[0], d[1], d[2], d[3]]))
    }

    // TRLC-LINKS: REQ-SIM-062
    /// UAC2 GET RANGE of SAM_FREQ_CONTROL: (min, max, res) subranges (UAC2 Table 5-7). Reads the
    /// count first, as Linux does, then the whole block.
    pub fn uac2_get_sample_rate_range(
        &mut self,
        iface: u8,
        clock: u8,
    ) -> Result<Vec<(u32, u32, u32)>> {
        let w = (clock as u16) << 8 | iface as u16;
        let n = self.control_in((0xA1, 0x02, 0x0100, w).into(), 2)?;
        if n.len() < 2 {
            return Err(HostError::Status(UrbStatus::Babble));
        }
        let count = u16::from_le_bytes([n[0], n[1]]) as usize;
        let d = self.control_in((0xA1, 0x02, 0x0100, w).into(), (2 + 12 * count) as u16)?;
        Ok(d[2..]
            .chunks_exact(12)
            .map(|c| {
                let g = |o: usize| u32::from_le_bytes([c[o], c[o + 1], c[o + 2], c[o + 3]]);
                (g(0), g(4), g(8))
            })
            .collect())
    }

    // TRLC-LINKS: REQ-SIM-062
    pub fn uac2_set_sample_rate(&mut self, iface: u8, clock: u8, hz: u32) -> Result<()> {
        let s = (0x21, 0x01, 0x0100, (clock as u16) << 8 | iface as u16).into();
        self.control_out(s, &hz.to_le_bytes())
    }

    // TRLC-LINKS: REQ-SIM-062
    /// UAC2 GET CUR of CLOCK_VALID_CONTROL (UAC2 §5.2.5.1.2).
    pub fn uac2_clock_valid(&mut self, iface: u8, clock: u8) -> Result<bool> {
        let d = self.control_in(
            (0xA1, 0x01, 0x0200, (clock as u16) << 8 | iface as u16).into(),
            1,
        )?;
        Ok(d.first() == Some(&1))
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Send USB MIDI 1.0 event packets (4 bytes each, §4) on a bulk OUT endpoint.
    pub fn midi_send(&mut self, ep: u8, events: &[[u8; 4]]) -> Result<()> {
        let d: Vec<u8> = events.iter().flatten().copied().collect();
        self.bulk_out(ep, &d).map(|_| ())
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Receive MIDI event packets from a bulk IN endpoint (one transfer).
    pub fn midi_recv(&mut self, ep: u8, max_events: usize) -> Result<Vec<[u8; 4]>> {
        let d = self.bulk_in(ep, 4 * max_events)?;
        Ok(d.chunks_exact(4)
            .map(|c| [c[0], c[1], c[2], c[3]])
            .collect())
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Vendor bulk round trip: write a message, read the reply.
    pub fn vendor_exchange(
        &mut self,
        (out_ep, in_ep): (u8, u8),
        msg: &[u8],
        reply_max: usize,
    ) -> Result<Vec<u8>> {
        self.bulk_out(out_ep, msg)?;
        self.bulk_in(in_ep, reply_max)
    }
}
