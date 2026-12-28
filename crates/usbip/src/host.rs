// ENGMODEL-OWNER-UNIT: FU-USBIP
//! A USB host port and transfer scheduler in simulated time.
//!
//! [`UsbHost`] drives one [`UsbDevicePort`] the way a root port of an EHCI-class host does:
//! VBUS, connect debounce, port reset with the high-speed chirp, SOF every (micro)frame, and
//! transfers ([`Urb`]) split into transactions per USB 2.0 ch. 8: control (SETUP, data, status
//! stages), bulk (with PING after NYET/NAK at high speed), interrupt (one transaction per service
//! interval), isochronous (high-bandwidth MULT transactions, MDATA/DATAx PIDs). It keeps the
//! data toggles and learns the endpoints by snooping GET_DESCRIPTOR(configuration),
//! SET_CONFIGURATION, SET_INTERFACE and CLEAR_FEATURE(ENDPOINT_HALT).
//!
//! Time: the host works in 125 µs slots. Each slot starts with SOF (every slot at high speed,
//! every 8th at full speed), then the periodic transactions due in this (micro)frame, then
//! control/bulk transactions within a byte budget (USB 2.0 §5.11.1: 90/80 % periodic; here a
//! simple per-slot budget). Transactions inside a slot get increasing timestamps at the bus bit
//! rate. A NAKed transfer is retried in the next slot, which bounds the reaction latency to
//! device software at 125 µs. Everything is deterministic: ordered maps, no wall clock.

use crate::desc::{self, EpInfo, EpType};
use crate::trace::{BusEvent, TokenPid, TraceEvent, TraceSink};
use sim_core::usb::{DataPid, Handshake, InResponse, UsbDevicePort, UsbSpeed, UsbToken};
use sim_core::{Ps, PS_PER_MS, PS_PER_US};
use std::collections::{BTreeMap, BTreeSet};

pub const SLOT_PS: Ps = 125 * PS_PER_US;

pub type UrbId = u64;

#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum UrbKind {
    Control {
        setup: [u8; 8],
    },
    Bulk,
    Interrupt,
    /// `packets`: per-packet lengths (IN: buffer space; OUT: bytes of `data` per packet).
    Iso {
        packets: Vec<usize>,
    },
}

/// One transfer request. `ep` carries the direction bit (0x80 = IN); for control the
/// direction comes from bmRequestType.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Urb {
    /// Device address; `None` = the address the host assigned last.
    pub addr: Option<u8>,
    pub ep: u8,
    pub kind: UrbKind,
    /// OUT data.
    pub data: Vec<u8>,
    /// IN buffer length.
    pub length: usize,
    /// Bulk/interrupt OUT: end with a zero-length packet if the data is a multiple of maxp
    /// (Linux URB_ZERO_PACKET).
    pub zero_packet: bool,
}

impl Urb {
    // TRLC-LINKS: REQ-SIM-062
    pub fn control(setup: [u8; 8], data: Vec<u8>) -> Self {
        let length = u16::from_le_bytes([setup[6], setup[7]]) as usize;
        Urb {
            addr: None,
            ep: 0,
            kind: UrbKind::Control { setup },
            data,
            length,
            zero_packet: false,
        }
    }
    // TRLC-LINKS: REQ-SIM-062
    pub fn bulk_in(ep: u8, length: usize) -> Self {
        Urb {
            addr: None,
            ep: ep | 0x80,
            kind: UrbKind::Bulk,
            data: Vec::new(),
            length,
            zero_packet: false,
        }
    }
    // TRLC-LINKS: REQ-SIM-062
    pub fn bulk_out(ep: u8, data: Vec<u8>) -> Self {
        Urb {
            addr: None,
            ep: ep & 0x7F,
            kind: UrbKind::Bulk,
            data,
            length: 0,
            zero_packet: false,
        }
    }
    // TRLC-LINKS: REQ-SIM-062
    pub fn interrupt_in(ep: u8, length: usize) -> Self {
        Urb {
            addr: None,
            ep: ep | 0x80,
            kind: UrbKind::Interrupt,
            data: Vec::new(),
            length,
            zero_packet: false,
        }
    }
    // TRLC-LINKS: REQ-SIM-062
    pub fn iso_in(ep: u8, packets: Vec<usize>) -> Self {
        let length = packets.iter().sum();
        Urb {
            addr: None,
            ep: ep | 0x80,
            kind: UrbKind::Iso { packets },
            data: Vec::new(),
            length,
            zero_packet: false,
        }
    }
    // TRLC-LINKS: REQ-SIM-062
    pub fn iso_out(ep: u8, packets: Vec<Vec<u8>>) -> Self {
        let lens = packets.iter().map(|p| p.len()).collect();
        Urb {
            addr: None,
            ep: ep & 0x7F,
            kind: UrbKind::Iso { packets: lens },
            data: packets.concat(),
            length: 0,
            zero_packet: false,
        }
    }
    // TRLC-LINKS: REQ-SIM-062
    fn is_in(&self) -> bool {
        match &self.kind {
            UrbKind::Control { setup } => setup[0] & 0x80 != 0,
            _ => self.ep & 0x80 != 0,
        }
    }
}

/// Outcome of a transfer (mapped to Linux errno by the USB/IP server).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum UrbStatus {
    Ok,
    /// STALL handshake (-EPIPE).
    Stall,
    /// Three consecutive transactions without response (-EPROTO).
    NoResponse,
    /// The device sent more than the buffer holds (-EOVERFLOW).
    Babble,
    /// Cancelled by [`UsbHost::cancel`] (-ECONNRESET).
    Cancelled,
    /// Device disconnected or port not enabled (-ESHUTDOWN / -ENODEV).
    Disconnected,
}

#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct IsoResult {
    pub actual: usize,
    pub status: UrbStatus,
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Completion {
    pub id: UrbId,
    pub status: UrbStatus,
    /// IN data (iso: the packets' data packed back to back).
    pub data: Vec<u8>,
    /// Bytes moved (IN: `data.len()`; OUT: bytes the device accepted).
    pub actual: usize,
    pub iso: Vec<IsoResult>,
    /// Iso: (micro)frame of the first packet (microframes at high speed, frames at full speed).
    pub start_frame: u32,
    pub at: Ps,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum PortState {
    /// No VBUS.
    Off,
    /// VBUS on, no device pull-up.
    Powered,
    Debounce {
        until: Ps,
    },
    Resetting {
        until: Ps,
    },
    /// Reset done; SOFs run but no transfers until `until` (TRSTRCY, USB 2.0 §7.1.7.5).
    Recovery {
        until: Ps,
    },
    Enabled,
    /// Bus idle; the device is told after 3 ms.
    Suspending {
        until: Ps,
    },
    Suspended,
    Resuming {
        until: Ps,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct HostConfig {
    /// The port answers the device chirp (high speed possible).
    pub high_speed: bool,
    /// Attach debounce (TATTDB = 100 ms, USB 2.0 Table 7-14).
    pub debounce_ps: Ps,
    /// Reset length (TDRST, 10 ms minimum for a downstream port).
    pub reset_ps: Ps,
    /// Reset recovery (TRSTRCY = 10 ms) and resume recovery (TRSMRCY = 10 ms).
    pub recovery_ps: Ps,
    /// Host resume signalling (TDRSMDN = 20 ms).
    pub resume_ps: Ps,
}

impl Default for HostConfig {
    // TRLC-LINKS: REQ-SIM-062
    fn default() -> Self {
        HostConfig {
            high_speed: true,
            debounce_ps: 100 * PS_PER_MS,
            reset_ps: 10 * PS_PER_MS,
            recovery_ps: 10 * PS_PER_MS,
            resume_ps: 20 * PS_PER_MS,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Stage {
    Setup,
    Data,
    Status,
}

struct Active {
    urb: Urb,
    addr: u8,
    stage: Stage,
    /// Bytes moved so far (OUT sent / IN received).
    done: usize,
    data: Vec<u8>,
    errors: u32,
    zlp_sent: bool,
    /// Periodic: the next slot this endpoint may be serviced.
    next_slot: u64,
    iso: Vec<IsoResult>,
    start_frame: Option<u32>,
}

/// The host's state between transfers (for checkpoints): port, timing, the assigned address,
/// data toggles, PING state and the endpoints learnt from the descriptors. Only taken with no
/// transfer queued ([`UsbHost::state`]), so it holds no URB; the trace sink is not part of it.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct HostState {
    pub cfg: HostConfig,
    pub port: PortState,
    pub speed: Option<UsbSpeed>,
    pub next_slot_at: Ps,
    pub slots: u64,
    pub frame: u16,
    pub cursor: Ps,
    pub budget: i64,
    pub addr: u8,
    pub next_id: UrbId,
    pub toggles: BTreeMap<(u8, u8), DataPid>,
    pub ping: BTreeSet<(u8, u8)>,
    pub eps: BTreeMap<(u8, u8), EpInfo>,
    pub configs: BTreeMap<u8, Vec<u8>>,
    pub pending_suspend: bool,
    pub pending_resume: bool,
}

/// Something that happens to the port at a chosen time, also in the middle of a transfer
/// ([`UsbHost::arm`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum PortFault {
    /// VBUS off and the port disconnected.
    Unplug,
    Plug,
    /// The host resets the port ([`UsbHost::reset_port`]).
    BusReset,
    /// The host is a high-speed (true) or full-speed host from now on, and resets the port.
    HighSpeed(bool),
}

/// The host port and scheduler.
// ENGMODEL-LINKS: IF-USBIP
pub struct UsbHost {
    cfg: HostConfig,
    port: PortState,
    speed: Option<UsbSpeed>,
    next_slot_at: Ps,
    slots: u64,
    frame: u16,
    cursor: Ps,
    budget: i64,
    addr: u8,
    urbs: BTreeMap<UrbId, Active>,
    next_id: UrbId,
    done: Vec<Completion>,
    toggles: BTreeMap<(u8, u8), DataPid>,
    ping: BTreeSet<(u8, u8)>,
    /// Endpoint descriptors in effect per (address, endpoint address).
    eps: BTreeMap<(u8, u8), EpInfo>,
    configs: BTreeMap<u8, Vec<u8>>,
    pending_suspend: bool,
    pending_resume: bool,
    trace: Option<Box<dyn TraceSink + Send>>,
    /// Port faults still to come, by time.
    armed: Vec<(Ps, PortFault)>,
    /// Those that were due: time, fault, and whether there was a port to act on.
    fired: Vec<(Ps, PortFault, bool)>,
}

impl UsbHost {
    // TRLC-LINKS: REQ-SIM-062
    pub fn new(cfg: HostConfig) -> Self {
        UsbHost {
            cfg,
            port: PortState::Off,
            speed: None,
            next_slot_at: 0,
            slots: 0,
            frame: 0,
            cursor: 0,
            budget: 0,
            addr: 0,
            urbs: BTreeMap::new(),
            next_id: 1,
            done: Vec::new(),
            toggles: BTreeMap::new(),
            ping: BTreeSet::new(),
            eps: BTreeMap::new(),
            configs: BTreeMap::new(),
            pending_suspend: false,
            pending_resume: false,
            trace: None,
            armed: Vec::new(),
            fired: Vec::new(),
        }
    }

    // TRLC-LINKS: REQ-SIM-042
    pub fn set_trace(&mut self, t: Option<Box<dyn TraceSink + Send>>) {
        self.trace = t;
    }
    // TRLC-LINKS: REQ-SIM-042
    pub fn take_trace(&mut self) -> Option<Box<dyn TraceSink + Send>> {
        self.trace.take()
    }
    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-062
    pub fn port_state(&self) -> PortState {
        self.port
    }
    // TRLC-LINKS: REQ-SIM-062
    pub fn speed(&self) -> Option<UsbSpeed> {
        self.speed
    }
    // TRLC-LINKS: REQ-SIM-062
    pub fn enabled(&self) -> bool {
        self.port == PortState::Enabled
    }
    // TRLC-LINKS: REQ-SIM-062
    /// The address the host assigned with the last SET_ADDRESS (0 after reset).
    pub fn address(&self) -> u8 {
        self.addr
    }
    // TRLC-LINKS: REQ-SIM-062
    /// Current 11-bit frame number.
    pub fn frame(&self) -> u16 {
        self.frame
    }
    // TRLC-LINKS: REQ-SIM-062
    /// Endpoint information in effect (from the snooped descriptors).
    pub fn endpoint(&self, addr: u8, ep: u8) -> Option<EpInfo> {
        self.eps.get(&(addr, ep)).copied()
    }
    // TRLC-LINKS: REQ-SIM-062
    pub fn config_descriptor(&self, value: u8) -> Option<&[u8]> {
        self.configs.get(&value).map(|v| v.as_slice())
    }

    // TRLC-LINKS: REQ-SIM-062
    fn emit(&mut self, ev: TraceEvent) {
        if let Some(t) = self.trace.as_mut() {
            t.event(&ev);
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Apply VBUS (cable plugged in).
    pub fn plug(&mut self, at: Ps, dev: &mut dyn UsbDevicePort) {
        dev.set_vbus(at, true);
        self.emit(TraceEvent::Bus {
            at,
            ev: BusEvent::Vbus(true),
        });
        if self.port == PortState::Off {
            self.port = PortState::Powered;
            self.next_slot_at = at;
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Remove VBUS (cable pulled).
    pub fn unplug(&mut self, at: Ps, dev: &mut dyn UsbDevicePort) {
        dev.set_vbus(at, false);
        self.emit(TraceEvent::Bus {
            at,
            ev: BusEvent::Vbus(false),
        });
        self.disconnect(at);
        self.port = PortState::Off;
    }

    // TRLC-LINKS: REQ-SIM-062, REQ-SIM-066
    // ENGMODEL-LINKS: TR-USBIP-CLIENT-RESET, EVT-USBIP-PORT-RESET
    /// Reset the port again (as a hub port reset request would). The port is disabled while it
    /// resets (EHCI 1.0 §2.3.9) and the device returns to its Default state (USB 2.0
    /// §7.1.7.5): the queued transfers end as `Disconnected`, like a submit to a port that is
    /// not enabled.
    pub fn reset_port(&mut self, at: Ps, dev: &mut dyn UsbDevicePort) {
        if matches!(self.port, PortState::Off | PortState::Powered) {
            return;
        }
        self.end_queued(UrbStatus::Disconnected, at);
        self.start_reset(at, dev);
    }

    // TRLC-LINKS: REQ-SIM-062, REQ-SIM-066
    /// End every queued transfer with `status` at `at`.
    fn end_queued(&mut self, status: UrbStatus, at: Ps) {
        for (id, a) in std::mem::take(&mut self.urbs) {
            self.finish((id, a), status, at);
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Stop SOFs and traffic; the device suspends 3 ms later (USB 2.0 §7.1.7.6).
    pub fn suspend(&mut self) {
        self.pending_suspend = true;
    }
    // TRLC-LINKS: REQ-SIM-062
    /// Drive resume on a suspended port.
    pub fn resume(&mut self) {
        self.pending_resume = true;
    }

    // TRLC-LINKS: REQ-SIM-062
    pub fn submit(&mut self, urb: Urb) -> UrbId {
        let id = self.next_id;
        self.next_id += 1;
        let addr = urb.addr.unwrap_or(self.addr);
        let stage = if matches!(urb.kind, UrbKind::Control { .. }) {
            Stage::Setup
        } else {
            Stage::Data
        };
        let a = Active {
            urb,
            addr,
            stage,
            done: 0,
            data: Vec::new(),
            errors: 0,
            zlp_sent: false,
            next_slot: self.slots + 1,
            iso: Vec::new(),
            start_frame: None,
        };
        if !matches!(
            self.port,
            PortState::Enabled
                | PortState::Recovery { .. }
                | PortState::Suspended
                | PortState::Suspending { .. }
                | PortState::Resuming { .. }
        ) {
            self.done.push(Completion {
                id,
                status: UrbStatus::Disconnected,
                data: Vec::new(),
                actual: 0,
                iso: Vec::new(),
                start_frame: 0,
                at: self.next_slot_at,
            });
            return id;
        }
        self.urbs.insert(id, a);
        id
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Cancel a queued transfer. Returns false if it already completed.
    pub fn cancel(&mut self, id: UrbId) -> bool {
        match self.urbs.remove(&id) {
            Some(a) => {
                let at = self.next_slot_at;
                self.finish((id, a), UrbStatus::Cancelled, at);
                true
            }
            None => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-062
    /// The state for a checkpoint, or `None` while a transfer is queued, a completion has not
    /// been taken or a port fault is to come (a checkpoint holds no transfer in flight).
    pub fn state(&self) -> Option<HostState> {
        if !self.urbs.is_empty() || !self.done.is_empty() || !self.armed.is_empty() {
            return None;
        }
        Some(HostState {
            cfg: self.cfg,
            port: self.port,
            speed: self.speed,
            next_slot_at: self.next_slot_at,
            slots: self.slots,
            frame: self.frame,
            cursor: self.cursor,
            budget: self.budget,
            addr: self.addr,
            next_id: self.next_id,
            toggles: self.toggles.clone(),
            ping: self.ping.clone(),
            eps: self.eps.clone(),
            configs: self.configs.clone(),
            pending_suspend: self.pending_suspend,
            pending_resume: self.pending_resume,
        })
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-062
    /// Continue from a [`UsbHost::state`]: no VBUS change, reset or re-enumeration; queued
    /// transfers are dropped and the trace sink is kept.
    pub fn restore(&mut self, s: HostState) {
        self.cfg = s.cfg;
        self.port = s.port;
        self.speed = s.speed;
        self.next_slot_at = s.next_slot_at;
        self.slots = s.slots;
        self.frame = s.frame;
        self.cursor = s.cursor;
        self.budget = s.budget;
        self.addr = s.addr;
        self.next_id = s.next_id;
        self.toggles = s.toggles;
        self.ping = s.ping;
        self.eps = s.eps;
        self.configs = s.configs;
        self.pending_suspend = s.pending_suspend;
        self.pending_resume = s.pending_resume;
        self.urbs.clear();
        self.done.clear();
        self.armed.clear();
        self.fired.clear();
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-062
    /// Let `f` happen at `at` (at the next [`UsbHost::advance`] if that is over).
    pub fn arm(&mut self, at: Ps, f: PortFault) {
        let i = self.armed.partition_point(|a| a.0 <= at);
        self.armed.insert(i, (at, f));
    }

    // TRLC-LINKS: REQ-SIM-042, REQ-SIM-062
    /// The port faults that are still to come.
    pub fn armed(&self) -> &[(Ps, PortFault)] {
        &self.armed
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-062
    /// The port faults that were due since the last call: time, fault, and false when it did
    /// nothing (no device at the port).
    pub fn take_fired(&mut self) -> Vec<(Ps, PortFault, bool)> {
        std::mem::take(&mut self.fired)
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-062
    /// The port is in a state in which `f` does something.
    pub fn meets(&self, f: PortFault) -> bool {
        match f {
            PortFault::Plug => self.port == PortState::Off,
            PortFault::Unplug => self.port != PortState::Off,
            PortFault::BusReset | PortFault::HighSpeed(_) => {
                !matches!(self.port, PortState::Off | PortState::Powered)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Port faults due by `t`.
    fn fire_until(&mut self, t: Ps, dev: &mut dyn UsbDevicePort) {
        while self.armed.first().is_some_and(|a| a.0 <= t) {
            let (at, f) = self.armed.remove(0);
            let acts = self.meets(f);
            match f {
                PortFault::Plug => self.plug(at, dev),
                PortFault::Unplug => self.unplug(at, dev),
                PortFault::BusReset => self.reset_port(at, dev),
                PortFault::HighSpeed(on) => {
                    self.cfg.high_speed = on;
                    self.reset_port(at, dev);
                }
            }
            self.fired.push((at, f, acts));
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    pub fn take_completions(&mut self) -> Vec<Completion> {
        std::mem::take(&mut self.done)
    }
    // TRLC-LINKS: REQ-SIM-062
    pub fn pending(&self) -> usize {
        self.urbs.len()
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-062
    pub fn next_event(&self) -> Option<Ps> {
        let slot = (self.port != PortState::Off).then_some(self.next_slot_at);
        let armed = self.armed.first().map(|a| a.0);
        match (slot, armed) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-062
    /// Run every slot due at or before `now`.
    pub fn advance(&mut self, now: Ps, dev: &mut dyn UsbDevicePort) {
        while self.port != PortState::Off && self.next_slot_at <= now {
            let t = self.next_slot_at;
            self.fire_until(t, dev);
            if self.port == PortState::Off {
                break;
            }
            self.slot(t, dev);
            self.next_slot_at = t + SLOT_PS;
        }
        self.fire_until(now, dev);
    }

    // TRLC-LINKS: REQ-SIM-062
    fn disconnect(&mut self, at: Ps) {
        if matches!(self.port, PortState::Off | PortState::Powered) {
            return;
        }
        self.emit(TraceEvent::Bus {
            at,
            ev: BusEvent::Detach,
        });
        self.end_queued(UrbStatus::Disconnected, at);
        self.speed = None;
        self.addr = 0;
        self.toggles.clear();
        self.ping.clear();
        self.eps.clear();
        self.port = PortState::Powered;
    }

    // TRLC-LINKS: REQ-SIM-062
    fn start_reset(&mut self, at: Ps, dev: &mut dyn UsbDevicePort) {
        dev.bus_reset_start(at, self.cfg.high_speed);
        self.emit(TraceEvent::Bus {
            at,
            ev: BusEvent::ResetStart,
        });
        self.port = PortState::Resetting {
            until: at + self.cfg.reset_ps,
        };
    }

    // TRLC-LINKS: REQ-SIM-062
    fn slot(&mut self, t: Ps, dev: &mut dyn UsbDevicePort) {
        match self.port {
            PortState::Off => {}
            PortState::Powered | PortState::Debounce { .. } => self.slot_attach(t, dev),
            PortState::Resetting { .. } | PortState::Recovery { .. } => self.slot_reset(t, dev),
            PortState::Enabled => self.slot_enabled(t, dev),
            _ => self.slot_suspend(t, dev),
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Powered: a pull-up starts the attach debounce; debouncing: a lost pull-up goes back to
    /// powered, a stable one resets the port when the debounce time is over.
    fn slot_attach(&mut self, t: Ps, dev: &mut dyn UsbDevicePort) {
        match self.port {
            PortState::Powered => {
                if dev.pullup(t).is_some() {
                    self.emit(TraceEvent::Bus {
                        at: t,
                        ev: BusEvent::Attach,
                    });
                    self.port = PortState::Debounce {
                        until: t + self.cfg.debounce_ps,
                    };
                }
            }
            PortState::Debounce { until } => {
                if dev.pullup(t).is_none() {
                    self.port = PortState::Powered;
                } else if t >= until {
                    self.start_reset(t, dev);
                }
            }
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Resetting until the reset time is over; then recovery: SOFs but no transfers until
    /// the port is enabled.
    fn slot_reset(&mut self, t: Ps, dev: &mut dyn UsbDevicePort) {
        match self.port {
            PortState::Resetting { until } => {
                if t >= until {
                    self.end_reset(t, dev);
                }
            }
            PortState::Recovery { until } => {
                if !self.check_attached(t, dev) {
                    return;
                }
                self.frame_tick(t, dev);
                if t >= until {
                    self.port = PortState::Enabled;
                }
            }
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// End of the port reset: the device's speed, address 0, fresh toggles and endpoints,
    /// then reset recovery; no device means a disconnect.
    fn end_reset(&mut self, t: Ps, dev: &mut dyn UsbDevicePort) {
        let Some(sp) = dev.bus_reset_end(t) else {
            self.disconnect(t);
            return;
        };
        self.emit(TraceEvent::Bus {
            at: t,
            ev: BusEvent::ResetEnd(sp),
        });
        self.speed = Some(sp);
        self.addr = 0;
        self.toggles.clear();
        self.ping.clear();
        self.eps.clear();
        self.port = PortState::Recovery {
            until: t + self.cfg.recovery_ps,
        };
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Enabled: SOF and transfers, unless the device left or a suspend was requested.
    fn slot_enabled(&mut self, t: Ps, dev: &mut dyn UsbDevicePort) {
        if !self.check_attached(t, dev) {
            return;
        }
        if self.pending_suspend {
            self.pending_suspend = false;
            self.port = PortState::Suspending {
                until: t + 3 * PS_PER_MS,
            };
            return;
        }
        self.frame_tick(t, dev);
        self.schedule(t, dev);
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Suspending, suspended and resuming (USB 2.0 §7.1.7.6, §7.1.7.7).
    fn slot_suspend(&mut self, t: Ps, dev: &mut dyn UsbDevicePort) {
        match self.port {
            PortState::Suspending { until } => {
                if t >= until {
                    dev.suspend(t);
                    self.emit(TraceEvent::Bus {
                        at: t,
                        ev: BusEvent::Suspend,
                    });
                    self.port = PortState::Suspended;
                }
            }
            PortState::Suspended => self.slot_suspended(t, dev),
            PortState::Resuming { until } => {
                if t >= until {
                    dev.resume(t, true);
                    self.emit(TraceEvent::Bus {
                        at: t,
                        ev: BusEvent::ResumeEnd,
                    });
                    self.port = PortState::Recovery {
                        until: t + self.cfg.recovery_ps,
                    };
                }
            }
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Suspended: remote wakeup (polled every 1 ms) or a host resume starts resume signalling.
    fn slot_suspended(&mut self, t: Ps, dev: &mut dyn UsbDevicePort) {
        let wake = self.slots.is_multiple_of(8) && dev.remote_wakeup(t);
        if wake {
            self.emit(TraceEvent::Bus {
                at: t,
                ev: BusEvent::RemoteWakeup,
            });
        }
        if wake || std::mem::take(&mut self.pending_resume) {
            dev.resume(t, false);
            self.emit(TraceEvent::Bus {
                at: t,
                ev: BusEvent::ResumeStart,
            });
            self.port = PortState::Resuming {
                until: t + self.cfg.resume_ps,
            };
        }
        self.slots += 1;
    }

    // TRLC-LINKS: REQ-SIM-062
    fn check_attached(&mut self, t: Ps, dev: &mut dyn UsbDevicePort) -> bool {
        if dev.pullup(t).is_none() {
            self.disconnect(t);
            return false;
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-062
    fn hs(&self) -> bool {
        self.speed == Some(UsbSpeed::High)
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-062
    /// SOF at the start of each (micro)frame: every slot at high speed, every 8th slot (1 ms)
    /// at full speed; the frame number advances every 1 ms (USB 2.0 §8.4.3.1).
    fn frame_tick(&mut self, t: Ps, dev: &mut dyn UsbDevicePort) {
        if self.slots.is_multiple_of(8) && self.slots != 0 {
            self.frame = (self.frame + 1) & 0x7FF;
        }
        self.cursor = t;
        if self.hs() || self.slots.is_multiple_of(8) {
            dev.sof(t, self.frame);
            let f = self.frame;
            self.emit(TraceEvent::Sof { at: t, frame: f });
            self.cursor += self.bits(4);
        }
        self.slots += 1;
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-062
    /// Bus time of `bytes` bytes at the current speed.
    fn bits(&self, bytes: usize) -> Ps {
        let per_bit = if self.hs() { 2_083 } else { 83_333 };
        (bytes as Ps) * 8 * per_bit
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-062
    fn is_sof_slot(&self) -> bool {
        // `slots` was already advanced by frame_tick.
        self.hs() || (self.slots - 1).is_multiple_of(8)
    }

    // TRLC-LINKS: REQ-SIM-062
    fn ep_info(&self, addr: u8, ep: u8, kind: &UrbKind) -> EpInfo {
        if ep & 0x0F == 0 {
            return EpInfo {
                addr: ep,
                typ: EpType::Control,
                maxp: self.ep0_maxp(addr),
                mult: 1,
                interval: 0,
            };
        }
        self.eps.get(&(addr, ep)).copied().unwrap_or(EpInfo {
            addr: ep,
            typ: match kind {
                UrbKind::Iso { .. } => EpType::Iso,
                UrbKind::Interrupt => EpType::Interrupt,
                _ => EpType::Bulk,
            },
            maxp: if self.hs() { 512 } else { 64 },
            mult: 1,
            interval: 1,
        })
    }

    // TRLC-LINKS: REQ-SIM-062
    fn ep0_maxp(&self, addr: u8) -> usize {
        self.eps
            .get(&(addr, 0))
            .map(|e| e.maxp)
            // Before the device descriptor is read, assume 64 as Linux does at full and high
            // speed (hub_port_init); a device with a smaller EP0 sends short packets.
            .unwrap_or(64)
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-062
    fn schedule(&mut self, t: Ps, dev: &mut dyn UsbDevicePort) {
        let _ = t;
        self.budget = if self.hs() { 7_500 } else { 187 };
        let ids: Vec<UrbId> = self.urbs.keys().copied().collect();
        let mut busy: BTreeSet<(u8, u8)> = BTreeSet::new();
        self.schedule_periodic(&ids, &mut busy, dev);
        self.schedule_async(&ids, &mut busy, dev);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-062
    /// Periodic first (USB 2.0 §5.7.4, §5.6.4): the oldest iso/interrupt transfer per
    /// endpoint.
    fn schedule_periodic(
        &mut self,
        ids: &[UrbId],
        busy: &mut BTreeSet<(u8, u8)>,
        dev: &mut dyn UsbDevicePort,
    ) {
        for &id in ids {
            let a = &self.urbs[&id];
            let key = (a.addr, a.urb.ep & 0x8F);
            let periodic = matches!(a.urb.kind, UrbKind::Iso { .. } | UrbKind::Interrupt);
            if periodic && busy.insert(key) {
                self.run_periodic(id, dev);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-062
    /// Then control and bulk within the slot's budget, oldest first, one transfer per
    /// endpoint at a time.
    fn schedule_async(
        &mut self,
        ids: &[UrbId],
        busy: &mut BTreeSet<(u8, u8)>,
        dev: &mut dyn UsbDevicePort,
    ) {
        for &id in ids {
            if self.budget <= 0 {
                break;
            }
            let Some(a) = self.urbs.get(&id) else {
                continue;
            };
            let control = matches!(a.urb.kind, UrbKind::Control { .. });
            let key = (a.addr, if control { 0 } else { a.urb.ep & 0x8F });
            if !busy.insert(key) {
                continue;
            }
            match a.urb.kind {
                UrbKind::Control { .. } => self.run_control(id, dev),
                UrbKind::Bulk => self.run_bulk(id, dev),
                _ => {}
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    fn finish(&mut self, (id, a): (UrbId, Active), status: UrbStatus, at: Ps) {
        let actual = if a.urb.is_in() { a.data.len() } else { a.done };
        if status == UrbStatus::Ok {
            if let UrbKind::Control { setup } = a.urb.kind {
                self.snoop(a.addr, setup, &a.data);
            }
        }
        self.done.push(Completion {
            id,
            status,
            data: a.data,
            actual,
            iso: a.iso,
            start_frame: a.start_frame.unwrap_or(0),
            at,
        });
    }

    // TRLC-LINKS: REQ-SIM-062
    fn complete(&mut self, id: UrbId, status: UrbStatus) {
        if let Some(a) = self.urbs.remove(&id) {
            let at = self.cursor;
            self.finish((id, a), status, at);
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Track standard requests that change the host's view of the device (USB 2.0 §9.4).
    fn snoop(&mut self, addr: u8, s: [u8; 8], data: &[u8]) {
        let (bm, req) = (s[0], s[1]);
        let val = u16::from_le_bytes([s[2], s[3]]);
        let idx = u16::from_le_bytes([s[4], s[5]]);
        match (bm, req) {
            (0x00, 5) => self.snoop_set_address(addr, val),
            (0x80, 6) => self.snoop_descriptor(addr, val, data),
            (0x00, 9) => self.snoop_set_configuration(addr, val),
            (0x01, 11) => self.snoop_set_interface(addr, idx, val),
            (0x02, 1) if val == 0 => {
                let ep = idx as u8;
                self.toggles.remove(&(addr, ep & 0x8F));
                self.ping.remove(&(addr, ep & 0x8F));
            }
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// SET_ADDRESS: the device's endpoints move to the new address.
    fn snoop_set_address(&mut self, addr: u8, val: u16) {
        let new = (val & 0x7F) as u8;
        let moved: Vec<((u8, u8), EpInfo)> = self
            .eps
            .iter()
            .filter(|(k, _)| k.0 == addr)
            .map(|(k, v)| (*k, *v))
            .collect();
        for (k, v) in moved {
            self.eps.remove(&k);
            self.eps.insert((new, k.1), v);
        }
        self.addr = new;
    }

    // TRLC-LINKS: REQ-SIM-062
    /// GET_DESCRIPTOR: EP0's packet size from the device descriptor; a whole configuration
    /// descriptor is kept by its bConfigurationValue.
    fn snoop_descriptor(&mut self, addr: u8, val: u16, data: &[u8]) {
        match val >> 8 {
            1 if data.len() >= 8 => {
                let e = EpInfo {
                    addr: 0,
                    typ: EpType::Control,
                    maxp: data[7] as usize,
                    mult: 1,
                    interval: 0,
                };
                self.eps.insert((addr, 0), e);
                self.eps.insert((addr, 0x80), EpInfo { addr: 0x80, ..e });
            }
            2 if data.len() >= 9 => {
                let total = u16::from_le_bytes([data[2], data[3]]) as usize;
                if data.len() >= total {
                    self.configs.insert(data[5], data[..total].to_vec());
                }
            }
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// SET_CONFIGURATION: data endpoints, toggles and PING state are reset; the endpoints of
    /// alternate setting 0 of each interface of the new configuration take effect.
    fn snoop_set_configuration(&mut self, addr: u8, val: u16) {
        let data_ep = |k: &(u8, u8)| k.0 == addr && k.1 & 0x0F != 0;
        self.eps.retain(|k, _| !data_ep(k));
        self.toggles.retain(|k, _| !data_ep(k));
        self.ping.retain(|k| !data_ep(k));
        let Some(cfg) = self.configs.get(&((val & 0xFF) as u8)).cloned() else {
            return;
        };
        let alt0 = desc::interfaces(&cfg).into_iter().filter(|i| i.alt == 0);
        for e in alt0.flat_map(|i| i.endpoints) {
            self.eps.insert((addr, e.addr), e);
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// SET_INTERFACE: the interface's endpoints of every alternate setting are dropped (with
    /// toggles and PING state), then those of the selected setting take effect.
    fn snoop_set_interface(&mut self, addr: u8, idx: u16, val: u16) {
        let Some(cfg) = self.current_config(addr) else {
            return;
        };
        let ifs = desc::interfaces(&cfg);
        let this = || ifs.iter().filter(|i| i.number == idx as u8);
        for e in this().flat_map(|i| &i.endpoints) {
            self.eps.remove(&(addr, e.addr));
            self.toggles.remove(&(addr, e.addr));
            self.ping.remove(&(addr, e.addr));
        }
        for e in this()
            .filter(|i| i.alt == val as u8)
            .flat_map(|i| &i.endpoints)
        {
            self.eps.insert((addr, e.addr), *e);
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    fn current_config(&self, addr: u8) -> Option<Vec<u8>> {
        // The configuration whose endpoints are in effect; with one configuration (the usual
        // case) that is the only one seen.
        let _ = addr;
        self.configs.values().next().cloned()
    }

    // TRLC-LINKS: REQ-SIM-062
    fn toggle(&self, addr: u8, ep: u8) -> DataPid {
        self.toggles
            .get(&(addr, ep))
            .copied()
            .unwrap_or(DataPid::Data0)
    }
    // TRLC-LINKS: REQ-SIM-062
    fn set_toggle(&mut self, addr: u8, ep: u8, p: DataPid) {
        self.toggles.insert((addr, ep), p);
    }

    // ---------------------------------------------------------------- transactions

    // TRLC-LINKS: REQ-SIM-062
    fn tok(&mut self, pid: TokenPid, addr: u8, ep: u8) -> Ps {
        let at = self.cursor;
        self.emit(TraceEvent::Token {
            at,
            pid,
            addr,
            ep: ep & 0x0F,
        });
        self.cursor += self.bits(8);
        self.budget -= 12;
        at
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-062
    fn hs_resp(&mut self, r: Option<Handshake>) {
        let at = self.cursor;
        match r {
            Some(hs) => self.emit(TraceEvent::Handshake {
                at,
                hs,
                from_host: false,
            }),
            None => self.emit(TraceEvent::NoResponse { at }),
        }
        self.cursor += self.bits(4);
    }

    // TRLC-LINKS: REQ-SIM-062
    fn data_pkt(&mut self, pid: DataPid, data: &[u8], from_host: bool) {
        let at = self.cursor;
        self.emit(TraceEvent::Data {
            at,
            pid,
            data: data.to_vec(),
            from_host,
        });
        self.cursor += self.bits(data.len() + 6);
        self.budget -= data.len() as i64 + 6;
    }

    // TRLC-LINKS: REQ-SIM-062
    fn do_setup(
        &mut self,
        dev: &mut dyn UsbDevicePort,
        addr: u8,
        pkt: [u8; 8],
    ) -> Option<Handshake> {
        let at = self.tok(TokenPid::Setup, addr, 0);
        self.data_pkt(DataPid::Data0, &pkt, true);
        let r = dev.setup(UsbToken { at, addr, ep: 0 }, pkt);
        self.hs_resp(r);
        r
    }

    // TRLC-LINKS: REQ-SIM-062
    /// OUT token and data packet; the device's reply, not yet traced.
    fn out_packet(
        &mut self,
        dev: &mut dyn UsbDevicePort,
        e: EpRef,
        (pid, d): (DataPid, &[u8]),
    ) -> Option<Handshake> {
        let at = self.tok(TokenPid::Out, e.addr, e.ep);
        self.data_pkt(pid, d, true);
        let tok = UsbToken {
            at,
            addr: e.addr,
            ep: e.ep & 0x0F,
        };
        dev.out(tok, pid, d)
    }

    // TRLC-LINKS: REQ-SIM-062
    /// OUT transaction with a handshake phase.
    fn do_out(
        &mut self,
        dev: &mut dyn UsbDevicePort,
        e: EpRef,
        pkt: (DataPid, &[u8]),
    ) -> Option<Handshake> {
        let r = self.out_packet(dev, e, pkt);
        self.hs_resp(r);
        r
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Iso OUT transaction: no handshake phase (USB 2.0 §8.5.5); a reply is a device bug and
    /// is traced without bus time.
    fn do_iso_out(&mut self, dev: &mut dyn UsbDevicePort, e: EpRef, pkt: (DataPid, &[u8])) {
        if let Some(h) = self.out_packet(dev, e, pkt) {
            let at = self.cursor;
            self.emit(TraceEvent::Handshake {
                at,
                hs: h,
                from_host: false,
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    fn do_ping(&mut self, dev: &mut dyn UsbDevicePort, addr: u8, ep: u8) -> Option<Handshake> {
        let at = self.tok(TokenPid::Ping, addr, ep);
        let r = dev.ping(UsbToken {
            at,
            addr,
            ep: ep & 0x0F,
        });
        self.hs_resp(r);
        r
    }

    // TRLC-LINKS: REQ-SIM-062
    /// IN token and the device's reply (data packet or handshake), without the host's ACK.
    fn in_packet(
        &mut self,
        dev: &mut dyn UsbDevicePort,
        e: EpRef,
        max: usize,
    ) -> Option<InResponse> {
        let at = self.tok(TokenPid::In, e.addr, e.ep);
        let tok = UsbToken {
            at,
            addr: e.addr,
            ep: e.ep & 0x0F,
        };
        let r = dev.input(tok, max);
        match &r {
            Some(InResponse::Data(pid, d)) => self.data_pkt(*pid, d, false),
            Some(InResponse::Nak) => self.hs_resp(Some(Handshake::Nak)),
            Some(InResponse::Stall) => self.hs_resp(Some(Handshake::Stall)),
            None => self.hs_resp(None),
        }
        r
    }

    // TRLC-LINKS: REQ-SIM-062
    /// IN transaction; the host ACKs a data packet.
    fn do_in(&mut self, dev: &mut dyn UsbDevicePort, e: EpRef, max: usize) -> Option<InResponse> {
        let r = self.in_packet(dev, e, max);
        if let Some(InResponse::Data(..)) = r {
            let at = self.cursor;
            self.emit(TraceEvent::Handshake {
                at,
                hs: Handshake::Ack,
                from_host: true,
            });
            self.cursor += self.bits(4);
        }
        r
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Error accounting: three strikes (EHCI CERR = 3).
    fn strike(&mut self, id: UrbId) -> bool {
        let a = self.urbs.get_mut(&id).unwrap();
        a.errors += 1;
        if a.errors >= 3 {
            self.complete(id, UrbStatus::NoResponse);
            return true;
        }
        false
    }

    // TRLC-LINKS: REQ-SIM-062
    /// A control transfer's transactions in this slot, stage by stage while the budget lasts.
    fn run_control(&mut self, id: UrbId, dev: &mut dyn UsbDevicePort) {
        while self.budget > 0 {
            let a = self.urbs.get(&id).unwrap();
            let UrbKind::Control { setup } = a.urb.kind else {
                return;
            };
            let c = Ctl {
                id,
                addr: a.addr,
                din: setup[0] & 0x80 != 0,
                wlen: u16::from_le_bytes([setup[6], setup[7]]) as usize,
                maxp: self.ep0_maxp(a.addr),
            };
            let more = match a.stage {
                Stage::Setup => self.control_setup(dev, &c, setup),
                Stage::Data if c.din => self.control_in_data(dev, &c),
                Stage::Data => self.control_out_data(dev, &c),
                Stage::Status if c.din => self.control_out_status(dev, &c),
                Stage::Status => self.control_in_status(dev, &c),
            };
            if !more {
                return;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// SETUP stage. Returns true to continue in this slot.
    fn control_setup(&mut self, dev: &mut dyn UsbDevicePort, c: &Ctl, setup: [u8; 8]) -> bool {
        match self.do_setup(dev, c.addr, setup) {
            Some(Handshake::Ack) => {
                let a = self.urbs.get_mut(&c.id).unwrap();
                a.errors = 0;
                a.stage = if c.wlen > 0 {
                    Stage::Data
                } else {
                    Stage::Status
                };
                let ep = if c.din { 0x80 } else { 0 };
                self.set_toggle(c.addr, ep, DataPid::Data1);
                self.ping.remove(&(c.addr, 0));
                true
            }
            Some(Handshake::Stall) => {
                self.complete(c.id, UrbStatus::Stall);
                false
            }
            Some(_) | None => {
                self.strike(c.id);
                false
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// IN data stage: one packet. Returns true to continue in this slot.
    fn control_in_data(&mut self, dev: &mut dyn UsbDevicePort, c: &Ctl) -> bool {
        let room = c.wlen - self.urbs[&c.id].data.len();
        let ep0 = EpRef {
            addr: c.addr,
            ep: 0x80,
        };
        let (pid, d) = match self.do_in(dev, ep0, c.maxp) {
            Some(InResponse::Data(pid, d)) => (pid, d),
            r => return self.in_failed(c.id, r),
        };
        if pid != self.toggle(c.addr, 0x80) {
            return true; // retransmission: ACKed and ignored
        }
        self.set_toggle(c.addr, 0x80, pid.toggled());
        if d.len() > room || d.len() > c.maxp {
            self.complete(c.id, UrbStatus::Babble);
            return false;
        }
        let a = self.urbs.get_mut(&c.id).unwrap();
        a.errors = 0;
        a.data.extend_from_slice(&d);
        if d.len() < c.maxp || a.data.len() >= c.wlen {
            a.stage = Stage::Status;
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-062
    /// A non-data reply to an IN token: NAK waits for the next slot, STALL ends the transfer,
    /// no reply is a strike. Returns false (nothing more in this slot).
    fn in_failed(&mut self, id: UrbId, r: Option<InResponse>) -> bool {
        match r {
            Some(InResponse::Stall) => self.complete(id, UrbStatus::Stall),
            None => {
                self.strike(id);
            }
            _ => {}
        }
        false
    }

    // TRLC-LINKS: REQ-SIM-062
    /// OUT data stage: one packet. Returns true to continue in this slot.
    fn control_out_data(&mut self, dev: &mut dyn UsbDevicePort, c: &Ctl) -> bool {
        let a = &self.urbs[&c.id];
        let end = (a.done + c.maxp).min(a.urb.data.len().min(c.wlen));
        let chunk: Vec<u8> = a.urb.data[a.done..end].to_vec();
        let ep0 = EpRef {
            addr: c.addr,
            ep: 0,
        };
        if self.out_with_ping(dev, (c.id, ep0), &chunk) != OutResult::Accepted {
            return false;
        }
        let a = self.urbs.get_mut(&c.id).unwrap();
        a.done += chunk.len();
        if a.done >= c.wlen.min(a.urb.data.len()) {
            a.stage = Stage::Status;
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Status of an IN request: a zero-length OUT, DATA1 (USB 2.0 §8.5.3). Returns false.
    fn control_out_status(&mut self, dev: &mut dyn UsbDevicePort, c: &Ctl) -> bool {
        self.set_toggle(c.addr, 0, DataPid::Data1);
        let ep0 = EpRef {
            addr: c.addr,
            ep: 0,
        };
        if self.out_with_ping(dev, (c.id, ep0), &[]) == OutResult::Accepted {
            self.complete(c.id, UrbStatus::Ok);
        }
        false
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Status of an OUT or no-data request: a zero-length IN, DATA1. Returns false.
    fn control_in_status(&mut self, dev: &mut dyn UsbDevicePort, c: &Ctl) -> bool {
        let ep0 = EpRef {
            addr: c.addr,
            ep: 0x80,
        };
        match self.do_in(dev, ep0, c.maxp) {
            Some(InResponse::Data(_, d)) => {
                let st = if d.is_empty() {
                    UrbStatus::Ok
                } else {
                    UrbStatus::Babble
                };
                self.complete(c.id, st);
                false
            }
            r => self.in_failed(c.id, r),
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// One OUT transaction with the high-speed PING protocol (USB 2.0 §8.5.1): after NYET or
    /// NAK the host PINGs until ACK before sending data again.
    fn out_with_ping(
        &mut self,
        dev: &mut dyn UsbDevicePort,
        (id, e): (UrbId, EpRef),
        chunk: &[u8],
    ) -> OutResult {
        let key = (e.addr, e.ep);
        if self.hs() && self.ping.contains(&key) {
            if let Some(r) = self.ping_first(dev, id, e) {
                return r;
            }
        }
        let pid = self.toggle(e.addr, e.ep);
        let r = self.do_out(dev, e, (pid, chunk));
        match r {
            Some(Handshake::Ack | Handshake::Nyet) => {
                self.set_toggle(e.addr, e.ep, pid.toggled());
                self.urbs.get_mut(&id).unwrap().errors = 0;
                self.ping_after(key, r);
                OutResult::Accepted
            }
            Some(Handshake::Nak) => {
                self.ping_after(key, r);
                OutResult::Wait
            }
            _ => self.out_failed(id, r),
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// At high speed, NYET or NAK means PING before the next OUT data.
    fn ping_after(&mut self, key: (u8, u8), r: Option<Handshake>) {
        let ping = matches!(r, Some(Handshake::Nyet | Handshake::Nak));
        if ping && self.hs() {
            self.ping.insert(key);
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// The PING before OUT data: `None` = ACK, go on with the data; else the transaction's
    /// result.
    fn ping_first(
        &mut self,
        dev: &mut dyn UsbDevicePort,
        id: UrbId,
        e: EpRef,
    ) -> Option<OutResult> {
        match self.do_ping(dev, e.addr, e.ep) {
            Some(Handshake::Ack) => {
                self.ping.remove(&(e.addr, e.ep));
                None
            }
            Some(Handshake::Nak) => Some(OutResult::Wait),
            r => Some(self.out_failed(id, r)),
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// STALL ends the transfer; anything else (no reply, NYET to a PING) is a strike.
    fn out_failed(&mut self, id: UrbId, r: Option<Handshake>) -> OutResult {
        if r == Some(Handshake::Stall) {
            self.complete(id, UrbStatus::Stall);
            return OutResult::Done;
        }
        if self.strike(id) {
            OutResult::Done
        } else {
            OutResult::Wait
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    fn run_bulk(&mut self, id: UrbId, dev: &mut dyn UsbDevicePort) {
        let p = self.pipe(id);
        while self.budget > 0 && self.urbs.contains_key(&id) {
            if !self.one_data_transaction(dev, &p) {
                return;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// The endpoint a queued transfer runs on.
    fn pipe(&self, id: UrbId) -> Pipe {
        let a = &self.urbs[&id];
        Pipe {
            id,
            addr: a.addr,
            ep: a.urb.ep,
            info: self.ep_info(a.addr, a.urb.ep & 0x8F, &a.urb.kind),
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// One bulk/interrupt transaction. Returns true to continue in this slot.
    fn one_data_transaction(&mut self, dev: &mut dyn UsbDevicePort, p: &Pipe) -> bool {
        if p.ep & 0x80 != 0 {
            self.data_in_transaction(dev, p)
        } else {
            self.data_out_transaction(dev, p)
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Bulk/interrupt IN: a short packet or a full buffer ends the transfer.
    fn data_in_transaction(&mut self, dev: &mut dyn UsbDevicePort, p: &Pipe) -> bool {
        let e = p.data_ep();
        let maxp = p.info.maxp;
        let a = &self.urbs[&p.id];
        let room = a.urb.length - a.data.len();
        let (pid, d) = match self.do_in(dev, e, maxp) {
            Some(InResponse::Data(pid, d)) => (pid, d),
            r => return self.in_failed(p.id, r),
        };
        if pid != self.toggle(e.addr, e.ep) {
            return true;
        }
        self.set_toggle(e.addr, e.ep, pid.toggled());
        if d.len() > room || d.len() > maxp {
            self.complete(p.id, UrbStatus::Babble);
            return false;
        }
        let a = self.urbs.get_mut(&p.id).unwrap();
        a.errors = 0;
        a.data.extend_from_slice(&d);
        if d.len() < maxp || a.data.len() >= a.urb.length {
            self.complete(p.id, UrbStatus::Ok);
            return false;
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Bulk/interrupt OUT: packets of maxp, then a zero-length packet when the transfer asks
    /// for one (URB_ZERO_PACKET) or has no data at all.
    fn data_out_transaction(&mut self, dev: &mut dyn UsbDevicePort, p: &Pipe) -> bool {
        let maxp = p.info.maxp;
        let a = &self.urbs[&p.id];
        let n = a.urb.data.len();
        let chunk: Vec<u8> = a.urb.data[a.done..(a.done + maxp).min(n)].to_vec();
        if out_complete(a, maxp) {
            self.complete(p.id, UrbStatus::Ok);
            return false;
        }
        if self.out_with_ping(dev, (p.id, p.data_ep()), &chunk) != OutResult::Accepted {
            return false;
        }
        self.out_accepted(p, chunk.len())
    }

    // TRLC-LINKS: REQ-SIM-062
    /// The device took `len` bytes (0: the zero-length packet). Returns true to continue in
    /// this slot; false when the transfer completed.
    fn out_accepted(&mut self, p: &Pipe, len: usize) -> bool {
        let a = self.urbs.get_mut(&p.id).unwrap();
        a.done += len;
        a.zlp_sent |= len == 0;
        let n = a.urb.data.len();
        let zlp_follows = a.urb.zero_packet && n.is_multiple_of(p.info.maxp);
        let finished = a.done >= n && (len == 0 || !zlp_follows);
        if finished {
            self.complete(p.id, UrbStatus::Ok);
        }
        !finished
    }

    // TRLC-LINKS: REQ-SIM-062
    fn run_periodic(&mut self, id: UrbId, dev: &mut dyn UsbDevicePort) {
        let p = self.pipe(id);
        let a = &self.urbs[&id];
        let (kind, next_slot) = (a.urb.kind.clone(), a.next_slot);
        let cur = self.slots - 1;
        if cur < next_slot || !self.is_sof_slot() {
            return;
        }
        let period = p.info.period_slots(self.hs());
        // Align to the endpoint's service period.
        if !cur.is_multiple_of(period) && matches!(kind, UrbKind::Interrupt) {
            return;
        }
        self.urbs.get_mut(&id).unwrap().next_slot = cur + period;
        match kind {
            UrbKind::Interrupt => self.run_interrupt(dev, &p),
            UrbKind::Iso { packets } => self.iso_packet(dev, &p, &packets),
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Up to MULT interrupt transactions in this service interval.
    fn run_interrupt(&mut self, dev: &mut dyn UsbDevicePort, p: &Pipe) {
        for _ in 0..p.info.mult {
            if !self.one_data_transaction(dev, p) {
                break;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// (Micro)frame number of the current slot: microframes at high speed.
    fn iso_frame(&self) -> u32 {
        if self.hs() {
            ((self.frame as u32) << 3) | ((self.slots - 1) % 8) as u32
        } else {
            self.frame as u32
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// One iso packet (up to MULT transactions at high speed); the transfer completes with
    /// its last packet.
    fn iso_packet(&mut self, dev: &mut dyn UsbDevicePort, p: &Pipe, packets: &[usize]) {
        let fr = self.iso_frame();
        let a = self.urbs.get_mut(&p.id).unwrap();
        a.start_frame.get_or_insert(fr);
        let want = packets[a.iso.len()];
        let res = if p.ep & 0x80 != 0 {
            self.iso_in_packet(dev, p, want)
        } else {
            self.iso_out_packet(dev, p, want)
        };
        let a = self.urbs.get_mut(&p.id).unwrap();
        a.iso.push(res);
        if a.iso.len() >= packets.len() {
            self.complete(p.id, UrbStatus::Ok);
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Transactions per iso packet: MULT at high speed, one at full speed.
    fn iso_mult(&self, p: &Pipe) -> usize {
        if self.hs() {
            p.info.mult
        } else {
            1
        }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Iso IN packet: data until a short packet or DATA0 (the last of a high-bandwidth
    /// sequence); more than `want` bytes is babble (kept up to `want`).
    fn iso_in_packet(&mut self, dev: &mut dyn UsbDevicePort, p: &Pipe, want: usize) -> IsoResult {
        let mut status = UrbStatus::Ok;
        let mut got = Vec::new();
        for _ in 0..self.iso_mult(p) {
            let (pid, d) = match self.in_packet(dev, p.data_ep(), p.info.maxp) {
                Some(InResponse::Data(pid, d)) => (pid, d),
                Some(_) => {
                    status = UrbStatus::Stall;
                    break;
                }
                None => {
                    status = UrbStatus::NoResponse;
                    break;
                }
            };
            got.extend_from_slice(&d);
            if d.len() < p.info.maxp || pid == DataPid::Data0 {
                break;
            }
        }
        if got.len() > want {
            status = UrbStatus::Babble;
            got.truncate(want);
        }
        let actual = got.len();
        self.urbs
            .get_mut(&p.id)
            .unwrap()
            .data
            .extend_from_slice(&got);
        IsoResult { actual, status }
    }

    // TRLC-LINKS: REQ-SIM-062
    /// Iso OUT packet: `want` bytes in maxp transactions; more than MULT is babble (not sent).
    fn iso_out_packet(&mut self, dev: &mut dyn UsbDevicePort, p: &Pipe, want: usize) -> IsoResult {
        let a = &self.urbs[&p.id];
        let pkt = a.urb.data[a.done..a.done + want].to_vec();
        let chunks: Vec<&[u8]> = if pkt.is_empty() {
            vec![&[][..]]
        } else {
            pkt.chunks(p.info.maxp).collect()
        };
        let k = chunks.len();
        let mut res = IsoResult {
            actual: 0,
            status: UrbStatus::Ok,
        };
        if k > self.iso_mult(p) {
            res.status = UrbStatus::Babble;
        } else {
            let hs = self.hs();
            for (j, c) in chunks.iter().enumerate() {
                self.do_iso_out(dev, p.data_ep(), (iso_out_pid(hs, j, k), c));
            }
            res.actual = want;
        }
        self.urbs.get_mut(&p.id).unwrap().done += want;
        res
    }
}

// TRLC-LINKS: REQ-SIM-062
/// PID of transaction `j` of `k` in an iso OUT packet. High speed (USB 2.0 §5.9.2): MDATA for
/// all but the last; the last is DATA0/1/2 by count. Full speed: DATA0.
fn iso_out_pid(hs: bool, j: usize, k: usize) -> DataPid {
    if !hs {
        return DataPid::Data0;
    }
    if j + 1 < k {
        return DataPid::MData;
    }
    match k {
        1 => DataPid::Data0,
        2 => DataPid::Data1,
        _ => DataPid::Data2,
    }
}

// TRLC-LINKS: REQ-SIM-062
/// Bulk/interrupt OUT with every byte sent: complete unless the closing zero-length packet
/// is still due (an empty transfer sends one, URB_ZERO_PACKET after a multiple of maxp).
fn out_complete(a: &Active, maxp: usize) -> bool {
    let n = a.urb.data.len();
    let empty_first = n == 0 && a.done == 0 && !a.zlp_sent;
    a.done >= n && !empty_first && !zlp_wanted(a, maxp)
}

// TRLC-LINKS: REQ-SIM-062
/// URB_ZERO_PACKET: all data (a non-zero multiple of maxp) sent, the zero-length packet not
/// yet.
fn zlp_wanted(a: &Active, maxp: usize) -> bool {
    let n = a.urb.data.len();
    let due = a.urb.zero_packet && n > 0 && n.is_multiple_of(maxp);
    due && !a.zlp_sent && a.done == n
}

/// A device endpoint: address and endpoint address.
#[derive(Clone, Copy)]
struct EpRef {
    addr: u8,
    ep: u8,
}

/// A queued transfer on its endpoint, with the endpoint's descriptor in effect.
struct Pipe {
    id: UrbId,
    addr: u8,
    ep: u8,
    info: EpInfo,
}

impl Pipe {
    // TRLC-LINKS: REQ-SIM-062
    /// The endpoint for tokens and toggles (direction bit and number).
    fn data_ep(&self) -> EpRef {
        EpRef {
            addr: self.addr,
            ep: self.ep & 0x8F,
        }
    }
}

/// A control transfer's fixed facts for its stages.
struct Ctl {
    id: UrbId,
    addr: u8,
    din: bool,
    wlen: usize,
    maxp: usize,
}

#[derive(PartialEq, Eq)]
enum OutResult {
    Accepted,
    Wait,
    Done,
}
