// ENGMODEL-OWNER-UNIT: FU-USBIP
//! USB/IP server: exports the simulated device (behind a [`UsbHost`]) to a USB/IP client, such
//! as Linux `vhci-hcd` via `usbip attach -r <host> -b 1-1`.
//!
//! Threads and time: socket threads only frame bytes; they hand raw commands to the simulation
//! thread through a channel. [`Exporter::advance`] (called by the board's loop) applies every
//! command that arrived since the last call at the simulated time of this call, so the PC's
//! inputs land at slot boundaries of the host, and each applied input can be written to a
//! replay log ([`Exporter::set_log`]); [`Exporter::replay`] feeds a log back without sockets,
//! reproducing the run (REQ-SIM-023). Nothing else depends on wall time or thread scheduling.
//!
//! Like a Linux USB/IP host with the `usbip-host` stub driver, the server first enumerates the
//! device itself (address, descriptors, configuration 1), then exports it. It answers
//! SET_ADDRESS locally (the client's `vhci-hcd` never sends it, but a userspace client may),
//! forwards SET_CONFIGURATION/SET_INTERFACE/CLEAR_FEATURE (the host model tracks toggles), and
//! turns the hub request SET_FEATURE(PORT_RESET) into a port reset followed by re-addressing
//! and restoring the configuration, as the stub's `usb_reset_device` does. When the device
//! disconnects, the imported connection is closed and the device is exported again after it
//! re-enumerates.

use crate::desc;
use crate::host::{
    Completion, HostConfig, HostState, PortFault, Urb, UrbId, UrbKind, UrbStatus, UsbHost,
};
use crate::proto::{self, Cmd, DeviceRecord, IsoDesc, RetSubmit};
use crate::testhost::Setup;
use sim_core::usb::{UsbDevicePort, UsbSpeed};
use sim_core::{Ps, PS_PER_MS};
use std::collections::{BTreeMap, VecDeque};
use std::io::{self, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ExportConfig {
    pub busid: String,
    pub busnum: u32,
    pub devnum: u32,
    pub path: String,
    /// Address the server's host assigns.
    pub address: u8,
    pub host: HostConfig,
}

impl Default for ExportConfig {
    // TRLC-LINKS: REQ-SIM-060
    fn default() -> Self {
        ExportConfig {
            busid: "1-1".into(),
            busnum: 1,
            devnum: 2,
            path: "/sys/devices/platform/open-helixlt-sim/usb1/1-1".into(),
            address: 2,
            host: HostConfig::default(),
        }
    }
}

/// The write side of one client connection.
pub trait ConnOut: Send {
    fn send(&mut self, b: &[u8]) -> io::Result<()>;
    fn close(&mut self);
}

impl ConnOut for TcpStream {
    // TRLC-LINKS: REQ-SIM-060
    fn send(&mut self, b: &[u8]) -> io::Result<()> {
        self.write_all(b)
    }
    // TRLC-LINKS: REQ-SIM-060
    fn close(&mut self) {
        let _ = self.shutdown(std::net::Shutdown::Both);
    }
}

/// Collects replies in memory (replay and tests).
#[derive(Clone, Default)]
pub struct Capture(pub Arc<Mutex<Vec<u8>>>);

impl ConnOut for Capture {
    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    fn send(&mut self, b: &[u8]) -> io::Result<()> {
        self.0.lock().unwrap().extend_from_slice(b);
        Ok(())
    }
    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    fn close(&mut self) {}
}

/// An input from the PC as applied to the simulation.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Input {
    Open { conn: u64 },
    Cmd { conn: u64, raw: Vec<u8> },
    Close { conn: u64 },
}

enum NetEvent {
    Open { conn: u64, out: Box<dyn ConnOut> },
    Cmd { conn: u64, raw: Vec<u8> },
    Close { conn: u64 },
}

#[derive(Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Shared {
    record: Option<DeviceRecord>,
    attached: Option<u64>,
}

/// An input with the reply channel of a new connection.
type InputOut = (Input, Option<Box<dyn ConnOut>>);

/// The fields of a CMD_SUBMIT the server uses.
struct Submit {
    seq: u32,
    dir_in: bool,
    ep: u32,
    flags: u32,
    length: u32,
    packets: i32,
    setup: [u8; 8],
    data: Vec<u8>,
    iso: Vec<IsoDesc>,
}

// TRLC-LINKS: REQ-SIM-060
/// Iso URB: IN with the descriptors' lengths as packet buffers, OUT with each descriptor's
/// slice of the data (empty when it lies outside).
fn iso_urb(epa: u8, s: &Submit) -> Urb {
    if s.dir_in {
        return Urb::iso_in(epa, s.iso.iter().map(|d| d.length as usize).collect());
    }
    let pk: Vec<Vec<u8>> = s
        .iso
        .iter()
        .map(|d| {
            let (o, n) = (d.offset as usize, d.length as usize);
            s.data.get(o..o + n).map(|x| x.to_vec()).unwrap_or_default()
        })
        .collect();
    Urb::iso_out(epa, pk)
}

// TRLC-LINKS: REQ-SIM-060
/// Bulk or interrupt URB; URB_ZERO_PACKET asks for a closing zero-length packet.
fn bulk_urb(epa: u8, t: desc::EpType, s: &Submit) -> Urb {
    let mut u = if s.dir_in {
        Urb::bulk_in(epa, s.length as usize)
    } else {
        Urb::bulk_out(epa, s.data.clone())
    };
    if t == desc::EpType::Interrupt {
        u.kind = UrbKind::Interrupt;
    }
    u.zero_packet = s.flags & proto::URB_ZERO_PACKET != 0;
    u
}

struct Pending {
    conn: u64,
    seq: u32,
    dir_in: bool,
    length: u32,
    packets: i32,
    iso: Vec<IsoDesc>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Phase {
    /// Waiting for the port to be enabled.
    WaitPort,
    /// Running enumeration step `n` (an URB is in flight or a delay runs).
    Step(usize),
    /// Exported.
    Ready,
}

/// Replay log file format: magic line, then records `at: u64 LE`, `kind: u8` (1 open, 2
/// command, 3 close), `conn: u64 LE`, `len: u32 LE`, raw command bytes.
pub const LOG_MAGIC: &[u8] = b"open-helixlt-sim usbip input log 1\n";

/// The exporter between transfers, for a checkpoint ([`Exporter::state`]): the host model
/// (port, address, toggles, endpoints), the enumeration phase, the descriptors read, the
/// configuration and alternate settings, and the exported record. Connections, socket threads,
/// the replay log and queued inputs are not part of it: a client imports again after a restore
/// and continues the session without a port reset or re-enumeration.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ExporterState {
    host: HostState,
    cfg: ExportConfig,
    phase: Phase,
    wait_until: Option<Ps>,
    device: Vec<u8>,
    config: Vec<u8>,
    cur_config: u8,
    alts: BTreeMap<u8, u8>,
    record: Option<DeviceRecord>,
    applied: u64,
    now: Ps,
    plugged: bool,
    /// A client had imported the device when the state was taken.
    client: bool,
    next_conn: u64,
}

impl ExporterState {
    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    /// A client had imported the device when the state was taken.
    pub fn had_client(&self) -> bool {
        self.client
    }
    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    /// The exporter's simulated time when the state was taken.
    pub fn time(&self) -> Ps {
        self.now
    }
}

/// Header of an encoded [`ExporterState`] (its own revision, apart from the board's).
#[cfg(feature = "snapshot")]
pub const STATE_MAGIC: &[u8; 8] = b"USBIPST1";

#[cfg(feature = "snapshot")]
impl ExporterState {
    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    /// Bytes for a snapshot section: [`STATE_MAGIC`], then the postcard encoding.
    pub fn encode(&self) -> Result<Vec<u8>, String> {
        let mut out = STATE_MAGIC.to_vec();
        out.extend(postcard::to_stdvec(self).map_err(|e| format!("USB/IP state: {e}"))?);
        Ok(out)
    }
    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    pub fn decode(b: &[u8]) -> Result<Self, String> {
        let body = b
            .strip_prefix(STATE_MAGIC.as_slice())
            .ok_or("not a USB/IP exporter state (or another revision)")?;
        postcard::from_bytes(body).map_err(|e| format!("USB/IP state: {e}"))
    }
}

// ENGMODEL-LINKS: FLOW-USB-ATTACH, DO-USB-TRANSFER
// ENGMODEL-LINKS: SM-SIM-USBIP, STATE-USBIP-WAIT-PORT, STATE-USBIP-ENUM, STATE-USBIP-READY
pub struct Exporter {
    pub host: UsbHost,
    cfg: ExportConfig,
    rx: Option<Receiver<NetEvent>>,
    replay: VecDeque<(Ps, Input)>,
    replay_out: Option<Capture>,
    log: Option<Box<dyn Write + Send>>,
    shared: Arc<Mutex<Shared>>,
    outs: BTreeMap<u64, Box<dyn ConnOut>>,
    pending: BTreeMap<UrbId, Pending>,
    phase: Phase,
    phase_urb: Option<UrbId>,
    wait_until: Option<Ps>,
    device: Vec<u8>,
    config: Vec<u8>,
    cur_config: u8,
    alts: BTreeMap<u8, u8>,
    reset_reply: Option<(u64, u32)>,
    stop: Arc<AtomicBool>,
    local: Option<SocketAddr>,
    /// Connection number of the next accepted client (continued across a restore).
    next_conn: Arc<AtomicU64>,
    /// Restored from a state taken with a client attached: the board waits for a client to
    /// import before it runs on ([`Exporter::waiting_for_client`]).
    hold: bool,
    /// Inputs applied so far (for tests and diagnostics).
    pub applied: u64,
    pub notes: Vec<String>,
    port_events: Vec<(Ps, PortFault, bool)>,
    now: Ps,
    plugged: bool,
    /// The client whose session is open, and when the last session was closed
    /// ([`Exporter::session_closed`]). Not part of an [`ExporterState`].
    session: Option<u64>,
    closed: Option<Ps>,
}

impl Exporter {
    // TRLC-LINKS: REQ-SIM-060
    fn base(cfg: ExportConfig) -> Self {
        Exporter {
            host: UsbHost::new(cfg.host),
            cfg,
            rx: None,
            replay: VecDeque::new(),
            replay_out: None,
            log: None,
            shared: Arc::default(),
            outs: BTreeMap::new(),
            pending: BTreeMap::new(),
            phase: Phase::WaitPort,
            phase_urb: None,
            wait_until: None,
            device: Vec::new(),
            config: Vec::new(),
            cur_config: 0,
            alts: BTreeMap::new(),
            reset_reply: None,
            stop: Arc::new(AtomicBool::new(false)),
            local: None,
            next_conn: Arc::new(AtomicU64::new(1)),
            hold: false,
            applied: 0,
            notes: Vec::new(),
            port_events: Vec::new(),
            now: 0,
            plugged: false,
            session: None,
            closed: None,
        }
    }

    // TRLC-LINKS: REQ-SIM-060
    /// Listen on `addr` (e.g. "127.0.0.1:3240"; port 0 picks a free port).
    pub fn bind(addr: impl ToSocketAddrs, cfg: ExportConfig) -> io::Result<Self> {
        let l = TcpListener::bind(addr)?;
        l.set_nonblocking(true)?;
        let mut e = Self::base(cfg);
        e.local = Some(l.local_addr()?);
        let (tx, rx) = channel();
        e.rx = Some(rx);
        let ctx = ConnCtx {
            tx,
            shared: e.shared.clone(),
            busid: e.cfg.busid.clone(),
        };
        let flags = (e.stop.clone(), e.next_conn.clone());
        thread::Builder::new()
            .name("usbip-accept".into())
            .spawn(move || accept_loop(l, ctx, flags))?;
        Ok(e)
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    /// Feed a recorded input log instead of sockets; replies go to [`Exporter::replay_output`].
    pub fn replay(log: &[u8], cfg: ExportConfig) -> io::Result<Self> {
        let mut e = Self::base(cfg);
        e.replay = parse_log(log)?;
        e.replay_out = Some(Capture::default());
        Ok(e)
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    /// Bytes the server sent to all clients during a replay.
    pub fn replay_output(&self) -> Vec<u8> {
        self.replay_out
            .as_ref()
            .map(|c| c.0.lock().unwrap().clone())
            .unwrap_or_default()
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    /// A replay has applied every recorded input.
    pub fn replay_done(&self) -> bool {
        self.replay.is_empty()
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    /// When the last client that had imported the device closed its connection, as in the
    /// log; `None` before that and while a client's session is open.
    pub fn session_closed(&self) -> Option<Ps> {
        self.closed
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    /// Note an applied input that opens or closes a session. A late close of an older
    /// connection says nothing about the client that has come since.
    fn note_session(&mut self, now: Ps, i: &Input) {
        match i {
            Input::Open { conn } => (self.session, self.closed) = (Some(*conn), None),
            Input::Close { conn } if self.session == Some(*conn) => {
                (self.session, self.closed) = (None, Some(now));
            }
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-060
    pub fn local_addr(&self) -> Option<SocketAddr> {
        self.local
    }

    // TRLC-LINKS: REQ-SIM-060
    /// Record every applied input.
    pub fn set_log(&mut self, mut w: Box<dyn Write + Send>) -> io::Result<()> {
        w.write_all(LOG_MAGIC)?;
        self.log = Some(w);
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-060
    /// The device is exported (enumerated and configured).
    pub fn ready(&self) -> bool {
        self.phase == Phase::Ready
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    pub fn record(&self) -> Option<DeviceRecord> {
        self.shared.lock().unwrap().record.clone()
    }

    // ENGMODEL-LINKS: TR-CKPT-USB-BUSY, TR-CKPT-USB-QUIET, EVT-USB-TRANSFER-START, EVT-USB-TRANSFER-END
    // TRLC-LINKS: REQ-SIM-025
    // TRLC-LINKS: REQ-SIM-020
    /// No transfer in flight: no client URB pending, no enumeration request running, no port
    /// reset requested by a client waiting for its reply. Only then can a state be taken.
    pub fn quiescent(&self) -> bool {
        self.no_urbs() && self.reset_reply.is_none()
    }

    // TRLC-LINKS: REQ-SIM-025, REQ-SIM-020
    /// No client URB, enumeration request or host transfer in flight.
    fn no_urbs(&self) -> bool {
        self.pending.is_empty() && self.phase_urb.is_none() && self.host.pending() == 0
    }

    // TRLC-LINKS: REQ-SIM-020
    /// The state for a checkpoint, or `None` while not [`quiescent`](Self::quiescent).
    pub fn state(&self) -> Option<ExporterState> {
        if !self.quiescent() {
            return None;
        }
        let host = self.host.state()?;
        let sh = self.shared.lock().unwrap();
        Some(ExporterState {
            host,
            cfg: self.cfg.clone(),
            phase: self.phase,
            wait_until: self.wait_until,
            device: self.device.clone(),
            config: self.config.clone(),
            cur_config: self.cur_config,
            alts: self.alts.clone(),
            record: sh.record.clone(),
            applied: self.applied,
            now: self.now,
            plugged: self.plugged,
            client: sh.attached.is_some(),
            next_conn: self.next_conn.load(Ordering::SeqCst),
        })
    }

    // ENGMODEL-LINKS: TR-USBIP-RESTORE, TR-USBIP-RESTORE-SESSION, FLOW-CHECKPOINT-RESUME, EVT-RUN-RESUMED
    // ENGMODEL-LINKS: EVT-RUN-RESUMED-SESSION
    // TRLC-LINKS: REQ-SIM-026, REQ-SIM-027
    // TRLC-LINKS: REQ-SIM-020
    /// Continue from an [`ExporterState`] (on a fresh exporter, before any client): the device
    /// stays addressed and configured, the record is exported again at once, and a client that
    /// imports continues the session. The device side comes from the board snapshot.
    pub fn restore(&mut self, s: ExporterState) -> Result<(), String> {
        if !self.outs.is_empty() || !self.pending.is_empty() {
            return Err(
                "USB/IP state restored into an exporter that already serves a client".into(),
            );
        }
        self.host.restore(s.host);
        self.cfg = s.cfg;
        self.phase = s.phase;
        self.phase_urb = None;
        self.wait_until = s.wait_until;
        self.device = s.device;
        self.config = s.config;
        self.cur_config = s.cur_config;
        self.alts = s.alts;
        self.reset_reply = None;
        self.applied = s.applied;
        self.now = s.now;
        self.plugged = s.plugged;
        {
            let mut sh = self.shared.lock().unwrap();
            sh.record = s.record;
            sh.attached = None;
        }
        self.next_conn.fetch_max(s.next_conn, Ordering::SeqCst);
        self.hold = s.client;
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-027
    // TRLC-LINKS: REQ-SIM-060
    /// Restored from a state taken with a client attached and no client has imported yet: the
    /// caller holds simulated time ([`poll_inputs`](Self::poll_inputs) until this is false), so
    /// the session continues where it was instead of the device running on alone.
    pub fn waiting_for_client(&self) -> bool {
        self.hold
    }

    // TRLC-LINKS: REQ-SIM-060
    /// Stop waiting for a client (e.g. after a wall-time limit).
    pub fn release_hold(&mut self) {
        self.hold = false;
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    /// Apply the PC inputs that arrived, at the current simulated time, without running the
    /// host (while [`waiting_for_client`](Self::waiting_for_client)).
    pub fn poll_inputs(&mut self, dev: &mut dyn UsbDevicePort) {
        let now = self.now;
        self.take_inputs(now, dev);
    }

    // TRLC-LINKS: REQ-SIM-060
    pub fn next_event(&self) -> Option<Ps> {
        let h = self.host.next_event();
        if !self.plugged {
            return Some(self.now);
        }
        let r = self.replay.front().map(|(t, _)| *t);
        match (h, r) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    // TRLC-LINKS: REQ-SIM-060
    /// Apply PC inputs that arrived, run the host up to `now`, send replies.
    pub fn advance(&mut self, now: Ps, dev: &mut dyn UsbDevicePort) {
        // Time never goes backwards: inputs are stamped with the effective time.
        self.now = self.now.max(now);
        let now = self.now;
        if !self.plugged {
            self.plugged = true;
            self.host.plug(now, dev);
        }
        self.take_inputs(now, dev);
        self.host.advance(now, dev);
        self.port_faults(now);
        let done = self.host.take_completions();
        for c in done {
            self.on_completion(now, c, dev);
        }
        self.drive_phase(now, dev);
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// The port faults that came due since the last call, as [`UsbHost::take_fired`].
    pub fn take_port_events(&mut self) -> Vec<(Ps, PortFault, bool)> {
        std::mem::take(&mut self.port_events)
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// Armed port faults ([`UsbHost::arm`]) that fired: noted, and after a reset or a change of
    /// speed the device is enumerated again. A client keeps its connection over a reset, as
    /// over its own, and loses it when the speed it imported is no longer true.
    fn port_faults(&mut self, now: Ps) {
        for (at, f, acted) in self.host.take_fired() {
            self.port_events.push((at, f, acted));
            match f {
                PortFault::HighSpeed(_) if acted => self.lost(now),
                PortFault::BusReset if acted => {
                    self.phase = Phase::WaitPort;
                    self.phase_urb = None;
                    self.wait_until = None;
                }
                _ => {}
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    fn take_inputs(&mut self, now: Ps, dev: &mut dyn UsbDevicePort) {
        let mut inputs = self.replay_inputs(now);
        self.net_inputs(&mut inputs);
        for (i, out) in inputs {
            self.log_input(now, &i);
            self.note_session(now, &i);
            self.applied += 1;
            self.apply(now, (i, out), dev);
        }
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    /// Recorded inputs due at `now`; an open gets the replay capture as its output.
    fn replay_inputs(&mut self, now: Ps) -> Vec<InputOut> {
        let mut inputs: Vec<InputOut> = Vec::new();
        while let Some((_, i)) = self.replay.pop_front_if(|(t, _)| *t <= now) {
            let out: Option<Box<dyn ConnOut>> = match i {
                Input::Open { .. } => self
                    .replay_out
                    .clone()
                    .map(|c| Box::new(c) as Box<dyn ConnOut>),
                _ => None,
            };
            inputs.push((i, out));
        }
        inputs
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    /// Inputs the socket threads handed over since the last call.
    fn net_inputs(&mut self, inputs: &mut Vec<InputOut>) {
        let Some(rx) = &self.rx else { return };
        while let Ok(ev) = rx.try_recv() {
            inputs.push(match ev {
                NetEvent::Open { conn, out } => (Input::Open { conn }, Some(out)),
                NetEvent::Cmd { conn, raw } => (Input::Cmd { conn, raw }, None),
                NetEvent::Close { conn } => (Input::Close { conn }, None),
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    fn log_input(&mut self, at: Ps, i: &Input) {
        let Some(w) = self.log.as_mut() else { return };
        let (kind, conn, raw): (u8, u64, &[u8]) = match i {
            Input::Open { conn } => (1, *conn, &[]),
            Input::Cmd { conn, raw } => (2, *conn, raw),
            Input::Close { conn } => (3, *conn, &[]),
        };
        let mut r = Vec::with_capacity(21 + raw.len());
        r.extend(at.to_le_bytes());
        r.push(kind);
        r.extend(conn.to_le_bytes());
        r.extend((raw.len() as u32).to_le_bytes());
        r.extend_from_slice(raw);
        if w.write_all(&r).and_then(|_| w.flush()).is_err() {
            self.notes
                .push("replay log write failed; logging stopped".into());
            self.log = None;
        }
    }

    // ENGMODEL-LINKS: TR-USBIP-IMPORT, TR-USBIP-IMPORT-WAIT, TR-USBIP-IMPORT-ENUM, EVT-USBIP-IMPORT
    // TRLC-LINKS: REQ-SIM-060
    fn apply(&mut self, now: Ps, (i, out): InputOut, dev: &mut dyn UsbDevicePort) {
        match i {
            Input::Open { conn } => {
                if let Some(o) = out {
                    self.outs.insert(conn, o);
                }
                self.shared.lock().unwrap().attached = Some(conn);
                self.hold = false;
            }
            Input::Close { conn } => self.drop_conn(conn),
            Input::Cmd { conn, raw } => match proto::parse_cmd(&raw) {
                Some(c) => self.command(now, (conn, c), dev),
                None => {
                    self.notes.push(format!("conn {conn}: unparsable command"));
                    self.drop_conn(conn);
                }
            },
        }
    }

    // ENGMODEL-LINKS: TR-USBIP-CLOSE, TR-USBIP-CLOSE-WAIT, TR-USBIP-CLOSE-ENUM, EVT-USBIP-CLOSE
    // TRLC-LINKS: REQ-SIM-060
    fn drop_conn(&mut self, conn: u64) {
        if let Some(mut o) = self.outs.remove(&conn) {
            o.close();
        }
        let ids: Vec<UrbId> = self
            .pending
            .iter()
            .filter(|(_, p)| p.conn == conn)
            .map(|(k, _)| *k)
            .collect();
        for id in ids {
            self.pending.remove(&id);
            self.host.cancel(id);
        }
        let mut s = self.shared.lock().unwrap();
        if s.attached == Some(conn) {
            s.attached = None;
        }
    }

    // TRLC-LINKS: REQ-SIM-060
    fn send(&mut self, conn: u64, b: &[u8]) {
        let failed = match self.outs.get_mut(&conn) {
            Some(o) => o.send(b).is_err(),
            None => false,
        };
        if failed {
            self.drop_conn(conn);
        }
    }

    // ENGMODEL-LINKS: TR-USBIP-SUBMIT, TR-USBIP-SUBMIT-REFUSED, TR-USBIP-SUBMIT-REFUSED-ENUM
    // ENGMODEL-LINKS: TR-USBIP-CLIENT-RESET, EVT-USBIP-SUBMIT, EVT-USBIP-PORT-RESET
    // TRLC-LINKS: REQ-SIM-063
    // TRLC-LINKS: REQ-SIM-060
    fn command(&mut self, now: Ps, (conn, c): (u64, Cmd), dev: &mut dyn UsbDevicePort) {
        match c {
            Cmd::Unlink {
                seq, unlink_seq, ..
            } => self.unlink(conn, seq, unlink_seq),
            Cmd::Submit {
                seq,
                dir,
                ep,
                flags,
                length,
                packets,
                setup,
                data,
                iso,
                ..
            } => {
                let sub = Submit {
                    seq,
                    dir_in: dir == proto::DIR_IN,
                    ep,
                    flags,
                    length,
                    packets,
                    setup,
                    data,
                    iso,
                };
                self.submit(now, (conn, sub), dev);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-060
    /// CMD_UNLINK: cancel the connection's URB `unlink_seq` if it is still in flight.
    fn unlink(&mut self, conn: u64, seq: u32, unlink_seq: u32) {
        let id = self
            .pending
            .iter()
            .find(|(_, p)| p.conn == conn && p.seq == unlink_seq)
            .map(|(k, _)| *k);
        let status = match id {
            Some(id) => {
                self.pending.remove(&id);
                self.host.cancel(id);
                -proto::ECONNRESET
            }
            None => 0, // already completed: its RET_SUBMIT was sent
        };
        self.send(conn, &proto::ret_unlink(seq, status));
    }

    // TRLC-LINKS: REQ-SIM-063
    // TRLC-LINKS: REQ-SIM-060
    /// CMD_SUBMIT: refused before the device is exported, else queued on the host.
    fn submit(&mut self, now: Ps, (conn, s): (u64, Submit), dev: &mut dyn UsbDevicePort) {
        if self.phase != Phase::Ready {
            let r = RetSubmit::bare(s.seq, -proto::ESHUTDOWN, s.packets).encode();
            self.send(conn, &r);
            return;
        }
        let urb = if s.ep & 0x0F == 0 {
            match self.ep0_urb(now, (conn, &s), dev) {
                Some(u) => u,
                None => return,
            }
        } else {
            self.data_urb(&s)
        };
        let id = self.host.submit(urb);
        let Submit {
            seq,
            dir_in,
            length,
            packets,
            iso,
            ..
        } = s;
        let p = Pending {
            conn,
            seq,
            dir_in,
            length,
            packets,
            iso,
        };
        self.pending.insert(id, p);
        for c in self.host.take_completions() {
            self.on_completion(now, c, dev);
        }
    }

    // TRLC-LINKS: REQ-SIM-066
    // TRLC-LINKS: REQ-SIM-060
    /// The URB for a request on endpoint 0, or `None` when the server answers it itself:
    /// SET_ADDRESS (the device keeps the server's address) and the hub's
    /// SET_FEATURE(PORT_RESET) (the stub's reset request: answered after re-enumeration).
    /// SET_CONFIGURATION and SET_INTERFACE are tracked for that re-enumeration.
    fn ep0_urb(
        &mut self,
        now: Ps,
        (conn, s): (u64, &Submit),
        dev: &mut dyn UsbDevicePort,
    ) -> Option<Urb> {
        let setup = s.setup;
        let (bm, req) = (setup[0], setup[1]);
        let val = u16::from_le_bytes([setup[2], setup[3]]);
        match (bm, req) {
            (0x00, 5) => {
                let r = RetSubmit::bare(s.seq, 0, s.packets).encode();
                self.send(conn, &r);
                return None;
            }
            (0x23, 3) if val == 4 => {
                self.reset_reply = Some((conn, s.seq));
                self.host.reset_port(now, dev);
                self.phase = Phase::WaitPort;
                return None;
            }
            (0x00, 9) => {
                self.cur_config = val as u8;
                self.alts.clear();
            }
            (0x01, 11) => {
                self.alts.insert(setup[4], val as u8);
            }
            _ => {}
        }
        let mut u = Urb::control(setup, s.data.clone());
        u.length = (u16::from_le_bytes([setup[6], setup[7]]) as usize).min(s.length as usize);
        Some(u)
    }

    // TRLC-LINKS: REQ-SIM-060
    /// The URB for a request on a data endpoint, by the endpoint type the host learnt (bulk
    /// when unknown).
    fn data_urb(&self, s: &Submit) -> Urb {
        let epa = (s.ep & 0x0F) as u8 | if s.dir_in { 0x80 } else { 0 };
        let addr = self.host.address();
        let typ = self
            .host
            .endpoint(addr, epa)
            .map(|e| e.typ)
            .unwrap_or(desc::EpType::Bulk);
        match typ {
            desc::EpType::Iso => iso_urb(epa, s),
            t => bulk_urb(epa, t, s),
        }
    }

    // ENGMODEL-LINKS: TR-USBIP-COMPLETE, EVT-USB-URB-COMPLETE
    // TRLC-LINKS: REQ-SIM-060
    fn on_completion(&mut self, now: Ps, c: Completion, dev: &mut dyn UsbDevicePort) {
        if Some(c.id) == self.phase_urb {
            self.phase_urb = None;
            self.phase_done(now, c, dev);
            return;
        }
        let Some(p) = self.pending.remove(&c.id) else {
            return;
        };
        if c.status == UrbStatus::Cancelled {
            return; // unlinked: answered by RET_UNLINK only
        }
        let r = if p.iso.is_empty() {
            plain_reply(&p, &c)
        } else {
            iso_reply(&p, &c)
        };
        self.send(p.conn, &r);
    }

    // ------------------------------------------------------------ server-side enumeration

    // TRLC-LINKS: REQ-SIM-060
    /// The enumeration steps: device descriptor (64), SET_ADDRESS, 2 ms recovery, device
    /// descriptor, configuration header and whole, SET_CONFIGURATION; after a client's port
    /// reset, the client's configuration and non-zero alternate settings instead of 1.
    fn steps(&self) -> Vec<Step> {
        let a = self.cfg.address as u16;
        let restore = self.reset_reply.is_some() && !self.config.is_empty();
        let ctl = |s: (u8, u8, u16, u16), len| Step::Ctl(Setup::from(s).packet(len));
        let mut v = vec![
            ctl((0x80, 6, 0x0100, 0), 64),
            ctl((0x00, 5, a, 0), 0),
            Step::Wait(2 * PS_PER_MS),
            ctl((0x80, 6, 0x0100, 0), 18),
            ctl((0x80, 6, 0x0200, 0), 9),
            Step::ConfigFull,
        ];
        let cfgv = if restore { self.cur_config } else { 1 };
        v.push(ctl((0x00, 9, cfgv as u16, 0), 0));
        let alts = self.alts.iter().filter(|(_, &alt)| restore && alt != 0);
        v.extend(alts.map(|(&i, &alt)| ctl((0x01, 11, alt as u16, i as u16), 0)));
        v
    }

    // ENGMODEL-LINKS: TR-USBIP-PORT-UP, TR-USBIP-LOST, TR-USBIP-ENUM-LOST, EVT-USB-PORT-ENABLED
    // ENGMODEL-LINKS: EVT-USB-DEVICE-LOST
    // TRLC-LINKS: REQ-SIM-060
    fn drive_phase(&mut self, now: Ps, dev: &mut dyn UsbDevicePort) {
        match self.phase {
            Phase::WaitPort => {
                if self.host.enabled() {
                    self.phase = Phase::Step(0);
                    self.start_step(now, dev);
                }
            }
            Phase::Step(_) => self.drive_step(now, dev),
            Phase::Ready => self.check_port(now),
        }
    }

    // ENGMODEL-LINKS: TR-USBIP-ENUM-LOST, EVT-USB-DEVICE-LOST
    // TRLC-LINKS: REQ-SIM-060
    /// During enumeration: lost when the port drops with no request in flight; the next step
    /// once a delay has run out.
    fn drive_step(&mut self, now: Ps, dev: &mut dyn UsbDevicePort) {
        if !self.host.enabled() && self.phase_urb.is_none() {
            self.lost(now);
            return;
        }
        if self.wait_until.is_some_and(|t| now >= t) {
            self.wait_until = None;
            self.next_step(now, dev);
        }
    }

    // ENGMODEL-LINKS: TR-USBIP-LOST, EVT-USB-DEVICE-LOST
    // TRLC-LINKS: REQ-SIM-065
    /// Exported: the device is lost when the port is off, powered or debouncing again.
    fn check_port(&mut self, now: Ps) {
        use crate::host::PortState as P;
        if matches!(
            self.host.port_state(),
            P::Off | P::Powered | P::Debounce { .. }
        ) {
            self.lost(now);
        }
    }

    // TRLC-LINKS: REQ-SIM-065
    // TRLC-LINKS: REQ-SIM-060
    /// Device gone: close the client, export again after re-enumeration.
    fn lost(&mut self, _now: Ps) {
        let conns: Vec<u64> = self.outs.keys().copied().collect();
        for c in conns {
            self.drop_conn(c);
        }
        self.shared.lock().unwrap().record = None;
        self.phase = Phase::WaitPort;
        self.phase_urb = None;
        self.wait_until = None;
        self.reset_reply = None;
        self.notes
            .push("device disconnected; connection closed".into());
    }

    // TRLC-LINKS: REQ-SIM-060
    fn start_step(&mut self, now: Ps, dev: &mut dyn UsbDevicePort) {
        let Phase::Step(n) = self.phase else { return };
        let steps = self.steps();
        let Some(s) = steps.get(n) else {
            self.became_ready(now);
            return;
        };
        match s {
            Step::Wait(d) => self.wait_until = Some(now + d),
            Step::Ctl(setup) => {
                // Address 0 until SET_ADDRESS completes; the host tracks it.
                self.phase_urb = Some(self.host.submit(Urb::control(*setup, Vec::new())));
            }
            Step::ConfigFull => {
                let total = u16::from_le_bytes([self.config[2], self.config[3]]);
                let pkt = Setup::from((0x80, 6, 0x0200, 0)).packet(total);
                self.phase_urb = Some(self.host.submit(Urb::control(pkt, Vec::new())));
            }
        }
        for c in self.host.take_completions() {
            self.on_completion(now, c, dev);
        }
    }

    // TRLC-LINKS: REQ-SIM-060
    fn next_step(&mut self, now: Ps, dev: &mut dyn UsbDevicePort) {
        if let Phase::Step(n) = self.phase {
            self.phase = Phase::Step(n + 1);
            self.start_step(now, dev);
        }
    }

    // ENGMODEL-LINKS: TR-USBIP-ENUM-FAILED, EVT-USB-ENUM-FAILED
    // TRLC-LINKS: REQ-SIM-060
    fn phase_done(&mut self, now: Ps, c: Completion, dev: &mut dyn UsbDevicePort) {
        let Phase::Step(n) = self.phase else { return };
        if c.status != UrbStatus::Ok {
            self.notes.push(format!(
                "enumeration step {n} failed: {:?}; resetting the port",
                c.status
            ));
            self.host.reset_port(now, dev);
            self.phase = Phase::WaitPort;
            return;
        }
        match n {
            3 => self.device = c.data,
            4 | 5 => self.config = c.data,
            _ => {}
        }
        self.next_step(now, dev);
    }

    // ENGMODEL-LINKS: TR-USBIP-ENUM-DONE, EVT-USB-ENUM-DONE
    // TRLC-LINKS: REQ-SIM-060
    fn became_ready(&mut self, _now: Ps) {
        self.phase = Phase::Ready;
        if self.cur_config == 0 {
            self.cur_config = 1;
        }
        // a device may answer with a shorter descriptor: what it left out reads as zero
        let d: [u8; 18] = std::array::from_fn(|i| self.device.get(i).copied().unwrap_or(0));
        let ifs: Vec<(u8, u8, u8)> = desc::interfaces(&self.config)
            .iter()
            .filter(|i| i.alt == 0)
            .map(|i| (i.class, i.subclass, i.protocol))
            .collect();
        let rec = DeviceRecord {
            path: self.cfg.path.clone(),
            busid: self.cfg.busid.clone(),
            busnum: self.cfg.busnum,
            devnum: self.cfg.devnum,
            speed: if self.host.speed() == Some(UsbSpeed::High) {
                proto::SPEED_HIGH
            } else {
                proto::SPEED_FULL
            },
            vid: u16::from_le_bytes([d[8], d[9]]),
            pid: u16::from_le_bytes([d[10], d[11]]),
            bcd_device: u16::from_le_bytes([d[12], d[13]]),
            class: d[4],
            subclass: d[5],
            protocol: d[6],
            config_value: self.cur_config,
            num_configs: d[17],
            interfaces: ifs,
        };
        self.shared.lock().unwrap().record = Some(rec);
        if let Some((conn, seq)) = self.reset_reply.take() {
            self.send(conn, &RetSubmit::bare(seq, 0, 0).encode());
        }
    }
}

// TRLC-LINKS: REQ-SIM-060
/// Linux errno of a transfer outcome, as RET_SUBMIT status.
fn urb_errno(s: UrbStatus) -> i32 {
    match s {
        UrbStatus::Ok => 0,
        UrbStatus::Stall => -proto::EPIPE,
        UrbStatus::NoResponse => -proto::EPROTO,
        UrbStatus::Babble => -proto::EOVERFLOW,
        UrbStatus::Cancelled => -proto::ECONNRESET,
        UrbStatus::Disconnected => -proto::ESHUTDOWN,
    }
}

// TRLC-LINKS: REQ-SIM-060
/// RET_SUBMIT of a non-iso URB: IN data cut to the requested length.
fn plain_reply(p: &Pending, c: &Completion) -> Vec<u8> {
    let mut data = if p.dir_in { c.data.clone() } else { Vec::new() };
    data.truncate(p.length as usize);
    let actual = if p.dir_in { data.len() } else { c.actual };
    RetSubmit {
        seq: p.seq,
        status: urb_errno(c.status),
        actual: actual as u32,
        packets: p.packets,
        data: &data,
        ..Default::default()
    }
    .encode()
}

// TRLC-LINKS: REQ-SIM-060
/// RET_SUBMIT of an iso URB: per-packet actual length and status (a packet the host did not
/// reach counts as disconnected), error count and total.
fn iso_reply(p: &Pending, c: &Completion) -> Vec<u8> {
    let mut descs = p.iso.clone();
    let mut errors = 0;
    let mut total = 0u32;
    for (k, d) in descs.iter_mut().enumerate() {
        let (a, s) = c.iso.get(k).map_or((0, UrbStatus::Disconnected), |r| {
            (r.actual as u32, r.status)
        });
        d.actual = a;
        d.status = urb_errno(s);
        errors += u32::from(s != UrbStatus::Ok);
        total += a;
    }
    let data = if p.dir_in { c.data.clone() } else { Vec::new() };
    RetSubmit {
        seq: p.seq,
        status: urb_errno(c.status),
        actual: total,
        start_frame: c.start_frame as i32,
        packets: descs.len() as i32,
        error_count: errors,
        data: &data,
        iso: &descs,
    }
    .encode()
}

impl Drop for Exporter {
    // TRLC-LINKS: REQ-SIM-060
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
    }
}

#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Step {
    Ctl([u8; 8]),
    Wait(Ps),
    ConfigFull,
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
fn parse_log(b: &[u8]) -> io::Result<VecDeque<(Ps, Input)>> {
    if !b.starts_with(LOG_MAGIC) {
        return Err(bad_log());
    }
    let mut o = LOG_MAGIC.len();
    let mut v = VecDeque::new();
    while o < b.len() {
        let (rec, n) = parse_record(&b[o..])?;
        v.push_back(rec);
        o += n;
    }
    Ok(v)
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
fn bad_log() -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, "bad usbip input log")
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
/// One log record at the start of `b`, and its length.
fn parse_record(b: &[u8]) -> io::Result<((Ps, Input), usize)> {
    let (at, r) = b.split_first_chunk().ok_or_else(bad_log)?;
    let (kind, r) = r.split_first().ok_or_else(bad_log)?;
    let (conn, r) = r.split_first_chunk().ok_or_else(bad_log)?;
    let (n, r) = r.split_first_chunk().ok_or_else(bad_log)?;
    let (at, conn) = (u64::from_le_bytes(*at), u64::from_le_bytes(*conn));
    let n = u32::from_le_bytes(*n) as usize;
    let raw = r.get(..n).ok_or_else(bad_log)?.to_vec();
    let i = match kind {
        1 => Input::Open { conn },
        2 => Input::Cmd { conn, raw },
        3 => Input::Close { conn },
        _ => return Err(bad_log()),
    };
    Ok(((at, i), 21 + n))
}

/// What a socket thread shares with the simulation: the input channel, the exported record
/// and attach state, and the exported bus id.
#[derive(Clone)]
struct ConnCtx {
    tx: Sender<NetEvent>,
    shared: Arc<Mutex<Shared>>,
    busid: String,
}

// TRLC-LINKS: REQ-SIM-060
/// Accept clients until `stop`; each connection gets the next number and its own thread.
fn accept_loop(l: TcpListener, ctx: ConnCtx, (stop, next_conn): (Arc<AtomicBool>, Arc<AtomicU64>)) {
    while !stop.load(Ordering::SeqCst) {
        match l.accept() {
            Ok((s, _)) => {
                let conn = next_conn.fetch_add(1, Ordering::SeqCst);
                let ctx = ctx.clone();
                let _ = thread::Builder::new()
                    .name(format!("usbip-conn{conn}"))
                    .spawn(move || {
                        let _ = serve_conn(s, conn, ctx);
                    });
            }
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                thread::sleep(Duration::from_millis(5))
            }
            Err(_) => thread::sleep(Duration::from_millis(50)),
        }
    }
}

// ENGMODEL-LINKS: TR-USBIP-IMPORT, TR-USBIP-IMPORT-WAIT, TR-USBIP-IMPORT-ENUM, EVT-USBIP-IMPORT
// TRLC-LINKS: REQ-SIM-064
// TRLC-LINKS: REQ-SIM-060
/// One client connection: OP_REQ_DEVLIST, or OP_REQ_IMPORT followed by the URB stream.
fn serve_conn(mut s: TcpStream, conn: u64, ctx: ConnCtx) -> io::Result<()> {
    s.set_nonblocking(false)?;
    s.set_nodelay(true)?;
    let mut h = [0u8; 8];
    s.read_exact(&mut h)?;
    let code = u16::from_be_bytes([h[2], h[3]]);
    match code {
        proto::OP_REQ_DEVLIST => {
            let rec = ctx.shared.lock().unwrap().record.clone();
            let devs: Vec<DeviceRecord> = rec.into_iter().collect();
            s.write_all(&DeviceRecord::devlist_reply(&devs))
        }
        proto::OP_REQ_IMPORT => import(s, conn, &ctx),
        _ => Ok(()),
    }
}

// TRLC-LINKS: REQ-SIM-064
// TRLC-LINKS: REQ-SIM-060
/// OP_REQ_IMPORT: reply, and on success hand the connection to the simulation and forward its
/// commands until it closes.
fn import(mut s: TcpStream, conn: u64, ctx: &ConnCtx) -> io::Result<()> {
    let mut b = [0u8; 32];
    s.read_exact(&mut b)?;
    let want = String::from_utf8_lossy(b.split(|&c| c == 0).next().unwrap_or(&[])).into_owned();
    let rec = claim(ctx, conn, &want);
    s.write_all(&DeviceRecord::import_reply(rec.as_ref()))?;
    if rec.is_none() {
        return Ok(());
    }
    let out = s.try_clone()?;
    let open = NetEvent::Open {
        conn,
        out: Box::new(out),
    };
    if ctx.tx.send(open).is_err() {
        return Ok(());
    }
    forward_commands(s, conn, &ctx.tx);
    Ok(())
}

// TRLC-LINKS: REQ-SIM-064
/// Attach `conn` if the device is exported under `want` and no client holds it.
fn claim(ctx: &ConnCtx, conn: u64, want: &str) -> Option<DeviceRecord> {
    let mut g = ctx.shared.lock().unwrap();
    match (&g.record, g.attached) {
        (Some(r), None) if want == ctx.busid => {
            let r = r.clone();
            g.attached = Some(conn);
            Some(r)
        }
        _ => None,
    }
}

// TRLC-LINKS: REQ-SIM-060
/// Hand each command to the simulation; a read error closes the connection.
fn forward_commands(mut s: TcpStream, conn: u64, tx: &Sender<NetEvent>) {
    loop {
        let Ok(raw) = proto::read_cmd_raw(&mut s) else {
            let _ = tx.send(NetEvent::Close { conn });
            return;
        };
        if tx.send(NetEvent::Cmd { conn, raw }).is_err() {
            return;
        }
    }
}
