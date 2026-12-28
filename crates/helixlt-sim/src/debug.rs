// ENGMODEL-OWNER-UNIT: FU-CLI
//! GDB ports (`--gdb m4=3333,m0=3334,panel=3335,dsp1=3336,dsp2=3337`): the Arm cores through
//! armv7m's GDB stub, the DSPs through the sharc crate's packet handler with board run control
//! (REQ-SIM-043/044).

use crate::{Host, PanelM};
use board::core::CoreStop;
use board::helix::HelixBoard;
use std::io::Write;

/// Which core a GDB port serves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum GdbCore {
    M4,
    M0,
    Panel,
}

pub(crate) struct Gdb {
    pub(crate) core: GdbCore,
    pub(crate) listener: std::net::TcpListener,
    pub(crate) stub: Option<armv7m::gdb::GdbStub<std::net::TcpStream>>,
}

/// A GDB connection to one DSP (SHARC). Register, memory and breakpoint packets go to the
/// sharc crate's packet handler; continue, step and interrupt are board run control, so the
/// whole board stays in step (REQ-SIM-044).
pub(crate) struct DspGdb {
    pub(crate) dsp: usize,
    pub(crate) listener: std::net::TcpListener,
    pub(crate) conn: Option<std::net::TcpStream>,
    pub(crate) rx: Vec<u8>,
    pub(crate) running: bool,
    pub(crate) stub: sharc::gdb::GdbStub<std::io::Empty>,
}

impl DspGdb {
    // TRLC-LINKS: REQ-SIM-043
    /// A port for DSP `dsp` (0 or 1), nobody attached yet.
    pub(crate) fn new(dsp: usize, listener: std::net::TcpListener) -> Self {
        DspGdb {
            dsp,
            listener,
            conn: None,
            rx: Vec::new(),
            running: false,
            stub: sharc::gdb::GdbStub::new(std::io::empty()),
        }
    }
}

/// Every GDB port of a run: the Arm cores' and the DSPs'.
#[derive(Default)]
pub(crate) struct GdbPorts {
    pub(crate) arm: Vec<Gdb>,
    pub(crate) dsp: Vec<DspGdb>,
}

// TRLC-LINKS: REQ-SIM-043
/// Listen on 127.0.0.1:PORT for `--gdb PART`, non-blocking.
fn bind_port(part: &str, port: &str) -> Result<std::net::TcpListener, String> {
    let l =
        std::net::TcpListener::bind(("127.0.0.1", port.parse::<u16>().map_err(|e| e.to_string())?))
            .map_err(|e| format!("--gdb {part}: {e}"))?;
    l.set_nonblocking(true).map_err(|e| e.to_string())?;
    Ok(l)
}

impl GdbPorts {
    // TRLC-LINKS: REQ-SIM-043
    /// The ports of `--gdb CORE=PORT,...` (none without it).
    pub(crate) fn open(spec: Option<&str>) -> Result<Self, String> {
        let mut ports = GdbPorts::default();
        for part in spec.into_iter().flat_map(|s| s.split(',')) {
            ports.open_one(part)?;
        }
        Ok(ports)
    }

    // TRLC-LINKS: REQ-SIM-043
    /// One `CORE=PORT` of `--gdb`.
    fn open_one(&mut self, part: &str) -> Result<(), String> {
        let (core, port) = part
            .split_once('=')
            .ok_or(format!("--gdb {part}: CORE=PORT"))?;
        let core = match core {
            "m4" => GdbCore::M4,
            "m0" => GdbCore::M0,
            "panel" => GdbCore::Panel,
            "dsp1" | "dsp2" => {
                let l = bind_port(part, port)?;
                eprintln!("GDB for {core} on 127.0.0.1:{port}");
                self.dsp.push(DspGdb::new(usize::from(core == "dsp2"), l));
                return Ok(());
            }
            other => {
                eprintln!("note: GDB for {other} is not wired yet (m4, m0, panel are)");
                return Ok(());
            }
        };
        let listener = bind_port(part, port)?;
        eprintln!("GDB for {core:?} on 127.0.0.1:{port} (target extended-remote :{port})");
        self.arm.push(Gdb {
            core,
            listener,
            stub: None,
        });
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-043
    pub(crate) fn is_empty(&self) -> bool {
        self.arm.is_empty() && self.dsp.is_empty()
    }

    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    /// A debugger is connected to some port.
    pub(crate) fn attached(&self) -> bool {
        self.arm.iter().any(|g| g.stub.is_some()) || self.dsp.iter().any(|g| g.conn.is_some())
    }

    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    /// Serve every port once.
    pub(crate) fn service(&mut self, hb: &mut HelixBoard) {
        gdb_service(hb, &mut self.arm);
        dsp_gdb_service(hb, &mut self.dsp);
    }

    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    /// With --gdb the board waits, halted, until a debugger attaches (as QEMU -S does).
    pub(crate) fn wait_attach(&mut self, hb: &mut HelixBoard) {
        if self.is_empty() {
            return;
        }
        eprintln!("waiting for GDB to attach...");
        while !self.attached() {
            self.service(hb);
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
    }
}

// ENGMODEL-LINKS: TR-SIM-RUN-GDB-DROP, EVT-GDB-DROP
// TRLC-LINKS: REQ-SIM-043, REQ-SIM-047
/// Handle what a GDB client sent; a broken connection (an error other than "nothing to read")
/// is lost, which lets the core go like a detach.
fn poll_or_lost(
    stub: &mut armv7m::gdb::GdbStub<std::net::TcpStream>,
    t: &mut dyn armv7m::gdb::GdbTarget,
) -> armv7m::gdb::Action {
    stub.poll(t).unwrap_or_else(|_| {
        stub.connected = false;
        armv7m::gdb::Action::Detach
    })
}

// TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
/// Why core `c` stopped under its debugger, if it did.
fn core_stopped(hb: &HelixBoard, c: GdbCore) -> Option<CoreStop> {
    match c {
        GdbCore::M4 | GdbCore::M0 => hb
            .board
            .get::<Host>(hb.ids.host)
            .and_then(|h| h.debug_stopped(c == GdbCore::M4)),
        GdbCore::Panel => hb
            .board
            .get::<PanelM>(hb.ids.panel)
            .and_then(|p| p.debug_stopped()),
    }
}

// TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
/// Halt core `c` for its debugger.
fn core_halt(hb: &mut HelixBoard, c: GdbCore) {
    match c {
        GdbCore::M4 | GdbCore::M0 => {
            if let Some(h) = hb.board.get_mut::<Host>(hb.ids.host) {
                h.debug_halt(c == GdbCore::M4)
            }
        }
        GdbCore::Panel => {
            if let Some(p) = hb.board.get_mut::<PanelM>(hb.ids.panel) {
                p.debug_halt()
            }
        }
    }
}

/// Run control of one Arm core for its GDB port.
trait CoreCtl {
    fn resume(&mut self);
    fn step(&mut self);
    fn halt(&mut self);
}

/// A host core (M4 or M0) with the board I/O a step needs.
struct HostCore<'a, 'b> {
    h: &'a mut Host,
    m4: bool,
    io: &'a mut board::cosim::Io<'b>,
}

impl CoreCtl for HostCore<'_, '_> {
    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    fn resume(&mut self) {
        self.h.debug_resume(self.m4);
    }
    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    fn step(&mut self) {
        self.h.debug_step(self.m4, self.io);
    }
    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    fn halt(&mut self) {
        self.h.debug_halt(self.m4);
    }
}

impl CoreCtl for PanelM {
    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    fn resume(&mut self) {
        self.debug_resume();
    }
    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    fn step(&mut self) {
        self.debug_step();
    }
    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    fn halt(&mut self) {
        self.debug_halt();
    }
}

// ENGMODEL-LINKS: TR-SIM-RUN-CONTINUE, TR-SIM-RUN-DETACH, TR-CORE-RESUME, EVT-RUN, EVT-GDB-DETACH
// TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
/// Carry out what the debugger asked of the core.
fn apply_action(
    core: &mut dyn CoreCtl,
    stub: &mut armv7m::gdb::GdbStub<std::net::TcpStream>,
    act: armv7m::gdb::Action,
) {
    use armv7m::gdb::{Action, Stop};
    match act {
        Action::Continue | Action::Detach | Action::Kill => core.resume(),
        Action::Step => {
            core.step();
            let _ = stub.report_stop(Stop::Step);
        }
        Action::Halt => {
            core.halt();
            let _ = stub.report_stop(Stop::Interrupt);
        }
        Action::None => {}
    }
}

// TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
/// Handle the packets of core `c`'s debugger and act on them.
fn poll_core(
    hb: &mut HelixBoard,
    c: GdbCore,
    stub: &mut armv7m::gdb::GdbStub<std::net::TcpStream>,
) -> Option<armv7m::gdb::Action> {
    if c == GdbCore::Panel {
        return hb.board.get_mut::<PanelM>(hb.ids.panel).map(|p| {
            let act = p.with_gdb_target(|t| poll_or_lost(stub, t));
            apply_action(p, stub, act);
            act
        });
    }
    let m4 = c == GdbCore::M4;
    hb.board.with_chip(hb.ids.host, |ch, io| {
        let h = ch.as_any_mut().downcast_mut::<Host>()?;
        let act = h.with_gdb_target(m4, |t| poll_or_lost(stub, t));
        apply_action(&mut HostCore { h, m4, io }, stub, act);
        Some(act)
    })
}

// TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
/// A running core that stopped: report it to its debugger.
fn report_if_stopped(
    hb: &HelixBoard,
    c: GdbCore,
    stub: &mut armv7m::gdb::GdbStub<std::net::TcpStream>,
) {
    use armv7m::gdb::Stop;
    if !stub.is_running() {
        return;
    }
    if let Some(why) = core_stopped(hb, c) {
        let s = match why {
            CoreStop::Breakpoint(_) => Stop::SwBreak,
            CoreStop::Watchpoint(a) => Stop::Watch(a),
            CoreStop::Other => Stop::Interrupt,
            _ => Stop::Fault,
        };
        let _ = stub.report_stop(s);
    }
}

// ENGMODEL-LINKS: TR-SIM-RUN-GDB-ATTACH, EVT-GDB-ATTACH
// TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
/// A debugger connecting to a free port: the core halts for it.
fn gdb_accept(hb: &mut HelixBoard, g: &mut Gdb) {
    if g.stub.is_some() {
        return;
    }
    if let Ok((s, _)) = g.listener.accept() {
        let _ = s.set_nonblocking(true);
        let _ = s.set_nodelay(true);
        g.stub = Some(armv7m::gdb::GdbStub::new(s));
        core_halt(hb, g.core);
        eprintln!("GDB attached to {:?}", g.core);
    }
}

// ENGMODEL-LINKS: FLOW-DEBUG-CORE, DO-CORE-STATE
// ENGMODEL-LINKS: TR-SIM-RUN-GDB-ATTACH, TR-SIM-RUN-CONTINUE, TR-SIM-RUN-DETACH, TR-SIM-RUN-DETACH-HALTED
// ENGMODEL-LINKS: TR-CORE-RESUME, EVT-GDB-ATTACH, EVT-RUN, EVT-GDB-DETACH
// TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
/// Accept connections, handle packets, report stops (FU-GDB, REQ-SIM-043/044).
pub(crate) fn gdb_service(hb: &mut HelixBoard, gdbs: &mut [Gdb]) {
    for g in gdbs.iter_mut() {
        gdb_accept(hb, g);
        let c = g.core;
        let Some(stub) = g.stub.as_mut() else {
            continue;
        };
        report_if_stopped(hb, c, stub);
        let act = poll_core(hb, c, stub);
        let ended = matches!(
            act,
            Some(armv7m::gdb::Action::Detach | armv7m::gdb::Action::Kill)
        );
        if ended || !stub.connected {
            g.stub = None;
            eprintln!("GDB detached from {c:?}");
        }
    }
}

// TRLC-LINKS: REQ-SIM-043
fn rsp_send(c: &mut std::net::TcpStream, data: &str) {
    let cs = data.bytes().fold(0u8, |a, x| a.wrapping_add(x));
    let _ = c.write_all(format!("${data}#{cs:02x}").as_bytes());
}

// ENGMODEL-LINKS: TR-SIM-RUN-GDB-DROP, EVT-GDB-DROP
// TRLC-LINKS: REQ-SIM-043, REQ-SIM-047
/// Read what a debugger sent (0 bytes when nothing is waiting); `None` when the connection is
/// closed or broken.
fn rsp_read(c: &mut std::net::TcpStream, buf: &mut [u8]) -> Option<usize> {
    use std::io::{ErrorKind, Read};
    match c.read(buf) {
        Ok(0) => None,
        Ok(n) => Some(n),
        Err(e) => matches!(
            e.kind(),
            ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
        )
        .then_some(0),
    }
}

/// What the next bytes a DSP debugger sent hold.
enum DspInput {
    /// Ctrl-C (0x03): stop the DSP.
    Interrupt,
    /// One whole packet (`$...#cs`, consumed and acknowledged).
    Packet(String),
    /// Nothing complete yet.
    Wait,
}

// TRLC-LINKS: REQ-SIM-043
/// Take the next interrupt or whole packet from `rx` (acks dropped).
fn dsp_next_input(rx: &mut Vec<u8>) -> DspInput {
    while matches!(rx.first(), Some(b'+') | Some(b'-')) {
        rx.remove(0);
    }
    if rx.first() == Some(&0x03) {
        rx.remove(0);
        return DspInput::Interrupt;
    }
    let Some(start) = rx.iter().position(|&b| b == b'$') else {
        return DspInput::Wait;
    };
    let Some(hash) = rx[start..]
        .iter()
        .position(|&b| b == b'#')
        .map(|h| h + start)
    else {
        return DspInput::Wait;
    };
    if rx.len() < hash + 3 {
        return DspInput::Wait;
    }
    let pkt = String::from_utf8_lossy(&rx[start + 1..hash]).into_owned();
    rx.drain(..hash + 3);
    DspInput::Packet(pkt)
}

// TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
fn dsp_chip(hb: &mut HelixBoard, id: board::cosim::ChipId) -> Option<&mut board::dsp::DspChip> {
    hb.board.get_mut::<board::dsp::DspChip>(id)
}

/// What a DSP debugger's packet asks for.
enum DspCmd {
    Continue,
    Step,
    /// `vCont?`
    Query,
    /// `D` or `k`
    Detach,
    /// Registers, memory, breakpoints: the sharc packet handler.
    Other,
}

/// Whether a packet is of one kind.
type PktTest = fn(&str) -> bool;

// TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
fn dsp_cmd(pkt: &str) -> DspCmd {
    let rules: [(PktTest, DspCmd); 4] = [
        (|p| p == "c" || p.starts_with("vCont;c"), DspCmd::Continue),
        (|p| p == "s" || p.starts_with("vCont;s"), DspCmd::Step),
        (|p| p == "vCont?", DspCmd::Query),
        (|p| p.starts_with('D') || p.starts_with('k'), DspCmd::Detach),
    ];
    rules
        .into_iter()
        .find(|r| r.0(pkt))
        .map_or(DspCmd::Other, |r| r.1)
}

// TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
/// One DSP instruction under the debugger, with the board's I/O.
fn dsp_step(hb: &mut HelixBoard, id: board::cosim::ChipId) {
    hb.board.with_chip(id, |ch, io| {
        if let Some(d) = ch.as_any_mut().downcast_mut::<board::dsp::DspChip>() {
            let _ = d.debug_step(io);
        }
    });
}

impl DspGdb {
    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    fn id(&self, hb: &HelixBoard) -> board::cosim::ChipId {
        hb.ids.dsp[self.dsp]
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Send a packet to the debugger, if connected.
    fn send(&mut self, data: &str) {
        if let Some(c) = self.conn.as_mut() {
            rsp_send(c, data);
        }
    }

    // ENGMODEL-LINKS: TR-DSP-DEBUG-HALT, EVT-DEBUG-STOP
    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    /// A debugger connecting to a free DSP port: the DSP halts for it.
    fn accept(&mut self, hb: &mut HelixBoard) {
        if self.conn.is_some() {
            return;
        }
        if let Ok((s, _)) = self.listener.accept() {
            let _ = s.set_nonblocking(true);
            let _ = s.set_nodelay(true);
            self.conn = Some(s);
            self.rx.clear();
            self.running = false;
            if let Some(d) = dsp_chip(hb, self.id(hb)) {
                d.debug_halt();
            }
            eprintln!("GDB attached to dsp{}", self.dsp + 1);
        }
    }

    // ENGMODEL-LINKS: TR-DSP-DEBUG-HALT, TR-DSP-DEBUG-RESUME, EVT-DEBUG-STOP, EVT-RUN
    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    /// Answer one packet of a DSP debugger; false when it ended the connection (`D`, `k`).
    fn packet(&mut self, hb: &mut HelixBoard, pkt: &str) -> bool {
        let Some(c) = self.conn.as_mut() else {
            return false;
        };
        let _ = c.write_all(b"+");
        let id = self.id(hb);
        match dsp_cmd(pkt) {
            DspCmd::Continue => {
                if let Some(d) = dsp_chip(hb, id) {
                    d.debug_resume();
                }
                self.running = true;
            }
            DspCmd::Step => {
                dsp_step(hb, id);
                self.send("S05");
            }
            DspCmd::Query => self.send("vCont;c;s"),
            DspCmd::Detach => {
                self.detach(hb);
                return false;
            }
            DspCmd::Other => self.handle(hb, pkt),
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Registers, memory and breakpoints through the sharc crate's packet handler.
    fn handle(&mut self, hb: &mut HelixBoard, pkt: &str) {
        let Some(d) = dsp_chip(hb, self.id(hb)) else {
            return;
        };
        let r = self.stub.handle(pkt, &mut d.sharc, &mut sharc::NullBus);
        self.send(r.as_deref().unwrap_or("OK"));
    }

    // ENGMODEL-LINKS: TR-DSP-DEBUG-RESUME, EVT-RUN
    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    /// `D` or `k`: the DSP runs on, the connection is closed.
    fn detach(&mut self, hb: &mut HelixBoard) {
        if let Some(d) = dsp_chip(hb, self.id(hb)) {
            d.debug_resume();
        }
        self.send("OK");
        self.conn = None;
    }

    // ENGMODEL-LINKS: TR-DSP-DEBUG-HALT, EVT-DEBUG-STOP
    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    /// Ctrl-C: the DSP stops.
    fn interrupt(&mut self, hb: &mut HelixBoard) {
        if let Some(d) = dsp_chip(hb, self.id(hb)) {
            d.debug_halt();
        }
        self.running = false;
        self.send("S02");
    }

    // ENGMODEL-LINKS: TR-DSP-DEBUG-HALT, EVT-DEBUG-STOP
    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    /// Handle what the debugger sent: interrupts and whole packets, until none is complete.
    fn handle_rx(&mut self, hb: &mut HelixBoard) {
        loop {
            let go = match dsp_next_input(&mut self.rx) {
                DspInput::Wait => false,
                DspInput::Interrupt => {
                    self.interrupt(hb);
                    true
                }
                DspInput::Packet(pkt) => self.packet(hb, &pkt),
            };
            if !go {
                break;
            }
        }
    }

    // ENGMODEL-LINKS: TR-SIM-RUN-GDB-DROP, EVT-GDB-DROP, EVT-DEBUG-STOP
    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044, REQ-SIM-047
    /// Report a stop of a running DSP, then read what its debugger sent; false (connection
    /// closed, the DSP resumed) when the connection is gone.
    fn receive(&mut self, hb: &mut HelixBoard) -> bool {
        let id = self.id(hb);
        let Some(c) = self.conn.as_mut() else {
            return false;
        };
        let stopped = hb
            .board
            .get::<board::dsp::DspChip>(id)
            .is_some_and(|d| d.debug_stopped());
        if self.running && stopped {
            self.running = false;
            rsp_send(c, "S05");
        }
        let mut buf = [0u8; 4096];
        let Some(n) = rsp_read(c, &mut buf) else {
            if let Some(d) = dsp_chip(hb, id) {
                d.debug_resume();
            }
            self.conn = None;
            eprintln!("GDB detached from dsp{}", self.dsp + 1);
            return false;
        };
        self.rx.extend_from_slice(&buf[..n]);
        true
    }
}

// ENGMODEL-LINKS: TR-DSP-DEBUG-HALT, TR-DSP-DEBUG-RESUME, EVT-DEBUG-STOP, EVT-RUN
// TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
pub(crate) fn dsp_gdb_service(hb: &mut HelixBoard, gdbs: &mut [DspGdb]) {
    for g in gdbs.iter_mut() {
        g.accept(hb);
        if g.receive(hb) {
            g.handle_rx(hb);
        }
    }
}
