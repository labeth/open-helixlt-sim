// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! GDB remote serial protocol stub for any core (arm-none-eabi-gdb, gdb-multiarch).
//!
//! The stub does not run the target itself: the board owns time. It is polled from the board
//! loop: [`GdbStub::poll`] consumes packets and returns an [`Action`] (continue, step, halt,
//! detach); when a running core stops (breakpoint, step done, Ctrl-C) the board calls
//! [`GdbStub::report_stop`]. Target access goes through the small [`GdbTarget`] trait;
//! [`CpuTarget`] implements it for an armv7m core plus its bus.
//!
//! Registers (target.xml): r0-r12, sp, lr, pc, xpsr (org.gnu.gdb.arm.m-profile); d0-d15 and
//! fpscr (org.gnu.gdb.arm.vfp, FPU cores only); msp, psp, primask, basepri, faultmask,
//! control (org.gnu.gdb.arm.m-system and a custom feature).

use std::io::{self, ErrorKind, Read, Write};

use crate::bus::{Bus, Size};
use crate::cpu::Cpu;

// TRLC-LINKS: REQ-SIM-043
/// Register description: (name, bits, group).
fn reg_list(fpu: bool) -> Vec<(&'static str, u32, &'static str)> {
    let mut v: Vec<(&str, u32, &str)> = vec![];
    const CORE: [&str; 16] = [
        "r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "sp",
        "lr", "pc",
    ];
    for n in CORE {
        v.push((n, 32, "core"));
    }
    v.push(("xpsr", 32, "core"));
    if fpu {
        const D: [&str; 16] = [
            "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7", "d8", "d9", "d10", "d11", "d12", "d13",
            "d14", "d15",
        ];
        for n in D {
            v.push((n, 64, "vfp"));
        }
        v.push(("fpscr", 32, "vfp"));
    }
    for n in ["msp", "psp", "primask", "basepri", "faultmask", "control"] {
        v.push((n, 32, "system"));
    }
    v
}

// TRLC-LINKS: REQ-SIM-043
/// target.xml feature that holds a register group.
fn feature_name(group: &str) -> &'static str {
    match group {
        "core" => "org.gnu.gdb.arm.m-profile",
        "vfp" => "org.gnu.gdb.arm.vfp",
        _ => "org.gnu.gdb.arm.m-system",
    }
}

// TRLC-LINKS: REQ-SIM-043
/// target.xml type of a register.
fn reg_type(name: &str, bits: u32) -> &'static str {
    match name {
        "sp" | "msp" | "psp" => "data_ptr",
        "pc" => "code_ptr",
        _ if bits == 64 => "ieee_double",
        _ => "int",
    }
}

// TRLC-LINKS: REQ-SIM-043
/// Opening tag of the feature for `group`, closing the previous one (`prev`, empty at the start).
fn feature_open(prev: &str, group: &str) -> String {
    let close = if prev.is_empty() { "" } else { "</feature>\n" };
    format!("{close}<feature name=\"{}\">\n", feature_name(group))
}

// TRLC-LINKS: REQ-SIM-043
/// The target description sent for qXfer:features:read:target.xml.
pub fn target_xml(fpu: bool) -> String {
    let regs = reg_list(fpu);
    let mut x = String::from("<?xml version=\"1.0\"?>\n<!DOCTYPE target SYSTEM \"gdb-target.dtd\">\n<target version=\"1.0\">\n<architecture>arm</architecture>\n");
    let mut cur = "";
    for (i, (name, bits, group)) in regs.iter().enumerate() {
        if *group != cur {
            x.push_str(&feature_open(cur, group));
            cur = group;
        }
        let ty = reg_type(name, *bits);
        x.push_str(&format!(
            "<reg name=\"{name}\" bitsize=\"{bits}\" regnum=\"{i}\" type=\"{ty}\"/>\n"
        ));
    }
    x.push_str("</feature>\n</target>\n");
    x
}

/// One Z/z packet: insert or remove a breakpoint or watchpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BreakReq {
    /// 0 software, 1 hardware breakpoint, 2 write, 3 read, 4 access watchpoint.
    pub kind: u8,
    pub addr: u32,
    /// Length in bytes (watchpoints) or instruction size (breakpoints).
    pub len: u32,
    /// true for Z (insert), false for z (remove).
    pub insert: bool,
}

/// What the stub can do to a target.
pub trait GdbTarget {
    fn has_fpu(&self) -> bool;
    /// Register `n` in target.xml order (64-bit for d registers).
    fn read_reg(&mut self, n: usize) -> u64;
    fn write_reg(&mut self, n: usize, v: u64);
    fn read_mem(&mut self, addr: u32, buf: &mut [u8]) -> bool;
    fn write_mem(&mut self, addr: u32, data: &[u8]) -> bool;
    /// Insert or remove a breakpoint or watchpoint; false when the target cannot.
    fn set_break(&mut self, req: BreakReq) -> bool;
}

/// What the board should do after a `poll`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Action {
    /// Nothing new (stay halted or keep running).
    None,
    Continue,
    Step,
    /// Ctrl-C while running: stop and call `report_stop(Stop::Interrupt)`.
    Halt,
    Detach,
    Kill,
}

/// Why the target stopped (for the stop reply).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Stop {
    Step,
    SwBreak,
    HwBreak,
    Watch(u32),
    Interrupt,
    /// Lockup or another fatal state (reported as SIGSEGV).
    Fault,
}

/// One GDB connection.
// ENGMODEL-LINKS: FU-GDB, IF-GDB-RSP
pub struct GdbStub<S: Read + Write> {
    io: S,
    rx: Vec<u8>,
    no_ack: bool,
    running: bool,
    pub connected: bool,
}

/// The result of one packet: the reply to send (none when the target starts running) and what
/// the board should do.
struct Outcome {
    reply: Option<String>,
    action: Action,
}

impl Outcome {
    // TRLC-LINKS: REQ-SIM-043
    fn reply(r: impl Into<String>, action: Action) -> Self {
        Outcome {
            reply: Some(r.into()),
            action,
        }
    }
}

// TRLC-LINKS: REQ-SIM-043
fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}
// TRLC-LINKS: REQ-SIM-043
/// Bytes of a hex string; None when malformed (odd length, a non-hex digit, or a character
/// that is not ASCII, as in packet bytes that were not UTF-8).
fn unhex(s: &str) -> Option<Vec<u8>> {
    if !s.len().is_multiple_of(2) || !s.bytes().all(|b| b.is_ascii_hexdigit()) {
        return None;
    }
    (0..s.len() / 2)
        .map(|i| u8::from_str_radix(s.get(2 * i..2 * i + 2)?, 16).ok())
        .collect()
}

// TRLC-LINKS: REQ-SIM-043
/// Little-endian value of up to eight bytes (more are ignored).
fn le_u64(b: &[u8]) -> u64 {
    let mut a = [0u8; 8];
    let k = b.len().min(8);
    a[..k].copy_from_slice(&b[..k]);
    u64::from_le_bytes(a)
}

// TRLC-LINKS: REQ-SIM-043
/// Hex of the low `bits` of a register value, little-endian.
fn reg_hex(v: u64, bits: u32) -> String {
    hex(&v.to_le_bytes()[..(bits / 8) as usize])
}

// TRLC-LINKS: REQ-SIM-043
/// `g`: all registers in target.xml order.
fn read_all_regs(t: &mut dyn GdbTarget) -> String {
    let regs = reg_list(t.has_fpu());
    regs.iter()
        .enumerate()
        .map(|(i, (_, bits, _))| reg_hex(t.read_reg(i), *bits))
        .collect()
}

// TRLC-LINKS: REQ-SIM-043
/// `G`: write registers in order while the data lasts (E01 when the data is not hex).
fn write_all_regs(p: &str, t: &mut dyn GdbTarget) -> String {
    let regs = reg_list(t.has_fpu());
    let Some(data) = unhex(&p[1..]) else {
        return "E01".into();
    };
    let mut o = 0;
    for (i, (_, bits, _)) in regs.iter().enumerate() {
        let n = (*bits / 8) as usize;
        let Some(chunk) = data.get(o..o + n) else {
            break;
        };
        t.write_reg(i, le_u64(chunk));
        o += n;
    }
    "OK".into()
}

// TRLC-LINKS: REQ-SIM-043
/// `p n`: one register.
fn read_one_reg(p: &str, t: &mut dyn GdbTarget) -> String {
    let regs = reg_list(t.has_fpu());
    let n = usize::from_str_radix(&p[1..], 16).unwrap_or(usize::MAX);
    match regs.get(n) {
        Some((_, bits, _)) => reg_hex(t.read_reg(n), *bits),
        None => "E01".into(),
    }
}

// TRLC-LINKS: REQ-SIM-043
/// `P n=v`: write one register.
fn write_one_reg(p: &str, t: &mut dyn GdbTarget) -> String {
    let regs = reg_list(t.has_fpu());
    let (n, v) = p[1..].split_once('=').unwrap_or(("", ""));
    let n = usize::from_str_radix(n, 16).unwrap_or(usize::MAX);
    match (regs.get(n), unhex(v)) {
        (Some(_), Some(b)) => {
            t.write_reg(n, le_u64(&b));
            "OK".into()
        }
        _ => "E01".into(),
    }
}

// TRLC-LINKS: REQ-SIM-043
/// `m addr,len`: read memory (at most 16 KiB).
fn read_mem_packet(p: &str, t: &mut dyn GdbTarget) -> String {
    let (a, l) = p[1..].split_once(',').unwrap_or(("", ""));
    let (Ok(a), Ok(l)) = (u32::from_str_radix(a, 16), usize::from_str_radix(l, 16)) else {
        return "E01".into();
    };
    let mut buf = vec![0u8; l.min(0x4000)];
    if t.read_mem(a, &mut buf) {
        hex(&buf)
    } else {
        "E14".into()
    }
}

// TRLC-LINKS: REQ-SIM-043
/// Parse `M addr,len:data` and write it; None when the packet is malformed.
fn write_mem_parsed(p: &str, t: &mut dyn GdbTarget) -> Option<bool> {
    let (al, d) = p[1..].split_once(':')?;
    let (a, _) = al.split_once(',')?;
    let a = u32::from_str_radix(a, 16).ok()?;
    let d = unhex(d)?;
    Some(t.write_mem(a, &d))
}

// TRLC-LINKS: REQ-SIM-043
/// `M addr,len:data`: write memory.
fn write_mem_packet(p: &str, t: &mut dyn GdbTarget) -> String {
    if write_mem_parsed(p, t) == Some(true) {
        "OK".into()
    } else {
        "E14".into()
    }
}

// TRLC-LINKS: REQ-SIM-043
/// `Z`/`z kind,addr,len[;cond]`: insert or remove a breakpoint or watchpoint (empty reply when
/// unsupported or refused).
fn break_packet(p: &str, t: &mut dyn GdbTarget) -> String {
    let f: Vec<&str> = p[1..].split(',').collect();
    if f.len() < 3 {
        return String::new();
    }
    let req = BreakReq {
        kind: f[0].parse::<u8>().unwrap_or(9),
        addr: u32::from_str_radix(f[1], 16).unwrap_or(0),
        len: u32::from_str_radix(f[2].split(';').next().unwrap_or("0"), 16).unwrap_or(0),
        insert: p.starts_with('Z'),
    };
    if req.kind <= 4 && t.set_break(req) {
        "OK".into()
    } else {
        String::new()
    }
}

// TRLC-LINKS: REQ-SIM-043
/// `qXfer:features:read:target.xml:offset,length`: one chunk of the target description.
fn xfer_chunk(xml: &str, rest: &str) -> String {
    let (o, l) = rest.split_once(',').unwrap_or(("0", "0"));
    let o = usize::from_str_radix(o, 16).unwrap_or(0);
    let l = usize::from_str_radix(l, 16).unwrap_or(0);
    let bytes = xml.as_bytes();
    if o >= bytes.len() {
        return "l".into();
    }
    let e = o.saturating_add(l).min(bytes.len());
    let chunk = String::from_utf8_lossy(&bytes[o..e]);
    format!("{}{}", if e == bytes.len() { 'l' } else { 'm' }, chunk)
}

// TRLC-LINKS: REQ-SIM-043
/// Replies to the fixed `q` queries (empty when unsupported).
fn query_reply(p: &str) -> &'static str {
    match p {
        "qAttached" => "1",
        "qC" => "QC1",
        "qfThreadInfo" => "m1",
        "qsThreadInfo" => "l",
        _ if p.starts_with("qSupported") => {
            "PacketSize=4000;qXfer:features:read+;swbreak+;hwbreak+;QStartNoAckMode+"
        }
        _ if p.starts_with("qRcmd") => "OK",
        _ => "",
    }
}

// TRLC-LINKS: REQ-SIM-043
/// `q` packets.
fn query(p: &str, t: &mut dyn GdbTarget) -> String {
    match p.strip_prefix("qXfer:features:read:target.xml:") {
        Some(rest) => xfer_chunk(&target_xml(t.has_fpu()), rest),
        None => query_reply(p).into(),
    }
}

// TRLC-LINKS: REQ-SIM-043
/// Replies that depend on the packet's first byte only (`?`, `H`, `T`, `Q`; empty otherwise).
fn fixed_reply(p: &str) -> &'static str {
    match p.as_bytes().first().copied().unwrap_or(0) {
        b'?' => "T05thread:1;",
        b'H' | b'T' => "OK",
        _ if p == "QStartNoAckMode" => "OK",
        _ => "",
    }
}

// TRLC-LINKS: REQ-SIM-043
/// The reply to a packet that does not change the run state.
fn reply_for(p: &str, t: &mut dyn GdbTarget) -> String {
    match p.as_bytes().first().copied().unwrap_or(0) {
        b'g' => read_all_regs(t),
        b'G' => write_all_regs(p, t),
        b'p' => read_one_reg(p, t),
        b'P' => write_one_reg(p, t),
        b'm' => read_mem_packet(p, t),
        b'M' => write_mem_packet(p, t),
        _ => other_reply(p, t),
    }
}

// TRLC-LINKS: REQ-SIM-043
/// Breakpoints, queries and the fixed replies.
fn other_reply(p: &str, t: &mut dyn GdbTarget) -> String {
    match p.as_bytes().first().copied().unwrap_or(0) {
        b'Z' | b'z' => break_packet(p, t),
        b'q' => query(p, t),
        _ => fixed_reply(p).into(),
    }
}

impl<S: Read + Write> GdbStub<S> {
    // TRLC-LINKS: REQ-SIM-043
    pub fn new(io: S) -> Self {
        GdbStub {
            io,
            rx: Vec::new(),
            no_ack: false,
            running: false,
            connected: true,
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    pub fn is_running(&self) -> bool {
        self.running
    }

    // TRLC-LINKS: REQ-SIM-043
    fn send(&mut self, payload: &str) -> io::Result<()> {
        let sum: u8 = payload.bytes().fold(0u8, |a, b| a.wrapping_add(b));
        let pkt = format!("${payload}#{sum:02x}");
        self.io.write_all(pkt.as_bytes())?;
        self.io.flush()
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The board reports a stop of a running (or stepping) target.
    pub fn report_stop(&mut self, why: Stop) -> io::Result<()> {
        self.running = false;
        let r = match why {
            Stop::Step => "T05thread:1;".into(),
            Stop::Interrupt => "T02thread:1;".into(),
            Stop::SwBreak => "T05swbreak:;thread:1;".into(),
            Stop::HwBreak => "T05hwbreak:;thread:1;".into(),
            Stop::Watch(a) => format!("T05watch:{a:x};thread:1;"),
            Stop::Fault => "T0bthread:1;".into(),
        };
        self.send(&r)
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Append what the stream has to `rx`; true when the peer closed the connection.
    fn fill_rx(&mut self) -> io::Result<bool> {
        let mut buf = [0u8; 4096];
        loop {
            let n = match self.io.read(&mut buf) {
                Ok(n) => n,
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
                    return Ok(false)
                }
                Err(e) => return Err(e),
            };
            self.rx.extend_from_slice(&buf[..n]);
            if n == 0 || n < buf.len() {
                return Ok(n == 0);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Drop acks, Ctrl-C and noise before the next `$`; true when a Ctrl-C arrived while the
    /// target runs.
    fn skip_to_packet(&mut self) -> bool {
        let start = self
            .rx
            .iter()
            .position(|&b| b == b'$')
            .unwrap_or(self.rx.len());
        let interrupt = self.running && self.rx[..start].contains(&0x03);
        self.rx.drain(..start);
        interrupt
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Remove one complete `$body#xx` packet from `rx` (the checksum is not checked).
    fn take_packet(&mut self) -> Option<String> {
        let end = self.rx.iter().position(|&b| b == b'#')?;
        if self.rx.len() < end + 3 {
            return None;
        }
        let body = String::from_utf8_lossy(&self.rx[1..end]).into_owned();
        self.rx.drain(..end + 3);
        Some(body)
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Read what is available and handle complete packets. Non-blocking streams return
    /// `WouldBlock` when empty, which is not an error here.
    pub fn poll(&mut self, t: &mut dyn GdbTarget) -> io::Result<Action> {
        if self.fill_rx()? {
            self.connected = false;
            return Ok(Action::Detach);
        }
        let mut action = Action::None;
        loop {
            if self.skip_to_packet() {
                action = Action::Halt;
            }
            let Some(body) = self.take_packet() else {
                break;
            };
            if !self.no_ack {
                self.io.write_all(b"+")?;
            }
            let a = self.handle(&body, t)?;
            if a != Action::None {
                action = a;
            }
        }
        Ok(action)
    }

    // TRLC-LINKS: REQ-SIM-043
    fn handle(&mut self, p: &str, t: &mut dyn GdbTarget) -> io::Result<Action> {
        let o = self.dispatch(p, t);
        if let Some(r) = &o.reply {
            self.send(r)?;
        }
        if p == "QStartNoAckMode" {
            self.no_ack = true;
        }
        Ok(o.action)
    }

    // TRLC-LINKS: REQ-SIM-043
    fn dispatch(&mut self, p: &str, t: &mut dyn GdbTarget) -> Outcome {
        match p.as_bytes().first().copied().unwrap_or(0) {
            b'c' => {
                if let Ok(a) = u32::from_str_radix(&p[1..], 16) {
                    t.write_reg(15, a as u64);
                }
                self.resume(Action::Continue)
            }
            b's' => self.resume(Action::Step),
            b'v' => self.v_packet(p),
            b'k' => self.end_session(Outcome::reply("", Action::Kill)),
            b'D' => self.end_session(Outcome::reply("OK", Action::Detach)),
            _ => Outcome::reply(reply_for(p, t), Action::None),
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The target starts running or stepping; the stop reply comes later.
    fn resume(&mut self, action: Action) -> Outcome {
        self.running = true;
        Outcome {
            reply: None,
            action,
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// `k` and `D`: the connection ends.
    fn end_session(&mut self, o: Outcome) -> Outcome {
        self.connected = false;
        o
    }

    // TRLC-LINKS: REQ-SIM-043
    /// `v` packets: vCont, vKill (unsupported ones get an empty reply).
    fn v_packet(&mut self, p: &str) -> Outcome {
        if let Some(r) = p.strip_prefix("vCont;") {
            let first = r.as_bytes().first().copied().unwrap_or(b'c');
            return self.resume(if first == b's' || first == b'S' {
                Action::Step
            } else {
                Action::Continue
            });
        }
        match p {
            "vCont?" => Outcome::reply("vCont;c;C;s;S", Action::None),
            _ if p.starts_with("vKill") => Outcome::reply("OK", Action::Kill),
            _ => Outcome::reply("", Action::None),
        }
    }
}

/// A core and its bus as a GDB target.
pub struct CpuTarget<'a, B: Bus> {
    pub cpu: &'a mut Cpu,
    pub bus: &'a mut B,
}

impl<B: Bus> CpuTarget<'_, B> {
    // TRLC-LINKS: REQ-SIM-043
    /// Software breakpoints: simulator stop points, unlimited, memory untouched.
    fn sw_break(&mut self, addr: u32, insert: bool) -> bool {
        if insert {
            self.cpu.add_breakpoint(addr);
        } else {
            self.cpu.remove_breakpoint(addr);
        }
        true
    }
}

impl<B: Bus> GdbTarget for CpuTarget<'_, B> {
    // TRLC-LINKS: REQ-SIM-043
    fn has_fpu(&self) -> bool {
        self.cpu.cfg.fpu
    }
    // TRLC-LINKS: REQ-SIM-043
    fn read_reg(&mut self, n: usize) -> u64 {
        let fpu = self.cpu.cfg.fpu;
        match n {
            0..=16 => self.cpu.reg(n) as u64,
            17..=32 if fpu => {
                let d = n - 17;
                (self.cpu.sreg(2 * d) as u64) | ((self.cpu.sreg(2 * d + 1) as u64) << 32)
            }
            33 if fpu => self.cpu.fpscr() as u64,
            _ => {
                let k = if fpu { n - 34 } else { n - 17 };
                self.cpu.reg(17 + k) as u64
            }
        }
    }
    // TRLC-LINKS: REQ-SIM-043
    fn write_reg(&mut self, n: usize, v: u64) {
        let fpu = self.cpu.cfg.fpu;
        match n {
            0..=16 => self.cpu.set_reg(n, v as u32),
            17..=32 if fpu => {
                let d = n - 17;
                self.cpu.set_sreg(2 * d, v as u32);
                self.cpu.set_sreg(2 * d + 1, (v >> 32) as u32);
            }
            33 if fpu => self.cpu.set_fpscr(v as u32),
            _ => {
                let k = if fpu { n - 34 } else { n - 17 };
                self.cpu.set_reg(17 + k, v as u32);
            }
        }
    }
    // TRLC-LINKS: REQ-SIM-043
    fn read_mem(&mut self, addr: u32, buf: &mut [u8]) -> bool {
        for (i, b) in buf.iter_mut().enumerate() {
            match self
                .cpu
                .debug_read(self.bus, addr.wrapping_add(i as u32), Size::B8)
            {
                Some(v) => *b = v as u8,
                None => return false,
            }
        }
        true
    }
    // TRLC-LINKS: REQ-SIM-043
    fn write_mem(&mut self, addr: u32, data: &[u8]) -> bool {
        data.iter().enumerate().all(|(i, &b)| {
            self.cpu
                .debug_write(self.bus, (addr.wrapping_add(i as u32), Size::B8), b as u32)
        })
    }
    // TRLC-LINKS: REQ-SIM-043
    fn set_break(&mut self, req: BreakReq) -> bool {
        match req.kind {
            0 => self.sw_break(req.addr, req.insert),
            // hardware breakpoints and watchpoints program the FPB/BPU and DWT comparators as
            // a probe does: limited in number, Code region only, power-of-two ranges
            1 => self.cpu.hw_breakpoint(req.addr, req.insert),
            2..=4 => self
                .cpu
                .hw_watchpoint((req.addr, req.len), req.kind - 1, req.insert),
            _ => false,
        }
    }
}

// TRLC-LINKS: REQ-SIM-043
/// Map a core stop reason to a GDB stop.
pub fn stop_for(r: crate::cpu::StopReason) -> Option<Stop> {
    use crate::cpu::StopReason as R;
    match r {
        R::Breakpoint(_) => Some(Stop::SwBreak),
        R::Watchpoint(a) => Some(Stop::Watch(a)),
        R::Stepped | R::Halted(_) => Some(Stop::Step),
        R::Lockup => Some(Stop::Fault),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Config, FlatBus};
    use std::collections::VecDeque;

    struct Pipe {
        inp: VecDeque<u8>,
        out: Vec<u8>,
    }
    impl Read for Pipe {
        fn read(&mut self, b: &mut [u8]) -> io::Result<usize> {
            if self.inp.is_empty() {
                return Err(ErrorKind::WouldBlock.into());
            }
            let n = b.len().min(self.inp.len());
            for x in b.iter_mut().take(n) {
                *x = self.inp.pop_front().unwrap();
            }
            Ok(n)
        }
    }
    impl Write for Pipe {
        fn write(&mut self, b: &[u8]) -> io::Result<usize> {
            self.out.extend_from_slice(b);
            Ok(b.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
    fn pkt(s: &str) -> Vec<u8> {
        let sum: u8 = s.bytes().fold(0u8, |a, b| a.wrapping_add(b));
        format!("${s}#{sum:02x}").into_bytes()
    }

    type Board = (Cpu, FlatBus, GdbStub<Pipe>);

    /// An M4F at 0x100 (movs r0,#1; b .) behind a fresh stub.
    fn setup() -> Board {
        let mut bus = FlatBus::new(0, 0x1000);
        bus.write32(0, 0x800);
        bus.write32(4, 0x101);
        bus.load(0x100, &[0x01, 0x20, 0xfe, 0xe7]);
        let mut cpu = Cpu::new(Config::cortex_m4f(8, 3));
        cpu.reset(&mut bus);
        let st = GdbStub::new(Pipe {
            inp: VecDeque::new(),
            out: vec![],
        });
        (cpu, bus, st)
    }

    /// Feed packets, poll once; the action and everything the stub sent.
    fn exchange(b: &mut Board, pkts: &[&str]) -> (Action, String) {
        let (cpu, bus, st) = b;
        for p in pkts {
            st.io.inp.extend(pkt(p));
        }
        let a = st.poll(&mut CpuTarget { cpu, bus }).unwrap();
        let out = String::from_utf8_lossy(&std::mem::take(&mut st.io.out)).into_owned();
        (a, out)
    }

    // TRLC-LINKS: REQ-SIM-043
    #[test]
    fn query_and_registers() {
        let mut b = setup();
        let (a, out) = exchange(&mut b, &["qSupported:swbreak+", "pf", "P0=78563412"]);
        assert_eq!(a, Action::None);
        assert!(out.contains("qXfer:features:read+"));
        assert!(out.contains("$00010000#"), "pc 0x100 little-endian: {out}");
        assert_eq!(b.0.reg(0), 0x1234_5678);
    }

    // TRLC-LINKS: REQ-SIM-043
    #[test]
    fn memory_and_target_xml() {
        let mut b = setup();
        let (_, out) = exchange(&mut b, &["m100,4", "qXfer:features:read:target.xml:0,40"]);
        assert!(out.contains("$0120fee7#"), "memory");
        assert!(out.contains("$m<?xml"), "partial target.xml");
        assert!(target_xml(true).contains("org.gnu.gdb.arm.vfp"));
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Hex data with bytes that are not UTF-8 (or not ASCII) is a malformed packet: the stub
    /// answers with an error reply and leaves the target unchanged.
    #[test]
    fn non_utf8_hex_data_is_a_protocol_error() {
        let mut b = setup();
        let (cpu, bus, st) = &mut b;
        for body in [&b"M100,2:\xff\xfe\x41\x42"[..], b"P0=0\xff", b"G\xff0"] {
            st.io.inp.extend(b"$");
            st.io.inp.extend(body);
            st.io.inp.extend(b"#00");
        }
        st.poll(&mut CpuTarget { cpu, bus }).unwrap();
        let out = String::from_utf8_lossy(&std::mem::take(&mut st.io.out)).into_owned();
        assert_eq!(out, "+$E14#aa+$E01#a6+$E01#a6");
        assert_eq!(bus.read32(0x100), 0xe7fe_2001);
        assert_eq!(cpu.reg(0), 0);
    }

    // TRLC-LINKS: REQ-SIM-043
    /// qXfer offset+length overflow does not panic, and signed hex strings are rejected.
    #[test]
    fn xfer_overflow_and_signed_hex_do_not_panic() {
        let mut b = setup();
        let (_, out) = exchange(
            &mut b,
            &[
                "qXfer:features:read:target.xml:1,ffffffffffffffff",
                "P0=+1",
                "M100,1:+1",
            ],
        );
        assert!(out.contains("$l?xml"), "qXfer overflow reply: {out}");
        assert!(out.contains("+$E01#a6+$E14#aa"), "signed hex reply: {out}");
        assert_eq!(b.0.reg(0), 0);
        assert_eq!(b.1.read32(0x100), 0xe7fe_2001);
    }

    // TRLC-LINKS: REQ-SIM-043
    #[test]
    fn continue_stops_at_breakpoint() {
        let mut b = setup();
        exchange(&mut b, &["Z0,102,2"]);
        let (a, _) = exchange(&mut b, &["c"]);
        assert_eq!(a, Action::Continue);
        let (cpu, bus, _) = &mut b;
        cpu.step(bus, 100);
        assert_eq!(stop_for(cpu.stop_reason()), Some(Stop::SwBreak));
        assert_eq!(cpu.pc(), 0x102);
    }
}
