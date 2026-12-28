// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! ROM UART ISP command handler, high-level emulated from UM10470 §37.3-37.7 (UM10562 §38.3-38.7,
//! same protocol).
//!
//! The handler runs instead of the CPU while the part is in ISP mode. It drives the real UART0
//! model the way the ROM would: UART0 on P0.2/P0.3, 8N1, FIFOs on, auto-baud on the "?"
//! (§37.3.1.1), so host-side timing, FIFO depth and baud errors behave as on the wire.
//! Protocol: "?" → "Synchronized"; the host echoes it → "OK"; crystal frequency in kHz → "OK";
//! then commands (Table 735) with return codes (Table 751). Echo is on until "A 0" and echoes
//! every received character (§37.7.3). Lines end with CR and/or LF; extra CR/LF are ignored
//! (§37.3.2). Data is UU-encoded with a checksum every 20 lines (§37.3.2.3).
//!
//! Choices the manual leaves open are listed in `docs/open-questions.md` (lpc40xx).

use crate::diag::Diag;
use crate::flash::{code, Crp, Mem, RomIds, SRAM_BASE};
use crate::uart::Uart;
use sim_core::Ps;
use std::collections::VecDeque;

/// What the chip must do after an ISP step.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum IspAction {
    /// `G` command: run code at `addr` (Thumb), with the ROM's stack pointer.
    Go { addr: u32 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum State {
    AutoBaud,
    SyncString,
    SyncFreq,
    Command,
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct WriteRam {
    addr: u32,
    count: u32,
    done: u32,
    block: Vec<u8>,
    lines: u32,
    expect_sum: bool,
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct ReadMem {
    data: Vec<u8>,
    /// Offset of the block being sent / awaiting OK.
    pos: usize,
    block_len: usize,
    waiting: bool,
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Isp {
    state: State,
    echo: bool,
    unlocked: bool,
    line: Vec<u8>,
    out: VecDeque<u8>,
    /// Output is held until this time (flash operations in progress).
    hold_until: Ps,
    write: Option<WriteRam>,
    read: Option<ReadMem>,
    /// Baud change requested by `B`, applied once the response has left the UART.
    pending_baud: Option<(u32, u32)>,
    pub log: Vec<(Ps, String)>,
    /// PCLK of the ISP handler (IRC, PLL off: §37.7.8).
    pclk: u64,
}

/// What the ISP handler works on while it runs: the time, UART0, memory, diagnostics and the
/// identification values of the part.
#[derive(Debug)]
pub struct IspCtx<'a> {
    pub now: Ps,
    pub uart: &'a mut Uart,
    pub mem: &'a mut Mem,
    pub diag: &'a mut Diag,
    pub part_id: u32,
    pub ids: &'a RomIds,
}

/// RAM the ISP handler itself uses (§37.3.2.8).
const ISP_RAM: std::ops::Range<u32> = SRAM_BASE..SRAM_BASE + 0x200;

/// Command arity meaning "arguments are not looked at".
const ANY_ARGS: usize = usize::MAX;

/// A command: letter, number of numeric arguments, handler.
type IspCommand = (&'static str, usize, fn(&mut Isp, &mut IspCtx<'_>, &[u32]));

/// Commands other than G (Table 735).
const ISP_COMMANDS: [IspCommand; 13] = [
    ("U", 1, Isp::cmd_unlock),
    ("A", 1, Isp::cmd_echo),
    ("B", 2, Isp::cmd_baud),
    ("P", 2, Isp::cmd_prepare),
    ("E", 2, Isp::cmd_erase),
    ("W", 2, Isp::cmd_write),
    ("R", 2, Isp::cmd_read),
    ("C", 3, Isp::cmd_copy),
    ("I", 2, Isp::cmd_blank),
    ("J", ANY_ARGS, Isp::cmd_part_id),
    ("K", ANY_ARGS, Isp::cmd_boot_version),
    ("N", ANY_ARGS, Isp::cmd_serial),
    ("M", 3, Isp::cmd_compare),
];

impl WriteRam {
    // TRLC-LINKS: REQ-SIM-014
    /// Store the received block at the next RAM address (no more than the bytes still due).
    fn store(&mut self, mem: &mut Mem) {
        let addr = self.addr + self.done;
        let n = (self.block.len() as u32).min(self.count - self.done);
        if let Some(dst) = mem.ram_mut(addr, n) {
            dst.copy_from_slice(&self.block[..n as usize]);
        }
        self.done += n;
    }
}

const ISP_PCLK: u64 = 12_000_000;

impl Isp {
    // TRLC-LINKS: REQ-SIM-014
    /// Enter ISP: configure UART0 the way the ROM does and start auto-baud.
    pub fn enter(now: Ps, uart: &mut Uart, diag: &mut Diag) -> Self {
        let mut d = Diag::new();
        d.echo = false;
        uart.reset(now);
        uart.set_pclk(ISP_PCLK);
        uart.write((now, &mut d), (0x0C, 4), 0x03); // 8N1
        uart.write((now, &mut d), (0x08, 4), 0x07); // FIFOs on and cleared
        diag.trace(now, "ISP: waiting for '?' on UART0 (auto-baud)");
        Isp {
            state: State::AutoBaud,
            echo: true,
            unlocked: false,
            line: Vec::new(),
            out: VecDeque::new(),
            hold_until: 0,
            write: None,
            read: None,
            pending_baud: None,
            log: Vec::new(),
            pclk: ISP_PCLK,
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Waiting for the auto-baud character: the chip hands frames to [`Isp::sync_frame`]
    /// instead of UART0.
    pub fn wants_autobaud(&self) -> bool {
        self.state == State::AutoBaud
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Auto-baud on one received frame: measure its bit time, program UART0 with the closest
    /// divider (DLL/DLM and the fractional divider, §18.6.11.1 algorithm), and accept '?'.
    pub fn sync_frame(
        &mut self,
        now: Ps,
        f: &crate::uart::WireFrame,
        (uart, diag): (&mut Uart, &mut Diag),
    ) {
        let baud = 1e12 / f.bit_ps();
        let (dl, div, mul) = best_divider(self.pclk, baud);
        let mut q = quiet();
        uart.write((now, &mut q), (0x0C, 4), 0x83);
        uart.write((now, &mut q), (0x00, 4), dl & 0xFF);
        uart.write((now, &mut q), (0x04, 4), dl >> 8);
        uart.write((now, &mut q), (0x0C, 4), 0x03);
        uart.write((now, &mut q), (0x28, 4), (mul << 4) | div);
        if f.data(8) == b'?' {
            self.state = State::SyncString;
            self.log.push((now, "?".into()));
            diag.trace(
                now,
                format!(
                    "ISP: synchronised, host {baud:.0} Bd, UART0 {:.0} Bd",
                    uart.baud()
                ),
            );
            self.say("Synchronized");
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    fn say(&mut self, s: &str) {
        self.out.extend(s.as_bytes());
        self.out.extend(b"\r\n");
    }

    // TRLC-LINKS: REQ-SIM-014
    fn code(&mut self, c: u32) {
        self.say(&c.to_string());
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Next time the handler needs to run by itself: held output becoming free. (Received
    /// characters and transmit FIFO room are UART0 events, after which the chip polls.)
    pub fn next_event(&self, now: Ps) -> Option<Ps> {
        if !self.out.is_empty() && self.hold_until > now {
            Some(self.hold_until)
        } else {
            None
        }
    }

    /// Run the handler at `cx.now`: consume received characters, refill the transmit FIFO.
    // TRLC-LINKS: REQ-SIM-014
    pub fn poll(&mut self, mut cx: IspCtx) -> Option<IspAction> {
        let action = self.receive(&mut cx);
        if cx.now >= self.hold_until {
            self.transmit(&mut cx);
        }
        if self.out.is_empty() && cx.uart.tx_idle() {
            if let Some(b) = self.pending_baud.take() {
                self.set_baud(cx.now, cx.uart, b);
            }
        }
        action
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Consume the characters in UART0's receive FIFO; the last action requested wins.
    fn receive(&mut self, cx: &mut IspCtx) -> Option<IspAction> {
        let mut q = quiet();
        let mut action = None;
        while cx.uart.rx_fifo_len() > 0 {
            let lsr = cx.uart.read((cx.now, &mut q), (0x14, 4)).unwrap_or(0);
            let b = cx.uart.read((cx.now, &mut q), (0x00, 4)).unwrap_or(0) as u8;
            if lsr & 0x0E != 0 {
                cx.diag.info(cx.now, "isp.rxerr", format!(
                    "ISP: UART0 receive error (LSR {lsr:#x}) on byte {b:#04x}: baud or format mismatch"));
            }
            action = self.byte(cx, b).or(action);
        }
        action
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Move queued output into UART0's transmit FIFO while it has room.
    fn transmit(&mut self, cx: &mut IspCtx) {
        let mut q = quiet();
        while !self.out.is_empty() && cx.uart.tx_room() > 0 {
            let b = self.out.pop_front().unwrap();
            cx.uart.write((cx.now, &mut q), (0x00, 4), b as u32);
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    fn set_baud(&mut self, now: Ps, uart: &mut Uart, (baud, stop): (u32, u32)) {
        let mut q = quiet();
        let dl = ((self.pclk as f64 / (16.0 * baud as f64)).round() as u32).max(1);
        let stop_bits = if stop == 2 { 4 } else { 0 };
        uart.write((now, &mut q), (0x0C, 4), 0x83 | stop_bits);
        uart.write((now, &mut q), (0x00, 4), dl & 0xFF);
        uart.write((now, &mut q), (0x04, 4), dl >> 8);
        uart.write((now, &mut q), (0x0C, 4), 0x03 | stop_bits);
    }

    // TRLC-LINKS: REQ-SIM-014
    fn byte(&mut self, cx: &mut IspCtx, b: u8) -> Option<IspAction> {
        if self.state == State::AutoBaud {
            return None;
        }
        if b == 0x1B {
            // ESC aborts the command in progress (§37.3.2.5)
            self.line.clear();
            self.write = None;
            self.read = None;
            return None;
        }
        if self.echo {
            self.out.push_back(b);
        }
        if b == b'\r' || b == b'\n' {
            return self.end_line(cx);
        }
        if self.line.len() < 256 {
            self.line.push(b);
        }
        None
    }

    // TRLC-LINKS: REQ-SIM-014
    /// CR or LF: hand a non-empty line to the handler (extra CR/LF are ignored).
    fn end_line(&mut self, cx: &mut IspCtx) -> Option<IspAction> {
        if self.line.is_empty() {
            return None;
        }
        let l = String::from_utf8_lossy(&self.line).into_owned();
        self.line.clear();
        self.handle_line(cx, &l)
    }

    // TRLC-LINKS: REQ-SIM-014
    fn handle_line(&mut self, cx: &mut IspCtx, l: &str) -> Option<IspAction> {
        self.log.push((cx.now, l.to_string()));
        match self.state {
            State::AutoBaud => None,
            State::SyncString => {
                self.sync_string(l);
                None
            }
            State::SyncFreq => {
                self.sync_freq(cx, l);
                None
            }
            State::Command => self.command_line(cx, l),
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// The host echoes "Synchronized"; anything else restarts auto-baud (§37.3.1.1).
    fn sync_string(&mut self, l: &str) {
        if l == "Synchronized" {
            self.state = State::SyncFreq;
            self.say("OK");
        } else {
            // verification failed: wait for a new sync character (§37.3.1.1)
            self.state = State::AutoBaud;
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// The crystal frequency in kHz completes synchronisation.
    fn sync_freq(&mut self, cx: &mut IspCtx, l: &str) {
        if l.trim().parse::<u32>().is_ok() {
            self.state = State::Command;
            self.say("OK");
            cx.diag.trace(
                cx.now,
                format!("ISP: crystal {} kHz, command handler ready", l.trim()),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// A line in command state: data of a W command, an acknowledge of R data, or a command.
    fn command_line(&mut self, cx: &mut IspCtx, l: &str) -> Option<IspAction> {
        if self.write.is_some() {
            self.write_line(cx, l);
            return None;
        }
        if self.read.is_some() {
            self.read_ack(l);
            return None;
        }
        self.command(cx, l)
    }

    // TRLC-LINKS: REQ-SIM-014
    /// One command line (Table 735): G is handled apart, the others through `ISP_COMMANDS`.
    fn command(&mut self, cx: &mut IspCtx, l: &str) -> Option<IspAction> {
        let mut it = l.split_whitespace();
        let c = it.next()?;
        let args: Vec<&str> = it.collect();
        cx.diag.trace(cx.now, format!("ISP command: {l}"));
        if c == "G" {
            return self.cmd_go(cx, &args);
        }
        let Some(&(_, arity, run)) = ISP_COMMANDS.iter().find(|e| e.0 == c) else {
            self.code(code::INVALID_COMMAND);
            return None;
        };
        match numbers(&args, arity) {
            Some(v) => run(self, cx, &v),
            None => self.code(code::PARAM_ERROR),
        }
        None
    }

    // TRLC-LINKS: REQ-SIM-014
    /// U: unlock with code 23130.
    fn cmd_unlock(&mut self, _cx: &mut IspCtx, v: &[u32]) {
        if v[0] == 23130 {
            self.unlocked = true;
            self.code(code::CMD_SUCCESS);
        } else {
            self.code(code::INVALID_CODE);
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// A: echo on (1) or off (0).
    fn cmd_echo(&mut self, _cx: &mut IspCtx, v: &[u32]) {
        if v[0] <= 1 {
            self.echo = v[0] == 1;
            self.code(code::CMD_SUCCESS);
        } else {
            self.code(code::PARAM_ERROR);
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// B: baud rate and stop bits, applied once the response has been sent.
    fn cmd_baud(&mut self, _cx: &mut IspCtx, v: &[u32]) {
        if ![9600, 19200, 38400, 57600, 115200].contains(&v[0]) {
            self.code(code::INVALID_BAUD_RATE);
        } else if v[1] != 1 && v[1] != 2 {
            self.code(code::INVALID_STOP_BIT);
        } else {
            self.code(code::CMD_SUCCESS);
            self.pending_baud = Some((v[0], v[1]));
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// P: prepare sectors for write.
    fn cmd_prepare(&mut self, cx: &mut IspCtx, v: &[u32]) {
        let r = cx.mem.prepare(v[0], v[1]);
        self.code(r);
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// E: erase sectors (unlocked; code read protection limits it to the whole flash).
    fn cmd_erase(&mut self, cx: &mut IspCtx, v: &[u32]) {
        if !self.unlocked {
            self.code(code::CMD_LOCKED);
        } else if erase_protected(cx.mem.crp, (v[0], v[1]), cx.mem.sectors()) {
            self.code(code::CODE_READ_PROTECTION_ENABLED);
        } else {
            let (r, d) = cx.mem.erase(v[0], v[1]);
            self.hold_until = cx.now + d;
            self.code(r);
            if r == code::CMD_SUCCESS {
                cx.diag
                    .trace(cx.now, format!("ISP: erased sectors {}-{}", v[0], v[1]));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// W: write UU-encoded data to RAM.
    fn cmd_write(&mut self, cx: &mut IspCtx, v: &[u32]) {
        let (addr, count) = (v[0], v[1]);
        if let Some(e) = write_ram_error(cx.mem, (addr, count)) {
            self.code(e);
            return;
        }
        if ISP_RAM.contains(&addr) && addr + count > SRAM_BASE + 0x118 {
            cx.diag.warn(cx.now, "isp.ram", format!(
                "ISP W to {addr:#x}+{count}: 0x1000_0118-0x1000_01FF is used by the ISP handler (§37.3.2.8)"));
        }
        self.code(code::CMD_SUCCESS);
        if count > 0 {
            self.write = Some(WriteRam {
                addr,
                count,
                done: 0,
                block: Vec::new(),
                lines: 0,
                expect_sum: false,
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// R: read memory, sent UU-encoded in blocks.
    fn cmd_read(&mut self, cx: &mut IspCtx, v: &[u32]) {
        let (addr, count) = (v[0], v[1]);
        let e = if cx.mem.crp != Crp::None {
            code::CODE_READ_PROTECTION_ENABLED
        } else if addr & 3 != 0 {
            code::ADDR_ERROR
        } else if count & 3 != 0 {
            code::COUNT_ERROR
        } else if let Some(s) = cx.mem.slice(addr, count) {
            let data = s.to_vec();
            self.code(code::CMD_SUCCESS);
            self.read = Some(ReadMem {
                data,
                pos: 0,
                block_len: 0,
                waiting: false,
            });
            self.send_read_block();
            return;
        } else {
            code::ADDR_NOT_MAPPED
        };
        self.code(e);
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// C: copy RAM to flash.
    fn cmd_copy(&mut self, cx: &mut IspCtx, v: &[u32]) {
        let (dst, src, cnt) = (v[0], v[1], v[2]);
        let crp = cx.mem.crp;
        if !self.unlocked {
            self.code(code::CMD_LOCKED);
        } else if matches!(crp, Crp::Crp2 | Crp::Crp3) || (crp == Crp::Crp1 && dst < 0x1000) {
            self.code(code::CODE_READ_PROTECTION_ENABLED);
        } else {
            let (r, d) = cx.mem.copy_ram_to_flash(dst, src, cnt);
            self.hold_until = cx.now + d;
            self.code(r);
            if r == code::CMD_SUCCESS {
                cx.diag
                    .trace(cx.now, format!("ISP: programmed {cnt} bytes at {dst:#x}"));
                cx.mem.check_crp(cx.now, cx.diag);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// G addr T: run code at `addr` in Thumb mode.
    fn cmd_go(&mut self, cx: &mut IspCtx, args: &[&str]) -> Option<IspAction> {
        let addr = args.first().and_then(|a| a.parse::<u32>().ok());
        let (Some(a), Some("T"), 2) = (addr, args.get(1).copied(), args.len()) else {
            self.code(code::PARAM_ERROR);
            return None;
        };
        if let Some(e) = self.go_error(cx.mem, a) {
            self.code(e);
            return None;
        }
        self.code(code::CMD_SUCCESS);
        Some(IspAction::Go { addr: a })
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// The first failing check of G, in the order the ROM applies them.
    fn go_error(&self, mem: &Mem, a: u32) -> Option<u32> {
        if !self.unlocked {
            return Some(code::CMD_LOCKED);
        }
        if mem.crp != Crp::None {
            return Some(code::CODE_READ_PROTECTION_ENABLED);
        }
        if a & 3 != 0 {
            return Some(code::ADDR_ERROR);
        }
        if !(mem.is_flash(a, 4) || mem.is_ram(a, 4)) {
            return Some(code::ADDR_NOT_MAPPED);
        }
        None
    }

    // TRLC-LINKS: REQ-SIM-014
    /// I: blank check sectors.
    fn cmd_blank(&mut self, cx: &mut IspCtx, v: &[u32]) {
        let (r, off, w) = cx.mem.blank_check(v[0], v[1]);
        self.code(r);
        if r == code::SECTOR_NOT_BLANK {
            self.say(&off.to_string());
            self.say(&w.to_string());
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// J: read part identification.
    fn cmd_part_id(&mut self, cx: &mut IspCtx, _v: &[u32]) {
        self.code(code::CMD_SUCCESS);
        self.say(&cx.part_id.to_string());
    }

    // TRLC-LINKS: REQ-SIM-014
    /// K: read boot code version.
    fn cmd_boot_version(&mut self, cx: &mut IspCtx, _v: &[u32]) {
        self.code(code::CMD_SUCCESS);
        self.say(&cx.ids.boot_version.0.to_string());
        self.say(&cx.ids.boot_version.1.to_string());
    }

    // TRLC-LINKS: REQ-SIM-014
    /// N: read device serial number.
    fn cmd_serial(&mut self, cx: &mut IspCtx, _v: &[u32]) {
        self.code(code::CMD_SUCCESS);
        for w in cx.ids.serial {
            self.say(&w.to_string());
        }
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// M: compare memory.
    fn cmd_compare(&mut self, cx: &mut IspCtx, v: &[u32]) {
        if cx.mem.crp != Crp::None {
            self.code(code::CODE_READ_PROTECTION_ENABLED);
            return;
        }
        let (r, off) = cx.mem.compare(v[0], v[1], v[2]);
        self.code(r);
        if r == code::COMPARE_ERROR {
            self.say(&off.to_string());
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    fn write_line(&mut self, cx: &mut IspCtx, l: &str) {
        let w = self.write.as_mut().unwrap();
        if w.expect_sum {
            self.write_checksum(cx, l);
            return;
        }
        w.block.extend(uu_decode(l));
        w.lines += 1;
        if w.lines == 20 || w.done + w.block.len() as u32 >= w.count {
            w.expect_sum = true;
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// The checksum line after a W block: store the block (OK) or ask for it again (RESEND).
    fn write_checksum(&mut self, cx: &mut IspCtx, l: &str) {
        let w = self.write.as_mut().unwrap();
        let sum: u32 = w.block.iter().map(|&b| b as u32).sum();
        let ok = l.trim().parse::<u32>().ok() == Some(sum);
        if ok {
            w.store(cx.mem);
        } else {
            cx.diag
                .info(cx.now, "isp.resend", "ISP: checksum mismatch, RESEND");
        }
        w.block.clear();
        w.lines = 0;
        w.expect_sum = false;
        let finished = w.done >= w.count;
        self.say(if ok { "OK" } else { "RESEND" });
        if finished {
            self.write = None;
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    fn send_read_block(&mut self) {
        let r = self.read.as_mut().unwrap();
        let mut lines = Vec::new();
        let mut pos = r.pos;
        let mut sum = 0u32;
        for _ in 0..20 {
            if pos >= r.data.len() {
                break;
            }
            let end = (pos + 45).min(r.data.len());
            sum += r.data[pos..end].iter().map(|&b| b as u32).sum::<u32>();
            lines.push(uu_encode(&r.data[pos..end]));
            pos = end;
        }
        r.block_len = pos - r.pos;
        r.waiting = true;
        for l in lines {
            self.say(&l);
        }
        self.say(&sum.to_string());
    }

    // TRLC-LINKS: REQ-SIM-014
    fn read_ack(&mut self, l: &str) {
        let r = self.read.as_mut().unwrap();
        match l.trim() {
            "OK" => {
                r.pos += r.block_len;
                if r.pos >= r.data.len() {
                    self.read = None;
                } else {
                    self.send_read_block();
                }
            }
            "RESEND" => self.send_read_block(),
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Stack pointer the ROM hands to code started with `G` (stack at RAM top − 32, §37.3.2.8).
    pub fn go_sp(mem: &Mem) -> u32 {
        SRAM_BASE + mem.sram.len() as u32 - 32
    }
}

// TRLC-LINKS: REQ-SIM-014
/// Divider (DL, DIVADDVAL, MULVAL) giving the baud rate closest to `baud` at `pclk`
/// (search over Table 401's MULVAL/DIVADDVAL pairs and DL).
pub fn best_divider(pclk: u64, baud: f64) -> (u32, u32, u32) {
    let mut best = (1u32, 0u32, 1u32, f64::MAX);
    let pairs = (1..=15u32).flat_map(|mul| (0..mul).map(move |div| (mul, div)));
    for (mul, div) in pairs {
        let Some((dl, err)) = divider_fit(pclk, baud, (mul, div)) else {
            continue;
        };
        if err < best.3 - 1e-9 {
            best = (dl, div, mul, err);
        }
    }
    (best.0, best.1, best.2)
}

// TRLC-LINKS: REQ-SIM-014
/// (DL, baud error) for one MULVAL/DIVADDVAL pair; None where the fractional divider needs
/// DL > 2 and does not get it.
fn divider_fit(pclk: u64, baud: f64, (mul, div): (u32, u32)) -> Option<(u32, f64)> {
    let fr = 1.0 + div as f64 / mul as f64;
    let dl = (pclk as f64 / (16.0 * baud * fr))
        .round()
        .clamp(1.0, 65535.0) as u32;
    if div > 0 && dl <= 2 {
        return None;
    }
    let got = pclk as f64 / (16.0 * dl as f64 * fr);
    Some((dl, (got - baud).abs()))
}

// TRLC-LINKS: REQ-SIM-014
/// Diagnostics sink for the ROM's own UART0 register accesses (not reported).
fn quiet() -> Diag {
    let mut d = Diag::new();
    d.echo = false;
    d
}

// TRLC-LINKS: REQ-SIM-014
/// The numeric arguments of a command when there are exactly `arity` of them
/// (`ANY_ARGS`: arguments are not looked at).
fn numbers(args: &[&str], arity: usize) -> Option<Vec<u32>> {
    if arity == ANY_ARGS {
        return Some(Vec::new());
    }
    let v: Vec<u32> = args
        .iter()
        .map(|a| a.parse::<u32>().ok())
        .collect::<Option<_>>()?;
    (v.len() == arity).then_some(v)
}

// TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
/// E under code read protection: CRP3 refuses, CRP1/CRP2 allow only the whole flash, and CRP1
/// also any range not containing sector 0.
fn erase_protected(crp: Crp, (s0, s1): (u32, u32), sectors: u32) -> bool {
    match crp {
        Crp::None => false,
        Crp::Crp3 => true,
        _ => {
            let whole = s0 == 0 && s1 == sectors - 1;
            !whole && (crp == Crp::Crp2 || s0 == 0)
        }
    }
}

// TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
/// The first failing check of W, in the order the ROM applies them.
fn write_ram_error(mem: &Mem, (addr, count): (u32, u32)) -> Option<u32> {
    if matches!(mem.crp, Crp::Crp2 | Crp::Crp3) {
        return Some(code::CODE_READ_PROTECTION_ENABLED);
    }
    if addr & 3 != 0 {
        return Some(code::ADDR_ERROR);
    }
    if count & 3 != 0 {
        return Some(code::COUNT_ERROR);
    }
    if !mem.is_ram(addr, count) {
        return Some(code::ADDR_NOT_MAPPED);
    }
    if mem.crp == Crp::Crp1 && ISP_RAM.contains(&addr) {
        return Some(code::CODE_READ_PROTECTION_ENABLED);
    }
    None
}

// TRLC-LINKS: REQ-SIM-014
/// UU-decode one line (length character, then 4 characters per 3 bytes; '`' = 0).
pub fn uu_decode(line: &str) -> Vec<u8> {
    let b = line.as_bytes();
    if b.is_empty() {
        return Vec::new();
    }
    let val = |c: u8| (c.wrapping_sub(0x20)) & 0x3F;
    let n = val(b[0]) as usize;
    let mut out = Vec::with_capacity(n + 2);
    for g in b[1..].chunks(4) {
        let mut q = [0u8; 4];
        for (i, c) in g.iter().enumerate() {
            q[i] = val(*c);
        }
        let v = (q[0] as u32) << 18 | (q[1] as u32) << 12 | (q[2] as u32) << 6 | q[3] as u32;
        out.extend_from_slice(&[(v >> 16) as u8, (v >> 8) as u8, v as u8]);
    }
    out.truncate(n);
    out
}

// TRLC-LINKS: REQ-SIM-014
/// UU-encode up to 45 bytes; value 0 is sent as '`' (spec 06 §2.4, UM10470 §37.3.2.3).
pub fn uu_encode(data: &[u8]) -> String {
    let enc = |v: u8| if v == 0 { b'`' } else { v + 0x20 };
    let mut s = vec![enc(data.len() as u8)];
    for g in data.chunks(3) {
        let mut x = [0u8; 3];
        x[..g.len()].copy_from_slice(g);
        let v = (x[0] as u32) << 16 | (x[1] as u32) << 8 | x[2] as u32;
        for k in (0..4).rev() {
            s.push(enc(((v >> (6 * k)) & 0x3F) as u8));
        }
    }
    String::from_utf8(s).unwrap()
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-014
    #[test]
    fn uu_round_trip() {
        let data: Vec<u8> = (0..45u8).map(|i| i.wrapping_mul(37)).collect();
        let l = uu_encode(&data);
        assert!(l.len() <= 61);
        assert_eq!(uu_decode(&l), data);
        assert_eq!(uu_decode(&uu_encode(&[0, 0, 0, 0])), vec![0, 0, 0, 0]);
        assert_eq!(uu_encode(b"Cat"), "#0V%T");
    }
}
