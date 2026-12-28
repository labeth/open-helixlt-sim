// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! SPI Flash Interface (UM10503 ch. 23): command mode and memory mode, at transaction level
//! through `sim_core::serial_flash::SerialFlash`.
//!
//! Command mode: writing CMD frames one transaction (opcode / 1-4 address bytes / INTLEN
//! intermediate bytes / DATALEN data bytes, Table 445); input data is read from the flash at
//! once and handed out through DATA, output data is collected from DATA writes and sent when
//! DATALEN bytes are present. POLL repeats a status read until the selected bit has the wanted
//! value. STAT.CMD stays 1 for the frame time at the serial clock (CLK_SPIFI); its end raises
//! INTRQ (interrupt if CTRL.INTEN). Memory mode: after MCMD is written (STAT.MCINIT), reads of
//! the 0x1400_0000 / 0x8000_0000 windows are flash reads framed by MCMD.
//! Not modelled: memory-mode timing and cache, DMA requests, the TIMEOUT/CSHIGH timing.

use crate::bus::{lane_merge, lane_read, Access, BusError, Peripheral};
use crate::diag::Diag;
use crate::ext::{FlashData, FlashXfer, SerialFlash};
use sim_core::{Ps, PS_PER_S, PS_PER_US};
use std::collections::VecDeque;

// TRLC-LINKS: REQ-SIM-008
/// SPIFI memory windows (UM10503 Table 4): 128 MB at 0x8000_0000, the first 64 MB again at
/// 0x1400_0000.
pub fn window_offset(addr: u32) -> Option<u32> {
    match addr {
        0x1400_0000..=0x17FF_FFFF => Some(addr - 0x1400_0000),
        0x8000_0000..=0x87FF_FFFF => Some(addr - 0x8000_0000),
        _ => None,
    }
}

/// Framing of one transaction: opcode, address, lanes (opcode, address/intermediate, data),
/// intermediate bytes.
type Framing = (Option<u8>, Option<(u32, u8)>, u8, u8, u8, Option<(u32, u8)>);

// TRLC-LINKS: REQ-SIM-008
/// Lanes of (opcode, address/intermediate, data) for CMD.FIELDFORM (Table 445).
fn frame_lanes(ff: u32, multi: u8) -> (u8, u8, u8) {
    match ff {
        0 => (1, 1, 1),
        1 => (1, 1, multi),
        2 => (1, multi, multi),
        _ => (multi, multi, multi),
    }
}

// TRLC-LINKS: REQ-SIM-008
/// Opcode and number of address bytes for CMD.FRAMEFORM (Table 445).
fn frame_opcode(c: u32) -> (Option<u8>, u8) {
    let opcode = (c >> 24) as u8;
    match (c >> 21) & 7 {
        k @ 1..=5 => (Some(opcode), (k - 1) as u8),
        k @ 6..=7 => (None, (k - 3) as u8),
        _ => (Some(opcode), 0),
    }
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Pending {
    None,
    /// Command written, to be executed at `at`.
    Start {
        at: Ps,
    },
    /// Output command waiting for DATALEN bytes from DATA writes.
    Collect,
    /// POLL: next status read at `at`.
    Poll {
        at: Ps,
    },
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Spifi {
    ctrl: u32,
    cmd: u32,
    addr: u32,
    idata: u32,
    climit: u32,
    mcmd: u32,
    mcinit: bool,
    cmd_busy_until: Option<Ps>,
    intrq: bool,
    rx: VecDeque<u8>,
    tx: Vec<u8>,
    pending: Pending,
    clk_hz: Option<u64>,
    diag: Diag,
}

impl Spifi {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(diag: Diag) -> Self {
        Spifi {
            ctrl: 0x400F_FFFF,
            cmd: 0,
            addr: 0,
            idata: 0,
            climit: 0x0800_0000,
            mcmd: 0,
            mcinit: false,
            cmd_busy_until: None,
            intrq: false,
            rx: VecDeque::new(),
            tx: vec![],
            pending: Pending::None,
            clk_hz: None,
            diag,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self) {
        let (c, d) = (self.clk_hz, self.diag.clone());
        *self = Spifi::new(d);
        self.clk_hz = c;
    }
    // TRLC-LINKS: REQ-SIM-012
    /// SPIFI serial clock source: CLK_SPIFI (BASE_SPIFI_CLK).
    pub fn set_clock(&mut self, hz: Option<u64>) {
        self.clk_hz = hz;
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn in_memory_mode(&self) -> bool {
        self.mcinit
    }
    // TRLC-LINKS: REQ-SIM-014
    /// Program memory mode directly (boot ROM HLE).
    pub fn preset_memory_mode(&mut self, mcmd: u32, idata: u32) {
        self.mcmd = mcmd;
        self.idata = idata;
        self.mcinit = true;
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        self.intrq && self.ctrl & (1 << 22) != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    fn lanes(&self) -> u8 {
        if self.ctrl & (1 << 28) != 0 {
            2
        } else {
            4
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Build the transaction framing of a CMD/MCMD word.
    fn frame(&self, c: u32, addr: u32) -> Framing {
        let (op_l, rest_l, data_l) = frame_lanes((c >> 19) & 3, self.lanes());
        let (op, nab) = frame_opcode(c);
        let addr = (nab > 0).then_some((addr, nab));
        let ilen = ((c >> 16) & 7) as u8;
        let inter = (ilen > 0).then_some((self.idata, ilen));
        (op, addr, op_l, rest_l, data_l, inter)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Serial clocks of a frame.
    fn frame_clocks(&self, c: u32, data_bytes: u32) -> u64 {
        let (op, addr, op_l, rest_l, data_l, inter) = self.frame(c, 0);
        let mut n = 0u64;
        if op.is_some() {
            n += 8 / op_l as u64;
        }
        if let Some((_, k)) = addr {
            n += 8 * k as u64 / rest_l as u64;
        }
        if let Some((_, k)) = inter {
            n += 8 * k as u64 / rest_l as u64;
        }
        n + 8 * data_bytes as u64 / data_l as u64
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn sck_ps(&self) -> Ps {
        self.clk_hz.map_or(PS_PER_US, |f| PS_PER_S.div_ceil(f))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn transfer(
        &self,
        flash: &mut dyn SerialFlash,
        (at, c, addr): (Ps, u32, u32),
        data: FlashData<'_>,
    ) {
        let (opcode, addr, op_l, rest_l, data_l, inter) = self.frame(c, addr);
        let dummy = 0;
        flash.transfer(
            at,
            FlashXfer {
                opcode,
                opcode_lanes: op_l,
                addr,
                addr_lanes: rest_l,
                intermediate: inter,
                dummy_cycles: dummy,
                data_lanes: data_l,
                data,
            },
        );
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Memory-mode read of `buf.len()` bytes at window offset `off`.
    pub fn mem_read(
        &mut self,
        (now, off): (Ps, u32),
        buf: &mut [u8],
        flash: Option<&mut dyn SerialFlash>,
    ) -> Result<(), BusError> {
        if !self.mcinit {
            self.diag.misuse(
                now,
                "SPIFI",
                format!("flash window read at offset {off:#x} without memory mode"),
            );
            return Err(BusError {
                addr: 0x8000_0000 + off,
            });
        }
        let Some(f) = flash else {
            buf.fill(0xFF);
            return Ok(());
        };
        let c = self.mcmd;
        self.transfer(f, (now, c, off), FlashData::Read(buf));
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub fn next_event(&self) -> Option<Ps> {
        let mut t = self.cmd_busy_until;
        let p = match self.pending {
            Pending::Start { at } | Pending::Poll { at } => Some(at),
            _ => None,
        };
        if let Some(p) = p {
            t = Some(t.map_or(p, |t| t.min(p)));
        }
        t
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub fn advance<'f>(&mut self, now: Ps, mut flash: Option<&mut (dyn SerialFlash + 'f)>) {
        for _ in 0..10_000 {
            let ran = self.run_pending(now, flash.as_deref_mut());
            let ended = self.end_command(now);
            if !(ran || ended) {
                break;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Run a due command start or POLL status read; true if one ran.
    fn run_pending<'f>(&mut self, now: Ps, flash: Option<&mut (dyn SerialFlash + 'f)>) -> bool {
        match self.pending {
            Pending::Start { at } if at <= now => self.execute(at, flash),
            Pending::Poll { at } if at <= now => self.poll(at, flash),
            _ => return false,
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The command frame time is over: CS deasserted after CMD raises INTRQ (Table 451).
    fn end_command(&mut self, now: Ps) -> bool {
        let done =
            self.cmd_busy_until.is_some_and(|t| t <= now) && matches!(self.pending, Pending::None);
        if done {
            self.cmd_busy_until = None;
            self.intrq = true;
        }
        done
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A command is in progress (STAT.CMD).
    fn busy(&self) -> bool {
        self.cmd_busy_until.is_some() || !matches!(self.pending, Pending::None)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn execute<'f>(&mut self, at: Ps, flash: Option<&mut (dyn SerialFlash + 'f)>) {
        let c = self.cmd;
        let len = c & 0x3FFF;
        self.pending = Pending::None;
        if c & (1 << 14) != 0 {
            self.pending = Pending::Poll { at };
            self.poll(at, flash);
            return;
        }
        let end = at + self.frame_clocks(c, len) * self.sck_ps();
        match flash {
            Some(f) => self.exchange(at, f),
            None => {
                if c & (1 << 15) == 0 {
                    self.rx.extend(std::iter::repeat_n(0xFF, len as usize));
                }
                self.tx.clear();
            }
        }
        self.cmd_busy_until = Some(end);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The CMD transaction with the flash: input data into the RX FIFO, or the collected
    /// output data out.
    fn exchange(&mut self, at: Ps, f: &mut dyn SerialFlash) {
        let c = self.cmd;
        let len = (c & 0x3FFF) as usize;
        let x = (at, c, self.addr);
        if c & (1 << 15) != 0 {
            let data = std::mem::take(&mut self.tx);
            let d = if len > 0 {
                FlashData::Write(&data)
            } else {
                FlashData::None
            };
            self.transfer(f, x, d);
            return;
        }
        let mut buf = vec![0u8; len];
        let d = if len > 0 {
            FlashData::Read(&mut buf)
        } else {
            FlashData::None
        };
        self.transfer(f, x, d);
        self.rx.extend(buf);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn poll<'f>(&mut self, at: Ps, flash: Option<&mut (dyn SerialFlash + 'f)>) {
        let c = self.cmd;
        let bit = c & 7;
        let want = c & 8 != 0;
        let mut b = [0xFFu8];
        if let Some(f) = flash {
            self.transfer(f, (at, c, self.addr), FlashData::Read(&mut b));
        }
        if ((b[0] >> bit) & 1 != 0) == want {
            self.rx.clear();
            self.rx.push_back(b[0]);
            self.pending = Pending::None;
            self.cmd_busy_until = Some(at + self.frame_clocks(c, 1) * self.sck_ps());
        } else {
            // Next status byte one byte time later.
            self.pending = Pending::Poll {
                at: at + 8 * self.sck_ps(),
            };
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DATA read: 1, 2 or 4 bytes from the FIFO per access width (Table 449).
    fn read_data(&mut self, size: u8) -> u32 {
        let mut v = 0u32;
        for i in 0..size as u32 {
            v |= (self.rx.pop_front().unwrap_or(0) as u32) << (8 * i);
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    /// STAT (Table 451): MCINIT, CMD, INTRQ, version.
    fn stat(&mut self) -> u32 {
        (self.mcinit as u32) | (self.busy() as u32) << 1 | (self.intrq as u32) << 5 | 0x0200_0000
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write_ctrl(&mut self, now: Ps, os: (u32, u8), value: u32) {
        self.ctrl = lane_merge(self.ctrl, os, value);
        if self.ctrl & (1 << 31) != 0 {
            self.diag.unimpl(now, "SPIFI", "DMA requests not modelled");
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// CMD write: starts a command (output commands first collect DATALEN bytes).
    fn write_cmd(&mut self, now: Ps, value: u32) {
        if self.busy() {
            self.diag
                .misuse(now, "SPIFI", "CMD written while a command is in progress");
        }
        self.cmd = value;
        self.mcinit = false;
        self.rx.clear();
        self.tx.clear();
        let dout = value & (1 << 15) != 0;
        self.pending = if dout && value & 0x3FFF != 0 {
            Pending::Collect
        } else {
            Pending::Start { at: now }
        };
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DATA write: output bytes; the command starts once DATALEN bytes are present.
    fn write_data(&mut self, now: Ps, (_, size): (u32, u8), value: u32) {
        for i in 0..size as u32 {
            self.tx.push((value >> (8 * i)) as u8);
        }
        if matches!(self.pending, Pending::Collect) && self.tx.len() >= (self.cmd & 0x3FFF) as usize
        {
            self.pending = Pending::Start { at: now };
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// MCMD write: enter memory mode; ignored while a command is in progress (§23.6.7).
    fn write_mcmd(&mut self, now: Ps, value: u32) {
        if self.busy() {
            self.diag.misuse(
                now,
                "SPIFI",
                "MCMD written while a command is in progress: ignored",
            );
            return;
        }
        self.mcmd = value;
        self.mcinit = true;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// STAT write: RESET aborts everything; INTRQ is write-1-to-clear.
    fn write_stat(&mut self, value: u32) {
        if value & (1 << 4) != 0 {
            self.mcinit = false;
            self.pending = Pending::None;
            self.cmd_busy_until = None;
            self.rx.clear();
            self.tx.clear();
        }
        if value & (1 << 5) != 0 {
            self.intrq = false;
        }
    }
}

type ReadReg = (u32, fn(&mut Spifi) -> u32);
type WriteReg = (u32, fn(&mut Spifi, Ps, (u32, u8), u32));

/// Registers read through the byte lanes (DATA is read separately).
const READ_REGS: [ReadReg; 7] = [
    (0x00, |s| s.ctrl),
    (0x04, |s| s.cmd),
    (0x08, |s| s.addr),
    (0x0C, |s| s.idata),
    (0x10, |s| s.climit),
    (0x18, |s| s.mcmd),
    (0x1C, Spifi::stat),
];

/// Writable registers (Tables 444-451).
const WRITE_REGS: [WriteReg; 8] = [
    (0x00, Spifi::write_ctrl),
    (0x04, |s, now, _, v| s.write_cmd(now, v)),
    (0x08, |s, _, os, v| s.addr = lane_merge(s.addr, os, v)),
    (0x0C, |s, _, os, v| s.idata = lane_merge(s.idata, os, v)),
    (0x10, |s, _, os, v| s.climit = lane_merge(s.climit, os, v)),
    (0x14, Spifi::write_data),
    (0x18, |s, now, _, v| s.write_mcmd(now, v)),
    (0x1C, |s, _, _, v| s.write_stat(v)),
];

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
impl Peripheral for Spifi {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        let o = off & !3;
        if o == 0x14 {
            return self.read_data(size);
        }
        let v = match READ_REGS.iter().find(|e| e.0 == o) {
            Some(e) => (e.1)(self),
            None => {
                self.diag
                    .misuse(a.now, "SPIFI", format!("read of reserved offset {off:#x}"));
                0
            }
        };
        lane_read(v, off & 3, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, size): (u32, u8), value: u32) {
        let o = off & !3;
        match WRITE_REGS.iter().find(|e| e.0 == o) {
            Some(e) => (e.1)(self, a.now, (off, size), value),
            None => self.diag.misuse(
                a.now,
                "SPIFI",
                format!("write to reserved/read-only offset {off:#x}"),
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    type Logged = (Option<u8>, Option<(u32, u8)>, u8);

    /// A tiny flash: 0x9F -> ID, 0x05 -> status (busy for 3 polls), 0x03/0xEB -> data = addr.
    struct F {
        log: Vec<Logged>,
        polls: u32,
        written: Vec<u8>,
    }
    impl SerialFlash for F {
        fn transfer(&mut self, _at: Ps, x: FlashXfer<'_>) {
            self.log.push((x.opcode, x.addr, x.data_lanes));
            match (x.opcode, x.data) {
                (Some(0x9F), FlashData::Read(b)) => {
                    b.copy_from_slice(&[0xEF, 0x40, 0x18][..b.len()])
                }
                (Some(0x05), FlashData::Read(b)) => {
                    self.polls += 1;
                    b[0] = if self.polls < 3 { 1 } else { 0 };
                }
                (_, FlashData::Read(b)) => {
                    let a = x.addr.map_or(0, |a| a.0);
                    for (i, v) in b.iter_mut().enumerate() {
                        *v = (a as usize + i) as u8;
                    }
                }
                (_, FlashData::Write(d)) => self.written.extend_from_slice(d),
                _ => {}
            }
        }
        fn busy(&self, _at: Ps) -> bool {
            false
        }
    }

    fn spifi() -> Spifi {
        let d = Diag::new();
        d.set_strict(true);
        let mut s = Spifi::new(d);
        s.set_clock(Some(100_000_000));
        s
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn command_read_id_and_timing() {
        let mut s = spifi();
        let mut f = F {
            log: vec![],
            polls: 0,
            written: vec![],
        };
        let a = Access::m4(0);
        s.write(&a, (0x00, 4), (1 << 22) | 0xFFFF);
        // Opcode only, serial, 3 data bytes in.
        s.write(&a, (0x04, 4), (0x9F << 24) | (1 << 21) | 3);
        s.advance(0, Some(&mut f));
        assert_eq!(s.read(&a, 0x1C, 4) & 2, 2, "CMD busy");
        assert_eq!(s.read(&a, 0x14, 1), 0xEF);
        assert_eq!(s.read(&a, 0x14, 2), 0x1840);
        s.advance((8 + 24) * 10_000, Some(&mut f));
        assert_eq!(s.read(&a, 0x1C, 4) & 0x22, 0x20, "done, INTRQ");
        assert!(s.irq());
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn poll_until_ready_and_output_data() {
        let mut s = spifi();
        let mut f = F {
            log: vec![],
            polls: 0,
            written: vec![],
        };
        let a = Access::m4(0);
        // Page program: opcode + 3 address bytes, 4 data bytes out.
        s.write(&a, (0x08, 4), 0x1000);
        s.write(&a, (0x04, 4), (0x02 << 24) | (4 << 21) | (1 << 15) | 4);
        s.write(&a, (0x14, 4), 0x4433_2211);
        s.advance(0, Some(&mut f));
        assert_eq!(f.written, vec![0x11, 0x22, 0x33, 0x44]);
        s.advance(1 << 30, Some(&mut f));
        // Poll status bit 0 until it is 0.
        s.write(
            &Access::m4(1 << 30),
            (0x04, 4),
            (0x05 << 24) | (1 << 21) | (1 << 14),
        );
        s.advance(1 << 31, Some(&mut f));
        assert_eq!(f.polls, 3);
        assert_eq!(s.read(&a, 0x14, 1), 0);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn memory_mode_quad_read() {
        let mut s = spifi();
        let mut f = F {
            log: vec![],
            polls: 0,
            written: vec![],
        };
        let a = Access::m4(0);
        let mut b = [0u8; 4];
        s.diag.set_strict(false);
        assert!(s.mem_read((0, 0x10), &mut b, Some(&mut f)).is_err());
        // 0xEB: serial opcode, quad address + 1 intermediate byte + quad data (FIELDFORM 2).
        s.write(&a, (0x0C, 4), 0xA0);
        s.write(
            &a,
            (0x18, 4),
            (0xEB << 24) | (4 << 21) | (2 << 19) | (1 << 16),
        );
        assert_eq!(s.read(&a, 0x1C, 4) & 1, 1);
        s.mem_read((0, 0x10), &mut b, Some(&mut f)).unwrap();
        assert_eq!(b, [0x10, 0x11, 0x12, 0x13]);
        assert_eq!(f.log.last().unwrap(), &(Some(0xEB), Some((0x10, 3)), 4));
        assert_eq!(window_offset(0x1400_0010), Some(0x10));
        assert_eq!(window_offset(0x8000_0010), Some(0x10));
    }
}
