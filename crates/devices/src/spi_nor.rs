// ENGMODEL-OWNER-UNIT: FU-DEVICES
//! Serial NOR flash (generic 25-series quad SPI part) for the SPIFI controller and SPI masters.
//!
//! Sources: JEDEC JESD216 (Serial Flash Discoverable Parameters, the original 9-DWORD basic
//! flash parameter table), JEDEC JEP106 (manufacturer ID scheme), and the command set common
//! to public 25-series quad SPI NOR data sheets (e.g. the "Instructions" chapters of the
//! Winbond W25Q128JV, Macronix MX25L12845G and Spansion/Cypress S25FL128S documents): 03/0B
//! reads, 3B/BB dual, 6B/EB quad, 05/35 status, 01/31 write status, 06/04 write enable/disable,
//! 02/32 page program, 20/52/D8/C7/60 erase, 9F JEDEC ID, 5A SFDP, B7/E9 4-byte address mode,
//! 66/99 reset, B9/AB deep power-down. Where those parts differ, the model takes the most common
//! choice and says so (see `docs/open-questions.md`, devices section).
//!
//! Two interfaces: [`SerialFlash`] for a controller that frames whole transactions (SPIFI),
//! and [`SpiPeer`] for a 1-bit SPI master that clocks bytes with chip-select framing.
//! Programming and erasing take time; during it only status reads are accepted.

use crate::store::CowStore;
use sim_core::serial_flash::{FlashData, FlashXfer, SerialFlash};
use sim_core::signal::SpiPeer;
use sim_core::{Ps, PS_PER_MS, PS_PER_US};
use std::path::Path;

/// Status register 1 bits (common 25-series layout).
pub const SR1_WIP: u8 = 1 << 0;
pub const SR1_WEL: u8 = 1 << 1;
/// Block-protect bits BP2..BP0.
pub const SR1_BP_MASK: u8 = 0x1C;
pub const SR1_SRWD: u8 = 1 << 7;
/// Status register 2 quad enable (QE) bit, as in the Winbond/GigaDevice layout.
pub const SR2_QE: u8 = 1 << 1;

/// Busy times of program/erase operations (typical values of public 128 Mbit data sheets).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct NorTimes {
    pub page_program: Ps,
    pub erase_4k: Ps,
    pub erase_32k: Ps,
    pub erase_64k: Ps,
    pub chip_erase: Ps,
    pub write_status: Ps,
}

impl Default for NorTimes {
    // TRLC-LINKS: REQ-SIM-018
    fn default() -> Self {
        NorTimes {
            page_program: 700 * PS_PER_US,
            erase_4k: 45 * PS_PER_MS,
            erase_32k: 120 * PS_PER_MS,
            erase_64k: 150 * PS_PER_MS,
            chip_erase: 40_000 * PS_PER_MS,
            write_status: 10 * PS_PER_MS,
        }
    }
}

impl NorTimes {
    // TRLC-LINKS: REQ-SIM-018
    /// 1 ns for everything: tests that do not care about timing.
    pub fn instant() -> Self {
        NorTimes {
            page_program: 1000,
            erase_4k: 1000,
            erase_32k: 1000,
            erase_64k: 1000,
            chip_erase: 1000,
            write_status: 1000,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct SpiNorConfig {
    /// Bytes returned by 9F: manufacturer (JEP106), memory type, capacity. The default
    /// 0xFE 0x40 0x18 is a placeholder (0xFE is not an assigned bank-1 JEP106 code).
    pub jedec_id: [u8; 3],
    /// Array size in bytes (power of two).
    pub size: u64,
    pub page_size: u32,
    pub times: NorTimes,
    /// Quad (1-1-4 / 1-4-4) reads and quad page program need SR2.QE set.
    pub quad_needs_qe: bool,
    /// Initial status register 2 (e.g. QE preset in a part shipped with QE = 1).
    pub sr2_reset: u8,
}

impl Default for SpiNorConfig {
    // TRLC-LINKS: REQ-SIM-018
    fn default() -> Self {
        SpiNorConfig {
            jedec_id: [0xFE, 0x40, 0x18],
            size: 16 << 20,
            page_size: 256,
            times: NorTimes::default(),
            quad_needs_qe: true,
            sr2_reset: 0,
        }
    }
}

/// Array read: expected wait clocks between address and data, address and data lanes, whether
/// it is a quad read (needs QE) and whether a mode byte follows the address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct ReadSpec {
    wait: u8,
    addr_lanes: u8,
    data_lanes: u8,
    quad: bool,
    mode_byte: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Kind {
    Read(ReadSpec),
    Sfdp,
    /// Register read streams (05, 35, 9F).
    Reg,
    Program {
        data_lanes: u8,
    },
    Erase(u64),
    ChipErase,
    WriteStatus(u8),
    Simple,
}

#[derive(Clone, Copy)]
struct OpSpec {
    kind: Kind,
    /// Address bytes: 0 = none, 3 = 3 or 4 by mode, 4 = always 4 (dedicated 4-byte opcode).
    addr: u8,
}

// TRLC-LINKS: REQ-SIM-018
/// Read command spec: (wait clocks, address lanes, data lanes), (quad, mode byte).
const fn rd((wait, addr_lanes, data_lanes): (u8, u8, u8), (quad, mode_byte): (bool, bool)) -> Kind {
    Kind::Read(ReadSpec {
        wait,
        addr_lanes,
        data_lanes,
        quad,
        mode_byte,
    })
}

// TRLC-LINKS: REQ-SIM-018
const fn op(kind: Kind, addr: u8) -> OpSpec {
    OpSpec { kind, addr }
}

const PLAIN: (bool, bool) = (false, false);

/// Command set: (opcode, spec).
const SPECS: [(u8, OpSpec); 37] = [
    (0x03, op(rd((0, 1, 1), PLAIN), 3)),
    (0x13, op(rd((0, 1, 1), PLAIN), 4)),
    (0x0B, op(rd((8, 1, 1), PLAIN), 3)),
    (0x0C, op(rd((8, 1, 1), PLAIN), 4)),
    (0x3B, op(rd((8, 1, 2), PLAIN), 3)),
    (0x3C, op(rd((8, 1, 2), PLAIN), 4)),
    // 1-2-2: mode byte on 2 lanes = 4 clocks, no further dummy.
    (0xBB, op(rd((4, 2, 2), (false, true)), 3)),
    (0xBC, op(rd((4, 2, 2), (false, true)), 4)),
    (0x6B, op(rd((8, 1, 4), (true, false)), 3)),
    (0x6C, op(rd((8, 1, 4), (true, false)), 4)),
    // 1-4-4: mode byte on 4 lanes = 2 clocks, then 4 dummy clocks.
    (0xEB, op(rd((6, 4, 4), (true, true)), 3)),
    (0xEC, op(rd((6, 4, 4), (true, true)), 4)),
    (0x5A, op(Kind::Sfdp, 0)),
    (0x05, op(Kind::Reg, 0)),
    (0x35, op(Kind::Reg, 0)),
    (0x9F, op(Kind::Reg, 0)),
    (0x02, op(Kind::Program { data_lanes: 1 }, 3)),
    (0x12, op(Kind::Program { data_lanes: 1 }, 4)),
    (0x32, op(Kind::Program { data_lanes: 4 }, 3)),
    (0x34, op(Kind::Program { data_lanes: 4 }, 4)),
    (0x20, op(Kind::Erase(4 << 10), 3)),
    (0x21, op(Kind::Erase(4 << 10), 4)),
    (0x52, op(Kind::Erase(32 << 10), 3)),
    (0xD8, op(Kind::Erase(64 << 10), 3)),
    (0xDC, op(Kind::Erase(64 << 10), 4)),
    (0xC7, op(Kind::ChipErase, 0)),
    (0x60, op(Kind::ChipErase, 0)),
    (0x01, op(Kind::WriteStatus(1), 0)),
    (0x31, op(Kind::WriteStatus(2), 0)),
    (0x06, op(Kind::Simple, 0)),
    (0x04, op(Kind::Simple, 0)),
    (0xB7, op(Kind::Simple, 0)),
    (0xE9, op(Kind::Simple, 0)),
    (0x66, op(Kind::Simple, 0)),
    (0x99, op(Kind::Simple, 0)),
    (0xB9, op(Kind::Simple, 0)),
    (0xAB, op(Kind::Simple, 0)),
];

// TRLC-LINKS: REQ-SIM-018
fn spec(op: u8) -> Option<OpSpec> {
    SPECS.iter().find(|(o, _)| *o == op).map(|&(_, s)| s)
}

// TRLC-LINKS: REQ-SIM-018
/// Fill a read buffer with 0xFF (MISO pulled high: nothing answered).
fn fill_ff(d: FlashData<'_>) {
    if let FlashData::Read(b) = d {
        b.fill(0xFF);
    }
}

/// One 1-bit SPI frame in progress (between chip-select assert and release).
#[derive(Default, Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct SpiFrame {
    bytes: Vec<u8>,
    /// The command was refused (busy, deep power-down): MISO stays high for the rest.
    ignored: bool,
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct SpiNor {
    pub cfg: SpiNorConfig,
    store: CowStore,
    sr1: u8,
    sr2: u8,
    busy_until: Ps,
    addr4: bool,
    continuous: bool,
    deep_power_down: bool,
    reset_enabled: bool,
    sfdp: Vec<u8>,
    frame: Option<SpiFrame>,
    problems: Vec<(Ps, String)>,
    /// Counts of program / erase operations performed.
    pub programs: u64,
    pub erases: u64,
}

impl SpiNor {
    // TRLC-LINKS: REQ-SIM-018
    /// An erased (all 0xFF) flash.
    pub fn new(cfg: SpiNorConfig) -> Self {
        let store = CowStore::in_memory(cfg.size, 4096, 0xFF);
        Self::with_store(cfg, store)
    }
    // TRLC-LINKS: REQ-SIM-030
    /// A flash whose initial contents are `data` (the rest erased).
    pub fn from_bytes(cfg: SpiNorConfig, data: &[u8]) -> Self {
        let store = CowStore::from_bytes(data, cfg.size, (4096, 0xFF));
        Self::with_store(cfg, store)
    }
    // TRLC-LINKS: REQ-SIM-030
    /// A flash backed by an image file (read-only; writes go to an in-memory overlay).
    pub fn from_file(cfg: SpiNorConfig, path: &Path) -> std::io::Result<Self> {
        let store = CowStore::from_file(path, Some(cfg.size), (4096, 0xFF))?;
        Ok(Self::with_store(cfg, store))
    }
    // TRLC-LINKS: REQ-SIM-030
    fn with_store(cfg: SpiNorConfig, store: CowStore) -> Self {
        assert!(cfg.size.is_power_of_two() && cfg.page_size.is_power_of_two());
        let sfdp = build_sfdp(&cfg);
        SpiNor {
            sr2: cfg.sr2_reset,
            cfg,
            store,
            sr1: 0,
            busy_until: 0,
            addr4: false,
            continuous: false,
            deep_power_down: false,
            reset_enabled: false,
            sfdp,
            frame: None,
            problems: vec![],
            programs: 0,
            erases: 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    pub fn store(&mut self) -> &mut CowStore {
        &mut self.store
    }
    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-018
    /// Problems seen (protocol violations, commands ignored while busy, ...).
    pub fn problems(&self) -> &[(Ps, String)] {
        &self.problems
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn continuous_mode(&self) -> bool {
        self.continuous
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn four_byte_mode(&self) -> bool {
        self.addr4
    }
    // TRLC-LINKS: REQ-SIM-018
    /// Read the array directly (no protocol), for checks.
    pub fn peek(&mut self, addr: u64, buf: &mut [u8]) {
        self.store.read(addr, buf)
    }

    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-018
    fn problem(&mut self, at: Ps, s: String) {
        if self.problems.len() < 1000 {
            self.problems.push((at, s));
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn is_busy(&self, at: Ps) -> bool {
        at < self.busy_until
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Status register 1 as read at `at`: WIP and WEL clear when the operation completes.
    pub fn status1(&mut self, at: Ps) -> u8 {
        if self.sr1 & SR1_WIP != 0 && !self.is_busy(at) {
            self.sr1 &= !(SR1_WIP | SR1_WEL);
        }
        self.sr1
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn status2(&self) -> u8 {
        self.sr2
    }

    // TRLC-LINKS: REQ-SIM-018
    fn start_busy(&mut self, at: Ps, t: Ps) {
        self.sr1 |= SR1_WIP;
        self.busy_until = at + t;
    }

    // TRLC-LINKS: REQ-SIM-018
    fn reg_byte(&mut self, at: Ps, op: u8, i: usize) -> u8 {
        match op {
            0x05 => self.status1(at),
            0x35 => self.sr2,
            // 9F: ID bytes, then the sequence repeats (continuous ID output).
            0x9F => self.cfg.jedec_id[i % 3],
            _ => 0xFF,
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn read_array(&mut self, addr: u32, buf: &mut [u8]) {
        let mask = self.cfg.size - 1;
        let mut a = addr as u64 & mask;
        let mut pos = 0;
        // Sequential read wraps at the end of the array.
        while pos < buf.len() {
            let k = ((self.cfg.size - a) as usize).min(buf.len() - pos);
            self.store.read(a, &mut buf[pos..pos + k]);
            pos += k;
            a = (a + k as u64) & mask;
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Execute a command that changes state; called at the end of the frame (CS high), which is
    /// when 25-series parts start internal operations.
    fn execute(&mut self, at: Ps, op: u8, (addr, data): (u32, &[u8])) {
        let Some(sp) = spec(op) else {
            self.problem(at, format!("unknown opcode {op:#04x}"));
            return;
        };
        if !self.write_enabled(at, op, sp.kind) {
            return;
        }
        match sp.kind {
            Kind::Simple => self.exec_simple(at, op),
            Kind::Program { data_lanes } => self.exec_program(at, (op, data_lanes), (addr, data)),
            Kind::Erase(sz) => self.exec_erase(at, addr, sz),
            Kind::ChipErase => self.exec_chip_erase(at),
            Kind::WriteStatus(reg) => self.exec_write_status(at, (op, reg), data),
            Kind::Read(_) | Kind::Sfdp | Kind::Reg => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Any command but 99 cancels a reset enable; program, erase and write status need WEL.
    fn write_enabled(&mut self, at: Ps, op: u8, kind: Kind) -> bool {
        if op != 0x99 {
            self.reset_enabled = false;
        }
        let needs_wel = matches!(
            kind,
            Kind::Program { .. } | Kind::Erase(_) | Kind::ChipErase | Kind::WriteStatus(_)
        );
        if needs_wel && self.sr1 & SR1_WEL == 0 {
            self.problem(
                at,
                format!("opcode {op:#04x} ignored: write enable latch clear"),
            );
            return false;
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Commands without address or data.
    fn exec_simple(&mut self, at: Ps, op: u8) {
        match op {
            0x06 => self.sr1 |= SR1_WEL,
            0x04 => self.sr1 &= !SR1_WEL,
            0xB7 | 0xE9 => self.addr4 = op == 0xB7,
            0x66 => self.reset_enabled = true,
            0x99 if self.reset_enabled => self.software_reset(at),
            0xB9 | 0xAB => self.deep_power_down = op == 0xB9,
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Block protect bits set: report `what` and drop WEL. True when refused.
    fn refused_protected(&mut self, at: Ps, what: impl FnOnce() -> String) -> bool {
        if self.sr1 & SR1_BP_MASK == 0 {
            return false;
        }
        self.problem(at, what());
        self.sr1 &= !SR1_WEL;
        true
    }

    // TRLC-LINKS: REQ-SIM-018
    fn exec_program(&mut self, at: Ps, (op, data_lanes): (u8, u8), (addr, data): (u32, &[u8])) {
        if data_lanes == 4 && self.cfg.quad_needs_qe && self.sr2 & SR2_QE == 0 {
            self.problem(at, format!("quad program {op:#04x} with QE = 0"));
            self.sr1 &= !SR1_WEL;
            return;
        }
        if self.refused_protected(at, || {
            format!("program at {addr:#x} refused: block protect bits set")
        }) {
            return;
        }
        let page = self.cfg.page_size as usize;
        // More than one page of data: only the last page_size bytes are kept, and the
        // column address wraps inside the page.
        let skip = data.len().saturating_sub(page);
        let data = &data[skip..];
        let base = (addr as u64 & (self.cfg.size - 1)) & !(page as u64 - 1);
        let col0 = (addr as usize + skip) & (page - 1);
        for (i, &b) in data.iter().enumerate() {
            let a = base + ((col0 + i) & (page - 1)) as u64;
            self.store.modify(a, &[b], |o, n| o & n);
        }
        self.programs += 1;
        self.start_busy(at, self.cfg.times.page_program);
    }

    // TRLC-LINKS: REQ-SIM-018
    fn exec_erase(&mut self, at: Ps, addr: u32, sz: u64) {
        if self.refused_protected(at, || {
            format!("erase at {addr:#x} refused: block protect bits set")
        }) {
            return;
        }
        let a = (addr as u64 & (self.cfg.size - 1)) & !(sz - 1);
        self.store.fill_range(a, sz, 0xFF);
        self.erases += 1;
        let t = match sz {
            4096 => self.cfg.times.erase_4k,
            32768 => self.cfg.times.erase_32k,
            _ => self.cfg.times.erase_64k,
        };
        self.start_busy(at, t);
    }

    // TRLC-LINKS: REQ-SIM-018
    fn exec_chip_erase(&mut self, at: Ps) {
        if self.refused_protected(at, || "chip erase refused: block protect bits set".into()) {
            return;
        }
        self.store.fill_range(0, self.cfg.size, 0xFF);
        self.erases += 1;
        self.start_busy(at, self.cfg.times.chip_erase);
    }

    // TRLC-LINKS: REQ-SIM-018
    /// 01 (SR1, optionally SR2 as a second byte) and 31 (SR2).
    fn exec_write_status(&mut self, at: Ps, (op, reg): (u8, u8), data: &[u8]) {
        let Some(&first) = data.first() else {
            self.problem(at, format!("write status {op:#04x} without data"));
            return;
        };
        if reg == 1 {
            // WIP and WEL are read-only.
            self.sr1 = (self.sr1 & (SR1_WIP | SR1_WEL)) | (first & !(SR1_WIP | SR1_WEL));
            if let Some(&s2) = data.get(1) {
                self.sr2 = s2;
            }
        } else {
            self.sr2 = first;
        }
        self.start_busy(at, self.cfg.times.write_status);
    }

    // TRLC-LINKS: REQ-SIM-018
    fn software_reset(&mut self, at: Ps) {
        if self.is_busy(at) {
            self.problem(at, "software reset during program/erase".into());
        }
        self.sr1 &= !(SR1_WEL | SR1_WIP);
        self.busy_until = at;
        self.addr4 = false;
        self.continuous = false;
        self.reset_enabled = false;
    }

    // TRLC-LINKS: REQ-SIM-018
    fn addr_bytes(&self, sp: &OpSpec) -> u8 {
        match sp.addr {
            0 => 0,
            4 => 4,
            _ => {
                if self.addr4 {
                    4
                } else {
                    3
                }
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Accept a command at all? (deep power-down, busy). Returns false = ignore it.
    fn admit(&mut self, at: Ps, op: u8) -> bool {
        if self.deep_power_down && op != 0xAB {
            self.problem(at, format!("opcode {op:#04x} ignored in deep power-down"));
            return false;
        }
        if self.is_busy(at) && op != 0x05 && op != 0x35 {
            self.problem(at, format!("opcode {op:#04x} ignored while busy"));
            return false;
        }
        true
    }
}

// TRLC-LINKS: REQ-SIM-018
/// JESD216 SFDP: header, one parameter header, the 9-DWORD basic flash parameter table at 0x30.
fn build_sfdp(cfg: &SpiNorConfig) -> Vec<u8> {
    let mut v = vec![0xFFu8; 0x30 + 36];
    v[0..4].copy_from_slice(b"SFDP");
    v[4] = 0; // minor revision
    v[5] = 1; // major revision
    v[6] = 0; // number of parameter headers - 1
    v[7] = 0xFF;
    // parameter header 0: ID LSB 0x00 (basic table), rev 1.0, 9 DWORDs, pointer 0x000030
    v[8..16].copy_from_slice(&[0x00, 0x00, 0x01, 9, 0x30, 0x00, 0x00, 0xFF]);
    let addr_bytes: u32 = if cfg.size > (16 << 20) { 1 } else { 0 }; // 01 = 3 or 4 byte
    let dw1: u32 = 0b01 // 4 KiB erase supported
        | 1 << 2 // write granularity >= 64 bytes
        | 0x20 << 8 // 4 KiB erase opcode
        | 1 << 16 // 1-1-2 fast read
        | addr_bytes << 17
        | 1 << 20 // 1-2-2
        | 1 << 21 // 1-4-4
        | 1 << 22 // 1-1-4
        | 0xFF80_0000; // unused bits are 1
    let dw2: u32 = (cfg.size * 8 - 1) as u32; // density in bits - 1 (<= 2 Gbit form)
                                              // DW3: 1-4-4 (4 dummy, 2 mode clocks, EB) | 1-1-4 (8 dummy, 0 mode, 6B)
    let dw3: u32 = 4 | 2 << 5 | 0xEB << 8 | 8 << 16 | 0x6B << 24;
    // DW4: 1-1-2 (8 dummy, 0 mode, 3B) | 1-2-2 (0 dummy, 4 mode clocks, BB)
    let dw4: u32 = 8 | 0x3B << 8 | 4 << 21 | 0xBB << 24;
    let dw5: u32 = 0xFFFF_FFEE; // 2-2-2 and 4-4-4 not supported
    let dw6: u32 = 0xFFFF_FFFF;
    let dw7: u32 = 0xFFFF_FFFF;
    // DW8/DW9: erase types 4 KiB/20, 32 KiB/52, 64 KiB/D8, none
    let dw8: u32 = 12 | 0x20 << 8 | 15 << 16 | 0x52 << 24;
    let dw9: u32 = 16 | 0xD8 << 8;
    for (i, d) in [dw1, dw2, dw3, dw4, dw5, dw6, dw7, dw8, dw9]
        .iter()
        .enumerate()
    {
        v[0x30 + 4 * i..0x34 + 4 * i].copy_from_slice(&d.to_le_bytes());
    }
    v
}

// TRLC-LINKS: REQ-SIM-031
impl SerialFlash for SpiNor {
    // TRLC-LINKS: REQ-SIM-018
    fn transfer(&mut self, at: Ps, x: FlashXfer<'_>) {
        let Some(op) = self.xfer_opcode(at, &x) else {
            return fill_ff(x.data);
        };
        if !self.admit(at, op) {
            return fill_ff(x.data);
        }
        let Some(sp) = spec(op) else {
            self.problem(at, format!("unknown opcode {op:#04x}"));
            return fill_ff(x.data);
        };
        let c = self.xfer_ctx((at, op), &sp, &x);
        match sp.kind {
            Kind::Read(r) => self.xfer_read(c, r, x),
            Kind::Sfdp => self.xfer_sfdp(c, x),
            Kind::Reg => self.xfer_reg(c, x),
            Kind::Program { data_lanes } => self.xfer_program(c, data_lanes, x),
            _ => self.xfer_execute(c, x),
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn busy(&self, at: Ps) -> bool {
        self.is_busy(at)
    }
}

/// A SPIFI transfer after its opcode was accepted: time, opcode, address and the clocks
/// between address and data (intermediate bytes plus dummy cycles).
#[derive(Clone, Copy)]
struct XferCtx {
    at: Ps,
    op: u8,
    addr: u32,
    wait: u32,
}

impl SpiNor {
    // TRLC-LINKS: REQ-SIM-018
    /// The opcode a SPIFI transfer carries (in continuous read mode a frame without one
    /// repeats EB); None, with the read buffer filled by the caller, if it has none.
    fn xfer_opcode(&mut self, at: Ps, x: &FlashXfer<'_>) -> Option<u8> {
        let op = match x.opcode {
            Some(op) => op,
            None if self.continuous => 0xEB,
            None => {
                self.problem(
                    at,
                    "frame without opcode while not in continuous read mode".into(),
                );
                return None;
            }
        };
        if x.opcode.is_some() && x.opcode_lanes != 1 {
            self.problem(
                at,
                format!(
                    "opcode {op:#04x} sent on {} lanes (no QPI mode)",
                    x.opcode_lanes
                ),
            );
        }
        Some(op)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Check the address byte count and work out address and wait clocks.
    fn xfer_ctx(&mut self, (at, op): (Ps, u8), sp: &OpSpec, x: &FlashXfer<'_>) -> XferCtx {
        let want_ab = if matches!(sp.kind, Kind::Sfdp) {
            3
        } else {
            self.addr_bytes(sp)
        };
        let got_ab = x.addr.map_or(0, |(_, n)| n);
        if got_ab != want_ab {
            self.problem(
                at,
                format!("opcode {op:#04x}: {got_ab} address bytes, flash expects {want_ab}"),
            );
        }
        let inter_lanes = if x.addr.is_some() {
            x.addr_lanes
        } else {
            x.data_lanes
        }
        .max(1);
        let inter_clocks = x
            .intermediate
            .map_or(0, |(_, n)| n as u32 * 8 / inter_lanes as u32);
        XferCtx {
            at,
            op,
            addr: x.addr.map_or(0, |(a, _)| a),
            wait: inter_clocks + x.dummy_cycles as u32,
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn xfer_read(&mut self, c: XferCtx, r: ReadSpec, x: FlashXfer<'_>) {
        if !self.read_lanes_ok(c, r, &x) {
            return fill_ff(x.data);
        }
        if c.wait != r.wait as u32 {
            self.problem(
                c.at,
                format!(
                    "read {:#04x}: {} clocks between address and data, flash needs {}",
                    c.op, c.wait, r.wait
                ),
            );
        }
        self.track_continuous(r.mode_byte, &x);
        match x.data {
            FlashData::Read(b) => self.read_array(c.addr, b),
            FlashData::Write(_) => {
                self.problem(c.at, format!("read {:#04x} with write data", c.op))
            }
            FlashData::None => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Continuous read: mode bits M7..M4 = 0b1010 keep the opcode for the next frame (common
    /// convention; vendors differ in the exact pattern). A read without mode byte ends it.
    fn track_continuous(&mut self, mode_byte: bool, x: &FlashXfer<'_>) {
        if mode_byte {
            let m = x.intermediate.map_or(0, |(v, _)| v as u8);
            self.continuous = x.intermediate.is_some() && m & 0xF0 == 0xA0;
        } else if x.opcode.is_none() {
            self.continuous = false;
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Register reads (05, 35, 9F) stream their bytes.
    fn xfer_reg(&mut self, c: XferCtx, x: FlashXfer<'_>) {
        if let FlashData::Read(b) = x.data {
            for (i, o) in b.iter_mut().enumerate() {
                *o = self.reg_byte(c.at, c.op, i);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Erase, write status and simple commands: executed with whatever write data came.
    fn xfer_execute(&mut self, c: XferCtx, x: FlashXfer<'_>) {
        let d = match x.data {
            FlashData::Write(d) => d.to_vec(),
            _ => Vec::new(),
        };
        self.execute(c.at, c.op, (c.addr, &d));
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Lane checks of an array read; false when a quad read finds QE clear (no data).
    fn read_lanes_ok(&mut self, c: XferCtx, r: ReadSpec, x: &FlashXfer<'_>) -> bool {
        let op = c.op;
        if x.addr_lanes != r.addr_lanes || x.data_lanes != r.data_lanes {
            self.problem(
                c.at,
                format!(
                    "read {op:#04x}: lanes addr {} data {}, flash uses {}/{}",
                    x.addr_lanes, x.data_lanes, r.addr_lanes, r.data_lanes
                ),
            );
        }
        if r.quad && self.cfg.quad_needs_qe && self.sr2 & SR2_QE == 0 {
            self.problem(
                c.at,
                format!("quad read {op:#04x} with QE = 0: IO2/IO3 not data lanes"),
            );
            return false;
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-018
    fn xfer_sfdp(&mut self, c: XferCtx, x: FlashXfer<'_>) {
        if c.wait != 8 {
            self.problem(
                c.at,
                format!("SFDP read with {} dummy clocks, needs 8", c.wait),
            );
        }
        if let FlashData::Read(b) = x.data {
            for (i, o) in b.iter_mut().enumerate() {
                *o = *self.sfdp.get(c.addr as usize + i).unwrap_or(&0xFF);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn xfer_program(&mut self, c: XferCtx, data_lanes: u8, x: FlashXfer<'_>) {
        if x.data_lanes != data_lanes {
            self.problem(
                c.at,
                format!(
                    "program {:#04x} on {} data lanes, flash uses {data_lanes}",
                    c.op, x.data_lanes
                ),
            );
        }
        match x.data {
            FlashData::Write(d) => self.execute(c.at, c.op, (c.addr, d)),
            _ => self.problem(c.at, format!("program {:#04x} without data", c.op)),
        }
    }
}

impl SpiNor {
    // TRLC-LINKS: REQ-SIM-018
    /// One byte of a 1-bit SPI frame: `mosi` in, MISO out.
    fn spi_byte(&mut self, at: Ps, mosi: u8) -> u8 {
        let Some(f) = self.frame.as_mut() else {
            return 0xFF; // not selected: MISO is high impedance
        };
        f.bytes.push(mosi);
        let i = f.bytes.len() - 1;
        let op = f.bytes[0];
        let Some(sp) = spec(op).filter(|_| i != 0) else {
            return 0xFF;
        };
        match sp.kind {
            Kind::Reg => {
                if self.frame_ignored(at, op, i == 1) {
                    return 0xFF;
                }
                self.reg_byte(at, op, i - 1)
            }
            Kind::Read(r) => self.spi_read_byte(at, (op, r, self.addr_bytes(&sp) as usize), i),
            Kind::Sfdp => {
                let header = 1 + 3 + 1;
                if i < header {
                    return 0xFF;
                }
                let a = self.frame_addr(3) as usize + (i - header);
                *self.sfdp.get(a).unwrap_or(&0xFF)
            }
            _ => 0xFF,
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Byte `i` of a 1-bit array read with `ab` address bytes.
    fn spi_read_byte(&mut self, at: Ps, (op, r, ab): (u8, ReadSpec, usize), i: usize) -> u8 {
        if r.addr_lanes != 1 || r.data_lanes != 1 {
            if i == 1 {
                self.problem(at, format!("multi-lane read {op:#04x} on a 1-bit SPI bus"));
            }
            return 0xFF;
        }
        let header = 1 + ab + r.wait as usize / 8;
        if i < header || self.frame_ignored(at, op, i == header) {
            return 0xFF;
        }
        let a = self.frame_addr(ab).wrapping_add((i - header) as u32);
        let mut b = [0u8];
        self.read_array(a, &mut b);
        b[0]
    }

    // TRLC-LINKS: REQ-SIM-018
    /// At the first data byte (`first`) the command is admitted or the frame marked ignored;
    /// true when the frame is ignored.
    fn frame_ignored(&mut self, at: Ps, op: u8, first: bool) -> bool {
        if first && !self.admit(at, op) {
            if let Some(f) = self.frame.as_mut() {
                f.ignored = true;
            }
        }
        self.frame.as_ref().is_some_and(|f| f.ignored)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// The `ab`-byte address after the opcode of the current frame.
    fn frame_addr(&self, ab: usize) -> u32 {
        self.frame.as_ref().map_or(0, |f| {
            f.bytes[1..=ab].iter().fold(0u32, |a, &b| a << 8 | b as u32)
        })
    }

    // TRLC-LINKS: REQ-SIM-018
    fn spi_end(&mut self, at: Ps) {
        let Some(f) = self.frame.take() else { return };
        if f.bytes.is_empty() {
            return;
        }
        let op = f.bytes[0];
        let Some(sp) = spec(op) else {
            self.problem(at, format!("unknown opcode {op:#04x}"));
            return;
        };
        if matches!(sp.kind, Kind::Read(_) | Kind::Sfdp | Kind::Reg) {
            return;
        }
        if !self.admit(at, op) {
            return;
        }
        let ab = self.addr_bytes(&sp) as usize;
        if f.bytes.len() < 1 + ab {
            self.problem(
                at,
                format!("opcode {op:#04x}: frame ended inside the address"),
            );
            return;
        }
        if let Kind::Program { data_lanes: 4 } = sp.kind {
            self.problem(at, format!("quad program {op:#04x} on a 1-bit SPI bus"));
            return;
        }
        let addr = f.bytes[1..=ab].iter().fold(0u32, |a, &b| a << 8 | b as u32);
        self.execute(at, op, (addr, &f.bytes[1 + ab..]));
    }
}

// TRLC-LINKS: REQ-SIM-031
impl SpiPeer for SpiNor {
    // TRLC-LINKS: REQ-SIM-018
    fn select(&mut self, at: Ps, selected: bool) {
        if selected {
            self.frame = Some(SpiFrame::default());
        } else {
            self.spi_end(at);
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn exchange(&mut self, w: sim_core::signal::SpiWord) -> u32 {
        let sim_core::signal::SpiWord {
            at,
            mosi,
            bits,
            mode,
        } = w;
        // 25-series parts support SPI modes 0 and 3 only, MSB first.
        if mode.cpol != mode.cpha || mode.lsb_first {
            self.problem(
                at,
                format!(
                    "SPI mode cpol {} cpha {} lsb_first {} not supported",
                    mode.cpol, mode.cpha, mode.lsb_first
                ),
            );
        }
        if bits == 0 || !bits.is_multiple_of(8) || bits > 32 {
            self.problem(
                at,
                format!("{bits}-bit SPI word: flash frames are whole bytes"),
            );
            return u32::MAX >> (32 - bits.clamp(1, 32));
        }
        let n = bits / 8;
        let mut out = 0u32;
        for k in (0..n).rev() {
            let b = (mosi >> (8 * k)) as u8;
            out = out << 8 | self.spi_byte(at, b) as u32;
        }
        out
    }
}

#[cfg(feature = "snapshot")]
impl SpiNor {
    // TRLC-LINKS: REQ-SIM-020
    /// After a snapshot load: take the base image file from the live device.
    pub fn snapshot_rebase(&mut self, live: &SpiNor) {
        self.store.snapshot_rebase(&live.store);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::signal::SpiMode;

    const MODE0: SpiMode = SpiMode {
        cpol: false,
        cpha: false,
        lsb_first: false,
        hz: 10_000_000,
    };

    fn flash() -> SpiNor {
        SpiNor::new(SpiNorConfig {
            times: NorTimes::instant(),
            ..Default::default()
        })
    }

    fn spi(f: &mut SpiNor, at: Ps, bytes: &[u8]) -> Vec<u8> {
        f.select(at, true);
        let out = bytes
            .iter()
            .map(|&b| {
                f.exchange(sim_core::signal::SpiWord {
                    at,
                    mosi: b as u32,
                    bits: 8,
                    mode: MODE0,
                }) as u8
            })
            .collect();
        f.select(at, false);
        out
    }

    /// A SPIFI transfer: (opcode, address), (lanes, intermediate, dummy clocks), data.
    fn xfer<'a>(
        (op, addr): (Option<u8>, Option<(u32, u8)>),
        (lanes, inter, dummy): ((u8, u8), Option<(u32, u8)>, u8),
        data: FlashData<'a>,
    ) -> FlashXfer<'a> {
        FlashXfer {
            opcode: op,
            opcode_lanes: 1,
            addr,
            addr_lanes: lanes.0,
            intermediate: inter,
            dummy_cycles: dummy,
            data_lanes: lanes.1,
            data,
        }
    }

    // TRLC-LINKS: REQ-SIM-031
    #[test]
    fn jedec_id_and_sfdp_over_spi() {
        let mut f = flash();
        assert_eq!(spi(&mut f, 0, &[0x9F, 0, 0, 0]), [0xFF, 0xFE, 0x40, 0x18]);
        let r = spi(&mut f, 0, &[0x5A, 0, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(&r[5..9], b"SFDP");
        // basic table DW2 = density in bits - 1 (16 MiB = 128 Mbit)
        let mut b = [0u8; 4];
        f.transfer(
            0,
            xfer(
                (Some(0x5A), Some((0x34, 3))),
                ((1, 1), None, 8),
                FlashData::Read(&mut b),
            ),
        );
        assert_eq!(u32::from_le_bytes(b), 128 * 1024 * 1024 - 1);
        assert!(f.problems().is_empty(), "{:?}", f.problems());
    }

    // TRLC-LINKS: REQ-SIM-031
    #[test]
    fn program_erase_over_spi() {
        let mut f = flash();
        spi(&mut f, 0, &[0x02, 0, 0x10, 0x00, 0x12, 0x34]); // no WREN: ignored
        assert_eq!(f.problems().len(), 1);
        spi(&mut f, 0, &[0x06]);
        assert_eq!(spi(&mut f, 0, &[0x05, 0])[1] & SR1_WEL, SR1_WEL);
        spi(&mut f, 10, &[0x02, 0, 0x10, 0x00, 0x12, 0x34]);
        // busy for 1 ns: a read now is ignored, status shows WIP
        assert_eq!(spi(&mut f, 10, &[0x05, 0])[1] & SR1_WIP, SR1_WIP);
        assert_eq!(spi(&mut f, 2000, &[0x05, 0])[1], 0);
        assert_eq!(
            spi(&mut f, 2000, &[0x03, 0, 0x10, 0x00, 0, 0, 0]),
            [0xFF, 0xFF, 0xFF, 0xFF, 0x12, 0x34, 0xFF]
        );
        // fast read with one dummy byte
        assert_eq!(spi(&mut f, 2000, &[0x0B, 0, 0x10, 0x01, 0, 0])[5], 0x34);
        // program only clears bits
        spi(&mut f, 3000, &[0x06]);
        spi(&mut f, 3000, &[0x02, 0, 0x10, 0x00, 0xF0]);
        assert_eq!(spi(&mut f, 5000, &[0x03, 0, 0x10, 0x00, 0])[4], 0x10);
        spi(&mut f, 5000, &[0x06]);
        spi(&mut f, 5000, &[0x20, 0, 0x1F, 0xFF]); // 4 KiB erase of 0x1000..0x1FFF
        assert_eq!(spi(&mut f, 7000, &[0x03, 0, 0x10, 0x00, 0])[4], 0xFF);
        assert_eq!(f.erases, 1);
    }

    // TRLC-LINKS: REQ-SIM-031
    #[test]
    fn page_wrap() {
        let mut f = flash();
        spi(&mut f, 0, &[0x06]);
        spi(&mut f, 0, &[0x02, 0, 0x00, 0xFF, 1, 2]); // second byte wraps to column 0
        let mut b = [0u8; 2];
        f.peek(0xFF, &mut b[..1]);
        f.peek(0x00, &mut b[1..]);
        assert_eq!(b, [1, 2]);
    }

    // TRLC-LINKS: REQ-SIM-031
    #[test]
    fn busy_times_and_ignored_commands() {
        let mut f = SpiNor::new(SpiNorConfig::default());
        spi(&mut f, 0, &[0x06]);
        spi(&mut f, 0, &[0xD8, 0, 0, 0]);
        assert!(f.busy(149 * PS_PER_MS));
        assert!(!f.busy(150 * PS_PER_MS));
        spi(&mut f, PS_PER_MS, &[0x06]);
        assert!(f.problems().iter().any(|(_, s)| s.contains("busy")));
    }

    /// Flash holding 1, 2, 3, 4 at address 0.
    fn flash_1234() -> SpiNor {
        SpiNor::from_bytes(
            SpiNorConfig {
                times: NorTimes::instant(),
                ..Default::default()
            },
            &[1, 2, 3, 4],
        )
    }

    /// `flash_1234` with QE set through 01 with two bytes.
    fn flash_1234_qe() -> SpiNor {
        let mut f = flash_1234();
        f.transfer(
            0,
            xfer((Some(0x06), None), ((1, 1), None, 0), FlashData::None),
        );
        f.transfer(
            0,
            xfer(
                (Some(0x01), None),
                ((1, 1), None, 0),
                FlashData::Write(&[0, SR2_QE]),
            ),
        );
        f
    }

    // TRLC-LINKS: REQ-SIM-031
    #[test]
    fn quad_read_needs_qe() {
        let mut f = flash_1234();
        let mut b = [0u8; 4];
        f.transfer(
            0,
            xfer(
                (Some(0xEB), Some((0, 3))),
                ((4, 4), Some((0xA0, 1)), 4),
                FlashData::Read(&mut b),
            ),
        );
        assert_eq!(b, [0xFF; 4]); // QE = 0
        assert_eq!(flash_1234_qe().status2(), SR2_QE);
    }

    // TRLC-LINKS: REQ-SIM-031
    #[test]
    fn continuous_mode_keeps_opcode() {
        let mut f = flash_1234_qe();
        let p0 = f.problems().len();
        let mut b = [0u8; 4];
        f.transfer(
            2000,
            xfer(
                (Some(0xEB), Some((1, 3))),
                ((4, 4), Some((0xA5, 1)), 4),
                FlashData::Read(&mut b),
            ),
        );
        assert_eq!(b, [2, 3, 4, 0xFF]);
        assert!(f.continuous_mode());
        // next frame without opcode
        f.transfer(
            2000,
            xfer(
                (None, Some((0, 3))),
                ((4, 4), Some((0xFF, 1)), 4),
                FlashData::Read(&mut b),
            ),
        );
        assert_eq!(b, [1, 2, 3, 4]);
        assert!(!f.continuous_mode());
        assert_eq!(f.problems().len(), p0, "{:?}", f.problems());
    }

    // TRLC-LINKS: REQ-SIM-031
    #[test]
    fn wrong_dummy_count_is_reported() {
        let mut f = flash_1234_qe();
        let p0 = f.problems().len();
        let mut b = [0u8; 4];
        f.transfer(
            2000,
            xfer(
                (Some(0x6B), Some((0, 3))),
                ((1, 4), None, 6),
                FlashData::Read(&mut b),
            ),
        );
        assert_eq!(f.problems().len(), p0 + 1);
    }

    // TRLC-LINKS: REQ-SIM-031
    #[test]
    fn four_byte_addressing_and_reset() {
        let mut f = SpiNor::new(SpiNorConfig {
            size: 32 << 20,
            times: NorTimes::instant(),
            ..Default::default()
        });
        spi(&mut f, 0, &[0x06]);
        spi(&mut f, 0, &[0x12, 0x01, 0x00, 0x00, 0x00, 0x5A]); // 4-byte PP at 16 MiB
        let mut b = [0u8; 1];
        f.transfer(
            2000,
            xfer(
                (Some(0x13), Some((0x0100_0000, 4))),
                ((1, 1), None, 0),
                FlashData::Read(&mut b),
            ),
        );
        assert_eq!(b[0], 0x5A);
        spi(&mut f, 2000, &[0xB7]);
        assert!(f.four_byte_mode());
        assert_eq!(spi(&mut f, 2000, &[0x03, 0x01, 0, 0, 0, 0])[5], 0x5A);
        spi(&mut f, 2000, &[0x66]);
        spi(&mut f, 2000, &[0x99]);
        assert!(!f.four_byte_mode());
    }

    // TRLC-LINKS: REQ-SIM-031
    #[test]
    fn block_protect_refuses() {
        let mut f = flash();
        spi(&mut f, 0, &[0x06]);
        spi(&mut f, 0, &[0x01, 0x1C]);
        spi(&mut f, 2000, &[0x06]);
        spi(&mut f, 2000, &[0x20, 0, 0, 0]);
        assert!(f.problems().iter().any(|(_, s)| s.contains("protect")));
        assert_eq!(f.erases, 0);
    }
}
