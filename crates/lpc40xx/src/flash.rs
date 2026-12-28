// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! On-chip flash, RAMs, code read protection and the IAP flash services of the boot ROM
//! (UM10470 chapter 37, UM10562 chapter 38; same commands and codes in both).
//!
//! The ROM code itself is not public; IAP is high-level emulated from the documented command
//! table (§37.8): the board hooks execution of 0x1FFF_1FF0 and calls [`Mem::iap`], which reads
//! the command table at r0 and writes the result table at r1. Flash timing from the data sheet
//! (LPC178x/7x Table 15): erase 100 ms per erase operation (one sector or several consecutive
//! sectors), programming 1 ms per 256 bytes.
//!
//! Code read protection (§37.6): the word at 0x2FC selects CRP1/2/3; it takes effect after a
//! power cycle, so [`Mem::latch_crp`] is called at power-on only. CRP3 (and the NO_ISP pattern
//! that other NXP families define) can make a part unrecoverable without a working
//! application: they are reported with `Severity::Danger` whenever they appear in flash.

use crate::diag::Diag;
use sim_core::{Ps, PS_PER_MS};

pub const SRAM_BASE: u32 = 0x1000_0000;
pub const PSRAM_BASE: u32 = 0x2000_0000;
pub const CRP_ADDR: u32 = 0x2FC;

pub const CRP1: u32 = 0x1234_5678;
pub const CRP2: u32 = 0x8765_4321;
pub const CRP3: u32 = 0x4321_8765;
/// "NO_ISP" pattern of other NXP Cortex-M families (LPC11xx/13xx); not defined in UM10470 or
/// UM10562.
pub const NO_ISP: u32 = 0x4E69_7370;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Crp {
    None,
    Crp1,
    Crp2,
    Crp3,
}

/// IAP / ISP status codes (UM10470 Tables 751, 762).
pub mod code {
    pub const CMD_SUCCESS: u32 = 0;
    pub const INVALID_COMMAND: u32 = 1;
    pub const SRC_ADDR_ERROR: u32 = 2;
    pub const DST_ADDR_ERROR: u32 = 3;
    pub const SRC_ADDR_NOT_MAPPED: u32 = 4;
    pub const DST_ADDR_NOT_MAPPED: u32 = 5;
    pub const COUNT_ERROR: u32 = 6;
    pub const INVALID_SECTOR: u32 = 7;
    pub const SECTOR_NOT_BLANK: u32 = 8;
    pub const SECTOR_NOT_PREPARED: u32 = 9;
    pub const COMPARE_ERROR: u32 = 10;
    pub const BUSY: u32 = 11;
    pub const PARAM_ERROR: u32 = 12;
    pub const ADDR_ERROR: u32 = 13;
    pub const ADDR_NOT_MAPPED: u32 = 14;
    pub const CMD_LOCKED: u32 = 15;
    pub const INVALID_CODE: u32 = 16;
    pub const INVALID_BAUD_RATE: u32 = 17;
    pub const INVALID_STOP_BIT: u32 = 18;
    pub const CODE_READ_PROTECTION_ENABLED: u32 = 19;
}

/// Values the boot ROM returns that the manuals do not give.
#[derive(Clone, Copy, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct RomIds {
    /// Boot code version (major, minor), IAP 55 / ISP K.
    pub boot_version: (u8, u8),
    /// Device serial number, IAP 58 / ISP N.
    pub serial: [u32; 4],
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Mem {
    pub flash: Vec<u8>,
    pub sram: Vec<u8>,
    pub psram: Vec<u8>,
    prepared: u32,
    /// CRP level latched at the last power-on.
    pub crp: Crp,
    /// Flash erase/program in progress until this time (the CPU is stalled in the IAP call).
    pub busy_until: Ps,
    /// Fill pattern written where the ROM uses RAM (top 32 bytes for IAP, §37.3.2.10).
    pub clobber: Option<u8>,
    /// Flash signature generator (§37.10).
    pub fms_start: u32,
    pub fms_stop: u32,
    pub fms_w: [u32; 4],
    pub fms_done_at: Option<Ps>,
}

// TRLC-LINKS: REQ-SIM-014
/// Number of sectors for a flash size, and the sector of an address (UM10470 Table 732).
pub fn sector_of(addr: u32) -> u32 {
    if addr < 0x1_0000 {
        addr >> 12
    } else {
        16 + ((addr - 0x1_0000) >> 15)
    }
}

// TRLC-LINKS: REQ-SIM-014
pub fn sector_range(s: u32) -> (u32, u32) {
    if s < 16 {
        (s << 12, (s + 1) << 12)
    } else {
        (0x1_0000 + ((s - 16) << 15), 0x1_0000 + ((s - 15) << 15))
    }
}

impl Mem {
    // TRLC-LINKS: REQ-SIM-014
    pub fn new(flash_size: u32, sram_size: u32, psram_size: u32) -> Self {
        Mem {
            flash: vec![0xFF; flash_size as usize],
            sram: vec![0; sram_size as usize],
            psram: vec![0; psram_size as usize],
            prepared: 0,
            crp: Crp::None,
            busy_until: 0,
            clobber: Some(0xCD),
            fms_start: 0,
            fms_stop: 0,
            fms_w: [0; 4],
            fms_done_at: None,
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    pub fn sectors(&self) -> u32 {
        sector_of(self.flash.len() as u32 - 1) + 1
    }

    // TRLC-LINKS: REQ-SIM-014
    pub fn word(&self, addr: u32) -> Option<u32> {
        let b = self.slice(addr, 4)?;
        Some(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Flash, local SRAM or peripheral SRAM bytes.
    pub fn slice(&self, addr: u32, len: u32) -> Option<&[u8]> {
        let (v, base): (&Vec<u8>, u32) = if (addr as u64 + len as u64) <= self.flash.len() as u64 {
            (&self.flash, 0)
        } else if addr >= SRAM_BASE {
            if addr - SRAM_BASE + len <= self.sram.len() as u32 {
                (&self.sram, SRAM_BASE)
            } else if addr >= PSRAM_BASE && addr - PSRAM_BASE + len <= self.psram.len() as u32 {
                (&self.psram, PSRAM_BASE)
            } else {
                return None;
            }
        } else {
            return None;
        };
        let o = (addr - base) as usize;
        Some(&v[o..o + len as usize])
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Local or peripheral SRAM (the "on-chip RAM" of §37.3.2.7).
    pub fn ram_mut(&mut self, addr: u32, len: u32) -> Option<&mut [u8]> {
        if addr >= PSRAM_BASE {
            let o = (addr - PSRAM_BASE) as usize;
            if o + len as usize <= self.psram.len() {
                return Some(&mut self.psram[o..o + len as usize]);
            }
        } else if addr >= SRAM_BASE {
            let o = (addr - SRAM_BASE) as usize;
            if o + len as usize <= self.sram.len() {
                return Some(&mut self.sram[o..o + len as usize]);
            }
        }
        None
    }

    // TRLC-LINKS: REQ-SIM-014
    pub fn is_ram(&self, addr: u32, len: u32) -> bool {
        in_region((addr, len), (SRAM_BASE, self.sram.len()))
            || in_region((addr, len), (PSRAM_BASE, self.psram.len()))
    }

    // TRLC-LINKS: REQ-SIM-014
    pub fn is_flash(&self, addr: u32, len: u32) -> bool {
        addr as u64 + len as u64 <= self.flash.len() as u64
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// Decode the CRP word currently in flash (UM10470 Table 733).
    pub fn crp_in_flash(&self) -> (Crp, u32) {
        let w = self.word(CRP_ADDR).unwrap_or(0xFFFF_FFFF);
        let c = match w {
            CRP1 => Crp::Crp1,
            CRP2 => Crp::Crp2,
            CRP3 => Crp::Crp3,
            _ => Crp::None,
        };
        (c, w)
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// Check the CRP word and report it; called after every flash change and at power-on.
    pub fn check_crp(&self, now: Ps, diag: &mut Diag) {
        let (c, w) = self.crp_in_flash();
        match c {
            Crp::Crp3 => diag.danger(now, "crp.crp3", format!(
                "flash word 0x2FC = {w:#010x} (CRP3): after the next power cycle ISP entry by P2.10 and the debugger \
                 are disabled for good while sector 0 holds valid code (UM10470 Table 733/734). A real unit \
                 could then only be reprogrammed by this firmware itself"
            )),
            Crp::Crp2 => diag.danger(now, "crp.crp2", format!(
                "flash word 0x2FC = {w:#010x} (CRP2): ISP may only erase the whole flash; debugger disabled"
            )),
            Crp::Crp1 => diag.warn(now, "crp.crp1", format!(
                "flash word 0x2FC = {w:#010x} (CRP1): debugger disabled, restricted ISP"
            )),
            Crp::None if w == NO_ISP => diag.danger(now, "crp.no_isp", format!(
                "flash word 0x2FC = {w:#010x} (NO_ISP pattern of other NXP families): not defined for LPC177x/8x \
                 or LPC407x/8x (treated as no CRP), but a part that honoured it would ignore P2.10"
            )),
            Crp::None => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    pub fn latch_crp(&mut self, now: Ps, diag: &mut Diag) {
        self.check_crp(now, diag);
        self.crp = self.crp_in_flash().0;
        self.prepared = 0;
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// Valid user code: words 0-7 of sector 0 sum to 0 (UM10470 §37.3.1.1).
    pub fn valid_user_code(&self) -> bool {
        (0..8)
            .map(|i| self.word(4 * i).unwrap())
            .fold(0u32, |a, b| a.wrapping_add(b))
            == 0
    }

    // TRLC-LINKS: REQ-SIM-014
    fn sector_ok(&self, start: u32, end: u32) -> bool {
        start <= end && end < self.sectors()
    }

    // ------------------------------------------------------------ flash operations

    // TRLC-LINKS: REQ-SIM-014
    pub fn prepare(&mut self, start: u32, end: u32) -> u32 {
        if !self.sector_ok(start, end) {
            return code::INVALID_SECTOR;
        }
        for s in start..=end {
            self.prepared |= 1 << s;
        }
        code::CMD_SUCCESS
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Erase sectors; returns (status, duration).
    pub fn erase(&mut self, start: u32, end: u32) -> (u32, Ps) {
        if !self.sector_ok(start, end) {
            return (code::INVALID_SECTOR, 0);
        }
        if !self.all_prepared(start, end) {
            return (code::SECTOR_NOT_PREPARED, 0);
        }
        for s in start..=end {
            let (lo, hi) = sector_range(s);
            self.flash[lo as usize..hi as usize].fill(0xFF);
            self.prepared &= !(1 << s);
        }
        (code::CMD_SUCCESS, 100 * PS_PER_MS)
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Every sector in `start..=end` is prepared for writing.
    fn all_prepared(&self, start: u32, end: u32) -> bool {
        (start..=end).all(|s| self.prepared & (1 << s) != 0)
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Copy RAM to flash (§37.8.2 checks in the table's order); programming can only clear bits.
    pub fn copy_ram_to_flash(&mut self, dst: u32, src: u32, n: u32) -> (u32, Ps) {
        if let Some(e) = self.copy_args_error(dst, src, n) {
            return (e, 0);
        }
        let (s0, s1) = (sector_of(dst), sector_of(dst + n - 1));
        if !self.all_prepared(s0, s1) {
            return (code::SECTOR_NOT_PREPARED, 0);
        }
        let data = self.slice(src, n).unwrap().to_vec();
        for (i, b) in data.iter().enumerate() {
            self.flash[dst as usize + i] &= b;
        }
        for s in s0..=s1 {
            self.prepared &= !(1 << s);
        }
        (code::CMD_SUCCESS, (n as Ps / 256) * PS_PER_MS)
    }

    // TRLC-LINKS: REQ-SIM-014
    /// The first failing argument check of Copy RAM to flash (§37.8.2), in the table's order.
    fn copy_args_error(&self, dst: u32, src: u32, n: u32) -> Option<u32> {
        if src & 3 != 0 {
            return Some(code::SRC_ADDR_ERROR);
        }
        if dst & 0xFF != 0 {
            return Some(code::DST_ADDR_ERROR);
        }
        if !matches!(n, 256 | 512 | 1024 | 4096) {
            return Some(code::COUNT_ERROR);
        }
        if !self.is_ram(src, n) {
            return Some(code::SRC_ADDR_NOT_MAPPED);
        }
        if !self.is_flash(dst, n) {
            return Some(code::DST_ADDR_NOT_MAPPED);
        }
        None
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Blank check: (status, offset of first non-blank word, its contents).
    pub fn blank_check(&self, start: u32, end: u32) -> (u32, u32, u32) {
        if !self.sector_ok(start, end) {
            return (code::INVALID_SECTOR, 0, 0);
        }
        match (start..=end).find_map(|s| self.first_non_blank(s)) {
            Some((a, w)) => (code::SECTOR_NOT_BLANK, a, w),
            None => (code::CMD_SUCCESS, 0, 0),
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// (offset, contents) of the first word of sector `s` that is not erased.
    fn first_non_blank(&self, s: u32) -> Option<(u32, u32)> {
        let (lo, hi) = sector_range(s);
        (lo..hi)
            .step_by(4)
            .map(|a| (a, self.word(a).unwrap()))
            .find(|&(_, w)| w != 0xFFFF_FFFF)
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Compare (§37.8.8): (status, offset of first mismatch).
    pub fn compare(&self, a: u32, b: u32, n: u32) -> (u32, u32) {
        if a & 3 != 0 || b & 3 != 0 {
            return (code::ADDR_ERROR, 0);
        }
        if n & 3 != 0 {
            return (code::COUNT_ERROR, 0);
        }
        let (Some(x), Some(y)) = (self.slice(a, n), self.slice(b, n)) else {
            return (code::ADDR_NOT_MAPPED, 0);
        };
        for i in (0..n as usize).step_by(4) {
            if x[i..i + 4] != y[i..i + 4] {
                return (code::COMPARE_ERROR, i as u32);
            }
        }
        (code::CMD_SUCCESS, 0)
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    fn clobber_top(&mut self) {
        if let Some(p) = self.clobber {
            let n = self.sram.len();
            self.sram[n - 32..].fill(p);
        }
    }

    /// IAP call (UM10470 §37.8): command table at `r0`, result table at `r1`. Returns the
    /// time the call takes, and whether the ROM re-invokes ISP (command 57).
    // TRLC-LINKS: REQ-SIM-014
    pub fn iap(
        &mut self,
        (now, diag): (Ps, &mut Diag),
        (r0, r1): (u32, u32),
        ids: (u32, &RomIds),
    ) -> IapOutcome {
        let Some(cmd) = self.iap_command(r0) else {
            diag.warn(
                now,
                "iap.table",
                format!("IAP command table at {r0:#x} not in RAM"),
            );
            return IapOutcome {
                duration: 0,
                reinvoke_isp: false,
            };
        };
        let reinvoke = cmd[0] == 57;
        let (res, dur) = self.iap_run((now, &mut *diag), &cmd, ids);
        check_iap_cclk((now, &mut *diag), &cmd);
        diag.trace(
            now,
            format!("IAP {} {:?} -> {:?}", cmd[0], &cmd[1..5], &res[..2]),
        );
        if !reinvoke {
            self.store_iap_result((now, diag), r1, &res);
        }
        self.busy_until = now + dur;
        IapOutcome {
            duration: dur,
            reinvoke_isp: reinvoke,
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// The six command table words at `r0`; None when the first is not readable.
    fn iap_command(&self, r0: u32) -> Option<[u32; 6]> {
        let mut cmd = [self.word(r0)?; 6];
        for (i, c) in cmd.iter_mut().enumerate().skip(1) {
            *c = self.word(r0 + 4 * i as u32).unwrap_or(0);
        }
        Some(cmd)
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Execute one IAP command: (result table, duration).
    fn iap_run(
        &mut self,
        (now, diag): (Ps, &mut Diag),
        cmd: &[u32; 6],
        ids: (u32, &RomIds),
    ) -> ([u32; 5], Ps) {
        match cmd[0] {
            50..=53 | 56 => self.iap_flash((now, diag), cmd),
            54 | 55 | 57 | 58 => (iap_ids(cmd[0], ids), 0),
            c => {
                diag.warn(
                    now,
                    &format!("iap.cmd.{c}"),
                    format!("IAP command {c} is not defined"),
                );
                ([code::INVALID_COMMAND, 0, 0, 0, 0], 0)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// IAP flash commands: prepare (50), copy (51), erase (52), blank check (53), compare (56).
    fn iap_flash(&mut self, (now, diag): (Ps, &mut Diag), cmd: &[u32; 6]) -> ([u32; 5], Ps) {
        match cmd[0] {
            50 => ([self.prepare(cmd[1], cmd[2]), 0, 0, 0, 0], 0),
            51 => {
                let (s, d) = self.copy_ram_to_flash(cmd[1], cmd[2], cmd[3]);
                if s == code::CMD_SUCCESS {
                    self.clobber_top();
                    self.check_crp(now, diag);
                }
                ([s, 0, 0, 0, 0], d)
            }
            52 => {
                let (s, d) = self.erase(cmd[1], cmd[2]);
                if s == code::CMD_SUCCESS {
                    self.clobber_top();
                }
                ([s, 0, 0, 0, 0], d)
            }
            53 => {
                let (s, o, w) = self.blank_check(cmd[1], cmd[2]);
                ([s, o, w, 0, 0], 0)
            }
            _ => {
                let (s, o) = self.compare(cmd[1], cmd[2], cmd[3]);
                ([s, o, 0, 0, 0], 0)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Write the IAP result table at `r1` (a missing table is reported once).
    fn store_iap_result(&mut self, (now, diag): (Ps, &mut Diag), r1: u32, res: &[u32; 5]) {
        for (i, r) in res.iter().enumerate() {
            match self.ram_mut(r1 + 4 * i as u32, 4) {
                Some(b) => b.copy_from_slice(&r.to_le_bytes()),
                None if i == 0 => diag.warn(
                    now,
                    "iap.result",
                    format!("IAP result table at {r1:#x} not in RAM"),
                ),
                None => {}
            }
        }
    }

    // ------------------------------------------------------------ signature (§37.10)

    // TRLC-LINKS: REQ-SIM-014
    /// 128-bit signature over flash words `start..=stop` (16-byte units), Fig 174.
    pub fn signature(&self, start: u32, stop: u32) -> [u32; 4] {
        let mut sign: u128 = 0;
        for a in start..=stop {
            let o = (a as usize) * 16;
            if o + 16 > self.flash.len() {
                break;
            }
            let mut b = [0u8; 16];
            b.copy_from_slice(&self.flash[o..o + 16]);
            let q = u128::from_le_bytes(b);
            let fb = (sign & 1) ^ ((sign >> 2) & 1) ^ ((sign >> 27) & 1) ^ ((sign >> 29) & 1);
            sign = (q ^ (sign >> 1)) & !(1u128 << 127) | ((((q >> 127) & 1) ^ fb) << 127);
        }
        [
            sign as u32,
            (sign >> 32) as u32,
            (sign >> 64) as u32,
            (sign >> 96) as u32,
        ]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct IapOutcome {
    pub duration: Ps,
    pub reinvoke_isp: bool,
}

// TRLC-LINKS: REQ-SIM-014
/// `addr..addr + len` lies inside the memory at `base` of `size` bytes.
fn in_region((addr, len): (u32, u32), (base, size): (u32, usize)) -> bool {
    let (a, l) = (addr as u64, len as u64);
    a >= base as u64 && a + l <= base as u64 + size as u64
}

// TRLC-LINKS: REQ-SIM-014
/// IAP identification commands: part ID (54), boot code version (55), re-invoke ISP (57),
/// serial number (58).
fn iap_ids(cmd: u32, (part_id, ids): (u32, &RomIds)) -> [u32; 5] {
    let mut res = [code::CMD_SUCCESS, 0, 0, 0, 0];
    match cmd {
        54 => res[1] = part_id,
        55 => res[1] = (ids.boot_version.0 as u32) << 8 | ids.boot_version.1 as u32,
        58 => res[1..5].copy_from_slice(&ids.serial),
        _ => {}
    }
    res
}

// TRLC-LINKS: REQ-SIM-014, REQ-SIM-009
/// IAP copy (51) and erase (52) take the CCLK in kHz; 0 is reported.
fn check_iap_cclk((now, diag): (Ps, &mut Diag), cmd: &[u32; 6]) {
    let cclk = match cmd[0] {
        51 => cmd[4],
        52 => cmd[3],
        _ => return,
    };
    if cclk == 0 {
        diag.warn(
            now,
            "iap.cclk",
            "IAP flash command with CCLK (kHz) parameter 0",
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diag::Severity;

    fn d() -> Diag {
        let mut d = Diag::new();
        d.echo = false;
        d
    }

    // TRLC-LINKS: REQ-SIM-014
    #[test]
    fn sectors() {
        assert_eq!(sector_range(15), (0xF000, 0x1_0000));
        assert_eq!(sector_range(17), (0x1_8000, 0x2_0000));
        assert_eq!(sector_of(0x1_FFFF), 17);
        let m = Mem::new(128 << 10, 32 << 10, 8 << 10);
        assert_eq!(m.sectors(), 18);
    }

    // TRLC-LINKS: REQ-SIM-014
    #[test]
    fn iap_prepare_erase_copy_compare() {
        let mut m = Mem::new(128 << 10, 32 << 10, 8 << 10);
        let mut dg = d();
        let ids = RomIds::default();
        let cmd = SRAM_BASE + 0x100;
        let res = SRAM_BASE + 0x200;
        let put = |m: &mut Mem, w: &[u32]| {
            for (i, x) in w.iter().enumerate() {
                m.ram_mut(cmd + 4 * i as u32, 4)
                    .unwrap()
                    .copy_from_slice(&x.to_le_bytes());
            }
        };
        let get = |m: &Mem, i: u32| m.word(res + 4 * i).unwrap();
        // erase without prepare
        put(&mut m, &[52, 2, 3, 96_000]);
        m.iap((0, &mut dg), (cmd, res), (0x2701_1132, &ids));
        assert_eq!(get(&m, 0), code::SECTOR_NOT_PREPARED);
        put(&mut m, &[50, 2, 3]);
        m.iap((0, &mut dg), (cmd, res), (0x2701_1132, &ids));
        assert_eq!(get(&m, 0), 0);
        put(&mut m, &[52, 2, 3, 96_000]);
        let o = m.iap((0, &mut dg), (cmd, res), (0x2701_1132, &ids));
        assert_eq!(get(&m, 0), 0);
        assert_eq!(o.duration, 100 * PS_PER_MS);
        // copy 256 bytes from 0x1000_1000 to 0x2000
        for i in 0..256u32 {
            m.ram_mut(SRAM_BASE + 0x1000 + i, 1).unwrap()[0] = i as u8;
        }
        put(&mut m, &[50, 2, 2]);
        m.iap((0, &mut dg), (cmd, res), (0, &ids));
        put(&mut m, &[51, 0x2000, SRAM_BASE + 0x1000, 256, 96_000]);
        let o = m.iap((0, &mut dg), (cmd, res), (0, &ids));
        assert_eq!(get(&m, 0), 0);
        assert_eq!(o.duration, PS_PER_MS);
        assert_eq!(m.flash[0x2000 + 77], 77);
        // sector protected again after the copy
        put(&mut m, &[51, 0x2100, SRAM_BASE + 0x1000, 256, 96_000]);
        m.iap((0, &mut dg), (cmd, res), (0, &ids));
        assert_eq!(get(&m, 0), code::SECTOR_NOT_PREPARED);
        put(&mut m, &[56, 0x2000, SRAM_BASE + 0x1000, 256]);
        m.iap((0, &mut dg), (cmd, res), (0, &ids));
        assert_eq!(get(&m, 0), 0);
        put(&mut m, &[53, 2, 2]);
        m.iap((0, &mut dg), (cmd, res), (0, &ids));
        assert_eq!((get(&m, 0), get(&m, 1)), (code::SECTOR_NOT_BLANK, 0x2000));
        put(&mut m, &[54]);
        m.iap((0, &mut dg), (cmd, res), (0x2701_1132, &ids));
        assert_eq!(get(&m, 1), 0x2701_1132);
        // copy errors in table order
        put(&mut m, &[51, 0x2001, SRAM_BASE + 2, 100, 0]);
        m.iap((0, &mut dg), (cmd, res), (0, &ids));
        assert_eq!(get(&m, 0), code::SRC_ADDR_ERROR);
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    #[test]
    fn crp_reporting() {
        let mut m = Mem::new(128 << 10, 32 << 10, 8 << 10);
        let mut dg = d();
        m.flash[0x2FC..0x300].copy_from_slice(&CRP3.to_le_bytes());
        m.latch_crp(0, &mut dg);
        assert_eq!(m.crp, Crp::Crp3);
        assert!(dg.at_least(Severity::Danger).any(|r| r.key == "crp.crp3"));
        m.flash[0x2FC..0x300].copy_from_slice(&NO_ISP.to_le_bytes());
        m.latch_crp(0, &mut dg);
        assert_eq!(m.crp, Crp::None);
        assert!(dg.has("crp.no_isp"));
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    #[test]
    fn valid_user_code_checksum() {
        let mut m = Mem::new(128 << 10, 32 << 10, 8 << 10);
        assert!(!m.valid_user_code());
        let w = [0x1000_7FE0u32, 0xE5, 0x101, 0x103, 0, 0, 0];
        let s = w.iter().fold(0u32, |a, b| a.wrapping_add(*b));
        for (i, x) in w.iter().chain([0u32.wrapping_sub(s)].iter()).enumerate() {
            m.flash[4 * i..4 * i + 4].copy_from_slice(&x.to_le_bytes());
        }
        assert!(m.valid_user_code());
    }
}
