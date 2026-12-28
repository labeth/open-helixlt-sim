// ENGMODEL-OWNER-UNIT: FU-DEVICES
//! An eMMC 5.0 device (JEDEC JESD84-B50; the 4.5 behaviour of JESD84-B45 is a subset) on the
//! SD/MMC bus, at command/block level ([`SdCard`]).
//!
//! Modelled: the device state machine (§6.4-6.6: idle, ready, ident, stby, tran, data, rcv, prg,
//! dis, ina, slp, plus pre-idle/boot), the card-identification sequence with OCR busy, byte vs
//! sector addressing by capacity (§6.6.3, OCR access mode), CID/CSD (§7.2, §7.3) with CRC7,
//! EXT_CSD (§7.4) read with CMD8 and written with CMD6 SWITCH (§6.6.1) in its three access
//! modes, R1 card status with its error bits and clear-by-read rules (§6.13, Table 68 in B50),
//! the data commands (CMD16/17/18/23/24/25, CMD12), erase/trim (CMD35/36/38, §6.6.9), temporary
//! write protection (CMD28/29/30/31, §6.6.11) and boot-partition write protection (BOOT_WP),
//! partition access through PARTITION_CONFIG (boot 1/2, RPMB, user; §6.2.4), alternative boot
//! (CMD0 0xFFFFFFFA from pre-idle, §6.3.4), sleep (CMD5), bus test (CMD19/CMD14, §6.4.5) and an
//! RPMB stub that answers every authenticated request with "authentication key not yet
//! programmed" (§6.6.22). SD-only and SDIO commands get no response (the host sees RTO).
//!
//! Section numbers are those of JESD84-B50; the field positions are the same in B451/B50/B51.
//! Not modelled: HS200/HS400 tuning (CMD21), packed commands, command queuing, cache, BKOPS,
//! HPI, field firmware update, enhanced/GP partition creation, lock/unlock (CMD42; class 7 is
//! not advertised), CRC errors (the host checks CRC; `crc_ok` is always true).
//!
//! Fault injection: user-area sectors that return an uncorrectable read error
//! ([`Emmc::set_read_errors`]).
//!
//! Identification values are generic placeholders: manufacturer ID 0x00 and OEM ID 0x00 are
//! not assigned to anyone (JEDEC assigns MIDs on request), product name "SIMMMC".

use crate::emmc_fault::{BusModes, CommandFault, Fault, FaultKind, Faults, OddWrite, ANY_SECTOR};
use crate::store::{CowStore, Reader};
use sim_core::sd::{SdCard, SdCmdResult, SdDataError, SdResponse};
use sim_core::{Ps, PS_PER_MS, PS_PER_US};
use std::path::Path;

pub const SECTOR: usize = 512;

// R1 card status bits (§6.13).
pub const ST_ADDRESS_OUT_OF_RANGE: u32 = 1 << 31;
pub const ST_ADDRESS_MISALIGN: u32 = 1 << 30;
pub const ST_BLOCK_LEN_ERROR: u32 = 1 << 29;
pub const ST_ERASE_SEQ_ERROR: u32 = 1 << 28;
pub const ST_ERASE_PARAM: u32 = 1 << 27;
pub const ST_WP_VIOLATION: u32 = 1 << 26;
pub const ST_COM_CRC_ERROR: u32 = 1 << 23;
pub const ST_ILLEGAL_COMMAND: u32 = 1 << 22;
/// The device's internal ECC failed to correct the data (detected during execution, so it is
/// reported in the next response).
pub const ST_DEVICE_ECC_FAILED: u32 = 1 << 21;
pub const ST_ERROR: u32 = 1 << 19;
pub const ST_WP_ERASE_SKIP: u32 = 1 << 15;
pub const ST_ERASE_RESET: u32 = 1 << 13;
pub const ST_READY_FOR_DATA: u32 = 1 << 8;
pub const ST_SWITCH_ERROR: u32 = 1 << 7;
pub const ST_APP_CMD: u32 = 1 << 5;

// OCR (§7.1).
pub const OCR_BUSY_DONE: u32 = 1 << 31;
pub const OCR_SECTOR_MODE: u32 = 2 << 29;
/// 1.70-1.95 V and 2.7-3.6 V.
pub const OCR_VOLTAGES: u32 = 0x00FF_8080;

// EXT_CSD byte indices (§7.4).
pub mod ext {
    pub const FLUSH_CACHE: usize = 32;
    pub const CACHE_CTRL: usize = 33;
    pub const POWER_OFF_NOTIFICATION: usize = 34;
    pub const PARTITION_SUPPORT: usize = 160;
    pub const RPMB_SIZE_MULT: usize = 168;
    pub const USER_WP: usize = 171;
    pub const BOOT_WP: usize = 173;
    pub const BOOT_WP_STATUS: usize = 174;
    pub const ERASE_GROUP_DEF: usize = 175;
    pub const BOOT_BUS_CONDITIONS: usize = 177;
    pub const BOOT_CONFIG_PROT: usize = 178;
    pub const PARTITION_CONFIG: usize = 179;
    pub const ERASED_MEM_CONT: usize = 181;
    pub const BUS_WIDTH: usize = 183;
    pub const HS_TIMING: usize = 185;
    pub const POWER_CLASS: usize = 187;
    pub const CMD_SET_REV: usize = 189;
    pub const CMD_SET: usize = 191;
    pub const EXT_CSD_REV: usize = 192;
    pub const CSD_STRUCTURE: usize = 194;
    pub const DEVICE_TYPE: usize = 196;
    pub const PARTITION_SWITCH_TIME: usize = 199;
    pub const SEC_COUNT: usize = 212;
    pub const HC_WP_GRP_SIZE: usize = 221;
    pub const ERASE_TIMEOUT_MULT: usize = 223;
    pub const HC_ERASE_GRP_SIZE: usize = 224;
    pub const BOOT_SIZE_MULT: usize = 226;
    pub const BOOT_INFO: usize = 228;
    pub const SEC_FEATURE_SUPPORT: usize = 231;
    pub const TRIM_MULT: usize = 232;
    pub const GENERIC_CMD6_TIME: usize = 248;
    pub const PRE_EOL_INFO: usize = 267;
    pub const DEVICE_LIFE_TIME_EST_TYP_A: usize = 268;
    pub const DEVICE_LIFE_TIME_EST_TYP_B: usize = 269;
    pub const S_CMD_SET: usize = 504;
}

/// Device states (§6.4, CURRENT_STATE codes in R1 bits 12:9).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum State {
    PreIdle,
    Idle,
    Ready,
    Ident,
    Stby,
    Tran,
    Data,
    Rcv,
    Prg,
    Dis,
    Btst,
    Slp,
    /// Inactive: ignores everything until power cycle.
    Ina,
    /// Sending the boot partition (alternative boot).
    Boot,
}

impl State {
    // TRLC-LINKS: REQ-SIM-018
    pub fn code(self) -> u32 {
        // CURRENT_STATE codes in declaration order; pre-idle, boot and ina read as idle.
        const CODES: [u32; 14] = [0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 0, 0];
        CODES[self as usize]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Partition {
    User,
    Boot1,
    Boot2,
    Rpmb,
}

/// CID fields (§7.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Cid {
    pub mid: u8,
    /// 0 = removable device, 1 = BGA (discrete embedded), 2 = POP.
    pub cbx: u8,
    pub oid: u8,
    pub pnm: [u8; 6],
    pub prv: u8,
    pub psn: u32,
    /// Manufacturing date: month in bits 7:4, year offset in bits 3:0 (§7.2.8).
    pub mdt: u8,
}

impl Default for Cid {
    // TRLC-LINKS: REQ-SIM-018
    fn default() -> Self {
        Cid {
            mid: 0x00,
            cbx: 1,
            oid: 0x00,
            pnm: *b"SIMMMC",
            prv: 0x10,
            psn: 0x0000_0001,
            mdt: 0x10,
        }
    }
}

/// Timing of the device (typical values; all configurable).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct EmmcTiming {
    /// OCR stays busy for this long after the first CMD1 (device power-up initialisation).
    pub power_up: Ps,
    /// CMD1 answers busy at least this many times.
    pub min_busy_polls: u32,
    /// R1b busy after CMD6 SWITCH (other than PARTITION_CONFIG).
    pub switch_busy: Ps,
    /// R1b busy after a PARTITION_CONFIG switch.
    pub partition_switch: Ps,
    /// Access time before the first data block of a read (NAC; for the host's timing).
    pub read_access: Ps,
    /// Programming busy after each written block.
    pub write_block: Ps,
    /// Busy of CMD38 per erase command.
    pub erase: Ps,
    /// R1b busy of CMD7 select, CMD5 sleep/awake, CMD12 after a read.
    pub short_busy: Ps,
}

impl Default for EmmcTiming {
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-018
    fn default() -> Self {
        EmmcTiming {
            power_up: 5 * PS_PER_MS,
            min_busy_polls: 1,
            switch_busy: 100 * PS_PER_US,
            partition_switch: 100 * PS_PER_US,
            read_access: 100 * PS_PER_US,
            write_block: 250 * PS_PER_US,
            erase: 5 * PS_PER_MS,
            short_busy: 10 * PS_PER_US,
        }
    }
}

impl EmmcTiming {
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-018
    /// Everything (nearly) instant except one busy CMD1 poll: for tests.
    pub fn fast() -> Self {
        EmmcTiming {
            power_up: 0,
            min_busy_polls: 1,
            switch_busy: 1000,
            partition_switch: 1000,
            read_access: 0,
            write_block: 1000,
            erase: 1000,
            short_busy: 1000,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct EmmcConfig {
    /// User area size in 512-byte sectors.
    pub user_sectors: u64,
    /// Boot partition size in 128 KiB units (each of boot 1 and boot 2); 0 = none.
    pub boot_size_mult: u8,
    /// RPMB size in 128 KiB units; 0 = no RPMB.
    pub rpmb_size_mult: u8,
    pub cid: Cid,
    /// EXT_CSD_REV: 6 = v4.5, 7 = v5.0, 8 = v5.1.
    pub ext_csd_rev: u8,
    /// DEVICE_TYPE (EXT_CSD 196): bit 0 HS 26 MHz, 1 HS 52 MHz, 2 HS DDR 52 MHz 1.8/3 V,
    /// 4 HS200 1.8 V, 6 HS400 1.8 V.
    pub device_type: u8,
    /// HC_ERASE_GRP_SIZE in 512 KiB units.
    pub hc_erase_grp_size: u8,
    /// HC_WP_GRP_SIZE in erase groups.
    pub hc_wp_grp_size: u8,
    /// ERASED_MEM_CONT: value of erased bytes (0x00 or 0xFF).
    pub erased_value: u8,
    pub timing: EmmcTiming,
    /// Respond to CMD55 (APP_CMD) in idle state. eMMC defines CMD55 (class 8), but whether a
    /// device answers it in idle state is not settled (see docs/open-questions.md); default no.
    pub cmd55_in_idle: bool,
    /// Data addresses against the capacity rule ([`EmmcConfig::sector_mode`]): Some(true)
    /// sector, Some(false) byte. A byte argument reaches the first 4 GiB only.
    pub sector_addressing: Option<bool>,
}

impl EmmcConfig {
    // TRLC-LINKS: REQ-SIM-018
    /// A device with `user_bytes` of user area (rounded down to sectors), 4 MiB boot partitions
    /// and 4 MiB RPMB.
    pub fn new(user_bytes: u64) -> Self {
        EmmcConfig {
            user_sectors: user_bytes / SECTOR as u64,
            boot_size_mult: 32,
            rpmb_size_mult: 32,
            cid: Cid::default(),
            ext_csd_rev: 7,
            device_type: 0x07,
            hc_erase_grp_size: 1,
            hc_wp_grp_size: 16,
            erased_value: 0,
            timing: EmmcTiming::default(),
            cmd55_in_idle: false,
            sector_addressing: None,
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    /// Capacities above 2 GiB use sector addressing (§6.6.3: OCR access mode), unless
    /// `sector_addressing` says otherwise.
    pub fn sector_mode(&self) -> bool {
        self.sector_addressing
            .unwrap_or(self.user_sectors * SECTOR as u64 > (2u64 << 30))
    }
}

// TRLC-LINKS: REQ-SIM-018
/// CRC7 (polynomial x^7 + x^3 + 1) over `data`, MSB first (§8.2 / SD spec §4.5).
pub fn crc7(data: &[u8]) -> u8 {
    data.iter().fold(0u8, |crc, &b| crc7_byte(crc, b))
}

// TRLC-LINKS: REQ-SIM-018
/// One byte of the CRC7 shift register, MSB first.
fn crc7_byte(mut crc: u8, b: u8) -> u8 {
    for i in (0..8).rev() {
        let bit = (b >> i) & 1;
        let top = (crc >> 6) & 1;
        crc = (crc << 1) & 0x7F;
        if bit ^ top != 0 {
            crc ^= 0x09;
        }
    }
    crc
}

// TRLC-LINKS: REQ-SIM-018
/// SWITCH access modes (§6.6.1): 1 set bits, 2 clear bits, 3 write byte.
fn switch_value(access: u32, old: u8, value: u8) -> u8 {
    match access {
        1 => old | value,
        2 => old & !value,
        _ => value,
    }
}

// TRLC-LINKS: REQ-SIM-018
/// BOOT_WP_STATUS code of one area for BOOT_WP `w`: 2 permanent, 1 power-on, 0 none.
fn boot_wp_status(w: u8) -> u8 {
    if w & 0x04 != 0 {
        2
    } else {
        (w & 0x01 != 0) as u8
    }
}

// TRLC-LINKS: REQ-SIM-018
/// BUS_WIDTH value supported: 1/4/8 bit SDR always, 4/8 bit DDR with DEVICE_TYPE bit 2.
fn bus_width_ok(v: u8, dt: u8) -> bool {
    match v & 0x0F {
        0..=2 => true,
        5 | 6 => dt & 0x04 != 0,
        _ => false,
    }
}

// TRLC-LINKS: REQ-SIM-018
/// HS_TIMING value supported by DEVICE_TYPE `dt`.
fn hs_timing_ok(v: u8, dt: u8) -> bool {
    match v & 0x0F {
        0 => true,
        1 => dt & 0x03 != 0,
        2 => dt & 0x30 != 0,
        3 => dt & 0xC0 != 0,
        _ => false,
    }
}

// TRLC-LINKS: REQ-SIM-018
/// SEND_WRITE_PROT_TYPE code of a group: 0 none, 1 temporary, 2 power-on, 3 permanent.
fn wp_type_code(t: Option<WpType>) -> u64 {
    match t {
        None => 0,
        Some(WpType::Temporary) => 1,
        Some(WpType::PowerOn) => 2,
        Some(WpType::Permanent) => 3,
    }
}

// TRLC-LINKS: REQ-SIM-018
/// Build a 128-bit register from (msb, lsb, value) fields, fill in CRC7 and the end bit, and
/// return it as RESP words (w[0] = bits 31..0).
fn reg128(fields: &[(u32, u32, u64)]) -> [u32; 4] {
    let mut v: u128 = 0;
    for &(msb, lsb, val) in fields {
        let w = msb - lsb + 1;
        let m: u128 = if w == 128 { !0 } else { (1u128 << w) - 1 };
        v |= (val as u128 & m) << lsb;
    }
    let bytes = v.to_be_bytes();
    let crc = crc7(&bytes[..15]);
    v = (v & !0xFF) | ((crc as u128) << 1) | 1;
    [
        v as u32,
        (v >> 32) as u32,
        (v >> 64) as u32,
        (v >> 96) as u32,
    ]
}

#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Phase {
    None,
    /// Array read: partition, byte position, blocks left (None = open-ended, ends with CMD12).
    Read {
        part: Partition,
        pos: u64,
        left: Option<u32>,
    },
    /// Array write.
    Write {
        part: Partition,
        pos: u64,
        left: Option<u32>,
        reliable: bool,
    },
    /// A fixed block (EXT_CSD, write-protect status, bus test result) then back to tran.
    Fixed(Vec<u8>),
    BusTestWrite,
    /// Alternative boot: sending the boot partition from `pos`.
    Boot {
        part: Partition,
        pos: u64,
    },
}

/// Temporary / power-on / permanent write protection of a user-area WP group.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum WpType {
    Temporary,
    PowerOn,
    Permanent,
}

/// One command as received: time, index, argument, device state at reception.
#[derive(Clone, Copy)]
struct Cmd {
    at: Ps,
    idx: u8,
    arg: u32,
    st: State,
}

type CmdFn = fn(&mut Emmc, Cmd) -> SdCmdResult;

/// Command handlers by index (CMD0 is handled before; unlisted indices are illegal).
const COMMANDS: [(u8, CmdFn); 29] = [
    (1, Emmc::cmd1),
    (2, Emmc::cmd2),
    (3, Emmc::cmd3),
    // SET_DSR: CSD DSR_IMP = 0, so the command is not supported.
    (4, Emmc::illegal),
    (5, Emmc::cmd5_sleep),
    (6, Emmc::cmd6_switch),
    (7, Emmc::cmd7_select),
    (8, Emmc::cmd8),
    (9, Emmc::cmd9_10),
    (10, Emmc::cmd9_10),
    (12, Emmc::cmd12_stop),
    (13, Emmc::cmd13),
    (14, Emmc::cmd14),
    (15, Emmc::cmd15),
    (16, Emmc::cmd16),
    (17, Emmc::cmd_read),
    (18, Emmc::cmd_read),
    (19, Emmc::cmd19),
    (23, Emmc::cmd23),
    (24, Emmc::cmd_write),
    (25, Emmc::cmd_write),
    (28, Emmc::cmd_set_clr_wp),
    (29, Emmc::cmd_set_clr_wp),
    (30, Emmc::cmd_send_wp),
    (31, Emmc::cmd_send_wp),
    (35, Emmc::cmd35_36),
    (36, Emmc::cmd35_36),
    (38, Emmc::cmd38_erase),
    (55, Emmc::cmd55),
];

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
// ENGMODEL-LINKS: IF-DEVICE-MODELS
pub struct Emmc {
    pub cfg: EmmcConfig,
    user: CowStore,
    boot: [CowStore; 2],
    state: State,
    rca: u16,
    #[cfg_attr(feature = "snapshot", serde(with = "sim_core::snap::arr"))]
    ext_csd: [u8; 512],
    cid: [u32; 4],
    csd: [u32; 4],
    first_cmd1: Option<Ps>,
    cmd1_polls: u32,
    /// Status error bits waiting to be reported in the next response (clear-by-read).
    pending: u32,
    app_cmd: bool,
    block_len: u32,
    block_count: Option<(u32, bool)>,
    phase: Phase,
    /// End of the current busy (prg) period and the state after it.
    busy_until: Ps,
    after_busy: State,
    erase_start: Option<u64>,
    erase_end: Option<u64>,
    #[cfg_attr(
        feature = "snapshot",
        serde(serialize_with = "sim_core::snap::sorted_map")
    )]
    wp: std::collections::HashMap<u64, WpType>,
    bus_test: Vec<u8>,
    rpmb: Rpmb,
    problems: Vec<(Ps, String)>,
    /// Commands seen: (time, index, argument).
    pub log: Vec<(Ps, u8, u32)>,
    pub max_log: usize,
    /// The array range the last CMD38 changed, until taken ([`Emmc::take_erase`]).
    #[cfg_attr(feature = "snapshot", serde(skip))]
    last_erase: Option<Erased>,
    read_errors: ReadErrors,
    /// The device is busy and stays so ([`Emmc::set_stuck_busy`]).
    stuck_busy: bool,
    faults: Faults,
}

/// How the host sees an uncorrectable read error ([`ReadError`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum ReadErrorKind {
    /// The device stops before the bad block and stays in the data state until CMD12
    /// (§6.6, block read): the host's data time-out.
    Timeout,
    /// The device sends no data either, but ends the read by itself and is back in the
    /// transfer state: the host's data time-out, and no CMD12 needed.
    TimeoutTran,
    /// The device sends the block with a CRC that does not match and goes on: the host's data
    /// CRC error.
    Crc,
}

/// User-area sectors that cannot be read ([`Emmc::set_read_errors`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ReadError {
    pub first: u64,
    pub count: u64,
    /// A successful write (or erase) of a sector makes it readable again, as a device that
    /// programs the new data to another physical page does. Otherwise it stays unreadable.
    pub heal: bool,
    pub kind: ReadErrorKind,
}

/// What became of one sector of the read-error injection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ReadErrorSector {
    pub heal: bool,
    pub kind: ReadErrorKind,
    /// Reads that failed, with the time of the first and the last.
    pub failed: u64,
    pub first_at: Ps,
    pub last_at: Ps,
    /// Writes and erases that reached the sector.
    pub writes: u64,
    /// When a write or an erase made the sector readable again.
    pub healed_at: Option<Ps>,
}

/// The injected read errors: as set, and by sector.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct ReadErrors {
    set: Vec<ReadError>,
    sectors: std::collections::BTreeMap<u64, ReadErrorSector>,
}

impl ReadErrors {
    // TRLC-LINKS: REQ-SIM-018
    /// The error a read of `n` bytes at byte `pos` hits, counted.
    fn hit(&mut self, at: Ps, pos: u64, n: u64) -> Option<ReadErrorKind> {
        if self.sectors.is_empty() || n == 0 {
            return None;
        }
        let range = pos / SECTOR as u64..=(pos + n - 1) / SECTOR as u64;
        let (_, s) = self
            .sectors
            .range_mut(range)
            .find(|(_, s)| s.healed_at.is_none())?;
        if s.failed == 0 {
            s.first_at = at;
        }
        s.failed += 1;
        s.last_at = at;
        Some(s.kind)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// The array was written or erased at bytes `start..end`.
    fn written(&mut self, at: Ps, start: u64, end: u64) {
        if self.sectors.is_empty() || start >= end {
            return;
        }
        let range = start / SECTOR as u64..=(end - 1) / SECTOR as u64;
        for (_, s) in self.sectors.range_mut(range) {
            s.writes += 1;
            if s.heal && s.healed_at.is_none() {
                s.healed_at = Some(at);
            }
        }
    }
}

/// Where the next data block from the host goes ([`Emmc::receiving`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Receiving {
    /// An array write to the partition at the byte position.
    Array(Partition, u64),
    /// A CMD19 bus-test block (§6.4.5): it changes no array.
    BusTest,
}

/// An array range a CMD38 erase, trim or discard filled with the erased value (§6.6.9).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Erased {
    pub part: Partition,
    /// Byte range after rounding to the erase unit, cut to the partition size.
    pub start: u64,
    pub end: u64,
    pub fill: u8,
    /// Some write-protected units inside the range were left as they were.
    pub wp_skipped: bool,
}

impl Emmc {
    // TRLC-LINKS: REQ-SIM-018
    /// A device whose user area reads as erased (in memory).
    pub fn in_memory(cfg: EmmcConfig) -> Self {
        let user = CowStore::in_memory(cfg.user_sectors * SECTOR as u64, SECTOR, cfg.erased_value);
        Self::with_user(cfg, user)
    }

    // TRLC-LINKS: REQ-SIM-030
    /// A device whose user area is the image file at `path` (opened read-only; writes go to a
    /// copy-on-write overlay). `cfg.user_sectors == 0` takes the size from the file.
    pub fn from_image(mut cfg: EmmcConfig, path: &Path) -> std::io::Result<Self> {
        if cfg.user_sectors == 0 {
            cfg.user_sectors = std::fs::metadata(path)?.len() / SECTOR as u64;
        }
        let user = CowStore::from_file(
            path,
            Some(cfg.user_sectors * SECTOR as u64),
            (SECTOR, cfg.erased_value),
        )?;
        Ok(Self::with_user(cfg, user))
    }

    // TRLC-LINKS: REQ-SIM-030
    /// A device whose user area is an image given as a base file plus the sectors of an image
    /// delta (bytes of the image beyond the base file's end are in the delta or read as the
    /// erased value). `cfg.user_sectors == 0` takes
    /// the size from the image.
    pub fn from_image_layered(
        mut cfg: EmmcConfig,
        image: crate::store::Layered<'_>,
    ) -> std::io::Result<Self> {
        if cfg.user_sectors == 0 {
            cfg.user_sectors = image.len / SECTOR as u64;
        }
        let user = CowStore::from_file_layered(
            image,
            cfg.user_sectors * SECTOR as u64,
            (SECTOR, cfg.erased_value),
        )?;
        Ok(Self::with_user(cfg, user))
    }

    // TRLC-LINKS: REQ-SIM-030
    fn with_user(cfg: EmmcConfig, user: CowStore) -> Self {
        let bsz = cfg.boot_size_mult as u64 * 128 * 1024;
        let boot = [
            CowStore::in_memory(bsz, SECTOR, cfg.erased_value),
            CowStore::in_memory(bsz, SECTOR, cfg.erased_value),
        ];
        let mut e = Emmc {
            ext_csd: [0; 512],
            cid: [0; 4],
            csd: [0; 4],
            user,
            boot,
            state: State::Idle,
            rca: 0,
            first_cmd1: None,
            cmd1_polls: 0,
            pending: 0,
            app_cmd: false,
            block_len: SECTOR as u32,
            block_count: None,
            phase: Phase::None,
            busy_until: 0,
            after_busy: State::Tran,
            erase_start: None,
            erase_end: None,
            wp: Default::default(),
            bus_test: vec![],
            rpmb: Rpmb::default(),
            problems: vec![],
            log: vec![],
            max_log: 100_000,
            last_erase: None,
            read_errors: ReadErrors::default(),
            stuck_busy: false,
            faults: Faults::default(),
            cfg,
        };
        e.build_registers();
        e.account_reads(Some("setup"));
        e
    }

    // TRLC-LINKS: REQ-SIM-018
    fn build_registers(&mut self) {
        self.cid = self.build_cid();
        self.csd = self.build_csd();
        self.build_ext_csd();
    }

    // TRLC-LINKS: REQ-SIM-018
    /// CID (§7.2).
    fn build_cid(&self) -> [u32; 4] {
        let id = &self.cfg.cid;
        let pnm = id.pnm.iter().fold(0u64, |a, &b| a << 8 | b as u64);
        reg128(&[
            (127, 120, id.mid as u64),
            (113, 112, id.cbx as u64),
            (111, 104, id.oid as u64),
            (103, 56, pnm),
            (55, 48, id.prv as u64),
            (47, 16, id.psn as u64),
            (15, 8, id.mdt as u64),
        ])
    }

    // TRLC-LINKS: REQ-SIM-018
    fn build_csd(&self) -> [u32; 4] {
        let c = &self.cfg;
        // CSD (§7.3). Byte-addressed devices encode the capacity in C_SIZE/C_SIZE_MULT with
        // READ_BL_LEN 9: capacity = (C_SIZE + 1) * 2^(C_SIZE_MULT + 2) * 512. High-capacity
        // devices set C_SIZE = 0xFFF and report SEC_COUNT in EXT_CSD.
        let c_size = if c.sector_mode() {
            0xFFF
        } else {
            (c.user_sectors / 512).saturating_sub(1).min(0xFFF)
        };
        reg128(&[
            (127, 126, 3),    // CSD_STRUCTURE: version coded in EXT_CSD
            (125, 122, 4),    // SPEC_VERS: 4.x and later
            (119, 112, 0x27), // TAAC 1.5 ms
            (111, 104, 0x01), // NSAC
            (103, 96, 0x32),  // TRAN_SPEED 26 MHz
            (95, 84, 0x075),  // CCC: classes 0, 2, 4, 5, 6 (no lock/unlock, no I/O mode)
            (83, 80, 9),      // READ_BL_LEN 512
            (73, 62, c_size),
            (61, 59, 7),
            (58, 56, 7),
            (55, 53, 7),
            (52, 50, 7),
            (49, 47, 7),  // C_SIZE_MULT
            (46, 42, 31), // ERASE_GRP_SIZE
            (41, 37, 31), // ERASE_GRP_MULT
            (36, 32, 15), // WP_GRP_SIZE
            (31, 31, 1),  // WP_GRP_ENABLE
            (28, 26, 2),  // R2W_FACTOR
            (25, 22, 9),  // WRITE_BL_LEN 512
        ])
    }

    // TRLC-LINKS: REQ-SIM-018
    /// EXT_CSD (§7.4) as after power-up.
    fn build_ext_csd(&mut self) {
        let c = &self.cfg;
        let x = &mut self.ext_csd;
        x.fill(0);
        x[ext::PARTITION_SUPPORT] = 0x01; // partitioning supported, no enhanced
        x[ext::RPMB_SIZE_MULT] = c.rpmb_size_mult;
        x[ext::ERASED_MEM_CONT] = (c.erased_value != 0) as u8;
        x[ext::CMD_SET_REV] = 0;
        x[ext::EXT_CSD_REV] = c.ext_csd_rev;
        x[ext::CSD_STRUCTURE] = 2;
        x[ext::DEVICE_TYPE] = c.device_type;
        x[ext::PARTITION_SWITCH_TIME] = 1; // 10 ms units
        let sec = if c.sector_mode() {
            c.user_sectors as u32
        } else {
            0
        };
        x[ext::SEC_COUNT..ext::SEC_COUNT + 4].copy_from_slice(&sec.to_le_bytes());
        x[ext::HC_WP_GRP_SIZE] = c.hc_wp_grp_size;
        x[ext::ERASE_TIMEOUT_MULT] = 1;
        x[ext::HC_ERASE_GRP_SIZE] = c.hc_erase_grp_size;
        x[ext::BOOT_SIZE_MULT] = c.boot_size_mult;
        x[ext::BOOT_INFO] = 0x01; // alternative boot supported
        x[ext::SEC_FEATURE_SUPPORT] = 0x10; // bit 4 SEC_GB_CL_EN: trim supported; no secure ops
        x[ext::TRIM_MULT] = 1;
        x[ext::GENERIC_CMD6_TIME] = 1;
        x[ext::PRE_EOL_INFO] = 1; // normal
        x[ext::DEVICE_LIFE_TIME_EST_TYP_A] = 1; // 0-10 % used
        x[ext::DEVICE_LIFE_TIME_EST_TYP_B] = 1;
        x[ext::S_CMD_SET] = 0x01; // standard MMC command set
    }

    // TRLC-LINKS: REQ-SIM-018
    // ------------------------------------------------------------------ accessors
    pub fn state(&self) -> State {
        self.state
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn rca(&self) -> u16 {
        self.rca
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn ext_csd(&self) -> &[u8; 512] {
        &self.ext_csd
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn cid(&self) -> [u32; 4] {
        self.cid
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn csd(&self) -> [u32; 4] {
        self.csd
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn ocr(&self) -> u32 {
        OCR_VOLTAGES
            | if self.cfg.sector_mode() {
                OCR_SECTOR_MODE
            } else {
                0
            }
    }
    // TRLC-LINKS: REQ-SIM-018
    /// The partition PARTITION_CONFIG currently selects for access.
    pub fn active_partition(&self) -> Partition {
        match self.ext_csd[ext::PARTITION_CONFIG] & 7 {
            1 => Partition::Boot1,
            2 => Partition::Boot2,
            3 => Partition::Rpmb,
            _ => Partition::User,
        }
    }
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-018
    /// Data bus width from BUS_WIDTH (1, 4 or 8) and whether DDR is selected.
    pub fn bus_width(&self) -> (u8, bool) {
        match self.ext_csd[ext::BUS_WIDTH] {
            1 => (4, false),
            2 => (8, false),
            5 => (4, true),
            6 => (8, true),
            _ => (1, false),
        }
    }
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-018
    /// HS_TIMING timing interface (0 legacy, 1 high speed, 2 HS200, 3 HS400).
    pub fn hs_timing(&self) -> u8 {
        self.ext_csd[ext::HS_TIMING] & 0x0F
    }
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-018
    /// Read access time (NAC) the host should wait before the first block of a read.
    pub fn read_access_ps(&self) -> Ps {
        self.cfg.timing.read_access
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn problems(&self) -> &[(Ps, String)] {
        &self.problems
    }
    // TRLC-LINKS: REQ-SIM-018
    /// Backing store of a partition (to inspect, preload or save it). RPMB has none.
    pub fn store(&mut self, p: Partition) -> Option<&mut CowStore> {
        match p {
            Partition::User => Some(&mut self.user),
            Partition::Boot1 => Some(&mut self.boot[0]),
            Partition::Boot2 => Some(&mut self.boot[1]),
            Partition::Rpmb => None,
        }
    }
    // TRLC-LINKS: REQ-SIM-030
    /// Where the next data block the host sends would go, if the card is receiving one
    /// (rcv state of a write, or btst): for logging the blocks that reach the array.
    pub fn receiving(&self) -> Option<Receiving> {
        match (&self.phase, self.state) {
            (Phase::Write { part, pos, .. }, State::Rcv) => Some(Receiving::Array(*part, *pos)),
            (Phase::BusTestWrite, State::Btst) => Some(Receiving::BusTest),
            _ => None,
        }
    }
    // TRLC-LINKS: REQ-SIM-042
    /// Every area with a store: the account of its reads is kept there, where the data is, so
    /// that it has every reader.
    pub fn areas(&mut self) -> [(Partition, &mut CowStore); 3] {
        let [b1, b2] = &mut self.boot;
        [
            (Partition::User, &mut self.user),
            (Partition::Boot1, b1),
            (Partition::Boot2, b2),
        ]
    }
    // TRLC-LINKS: REQ-SIM-042
    /// Keep an account of the reads from now on (or stop it); the simulator's are for `what`.
    pub fn account_reads(&mut self, what: Option<&'static str>) {
        for (_, s) in self.areas() {
            s.account_reads(what.map(Reader::Sim));
        }
    }
    // TRLC-LINKS: REQ-SIM-042
    /// A command has opened a data phase that is not over.
    pub fn data_open(&self) -> bool {
        !matches!(self.phase, Phase::None)
    }
    // TRLC-LINKS: REQ-SIM-018
    /// The partition and byte position of the next block of an open array read or boot.
    pub fn sending(&self) -> Option<(Partition, u64)> {
        match (&self.phase, self.state) {
            (Phase::Read { part, pos, .. }, State::Data) => Some((*part, *pos)),
            (Phase::Boot { part, pos }, State::Boot) => Some((*part, *pos)),
            _ => None,
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    /// Injected fault: the device holds DAT0 low and reports the prg state (or, before
    /// identification, never ends CMD1's busy) until this is taken back or the power is cut.
    /// It still answers CMD0 and CMD13, as §6.4.4 has it for a programming device.
    pub fn set_stuck_busy(&mut self, at: Ps, on: bool) {
        if self.stuck_busy && !on && self.state == State::Prg {
            self.busy_until = at;
        }
        self.stuck_busy = on;
        if on && matches!(self.state, State::Tran | State::Rcv | State::Data) {
            self.phase = Phase::None;
            self.start_busy(at, sim_core::sd::BUSY_FOREVER, State::Tran);
        } else if on && self.state == State::Prg {
            self.busy_until = at + sim_core::sd::BUSY_FOREVER;
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn stuck_busy(&self) -> bool {
        self.stuck_busy
    }
    // TRLC-LINKS: REQ-SIM-018
    /// Injected fault: the general ERROR bit (R1 bit 19) in the next response.
    pub fn report_error(&mut self) {
        self.pending |= ST_ERROR;
    }
    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-030
    /// Read whole user-area sectors from `lba` on as a boot loader would, without its commands:
    /// an error where one read command for them all would meet one, by an unreadable sector or an
    /// injected fault of a read, each counted as with a command. The loader has read the status
    /// that tells of it, so later commands do not show it again.
    pub fn read_sectors(&mut self, at: Ps, lba: u64, buf: &mut [u8]) -> Result<(), String> {
        let first = lba * SECTOR as u64;
        if first + buf.len() as u64 > self.user.len() {
            return Err(format!("sector {lba:#x} and on: outside the card"));
        }
        let user = Partition::User;
        let bad_answer = |k| k == FaultKind::Answer;
        if !self.stuck_busy && self.strike(at, (user, first), bad_answer).is_some() {
            return Err(format!("sector {lba:#x}: bad answer to the read command"));
        }
        let status = std::mem::take(&mut self.pending);
        let mut r = Ok(());
        for (lba, b) in (lba..).zip(buf.chunks_mut(SECTOR)) {
            r = self.read_sector(at, lba, b);
            if r.is_err() {
                break;
            }
        }
        self.pending = status;
        r
    }
    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-118
    fn read_sector(&mut self, at: Ps, lba: u64, b: &mut [u8]) -> Result<(), String> {
        let place = (Partition::User, lba * SECTOR as u64);
        let why = if self.stuck_busy {
            "the card is busy"
        } else {
            match self.read_failure(at, place, b.len()) {
                Some(ReadErrorKind::Crc) => "bad CRC",
                Some(_) => "no data",
                None if self.pending & ST_ERROR != 0 => "error status",
                None => {
                    self.device_reads(Partition::User, place.1, b);
                    return Ok(());
                }
            }
        };
        Err(format!("sector {lba:#x} cannot be read: {why}"))
    }
    // TRLC-LINKS: REQ-SIM-030
    /// The range the last CMD38 changed in the array, once (None: no erase since).
    pub fn take_erase(&mut self) -> Option<Erased> {
        self.last_erase.take()
    }
    // TRLC-LINKS: REQ-SIM-018
    /// Make user-area sectors unreadable, as after an uncorrectable ECC error: a read that
    /// reaches one fails as its [`ReadErrorKind`] says and DEVICE_ECC_FAILED is set in the
    /// next response. Replaces the errors set before; of overlapping ranges the last counts.
    /// The stored data does not change ([`Emmc::store`] still reads it).
    pub fn set_read_errors(&mut self, set: &[ReadError]) -> Result<(), String> {
        let total = self.user.len() / SECTOR as u64;
        let mut sectors = std::collections::BTreeMap::new();
        for e in set {
            let end = e.first.checked_add(e.count).filter(|&end| end <= total);
            let Some(end) = end.filter(|_| e.count > 0) else {
                return Err(format!(
                    "read error at sector {:#x}+{}: not in the user area of {total:#x} sectors",
                    e.first, e.count
                ));
            };
            for n in e.first..end {
                sectors.insert(
                    n,
                    ReadErrorSector {
                        heal: e.heal,
                        kind: e.kind,
                        failed: 0,
                        first_at: 0,
                        last_at: 0,
                        writes: 0,
                        healed_at: None,
                    },
                );
            }
        }
        self.read_errors = ReadErrors {
            set: set.to_vec(),
            sectors,
        };
        Ok(())
    }
    // TRLC-LINKS: REQ-SIM-118
    /// Let `f` strike the next accesses of its sector.
    pub fn inject(&mut self, f: Fault) -> Result<(), String> {
        let total = self.user.len() / SECTOR as u64;
        if (f.sector >= total && f.sector != ANY_SECTOR) || f.times == 0 {
            return Err(format!(
                "{f:?}: not in the user area of {total:#x} sectors, or no times"
            ));
        }
        if let FaultKind::Command(index, c) = f.kind {
            c.fits(index)?;
        }
        self.faults.add(f);
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-118
    /// Whether an injected fault that `which` accepts strikes `part` at byte `pos`.
    fn strike(
        &mut self,
        at: Ps,
        (part, pos): (Partition, u64),
        which: impl Fn(FaultKind) -> bool,
    ) -> Option<FaultKind> {
        if part != Partition::User {
            return None;
        }
        let sector = pos / SECTOR as u64;
        let kind = self.faults.strike(sector, which)?;
        self.problem(at, format!("sector {sector:#x}: injected fault {kind:?}"));
        let text = format!("{} at lba={sector:#x}", kind.name());
        self.faults.note(at, text);
        Some(kind)
    }

    // TRLC-LINKS: REQ-SIM-118
    /// The fault that command `index` meets.
    fn command_fault(&mut self, at: Ps, (index, arg): (u8, u32)) -> Option<CommandFault> {
        let is_it = |k| matches!(k, FaultKind::Command(i, _) if i == index);
        let FaultKind::Command(_, f) = self.faults.strike(ANY_SECTOR, is_it)? else {
            return None;
        };
        let kind = FaultKind::Command(index, f);
        let text = format!("{} at cmd{index} arg={arg:#010x}", kind.name());
        self.problem(at, format!("injected fault {text}"));
        self.faults.note(at, text);
        Some(f)
    }

    // TRLC-LINKS: REQ-SIM-118
    /// Bus modes in which no data gets through, in either direction.
    pub fn set_failing_modes(&mut self, m: BusModes) {
        self.faults.modes = m;
    }

    // TRLC-LINKS: REQ-SIM-118
    pub fn failing_modes(&self) -> BusModes {
        self.faults.modes
    }

    // TRLC-LINKS: REQ-SIM-118
    /// The bus as it is set now does not carry data.
    fn mode_fails(&mut self, at: Ps) -> bool {
        let mode = (self.bus_width().0, self.hs_timing());
        let Some(name) = self.faults.modes.fails(mode) else {
            return false;
        };
        self.faults.note(at, format!("data CRC error, {name}"));
        self.faults.mode_strikes += 1;
        true
    }

    // TRLC-LINKS: REQ-SIM-042, REQ-SIM-118
    /// Data blocks that failed in a bus mode of [`Emmc::set_failing_modes`].
    pub fn mode_strikes(&self) -> u64 {
        self.faults.mode_strikes
    }

    // TRLC-LINKS: REQ-SIM-042, REQ-SIM-118
    /// The number of faults given by [`Emmc::inject`].
    pub fn faults_given(&self) -> usize {
        self.faults.given()
    }

    // TRLC-LINKS: REQ-SIM-042, REQ-SIM-118
    /// How often the n-th of them (from 0) struck, of how many times it was to.
    pub fn fault_strikes(&self, n: usize) -> Option<(u32, u32)> {
        self.faults.strikes(n)
    }

    // TRLC-LINKS: REQ-SIM-042, REQ-SIM-118
    /// The faults that struck since the last call: time and text.
    pub fn take_struck(&mut self) -> Vec<(Ps, String)> {
        std::mem::take(&mut self.faults.struck)
    }

    // TRLC-LINKS: REQ-SIM-118
    /// The last write went otherwise than its result says, by a fault.
    pub fn take_odd_write(&mut self) -> Option<OddWrite> {
        self.faults.odd_write.take()
    }

    // TRLC-LINKS: REQ-SIM-018
    /// The read errors as set ([`Emmc::set_read_errors`]); a snapshot keeps them.
    pub fn read_errors(&self) -> &[ReadError] {
        &self.read_errors.set
    }
    // TRLC-LINKS: REQ-SIM-018
    /// Each injected sector and what happened to it, in ascending order.
    pub fn read_error_sectors(&self) -> impl Iterator<Item = (u64, &ReadErrorSector)> {
        self.read_errors.sectors.iter().map(|(n, s)| (*n, s))
    }
    // TRLC-LINKS: REQ-SIM-030
    /// Write the user area (image + overlay) to a new file; the source image is untouched.
    pub fn save_user_as(&mut self, path: &Path) -> std::io::Result<()> {
        self.user.save_as(path)
    }
    // TRLC-LINKS: REQ-SIM-030
    /// Write only the user-area overlay (written sectors) to `path`.
    pub fn save_user_overlay(&mut self, path: &Path) -> std::io::Result<()> {
        self.user.save_overlay(path)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Power cycle: volatile EXT_CSD fields and power-on write protection reset, the device
    /// returns to idle (§6.4.1). PARTITION_CONFIG and permanent protection are non-volatile.
    pub fn power_cycle(&mut self) {
        self.stuck_busy = false;
        self.state = State::Idle;
        self.rca = 0;
        self.first_cmd1 = None;
        self.cmd1_polls = 0;
        self.pending = 0;
        self.app_cmd = false;
        self.block_len = SECTOR as u32;
        self.block_count = None;
        self.phase = Phase::None;
        for i in [
            ext::BUS_WIDTH,
            ext::HS_TIMING,
            ext::POWER_CLASS,
            ext::ERASE_GROUP_DEF,
            ext::CACHE_CTRL,
        ] {
            self.ext_csd[i] = 0;
        }
        self.ext_csd[ext::PARTITION_CONFIG] &= !7; // access returns to the user area
        self.ext_csd[ext::BOOT_WP] &= !0x01; // B_PWR_WP_EN
        self.wp.retain(|_, t| *t == WpType::Permanent);
    }

    // TRLC-LINKS: REQ-SIM-018
    fn problem(&mut self, at: Ps, s: String) {
        if self.problems.len() < 1000 {
            self.problems.push((at, s));
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    // ------------------------------------------------------------------ helpers
    fn partition_bytes(&self, p: Partition) -> u64 {
        match p {
            Partition::User => self.user.len(),
            Partition::Boot1 | Partition::Boot2 => self.boot[0].len(),
            Partition::Rpmb => self.cfg.rpmb_size_mult as u64 * 128 * 1024,
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Settle a finished busy period.
    fn update(&mut self, at: Ps) {
        if self.state == State::Prg && at >= self.busy_until {
            self.state = self.after_busy;
        }
        // Deselected while programming (dis): back to stby when programming ends (§6.4.4).
        if self.state == State::Dis && at >= self.busy_until {
            self.state = State::Stby;
        }
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-018
    fn start_busy(&mut self, at: Ps, t: Ps, after: State) -> Ps {
        self.busy_until = at + t;
        self.state = State::Prg;
        self.after_busy = after;
        t
    }

    // TRLC-LINKS: REQ-SIM-018
    /// R1 status: `extra` errors of this command, pending ones, the state at command reception.
    fn r1(&mut self, rx_state: State, extra: u32) -> u32 {
        let mut v = self.pending | extra | (rx_state.code() << 9);
        if rx_state != State::Prg {
            v |= ST_READY_FOR_DATA;
        }
        if self.app_cmd {
            v |= ST_APP_CMD;
        }
        self.pending = 0;
        v
    }

    // TRLC-LINKS: REQ-SIM-018
    /// No response; ILLEGAL_COMMAND is reported in the next response (§6.13 "E R", clear B).
    fn illegal(&mut self, c: Cmd) -> SdCmdResult {
        self.pending |= ST_ILLEGAL_COMMAND;
        if !matches!(c.idx, 5 | 8 | 41 | 52 | 53 | 55) {
            self.problem(
                c.at,
                format!(
                    "CMD{} ({:#010x}) illegal in state {:?}",
                    c.idx, c.arg, self.state
                ),
            );
        }
        SdCmdResult::none()
    }

    // TRLC-LINKS: REQ-SIM-018
    /// R48 R1 response for a command received in state `st`, no errors of its own.
    fn r1_ok(&mut self, st: State) -> SdCmdResult {
        SdCmdResult::r48(self.r1(st, 0))
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-018
    /// R1b response: R1 `r` with `busy_ps` of busy signalling.
    fn r1b(r: u32, busy_ps: Ps) -> SdCmdResult {
        SdCmdResult {
            resp: SdResponse::R48(r),
            busy_ps,
            crc_ok: true,
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn rca_match(&self, arg: u32) -> bool {
        (arg >> 16) as u16 == self.rca
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Convert a data address argument to a byte position (§6.6.3).
    fn data_pos(&self, arg: u32) -> u64 {
        if self.cfg.sector_mode() {
            arg as u64 * SECTOR as u64
        } else {
            arg as u64
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn erase_group_bytes(&self) -> u64 {
        if self.ext_csd[ext::ERASE_GROUP_DEF] & 1 != 0 {
            self.cfg.hc_erase_grp_size.max(1) as u64 * 512 * 1024
        } else {
            // CSD: (ERASE_GRP_SIZE + 1) * (ERASE_GRP_MULT + 1) write blocks = 32 * 32 * 512
            32 * 32 * SECTOR as u64
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn wp_group_bytes(&self) -> u64 {
        if self.ext_csd[ext::ERASE_GROUP_DEF] & 1 != 0 {
            self.erase_group_bytes() * self.cfg.hc_wp_grp_size.max(1) as u64
        } else {
            self.erase_group_bytes() * 16 // CSD WP_GRP_SIZE + 1
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn write_protected(&self, part: Partition, pos: u64) -> bool {
        match part {
            Partition::User => self.wp.contains_key(&(pos / self.wp_group_bytes())),
            // BOOT_WP B_PWR_WP_EN (bit 0) or B_PERM_WP_EN (bit 2) protect both boot areas
            // unless B_SEC_WP_SEL (bit 7) selects one by B_PWR/PERM_WP_SEC_SEL (bits 1/3).
            Partition::Boot1 | Partition::Boot2 => {
                let w = self.ext_csd[ext::BOOT_WP];
                if w & 0x05 == 0 {
                    return false;
                }
                if w & 0x80 == 0 {
                    return true;
                }
                let sel2 = if w & 0x04 != 0 {
                    w & 0x08 != 0
                } else {
                    w & 0x02 != 0
                };
                (part == Partition::Boot2) == sel2
            }
            Partition::Rpmb => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn store_of(&mut self, p: Partition) -> &mut CowStore {
        match p {
            Partition::Boot1 => &mut self.boot[0],
            Partition::Boot2 => &mut self.boot[1],
            _ => &mut self.user,
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    // ------------------------------------------------------------------ commands
    fn cmd(&mut self, at: Ps, idx: u8, arg: u32) -> SdCmdResult {
        self.update(at);
        let st = self.state;
        if st == State::Ina {
            return SdCmdResult::none();
        }
        // CMD0 is accepted in every state but ina (§6.4.1).
        if idx == 0 {
            return self.cmd0(at, arg);
        }
        // APP_CMD applies to the one command after CMD55 only.
        self.app_cmd = false;
        let c = Cmd { at, idx, arg, st };
        match st {
            State::PreIdle | State::Boot => return SdCmdResult::none(),
            State::Slp if idx != 5 => return self.illegal(c),
            _ => {}
        }
        // SD-only (ACMD41), SDIO (CMD52/53), class 7 lock/unlock (not advertised) and the
        // rest: no response.
        let handler = COMMANDS
            .iter()
            .find(|(i, _)| *i == idx)
            .map_or(Emmc::illegal as CmdFn, |&(_, h)| h);
        let mut res = handler(self, c);
        res.crc_ok &= !self.answer_disturbed(at);
        res
    }

    // TRLC-LINKS: REQ-SIM-118
    /// Whether the answer to the command that has just opened an array access gets lost.
    fn answer_disturbed(&mut self, at: Ps) -> bool {
        let (Phase::Read { part, pos, .. } | Phase::Write { part, pos, .. }) = self.phase else {
            return false;
        };
        self.strike(at, (part, pos), |k| k == FaultKind::Answer)
            .is_some()
    }

    // TRLC-LINKS: REQ-SIM-018
    /// ALL_SEND_CID: ready -> ident.
    fn cmd2(&mut self, c: Cmd) -> SdCmdResult {
        if c.st != State::Ready {
            return self.illegal(c);
        }
        self.state = State::Ident;
        SdCmdResult::r136(self.cid)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// SET_RELATIVE_ADDR: ident -> stby.
    fn cmd3(&mut self, c: Cmd) -> SdCmdResult {
        if c.st != State::Ident {
            return self.illegal(c);
        }
        let rca = (c.arg >> 16) as u16;
        if rca == 0 {
            // RCA 0 is reserved (§6.4.4 / CMD3 description).
            self.problem(c.at, "CMD3 with reserved RCA 0".into());
        }
        self.rca = rca;
        self.state = State::Stby;
        self.r1_ok(c.st)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// SEND_EXT_CSD (§6.6.1); in idle it is the SD SEND_IF_COND and gets no answer.
    fn cmd8(&mut self, c: Cmd) -> SdCmdResult {
        if c.st != State::Tran {
            return self.illegal(c);
        }
        self.state = State::Data;
        self.phase = Phase::Fixed(self.ext_csd.to_vec());
        self.r1_ok(c.st)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// SEND_CSD / SEND_CID (addressed, stby).
    fn cmd9_10(&mut self, c: Cmd) -> SdCmdResult {
        if !self.rca_match(c.arg) {
            return SdCmdResult::none();
        }
        if c.st != State::Stby {
            return self.illegal(c);
        }
        SdCmdResult::r136(if c.idx == 9 { self.csd } else { self.cid })
    }

    // TRLC-LINKS: REQ-SIM-018
    /// SEND_STATUS (addressed).
    fn cmd13(&mut self, c: Cmd) -> SdCmdResult {
        if !self.rca_match(c.arg) {
            return SdCmdResult::none();
        }
        if matches!(
            c.st,
            State::Idle | State::Ready | State::Ident | State::Btst
        ) {
            return self.illegal(c);
        }
        self.r1_ok(c.st)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// BUS_TEST_R: the inverted pattern of the preceding CMD19 (§6.4.5).
    fn cmd14(&mut self, c: Cmd) -> SdCmdResult {
        if c.st != State::Btst {
            return self.illegal(c);
        }
        let r = self.r1(c.st, 0);
        let inv: Vec<u8> = self.bus_test.iter().map(|b| !b).collect();
        self.phase = Phase::Fixed(inv);
        self.state = State::Data;
        SdCmdResult::r48(r)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// GO_INACTIVE_STATE (addressed, not in identification mode).
    fn cmd15(&mut self, c: Cmd) -> SdCmdResult {
        if self.rca_match(c.arg) && !matches!(c.st, State::Idle | State::Ready | State::Ident) {
            self.state = State::Ina;
        }
        SdCmdResult::none()
    }

    // TRLC-LINKS: REQ-SIM-018
    /// SET_BLOCKLEN: 1..512 for byte-addressed reads; fixed 512 for high capacity and DDR
    /// (§6.6.3/§6.6.4); larger values are a BLOCK_LEN_ERROR.
    fn cmd16(&mut self, c: Cmd) -> SdCmdResult {
        if c.st != State::Tran {
            return self.illegal(c);
        }
        let bad = !self.block_len_ok(c.arg);
        if !bad {
            self.block_len = c.arg;
        }
        SdCmdResult::r48(self.r1(c.st, if bad { ST_BLOCK_LEN_ERROR } else { 0 }))
    }

    // TRLC-LINKS: REQ-SIM-018
    fn block_len_ok(&self, len: u32) -> bool {
        (1..=512).contains(&len) && (!self.cfg.sector_mode() || len == 512)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// BUS_TEST_W: tran -> btst.
    fn cmd19(&mut self, c: Cmd) -> SdCmdResult {
        if c.st != State::Tran {
            return self.illegal(c);
        }
        self.state = State::Btst;
        self.phase = Phase::BusTestWrite;
        self.r1_ok(c.st)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// SET_BLOCK_COUNT (bit 31: reliable write).
    fn cmd23(&mut self, c: Cmd) -> SdCmdResult {
        if c.st != State::Tran {
            return self.illegal(c);
        }
        let n = c.arg & 0xFFFF;
        self.block_count = (n != 0).then_some((n, c.arg & (1 << 31) != 0));
        self.r1_ok(c.st)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// ERASE_GROUP_START / ERASE_GROUP_END (§6.6.9).
    fn cmd35_36(&mut self, c: Cmd) -> SdCmdResult {
        if c.st != State::Tran {
            return self.illegal(c);
        }
        let pos = self.data_pos(c.arg);
        let mut e = 0;
        if pos >= self.partition_bytes(self.active_partition()) {
            e |= ST_ERASE_PARAM | ST_ADDRESS_OUT_OF_RANGE;
        } else if c.idx == 35 {
            self.erase_start = Some(pos);
            self.erase_end = None;
        } else if self.erase_start.is_none() {
            e |= ST_ERASE_SEQ_ERROR;
        } else {
            self.erase_end = Some(pos);
        }
        SdCmdResult::r48(self.r1(c.st, e))
    }

    // TRLC-LINKS: REQ-SIM-018
    /// APP_CMD (addressed outside idle).
    fn cmd55(&mut self, c: Cmd) -> SdCmdResult {
        if c.st == State::Idle && !self.cfg.cmd55_in_idle {
            return self.illegal(c);
        }
        if c.st != State::Idle && !self.rca_match(c.arg) {
            return SdCmdResult::none();
        }
        self.app_cmd = true;
        self.r1_ok(c.st)
    }

    // TRLC-LINKS: REQ-SIM-018
    fn cmd0(&mut self, at: Ps, arg: u32) -> SdCmdResult {
        match arg {
            // GO_PRE_IDLE_STATE (§6.3.1): ready for a boot request.
            0xF0F0_F0F0 => self.reset_to(State::PreIdle),
            0xFFFF_FFFA => self.boot_initiation(at),
            _ => self.reset_to(State::Idle),
        }
        SdCmdResult::none()
    }

    // TRLC-LINKS: REQ-SIM-018
    /// BOOT_INITIATION (alternative boot, §6.3.4): only from pre-idle.
    fn boot_initiation(&mut self, at: Ps) {
        if self.state != State::PreIdle {
            self.problem(
                at,
                format!("CMD0 boot initiation in state {:?}", self.state),
            );
            self.reset_to(State::Idle);
            return;
        }
        let part = match (self.ext_csd[ext::PARTITION_CONFIG] >> 3) & 7 {
            1 => Partition::Boot1,
            2 => Partition::Boot2,
            7 => Partition::User,
            _ => {
                // Boot not enabled: the device does not send boot data (§6.3.4).
                self.problem(at, "boot initiation with BOOT_PARTITION_ENABLE = 0".into());
                self.state = State::PreIdle;
                return;
            }
        };
        self.state = State::Boot;
        self.phase = Phase::Boot { part, pos: 0 };
    }

    // TRLC-LINKS: REQ-SIM-018
    fn reset_to(&mut self, s: State) {
        self.state = s;
        self.rca = 0;
        self.first_cmd1 = None;
        self.cmd1_polls = 0;
        self.pending = 0;
        self.app_cmd = false;
        self.block_len = SECTOR as u32;
        self.block_count = None;
        self.phase = Phase::None;
        self.erase_start = None;
        self.erase_end = None;
        self.ext_csd[ext::BUS_WIDTH] = 0;
        self.ext_csd[ext::HS_TIMING] = 0;
        self.ext_csd[ext::PARTITION_CONFIG] &= !7;
    }

    // TRLC-LINKS: REQ-SIM-018
    fn cmd1(&mut self, c: Cmd) -> SdCmdResult {
        // SEND_OP_COND (§6.4.2): busy until power-up initialisation completes.
        if c.st != State::Idle {
            return self.illegal(c);
        }
        let ocr = self.ocr();
        let window = c.arg & 0x00FF_FF80;
        if window != 0 && window & OCR_VOLTAGES == 0 {
            // Incompatible voltage range: the device goes inactive (§6.4.2).
            self.state = State::Ina;
            return SdCmdResult::none();
        }
        if window == 0 {
            // Voltage inquiry: answer the OCR without starting initialisation.
            return SdCmdResult::r48(ocr);
        }
        let t0 = *self.first_cmd1.get_or_insert(c.at);
        self.cmd1_polls += 1;
        let ready = !self.stuck_busy
            && self.cmd1_polls > self.cfg.timing.min_busy_polls
            && c.at >= t0 + self.cfg.timing.power_up;
        if ready {
            self.state = State::Ready;
            SdCmdResult::r48(ocr | OCR_BUSY_DONE)
        } else {
            SdCmdResult::r48(ocr)
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn cmd5_sleep(&mut self, c: Cmd) -> SdCmdResult {
        // SLEEP_AWAKE (§6.6.21): stby <-> slp, R1b, addressed.
        let sleep = c.arg & (1 << 15) != 0;
        if !matches!((c.st, sleep), (State::Stby, true) | (State::Slp, false)) {
            return self.illegal(c);
        }
        if !self.rca_match(c.arg) {
            return SdCmdResult::none();
        }
        let r = self.r1(c.st, 0);
        let t = self.cfg.timing.short_busy;
        self.start_busy(c.at, t, if sleep { State::Slp } else { State::Stby });
        Self::r1b(r, t)
    }

    // TRLC-LINKS: REQ-SIM-018
    fn cmd7_select(&mut self, c: Cmd) -> SdCmdResult {
        // SELECT/DESELECT_CARD (§6.4.4): the addressed device goes stby->tran (or dis->prg);
        // any other address deselects (tran->stby, prg->dis) without a response.
        if self.rca_match(c.arg) && self.rca != 0 {
            self.select(c)
        } else {
            self.deselect(c.at, c.st);
            SdCmdResult::none()
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// CMD7 addressed to this device: stby -> tran, dis -> prg (programming continues).
    fn select(&mut self, c: Cmd) -> SdCmdResult {
        let next = match c.st {
            State::Stby => State::Tran,
            State::Dis => State::Prg,
            _ => return self.illegal(c),
        };
        let r = self.r1(c.st, 0);
        let mut busy = 0;
        if next == State::Prg {
            busy = self.busy_until.saturating_sub(c.at);
            self.after_busy = State::Tran;
        }
        self.state = next;
        Self::r1b(r, busy)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// CMD7 addressed elsewhere: tran/data -> stby, prg -> dis (stby once programming ends).
    fn deselect(&mut self, at: Ps, st: State) {
        match st {
            State::Tran | State::Data => self.state = State::Stby,
            State::Prg => {
                self.after_busy = State::Stby;
                self.state = if at >= self.busy_until {
                    State::Stby
                } else {
                    State::Dis
                };
            }
            _ => {}
        }
        self.phase = Phase::None;
    }

    // TRLC-LINKS: REQ-SIM-018
    fn cmd6_switch(&mut self, c: Cmd) -> SdCmdResult {
        if c.st != State::Tran {
            return self.illegal(c);
        }
        let r = self.r1(c.st, 0);
        let busy = self.switch(c.at, c.arg);
        self.start_busy(c.at, busy, State::Tran);
        Self::r1b(r, busy)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// SWITCH argument: access mode (bits 25:24), EXT_CSD index, value, command set. Errors
    /// set SWITCH_ERROR for the next CMD13. Returns the busy time.
    fn switch(&mut self, at: Ps, arg: u32) -> Ps {
        let access = (arg >> 24) & 3;
        let index = ((arg >> 16) & 0xFF) as usize;
        let value = ((arg >> 8) & 0xFF) as u8;
        if access == 0 {
            // Command set change (only the standard set exists).
            if arg & 7 != 0 {
                self.pending |= ST_SWITCH_ERROR;
            }
            return self.cfg.timing.switch_busy;
        }
        if index >= 192 {
            // Properties segment is read-only: SWITCH_ERROR, reported by the next CMD13.
            self.problem(at, format!("SWITCH to read-only EXT_CSD[{index}]"));
            self.pending |= ST_SWITCH_ERROR;
            return self.cfg.timing.switch_busy;
        }
        let new = switch_value(access, self.ext_csd[index], value);
        if let Err(e) = self.check_switch(index, new) {
            self.problem(at, format!("SWITCH EXT_CSD[{index}] = {new:#04x}: {e}"));
            self.pending |= ST_SWITCH_ERROR;
            return self.cfg.timing.switch_busy;
        }
        self.ext_csd[index] = new;
        self.after_switch(index, new)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Side effects of a written EXT_CSD byte; returns the busy time of the switch.
    fn after_switch(&mut self, index: usize, new: u8) -> Ps {
        match index {
            ext::PARTITION_CONFIG => return self.cfg.timing.partition_switch,
            ext::FLUSH_CACHE => self.ext_csd[index] = 0,
            ext::BOOT_WP => {
                // BOOT_WP_STATUS: 01 = power-on protected, 10 = permanent (per area)
                let s = boot_wp_status(new);
                self.ext_csd[ext::BOOT_WP_STATUS] = s | s << 2;
            }
            _ => {}
        }
        self.cfg.timing.switch_busy
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Can EXT_CSD[`index`] take `v`? Other modes-segment fields (ERASE_GROUP_DEF, BOOT_WP,
    /// USER_WP, BOOT_BUS_CONDITIONS, BOOT_CONFIG_PROT, cache and power fields, ...) are
    /// accepted as plain bytes; a finer model would check each field's R/W/E attributes.
    fn check_switch(&self, index: usize, v: u8) -> Result<(), String> {
        let dt = self.ext_csd[ext::DEVICE_TYPE];
        let (ok, why) = match index {
            ext::BUS_WIDTH => (bus_width_ok(v, dt), "bus width not supported"),
            ext::HS_TIMING => (hs_timing_ok(v, dt), "timing not supported by DEVICE_TYPE"),
            ext::PARTITION_CONFIG => (self.partition_present(v & 7), "partition not present"),
            _ => (true, ""),
        };
        if ok {
            Ok(())
        } else {
            Err(why.into())
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// PARTITION_ACCESS value `p` names an existing partition (RPMB only with RPMB_SIZE_MULT).
    fn partition_present(&self, p: u8) -> bool {
        p <= 2 || p == 3 && self.cfg.rpmb_size_mult > 0
    }

    // TRLC-LINKS: REQ-SIM-018
    fn cmd12_stop(&mut self, c: Cmd) -> SdCmdResult {
        // STOP_TRANSMISSION (§6.6.5): data -> tran (R1), rcv -> prg -> tran (R1b).
        let r = match c.st {
            State::Data => {
                let r = self.r1(c.st, 0);
                self.state = State::Tran;
                self.phase = Phase::None;
                return SdCmdResult::r48(r);
            }
            State::Rcv => self.r1(c.st, 0),
            _ => return self.illegal(c),
        };
        self.phase = Phase::None;
        let busy = self
            .busy_until
            .saturating_sub(c.at)
            .max(self.cfg.timing.short_busy);
        self.start_busy(c.at, busy, State::Tran);
        Self::r1b(r, busy)
    }

    // TRLC-LINKS: REQ-SIM-018
    fn check_address(&self, part: Partition, arg: u32, blocks: u64) -> u32 {
        let pos = self.data_pos(arg);
        let bl = if self.cfg.sector_mode() {
            SECTOR as u64
        } else {
            self.block_len as u64
        };
        let mut e = 0;
        if self.byte_addressed(part) && bl == SECTOR as u64 && !pos.is_multiple_of(bl) {
            e |= ST_ADDRESS_MISALIGN;
        }
        if pos + bl * blocks.max(1) > self.partition_bytes(part) {
            e |= ST_ADDRESS_OUT_OF_RANGE;
        }
        e
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Byte addressing applies (not sector mode, not RPMB).
    fn byte_addressed(&self, part: Partition) -> bool {
        !self.cfg.sector_mode() && part != Partition::Rpmb
    }

    // TRLC-LINKS: REQ-SIM-018
    fn cmd_read(&mut self, c: Cmd) -> SdCmdResult {
        if c.st != State::Tran {
            return self.illegal(c);
        }
        let part = self.active_partition();
        let left = if c.idx == 17 {
            Some(1)
        } else {
            self.block_count.take().map(|(n, _)| n)
        };
        if part == Partition::Rpmb {
            let r = self.r1(c.st, 0);
            self.state = State::Data;
            self.phase = Phase::Read { part, pos: 0, left };
            return SdCmdResult::r48(r);
        }
        let e = self.check_address(part, c.arg, left.unwrap_or(1) as u64);
        let r = self.r1(c.st, e);
        if e != 0 {
            // Error detected at the command: no data phase (the host sees a data time-out).
            return self.status_error(c, (e, r));
        }
        self.state = State::Data;
        self.phase = Phase::Read {
            part,
            pos: self.data_pos(c.arg),
            left,
        };
        SdCmdResult::r48(r)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// A data command refused with status error `e` (R1 `r`): reported, no data phase.
    fn status_error(&mut self, c: Cmd, (e, r): (u32, u32)) -> SdCmdResult {
        self.problem(
            c.at,
            format!("CMD{} {:#x}: status error {e:#010x}", c.idx, c.arg),
        );
        SdCmdResult::r48(r)
    }

    // TRLC-LINKS: REQ-SIM-018
    fn cmd_write(&mut self, c: Cmd) -> SdCmdResult {
        if c.st != State::Tran {
            return self.illegal(c);
        }
        let part = self.active_partition();
        let (left, reliable) = if c.idx == 24 {
            (Some(1), false)
        } else {
            self.block_count
                .take()
                .map_or((None, false), |(n, r)| (Some(n), r))
        };
        let (pos, e) = if part == Partition::Rpmb {
            (0, 0)
        } else {
            let pos = self.data_pos(c.arg);
            (pos, self.write_errors(part, (c.arg, pos), left))
        };
        let r = self.r1(c.st, e);
        if e != 0 {
            return self.status_error(c, (e, r));
        }
        self.state = State::Rcv;
        self.phase = Phase::Write {
            part,
            pos,
            left,
            reliable,
        };
        SdCmdResult::r48(r)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Status errors of a write command to `part` at (argument, byte position).
    fn write_errors(&self, part: Partition, (arg, pos): (u32, u64), left: Option<u32>) -> u32 {
        let mut e = self.check_address(part, arg, left.unwrap_or(1) as u64);
        if !self.cfg.sector_mode() && self.block_len != SECTOR as u32 {
            // WRITE_BL_PARTIAL = 0: writes use 512-byte blocks only.
            e |= ST_BLOCK_LEN_ERROR;
        }
        if e == 0 && self.write_protected(part, pos) {
            e |= ST_WP_VIOLATION;
        }
        e
    }

    // TRLC-LINKS: REQ-SIM-018
    fn cmd_set_clr_wp(&mut self, c: Cmd) -> SdCmdResult {
        if c.st != State::Tran {
            return self.illegal(c);
        }
        let pos = self.data_pos(c.arg);
        if pos >= self.user.len() || self.active_partition() != Partition::User {
            let r = self.r1(c.st, ST_ADDRESS_OUT_OF_RANGE);
            return SdCmdResult::r48(r);
        }
        let r = self.r1(c.st, 0);
        let g = pos / self.wp_group_bytes();
        if c.idx == 28 {
            self.set_wp(g);
        } else {
            self.clear_wp(g);
        }
        let t = self.cfg.timing.short_busy;
        self.start_busy(c.at, t, State::Tran);
        Self::r1b(r, t)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// SET_WRITE_PROT of group `g`. USER_WP: US_PERM_WP_EN (bit 2) makes CMD28 permanent,
    /// US_PWR_WP_EN (bit 0) power-on; otherwise temporary (§6.6.11).
    fn set_wp(&mut self, g: u64) {
        let uw = self.ext_csd[ext::USER_WP];
        let t = if uw & 0x04 != 0 {
            WpType::Permanent
        } else if uw & 0x01 != 0 {
            WpType::PowerOn
        } else {
            WpType::Temporary
        };
        self.wp.insert(g, t);
    }

    // TRLC-LINKS: REQ-SIM-018
    /// CLR_WRITE_PROT of group `g`: only temporary protection can be cleared.
    fn clear_wp(&mut self, g: u64) {
        match self.wp.get(&g) {
            Some(WpType::Temporary) => {
                self.wp.remove(&g);
            }
            Some(_) => self.pending |= ST_WP_VIOLATION,
            None => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn cmd_send_wp(&mut self, c: Cmd) -> SdCmdResult {
        // SEND_WRITE_PROT (32 groups, 1 bit each, first group in the LSB of the last byte) and
        // SEND_WRITE_PROT_TYPE (32 groups, 2 bits each).
        if c.st != State::Tran {
            return self.illegal(c);
        }
        let pos = self.data_pos(c.arg);
        if pos >= self.user.len() {
            let r = self.r1(c.st, ST_ADDRESS_OUT_OF_RANGE);
            return SdCmdResult::r48(r);
        }
        let g0 = pos / self.wp_group_bytes();
        let groups = (0..32u64).map(|i| self.wp.get(&(g0 + i)).copied());
        let data = if c.idx == 30 {
            let v = groups
                .enumerate()
                .fold(0u32, |v, (i, t)| v | (t.is_some() as u32) << i);
            v.to_be_bytes().to_vec()
        } else {
            let v = groups
                .enumerate()
                .fold(0u64, |v, (i, t)| v | wp_type_code(t) << (2 * i));
            v.to_be_bytes().to_vec()
        };
        let r = self.r1(c.st, 0);
        self.state = State::Data;
        self.phase = Phase::Fixed(data);
        SdCmdResult::r48(r)
    }

    // TRLC-LINKS: REQ-SIM-018
    fn cmd38_erase(&mut self, c: Cmd) -> SdCmdResult {
        if c.st != State::Tran {
            return self.illegal(c);
        }
        let (Some(s), Some(e)) = (self.erase_start.take(), self.erase_end.take()) else {
            let r = self.r1(c.st, ST_ERASE_SEQ_ERROR);
            return SdCmdResult::r48(r);
        };
        // arg: 0 erase (whole erase groups), 1 trim, 3 discard (write blocks); bit 31 secure.
        let unit = match c.arg & 0x7FFF_FFFF {
            0 => self.erase_group_bytes(),
            1 | 3 => SECTOR as u64,
            _ => {
                let r = self.r1(c.st, ST_ERASE_PARAM);
                return SdCmdResult::r48(r);
            }
        };
        let (lo, hi) = (s.min(e), s.max(e));
        let (start, end) = (lo / unit * unit, (hi / unit + 1) * unit);
        let skipped = self.erase_units(c.at, (start, end), unit);
        let part = self.active_partition();
        if part != Partition::Rpmb {
            self.last_erase = Some(Erased {
                part,
                start,
                end: end.min(self.partition_bytes(part)),
                fill: self.cfg.erased_value,
                wp_skipped: skipped,
            });
        }
        let r = self.r1(c.st, 0);
        if skipped {
            self.pending |= ST_WP_ERASE_SKIP;
        }
        let t = self.cfg.timing.erase;
        self.start_busy(c.at, t, State::Tran);
        Self::r1b(r, t)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Erase `start..end` of the active partition in `unit` steps, skipping write-protected
    /// units; true when one was skipped.
    fn erase_units(&mut self, at: Ps, (start, end): (u64, u64), unit: u64) -> bool {
        let part = self.active_partition();
        let fill = self.cfg.erased_value;
        let mut skipped = false;
        let mut a = start;
        while a < end.min(self.partition_bytes(part)) {
            let k = unit.min(end - a);
            if self.write_protected(part, a) {
                skipped = true;
            } else if part != Partition::Rpmb {
                self.store_of(part).fill_range(a, k, fill);
                self.note_written(at, part, (a, a + k));
            }
            a += k;
        }
        skipped
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Bytes `from..to` of `part` were written or erased: injected read errors of the user area
    /// may heal.
    #[inline]
    fn note_written(&mut self, at: Ps, part: Partition, (from, to): (u64, u64)) {
        if part == Partition::User {
            self.read_errors.written(at, from, to);
        }
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-042
    /// The card reads its own array: every other read of a store is the simulator's.
    fn device_reads(&mut self, p: Partition, pos: u64, buf: &mut [u8]) {
        let st = self.store_of(p);
        let was = st.set_reader(Reader::Device);
        st.read(pos, buf);
        st.set_reader(was);
    }

    // TRLC-LINKS: REQ-SIM-018
    // ------------------------------------------------------------------ data
    fn read_block(&mut self, at: Ps, buf: &mut [u8]) -> Result<(), SdDataError> {
        self.update(at);
        let phase = std::mem::replace(&mut self.phase, Phase::None);
        match (phase, self.state) {
            (Phase::Fixed(d), State::Data) => {
                self.read_fixed(at, &d, buf);
                Ok(())
            }
            (Phase::Read { part, pos, left }, State::Data) => {
                self.read_array_block(at, (part, pos, left), buf)
            }
            (Phase::Boot { part, pos }, State::Boot) => {
                self.device_reads(part, pos, buf);
                self.phase = Phase::Boot {
                    part,
                    pos: pos + buf.len() as u64,
                };
                Ok(())
            }
            (p, _) => {
                self.phase = p;
                self.problem(at, format!("host reads data in state {:?}", self.state));
                Err(SdDataError::Timeout)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// A fixed block (EXT_CSD, write-protect status, bus test); then back to tran.
    fn read_fixed(&mut self, at: Ps, d: &[u8], buf: &mut [u8]) {
        let k = d.len().min(buf.len());
        buf[..k].copy_from_slice(&d[..k]);
        buf[k..].fill(0);
        if buf.len() != d.len() {
            self.problem(
                at,
                format!("host read {} bytes of a {}-byte block", buf.len(), d.len()),
            );
        }
        self.state = State::Tran;
    }

    // TRLC-LINKS: REQ-SIM-018
    /// One block of an array read of `part` at `pos` with `left` blocks to go.
    fn read_array_block(
        &mut self,
        at: Ps,
        (part, pos, left): (Partition, u64, Option<u32>),
        buf: &mut [u8],
    ) -> Result<(), SdDataError> {
        let after = ((part, pos + buf.len() as u64), left.map(|n| n - 1));
        if part == Partition::Rpmb {
            self.rpmb.read_frame(buf);
            self.block_read(after.0, after.1);
            return Ok(());
        }
        if pos + buf.len() as u64 > self.partition_bytes(part) {
            // Multi-block read past the end (§6.13: ADDRESS_OUT_OF_RANGE, "X").
            self.pending |= ST_ADDRESS_OUT_OF_RANGE;
            self.phase = Phase::Read { part, pos, left };
            return Err(SdDataError::Timeout);
        }
        let bad = self.read_failure(at, (part, pos), buf.len());
        match bad {
            Some(ReadErrorKind::Timeout) => {
                self.phase = Phase::Read { part, pos, left };
                return Err(SdDataError::Timeout);
            }
            Some(ReadErrorKind::TimeoutTran) => {
                self.state = State::Tran;
                return Err(SdDataError::Timeout);
            }
            Some(ReadErrorKind::Crc) | None => {}
        }
        self.device_reads(part, pos, buf);
        self.block_read(after.0, after.1);
        if bad.is_none() {
            return Ok(());
        }
        // The device's best guess at the data: here the stored block, complemented.
        buf.iter_mut().for_each(|b| *b = !*b);
        Err(SdDataError::Crc)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// A block is out: the next one is at `pos` of `part`, with `left` blocks to go.
    fn block_read(&mut self, (part, pos): (Partition, u64), left: Option<u32>) {
        if left == Some(0) {
            self.state = State::Tran;
        } else {
            self.phase = Phase::Read { part, pos, left };
        }
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-118
    /// How the read of a block of `n` bytes fails: by a bad sector, which the card also tells in its
    /// status, or by an injected fault.
    fn read_failure(&mut self, at: Ps, place: (Partition, u64), n: usize) -> Option<ReadErrorKind> {
        if let Some(kind) = self.read_error(at, place, n) {
            self.pending |= ST_DEVICE_ECC_FAILED;
            return Some(kind);
        }
        let is_read = |k| {
            use FaultKind as K;
            matches!(k, K::Silent | K::ReadCrc | K::ReadStatus | K::StuckRead)
        };
        match self.strike(at, place, is_read)? {
            FaultKind::Silent => Some(ReadErrorKind::Timeout),
            FaultKind::ReadCrc => Some(ReadErrorKind::Crc),
            FaultKind::StuckRead => {
                self.set_stuck_busy(at, true);
                None
            }
            _ => {
                self.report_error();
                None
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// The injected read error a read of `n` bytes of `part` at `pos` hits.
    fn read_error(
        &mut self,
        at: Ps,
        (part, pos): (Partition, u64),
        n: usize,
    ) -> Option<ReadErrorKind> {
        if part != Partition::User {
            return None;
        }
        let kind = self.read_errors.hit(at, pos, n as u64)?;
        self.problem(
            at,
            format!(
                "read of sector {:#x}: injected read error",
                pos / SECTOR as u64
            ),
        );
        Some(kind)
    }

    // TRLC-LINKS: REQ-SIM-018
    fn write_block(&mut self, at: Ps, data: &[u8]) -> Result<Ps, SdDataError> {
        self.update(at);
        let phase = std::mem::replace(&mut self.phase, Phase::None);
        match (phase, self.state) {
            (Phase::BusTestWrite, State::Btst) => {
                self.bus_test = data.to_vec();
                Ok(0)
            }
            (
                Phase::Write {
                    part,
                    pos,
                    left,
                    reliable,
                },
                State::Rcv,
            ) => self.write_array_block(at, (part, pos, left, reliable), data),
            (p, _) => {
                self.phase = p;
                self.problem(at, format!("host writes data in state {:?}", self.state));
                Err(SdDataError::Refused)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// One block of an array write: `(part, pos, left, reliable)` of the write phase.
    fn write_array_block(
        &mut self,
        at: Ps,
        w: (Partition, u64, Option<u32>, bool),
        data: &[u8],
    ) -> Result<Ps, SdDataError> {
        let (part, pos, left, reliable) = w;
        let is_busy = |k| matches!(k, FaultKind::Busy(_) | FaultKind::StuckWrite);
        let busy = self.strike(at, (part, pos), is_busy);
        let t = match busy {
            Some(FaultKind::Busy(t)) => t,
            Some(_) => sim_core::sd::BUSY_FOREVER,
            _ => self.cfg.timing.write_block,
        };
        if let Err(e) = self.store_block(at, (part, pos), data) {
            self.phase = Phase::Write {
                part,
                pos,
                left,
                reliable,
            };
            return Err(e);
        }
        let left = left.map(|n| n - 1);
        if left == Some(0) {
            self.start_busy(at, t, State::Tran);
        } else {
            self.busy_until = at + t;
            self.phase = Phase::Write {
                part,
                pos: pos + data.len() as u64,
                left,
                reliable,
            };
        }
        Ok(t)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Write one block to `part` at `pos` (RPMB: a request frame); out of range and write
    /// protection refuse it with the error bit pending.
    fn store_block(
        &mut self,
        at: Ps,
        (part, pos): (Partition, u64),
        data: &[u8],
    ) -> Result<(), SdDataError> {
        if part == Partition::Rpmb {
            if let Some(s) = self.rpmb.write_frame(data) {
                self.problem(at, s);
            }
            return Ok(());
        }
        let refuses = |k| {
            use FaultKind as K;
            let lost = matches!(k, K::WriteCrc | K::Program);
            lost || matches!(k, K::WriteCrcStored | K::ProgramStored)
        };
        let fault = self.strike(at, (part, pos), refuses);
        match fault {
            Some(FaultKind::Program) => {
                self.pending |= ST_ERROR;
                self.faults.odd_write = Some(OddWrite::Lost);
                return Ok(());
            }
            Some(FaultKind::WriteCrc) => return Err(SdDataError::Crc),
            _ => {}
        }
        let err = if pos + data.len() as u64 > self.partition_bytes(part) {
            ST_ADDRESS_OUT_OF_RANGE
        } else if self.write_protected(part, pos) {
            ST_WP_VIOLATION
        } else {
            self.store_of(part).write(pos, data);
            self.note_written(at, part, (pos, pos + data.len() as u64));
            match fault {
                Some(FaultKind::ProgramStored) => self.pending |= ST_ERROR,
                Some(_) => {
                    self.faults.odd_write = Some(OddWrite::Stored);
                    return Err(SdDataError::Crc);
                }
                None => {}
            }
            return Ok(());
        };
        self.pending |= err;
        Err(SdDataError::Refused)
    }
}

// TRLC-LINKS: REQ-SIM-018
impl SdCard for Emmc {
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-018
    fn read_access_ps(&self) -> Ps {
        Emmc::read_access_ps(self)
    }
    // TRLC-LINKS: REQ-SIM-018
    /// BUS_WIDTH; in the bus test (CMD19, CMD14) the host tries the lines it likes.
    fn data_lines(&self) -> Option<u32> {
        let in_test = self.state == State::Btst || !self.bus_test.is_empty();
        (!in_test).then(|| u32::from(self.bus_width().0))
    }
    // TRLC-LINKS: REQ-SIM-018
    fn command(&mut self, at: Ps, index: u8, arg: u32) -> SdCmdResult {
        if self.log.len() < self.max_log {
            self.log.push((at, index, arg));
        }
        if index != 14 {
            self.bus_test.clear();
        }
        let fault = self.command_fault(at, (index, arg));
        if fault == Some(CommandFault::Lost) {
            return SdCmdResult::none();
        }
        let mut r = self.cmd(at, index, arg);
        match fault {
            Some(CommandFault::Answer) => r.crc_ok = false,
            Some(CommandFault::Status) => {
                if let SdResponse::R48(v) = &mut r.resp {
                    *v |= ST_ERROR;
                }
            }
            Some(CommandFault::Stuck) => {
                self.set_stuck_busy(at, true);
                r.busy_ps = sim_core::sd::BUSY_FOREVER;
            }
            _ => {}
        }
        r
    }
    // TRLC-LINKS: REQ-SIM-018
    fn read_data(&mut self, at: Ps, buf: &mut [u8]) -> Result<(), SdDataError> {
        let fails = self.mode_fails(at);
        self.read_block(at, buf)?;
        if fails {
            buf.iter_mut().for_each(|b| *b = !*b);
            return Err(SdDataError::Crc);
        }
        Ok(())
    }
    // TRLC-LINKS: REQ-SIM-018
    fn write_data(&mut self, at: Ps, data: &[u8]) -> Result<Ps, SdDataError> {
        if self.mode_fails(at) {
            return Err(SdDataError::Crc);
        }
        let r = self.write_block(at, data);
        if r == Ok(sim_core::sd::BUSY_FOREVER) {
            self.set_stuck_busy(at, true);
        }
        r
    }
}

/// RPMB stub (§6.6.22): no key is ever programmed. Every authenticated request is answered
/// with result 0x0007 "authentication key not yet programmed"; a key-programming request is
/// refused with 0x0001 "general failure" so a simulated run can never lock a key in.
#[derive(Default, Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Rpmb {
    /// Response type and result for the next read frame.
    next: Option<(u16, u16)>,
    /// Last write request awaiting a result-read request.
    last_write: Option<u16>,
}

impl Rpmb {
    // TRLC-LINKS: REQ-SIM-018
    // Frame layout (512 bytes, big-endian fields): stuff 0..196, key/MAC 196..228,
    // data 228..484, nonce 484..500, write counter 500..504, address 504..506,
    // block count 506..508, result 508..510, request/response 510..512.
    fn write_frame(&mut self, f: &[u8]) -> Option<String> {
        if f.len() < 512 {
            return Some(format!("RPMB frame of {} bytes", f.len()));
        }
        let req = u16::from_be_bytes([f[510], f[511]]);
        match req {
            0x0001 => {
                self.last_write = Some(0x0001);
                Some("RPMB key programming refused by the stub".into())
            }
            0x0003 => {
                self.last_write = Some(0x0003);
                None
            }
            0x0005 => {
                self.next = Some(self.result_of_last_write());
                None
            }
            0x0002 | 0x0004 => {
                self.next = Some((req << 8, 0x0007));
                None
            }
            _ => Some(format!("RPMB request type {req:#06x}")),
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Result read request (0005): (response type, result) for the last write request.
    fn result_of_last_write(&mut self) -> (u16, u16) {
        match self.last_write.take() {
            Some(0x0001) => (0x0100, 0x0001),
            Some(r) => (r << 8, 0x0007),
            None => (0x0300, 0x0007),
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn read_frame(&mut self, buf: &mut [u8]) {
        buf.fill(0);
        if let Some((resp, result)) = self.next.take() {
            if buf.len() >= 512 {
                buf[508..510].copy_from_slice(&result.to_be_bytes());
                buf[510..512].copy_from_slice(&resp.to_be_bytes());
            }
        }
    }
}

#[cfg(feature = "snapshot")]
impl Emmc {
    // TRLC-LINKS: REQ-SIM-020
    /// After a snapshot load: take the base image files from the live device.
    pub fn snapshot_rebase(&mut self, live: &Emmc) {
        self.user.snapshot_rebase(&live.user);
        for (b, l) in self.boot.iter_mut().zip(&live.boot) {
            b.snapshot_rebase(l);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const RCA: u32 = 0x0001_0000;

    fn r1(r: SdCmdResult) -> u32 {
        match r.resp {
            SdResponse::R48(v) => v,
            x => panic!("expected R1, got {x:?}"),
        }
    }
    fn state_of(st: u32) -> u32 {
        (st >> 9) & 0xF
    }

    /// Identification and select, as a host does it (§6.4).
    fn bring_up(e: &mut Emmc) -> Ps {
        let mut t = 0;
        assert_eq!(e.command(t, 0, 0).resp, SdResponse::None);
        // SD host probing: CMD8, CMD5, CMD55 get no response
        assert_eq!(e.command(t, 8, 0x1AA).resp, SdResponse::None);
        assert_eq!(e.command(t, 5, 0).resp, SdResponse::None);
        assert_eq!(e.command(t, 55, 0).resp, SdResponse::None);
        assert_eq!(e.command(t, 0, 0).resp, SdResponse::None);
        loop {
            let ocr = r1(e.command(t, 1, 0x40FF_8080));
            t += 1_000_000;
            if ocr & OCR_BUSY_DONE != 0 {
                break;
            }
        }
        assert!(matches!(e.command(t, 2, 0).resp, SdResponse::R136(_)));
        let st = r1(e.command(t, 3, RCA));
        assert_eq!(state_of(st), 2);
        assert!(matches!(e.command(t, 9, RCA).resp, SdResponse::R136(_)));
        let st = r1(e.command(t, 7, RCA));
        assert_eq!(state_of(st), 3);
        assert_eq!(e.state(), State::Tran);
        t
    }

    fn small() -> Emmc {
        let mut c = EmmcConfig::new(64 << 20); // 64 MiB: byte addressing
        c.timing = EmmcTiming::fast();
        c.boot_size_mult = 1;
        c.rpmb_size_mult = 1;
        Emmc::in_memory(c)
    }

    fn big() -> Emmc {
        let mut c = EmmcConfig::new(4 << 30); // 4 GiB: sector addressing
        c.timing = EmmcTiming::fast();
        Emmc::in_memory(c)
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn crc7_known_values() {
        // CMD0 arg 0: 0x40 00 00 00 00 -> CRC7 0x4A; CMD17 arg 0 -> 0x2A (SD spec examples).
        assert_eq!(crc7(&[0x40, 0, 0, 0, 0]), 0x4A);
        assert_eq!(crc7(&[0x51, 0, 0, 0, 0]), 0x2A);
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn identification_and_status() {
        let mut e = big();
        let t = bring_up(&mut e);
        // previous illegal CMD8/CMD5/CMD55 were cleared by CMD0; CMD3's response carried none
        let st = r1(e.command(t, 13, RCA));
        assert_eq!(state_of(st), 4);
        assert_ne!(st & ST_READY_FOR_DATA, 0);
        // wrong RCA: no response
        assert_eq!(e.command(t, 13, 0x0002_0000).resp, SdResponse::None);
        // OCR reports sector mode for 4 GiB
        assert_eq!(e.ocr() & OCR_SECTOR_MODE, OCR_SECTOR_MODE);
        // CSD C_SIZE = 0xFFF, structure 3; CID MID placeholder, CRC7 + end bit
        let csd = e.csd();
        assert_eq!(csd[3] >> 30, 3);
        assert_eq!(((csd[2] & 0x3FF) << 2) | (csd[1] >> 30), 0xFFF);
        assert_eq!(csd[0] & 1, 1);
        assert_eq!(e.cid()[3] >> 24, 0x00);
    }

    /// A 4 GiB device with a 2 ms power-up, polled with CMD1 until ready.
    fn ready_after_power_up() -> Emmc {
        let mut c = EmmcConfig::new(4 << 30);
        c.timing.power_up = 2 * PS_PER_MS;
        c.timing.min_busy_polls = 1;
        let mut e = Emmc::in_memory(c);
        e.command(0, 0, 0);
        assert_eq!(r1(e.command(0, 1, 0x40FF_8080)) & OCR_BUSY_DONE, 0);
        assert_eq!(r1(e.command(PS_PER_MS, 1, 0x40FF_8080)) & OCR_BUSY_DONE, 0);
        assert_eq!(r1(e.command(2 * PS_PER_MS, 1, 0x40FF_8080)), 0xC0FF_8080);
        e
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn ocr_busy_until_power_up_time() {
        assert_eq!(ready_after_power_up().state(), State::Ready);
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn cmd1_in_ready_is_illegal_and_cleared_by_read() {
        let mut e = ready_after_power_up();
        // CMD1 now illegal (state ready): no response, ILLEGAL_COMMAND in next status
        assert_eq!(
            e.command(3 * PS_PER_MS, 1, 0x40FF_8080).resp,
            SdResponse::None
        );
        e.command(3 * PS_PER_MS, 2, 0);
        let st = r1(e.command(3 * PS_PER_MS, 3, RCA));
        assert_ne!(st & ST_ILLEGAL_COMMAND, 0);
        let st = r1(e.command(3 * PS_PER_MS, 13, RCA));
        assert_eq!(st & ST_ILLEGAL_COMMAND, 0, "clear by read");
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn incompatible_voltage_goes_inactive() {
        let mut e = big();
        e.command(0, 0, 0);
        assert_eq!(e.command(0, 1, 0x0000_0100).resp, SdResponse::None); // only 2.0-2.1 V
        assert_eq!(e.state(), State::Ina);
        assert_eq!(e.command(0, 0, 0).resp, SdResponse::None);
        assert_eq!(e.state(), State::Ina);
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn ext_csd_and_switch() {
        let mut e = big();
        let t = bring_up(&mut e);
        r1(e.command(t, 8, 0));
        assert_eq!(e.state(), State::Data);
        let mut b = [0u8; 512];
        e.read_data(t, &mut b).unwrap();
        assert_eq!(e.state(), State::Tran);
        assert_eq!(
            u32::from_le_bytes(b[212..216].try_into().unwrap()),
            (4u64 << 30 >> 9) as u32
        );
        assert_eq!(b[ext::EXT_CSD_REV], 7);
        // 8-bit bus: write byte mode
        let r = e.command(t, 6, 0x03B7_0200);
        assert!(r.busy_ps > 0);
        assert_eq!(e.state(), State::Prg);
        let st = r1(e.command(t, 13, RCA));
        assert_eq!(state_of(st), 7);
        assert_eq!(st & ST_READY_FOR_DATA, 0);
        let t = t + r.busy_ps;
        let st = r1(e.command(t, 13, RCA));
        assert_eq!(state_of(st), 4);
        assert_eq!(st & ST_SWITCH_ERROR, 0);
        assert_eq!(e.bus_width(), (8, false));
        // HS timing
        e.command(t, 6, 0x03B9_0100);
        assert_eq!(e.hs_timing(), 1);
        // set-bits / clear-bits modes on ERASE_GROUP_DEF
        let t = t + PS_PER_MS;
        e.command(t, 6, 0x01AF_0100);
        assert_eq!(e.ext_csd()[ext::ERASE_GROUP_DEF], 1);
        let t = t + PS_PER_MS;
        e.command(t, 6, 0x02AF_0100);
        assert_eq!(e.ext_csd()[ext::ERASE_GROUP_DEF], 0);
        // read-only field: SWITCH_ERROR in the next status
        let t = t + PS_PER_MS;
        e.command(t, 6, 0x03C0_0500);
        let t = t + PS_PER_MS;
        let st = r1(e.command(t, 13, RCA));
        assert_ne!(st & ST_SWITCH_ERROR, 0);
        assert_eq!(e.ext_csd()[ext::EXT_CSD_REV], 7);
        // HS200 not in DEVICE_TYPE
        e.command(t, 6, 0x03B9_0200);
        let st = r1(e.command(t + PS_PER_MS, 13, RCA));
        assert_ne!(st & ST_SWITCH_ERROR, 0);
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn sector_read_write_multi() {
        let mut e = big();
        let mut t = bring_up(&mut e);
        // CMD23 + CMD25 of 2 blocks at sector 100
        r1(e.command(t, 23, 2));
        r1(e.command(t, 25, 100));
        assert_eq!(e.state(), State::Rcv);
        let busy = e.write_data(t, &[0xAA; 512]).unwrap();
        assert!(busy > 0);
        e.write_data(t, &[0xBB; 512]).unwrap();
        assert_eq!(e.state(), State::Prg);
        t += PS_PER_MS;
        // open-ended CMD18 then CMD12
        r1(e.command(t, 18, 100));
        let mut b = [0u8; 512];
        e.read_data(t, &mut b).unwrap();
        assert_eq!(b, [0xAA; 512]);
        e.read_data(t, &mut b).unwrap();
        assert_eq!(b, [0xBB; 512]);
        let st = r1(e.command(t, 12, 0));
        assert_eq!(state_of(st), 5);
        assert_eq!(e.state(), State::Tran);
        // single block read
        r1(e.command(t, 17, 101));
        e.read_data(t, &mut b).unwrap();
        assert_eq!(b[0], 0xBB);
        assert_eq!(e.state(), State::Tran);
        // CMD25 open-ended + CMD12 -> prg -> tran
        r1(e.command(t, 25, 7));
        e.write_data(t, &[1; 512]).unwrap();
        let r = e.command(t, 12, 0);
        assert_eq!(state_of(r1(r)), 6);
        assert!(r.busy_ps > 0);
        assert_eq!(e.state(), State::Prg);
        t += r.busy_ps;
        assert_eq!(state_of(r1(e.command(t, 13, RCA))), 4);
        // out of range at the command
        let st = r1(e.command(t, 17, (4u32 << 21) + 5));
        assert_ne!(st & ST_ADDRESS_OUT_OF_RANGE, 0);
        assert_eq!(e.state(), State::Tran);
    }

    fn read_error(first: u64, heal: bool, kind: ReadErrorKind) -> ReadError {
        ReadError {
            first,
            count: 1,
            heal,
            kind,
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn read_error_stops_the_transfer_until_cmd12() {
        let mut e = big();
        let mut t = bring_up(&mut e);
        e.store(Partition::User)
            .unwrap()
            .write(100 * 512, &[7; 1536]);
        e.set_read_errors(&[read_error(101, true, ReadErrorKind::Timeout)])
            .unwrap();
        let mut b = [0u8; 512];
        // the block before the bad one arrives; the bad one never starts
        r1(e.command(t, 18, 100));
        e.read_data(t, &mut b).unwrap();
        assert_eq!(b, [7; 512]);
        assert_eq!(e.read_data(t, &mut b), Err(SdDataError::Timeout));
        assert_eq!(e.state(), State::Data);
        // reported once, by the next response, with the state still data
        let st = r1(e.command(t, 12, 0));
        assert_eq!((st & ST_DEVICE_ECC_FAILED, state_of(st)), (1 << 21, 5));
        assert_eq!(r1(e.command(t, 13, RCA)) & ST_DEVICE_ECC_FAILED, 0);
        // a single-block read: the same; no other command is legal before CMD12
        r1(e.command(t, 17, 101));
        assert_eq!(e.read_data(t, &mut b), Err(SdDataError::Timeout));
        let st = r1(e.command(t, 13, RCA));
        assert_eq!((st & ST_DEVICE_ECC_FAILED, state_of(st)), (1 << 21, 5));
        assert_eq!(e.command(t, 24, 101).resp, SdResponse::None);
        r1(e.command(t, 12, 0));
        // the neighbours read
        r1(e.command(t, 17, 102));
        e.read_data(t, &mut b).unwrap();
        // a write heals the sector
        r1(e.command(t, 24, 101));
        t += e.write_data(t, &[9; 512]).unwrap();
        r1(e.command(t, 17, 101));
        e.read_data(t, &mut b).unwrap();
        assert_eq!(b, [9; 512]);
        let (n, s) = e.read_error_sectors().next().unwrap();
        assert_eq!((n, s.failed, s.writes), (101, 2, 1));
        assert!(s.healed_at.is_some());
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn read_error_that_ends_the_read() {
        let mut e = big();
        let t = bring_up(&mut e);
        e.set_read_errors(&[read_error(101, true, ReadErrorKind::TimeoutTran)])
            .unwrap();
        r1(e.command(t, 18, 100));
        let mut b = [0u8; 512];
        e.read_data(t, &mut b).unwrap();
        assert_eq!(e.read_data(t, &mut b), Err(SdDataError::Timeout));
        let st = r1(e.command(t, 13, RCA));
        assert_eq!((st & ST_DEVICE_ECC_FAILED, state_of(st)), (1 << 21, 4));
        r1(e.command(t, 17, 100));
        e.read_data(t, &mut b).unwrap();
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn read_error_as_crc_and_without_healing() {
        let mut e = big();
        let mut t = bring_up(&mut e);
        e.set_read_errors(&[read_error(101, false, ReadErrorKind::Crc)])
            .unwrap();
        r1(e.command(t, 24, 101));
        t += e.write_data(t, &[9; 512]).unwrap();
        // the transfer goes on past the bad block; the data is not what was written
        r1(e.command(t, 23, 2));
        r1(e.command(t, 18, 101));
        let mut b = [0u8; 512];
        assert_eq!(e.read_data(t, &mut b), Err(SdDataError::Crc));
        assert_ne!(b, [9; 512]);
        e.read_data(t, &mut b).unwrap();
        assert_eq!(e.state(), State::Tran);
        assert_ne!(r1(e.command(t, 13, RCA)) & ST_DEVICE_ECC_FAILED, 0);
        let (_, s) = e.read_error_sectors().next().unwrap();
        assert_eq!((s.failed, s.writes, s.healed_at), (1, 1, None));
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn read_errors_heal_by_trim_and_are_checked() {
        let mut e = big();
        let t = bring_up(&mut e);
        let two = ReadError {
            count: 2,
            ..read_error(100, true, ReadErrorKind::Timeout)
        };
        e.set_read_errors(&[two]).unwrap();
        for (c, a) in [(35, 100), (36, 100), (38, 1)] {
            r1(e.command(t, c, a));
        }
        let healed: Vec<_> = e
            .read_error_sectors()
            .map(|(n, s)| (n, s.healed_at.is_some()))
            .collect();
        assert_eq!(healed, [(100, true), (101, false)]);
        assert_eq!(e.read_errors(), [two]);
        let last = (4u64 << 30) / 512;
        for (first, count) in [(last, 1), (last - 1, 2), (5, 0), (u64::MAX, 2)] {
            let bad = ReadError {
                first,
                count,
                ..two
            };
            assert!(e.set_read_errors(&[bad]).is_err());
        }
        e.set_read_errors(&[]).unwrap();
        assert_eq!(e.read_error_sectors().count(), 0);
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn byte_addressing_small_device() {
        let mut e = small();
        assert_eq!(e.ocr() & OCR_SECTOR_MODE, 0);
        let t = bring_up(&mut e);
        r1(e.command(t, 24, 1024)); // byte address = sector 2
        e.write_data(t, &[0x5A; 512]).unwrap();
        let t = t + PS_PER_MS;
        let mut b = [0u8; 4];
        e.store(Partition::User).unwrap().read(1024, &mut b);
        assert_eq!(b, [0x5A; 4]);
        // misaligned byte address
        let st = r1(e.command(t, 17, 1000));
        assert_ne!(st & ST_ADDRESS_MISALIGN, 0);
        // partial read with CMD16 = 4
        r1(e.command(t, 16, 4));
        r1(e.command(t, 17, 1026));
        let mut b = [0u8; 4];
        e.read_data(t, &mut b).unwrap();
        assert_eq!(b, [0x5A; 4]);
        // C_SIZE: 64 MiB / 256 KiB - 1 = 255
        let csd = e.csd();
        assert_eq!(((csd[2] & 0x3FF) << 2) | (csd[1] >> 30), 255);
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn boot_partitions_and_protection() {
        let mut e = small();
        let mut t = bring_up(&mut e);
        // select boot 1 for access (PARTITION_CONFIG = 0x01)
        let r = e.command(t, 6, 0x03B3_0100);
        t += r.busy_ps;
        assert_eq!(e.active_partition(), Partition::Boot1);
        r1(e.command(t, 24, 0));
        e.write_data(t, &[0x11; 512]).unwrap();
        t += PS_PER_MS;
        // beyond 128 KiB boot partition
        let st = r1(e.command(t, 17, 128 * 1024));
        assert_ne!(st & ST_ADDRESS_OUT_OF_RANGE, 0);
        // power-on write protect boot areas
        let r = e.command(t, 6, 0x03AD_0100);
        t += r.busy_ps;
        let st = r1(e.command(t, 24, 512));
        assert_ne!(st & ST_WP_VIOLATION, 0);
        assert_eq!(e.state(), State::Tran);
        // back to user
        let r = e.command(t, 6, 0x03B3_0000);
        t += r.busy_ps;
        assert_eq!(e.active_partition(), Partition::User);
        // power cycle clears power-on protection
        e.power_cycle();
        assert_eq!(e.ext_csd()[ext::BOOT_WP] & 1, 0);
        let _ = t;
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn alternative_boot() {
        let mut e = small();
        let mut t = bring_up(&mut e);
        e.store(Partition::Boot1).unwrap().write(0, b"BOOTDATA");
        // BOOT_PARTITION_ENABLE = 1 (boot 1)
        let r = e.command(t, 6, 0x03B3_0800);
        t += r.busy_ps;
        e.command(t, 0, 0xF0F0_F0F0);
        assert_eq!(e.state(), State::PreIdle);
        e.command(t, 0, 0xFFFF_FFFA);
        assert_eq!(e.state(), State::Boot);
        let mut b = [0u8; 512];
        e.read_data(t, &mut b).unwrap();
        assert_eq!(&b[..8], b"BOOTDATA");
        e.command(t, 0, 0);
        assert_eq!(e.state(), State::Idle);
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn erase_and_trim() {
        let mut e = big();
        let mut t = bring_up(&mut e);
        e.store(Partition::User).unwrap().write(0, &[0xFF; 4096]);
        // trim sectors 1..2
        r1(e.command(t, 35, 1));
        r1(e.command(t, 36, 2));
        let r = e.command(t, 38, 1);
        t += r.busy_ps;
        let mut b = [0u8; 4];
        let s = e.store(Partition::User).unwrap();
        s.read(0, &mut b);
        assert_eq!(b, [0xFF; 4]);
        s.read(512, &mut b);
        assert_eq!(b, [0; 4]);
        s.read(3 * 512, &mut b);
        assert_eq!(b, [0xFF; 4]);
        // CMD38 without start/end
        let st = r1(e.command(t, 38, 0));
        assert_ne!(st & ST_ERASE_SEQ_ERROR, 0);
        // erase rounds to the erase group (CSD: 512 KiB)
        r1(e.command(t, 35, 0));
        r1(e.command(t, 36, 0));
        let r = e.command(t, 38, 0);
        t += r.busy_ps;
        e.store(Partition::User).unwrap().read(0, &mut b);
        assert_eq!(b, [0; 4]);
        let _ = t;
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn temporary_write_protect() {
        let mut e = big();
        let mut t = bring_up(&mut e);
        let r = e.command(t, 28, 0);
        t += r.busy_ps;
        let st = r1(e.command(t, 24, 0));
        assert_ne!(st & ST_WP_VIOLATION, 0);
        r1(e.command(t, 30, 0));
        let mut b = [0u8; 4];
        e.read_data(t, &mut b).unwrap();
        assert_eq!(b, [0, 0, 0, 1]);
        let r = e.command(t, 29, 0);
        t += r.busy_ps;
        assert_eq!(state_of(r1(e.command(t, 24, 0))), 4);
        e.write_data(t, &[0; 512]).unwrap();
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn rpmb_stub() {
        let mut e = small();
        let mut t = bring_up(&mut e);
        let r = e.command(t, 6, 0x03B3_0300);
        t += r.busy_ps;
        assert_eq!(e.active_partition(), Partition::Rpmb);
        // read write counter request
        let mut f = [0u8; 512];
        f[510..512].copy_from_slice(&0x0002u16.to_be_bytes());
        r1(e.command(t, 23, 1));
        r1(e.command(t, 25, 0));
        e.write_data(t, &f).unwrap();
        t += PS_PER_MS;
        r1(e.command(t, 23, 1));
        r1(e.command(t, 18, 0));
        let mut out = [0u8; 512];
        e.read_data(t, &mut out).unwrap();
        assert_eq!(u16::from_be_bytes([out[510], out[511]]), 0x0200);
        assert_eq!(u16::from_be_bytes([out[508], out[509]]), 0x0007);
        assert_eq!(e.state(), State::Tran);
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn sleep_and_deselect() {
        let mut e = big();
        let mut t = bring_up(&mut e);
        assert_eq!(e.command(t, 7, 0).resp, SdResponse::None); // deselect
        assert_eq!(e.state(), State::Stby);
        let r = e.command(t, 5, RCA | 1 << 15);
        t += r.busy_ps;
        // in sleep only CMD0 and CMD5 are accepted (§6.6.21)
        assert_eq!(e.command(t, 13, RCA).resp, SdResponse::None);
        assert_eq!(e.state(), State::Slp);
        assert_eq!(e.command(t, 17, 0).resp, SdResponse::None);
        let r = e.command(t, 5, RCA);
        // the refused CMD13/CMD17 are reported in the next response
        assert_ne!(r1(r) & ST_ILLEGAL_COMMAND, 0);
        t += r.busy_ps;
        assert_eq!(state_of(r1(e.command(t, 13, RCA))), 3);
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn bus_test() {
        let mut e = big();
        let t = bring_up(&mut e);
        assert_eq!(e.data_lines(), Some(1));
        r1(e.command(t, 19, 0));
        assert_eq!(e.data_lines(), None, "any width");
        e.write_data(t, &[0x5A, 0xA5, 0, 0, 0, 0, 0, 0]).unwrap();
        r1(e.command(t, 14, 0));
        assert_eq!(e.data_lines(), None);
        let mut b = [0u8; 8];
        e.read_data(t, &mut b).unwrap();
        assert_eq!(&b[..2], &[0xA5, 0x5A]);
        assert_eq!(e.state(), State::Tran);
        r1(e.command(t, 13, RCA));
        assert_eq!(e.data_lines(), Some(1));
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn image_file_is_copy_on_write() {
        let d = std::env::temp_dir().join(format!("devices-emmc-test-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        let p = d.join("user.img");
        std::fs::write(&p, vec![0x77u8; 8192]).unwrap();
        let mut c = EmmcConfig::new(0);
        c.timing = EmmcTiming::fast();
        let mut e = Emmc::from_image(c, &p).unwrap();
        assert_eq!(e.cfg.user_sectors, 16);
        let t = bring_up(&mut e);
        r1(e.command(t, 24, 0));
        e.write_data(t, &[1; 512]).unwrap();
        assert_eq!(std::fs::read(&p).unwrap()[0], 0x77);
        let out = d.join("out.img");
        e.save_user_as(&out).unwrap();
        let o = std::fs::read(&out).unwrap();
        assert_eq!((o[0], o[512]), (1, 0x77));
    }

    // TRLC-LINKS: REQ-SIM-018
    /// `sector_addressing` turns the capacity rule round, both ways: OCR bit 30 and the meaning
    /// of the argument (JESD84-B50 §6.6.3).
    #[test]
    fn addressing_can_be_forced() {
        for (bytes, sector) in [(4u64 << 30, false), (64 << 20, true)] {
            let mut c = EmmcConfig::new(bytes);
            c.timing = EmmcTiming::fast();
            c.sector_addressing = Some(sector);
            let mut e = Emmc::in_memory(c);
            assert_eq!(e.ocr() & OCR_SECTOR_MODE != 0, sector);
            let t = bring_up(&mut e);
            e.store(Partition::User).unwrap().write(1024, &[0x5A; 512]);
            r1(e.command(t, 17, if sector { 2 } else { 1024 }));
            let mut b = [0; 512];
            e.read_data(t, &mut b).unwrap();
            assert_eq!(b, [0x5A; 512]);
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// A device stuck busy reports prg for ever, survives CMD0 (CMD1 never gets ready), refuses
    /// a loader's read, and is freed by a power cycle or by taking the fault back.
    #[test]
    fn stuck_busy_until_power_cycle() {
        let hour = 3600 * sim_core::PS_PER_S;
        let mut e = small();
        let t = bring_up(&mut e);
        e.set_stuck_busy(t, true);
        assert_eq!(state_of(r1(e.command(t + hour, 13, RCA))), 7);
        assert_eq!(e.command(t + hour, 17, 0).resp, SdResponse::None);
        assert!(e.read_sectors(t, 0, &mut [0; 512]).is_err());
        e.command(t + hour, 0, 0);
        for k in 0..10 {
            let o = r1(e.command(t + (2 + k) * hour, 1, 0x40FF_8080));
            assert_eq!(o & OCR_BUSY_DONE, 0);
        }
        e.power_cycle();
        let t = bring_up(&mut e);
        e.set_stuck_busy(t, true);
        e.set_stuck_busy(t + 5, false);
        assert_eq!(state_of(r1(e.command(t + 6, 13, RCA))), 4);
        assert!(e.read_sectors(t, 0, &mut [0; 512]).is_ok());
    }

    // TRLC-LINKS: REQ-SIM-018
    /// An injected error status appears in one response, after the data was stored.
    #[test]
    fn error_status_after_the_last_block() {
        let mut e = small();
        let t = bring_up(&mut e);
        r1(e.command(t, 24, 512));
        e.write_data(t, &[7; 512]).unwrap();
        e.report_error();
        let t = t + sim_core::PS_PER_S;
        assert_ne!(r1(e.command(t, 13, RCA)) & ST_ERROR, 0);
        assert_eq!(r1(e.command(t, 13, RCA)) & ST_ERROR, 0);
        assert_eq!(e.sending(), None);
    }

    // TRLC-LINKS: REQ-SIM-118
    #[test]
    fn a_fault_strikes_its_sector_so_many_times() {
        let mut e = big();
        let mut now = bring_up(&mut e);
        let fault = |kind, times| Fault {
            kind,
            sector: 101,
            times,
            after: 0,
        };
        let mut b = [0u8; 512];
        let mut put = |e: &mut Emmc, v: u8| {
            now += PS_PER_MS;
            r1(e.command(now, 24, 101));
            let r = e.write_data(now, &[v; 512]);
            now += r.unwrap_or(0) + PS_PER_MS;
            r.map(|_| now).map_err(|error| (error, now))
        };
        let mut t = put(&mut e, 1).unwrap();
        // the CRC status of the block itself tells; the old content stays
        e.inject(fault(FaultKind::WriteCrc, 2)).unwrap();
        for _ in 0..2 {
            let (error, after) = put(&mut e, 2).unwrap_err();
            assert_eq!(error, SdDataError::Crc);
            // the stop leaves the card busy for a while
            r1(e.command(after, 12, 0));
            t = after + PS_PER_MS;
        }
        r1(e.command(t, 17, 101));
        e.read_data(t, &mut b).unwrap();
        assert_eq!(b, [1; 512]);
        // a refused program: the block looks well, and the next answer tells, once
        e.inject(fault(FaultKind::Program, 1)).unwrap();
        t = put(&mut e, 3).unwrap();
        assert_ne!(r1(e.command(t, 13, RCA)) & ST_ERROR, 0);
        assert_eq!(r1(e.command(t, 13, RCA)) & ST_ERROR, 0);
        r1(e.command(t, 17, 101));
        e.read_data(t, &mut b).unwrap();
        assert_eq!(b, [1; 512]);
        t = put(&mut e, 4).unwrap();
        // no data at all, wherever the next access goes
        e.inject(Fault {
            sector: ANY_SECTOR,
            ..fault(FaultKind::Silent, 1)
        })
        .unwrap();
        r1(e.command(t, 17, 7));
        assert_eq!(e.read_data(t, &mut b), Err(SdDataError::Timeout));
        r1(e.command(t, 12, 0));
        // a damaged read, then a good one
        e.inject(fault(FaultKind::ReadCrc, 1)).unwrap();
        for good in [false, true] {
            r1(e.command(t, 17, 101));
            assert_eq!(e.read_data(t, &mut b).is_ok(), good);
            assert_eq!(b == [4; 512], good);
        }
    }

    // TRLC-LINKS: REQ-SIM-118
    #[test]
    fn a_lost_answer_leaves_the_card_in_the_access() {
        let mut e = big();
        let mut t = bring_up(&mut e);
        let mut add = |kind| {
            let f = Fault {
                kind,
                sector: 101,
                times: 1,
                after: 0,
            };
            e.inject(f)
        };
        add(FaultKind::Answer).unwrap();
        add(FaultKind::Busy(PS_PER_MS)).unwrap();
        // only the access that starts at the sector has its answer disturbed
        assert!(e.command(t, 18, 100).crc_ok);
        r1(e.command(t, 12, 0));
        assert!(!e.command(t, 18, 101).crc_ok);
        assert_eq!(e.state(), State::Data);
        r1(e.command(t, 12, 0));
        r1(e.command(t, 25, 100));
        t += e.write_data(t, &[1; 512]).unwrap();
        assert_eq!(e.write_data(t, &[1; 512]), Ok(PS_PER_MS));
        // a sector outside of the card, and no times
        for (sector, times) in [(1 << 40, 1), (1, 0)] {
            let kind = FaultKind::Program;
            let f = Fault {
                kind,
                sector,
                times,
                after: 0,
            };
            assert!(e.inject(f).is_err());
        }
    }

    // TRLC-LINKS: REQ-SIM-118
    /// The same block, stored or not, with an error the host sees at once or only in the next
    /// answer: all four combinations, and what the write log needs to know of them.
    #[test]
    fn a_write_error_with_and_without_the_data() {
        use FaultKind as K;
        let mut e = big();
        let mut t = bring_up(&mut e);
        for (sector, (kind, crc, stored, odd)) in (200u32..).zip([
            (K::WriteCrc, true, false, None),
            (K::WriteCrcStored, true, true, Some(OddWrite::Stored)),
            (K::Program, false, false, Some(OddWrite::Lost)),
            (K::ProgramStored, false, true, None),
        ]) {
            e.inject(Fault {
                kind,
                sector: sector.into(),
                times: 1,
                after: 0,
            })
            .unwrap();
            t += PS_PER_MS;
            r1(e.command(t, 24, sector));
            assert_eq!(e.write_data(t, &[7; 512]).is_err(), crc, "{kind:?}");
            assert_eq!(e.take_odd_write(), odd, "{kind:?}");
            t += PS_PER_MS;
            let stop = if crc { 12 } else { 13 };
            let status = r1(e.command(t, stop, if crc { 0 } else { RCA }));
            assert_eq!(status & ST_ERROR != 0, !crc, "{kind:?}");
            let mut b = [0; 512];
            e.store(Partition::User)
                .unwrap()
                .read(u64::from(sector) * 512, &mut b);
            assert_eq!(b == [7; 512], stored, "{kind:?}");
            assert_eq!(
                e.take_struck()[0].1,
                format!("{} at lba={sector:#x}", kind.name())
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-118
    /// Faults of commands; `after` lets the first ones pass.
    #[test]
    fn faults_of_commands() {
        use CommandFault as C;
        let mut e = big();
        let mut t = bring_up(&mut e);
        let fault = |index, c, after| Fault {
            kind: FaultKind::Command(index, c),
            sector: ANY_SECTOR,
            times: 1,
            after,
        };
        e.inject(fault(13, C::Status, 1)).unwrap();
        for bad in [false, true, false] {
            assert_eq!(r1(e.command(t, 13, RCA)) & ST_ERROR != 0, bad);
        }
        e.inject(fault(13, C::Answer, 0)).unwrap();
        assert!(!e.command(t, 13, RCA).crc_ok);
        e.inject(fault(17, C::Lost, 0)).unwrap();
        assert_eq!(e.command(t, 17, 5).resp, SdResponse::None);
        assert_eq!(e.state(), State::Tran, "it never arrived");
        e.inject(fault(13, C::Stuck, 0)).unwrap();
        e.command(t, 13, RCA);
        t += 3600 * sim_core::PS_PER_S;
        assert_eq!(state_of(r1(e.command(t, 13, RCA))), 7);
        assert_eq!(e.take_struck().len(), 4);
        assert!(e.inject(fault(1, C::Status, 0)).is_err(), "no R1 answer");
        assert!(e.inject(fault(0, C::Answer, 0)).is_err(), "no answer");
    }

    // TRLC-LINKS: REQ-SIM-118
    /// A bus mode that does not work: no data either way, commands go on; and the way out.
    #[test]
    fn data_fails_in_a_bus_mode() {
        let mut e = big();
        let t = bring_up(&mut e);
        e.set_failing_modes(BusModes::parse("8bit").unwrap());
        let mut b = [0; 512];
        let mut read = |e: &mut Emmc, t| {
            r1(e.command(t, 17, 0));
            e.read_data(t, &mut b)
        };
        assert_eq!(read(&mut e, t), Ok(()));
        // EXT_CSD BUS_WIDTH [183] = 2, then 0 again (JESD84-B50 Table 97)
        r1(e.command(t, 6, 0x03B7_0200));
        let t = t + sim_core::PS_PER_S;
        assert_eq!(read(&mut e, t), Err(SdDataError::Crc));
        assert_eq!(e.take_struck().len(), 1);
        r1(e.command(t, 6, 0x03B7_0000));
        assert_eq!(read(&mut e, t + sim_core::PS_PER_S), Ok(()));
    }
}
