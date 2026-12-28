// ENGMODEL-OWNER-UNIT: FU-BOARD
//! What the host does around a reset, and the faults a run may ask for: resets that start the
//! unit again within the run, SRAM contents at power-on, the behaviour of the resident loader,
//! blocks without a clock, lockup, and faults of the card. UM10503 and the specs leave most of
//! these open (docs/open-questions.md, board and lpc43xx), so each is an option; the default
//! [`HostModel`] is the behaviour without this module.
//!
//! Every option has a text form (the command line of the simulator), parsed here.

use crate::script::parse_time;
use lpc43xx::reset::{ResetOptions, Write0};
use lpc43xx::timing::{ChipTiming, FreqMon, WdtSync};
use sim_core::Ps;

/// The options of one host. `Default`: as without them.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct HostModel {
    /// Resets start the unit again; None: a reset ends the run.
    pub reset: Option<ResetModel>,
    /// The RAMs hold random bytes at power-on (seed); None: zeros.
    pub ram_seed: Option<u64>,
    /// Ranges the boot ROM or the loader overwrites at every start.
    pub overwrites: Vec<Overwrite>,
    /// The loader's behaviour, also at power-on. None: [`LoaderModel::default`] after resets,
    /// and the plain loader at power-on.
    pub loader: Option<LoaderModel>,
    pub unclocked: Unclocked,
    /// A core in lockup stays there while the rest of the chip goes on; false: the run stops.
    pub lockup_goes_on: bool,
    /// Times of the chip.
    pub timing: ChipTiming,
    /// So many flushes of a primed endpoint of USB0 are refused (UM10503 §24.10.11.5).
    pub flushes_refused: u32,
    /// What is wrong with USB0.
    pub usb0: Usb0Faults,
    /// Accesses of the cores that go wrong.
    pub bad_accesses: Vec<BadAccess>,
    /// Record the machine state when a loader starts the M4 ([`crate::host::HostChip::dumps`]).
    pub dump_starts: bool,
    /// Record the state of the whole board before the first instruction of every start
    /// ([`crate::host::HostChip::states`]).
    pub state_starts: bool,
    /// Record the machine state when the M4 reaches one of these addresses.
    pub dump_pcs: Vec<u32>,
}

impl HostModel {
    // TRLC-LINKS: REQ-SIM-030
    /// The first start goes through the loader model too, because an option asks for something
    /// the plain loader does not do.
    pub fn loads_first(&self) -> bool {
        self.loader.is_some() || !self.overwrites.is_empty()
    }
}

/// The options of the host and the card for a board.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct HostSetup {
    pub model: HostModel,
    /// SDRAM bytes, and whether it wraps ([`crate::host::HostMem::sdram_wraps`]).
    pub sdram: (usize, bool),
    /// The card's addressing against the capacity rule: Some(true) sector, Some(false) byte.
    pub sector_addressing: Option<bool>,
}

impl Default for HostSetup {
    // TRLC-LINKS: REQ-SIM-030
    fn default() -> Self {
        HostSetup {
            model: HostModel::default(),
            sdram: (crate::assemble::SDRAM_BYTES, false),
            sector_addressing: None,
        }
    }
}

/// What happens at a chip reset and after it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ResetModel {
    pub chip: ResetOptions,
    pub loses: Loses,
    /// The SDRAM keeps its contents over a reset. Else it loses them, as nothing refreshes it
    /// while its controller is in reset.
    pub sdram_kept: bool,
    /// After PERIPH_RST (SYSRESETREQ) or M4_RST the M4 starts at M4MEMMAP, which these do not
    /// reset, instead of the boot ROM.
    pub from_memmap: bool,
    /// After PERIPH_RST a released M0 starts again at once: its hold bit is in the RGU, which
    /// PERIPH_RST does not reset. False: it is held.
    pub m0_restarts: bool,
    /// SYSRESETREQ of the M0 resets the chip as that of the M4 does.
    pub m0_sysreset: bool,
    /// Starts that follow a reset; the reset after the last one ends the run.
    pub max: u32,
}

/// What a reset clears besides what the manual says for sure. UM10503 rev. 1.7 contradicts
/// itself on the watchdog's flag (kept by p. 1080 and by Table 902, p. 1082; the text below that
/// table can be read either way) and on the backup registers (kept by note 1 of Table 166,
/// p. 206, and by p. 1068; listed under CREG_RST in Table 165, p. 204), and says nothing of the
/// on-chip SRAM. The first two are cleared by a reset of the whole chip only: a SYSRESETREQ is
/// a PERIPH_RST (p. 203), which reaches neither block (Table 166).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Loses {
    pub watchdog_flag: bool,
    pub backup_registers: bool,
    pub local_sram: bool,
}

impl Loses {
    // TRLC-LINKS: REQ-SIM-117
    /// A list of `watchdog-flag`, `backup-registers` and `local-sram`, separated by commas.
    pub fn parse(list: &str) -> Parsed<Self> {
        let mut l = Loses::default();
        for name in list.split(',').filter(|n| !n.is_empty()) {
            *match name {
                "watchdog-flag" => &mut l.watchdog_flag,
                "backup-registers" => &mut l.backup_registers,
                "local-sram" => &mut l.local_sram,
                _ => return Err(format!("{name}: not a thing that a reset can clear")),
            } = true;
        }
        Ok(l)
    }
}

impl Default for ResetModel {
    // TRLC-LINKS: REQ-SIM-016
    fn default() -> Self {
        ResetModel {
            chip: ResetOptions {
                full: true,
                ..Default::default()
            },
            loses: Loses::default(),
            sdram_kept: false,
            from_memmap: false,
            m0_restarts: false,
            m0_sysreset: true,
            max: 16,
        }
    }
}

/// An access of a core to a block whose register clock is stopped.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Unclocked {
    /// Carried out, with a diagnostics note.
    #[default]
    Ignore,
    /// Bus error.
    Fault,
    /// The core waits for ever (until a reset).
    Stall,
}

/// A broken USB0, for tests of what the firmware does then (`--usb0`). Assumed faults: UM10503
/// describes none of them. One that does not answer at all is a [`BadAccess`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Usb0Faults {
    /// CLK_M4_USB0 never runs, whatever its CFG says (its STAT shows it).
    pub no_clock: bool,
    /// USBCMD.RST never reads 0 again once it was written ([`lpc43xx::usb::UsbFaults::in_reset`]).
    pub in_reset: bool,
    /// Primes from this time on never end ([`lpc43xx::usb::UsbFaults::primes_stick`]).
    pub primes_stick: Option<Ps>,
    /// The first reset of the chip after a fault began ends it. False: it stays.
    pub until_reset: bool,
}

impl Usb0Faults {
    // TRLC-LINKS: REQ-SIM-030
    /// `no-clock`, `in-reset`, `prime-stuck[@TIME]` and `until=reset`, separated by commas.
    pub fn parse(list: &str) -> Parsed<Self> {
        let mut f = Usb0Faults::default();
        for key in list.split(',') {
            match (key, key.split_once('@')) {
                ("no-clock", _) => f.no_clock = true,
                ("in-reset", _) => f.in_reset = true,
                ("prime-stuck", _) => f.primes_stick = Some(0),
                (_, Some(("prime-stuck", t))) => f.primes_stick = Some(parse_time(t)?),
                ("until=reset", _) => f.until_reset = true,
                _ => {
                    let known = "no-clock|in-reset|prime-stuck[@TIME]|until=reset";
                    return Err(format!("{key}: {known}"));
                }
            }
        }
        if !f.any() {
            return Err(format!("{list}: names no fault"));
        }
        Ok(f)
    }

    // TRLC-LINKS: REQ-SIM-030
    pub fn any(&self) -> bool {
        self.no_clock || self.in_reset || self.primes_stick.is_some()
    }
}

/// Accesses of a core to peripherals that go wrong, for tests of what the firmware does then
/// (`--bad-access`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct BadAccess {
    pub addr: u32,
    pub len: u32,
    /// The access never ends, and the core waits until it is reset. False: a bus error.
    pub hangs: bool,
    /// Only those of the M4 (true) or the M0.
    pub m4: Option<bool>,
    pub from: Ps,
    /// Only the n-th access that fits, counted from 1 over the whole run; None: every one.
    pub nth: Option<u64>,
    /// The first reset of the chip after `from` ends it.
    pub until_reset: bool,
}

/// The addresses where every access of a core reaches the model: peripherals and SPIFI.
const PERIPHERALS: [std::ops::Range<u32>; 3] = [
    0x1400_0000..0x1800_0000,
    0x4000_0000..0x4010_2000,
    0x8000_0000..0x8800_0000,
];

// TRLC-LINKS: REQ-SIM-030, REQ-SIM-041
/// `ADDR[+LEN]` within the peripherals or SPIFI, LEN 4 if not given: (address, length).
pub fn peripheral_range(range: &str) -> Parsed<(u32, u32)> {
    let (addr, len) = range.split_once('+').unwrap_or((range, "4"));
    let (addr, len) = (number32(addr)?, number32(len)?);
    let end = addr.checked_add(len).filter(|_| len > 0);
    let is_seen = |end| {
        PERIPHERALS
            .iter()
            .any(|p| p.contains(&addr) && end <= p.end)
    };
    if end.is_some_and(is_seen) {
        Ok((addr, len))
    } else {
        Err(format!("{range}: not within the peripherals or SPIFI"))
    }
}

// TRLC-LINKS: REQ-SIM-030, REQ-SIM-041
/// An access to `n` bytes from `a` touches the `len` bytes from `addr`.
pub fn touches((addr, len): (u32, u32), (a, n): (u32, u32)) -> bool {
    a < addr + len && addr < a.saturating_add(n)
}

impl BadAccess {
    // TRLC-LINKS: REQ-SIM-030
    /// `ADDR[+LEN]=hang|fault[,core=m4|m0][,from=TIME][,nth=N][,until=reset]`, LEN 4 if not
    /// given.
    pub fn parse(s: &str) -> Parsed<Self> {
        let bad = |t: &str| {
            format!("{t}: ADDR[+LEN]=hang|fault[,core=m4|m0][,from=TIME][,nth=N][,until=reset]")
        };
        let (range, how) = s.split_once('=').ok_or_else(|| bad(s))?;
        let (addr, len) = peripheral_range(range)?;
        let mut keys = how.split(',');
        let hangs = match keys.next() {
            Some("hang") => true,
            Some("fault") => false,
            _ => return Err(bad(s)),
        };
        let mut b = BadAccess {
            addr,
            len,
            hangs,
            m4: None,
            from: 0,
            nth: None,
            until_reset: false,
        };
        for key in keys {
            match key.split_once('=') {
                Some(("core", "m4")) => b.m4 = Some(true),
                Some(("core", "m0")) => b.m4 = Some(false),
                Some(("from", t)) => b.from = parse_time(t)?,
                Some(("nth", n)) => {
                    b.nth = Some(number(n)?);
                }
                Some(("until", "reset")) => b.until_reset = true,
                _ => return Err(bad(key)),
            }
        }
        if b.nth == Some(0) {
            return Err(format!("{s}: nth counts from 1"));
        }
        Ok(b)
    }

    // TRLC-LINKS: REQ-SIM-030
    /// An access to `n` bytes from `a` touches the range.
    pub fn touches(&self, a: u32, n: u32) -> bool {
        touches((self.addr, self.len), (a, n))
    }
}

impl std::fmt::Display for BadAccess {
    // TRLC-LINKS: REQ-SIM-030
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let how = if self.hangs { "hang" } else { "fault" };
        write!(f, "bad access {:#010x}+{:#x}={how}", self.addr, self.len)?;
        if let Some(m4) = self.m4 {
            write!(f, ",core={}", if m4 { "m4" } else { "m0" })?;
        }
        self.nth.map_or(Ok(()), |n| write!(f, ",nth={n}"))
    }
}

/// A [`BadAccess`] in a run.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct BadSpot {
    pub what: BadAccess,
    /// Accesses that fit so far, and those that went wrong.
    pub seen: u64,
    pub struck: u64,
    /// A reset has ended it.
    pub over: bool,
}

/// Bad accesses of one [`BadAccess`] that have an event line each.
pub const BAD_EVENTS: u64 = 1000;

/// A range written at every start, before the image is loaded.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Overwrite {
    pub addr: u32,
    pub len: u32,
    pub with: Fill,
}

#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Fill {
    /// These bytes, repeated.
    Bytes(Vec<u8>),
    Random,
}

/// The resident loader.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct LoaderModel {
    /// The host copy (record 0 or 1) it tries first.
    pub first: u32,
    pub check: Check,
    /// It tries the other copy when the first is not acceptable.
    pub fallback: bool,
    pub wdtof: Wdtof,
    /// It starts nothing when a copy cannot be read, whatever [`Self::fallback`] says of a copy
    /// that is not acceptable.
    pub stops_at_unreadable: bool,
    pub clocks: LoaderClocks,
    /// Blocks whose branch clocks it switches off.
    pub clocks_off: Vec<String>,
    /// Register writes just before it starts the image (address, value); those of the core
    /// (0xE000_E000 and on: NVIC, SysTick, SCB) go to the M4.
    pub regs: Vec<(u32, u32)>,
    /// The image starts with PRIMASK set.
    pub masks_interrupts: bool,
    /// It leaves the M0 running a program of its own at this address
    /// ([`crate::host::HostChip`], `host/leave.rs`); None: held in reset.
    pub m0_runs: Option<u32>,
    /// Writes to the core registers of that M0.
    pub m0_regs: Vec<(u32, u32)>,
    pub word_18: Word18,
    /// After a watchdog reset it starts nothing until the power is cut.
    pub hangs_after_watchdog: bool,
    pub card: CardLeft,
    /// It reads the card over 8 lines at high speed, so that a card which fails in one of these
    /// ([`devices::emmc_fault::BusModes`]) fails for it too. Else it reads in a way that works.
    pub wide_bus: bool,
    /// Time from the reset to its first register write.
    pub delay: Ps,
    /// Time from its last register write to the start of the image, in which the chip goes on.
    #[cfg_attr(feature = "snapshot", serde(default))]
    pub reg_delay: Ps,
}

impl Default for LoaderModel {
    // TRLC-LINKS: REQ-SIM-030
    fn default() -> Self {
        LoaderModel {
            first: 0,
            check: Check::Image,
            fallback: true,
            wdtof: Wdtof::Keep,
            stops_at_unreadable: false,
            clocks: LoaderClocks::Spec,
            clocks_off: Vec::new(),
            regs: Vec::new(),
            masks_interrupts: false,
            m0_runs: None,
            m0_regs: Vec::new(),
            word_18: Word18::Ignore,
            hangs_after_watchdog: false,
            card: CardLeft::Untouched,
            wide_bus: false,
            delay: 0,
            reg_delay: 0,
        }
    }
}

/// The clocks the loader sets up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum LoaderClocks {
    /// Those of spec 02 §3: PLL1 at 204 MHz.
    Spec,
    /// None: everything runs from the internal oscillator (12 MHz).
    Reset,
    /// What the boot ROM leaves: the M4 from PLL1 at 96 MHz, and that from the internal
    /// oscillator (UM10503 §12.2.1).
    Rom,
    /// Those of spec 02 §3 with PLL1 at so many MHz.
    Pll1(u32),
}

/// What a copy must pass. Each level includes the ones before it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Check {
    /// Magic and length of the storage header (spec 09 §2).
    Header,
    /// Its CRC over the image too.
    Crc,
    /// The checks of spec 02 §4.2 on the host image too.
    Image,
}

/// The watchdog's time-out flag when the loader starts the image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Wdtof {
    Keep,
    Clear,
    /// Set at every start, whatever caused it.
    Set,
}

/// What the loader does with word 0x18 of the host image (UNVERIFIED in spec 02 §4.1: an
/// address in SRAM bank 2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Word18 {
    Ignore,
    /// The stack pointer the image starts with.
    Stack,
    /// It clears this many bytes there.
    Clear(u32),
}

/// The state the loader leaves the card in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum CardLeft {
    /// As it was: idle after power-on, else as the last program left it.
    Untouched,
    /// After CMD0.
    Idle,
    /// Identified with RCA 1 and selected (transfer state).
    Transfer,
}

/// Why a write to a pin is worth an event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum PinKind {
    /// Nobody knows what the pin does on this board.
    Unknown,
    /// It can carry a signal of the SPIFI flash interface.
    Spifi,
    /// GPIO0\[11\], set at boot for an unknown purpose (spec 02 §8.7).
    Gpio0_11,
}

impl PinKind {
    pub const ALL: [PinKind; 3] = [PinKind::Unknown, PinKind::Spifi, PinKind::Gpio0_11];

    // TRLC-LINKS: REQ-SIM-110
    pub fn name(self) -> &'static str {
        match self {
            PinKind::Unknown => "unknown",
            PinKind::Spifi => "spifi",
            PinKind::Gpio0_11 => "gpio0-11",
        }
    }
}

/// The pins whose writes are events, and how many there were.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct PinRoles {
    pub(crate) kinds: std::collections::BTreeMap<lpc43xx::pins::PinId, PinKind>,
    /// Writes per kind, in the order of [`PinKind::ALL`].
    pub counts: [u64; 3],
}

/// What the host records for a run besides its state: events (resets, loader decisions,
/// injected faults that fired) and, when asked for, accesses to non-volatile memory.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct HostLog {
    /// Not yet taken by the run: (time, text).
    pub events: Vec<(Ps, String)>,
    /// Card writes, SPIFI, OTP and EEPROM accesses and those that program the panel controller
    /// (None: not recorded).
    pub access: Option<Vec<(Ps, String)>>,
    /// Every access of a core to these ranges (address, length) goes there too, with its value.
    #[cfg_attr(feature = "snapshot", serde(default))]
    pub ranges: Vec<(u32, u32)>,
    /// Writes to these pins are events (None: no pins are watched).
    pub pins: Option<PinRoles>,
    /// The image of the first start that the loader model made, until the run takes it.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pub first_image: Option<FirstImage>,
    /// The faults that a script asked for.
    pub injections: Vec<crate::injections::Injection>,
    /// Events left out because nobody took them.
    pub dropped: u64,
}

/// Where the image of a start came from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FirstImage {
    /// The one given with the board.
    Given,
    /// This host copy of the card, with the bytes that the loader read.
    Copy(u32, std::sync::Arc<Vec<u8>>),
}

/// Events kept until the run takes them.
const EVENTS_MAX: usize = 100_000;

impl HostLog {
    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-042
    pub fn event(&mut self, at: Ps, text: impl Into<String>) {
        if self.events.len() < EVENTS_MAX {
            self.events.push((at, text.into()));
        } else {
            self.dropped += 1;
        }
    }
    // TRLC-LINKS: REQ-SIM-041
    pub fn access(&mut self, at: Ps, text: impl FnOnce() -> String) {
        if let Some(v) = &mut self.access {
            v.push((at, text()));
        }
    }
}

// ---- text forms

type Parsed<T> = Result<T, String>;

// TRLC-LINKS: REQ-SIM-030
/// A number: decimal or 0x hexadecimal.
pub fn number(s: &str) -> Parsed<u64> {
    s.strip_prefix("0x")
        .map_or_else(|| s.parse(), |h| u64::from_str_radix(h, 16))
        .map_err(|_| format!("bad number '{s}'"))
}

// TRLC-LINKS: REQ-SIM-030
fn number32(s: &str) -> Parsed<u32> {
    u32::try_from(number(s)?).map_err(|_| format!("'{s}' does not fit in 32 bits"))
}

// TRLC-LINKS: REQ-SIM-030
/// One of two words: true for the first.
fn either(key: &str, v: &str, (yes, no): (&str, &str)) -> Parsed<bool> {
    match v {
        _ if v == yes => Ok(true),
        _ if v == no => Ok(false),
        _ => Err(format!("{key}={yes}|{no}, not '{v}'")),
    }
}

// TRLC-LINKS: REQ-SIM-030
fn key_value(s: &str) -> Parsed<(&str, &str)> {
    s.split_once('=').ok_or_else(|| format!("'{s}': KEY=VALUE"))
}

impl ResetModel {
    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-117
    /// `restarts` starts at most, with what a reset `loses` ([`Loses::parse`]) and the `rules`:
    /// KEY=VALUE, joined by commas.
    pub fn parse(restarts: u32, loses: &str, rules: &str) -> Parsed<Self> {
        let mut r = ResetModel {
            max: restarts,
            loses: Loses::parse(loses)?,
            ..Default::default()
        };
        r.chip.clear_wdtof = r.loses.watchdog_flag;
        for kv in rules.split(',').filter(|x| !x.is_empty()) {
            r.set(key_value(kv)?)?;
        }
        Ok(r)
    }

    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-030
    fn set(&mut self, (k, v): (&str, &str)) -> Parsed<()> {
        let is = |yes, no| either(k, v, (yes, no));
        match k {
            "wdtof-armed" => self.chip.armed_wdtof_resets = is("reset", "ignore")?,
            "wdtof-write1" => self.chip.write_sets_wdtof = is("set", "ignore")?,
            "wdtof-write0" => self.chip.wdtof_write0 = write0(v)?,
            "rgu" => self.chip.rgu_keeps_cause = is("cause", "reset")?,
            "sdram" => self.sdram_kept = is("kept", "lost")?,
            "sysreset" => self.from_memmap = is("memmap", "rom")?,
            "m0" => self.m0_restarts = is("restarts", "held")?,
            "m0-sysreset" => self.m0_sysreset = is("chip", "ignore")?,
            _ => return Err(format!("unknown key '{k}'")),
        }
        Ok(())
    }
}

/// The loader model of a script line `loader KEYS`, with KEYS as the line has them.
#[derive(Clone, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ScriptLoader {
    pub model: LoaderModel,
    pub keys: String,
}

impl ScriptLoader {
    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-030
    pub fn parse(keys: &str) -> Parsed<Self> {
        Ok(ScriptLoader {
            model: LoaderModel::parse(keys)?,
            keys: keys.into(),
        })
    }
}

impl std::fmt::Debug for ScriptLoader {
    // TRLC-LINKS: REQ-SIM-118
    /// The model alone: the keys say nothing that it does not.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.model.fmt(f)
    }
}

impl LoaderModel {
    // TRLC-LINKS: REQ-SIM-030
    /// `KEY=VALUE[,KEY=VALUE...]`; `clocks-off` takes names joined by `+`, `reg` (repeatable)
    /// ADDR:VALUE.
    pub fn parse(s: &str) -> Parsed<Self> {
        let mut l = LoaderModel::default();
        for kv in s.split(',') {
            l.set(key_value(kv)?)?;
        }
        if l.m0_runs.is_none() && !l.m0_regs.is_empty() {
            return Err(
                "m0-reg needs m0=ADDR: a held M0 comes out of its reset with the NVIC clear".into(),
            );
        }
        if l.reg_delay != 0 && l.regs.is_empty() {
            return Err("reg-delay needs reg=ADDR:VALUE: it is the time after these writes".into());
        }
        Ok(l)
    }

    // TRLC-LINKS: REQ-SIM-030
    fn set(&mut self, (k, v): (&str, &str)) -> Parsed<()> {
        match k {
            "unreadable" => self.stops_at_unreadable = either(k, v, ("stop", "fallback"))?,
            "primask" => self.masks_interrupts = either(k, v, ("1", "0"))?,
            "m0" => self.m0_runs = m0_program(v)?,
            "m0-reg" => self.m0_regs.push(core_register(v)?),
            "first" => self.first = u32::from(either(k, v, ("1", "0"))?),
            "check" => self.check = check(v)?,
            "fallback" => self.fallback = either(k, v, ("on", "off"))?,
            "wdtof" => self.wdtof = wdtof(v)?,
            "clocks" => self.clocks = clocks(v)?,
            "clocks-off" => self.clocks_off = clock_names(v)?,
            "reg" => self.regs.push(register(v)?),
            "word18" => self.word_18 = word_18(v)?,
            "after-watchdog" => self.hangs_after_watchdog = either(k, v, ("hang", "start"))?,
            "card" => self.card = card_left(v)?,
            "bus" => self.wide_bus = either(k, v, ("wide", "works"))?,
            "delay" => self.delay = parse_time(v)?,
            "reg-delay" => self.reg_delay = parse_time(v)?,
            _ => return Err(format!("loader: unknown key '{k}'")),
        }
        Ok(())
    }
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-012, REQ-SIM-030
/// `KEY=VALUE[,...]`: `watchdog=manual|none|all`, `crystal=TIME|never`, `pll-lock=TIME`,
/// `freq-mon=PERCENT|never`.
pub fn parse_timing(s: &str) -> Parsed<ChipTiming> {
    let mut t = ChipTiming::default();
    for kv in s.split(',') {
        let (k, v) = key_value(kv)?;
        match (k, v) {
            ("watchdog", "manual") => t.watchdog = WdtSync::Manual,
            ("watchdog", "none") => t.watchdog = WdtSync::None,
            ("watchdog", "all") => t.watchdog = WdtSync::All,
            ("crystal", "never") => t.crystal = None,
            ("crystal", _) => t.crystal = Some(parse_time(v)?),
            ("pll-lock", _) => t.pll_lock = parse_time(v)?,
            ("freq-mon", "never") => t.freq_mon = FreqMon::Never,
            ("freq-mon", _) => t.freq_mon = FreqMon::Percent(percent(v)?),
            _ => return Err(format!("'{kv}': no such setting")),
        }
    }
    Ok(t)
}

// TRLC-LINKS: REQ-SIM-012
fn percent(v: &str) -> Parsed<u32> {
    let p = v.parse().ok().filter(|p| *p <= 1000);
    p.ok_or_else(|| format!("{v}: a number of per cent up to 1000"))
}

// TRLC-LINKS: REQ-SIM-030
fn write0(v: &str) -> Parsed<Write0> {
    match v {
        "feed" => Ok(Write0::Feed),
        "clear" => Ok(Write0::Clear),
        "ignore" => Ok(Write0::Ignore),
        _ => Err(format!("wdtof-write0=feed|clear|ignore, not '{v}'")),
    }
}

// TRLC-LINKS: REQ-SIM-030
fn check(v: &str) -> Parsed<Check> {
    match v {
        "header" => Ok(Check::Header),
        "crc" => Ok(Check::Crc),
        "image" => Ok(Check::Image),
        _ => Err(format!("check=header|crc|image, not '{v}'")),
    }
}

// TRLC-LINKS: REQ-SIM-030
fn wdtof(v: &str) -> Parsed<Wdtof> {
    match v {
        "keep" => Ok(Wdtof::Keep),
        "clear" => Ok(Wdtof::Clear),
        "set" => Ok(Wdtof::Set),
        _ => Err(format!("wdtof=keep|clear|set, not '{v}'")),
    }
}

// TRLC-LINKS: REQ-SIM-012, REQ-SIM-030
fn clock_names(v: &str) -> Parsed<Vec<String>> {
    v.split('+')
        .map(|n| match lpc43xx::reset::branch_registers(n).is_empty() {
            true => Err(format!("clocks-off: no branch clock of a block '{n}'")),
            false => Ok(n.to_string()),
        })
        .collect()
}

// TRLC-LINKS: REQ-SIM-030
fn register(v: &str) -> Parsed<(u32, u32)> {
    let (a, x) = v.split_once(':').ok_or("reg=ADDR:VALUE")?;
    let (a, x) = (number32(a)?, number32(x)?);
    if a == AIRCR {
        return Err("reg: AIRCR can reset the chip; use a reset of the script".into());
    }
    Ok((a, x))
}

/// The register with SYSRESETREQ (Armv7-M ARM B3.2.6).
const AIRCR: u32 = 0xE000_ED0C;

// TRLC-LINKS: REQ-SIM-004, REQ-SIM-030
/// The System Control Space, which each core has for itself (Armv7-M ARM B3.2).
pub(crate) fn is_core_register(a: u32) -> bool {
    a & !0xFFF == 0xE000_E000
}

// TRLC-LINKS: REQ-SIM-030
fn core_register(v: &str) -> Parsed<(u32, u32)> {
    let r = register(v)?;
    match is_core_register(r.0) {
        true => Ok(r),
        false => Err(format!("m0-reg: {:#x} is not a register of the core", r.0)),
    }
}

// TRLC-LINKS: REQ-SIM-030
/// M0APPMEMMAP takes multiples of 4 KiB (UM10503 Table 107).
fn m0_program(v: &str) -> Parsed<Option<u32>> {
    if v == "held" {
        return Ok(None);
    }
    match number32(v)? {
        a if a & 0xFFF == 0 => Ok(Some(a)),
        a => Err(format!("m0=held|ADDR: {a:#x} is not a multiple of 4096")),
    }
}

// TRLC-LINKS: REQ-SIM-012, REQ-SIM-030
fn clocks(v: &str) -> Parsed<LoaderClocks> {
    let pll1 = |v: &str| {
        let mhz = v.strip_suffix("MHz")?.parse().ok()?;
        lpc43xx::clocks::pll1_ctrl(mhz).map(|_| LoaderClocks::Pll1(mhz))
    };
    match v {
        "spec" => Ok(LoaderClocks::Spec),
        "reset" => Ok(LoaderClocks::Reset),
        "rom" => Ok(LoaderClocks::Rom),
        _ => pll1(v).ok_or_else(|| {
            format!("clocks=spec|reset|rom|NMHz, up to 204 and as PLL1 can make it from 12 MHz, not '{v}'")
        }),
    }
}

// TRLC-LINKS: REQ-SIM-030
fn word_18(v: &str) -> Parsed<Word18> {
    match (v, v.strip_prefix("clear:")) {
        ("ignore", _) => Ok(Word18::Ignore),
        ("stack", _) => Ok(Word18::Stack),
        (_, Some(n)) => number32(n).map(Word18::Clear),
        _ => Err(format!("word18=ignore|stack|clear:BYTES, not '{v}'")),
    }
}

// TRLC-LINKS: REQ-SIM-030
fn card_left(v: &str) -> Parsed<CardLeft> {
    match v {
        "untouched" => Ok(CardLeft::Untouched),
        "idle" => Ok(CardLeft::Idle),
        "transfer" => Ok(CardLeft::Transfer),
        _ => Err(format!("card=untouched|idle|transfer, not '{v}'")),
    }
}

impl Overwrite {
    // TRLC-LINKS: REQ-SIM-030
    /// `ADDR+LEN=zero|random|0xNN|hex:BYTES` (the bytes repeat over the range).
    pub fn parse(s: &str) -> Parsed<Self> {
        let bad = || format!("{s}: ADDR+LEN=zero|random|0xNN|hex:BYTES");
        let (range, with) = s.split_once('=').ok_or_else(bad)?;
        let (addr, len) = range.split_once('+').ok_or_else(bad)?;
        let with = match (with, with.strip_prefix("hex:")) {
            ("zero", _) => Fill::Bytes(vec![0]),
            ("random", _) => Fill::Random,
            (_, Some(h)) => Fill::Bytes(hex(h).filter(|b| !b.is_empty()).ok_or_else(bad)?),
            _ => Fill::Bytes(vec![u8::try_from(number(with)?).map_err(|_| bad())?]),
        };
        let o = Overwrite {
            addr: number32(addr)?,
            len: number32(len)?,
            with,
        };
        if o.len == 0 || o.addr.checked_add(o.len).is_none() {
            return Err(bad());
        }
        Ok(o)
    }

    // TRLC-LINKS: REQ-SIM-030
    /// The bytes it writes; `seed` for random ones.
    pub fn bytes(&self, seed: u64) -> Vec<u8> {
        let mut v = vec![0; self.len as usize];
        match &self.with {
            Fill::Random => random_fill(&mut v, seed ^ u64::from(self.addr)),
            Fill::Bytes(b) => {
                for (d, s) in v.iter_mut().zip(b.iter().cycle()) {
                    *d = *s;
                }
            }
        }
        v
    }
}

// TRLC-LINKS: REQ-SIM-030
fn hex(s: &str) -> Option<Vec<u8>> {
    if !s.is_ascii() || !s.len().is_multiple_of(2) {
        return None;
    }
    (0..s.len() / 2)
        .map(|i| u8::from_str_radix(s.get(2 * i..2 * i + 2)?, 16).ok())
        .collect()
}

impl Unclocked {
    // TRLC-LINKS: REQ-SIM-030
    pub fn parse(s: &str) -> Parsed<Self> {
        match s {
            "ignore" => Ok(Unclocked::Ignore),
            "fault" => Ok(Unclocked::Fault),
            "stall" => Ok(Unclocked::Stall),
            _ => Err(format!("{s}: ignore|fault|stall")),
        }
    }
}

// TRLC-LINKS: REQ-SIM-030
/// `zero` or `random:SEED`.
pub fn parse_ram(s: &str) -> Parsed<Option<u64>> {
    match (s, s.strip_prefix("random:")) {
        ("zero", _) => Ok(None),
        (_, Some(n)) => number(n).map(Some),
        _ => Err(format!("{s}: zero|random:SEED")),
    }
}

// TRLC-LINKS: REQ-SIM-030
/// SDRAM size: BYTES[K|M][:fault|wrap]; true for wrap. Wrapping needs a power of two.
pub fn parse_sdram(s: &str) -> Parsed<(usize, bool)> {
    let (size, mode) = s.split_once(':').unwrap_or((s, "fault"));
    let wrap = either("sdram-size", mode, ("wrap", "fault"))?;
    let (n, unit) = match (size.strip_suffix('M'), size.strip_suffix('K')) {
        (Some(n), _) => (n, 1 << 20),
        (_, Some(n)) => (n, 1 << 10),
        _ => (size, 1),
    };
    let bytes = number(n)?.saturating_mul(unit);
    if !(1 << 16..=128 << 20).contains(&bytes) || wrap && !bytes.is_power_of_two() {
        return Err(format!(
            "{s}: 64K to 128M (UM10503 Table 4), a power of two with :wrap"
        ));
    }
    Ok((bytes as usize, wrap))
}

// TRLC-LINKS: REQ-SIM-020, REQ-SIM-030
/// Pseudo-random bytes from a seed (splitmix64; Steele, Lea, Flood 2014).
pub fn random_fill(buf: &mut [u8], seed: u64) {
    let mut s = seed;
    for c in buf.chunks_mut(8) {
        s = s.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = s;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        let b = (z ^ (z >> 31)).to_le_bytes();
        c.copy_from_slice(&b[..c.len()]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-030
    #[test]
    fn reset_options_parse() {
        let d = ResetModel::default();
        assert_eq!(ResetModel::parse(16, "", ""), Ok(d));
        assert!(d.chip.full, "a restart needs resets that go by the manual");
        let r = ResetModel::parse(
            3,
            "watchdog-flag,local-sram",
            "wdtof-armed=reset,wdtof-write1=set,wdtof-write0=ignore,rgu=cause,sdram=kept,sysreset=memmap,\
             m0=restarts,m0-sysreset=ignore",
        )
        .unwrap();
        assert!(r.chip.clear_wdtof && r.chip.armed_wdtof_resets && r.chip.write_sets_wdtof);
        assert!(r.chip.rgu_keeps_cause && r.loses.local_sram && !r.loses.backup_registers);
        assert!(r.sdram_kept && r.from_memmap && r.chip.wdtof_write0 == Write0::Ignore);
        assert!(r.m0_restarts && !r.m0_sysreset && r.max == 3);
        for bad in ["sdram", "sdram=x", "x=1"] {
            assert!(ResetModel::parse(1, "", bad).is_err(), "{bad}");
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    #[test]
    fn loader_options_parse() {
        let l = LoaderModel::parse(
            "first=1,check=header,fallback=on,wdtof=set,clocks=reset,clocks-off=spifi+usb0,\
             reg=0x40043004:1,reg=0x10:0x20,word18=clear:64,after-watchdog=hang,card=transfer,\
             delay=5ms,reg-delay=7ms",
        )
        .unwrap();
        assert_eq!((l.first, l.check, l.fallback), (1, Check::Header, true));
        assert_eq!((l.wdtof, l.clocks), (Wdtof::Set, LoaderClocks::Reset));
        assert_eq!(l.clocks_off, ["spifi", "usb0"]);
        assert_eq!(l.regs, [(0x4004_3004, 1), (0x10, 0x20)]);
        assert_eq!((l.word_18, l.card), (Word18::Clear(64), CardLeft::Transfer));
        assert!(l.hangs_after_watchdog && l.delay == 5 * sim_core::PS_PER_MS);
        assert_eq!(l.reg_delay, 7 * sim_core::PS_PER_MS);
        for bad in [
            "",
            "first=2",
            "check=no",
            "clocks-off=foo",
            "reg=5",
            "word18=x",
            "y=1",
            "reg-delay=5ms",
            "reg-delay=5ms,m0=0x10080000,m0-reg=0xE000E010:7",
            "reg=0x10:0x20,reg-delay=5x",
            "reg=0x10:0x20,reg-delay",
        ] {
            assert!(LoaderModel::parse(bad).is_err(), "{bad}");
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    #[test]
    fn what_the_loader_leaves_parses() {
        let l = "unreadable=stop,clocks=96MHz,primask=1,reg=0xE000E100:4,m0=0x10080000,\
                 m0-reg=0xE000E010:7";
        let l = LoaderModel::parse(l).unwrap();
        assert!(l.stops_at_unreadable && l.masks_interrupts);
        assert_eq!(l.clocks, LoaderClocks::Pll1(96));
        assert_eq!(l.regs, [(0xE000_E100, 4)]);
        assert_eq!(
            (l.m0_runs, l.m0_regs),
            (Some(0x1008_0000), vec![(0xE000_E010, 7)])
        );
        for bad in [
            "unreadable=on",
            "clocks=208MHz",
            "clocks=97MHz",
            "clocks=96",
            "primask=2",
            "m0=0x10080010",
            "m0-reg=0xE000E010:7",
            "m0=0x10080000,m0-reg=0x40080000:1",
            "reg=0xE000ED0C:0x05FA0004",
        ] {
            assert!(LoaderModel::parse(bad).is_err(), "{bad}");
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    #[test]
    fn memory_options_parse() {
        let o = Overwrite::parse("0x10080000+5=hex:0102").unwrap();
        assert_eq!((o.addr, o.bytes(0)), (0x1008_0000, vec![1, 2, 1, 2, 1]));
        assert_eq!(
            Overwrite::parse("16+3=0xff").unwrap().bytes(0),
            vec![0xFF; 3]
        );
        let r = Overwrite::parse("0+16=random").unwrap();
        assert_eq!(r.bytes(1), r.bytes(1));
        assert_ne!(r.bytes(1), r.bytes(2));
        for bad in [
            "1=zero",
            "1+0=zero",
            "1+2=300",
            "1+2=hex:1",
            "0xffffffff+2=zero",
        ] {
            assert!(Overwrite::parse(bad).is_err(), "{bad}");
        }
        assert_eq!(parse_ram("random:7"), Ok(Some(7)));
        assert_eq!(parse_ram("zero"), Ok(None));
        assert!(parse_ram("7").is_err());
        assert_eq!(parse_sdram("8M:wrap"), Ok((8 << 20, true)));
        assert_eq!(parse_sdram("65536"), Ok((65536, false)));
        for bad in ["3M:wrap", "1K", "256M", "8M:x", "M"] {
            assert!(parse_sdram(bad).is_err(), "{bad}");
        }
        assert_eq!(Unclocked::parse("stall"), Ok(Unclocked::Stall));
    }
}
