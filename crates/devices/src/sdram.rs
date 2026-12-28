// ENGMODEL-OWNER-UNIT: FU-DEVICES
//! A single-data-rate SDRAM array with the JEDEC SDR command interface (JESD21-C §3.11.5,
//! "SDRAM 3_11_05"; the same sequence appears in every public SDR SDRAM data sheet, e.g. the
//! Micron MT48LC / ISSI IS42S series "Initialization" and "Mode Register" sections).
//!
//! The memory controller (LPC43xx EMC) drives [`SdramCmd`]s during initialisation and the data
//! path afterwards. The model records whether the documented power-up sequence was followed
//! (power-up wait with NOP/INHIBIT, PRECHARGE ALL, at least two AUTO REFRESH, LOAD MODE
//! REGISTER) and whether refresh is kept up, and in strict mode refuses data accesses before
//! that, so a firmware that skips a step fails here instead of on a real board.

use sim_core::{Ps, PS_PER_MS, PS_PER_US};

/// Array organisation. Size = banks * 2^row_bits * 2^col_bits * bus_bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct SdramGeometry {
    pub banks: u8,
    pub row_bits: u8,
    pub col_bits: u8,
    /// Data bus width in bytes (1, 2 or 4).
    pub bus_bytes: u8,
}

impl SdramGeometry {
    // TRLC-LINKS: REQ-SIM-018
    pub fn size(&self) -> usize {
        self.banks as usize
            * (1usize << self.row_bits)
            * (1usize << self.col_bits)
            * self.bus_bytes as usize
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn rows(&self) -> u32 {
        1 << self.row_bits
    }
}

/// Timing limits the array checks (data-sheet values; defaults are the common JEDEC numbers).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct SdramTiming {
    /// Minimum time after power-up before the first command other than NOP/INHIBIT.
    pub power_up: Ps,
    /// Refresh period for all rows (tREF, 64 ms for standard parts).
    pub t_ref: Ps,
    /// Number of AUTO REFRESH commands required before the mode register load.
    pub init_refreshes: u8,
}

impl Default for SdramTiming {
    // TRLC-LINKS: REQ-SIM-018
    fn default() -> Self {
        SdramTiming {
            power_up: 100 * PS_PER_US,
            t_ref: 64 * PS_PER_MS,
            init_refreshes: 2,
        }
    }
}

/// Commands a controller sends (JEDEC SDR truth table).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum SdramCmd {
    Nop,
    PrechargeAll,
    AutoRefresh,
    /// LOAD MODE REGISTER with the value on BA/A lines (A11..A0).
    LoadMode(u16),
    SelfRefreshEnter,
    SelfRefreshExit,
}

/// Decoded mode register (JEDEC SDR: A2..A0 burst length, A3 burst type, A6..A4 CAS latency,
/// A8..A7 operating mode, A9 write burst mode).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ModeRegister {
    pub raw: u16,
    /// Burst length in words; 0 = full page (A2..A0 = 7 with sequential type).
    pub burst_len: u16,
    pub interleaved: bool,
    pub cas_latency: u8,
    /// true = single-location write access (A9 = 1).
    pub single_write: bool,
}

impl ModeRegister {
    // TRLC-LINKS: REQ-SIM-018
    pub fn decode(raw: u16) -> Result<Self, String> {
        let bl = burst_len(raw)?;
        let cl = ((raw >> 4) & 7) as u8;
        if !(1..=3).contains(&cl) {
            return Err(format!("reserved CAS latency code {cl}"));
        }
        if (raw >> 7) & 3 != 0 {
            return Err(format!("reserved operating mode {}", (raw >> 7) & 3));
        }
        Ok(ModeRegister {
            raw,
            burst_len: bl,
            interleaved: raw & 8 != 0,
            cas_latency: cl,
            single_write: raw & 0x200 != 0,
        })
    }
}

// TRLC-LINKS: REQ-SIM-018
/// Burst length field (A2..A0; full page only with sequential bursts).
fn burst_len(raw: u16) -> Result<u16, String> {
    match raw & 7 {
        0 => Ok(1),
        1 => Ok(2),
        2 => Ok(4),
        3 => Ok(8),
        7 if raw & 8 == 0 => Ok(0),
        v => Err(format!("reserved burst length code {v}")),
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Init {
    /// Waiting for PRECHARGE ALL.
    PowerUp,
    /// Precharged; counting AUTO REFRESH.
    Refreshing(u8),
    Ready,
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Sdram {
    pub geometry: SdramGeometry,
    pub timing: SdramTiming,
    /// Refuse data accesses (reads return 0, writes are dropped) before initialisation or in
    /// self-refresh. Off: accesses work but are still recorded as problems.
    pub strict: bool,
    mem: Vec<u8>,
    powered_at: Ps,
    init: Init,
    mode: Option<ModeRegister>,
    self_refresh: bool,
    /// Controller refresh: one AUTO REFRESH every `period` ps (set by the controller when its
    /// refresh timer is programmed), None = refresh stopped.
    refresh_period: Option<Ps>,
    problems: Vec<(Ps, String)>,
    bad_accesses: u64,
}

impl Sdram {
    // TRLC-LINKS: REQ-SIM-018
    pub fn new(geometry: SdramGeometry, timing: SdramTiming) -> Self {
        Sdram {
            mem: vec![0; geometry.size()],
            geometry,
            timing,
            strict: true,
            powered_at: 0,
            init: Init::PowerUp,
            mode: None,
            self_refresh: false,
            refresh_period: None,
            problems: vec![],
            bad_accesses: 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-018
    fn problem(&mut self, at: Ps, s: String) {
        if self.problems.len() < 1000 {
            self.problems.push((at, s));
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Supply came up at `at` (power-up wait counts from here).
    pub fn power_on(&mut self, at: Ps) {
        self.powered_at = at;
        self.init = Init::PowerUp;
        self.mode = None;
        self.self_refresh = false;
    }

    // TRLC-LINKS: REQ-SIM-018
    pub fn command(&mut self, at: Ps, cmd: SdramCmd) {
        self.check_power_up(at, cmd);
        match cmd {
            SdramCmd::Nop => {}
            SdramCmd::PrechargeAll => self.precharge_all(),
            SdramCmd::AutoRefresh => self.auto_refresh(at),
            SdramCmd::LoadMode(v) => self.load_mode(at, v),
            SdramCmd::SelfRefreshEnter => self.self_refresh = true,
            SdramCmd::SelfRefreshExit => self.self_refresh = false,
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Commands other than NOP within the power-up wait are a problem.
    fn check_power_up(&mut self, at: Ps, cmd: SdramCmd) {
        if cmd != SdramCmd::Nop && at < self.powered_at + self.timing.power_up {
            let w = (at - self.powered_at) / PS_PER_US;
            self.problem(at, format!("{cmd:?} only {w} us after power-up"));
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// PRECHARGE ALL starts the initialisation refreshes.
    fn precharge_all(&mut self) {
        if self.init == Init::PowerUp {
            self.init = Init::Refreshing(0);
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// AUTO REFRESH: counted during initialisation; before PRECHARGE ALL it is a problem.
    fn auto_refresh(&mut self, at: Ps) {
        match self.init {
            Init::Refreshing(n) => self.init = Init::Refreshing(n.saturating_add(1)),
            Init::PowerUp => self.problem(at, "AUTO REFRESH before PRECHARGE ALL".into()),
            Init::Ready => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Enough auto refreshes have been given during initialisation.
    fn refreshed_enough(&self) -> bool {
        matches!(self.init, Init::Refreshing(n) if n >= self.timing.init_refreshes)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// LOAD MODE REGISTER: completes initialisation after the required refreshes.
    fn load_mode(&mut self, at: Ps, v: u16) {
        if !(self.refreshed_enough() || self.init == Init::Ready) {
            self.problem(
                at,
                format!("LOAD MODE REGISTER in init state {:?}", self.init),
            );
        }
        match ModeRegister::decode(v) {
            Ok(m) => {
                self.mode = Some(m);
                if self.refreshed_enough() {
                    self.init = Init::Ready;
                }
            }
            Err(e) => self.problem(at, format!("mode register {v:#x}: {e}")),
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// The controller's periodic refresh (None = stopped). A period longer than tREF/rows is
    /// a problem: data would decay on a real part.
    pub fn set_refresh_period(&mut self, at: Ps, period: Option<Ps>) {
        self.refresh_period = period;
        if let Some(p) = period {
            let need = self.timing.t_ref / self.geometry.rows() as u64;
            if p > need {
                self.problem(at, format!("refresh every {p} ps, need <= {need} ps"));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    pub fn initialised(&self) -> bool {
        self.init == Init::Ready
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn mode(&self) -> Option<ModeRegister> {
        self.mode
    }
    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-018
    pub fn problems(&self) -> &[(Ps, String)] {
        &self.problems
    }
    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-018
    pub fn bad_accesses(&self) -> u64 {
        self.bad_accesses
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn size(&self) -> usize {
        self.mem.len()
    }
    // TRLC-LINKS: REQ-SIM-018
    /// Raw array, for fast memory paths in the board (bypasses all checks).
    pub fn data(&self) -> &[u8] {
        &self.mem
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn data_mut(&mut self) -> &mut [u8] {
        &mut self.mem
    }

    // TRLC-LINKS: REQ-SIM-018
    fn usable(&mut self, at: Ps, (off, n): (usize, usize), write: bool) -> bool {
        if off + n > self.mem.len() {
            self.problem(
                at,
                format!("access {off:#x}+{n} beyond {:#x}", self.mem.len()),
            );
            self.bad_accesses += 1;
            return false;
        }
        if self.init == Init::Ready && !self.self_refresh {
            return true;
        }
        self.bad_accesses += 1;
        if self.bad_accesses <= 16 {
            self.report_unready(at, off, write);
        }
        !self.strict
    }

    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-018
    /// An access while the array is not usable (before initialisation or in self-refresh).
    fn report_unready(&mut self, at: Ps, off: usize, write: bool) {
        let what = if write { "write" } else { "read" };
        let why = if self.self_refresh {
            "in self-refresh"
        } else {
            "before initialisation"
        };
        self.problem(at, format!("{what} {off:#x} {why}"));
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Read `buf.len()` bytes at byte offset `off` from the array start.
    pub fn read(&mut self, at: Ps, off: u32, buf: &mut [u8]) {
        let o = off as usize;
        if self.usable(at, (o, buf.len()), false) {
            buf.copy_from_slice(&self.mem[o..o + buf.len()]);
        } else {
            buf.fill(0);
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn write(&mut self, at: Ps, off: u32, data: &[u8]) {
        let o = off as usize;
        if self.usable(at, (o, data.len()), true) {
            self.mem[o..o + data.len()].copy_from_slice(data);
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn read8(&mut self, at: Ps, off: u32) -> u8 {
        let mut b = [0];
        self.read(at, off, &mut b);
        b[0]
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn read16(&mut self, at: Ps, off: u32) -> u16 {
        let mut b = [0; 2];
        self.read(at, off, &mut b);
        u16::from_le_bytes(b)
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn read32(&mut self, at: Ps, off: u32) -> u32 {
        let mut b = [0; 4];
        self.read(at, off, &mut b);
        u32::from_le_bytes(b)
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn write8(&mut self, at: Ps, off: u32, v: u8) {
        self.write(at, off, &[v]);
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn write16(&mut self, at: Ps, off: u32, v: u16) {
        self.write(at, off, &v.to_le_bytes());
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn write32(&mut self, at: Ps, off: u32, v: u32) {
        self.write(at, off, &v.to_le_bytes());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn geo() -> SdramGeometry {
        // 4 banks x 4096 rows x 256 columns x 16 bit = 8 MiB
        SdramGeometry {
            banks: 4,
            row_bits: 12,
            col_bits: 8,
            bus_bytes: 2,
        }
    }

    fn init(s: &mut Sdram, t0: Ps) {
        s.command(t0, SdramCmd::Nop);
        s.command(t0 + 200 * PS_PER_US, SdramCmd::PrechargeAll);
        s.command(t0 + 201 * PS_PER_US, SdramCmd::AutoRefresh);
        s.command(t0 + 202 * PS_PER_US, SdramCmd::AutoRefresh);
        s.command(t0 + 203 * PS_PER_US, SdramCmd::LoadMode(0x23)); // BL 8, CL 2
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn proper_init() {
        let mut s = Sdram::new(geo(), SdramTiming::default());
        assert_eq!(s.size(), 8 << 20);
        init(&mut s, 0);
        assert!(s.initialised());
        assert!(s.problems().is_empty(), "{:?}", s.problems());
        let m = s.mode().unwrap();
        assert_eq!((m.burst_len, m.cas_latency, m.interleaved), (8, 2, false));
        s.write32(1, 0x100, 0xDEAD_BEEF);
        assert_eq!(s.read16(2, 0x102), 0xDEAD);
        assert_eq!(s.read8(2, 0x100), 0xEF);
        s.set_refresh_period(3, Some(15 * PS_PER_US)); // 64 ms / 4096 = 15.625 us
        assert!(s.problems().is_empty());
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn strict_refuses_before_init() {
        let mut s = Sdram::new(geo(), SdramTiming::default());
        s.write32(0, 0, 0x1234_5678);
        assert_eq!(s.read32(0, 0), 0);
        assert_eq!(s.bad_accesses(), 2);
        assert_eq!(s.problems().len(), 2);
        s.strict = false;
        s.write32(0, 0, 0x1234_5678);
        assert_eq!(s.read32(0, 0), 0x1234_5678);
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn skipped_steps_are_problems() {
        let mut s = Sdram::new(geo(), SdramTiming::default());
        s.command(10 * PS_PER_US, SdramCmd::PrechargeAll); // too early
        s.command(300 * PS_PER_US, SdramCmd::AutoRefresh);
        s.command(301 * PS_PER_US, SdramCmd::LoadMode(0x23)); // only one refresh
        assert!(!s.initialised());
        assert_eq!(s.problems().len(), 2);
        s.command(302 * PS_PER_US, SdramCmd::LoadMode(0x7F)); // CL 7 reserved
        assert_eq!(s.problems().len(), 4);
        s.set_refresh_period(0, Some(100 * PS_PER_US));
        assert_eq!(s.problems().len(), 5);
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn self_refresh_blocks_access() {
        let mut s = Sdram::new(geo(), SdramTiming::default());
        init(&mut s, 0);
        s.write8(0, 5, 9);
        s.command(1, SdramCmd::SelfRefreshEnter);
        assert_eq!(s.read8(2, 5), 0);
        s.command(3, SdramCmd::SelfRefreshExit);
        assert_eq!(s.read8(4, 5), 9);
    }
}
