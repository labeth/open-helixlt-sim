// ENGMODEL-OWNER-UNIT: FU-BOARD
//! The host controller as a board chip: an LPC4350 (`lpc43xx::chip::Lpc4350`) with its
//! Cortex-M4F and Cortex-M0 (M0APP) cores, its on-chip memories, the SDRAM on EMC CS0 and the
//! eMMC on SD/MMC (open-helixlt spec 02 §2, spec 09 §1).
//!
//! - Memory map (UM10503 Table 4/5, spec 02 §2): local SRAM 128 KiB at 0x1000_0000 and 72 KiB
//!   at 0x1008_0000, boot ROM 64 KiB at 0x1040_0000 (contents not public: reads are reported),
//!   AHB SRAM 64 KiB at 0x2000_0000, SDRAM at 0x2800_0000, peripherals 0x4000_0000-0x4010_1FFF
//!   (decoded by the chip), and the 0x0000_0000 shadow window that maps to M4MEMMAP /
//!   M0APPMEMMAP (UM10503 §2.4, CREG Tables 105/106).
//! - The two cores run interleaved, each from its own local time; the one behind always runs
//!   next, up to the next point of a fixed time grid (`HostChip::interleave`, default
//!   [`CORE_LAG`]), so shared memory and the CREG event see a consistent order that does not
//!   depend on where the board ends its steps. SEV on one core raises the other's inter-core event (spec 02 §6).
//! - The board ports are the LPC4350 package pins (by name, e.g. `"P9_0"`) and the serial
//!   blocks (`"USART0"`, `"UART1"`, `"USART2"`, `"USART3"`, `"SSP0"`, `"SSP1"`).
//! - [`HostChip::load_resident`] is the high-level model of the resident loader of spec 02 §4.2,
//!   which is not part of any package and not public: it programs the clocks the way spec 02 §3
//!   describes, leaves the SDRAM usable, copies the image sections and starts the M4 at the
//!   entry with the M0 held in reset.

use crate::core::{
    ArmCore, Attr, Bus, BusFault, CoreStop, DirectRegion, Kind, ReadResult, Size, WriteResult,
};
use crate::cosim::{Chip, ChipCounters, Io, Port, PortKind, Request, Response, Signal, SignalIn};
use crate::hostmodel::{touches, BadSpot, HostLog, HostModel, Unclocked, BAD_EVENTS};
use crate::image::LoadImage;
use devices::emmc::{Emmc, Erased, Partition, Receiving};
use devices::emmc_fault::OddWrite;
use devices::store::Reader;
/// Bus master of an access ([`RomUse`] records it).
pub use lpc43xx::bus::Master;
use lpc43xx::bus::{Access, BusError, DmaBus};
use lpc43xx::chip::{Ext, Lpc4350};
/// Host end of the I2S0 net (spec 05 §3).
const I2S0_PORT: Port = Port::new(PortKind::Audio, 0);
use lpc43xx::clocks::Base;
use lpc43xx::pins;
use lpc43xx::rgu::out;
use sim_core::clock::Clock;
use sim_core::sd::SdCard;
use sim_core::signal::SpiPeer;
use sim_core::{Ps, PS_PER_US};

mod dump;
mod leave;
pub mod restart;
#[cfg(test)]
mod restart_tests;
pub mod trace;
mod watch;
pub use restart::{CoreFault, ScriptedReset};
pub use watch::RANGES_NAMED;

/// Bound of [`HostMem::pin_reg_writes`] (it is emptied at every slice end).
const PIN_REG_WRITES_MAX: usize = 4096;
/// Bound of [`HostChip::pin_drivers`].
pub const PIN_DRIVERS_MAX: usize = 100_000;

/// Largest lead of one core over the other (simulated time).
pub const CORE_LAG: Ps = PS_PER_US;

// TRLC-LINKS: REQ-SIM-021
#[cfg(feature = "snapshot")]
fn core_lag() -> Ps {
    CORE_LAG
}

/// Memories of the host (everything that is plain storage).
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct HostMem {
    pub sram1: Vec<u8>,
    pub sram2: Vec<u8>,
    pub ahb: Vec<u8>,
    pub sdram: Vec<u8>,
    pub rom: Vec<u8>,
    /// Core accesses to the boot ROM, whose contents are not public (read as zeros,
    /// never changed by writes): the run report lists them.
    pub rom_use: RomUse,
    /// Base the 0x0000_0000 shadow window maps to for bus masters other than the cores
    /// (GPDMA, SD/MMC IDMAC, LCD, USB): M4MEMMAP (see docs/open-questions.md, board).
    pub dma_shadow: u32,
    /// Ranges written by DMA masters since the cores last saw them (their code caches are
    /// invalidated before the next core slice).
    dma_dirty: Vec<(u32, u32)>,
    /// Peripheral register reads per (core: 0 = M4, 1 = M0, address), when profiling.
    pub mmio_reads: Option<std::collections::BTreeMap<(u8, u32), u64>>,
    /// GPIO and SCU register writes of the current slice (time, master, instruction address):
    /// [`HostChip::traced_pins`] attributes pin changes to them. Run-time only (not saved).
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pub pin_reg_writes: Vec<(Ps, Master, u32)>,
    /// A smaller SDRAM shows up again and again over the 128 MiB of EMC CS0 (UM10503 Table 4),
    /// its address lines above the size being absent; false: a bus error above it. The size is
    /// a power of two then.
    #[cfg_attr(feature = "snapshot", serde(default))]
    pub sdram_wraps: bool,
}

/// Accesses to the boot ROM (UM10503 §5.3; its contents are not public, so the model reads
/// zeros): counts, the first of each kind and the last read (time, master, address). A run whose firmware
/// reads the ROM depends on contents the simulator does not have.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct RomUse {
    pub reads: u64,
    pub writes: u64,
    pub first_read: Option<(Ps, Master, u32)>,
    pub first_write: Option<(Ps, Master, u32)>,
    pub last_read: Option<(Ps, Master, u32)>,
    /// Reads grouped by site, in order of first use (see [`RomSite`]).
    pub sites: Vec<RomSite>,
}

/// Boot-ROM reads from one site: one bus master, instruction address (0 for an access not
/// made by an instruction), core address and ROM address, with the count and first and last
/// time.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct RomSite {
    pub master: Master,
    pub pc: u32,
    pub addr: u32,
    pub phys: u32,
    pub count: u64,
    pub first: Ps,
    pub last: Ps,
}

impl RomUse {
    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-080
    /// A read at ROM address `phys`, issued by `m` at instruction `pc` with core address `addr`.
    fn note_read(&mut self, at: Ps, (m, pc, addr, phys): (Master, u32, u32, u32)) {
        self.note(false, (at, m, phys));
        match self
            .sites
            .iter_mut()
            .find(|s| (s.master, s.pc, s.addr, s.phys) == (m, pc, addr, phys))
        {
            Some(s) => {
                s.count += 1;
                s.last = at;
            }
            None => self.sites.push(RomSite {
                master: m,
                pc,
                addr,
                phys,
                count: 1,
                first: at,
                last: at,
            }),
        }
    }
    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-080
    /// Count a read or write (time, master, ROM address).
    fn note(&mut self, write: bool, e: (Ps, Master, u32)) {
        let (n, first) = if write {
            (&mut self.writes, &mut self.first_write)
        } else {
            (&mut self.reads, &mut self.first_read)
        };
        *n += 1;
        first.get_or_insert(e);
        if !write {
            self.last_read = Some(e);
        }
    }
}

// TRLC-LINKS: REQ-SIM-014, REQ-SIM-080
fn rom(addr: u32) -> bool {
    (ROM.0..ROM.0 + ROM.1 as u32).contains(&addr)
}

pub const SRAM1: (u32, usize) = (0x1000_0000, 128 << 10);
pub const SRAM2: (u32, usize) = (0x1008_0000, 72 << 10);
pub const ROM: (u32, usize) = (0x1040_0000, 64 << 10);
pub const AHB: (u32, usize) = (0x2000_0000, 64 << 10);
pub const SDRAM: (u32, usize) = (0x2800_0000, 64 << 20);
/// End of the address range of EMC CS0 (UM10503 Table 4: 128 MB).
const SDRAM_END: u32 = 0x3000_0000;

impl Clone for HostMem {
    // TRLC-LINKS: REQ-SIM-020
    fn clone(&self) -> Self {
        let mut m = HostMem::empty();
        m.clone_from(self);
        m
    }
    // TRLC-LINKS: REQ-SIM-020
    /// Reuses the buffers (a speculative snapshot copies into the previous one's memory: no
    /// fresh 64 MB allocation and page faults per span).
    fn clone_from(&mut self, s: &Self) {
        self.sram1.clone_from(&s.sram1);
        self.sram2.clone_from(&s.sram2);
        self.ahb.clone_from(&s.ahb);
        self.sdram.clone_from(&s.sdram);
        self.rom.clone_from(&s.rom);
        self.rom_use.clone_from(&s.rom_use);
        self.dma_shadow = s.dma_shadow;
        self.dma_dirty.clone_from(&s.dma_dirty);
        self.mmio_reads.clone_from(&s.mmio_reads);
        self.pin_reg_writes.clone_from(&s.pin_reg_writes);
        self.sdram_wraps = s.sdram_wraps;
    }
}

impl HostMem {
    // TRLC-LINKS: REQ-SIM-016
    /// No memory at all (a placeholder while the buffers are moved).
    fn empty() -> Self {
        HostMem {
            sram1: Vec::new(),
            sram2: Vec::new(),
            ahb: Vec::new(),
            sdram: Vec::new(),
            rom: Vec::new(),
            rom_use: RomUse::default(),
            dma_shadow: 0,
            dma_dirty: Vec::new(),
            mmio_reads: None,
            pin_reg_writes: Vec::new(),
            sdram_wraps: false,
        }
    }
    // TRLC-LINKS: REQ-SIM-016
    pub fn new(sdram_bytes: usize) -> Self {
        HostMem {
            sram1: vec![0; SRAM1.1],
            sram2: vec![0; SRAM2.1],
            ahb: vec![0; AHB.1],
            sdram: vec![0; sdram_bytes],
            rom: vec![0; ROM.1],
            rom_use: RomUse::default(),
            dma_shadow: 0x1040_0000,
            dma_dirty: Vec::new(),
            mmio_reads: None,
            pin_reg_writes: Vec::new(),
            sdram_wraps: false,
        }
    }
    // TRLC-LINKS: REQ-SIM-016
    /// `addr` is an SDRAM address above the SDRAM's size that wraps to a lower one.
    fn alias(&self, addr: u32) -> bool {
        self.sdram_wraps
            && (SDRAM.0..SDRAM_END).contains(&addr)
            && (addr - SDRAM.0) as usize >= self.sdram.len()
    }
    // TRLC-LINKS: REQ-SIM-016
    /// The address `addr` wraps to.
    fn wrapped(&self, addr: u32) -> u32 {
        if self.alias(addr) {
            SDRAM.0 + ((addr - SDRAM.0) as usize % self.sdram.len()) as u32
        } else {
            addr
        }
    }
    // TRLC-LINKS: REQ-SIM-016
    /// An access of `n` bytes at `addr` crosses the end of an SDRAM that wraps.
    fn crosses_wrap(&self, addr: u32, n: usize) -> bool {
        if !self.sdram_wraps || n <= 1 {
            return false;
        }
        (SDRAM.0..SDRAM_END).contains(&addr)
            && (addr - SDRAM.0) as usize % self.sdram.len() + n > self.sdram.len()
    }
    // TRLC-LINKS: REQ-SIM-016
    fn region(&mut self, addr: u32, n: usize) -> Option<&mut [u8]> {
        let addr = self.wrapped(addr);
        let (buf, base): (&mut Vec<u8>, u32) = match addr {
            a if (SRAM1.0..SRAM1.0 + SRAM1.1 as u32).contains(&a) => (&mut self.sram1, SRAM1.0),
            a if (SRAM2.0..SRAM2.0 + SRAM2.1 as u32).contains(&a) => (&mut self.sram2, SRAM2.0),
            a if (AHB.0..AHB.0 + AHB.1 as u32).contains(&a) => (&mut self.ahb, AHB.0),
            a if rom(a) => (&mut self.rom, ROM.0),
            a if a >= SDRAM.0 && ((a - SDRAM.0) as usize) < self.sdram.len() => {
                (&mut self.sdram, SDRAM.0)
            }
            _ => return None,
        };
        let o = (addr - base) as usize;
        buf.get_mut(o..o + n)
    }
    // TRLC-LINKS: REQ-SIM-016
    /// The RAM containing `addr` (SRAM1/2, AHB SRAM, SDRAM; not the boot ROM, whose reads
    /// are counted): its base address and bytes.
    fn ram(&mut self, addr: u32) -> Option<(u32, &mut [u8])> {
        let (buf, base): (&mut Vec<u8>, u32) = match addr {
            a if (SRAM1.0..SRAM1.0 + SRAM1.1 as u32).contains(&a) => (&mut self.sram1, SRAM1.0),
            a if (SRAM2.0..SRAM2.0 + SRAM2.1 as u32).contains(&a) => (&mut self.sram2, SRAM2.0),
            a if (AHB.0..AHB.0 + AHB.1 as u32).contains(&a) => (&mut self.ahb, AHB.0),
            a if a >= SDRAM.0 && ((a - SDRAM.0) as usize) < self.sdram.len() => {
                (&mut self.sdram, SDRAM.0)
            }
            _ => return None,
        };
        Some((base, buf.as_mut_slice()))
    }
    // TRLC-LINKS: REQ-SIM-016
    /// Store `data` at `addr`; false if no memory is there. A write to the boot ROM is
    /// accepted but changes nothing (a mask ROM).
    pub fn write_bytes(&mut self, addr: u32, data: &[u8]) -> bool {
        if rom(addr) {
            return self.region(addr, data.len()).is_some();
        }
        if self.crosses_wrap(addr, data.len()) {
            let mut at = addr..;
            return data
                .iter()
                .all(|b| at.next().is_some_and(|a| self.write_bytes(a, &[*b])));
        }
        match self.region(addr, data.len()) {
            Some(r) => {
                r.copy_from_slice(data);
                true
            }
            None => false,
        }
    }
    // TRLC-LINKS: REQ-SIM-016
    pub fn read_bytes(&mut self, addr: u32, out: &mut [u8]) -> bool {
        if self.crosses_wrap(addr, out.len()) {
            return (addr..)
                .zip(out.chunks_mut(1))
                .all(|(a, b)| self.read_bytes(a, b));
        }
        match self.region(addr, out.len()) {
            Some(r) => {
                out.copy_from_slice(r);
                true
            }
            None => false,
        }
    }
    // TRLC-LINKS: REQ-SIM-016
    pub fn read32(&mut self, addr: u32) -> Option<u32> {
        let mut b = [0; 4];
        self.read_bytes(addr, &mut b).then(|| u32::from_le_bytes(b))
    }
}

impl DmaBus for HostMem {
    // TRLC-LINKS: REQ-SIM-016
    fn dma_read(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), BusError> {
        self.read_bytes(addr, buf)
            .then_some(())
            .ok_or(BusError { addr })
    }
    // TRLC-LINKS: REQ-SIM-016
    fn dma_write(&mut self, addr: u32, data: &[u8]) -> Result<(), BusError> {
        self.mark_dirty(addr, data.len() as u32);
        self.write_bytes(addr, data)
            .then_some(())
            .ok_or(BusError { addr })
    }
}

impl HostMem {
    // TRLC-LINKS: REQ-SIM-016
    /// `n` bytes at `addr` changed without the cores seeing it: their code caches follow.
    fn mark_dirty(&mut self, addr: u32, n: u32) {
        if self.crosses_wrap(addr, n as usize) {
            self.dma_dirty = vec![(0, u32::MAX)];
            return;
        }
        let addr = self.wrapped(addr);
        let full = self.dma_dirty.len() >= 64;
        match self.dma_dirty.last_mut() {
            Some((a, l)) if a.wrapping_add(*l) == addr => *l += n,
            Some(last) if full => *last = (0, u32::MAX),
            _ => self.dma_dirty.push((addr, n)),
        }
    }
}

/// The off-chip side during one call into the chip: the eMMC, the SSP peers through the
/// board, the ADC inputs.
struct HostExt<'e, 'io, 'b> {
    emmc: Option<&'e mut Emmc>,
    faults: &'e mut EmmcFaults,
    spifi: Option<&'e mut devices::spi_nor::SpiNor>,
    emmc_writes: &'e mut u64,
    log: &'e mut HostLog,
    io: &'io mut Io<'b>,
    ssp: u8,
    adc_mv: &'e [u32; 8],
}

impl Ext for HostExt<'_, '_, '_> {
    // TRLC-LINKS: REQ-SIM-017
    fn sd_card(&mut self) -> Option<&mut dyn SdCard> {
        if self.emmc.is_some() {
            Some(self)
        } else {
            None
        }
    }
    // TRLC-LINKS: REQ-SIM-017
    fn spifi_flash(&mut self) -> Option<&mut dyn sim_core::serial_flash::SerialFlash> {
        self.spifi
            .as_deref_mut()
            .map(|f| f as &mut dyn sim_core::serial_flash::SerialFlash)
    }
    // TRLC-LINKS: REQ-SIM-017
    fn ssp_peer(&mut self, n: u8) -> Option<&mut dyn SpiPeer> {
        self.ssp = n;
        Some(self)
    }
    // TRLC-LINKS: REQ-SIM-017
    fn adc_input_mv(&mut self, adc: u8, ch: u8) -> u32 {
        if adc == 0 {
            self.adc_mv[(ch & 7) as usize]
        } else {
            0
        }
    }
}

/// The eMMC as the SD/MMC host sees it, counting written blocks (for power-cut sweeps).
impl SdCard for HostExt<'_, '_, '_> {
    // TRLC-LINKS: REQ-SIM-017
    fn data_lines(&self) -> Option<u32> {
        self.emmc.as_deref().and_then(SdCard::data_lines)
    }
    // TRLC-LINKS: REQ-SIM-017
    fn command(&mut self, at: Ps, index: u8, arg: u32) -> sim_core::sd::SdCmdResult {
        if self.faults.cut {
            // REQ-SIM-030: after the power cut the card is unpowered: nothing reaches it.
            return sim_core::sd::SdCmdResult::none();
        }
        let open = self.emmc.as_deref().is_some_and(Emmc::data_open);
        let r = self.with_card(at, |e| e.command(at, index, arg));
        if CARD_CHANGES.contains(&index) {
            self.log
                .access(at, || format!("card cmd{index} arg={arg:#010x}"));
        }
        if let Some(er) = self.emmc.as_deref_mut().unwrap().take_erase() {
            self.faults.log_erase(at, *self.emmc_writes, er);
        }
        let resp = match r.resp {
            sim_core::sd::SdResponse::R48(v) => Some(v),
            _ => None,
        };
        if let Some(t) = self.faults.trace.as_mut() {
            let now_open = self.emmc.as_deref().is_some_and(Emmc::data_open);
            t.command((at, index, arg), resp, (open, now_open));
        }
        r
    }
    // TRLC-LINKS: REQ-SIM-017
    fn read_data(&mut self, at: Ps, buf: &mut [u8]) -> Result<(), sim_core::sd::SdDataError> {
        let from = self.emmc.as_deref().and_then(|e| e.sending());
        if let Some((p, pos)) = from.filter(|f| f.0 != Partition::User) {
            let place = place(Some(Receiving::Array(p, pos)));
            self.log.access(at, || format!("card read {place}"));
        }
        let r = self.with_card(at, |e| e.read_data(at, buf));
        let is_good = r.is_ok() && !self.faults.fail_reads;
        self.trace_block(buf, is_good, from.map(|f| f.0));
        if let (Some(t), Some(e)) = (self.faults.trace.as_mut(), self.emmc.as_deref_mut()) {
            t.account(at, e, 1);
        }
        if self.faults.fail_reads && r.is_ok() {
            self.faults.failed_reads += 1;
            self.log.event(at, "card fault: fail-reads, data CRC error");
            return Err(sim_core::sd::SdDataError::Crc);
        }
        r
    }
    // TRLC-LINKS: REQ-SIM-017
    fn write_data(&mut self, at: Ps, data: &[u8]) -> Result<Ps, sim_core::sd::SdDataError> {
        let target = self.emmc.as_deref().and_then(|e| e.receiving());
        let area = match target {
            Some(Receiving::Array(p, _)) => Some(p),
            _ => None,
        };
        if self.faults.fail_writes {
            self.trace_block(data, false, area);
            self.faults.failed_writes += 1;
            self.log
                .event(at, "card fault: fail-writes, data CRC error");
            return Err(sim_core::sd::SdDataError::Crc);
        }
        if self.faults.cut_at.is_some_and(|n| *self.emmc_writes >= n) {
            // REQ-SIM-030: the power is gone; nothing more reaches the array.
            self.faults.cut = true;
            self.trace_block(data, false, area);
            return Ok(0);
        }
        let r = self.with_card(at, |e| e.write_data(at, data));
        self.trace_block(data, r.is_ok(), area);
        let odd = self.emmc.as_deref_mut().unwrap().take_odd_write();
        if r.is_ok() || odd == Some(OddWrite::Stored) {
            *self.emmc_writes += 1;
            let old = (odd == Some(OddWrite::Lost)).then(|| self.stored(target));
            self.log_block(at, target, old.as_deref().unwrap_or(data));
        }
        r
    }
    // TRLC-LINKS: REQ-SIM-042
    fn block_lost(&mut self, _at: Ps, data: Option<&[u8]>) {
        match (data, self.faults.trace.as_mut()) {
            (Some(d), _) => self.trace_block(d, false, None),
            (None, Some(t)) => t.last_block_failed(),
            _ => {}
        }
    }
    // TRLC-LINKS: REQ-SIM-017
    fn read_access_ps(&self) -> Ps {
        self.emmc.as_deref().map_or(0, |e| e.read_access_ps())
    }
    // TRLC-LINKS: REQ-SIM-017
    fn present(&self) -> bool {
        self.emmc.as_deref().is_some_and(|e| e.present())
    }
}

/// Commands that change the card without a data block: SWITCH (EXT_CSD), write protection,
/// erase (JESD84-B50 §6.10.4).
const CARD_CHANGES: [u8; 4] = [6, 28, 29, 38];

// TRLC-LINKS: REQ-SIM-041
/// Where a data block goes, for the access log.
fn place(t: Option<Receiving>) -> String {
    match t {
        Some(Receiving::Array(p, pos)) => {
            let area = wlog::area_name(wlog::area_of(p));
            format!("area={area} lba={:#x}", pos / 512)
        }
        Some(Receiving::BusTest) => "area=bus-test".into(),
        None => "area=none".into(),
    }
}

impl HostExt<'_, '_, '_> {
    // TRLC-LINKS: REQ-SIM-042
    fn trace_block(&mut self, data: &[u8], is_good: bool, p: Option<Partition>) {
        if let Some(t) = self.faults.trace.as_mut() {
            t.block(data, is_good, p.and_then(trace::area_of));
        }
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-118
    /// An access to the card: faults that struck go to the event log, and the controller sees
    /// DAT0 held by a card that got stuck (`HostChip::card_line`).
    fn with_card<R>(&mut self, at: Ps, f: impl FnOnce(&mut Emmc) -> R) -> R {
        let e = self.emmc.as_deref_mut().unwrap();
        let was_stuck = e.stuck_busy();
        if let Some(t) = self.faults.trace.as_mut() {
            t.account(at, e, 0);
        }
        let r = f(e);
        if e.stuck_busy() && !was_stuck {
            self.faults.dat0 = Some((at, true));
        }
        for (t, text) in e.take_struck() {
            self.log.event(t, format!("card fault: {text}"));
        }
        r
    }

    // TRLC-LINKS: REQ-SIM-118
    /// What the sector at `t` holds.
    fn stored(&mut self, t: Option<Receiving>) -> Vec<u8> {
        let mut b = vec![0; 512];
        if let Some(Receiving::Array(p, pos)) = t {
            if let Some(s) = self.emmc.as_deref_mut().and_then(|e| e.store(p)) {
                let was = s.set_reader(Reader::Sim("write-log"));
                s.read(pos, &mut b);
                s.set_reader(was);
            }
        }
        b
    }

    // TRLC-LINKS: REQ-SIM-030, REQ-SIM-041
    /// Block write number `emmc_writes` left `data` at `target`.
    fn log_block(&mut self, at: Ps, target: Option<Receiving>, data: &[u8]) {
        let n = *self.emmc_writes;
        self.faults.log_write((at, n), target, data);
        self.log.access(at, || {
            let hash = fnv1a(0, data);
            format!("card write seq={n} {} fnv={hash:016x}", place(target))
        });
    }
}

impl SpiPeer for HostExt<'_, '_, '_> {
    // TRLC-LINKS: REQ-SIM-017
    fn select(&mut self, at: Ps, selected: bool) {
        let p = Port::new(PortKind::Spi, self.ssp as u32);
        let _ = self.io.call(p, at, &Request::SpiSelect(selected));
    }
    // TRLC-LINKS: REQ-SIM-017
    fn exchange(&mut self, w: sim_core::signal::SpiWord) -> u32 {
        let sim_core::signal::SpiWord {
            at,
            mosi,
            bits,
            mode,
        } = w;
        let p = Port::new(PortKind::Spi, self.ssp as u32);
        // The SSP reports a frame once it has been shifted, with its start time. The slave
        // takes it at its last clock edge: deliver it then, so the slave is never asked for a
        // frame it has already run past (frames are about one quantum long at 17-20 MHz).
        let at = if mode.hz > 0 {
            at + (bits as u64 * sim_core::PS_PER_S).div_ceil(mode.hz)
        } else {
            at
        };
        match self
            .io
            .call(p, at, &Request::SpiExchange { mosi, bits, mode })
        {
            Response::Word(w) => w,
            // Nobody drives MISO: the line reads high (pull-up assumed, see open questions).
            _ => (1u32 << bits) - 1,
        }
    }
}

// TRLC-LINKS: REQ-SIM-041
fn fnv1a(mut h: u64, data: &[u8]) -> u64 {
    if h == 0 {
        h = 0xcbf2_9ce4_8422_2325;
    }
    for &b in data {
        h = (h ^ b as u64).wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

/// Injected eMMC faults (script actions `emmc ...`, `--emmc-cut-after-writes`).
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct EmmcFaults {
    /// Every block write fails with a data CRC error (no CRC status token).
    pub fail_writes: bool,
    /// Every block read fails with a data CRC error.
    pub fail_reads: bool,
    /// Blocks that `fail_writes` and `fail_reads` have made fail.
    pub failed_writes: u64,
    pub failed_reads: u64,
    /// Power is cut when a block is sent while the block-write count (`emmc_blocks_written`)
    /// is this value: that block (number value + 1) and all later ones are not written, and
    /// from then on no command reaches the card.
    pub cut_at: Option<u64>,
    /// Set when a cut happened.
    pub cut: bool,
    /// `--emmc-trace`: the file, shared by the chip and its speculative copies.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pub trace: Option<trace::CardTrace>,
    /// `--emmc-write-log`: the file, shared by the chip and its speculative copies.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pub write_log: Option<std::sync::Arc<std::sync::Mutex<EmmcWriteLog>>>,
    /// Entries this copy of the chip has put into the write log (a restored copy cuts the
    /// file back to it).
    pub write_log_entries: u64,
    /// The card took hold of DAT0 or let it go, not yet seen by the controller.
    #[cfg_attr(feature = "snapshot", serde(default))]
    dat0: Option<(Ps, bool)>,
}

impl EmmcFaults {
    // TRLC-LINKS: REQ-SIM-030
    /// Log a block that reached the card as block write number `seq`.
    fn log_write(&mut self, (at, seq): (Ps, u64), target: Option<Receiving>, data: &[u8]) {
        let Some(l) = &self.write_log else { return };
        let lba = match target {
            Some(Receiving::Array(Partition::User, pos))
                if pos.is_multiple_of(512) && data.len() == 512 =>
            {
                pos / 512
            }
            Some(Receiving::Array(Partition::User, pos)) => wlog::tagged(wlog::AREA_UNALIGNED, pos),
            Some(Receiving::Array(p, pos)) => wlog::tagged(wlog::area_of(p), pos / 512),
            Some(Receiving::BusTest) | None => wlog::tagged(wlog::AREA_BUS_TEST, 0),
        };
        l.lock().unwrap().push((seq, at), lba, data);
        self.write_log_entries += 1;
    }
    // TRLC-LINKS: REQ-SIM-030
    /// Log a CMD38 erase after `seq` block writes.
    fn log_erase(&mut self, at: Ps, seq: u64, e: Erased) {
        let Some(l) = &self.write_log else { return };
        let mut d = [0u8; 512];
        d[0..8].copy_from_slice(&e.start.to_le_bytes());
        d[8..16].copy_from_slice(&e.end.to_le_bytes());
        d[16] = e.fill;
        d[17] = wlog::area_of(e.part) as u8;
        d[18] = e.wp_skipped as u8;
        let lba = wlog::tagged(wlog::AREA_ERASE, e.start / 512);
        l.lock().unwrap().push((seq, at), lba, &d);
        self.write_log_entries += 1;
    }
}

/// `--emmc-write-log` file format (version 1): every data block that reaches the card, in
/// order, and every erase. All integers little-endian.
///
/// Header, 88 bytes: magic `HXWLOG1\n` (8), u32 format version 1, u32 block size 512, the
/// SHA-256 of the base image given with `--emmc` (32, zero without one), the simulator commit
/// as ASCII hex, NUL-padded (40; a `-dirty` suffix does not fit and is left out).
///
/// Entries, 536 bytes each: u64 seq, u64 time in ps, u64 LBA, 512 data bytes.
/// - A block that reached the card has seq = the block-write count after it (1-based,
///   consecutive over these entries; one entry per block of a multi-block write). For the user
///   area the LBA is the sector index written.
/// - Anything else has bit 63 of the LBA set, bits 56..62 an area ([`wlog::AREA_BOOT1`] ..)
///   and the low 56 bits its sector index in that area (unaligned user writes: the byte
///   position; data shorter than 512 bytes is padded with zeros).
/// - An erase ([`wlog::AREA_ERASE`]) repeats the seq of the block write before it (it
///   happened after that write, before the next): data 0..8 start byte, 8..16 end byte
///   (exclusive, rounded to the erase unit), 16 fill byte, 17 area of the partition, 18 = 1 if
///   write-protected units in the range were left unchanged.
pub mod wlog {
    use devices::emmc::Partition;
    pub const MAGIC: &[u8; 8] = b"HXWLOG1\n";
    pub const VERSION: u32 = 1;
    pub const HEADER: u64 = 88;
    pub const ENTRY: u64 = 536;
    pub const TAG: u64 = 1 << 63;
    pub const AREA_BOOT1: u64 = 1;
    pub const AREA_BOOT2: u64 = 2;
    pub const AREA_RPMB: u64 = 3;
    pub const AREA_BUS_TEST: u64 = 4;
    pub const AREA_UNALIGNED: u64 = 5;
    pub const AREA_ERASE: u64 = 6;
    // TRLC-LINKS: REQ-SIM-030
    /// A tagged LBA field: area and index.
    pub fn tagged(area: u64, index: u64) -> u64 {
        TAG | area << 56 | (index & ((1 << 56) - 1))
    }
    // TRLC-LINKS: REQ-SIM-030
    /// The area of an LBA field: 0 for a user-area sector.
    pub fn area(lba: u64) -> u64 {
        if lba & TAG == 0 {
            0
        } else {
            (lba >> 56) & 0x7F
        }
    }
    // TRLC-LINKS: REQ-SIM-030
    pub fn area_of(p: Partition) -> u64 {
        match p {
            Partition::User => 0,
            Partition::Boot1 => AREA_BOOT1,
            Partition::Boot2 => AREA_BOOT2,
            Partition::Rpmb => AREA_RPMB,
        }
    }
    // TRLC-LINKS: REQ-SIM-030
    /// The area's name in listings.
    pub fn area_name(a: u64) -> &'static str {
        /// By area number: 0 (the user area), then the `AREA_` constants.
        const NAMES: [&str; 7] = [
            "user",
            "boot1",
            "boot2",
            "rpmb",
            "bus-test",
            "user-unaligned",
            "erase",
        ];
        let i = usize::try_from(a).unwrap_or(usize::MAX);
        NAMES.get(i).copied().unwrap_or("unknown")
    }
}

/// The open `--emmc-write-log` file ([`wlog`] has the format).
#[derive(Debug)]
pub struct EmmcWriteLog {
    out: std::io::BufWriter<std::fs::File>,
    entries: u64,
    err: Option<String>,
}

impl EmmcWriteLog {
    // TRLC-LINKS: REQ-SIM-030
    /// Create the file and write its header.
    pub fn create(
        path: &std::path::Path,
        base_sha256: [u8; 32],
        commit: &str,
    ) -> std::io::Result<Self> {
        use std::io::Write;
        let mut out = std::io::BufWriter::new(std::fs::File::create(path)?);
        let mut h = Vec::with_capacity(wlog::HEADER as usize);
        h.extend_from_slice(wlog::MAGIC);
        h.extend_from_slice(&wlog::VERSION.to_le_bytes());
        h.extend_from_slice(&512u32.to_le_bytes());
        h.extend_from_slice(&base_sha256);
        let mut c = [0u8; 40];
        let cb = commit.as_bytes();
        let n = cb.len().min(40);
        c[..n].copy_from_slice(&cb[..n]);
        h.extend_from_slice(&c);
        out.write_all(&h)?;
        Ok(Self {
            out,
            entries: 0,
            err: None,
        })
    }
    // TRLC-LINKS: REQ-SIM-030
    fn push(&mut self, (seq, at): (u64, Ps), lba: u64, data: &[u8]) {
        use std::io::Write;
        let mut e = [0u8; wlog::ENTRY as usize];
        e[0..8].copy_from_slice(&seq.to_le_bytes());
        e[8..16].copy_from_slice(&at.to_le_bytes());
        e[16..24].copy_from_slice(&lba.to_le_bytes());
        let n = data.len().min(512);
        e[24..24 + n].copy_from_slice(&data[..n]);
        if let Err(x) = self.out.write_all(&e) {
            self.err.get_or_insert(x.to_string());
        }
        self.entries += 1;
    }
    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-030
    /// Cut the file back to its first `n` entries (a speculative span ran again).
    fn truncate(&mut self, n: u64) {
        use std::io::{Seek, SeekFrom, Write};
        if n >= self.entries {
            return;
        }
        let len = wlog::HEADER + n * wlog::ENTRY;
        let r = self.out.flush().and_then(|_| {
            let f = self.out.get_mut();
            f.set_len(len)?;
            f.seek(SeekFrom::Start(len)).map(|_| ())
        });
        if let Err(x) = r {
            self.err.get_or_insert(x.to_string());
        }
        self.entries = n;
    }
    // TRLC-LINKS: REQ-SIM-030
    /// Flush the file; the number of entries, or the first write error.
    pub fn finish(&mut self) -> Result<u64, String> {
        use std::io::Write;
        if let Err(x) = self.out.flush() {
            self.err.get_or_insert(x.to_string());
        }
        match &self.err {
            Some(e) => Err(e.clone()),
            None => Ok(self.entries),
        }
    }
}

/// One core's view of the system during a slice.
struct HostBus<'a, 'e, 'io, 'b> {
    chip: &'a mut Lpc4350,
    mem: &'a mut HostMem,
    ext: &'a mut HostExt<'e, 'io, 'b>,
    master: Master,
    /// Time of the start of the slice and the core's cycle counter then.
    base_ps: Ps,
    base_cycle: u64,
    clock: Clock,
    shadow: u32,
    yield_req: bool,
    /// The core's clock grid offset (`CoreGrid::offset`): access times come from the grid,
    /// not from `base_ps`/`base_cycle` (None: from those, for single steps outside a slice).
    grid_off: Option<i128>,
    /// Where the core's slice ends: a write that schedules a chip event before it ends the
    /// slice (the event is handled at its own time, not at the end of the slice).
    limit: Ps,
    /// The interrupt levels (M4, M0APP) the cores were last given: an access that changes the
    /// chip's levels from these ends the slice, so the cores see the change at once (e.g. a
    /// read of a UART IIR that clears its interrupt).
    irqs: (u64, u32),
    sev: bool,
    reset_req: bool,
    faults: &'a mut Vec<(Ps, Master, u32)>,
    /// The core accessed the chip (a peripheral, SPIFI, an event) during the slice.
    touched: bool,
    unclocked: Unclocked,
    /// Accesses that go wrong.
    bad: &'a mut [BadSpot],
    /// Resets go on within the run: a reset the core caused ends its slice.
    restarts: bool,
    /// The core waits for a block that does not answer: nothing it does counts any more.
    hung: bool,
}

impl HostBus<'_, '_, '_, '_> {
    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-016
    /// Time of an access: slice start + the cycles the core has used since (Attr::cycle).
    /// The chip's interrupt levels differ from what the cores were last given.
    fn irqs_moved(&self) -> bool {
        self.chip.irqs() != self.irqs
    }
    // TRLC-LINKS: REQ-SIM-016
    fn now(&self, attr: &Attr) -> Ps {
        match self.grid_off {
            Some(o) => self
                .clock
                .cycles_to_ps((attr.cycle as i128 + o).max(0) as u64)
                .max(self.base_ps),
            None => {
                self.base_ps
                    + self
                        .clock
                        .cycles_to_ps(attr.cycle.saturating_sub(self.base_cycle))
            }
        }
    }
    // TRLC-LINKS: REQ-SIM-016
    fn map(&self, addr: u32) -> u32 {
        // 0x0000_0000-0x0FFF_FFFF: shadow of the memory selected by the memmap register
        // (UM10503 §2.4; the M0APP shadow is M0APPMEMMAP, CREG Table 106).
        if addr < 0x1000_0000 {
            self.shadow.wrapping_add(addr)
        } else {
            addr
        }
    }
}

// TRLC-LINKS: REQ-SIM-016
/// SPIFI memory-mapped windows (UM10503 Table 4: 0x1400_0000 and 0x8000_0000, 64/128 MiB).
fn spifi_window(addr: u32) -> bool {
    (0x1400_0000..0x1800_0000).contains(&addr) || (0x8000_0000..0x8800_0000).contains(&addr)
}

/// SPIFI register block (UM10503 Table 4).
const SPIFI_REGS: u32 = 0x4000_3000;

// TRLC-LINKS: REQ-SIM-016
fn core_name(m4: bool) -> &'static str {
    if m4 {
        "m4"
    } else {
        "m0"
    }
}

// TRLC-LINKS: REQ-SIM-016
fn peripheral(addr: u32) -> bool {
    (0x4000_0000..0x4010_2000).contains(&addr)
}

impl HostBus<'_, '_, '_, '_> {
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-012
    /// The access goes wrong (`--bad-access`, `--unclocked`): its result. Also after the core hung
    /// in this slice.
    #[inline]
    fn no_answer(&mut self, at: (u32, usize, bool), attr: &Attr) -> Option<Result<(), BusFault>> {
        if self.bad.is_empty() && self.unclocked == Unclocked::Ignore || attr.kind == Kind::Debug {
            return None;
        }
        if self.hung {
            return Some(Ok(()));
        }
        self.bad_access(at, attr)
            .or_else(|| self.no_clock(at.0, attr))
    }
}

#[derive(Clone, Copy)]
struct BadProbe {
    at: Ps,
    m4: bool,
    a: u32,
    n: usize,
    write: bool,
    pc: u32,
}

// TRLC-LINKS: REQ-SIM-007, REQ-SIM-030, REQ-SIM-118
/// Whether a single `--bad-access` rule applies to this access.
fn bad_spot_matches(b: &BadSpot, p: BadProbe) -> bool {
    if b.over || p.at < b.what.from {
        return false;
    }
    b.what.m4.is_none_or(|x| x == p.m4) && b.what.touches(p.a, p.n as u32)
}

impl HostBus<'_, '_, '_, '_> {
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-030, REQ-SIM-118
    /// Record an access against every matching `--bad-access` rule and return the first that
    /// strikes.
    fn match_bad_access(&mut self, p: BadProbe) -> Option<(usize, BadSpot)> {
        let mut hit = None;
        for (k, b) in self.bad.iter_mut().enumerate() {
            if !bad_spot_matches(b, p) {
                continue;
            }
            b.seen += 1;
            if hit.is_none() && b.what.nth.is_none_or(|x| x == b.seen) {
                b.struck += 1;
                hit = Some((k, *b));
            }
        }
        hit
    }
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-030, REQ-SIM-118
    /// Log a struck `--bad-access` event while within the event budget.
    fn log_bad_access(&mut self, (k, b): (usize, BadSpot), p: BadProbe) {
        if b.struck > BAD_EVENTS {
            return;
        }
        let core = core_name(p.m4);
        let how = if p.write { "write" } else { "read" };
        let end = if b.what.hangs {
            "the core hangs"
        } else {
            "bus fault"
        };
        let (a, pc, nth) = (p.a, p.pc, b.seen);
        self.ext.log.event(
            p.at,
            format!(
                "injected: bad access {k}: {core} pc={pc:#010x} {how} addr={a:#010x} nth={nth}: {end}"
            ),
        );
    }
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-030, REQ-SIM-118
    /// A `--bad-access` strikes this access (address, bytes, write). Each of them counts it; the
    /// first that strikes decides.
    fn bad_access(
        &mut self,
        (a, n, write): (u32, usize, bool),
        attr: &Attr,
    ) -> Option<Result<(), BusFault>> {
        let p = BadProbe {
            at: self.now(attr),
            m4: self.master == Master::M4,
            a,
            n,
            write,
            pc: attr.pc,
        };
        let (k, b) = self.match_bad_access(p)?;
        self.log_bad_access((k, b), p);
        if !b.what.hangs {
            return Some(Err(BusFault));
        }
        self.hung = true;
        self.yield_req = true;
        Some(Ok(()))
    }
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-012
    /// The block at `a` has its clock stopped and the run wants that to matter.
    fn no_clock(&mut self, a: u32, attr: &Attr) -> Option<Result<(), BusFault>> {
        if self.unclocked == Unclocked::Ignore {
            return None;
        }
        let block = if spifi_window(a) { SPIFI_REGS } else { a };
        let clock = self.chip.unclocked(block)?;
        let stall = self.unclocked == Unclocked::Stall;
        let (core, pc) = (core_name(self.master == Master::M4), attr.pc);
        let how = if stall { "the core hangs" } else { "bus fault" };
        let at = self.now(attr);
        self.ext.log.event(
            at,
            format!("unclocked access: {core} pc={pc:#010x} addr={a:#010x} CLK_{clock}: {how}"),
        );
        self.hung = stall;
        self.yield_req |= stall;
        Some(if stall { Ok(()) } else { Err(BusFault) })
    }
    // TRLC-LINKS: REQ-SIM-041
    /// Log an access to a non-volatile memory other than the card, or to the panel's UART.
    fn log_access(&mut self, a: u32, (n, write): (usize, Option<u32>), attr: &Attr) {
        if self.ext.log.access.is_none() || attr.kind == Kind::Debug {
            return;
        }
        let Some(what) = lpc43xx::reset::logged(a, write.is_some()) else {
            return;
        };
        let what = watch::log_name(what);
        let (core, pc) = (core_name(self.master == Master::M4), attr.pc);
        let at = self.now(attr);
        self.ext.log.access(at, || {
            let how = write.map_or("read".into(), |v| format!("write={v:#x}"));
            format!("{what} {core} pc={pc:#010x} addr={a:#010x} bytes={n} {how}")
        });
    }
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-016, REQ-SIM-041
    /// A read of a peripheral or through a SPIFI window.
    fn outer_read(&mut self, a: u32, n: usize, attr: &Attr) -> ReadResult {
        self.log_access(a, (n, None), attr);
        let r = match self.no_answer((a, n, false), attr) {
            Some(r) => r.map(|()| (0, 0)),
            None if peripheral(a) => self.peripheral_read(a, n, attr),
            None => {
                self.touched = true;
                self.spifi_read(a, n, attr)
            }
        };
        self.log_range((a, n, false), r.map(|v| v.0), attr);
        r
    }
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-016, REQ-SIM-041
    /// A write to a peripheral or through a SPIFI window; None: nothing there takes it.
    fn outer_write(&mut self, w: (u32, usize, u32), attr: &Attr) -> Option<WriteResult> {
        let (a, n, value) = w;
        self.log_access(a, (n, Some(value)), attr);
        let r = match self.no_answer((a, n, true), attr) {
            Some(r) => Some(r.map(|()| 0)),
            None if peripheral(a) => {
                self.touched = true;
                Some(self.peripheral_write(w, attr))
            }
            None => None,
        };
        let done = r.unwrap_or(Err(BusFault)).map(|_| value);
        self.log_range((a, n, true), done, attr);
        r
    }
    // TRLC-LINKS: REQ-SIM-041
    /// Log an access (address, bytes, write) to one of the ranges asked for, with the value read
    /// or written.
    fn log_range(
        &mut self,
        (a, n, write): (u32, usize, bool),
        value: Result<u32, BusFault>,
        attr: &Attr,
    ) {
        let is_asked = |r: &(u32, u32)| touches(*r, (a, n as u32));
        if attr.kind == Kind::Debug || !self.ext.log.ranges.iter().any(is_asked) {
            return;
        }
        let (core, pc) = (core_name(self.master == Master::M4), attr.pc);
        let at = self.now(attr);
        let hung = self.hung;
        self.ext.log.access(at, || {
            let how = if write { "write" } else { "read" };
            let end = match value {
                _ if hung => "value=none (hangs)".into(),
                Ok(v) => format!("value={v:#x}"),
                Err(_) => "value=none (bus fault)".into(),
            };
            format!("range {core} pc={pc:#010x} addr={a:#010x} bytes={n} {how} {end}")
        });
    }
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-016
    /// A peripheral register read (counted when MMIO read counting is on).
    fn peripheral_read(&mut self, a: u32, n: usize, attr: &Attr) -> ReadResult {
        if let Some(m) = self.mem.mmio_reads.as_mut() {
            *m.entry(((self.master != Master::M4) as u8, a)).or_default() += 1;
        }
        let acc = Access {
            now: self.now(attr),
            master: self.master,
        };
        if let Some((v, next)) = self.chip.look(&acc, (a, n as u8)) {
            let moved = self.chip.irqs_after_look() != self.irqs;
            self.yield_req |= moved || next.is_some_and(|e| e < self.limit);
            return Ok((v, 0));
        }
        self.touched = true;
        let v = self
            .chip
            .read(&acc, (a, n as u8), (&mut *self.ext, &mut *self.mem));
        // a read with a side effect (a FIFO pop) may schedule an event before the slice ends:
        // end the slice there too
        if self.irqs_moved() || self.event_in_slice() {
            self.yield_req = true;
        }
        Ok((v, 0))
    }
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-016
    /// The core's own access has reset the chip, and the run goes on.
    fn reset_now(&self) -> bool {
        self.restarts && self.chip.reset_waiting()
    }
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-016
    /// The chip has an event before the end of the slice.
    fn event_in_slice(&self) -> bool {
        self.chip.next_event().is_some_and(|e| e < self.limit)
    }
    // TRLC-LINKS: REQ-SIM-016
    /// A read through a SPIFI memory-mapped window.
    fn spifi_read(&mut self, a: u32, n: usize, attr: &Attr) -> ReadResult {
        let mut b = [0u8; 4];
        let now = self.now(attr);
        match self.chip.spifi_read((now, a), &mut b[..n], &mut *self.ext) {
            Ok(()) => Ok((u32::from_le_bytes(b), 0)),
            Err(_) => Err(BusFault),
        }
    }
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-016, REQ-SIM-080
    /// A memory read of core address `addr` at physical `a` (boot-ROM reads recorded, faults
    /// of core accesses recorded).
    fn memory_read(&mut self, (addr, a): (u32, u32), n: usize, attr: &Attr) -> ReadResult {
        let debug = attr.kind == Kind::Debug;
        if rom(a) && !debug {
            let at = self.now(attr);
            self.mem
                .rom_use
                .note_read(at, (self.master, attr.pc, addr, a));
        }
        let mut b = [0u8; 4];
        if self.mem.read_bytes(a, &mut b[..n]) {
            return Ok((u32::from_le_bytes(b), 0));
        }
        if !debug {
            self.faults.push((self.base_ps, self.master, a));
        }
        Err(BusFault)
    }
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-016
    /// Whether a peripheral write requires ending the core slice immediately.
    fn write_ends_slice(&mut self, a: u32) -> bool {
        if self.irqs_moved() || slice_register(a) {
            return true;
        }
        self.event_in_slice() || self.reset_now()
    }
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-016
    /// A peripheral register write; pin-register writes are kept to attribute pin changes.
    fn peripheral_write(&mut self, (a, n, value): (u32, usize, u32), attr: &Attr) -> WriteResult {
        let acc = Access {
            now: self.now(attr),
            master: self.master,
        };
        if pin_register(a) {
            let w = &mut self.mem.pin_reg_writes;
            if w.len() >= PIN_REG_WRITES_MAX {
                w.clear();
            }
            w.push((acc.now, self.master, attr.pc));
        }
        self.chip
            .write(&acc, (a, n as u8, value), (&mut *self.ext, &mut *self.mem));
        watch::take_pin_writes(self.chip, self.ext.log, Some((self.master, attr.pc)));
        // End the slice when the core must see the effect at once: an interrupt line changed,
        // or a clock, reset or memory-map register was written. Pin and UART changes carry
        // their own time stamps and need no slice end.
        if self.write_ends_slice(a) {
            self.yield_req = true;
        }
        Ok(0)
    }
}

// TRLC-LINKS: REQ-SIM-016
/// GPIO (0x400F_4000) and SCU (0x4008_6000) registers: a write may change a pin's drive.
fn pin_register(a: u32) -> bool {
    (0x400F_4000..0x400F_8000).contains(&a) || (0x4008_6000..0x4008_7000).contains(&a)
}

// TRLC-LINKS: REQ-SIM-016
/// Registers whose write ends the slice: CREG 0x4004_3000, CGU 0x4005_0000, CCU1/2, RGU
/// 0x4005_3000.
fn slice_register(a: u32) -> bool {
    (0x4004_3000..0x4004_4000).contains(&a) || (0x4005_0000..0x4005_4000).contains(&a)
}

impl Bus for HostBus<'_, '_, '_, '_> {
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-016
    fn read(&mut self, addr: u32, size: Size, attr: Attr) -> ReadResult {
        let a = self.map(addr);
        let n = size.bytes() as usize;
        if peripheral(a) || spifi_window(a) {
            return self.outer_read(a, n, &attr);
        }
        self.memory_read((addr, a), n, &attr)
    }
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-016
    fn write(&mut self, (addr, size, value): (u32, Size, u32), attr: Attr) -> WriteResult {
        let a = self.map(addr);
        let n = size.bytes() as usize;
        if peripheral(a) || spifi_window(a) {
            if let Some(r) = self.outer_write((a, n, value), &attr) {
                return r;
            }
        }
        if rom(a) {
            let at = self.now(&attr);
            self.mem.rom_use.note(true, (at, self.master, a));
        }
        if self.mem.alias(a) {
            // the core knows this write by another address than the code it may change
            self.mem.mark_dirty(a, n as u32);
            self.yield_req = true;
        }
        if self.mem.write_bytes(a, &value.to_le_bytes()[..n]) {
            Ok(0)
        } else {
            self.faults.push((self.base_ps, self.master, a));
            Err(BusFault)
        }
    }
    // TRLC-LINKS: REQ-SIM-001
    fn code_stable(&self, addr: u32) -> bool {
        // RAMs only change through the cores (seen) and DMA (reported with invalidate_code).
        // The 0x0 shadow too, provided a memmap change flushes the core's code cache.
        let a = self.map(addr);
        !peripheral(a) && !self.mem.alias(a)
    }
    // TRLC-LINKS: REQ-SIM-001
    fn direct_region(&mut self, addr: u32) -> Option<DirectRegion> {
        // Plain RAM (zero wait states, open question board 10): loads, stores and code reads
        // without a bus call. Peripherals, SPIFI and the boot ROM keep the slow path.
        let a = self.map(addr);
        let (base, buf) = self.mem.ram(a)?;
        let off = a - base;
        // the region in core addresses: [addr - back, addr + fwd), inside the target RAM and,
        // for the shadow, inside 0x0000_0000-0x0FFF_FFFF
        let mut back = off;
        let mut fwd = buf.len() as u32 - off;
        if addr < 0x1000_0000 {
            back = back.min(addr);
            fwd = fwd.min(0x1000_0000 - addr);
        }
        // SAFETY: the HostMem vectors are never resized while a core runs; during the core's
        // step nothing but this bus touches them, and the bus is not used through another
        // reference before its next `&mut self` call (the DirectRegion contract).
        Some(unsafe {
            DirectRegion::new(
                (addr - back, back + fwd),
                buf.as_mut_ptr().add((off - back) as usize),
                (true, 0),
            )
        })
    }
    // TRLC-LINKS: REQ-SIM-006, REQ-SIM-016
    fn send_event(&mut self) {
        self.touched = true;
        self.chip.txev(self.master);
        self.sev = true;
        self.yield_req = true;
    }
    // TRLC-LINKS: REQ-SIM-016
    fn reset_request(&mut self, _kind: crate::core::ResetRequest) {
        self.reset_req = true;
        self.yield_req = true;
    }
    // TRLC-LINKS: REQ-SIM-021
    fn yield_requested(&mut self) -> bool {
        std::mem::take(&mut self.yield_req)
    }
}

// TRLC-LINKS: REQ-SIM-017
/// Package pin of the host by its name (spec 02 §8, e.g. "P2_3").
pub fn host_pin(name: &str) -> Option<pins::PinId> {
    pins::pin(name)
}

// TRLC-LINKS: REQ-SIM-017
/// Port of a host package pin.
pub fn pin_port(id: pins::PinId) -> Port {
    Port::pin(id as u32)
}
// TRLC-LINKS: REQ-SIM-017
pub fn uart_port(n: usize) -> Port {
    Port::new(PortKind::Uart, n as u32)
}
// TRLC-LINKS: REQ-SIM-017
pub fn ssp_port(n: u8) -> Port {
    Port::new(PortKind::Spi, n as u32)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum CoreState {
    Held,
    Running,
    Stopped(CoreStop),
    /// Does nothing until it is reset (lockup, an access that never ends, an injected hang),
    /// while the chip and the other core go on.
    Hung,
    /// As `Hung`, but it goes on where it was at this time.
    HungUntil(Ps),
}

/// One execution of a counted address ([`HostChip::pc_hits`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PcHit {
    /// When the instruction started (its cycle on the core's clock).
    pub at: Ps,
    /// By the M4 (else the M0).
    pub m4: bool,
    pub addr: u32,
    /// The start of the chip it belongs to: resets of the M4 before it.
    pub start: usize,
}

/// Internal per-core caches and grids kept by [`HostChip`].
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct HostCaches {
    /// (clock-tree generation, core clock) of the last computation.
    clock_cache: (u64, Clock),
    /// Shadow base each core's code cache was filled under (M4, M0): a memmap change
    /// invalidates the cached code at 0x0000_0000-0x0FFF_FFFF.
    code_shadow: [u32; 2],
    /// Diagnostics notes the chip had when this copy was taken ([`Chip::after_restore`]: the
    /// sink is shared with the copy, so notes of a discarded run are removed again).
    #[cfg_attr(feature = "snapshot", serde(default))]
    diag_mark: lpc43xx::diag::Mark,
    /// Per core (M4, M0): its clock grid (`CoreGrid`), so that its time does not depend on
    /// how the board slices the run.
    #[cfg_attr(feature = "snapshot", serde(default))]
    grid: [crate::core::CoreGrid; 2],
    /// Cumulative core cycles executed.
    cycles: u64,
}

impl Default for HostCaches {
    // TRLC-LINKS: REQ-SIM-016
    fn default() -> Self {
        Self {
            clock_cache: (u64::MAX, Clock::new(1)),
            code_shadow: [u32::MAX; 2],
            diag_mark: Default::default(),
            grid: Default::default(),
            cycles: 0,
        }
    }
}

// ENGMODEL-LINKS: SM-SIM-HOST-CORE, STATE-CORE-HELD, STATE-CORE-RUNNING, STATE-CORE-STOPPED
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "snapshot", serde(bound = ""))]
// TRLC-LINKS: REQ-SIM-006, REQ-SIM-016, REQ-SIM-030
pub struct HostChip<C: ArmCore> {
    pub chip: Lpc4350,
    pub mem: HostMem,
    pub emmc: Option<Emmc>,
    pub m4: C,
    pub m0: C,
    t4: Ps,
    t0: Ps,
    s4: CoreState,
    s0: CoreState,
    irq4: u64,
    irq0: u32,
    /// ADC0 channel inputs in mV (expression pedals, spec 10 §3.1).
    pub adc_mv: [u32; 8],
    pub faults: Vec<(Ps, Master, u32)>,
    /// The last LCD frame the controller sent to the panel (spec 07 §1), and the count.
    pub lcd_last: Option<lpc43xx::lcd::LcdFrame>,
    pub lcd_frames: u64,
    /// eMMC data blocks written since power-on.
    pub emmc_blocks_written: u64,
    pub emmc_faults: EmmcFaults,
    /// SSP burst mode: run the DSP side over a whole DMA descriptor of link frames at once
    /// instead of one synchronous call per frame (faster; the DSP then runs ahead of the board
    /// by up to one descriptor, see docs/open-questions.md, board). Off by default: exactness is
    /// shown for DMA-fed DSP slaves, not yet for slaves whose transmit data a core ISR writes
    /// word by word.
    pub ssp_burst: bool,
    /// Idle fast-forward (default on): with both cores asleep, report the next chip event or
    /// core wake-up as the host's next event, so the board can skip time.
    pub idle_ff: bool,
    /// Poll-loop fast-forward (default on) and the core cycles it skipped.
    pub poll_ff: bool,
    pub polls_skipped: u64,
    pub polls_seen: u64,
    /// Bursts installed and bursts the firmware broke (per SSP).
    pub ssp_bursts: [u64; 2],
    pub ssp_burst_breaks: [u64; 2],
    /// Internal clock/shadow/grid/diagnostics caches.
    caches: HostCaches,
    /// Serial NOR flash on SPIFI (an own resident loader; an on-board SPIFI NOR is
    /// UNVERIFIED, spec 02 §4.2).
    pub spifi: Option<devices::spi_nor::SpiNor>,
    /// Boot through the boot ROM HLE (from SPIFI) at the first run, instead of the loader HLE.
    pub rom_boot_pending: bool,
    pub boot_outcome: Option<String>,
    /// Semihosting output (SYS_WRITEC/WRITE0/WRITE) not yet taken.
    pub semihost_out: Vec<u8>,
    /// Exit code from SYS_EXIT / SYS_EXIT_EXTENDED, or 128 + imm for another BKPT when
    /// `exit_on_bkpt` is set.
    pub exit_code: Option<i32>,
    pub exit_on_bkpt: bool,
    /// While both cores run they alternate on this fixed time grid (default [`CORE_LAG`];
    /// `--exact` uses 100 ns): one core is at most this far ahead of the other.
    #[cfg_attr(feature = "snapshot", serde(default = "core_lag"))]
    pub interleave: Ps,
    /// Pins whose drive changes are attributed to the register write that caused them
    /// ([`Self::pin_drivers`]); set by the run, not saved.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pub traced_pins: Vec<pins::PinId>,
    /// Drive changes of the traced pins since power-on: (time, pin, drive, master, instruction
    /// address of the write; master/address `None` when no core write at that time caused it),
    /// at most [`PIN_DRIVERS_MAX`]. Saved in snapshots, so the identity-device transactions
    /// kept there keep their sites.
    pub pin_drivers: Vec<PinDriver>,
    /// Executions of the addresses a run counts (`ArmCore::take_pc_counts`), for the run to
    /// take. Observation only. Run-time only (not saved).
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pub pc_hits: Vec<PcHit>,
    /// Times of the M4's resets so far: each begins a start of the chip ([`PcHit::start`]).
    /// Run-time only (not saved).
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pub m4_resets: Vec<Ps>,
    /// The accesses that go wrong ([`HostModel::bad_accesses`]), with their counts.
    bad: Vec<BadSpot>,
    /// Resets, loader, clocks and lockup ([`HostChip::set_model`]).
    model: HostModel,
    /// Events and recorded accesses, for the run to take.
    pub log: HostLog,
    /// Host image given in place of the card's records, for a start after a reset.
    given: Option<std::sync::Arc<LoadImage>>,
    restart: restart::Progress,
    /// Machine states recorded ([`HostModel::dump_starts`]): (time, text), for the run to take.
    pub dumps: Vec<(Ps, String)>,
    /// The loader model from the next start on (a script's `loader KEYS`).
    next_loader: Option<Box<crate::hostmodel::LoaderModel>>,
    /// KEYS of the script line that set `next_loader`, and of the one that set the loader model
    /// in force. No part of the state: a snapshot from after such a line cannot be resumed.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    script_keys: (Option<String>, Option<String>),
    /// States of the board at a start ([`HostModel::state_starts`]), for the run to take.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pub states: Vec<StartState>,
}

/// The state of the board before the first instruction of a start.
#[derive(Clone, Debug)]
pub struct StartState {
    pub at: Ps,
    /// 1 for the first start.
    pub start: u32,
    /// KEYS of the script line `loader KEYS` whose loader made this start; None: the run's own.
    pub loader: Option<String>,
    pub text: Result<String, String>,
}

/// One drive change of a traced pin (see [`HostChip::pin_drivers`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct PinDriver {
    pub at: Ps,
    pub pin: pins::PinId,
    pub drive: Option<bool>,
    pub by: Option<(Master, u32)>,
}

impl<C: ArmCore> HostChip<C> {
    // TRLC-LINKS: REQ-SIM-016
    /// A host controller with its two cores, no eMMC (set `emmc`) and `sdram_bytes` of SDRAM.
    pub fn new(chip: Lpc4350, (m4, m0): (C, C), sdram_bytes: usize) -> Self {
        Self::wired(HostChip {
            chip,
            mem: HostMem::new(sdram_bytes),
            emmc: None,
            m4,
            m0,
            t4: 0,
            t0: 0,
            s4: CoreState::Held,
            s0: CoreState::Held,
            irq4: 0,
            irq0: 0,
            adc_mv: [0; 8],
            faults: Vec::new(),
            lcd_last: None,
            lcd_frames: 0,
            emmc_blocks_written: 0,
            emmc_faults: EmmcFaults::default(),
            caches: HostCaches::default(),
            ssp_burst: false,
            idle_ff: true,
            poll_ff: true,
            polls_skipped: 0,
            interleave: CORE_LAG,
            traced_pins: Vec::new(),
            pin_drivers: Vec::new(),
            pc_hits: Vec::new(),
            m4_resets: Vec::new(),
            bad: Vec::new(),
            model: HostModel::default(),
            log: HostLog::default(),
            given: None,
            restart: restart::Progress::default(),
            dumps: Vec::new(),
            next_loader: None,
            script_keys: (None, None),
            states: Vec::new(),
            polls_seen: 0,
            ssp_bursts: [0; 2],
            ssp_burst_breaks: [0; 2],
            spifi: None,
            rom_boot_pending: false,
            boot_outcome: None,
            semihost_out: Vec::new(),
            exit_code: None,
            exit_on_bkpt: false,
        })
    }

    // TRLC-LINKS: REQ-SIM-016
    /// Board wiring of a new host: console UARTs without pad checks, cores halting on BKPT and
    /// detecting poll loops.
    fn wired(mut self) -> Self {
        // The netlist connects USART2 (console) and USART3 (link control) at peripheral level:
        // spec 02 §8.8 maps no pins for them, so their frames pass without a pad check.
        // USART0 and UART1 have spec pins and need them muxed (UM10503 Table 188).
        self.chip.p.uart_pin_check[2] = false;
        self.chip.p.uart_pin_check[3] = false;
        for core in [&mut self.m4, &mut self.m0] {
            core.set_halt_on_bkpt(true);
            core.set_poll_detect(true);
        }
        self
    }

    // TRLC-LINKS: REQ-SIM-017
    /// The USB0 device port (spec 08: the unit's USB device, run by the M0) for a USB host model
    /// such as the usbip exporter. Interrupt lines are updated after the call.
    pub fn with_usb0<R>(
        &mut self,
        f: impl FnOnce(&mut dyn sim_core::usb::UsbDevicePort) -> R,
    ) -> R {
        let p = &mut self.chip.p;
        let clocks = lpc43xx::chip::ChipUsbClocks {
            clocks: &p.clocks,
            creg: &p.creg,
            scu: &p.scu,
        };
        let mut port = lpc43xx::usb::UsbPortRef {
            ctrl: &mut p.usb[0],
            mem: &mut self.mem,
            clocks: &clocks,
        };
        let r = f(&mut port);
        // the controller was changed behind the chip's per-block caches
        self.chip.invalidate();
        self.sync_irqs();
        r
    }

    // TRLC-LINKS: REQ-SIM-045
    /// The last LCD frame as 0x00RRGGBB pixels (24-bit panel wired LCDVD 1:1, spec 02 §8.5)
    /// with its width and height.
    pub fn screen(&self) -> Option<(u32, u32, Vec<u32>)> {
        let f = self.lcd_last.as_ref()?;
        Some((f.timing.width, f.timing.height, f.to_rgb888()))
    }

    // TRLC-LINKS: REQ-SIM-021
    fn now_(&self) -> Ps {
        let mut t = self.chip.now().max(self.t4.min(self.t0));
        if self.s4 != CoreState::Running && self.s0 != CoreState::Running {
            t = t.max(self.t4.max(self.t0));
        }
        t
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Spec 02 §4.2 resident loader, high level: clocks per spec 02 §3 (PLL1 204 MHz, the base
    /// clocks of the table), sections copied, M4 started at the entry with the M0 held. The
    /// register writes are those a loader performs (UM10503 §12.2.1 sequence).
    pub fn load_resident(&mut self, img: &LoadImage, sp: u32) -> Result<(), String> {
        for (addr, v, wait_us) in restart::clock_writes(restart::SPEC_PLL1)
            .into_iter()
            .chain([restart::HOLD_M0])
        {
            let mut ext = lpc43xx::chip::NoExt;
            let now = self.chip.now();
            self.chip
                .write(&Access::m4(now), (addr, 4, v), (&mut ext, &mut self.mem));
            self.chip
                .run_until(now + wait_us * PS_PER_US, &mut ext, &mut self.mem);
        }
        let t = self.chip.now();
        self.t4 = t;
        self.t0 = t;
        for s in &img.segments {
            if !self.mem.write_bytes(s.addr, &s.data) {
                return Err(format!(
                    "section at {:#010x} ({:#x} bytes) is not RAM",
                    s.addr,
                    s.data.len()
                ));
            }
            self.m4.invalidate_code(s.addr, s.data.len() as u32);
            self.m0.invalidate_code(s.addr, s.data.len() as u32);
        }
        let _ = self.chip.take_resets();
        self.m4.start(img.entry | 1, sp);
        self.s4 = CoreState::Running;
        self.s0 = CoreState::Held;
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-048
    /// Arm semihosting (Semihosting for AArch32 and AArch64, v2.0: BKPT 0xAB on M-profile,
    /// operation in r0, parameter in r1, result in r0). Returns false if the BKPT at `pc` is
    /// not a semihosting call.
    fn semihost(&mut self, m4: bool, pc: u32) -> bool {
        let shadow = if m4 {
            self.chip.m4_memmap()
        } else {
            self.chip.m0app_memmap()
        };
        let a = if pc < 0x1000_0000 { shadow + pc } else { pc };
        if self.halfword_at(a) != Some(0xBEAB) {
            return false;
        }
        let core = self.core_mut(m4);
        let (op, arg) = (core.reg(0), core.reg(1));
        let ret = self.semihost_op(op, arg);
        let core = self.core_mut(m4);
        core.set_reg(0, ret);
        core.set_reg(15, (pc & !1) + 2);
        true
    }

    // TRLC-LINKS: REQ-SIM-048
    /// The instruction halfword at `a` (host memory, or SPIFI flash for code running in place).
    fn halfword_at(&mut self, a: u32) -> Option<u16> {
        let mut h = [0u8; 2];
        let ok = if spifi_window(a) {
            // code running in place from the SPIFI flash (window offset = flash address)
            let f = self.spifi.as_mut()?;
            let base = if a >= 0x8000_0000 {
                0x8000_0000
            } else {
                0x1400_0000
            };
            f.store().read(((a & !1) - base) as u64, &mut h);
            true
        } else {
            self.mem.read_bytes(a & !1, &mut h)
        };
        ok.then(|| u16::from_le_bytes(h))
    }

    // TRLC-LINKS: REQ-SIM-048
    /// One semihosting operation; its result for r0.
    fn semihost_op(&mut self, op: u32, arg: u32) -> u32 {
        match op {
            0x03 => self.semihost_writec(arg),
            0x04 => self.semihost_write0(arg),
            0x05 => return self.semihost_write(arg),
            0x18 | 0x20 => self.semihost_exit(op, arg),
            _ => return u32::MAX, // unsupported operation: -1
        }
        0
    }

    // TRLC-LINKS: REQ-SIM-048
    /// SYS_WRITEC: r1 points to the character.
    fn semihost_writec(&mut self, arg: u32) {
        let mut b = [0u8];
        if self.mem.read_bytes(arg, &mut b) {
            self.semihost_out.push(b[0]);
        }
    }

    // TRLC-LINKS: REQ-SIM-048
    /// SYS_EXIT (r1 = reason; ADP_Stopped_ApplicationExit 0x20026 = success) and
    /// SYS_EXIT_EXTENDED (r1 -> {reason, subcode}).
    fn semihost_exit(&mut self, op: u32, arg: u32) {
        let (reason, code) = if op == 0x18 {
            (arg, 0)
        } else {
            (self.rd32(arg), self.rd32(arg + 4) as i32)
        };
        self.exit_code = Some(if reason == 0x20026 { code } else { 1 });
    }

    // TRLC-LINKS: REQ-SIM-048
    /// A word of host memory for semihosting parameters (0 where nothing is mapped).
    fn rd32(&mut self, a: u32) -> u32 {
        self.mem.read32(a).unwrap_or(0)
    }

    // TRLC-LINKS: REQ-SIM-048
    /// SYS_WRITE0: zero-terminated string (at most 64 KiB).
    fn semihost_write0(&mut self, arg: u32) {
        let mut a = arg;
        let mut b = [0u8];
        while self.mem.read_bytes(a, &mut b) && b[0] != 0 && a < arg + 65536 {
            self.semihost_out.push(b[0]);
            a += 1;
        }
    }

    // TRLC-LINKS: REQ-SIM-048
    /// SYS_WRITE: {handle, buffer, length}; returns the bytes not written.
    fn semihost_write(&mut self, arg: u32) -> u32 {
        let (buf, len) = (self.rd32(arg + 4), self.rd32(arg + 8));
        let mut v = vec![0u8; len.min(1 << 20) as usize];
        if self.mem.read_bytes(buf, &mut v) {
            self.semihost_out.extend_from_slice(&v);
            0
        } else {
            len
        }
    }

    // ENGMODEL-LINKS: TR-CORE-RESET-RESUME, EVT-RUN, EVT-SYSRESETREQ
    // TRLC-LINKS: REQ-SIM-039
    /// The system reset a core requested (AIRCR.SYSRESETREQ or the RGU's CORE_RST), performed
    /// when a debugger lets the core go: the RGU's CORE_RST resets the chip's blocks
    /// (UM10503 Table 166), both cores reset and stay held, and the boot ROM runs at the next
    /// step, as after any system reset (the M4 starts in the boot ROM), and starts the M4 from
    /// its boot media.
    fn system_reset(&mut self) {
        const RESET_CTRL0: u32 = 0x4005_3100;
        // the cores' register reset reads the vector tables mapped before the chip reset (the
        // boot ROM's own is not public); the boot ROM then sets the M4's stack and entry
        let maps = (self.chip.m4_memmap(), self.chip.m0app_memmap());
        let now = self.chip.now();
        let mut ext = lpc43xx::chip::NoExt;
        self.chip.write(
            &Access::m4(now),
            (RESET_CTRL0, 4, 1),
            (&mut ext, &mut self.mem),
        );
        let _ = self.chip.take_resets();
        let mut fake = Vec::new();
        let mut bus = ResetBus {
            mem: &mut self.mem,
            shadow: maps.0,
            faults: &mut fake,
        };
        self.m4.reset(&mut bus);
        bus.shadow = maps.1;
        self.m0.reset(&mut bus);
        self.m4_resets.push(now);
        self.s4 = CoreState::Held;
        self.s0 = CoreState::Held;
        self.rom_boot_pending = true;
    }

    // ENGMODEL-LINKS: TR-CORE-START, EVT-CORE-RELEASE
    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// Power-on through the boot ROM (UM10503 ch. 5, HLE in lpc43xx): straps select SPIFI
    /// (BOOT3..0 = P2_9, P2_8, P1_2, P1_1 = 0001, Table 16), the ROM loads from the SPIFI flash.
    fn rom_boot(&mut self, io: &mut Io<'_>) {
        let now = self.chip.now();
        for (pin, high) in [
            ("P1_1", true),
            ("P1_2", false),
            ("P2_8", false),
            ("P2_9", false),
        ] {
            if let Some(id) = pins::pin(pin) {
                self.chip.set_pin_input(now, id, Some(high));
            }
        }
        let mut ext = HostExt {
            emmc: self.emmc.as_mut(),
            faults: &mut self.emmc_faults,
            emmc_writes: &mut self.emmc_blocks_written,
            log: &mut self.log,
            spifi: self.spifi.as_mut(),
            io,
            ssp: 0,
            adc_mv: &self.adc_mv,
        };
        let r = self.chip.boot_rom_hle((now, 0), &mut ext, &mut self.mem);
        self.boot_outcome = Some(format!("{r:?}").chars().take(300).collect());
        if let lpc43xx::bootrom::BootOutcome::Run { sp, pc, .. } = r {
            self.m4.start(pc | 1, sp);
            self.s4 = CoreState::Running;
            self.s0 = CoreState::Held;
            self.t4 = self.chip.now();
            self.t0 = self.t4;
        }
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-013
    /// Install SSP replay bursts (see `ssp_burst`).
    fn ssp_bursts(&mut self, io: &mut Io<'_>) {
        for n in 0..2usize {
            self.note_burst_breaks(n, io);
            if self.chip.ssp_burst_active(n) {
                continue;
            }
            let Some(b) = self.chip.ssp_burst_preview(n, &mut self.mem, 512) else {
                continue;
            };
            if !b.ssel_per_frame && b.tx.len() >= 2 {
                self.install_burst(n, &b, io);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-013
    /// Count and report the bursts of SSP `n` the firmware broke.
    fn note_burst_breaks(&mut self, n: usize, io: &mut Io<'_>) {
        let breaks = self.chip.take_ssp_burst_breaks(n);
        self.ssp_burst_breaks[n] += breaks.len() as u64;
        for (at, used) in breaks {
            io.note(
                at,
                format!("SSP{n} burst broken after {used} words: the DSP saw predicted words"),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-013
    /// Exchange the frames of the first descriptor of burst `b` with the peer on SSP `n` (as a
    /// block, or frame by frame for a peer without block support) and commit them.
    fn install_burst(&mut self, n: usize, b: &lpc43xx::ssp::SspBurst, io: &mut Io<'_>) {
        let end = b
            .descriptor_starts
            .first()
            .copied()
            .filter(|&e| e > 0)
            .unwrap_or(b.tx.len());
        let tx: Vec<u16> = b.tx[..end].to_vec();
        let frames: Vec<(Ps, u32)> = (0..tx.len())
            .map(|k| (b.first_at + (k as Ps + 1) * b.frame_ps, tx[k] as u32))
            .collect();
        let req = Request::SpiBlock {
            frames,
            bits: b.bits,
            mode: b.mode,
        };
        let rx = match io.call(ssp_port(n as u8), b.first_at, &req) {
            Response::Words(w) => w.iter().map(|&x| x as u16).collect(),
            // a peer without block support: one exchange per frame
            _ => burst_frame_by_frame((n, b), &tx, io),
        };
        self.chip.ssp_burst_commit(n, tx, rx);
        self.ssp_bursts[n] += 1;
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Idle state of a core for fast-forward: None = it may execute now; Some(None) = it does
    /// nothing until an interrupt, event or reset; Some(Some(t)) = it wakes on its own at t.
    fn idle_until(&self, m4: bool) -> Option<Option<Ps>> {
        let (s, core, t) = if m4 {
            (self.s4, &self.m4, self.t4)
        } else {
            (self.s0, &self.m0, self.t0)
        };
        if s != CoreState::Running || !self.clocked(m4) {
            return Some(None);
        }
        let w = core.idle_wake()?;
        let clock = self.caches.clock_cache.1;
        Some(w.map(|c| t + clock.cycles_to_ps(c.saturating_sub(core.cycles()))))
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Both cores idle: the time the host next has something to do (chip event or a core's
    /// own wake-up), or None.
    fn idle_next(&self) -> Option<Option<Ps>> {
        let a = self.idle_until(true)?;
        let b = self.idle_until(false)?;
        let mut t = self.next_due();
        for w in [a, b].into_iter().flatten() {
            t = Some(t.map_or(w, |x| x.min(w)));
        }
        Some(t)
    }

    // TRLC-LINKS: REQ-SIM-016
    /// Release M0APP from reset using the vector table at M0APPMEMMAP.
    fn release_m0(&mut self) {
        self.s0 = CoreState::Running;
        self.t0 = self.t0.max(self.t4);
        let mut fake = Vec::new();
        let mut bus = ResetBus {
            mem: &mut self.mem,
            shadow: self.chip.m0app_memmap(),
            faults: &mut fake,
        };
        self.m0.reset(&mut bus);
        if !self.clocked(false) {
            let t = "m0 out of reset with CLK_M4_M0APP off: it does not execute";
            self.log.event(self.t0, t);
        }
    }

    // ENGMODEL-LINKS: TR-CORE-START, TR-CORE-HOLD, TR-CORE-HOLD-STOPPED, TR-CORE-RESET-REQUEST
    // ENGMODEL-LINKS: EVT-CORE-RELEASE, EVT-CORE-RESET-ASSERT, EVT-SYSRESETREQ
    // TRLC-LINKS: REQ-SIM-016
    fn apply_resets(&mut self) {
        let resets = self.chip.take_resets();
        if self.model.reset.is_some() && self.restart_after(&resets) {
            return;
        }
        for r in resets {
            match r.output {
                out::M0APP if r.active => self.s0 = CoreState::Held,
                out::M0APP => self.release_m0(),
                out::CORE | out::M4 if r.active => {
                    // A reset of the M4 core: the boot ROM would run (not public).
                    self.s4 = CoreState::Stopped(CoreStop::ResetRequested);
                    self.stop_boot();
                }
                _ => {}
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-016
    fn sync_irqs(&mut self) {
        self.mem.dma_shadow = self.chip.m4_memmap();
        let (l4, l0) = self.chip.irqs();
        for n in changed_lines(l4 ^ self.irq4, 64) {
            self.m4.set_irq(n, l4 >> n & 1 != 0);
        }
        self.irq4 = l4;
        for n in changed_lines((l0 ^ self.irq0) as u64, 32) {
            self.m0.set_irq(n, l0 >> n & 1 != 0);
        }
        self.irq0 = l0;
    }

    // TRLC-LINKS: REQ-SIM-017
    fn emit(&mut self, io: &mut Io<'_>) {
        self.take_dma_accesses();
        for f in self.chip.take_lcd_frames() {
            self.lcd_frames += 1;
            self.lcd_last = Some(f);
        }
        for c in self.chip.take_pin_changes() {
            self.trace_pin_driver(&c);
            io.drive(pin_port(c.pin), c.at, c.drive);
        }
        self.mem.pin_reg_writes.clear();
        for n in 0..4 {
            for ch in self.chip.take_uart_tx(n) {
                // the receiver has the character after its last stop bit (`at` is the start)
                io.send(
                    uart_port(n),
                    crate::parts::uart_char_end(&ch),
                    Signal::Uart(ch),
                );
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-017
    /// A drive change of a traced pin, with the core register write at the same time that
    /// caused it (see `pin_drivers`).
    fn trace_pin_driver(&mut self, c: &lpc43xx::gpio::PinChange) {
        if !self.traced_pins.contains(&c.pin) || self.pin_drivers.len() >= PIN_DRIVERS_MAX {
            return;
        }
        let by = self
            .mem
            .pin_reg_writes
            .iter()
            .rev()
            .find(|w| w.0 == c.at)
            .map(|w| (w.1, w.2));
        self.pin_drivers.push(PinDriver {
            at: c.at,
            pin: c.pin,
            drive: c.drive,
            by,
        });
    }

    // TRLC-LINKS: REQ-SIM-012
    /// BASE_M4_CLK (both cores run from it), recomputed only when the clock registers change.
    fn core_clock(&mut self) -> Clock {
        let g = self.chip.p.clocks.generation();
        if self.caches.clock_cache.0 != g || self.caches.clock_cache.1.hz == 0 {
            let hz = self
                .chip
                .p
                .clocks
                .base_hz(Base::M4)
                .unwrap_or(lpc43xx::clocks::IRC_HZ)
                .max(1);
            self.caches.clock_cache = (g, Clock::new(hz));
        }
        self.caches.clock_cache.1
    }

    // TRLC-LINKS: REQ-SIM-016
    /// Drain counted PC hits from one core into `self.pc_hits`.
    fn collect_pc_hits(&mut self, m4: bool, grid: crate::core::CoreGrid, clock: &Clock) {
        let hits = self.core_mut(m4).take_pc_counts();
        let start = self.m4_resets.len();
        for (pc, cyc) in hits {
            self.pc_hits.push(PcHit {
                at: grid.time(clock, cyc),
                m4,
                addr: pc,
                start,
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-038
    // ENGMODEL-LINKS: TR-CORE-DEBUG-STOP, TR-CORE-RESET-REQUEST, EVT-DEBUG-STOP, EVT-SYSRESETREQ
    // TRLC-LINKS: REQ-SIM-006, REQ-SIM-016
    /// Run one core from its local time for up to `limit`.
    /// True if the core accessed the chip during the slice.
    fn run_core(&mut self, m4: bool, limit: Ps, io: &mut Io<'_>) -> bool {
        let clock = self.core_clock();
        let shadow = self.shadow_of(m4);
        let t = self.core_time(m4);
        self.invalidate_dma_code();
        self.follow_shadow(m4, shadow);
        let k = core_index(m4);
        let cyc0 = self.core(m4).cycles();
        let t = self.caches.grid[k].align(&clock, cyc0, t);
        self.set_core_time(m4, t);
        let grid = self.caches.grid[k];
        let s = Slice {
            m4,
            t,
            cyc0,
            clock,
            shadow,
            grid: Some(grid),
            limit,
        };
        let budget = grid.cycle_at(&clock, limit).saturating_sub(cyc0).max(1);
        let (used, (why, hung), sev, reset_req, touched) =
            self.with_core_bus(&s, io, |core, bus| {
                let (used, why) = core.step(bus, budget);
                let why = if bus.hung { CoreStop::Yield } else { why };
                (used, (why, bus.hung), bus.sev, bus.reset_req, bus.touched)
            });
        self.caches.cycles += used;
        self.collect_pc_hits(m4, grid, &clock);
        let mut t_new = s.at_cycles(self.core(m4).cycles());
        if why == CoreStop::Polling {
            self.polls_seen += 1;
            if self.poll_ff {
                t_new = self.skip_polls(&s, t_new);
            }
        }
        self.set_core_time(m4, t_new);
        if sev {
            // TXEV of one core is the other core's event input (spec 02 §6).
            self.core_mut(!m4).event_in();
        }
        if hung {
            self.set_state(m4, CoreState::Hung);
        }
        self.after_step(m4, why, reset_req);
        touched
    }

    // TRLC-LINKS: REQ-SIM-016
    /// Code written by DMA (SD/MMC, GPDMA, USB) is seen by both cores, also through their 0x0
    /// shadows.
    fn invalidate_dma_code(&mut self) {
        if self.mem.dma_dirty.is_empty() {
            return;
        }
        let s = [self.chip.m4_memmap(), self.chip.m0app_memmap()];
        for (a, l) in std::mem::take(&mut self.mem.dma_dirty) {
            for (core, sh) in [(&mut self.m4, s[0]), (&mut self.m0, s[1])] {
                invalidate_with_shadow(core, (a, l), sh);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-016
    /// A memmap change flushes the core's cached code of the 0x0 shadow.
    fn follow_shadow(&mut self, m4: bool, shadow: u32) {
        let k = core_index(m4);
        if self.caches.code_shadow[k] != shadow {
            self.caches.code_shadow[k] = shadow;
            self.core_mut(m4).invalidate_code(0, 0x1000_0000);
        }
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Poll-loop fast-forward: the core spins on a register whose value cannot change before
    /// the next chip event (lpc43xx `read_is_pure`); skip whole iterations, but not past the
    /// other core's time while it runs (it could write the register). The core's new time.
    fn skip_polls(&mut self, s: &Slice, t_new: Ps) -> Ps {
        let Some((a, sz)) = self.core(s.m4).poll_read() else {
            return t_new;
        };
        let is_logged = self.log.ranges.iter().any(|&r| touches(r, (a, 4)));
        if is_logged || self.bad.iter().any(|b| b.what.touches(a, 4)) {
            return t_new; // each access counts
        }
        let until = self.poll_horizon(s.m4, s.limit);
        if !(peripheral(a) && self.chip.read_is_pure(a, sz) && until > t_new) {
            return t_new;
        }
        let c = s.grid.unwrap_or_default().cycle_at(&s.clock, until);
        let sk = self.core_mut(s.m4).skip_poll(c);
        self.caches.cycles += sk;
        self.polls_skipped += sk;
        s.at_cycles(self.core(s.m4).cycles())
    }

    // TRLC-LINKS: REQ-SIM-021
    /// How far a polling core may skip: the slice limit, the chip's next event as it is now
    /// (the slice may have scheduled one) and the other core's time while that one runs.
    fn poll_horizon(&self, m4: bool, limit: Ps) -> Ps {
        let other_running = self.state(!m4) == CoreState::Running && self.idle_until(!m4).is_none();
        let until = limit.min(self.chip.next_event().unwrap_or(Ps::MAX));
        if other_running {
            until.min(self.core_time(!m4))
        } else {
            until
        }
    }

    // ENGMODEL-LINKS: TR-CORE-DEBUG-STOP, TR-CORE-RESET-REQUEST, EVT-DEBUG-STOP, EVT-SYSRESETREQ
    // TRLC-LINKS: REQ-SIM-038
    /// The core's state after a slice that ended for `why`.
    fn after_step(&mut self, m4: bool, why: CoreStop, reset_req: bool) {
        let handled = match why {
            CoreStop::Breakpoint(pc) => self.semihost_stop(m4, why, pc),
            _ => false,
        };
        if handled || self.model_stop(m4, why, reset_req) {
            return;
        }
        if let Some(s) = stop_state(why, reset_req) {
            self.set_state(m4, s);
        }
    }

    // TRLC-LINKS: REQ-SIM-048
    /// A BKPT at `pc`: true when it was a semihosting call (handled; the core stops only once
    /// the program exited).
    fn semihost_stop(&mut self, m4: bool, why: CoreStop, pc: u32) -> bool {
        if !self.semihost(m4, pc) {
            self.exit_on_breakpoint(pc);
            return false;
        }
        if self.exit_code.is_some() {
            self.set_state(m4, CoreState::Stopped(why));
        }
        true
    }

    /// With `exit_on_bkpt`, a (non-semihosting) BKPT ends the run with 128 + its immediate.
    fn exit_on_breakpoint(&mut self, pc: u32) {
        if self.exit_on_bkpt {
            let mut h = [0u8; 2];
            self.mem.read_bytes(pc & !1, &mut h);
            self.exit_code = Some(128 + h[0] as i32);
        }
    }

    // TRLC-LINKS: REQ-SIM-006, REQ-SIM-016
    /// Run `f` on a core with its view of the system (`HostBus`) for the slice `s`.
    fn with_core_bus<R>(
        &mut self,
        s: &Slice,
        io: &mut Io<'_>,
        f: impl FnOnce(&mut C, &mut HostBus<'_, '_, '_, '_>) -> R,
    ) -> R {
        let mut ext = HostExt {
            emmc: self.emmc.as_mut(),
            faults: &mut self.emmc_faults,
            emmc_writes: &mut self.emmc_blocks_written,
            log: &mut self.log,
            spifi: self.spifi.as_mut(),
            io,
            ssp: 0,
            adc_mv: &self.adc_mv,
        };
        let mut bus = HostBus {
            chip: &mut self.chip,
            mem: &mut self.mem,
            ext: &mut ext,
            master: if s.m4 { Master::M4 } else { Master::M0App },
            base_ps: s.t,
            base_cycle: s.cyc0,
            grid_off: s.grid.map(|g| g.offset()),
            clock: s.clock,
            shadow: s.shadow,
            yield_req: false,
            limit: s.limit,
            irqs: (self.irq4, self.irq0),
            sev: false,
            reset_req: false,
            faults: &mut self.faults,
            touched: false,
            unclocked: self.model.unclocked,
            bad: &mut self.bad,
            restarts: self.model.reset.is_some(),
            hung: false,
        };
        let core = if s.m4 { &mut self.m4 } else { &mut self.m0 };
        f(core, &mut bus)
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Drive the eMMC as the SD/MMC controller does, through the same glue (block-write count,
    /// injected faults, power cut, command trace and write log): for tests and tools that
    /// exercise the card without firmware. None without an eMMC.
    pub fn with_sd_card<R>(
        &mut self,
        io: &mut Io<'_>,
        f: impl FnOnce(&mut dyn SdCard) -> R,
    ) -> Option<R> {
        let mut ext = HostExt {
            emmc: self.emmc.as_mut(),
            faults: &mut self.emmc_faults,
            emmc_writes: &mut self.emmc_blocks_written,
            log: &mut self.log,
            spifi: self.spifi.as_mut(),
            io,
            ssp: 0,
            adc_mv: &self.adc_mv,
        };
        ext.sd_card().map(f)
    }

    // TRLC-LINKS: REQ-SIM-016
    /// Bring the chip's peripherals to `t`.
    fn advance_chip(&mut self, t: Ps, io: &mut Io<'_>) {
        let mut ext = HostExt {
            emmc: self.emmc.as_mut(),
            faults: &mut self.emmc_faults,
            emmc_writes: &mut self.emmc_blocks_written,
            log: &mut self.log,
            spifi: self.spifi.as_mut(),
            io,
            ssp: 0,
            adc_mv: &self.adc_mv,
        };
        self.chip.run_until(t, &mut ext, &mut self.mem);
    }

    // TRLC-LINKS: REQ-SIM-016
    fn core(&self, m4: bool) -> &C {
        if m4 {
            &self.m4
        } else {
            &self.m0
        }
    }
    // TRLC-LINKS: REQ-SIM-016
    fn core_mut(&mut self, m4: bool) -> &mut C {
        if m4 {
            &mut self.m4
        } else {
            &mut self.m0
        }
    }
    // TRLC-LINKS: REQ-SIM-016
    /// A core's local time.
    fn core_time(&self, m4: bool) -> Ps {
        if m4 {
            self.t4
        } else {
            self.t0
        }
    }
    // TRLC-LINKS: REQ-SIM-016
    fn set_core_time(&mut self, m4: bool, t: Ps) {
        if m4 {
            self.t4 = t;
        } else {
            self.t0 = t;
        }
    }
    // TRLC-LINKS: REQ-SIM-016
    fn state(&self, m4: bool) -> CoreState {
        if m4 {
            self.s4
        } else {
            self.s0
        }
    }
    // TRLC-LINKS: REQ-SIM-016
    fn set_state(&mut self, m4: bool, s: CoreState) {
        if m4 {
            self.s4 = s;
        } else {
            self.s0 = s;
        }
    }
    // TRLC-LINKS: REQ-SIM-016
    /// The memory shown at 0x0 to a core (M4MEMMAP or M0APPMEMMAP).
    fn shadow_of(&self, m4: bool) -> u32 {
        if m4 {
            self.chip.m4_memmap()
        } else {
            self.chip.m0app_memmap()
        }
    }
    // TRLC-LINKS: REQ-SIM-021
    /// The core runs and is not asleep.
    fn core_runs(&self, m4: bool) -> bool {
        self.state(m4) == CoreState::Running && !self.core(m4).sleeping() && self.clocked(m4)
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-016
    /// The M0 stands still while its branch clock is off and goes on where it was.
    fn clocked(&self, m4: bool) -> bool {
        m4 || self.chip.m0_clocked()
    }

    // TRLC-LINKS: REQ-SIM-006, REQ-SIM-021
    /// One step of the host's turn up to `until`: peripherals only while both cores idle,
    /// else the core that is behind; false when the turn is over.
    fn run_step(&mut self, until: Ps, io: &mut Io<'_>) -> bool {
        self.card_line();
        self.apply_resets();
        self.end_hangs();
        if self.boot_due() {
            self.boot_step(io);
            return true;
        }
        if self.restart.state_due {
            self.record_start(io);
        }
        let runs = (self.core_runs(true), self.core_runs(false));
        let next = self.chip.next_event();
        let chip_next = self.due_with(next).map_or(until, |t| t.min(until));
        if runs == (false, false) {
            return self.idle_step((chip_next, next), until, io);
        }
        self.cores_step(runs, (chip_next, next, until), io)
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Bring the chip to `t` after a step that did not touch it: `next` is its next event
    /// from before the step (still current), so with nothing due by `t` only its time moves.
    /// True if only its time moved, so that it gave out nothing either.
    fn advance_untouched(&mut self, t: Ps, next: Option<Ps>, io: &mut Io<'_>) -> bool {
        let idle = self.chip.run_idle_until(t, next);
        if !idle {
            self.advance_chip(t, io);
        }
        idle
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Both idle: peripheral time only, up to the next chip event.
    fn idle_step(
        &mut self,
        (chip_next, next): (Ps, Option<Ps>),
        until: Ps,
        io: &mut Io<'_>,
    ) -> bool {
        let t = chip_next.max(self.now_()).min(until);
        let t = if t <= self.now_() { until } else { t };
        let idle = self.advance_untouched(t, next, io);
        self.t4 = self.t4.max(t);
        self.t0 = self.t0.max(t);
        self.sync_irqs();
        if !idle {
            self.emit(io);
        }
        t < until
    }

    // TRLC-LINKS: REQ-SIM-006, REQ-SIM-021
    /// Advance peripherals, sync interrupts, and emit outputs after one core slice.
    fn sync_after_core_slice(
        &mut self,
        runs: (bool, bool),
        (touched, next): (bool, Option<Ps>),
        io: &mut Io<'_>,
    ) {
        let t = self.now_();
        let idle = if touched {
            self.advance_chip(t, io);
            false
        } else {
            self.advance_untouched(t, next, io)
        };
        self.keep_up(runs);
        self.sync_irqs();
        if !idle {
            self.emit(io);
        }
    }

    // TRLC-LINKS: REQ-SIM-006, REQ-SIM-021
    /// The core that is behind runs; it may lead the other by CORE_LAG at most.
    fn cores_step(
        &mut self,
        runs: (bool, bool),
        (chip_next, next, until): (Ps, Option<Ps>, Ps),
        io: &mut Io<'_>,
    ) -> bool {
        let pick = self.behind(runs);
        if self.reached(pick, until) {
            return false;
        }
        let (m4, other_runs) = pick;
        let me = self.core_time(m4);
        if chip_next <= me && self.chip.now() < me {
            self.catch_up(me, io);
            return true;
        }
        let limit = self.slice_limit(me, other_runs, chip_next.max(me + 1).min(until));
        let touched = me < until && self.run_core(m4, limit, io);
        self.sync_after_core_slice(runs, (touched, next), io);
        self.t4.min(self.t0) < until && self.stopped().is_none()
    }

    // TRLC-LINKS: REQ-SIM-006, REQ-SIM-021
    /// Which core runs next (the M4 unless the M0 runs and is behind) and whether the other
    /// one runs too.
    fn behind(&self, (run4, run0): (bool, bool)) -> (bool, bool) {
        let m4 = run4 && (!run0 || self.t4 <= self.t0);
        (m4, if m4 { run0 } else { run4 })
    }

    // TRLC-LINKS: REQ-SIM-021
    /// The core picked to run is at `until`, and so is the other one unless it is idle.
    fn reached(&self, (m4, other_runs): (bool, bool), until: Ps) -> bool {
        self.core_time(m4) >= until && (!other_runs || self.core_time(!m4) >= until)
    }

    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-021
    /// Peripherals to `t`, then interrupt lines and outputs.
    fn catch_up(&mut self, t: Ps, io: &mut Io<'_>) {
        self.advance_chip(t, io);
        self.sync_irqs();
        self.emit(io);
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Where the running core's slice ends (`limit` = next chip event or the turn's end).
    fn slice_limit(&self, me: Ps, other_runs: bool, limit: Ps) -> Ps {
        // Both cores asleep: no lead limit; each advances in one step to the next wake-up or
        // chip event (the core skips idle cycles itself).
        if self.idle_until(true).is_some() && self.idle_until(false).is_some() {
            return match self.idle_next() {
                Some(Some(w)) => limit.min(w.max(me + 1)),
                _ => limit,
            };
        }
        if !other_runs {
            return limit;
        }
        // both cores run: the one behind runs to the next point of a fixed time grid
        // (`interleave`), so where the cores alternate does not depend on where the board ends
        // its steps
        let g = self.interleave.max(1);
        limit.min((me / g + 1) * g).max(me + 1)
    }

    // TRLC-LINKS: REQ-SIM-016
    /// A sleeping or held core keeps up with the running one.
    fn keep_up(&mut self, (run4, run0): (bool, bool)) {
        if !run0 {
            self.t0 = self.t0.max(self.t4);
        }
        if !run4 {
            self.t4 = self.t4.max(self.t0);
        }
    }

    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    pub fn stopped(&self) -> Option<(&'static str, CoreStop)> {
        match (self.s4, self.s0) {
            (CoreState::Stopped(w), _) => Some(("m4", w)),
            (_, CoreState::Stopped(w)) => Some(("m0", w)),
            _ => None,
        }
    }
}

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-013
/// The frames `tx` of burst `b` exchanged one call per frame; MISO all ones where the peer
/// gives no word.
fn burst_frame_by_frame(
    (n, b): (usize, &lpc43xx::ssp::SspBurst),
    tx: &[u16],
    io: &mut Io<'_>,
) -> Vec<u16> {
    let mut rx = Vec::with_capacity(tx.len());
    for (k, &w) in tx.iter().enumerate() {
        let at = b.first_at + (k as Ps + 1) * b.frame_ps;
        let req = Request::SpiExchange {
            mosi: w as u32,
            bits: b.bits,
            mode: b.mode,
        };
        let r = match io.call(ssp_port(n as u8), at, &req) {
            Response::Word(x) => x as u16,
            _ => ((1u32 << b.bits) - 1) as u16,
        };
        rx.push(r);
    }
    rx
}

// TRLC-LINKS: REQ-SIM-004
/// The interrupt lines (below `width`) set in the change mask `ch`.
fn changed_lines(ch: u64, width: u32) -> impl Iterator<Item = u32> {
    // the set bits from the lowest up (called after every core slice: usually none)
    let mut m = if width < 64 {
        ch & ((1u64 << width) - 1)
    } else {
        ch
    };
    std::iter::from_fn(move || {
        let n = (m != 0).then(|| m.trailing_zeros())?;
        m &= m - 1;
        Some(n)
    })
}

/// One core's slice: which core, its start time and cycle count, clock, 0x0 shadow, clock
/// grid (None for a single debug step) and where the slice ends.
struct Slice {
    m4: bool,
    t: Ps,
    cyc0: u64,
    clock: Clock,
    shadow: u32,
    grid: Option<crate::core::CoreGrid>,
    limit: Ps,
}

impl Slice {
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-016
    /// Time of core cycle `c` on the slice's grid, after the slice start.
    fn at_cycles(&self, c: u64) -> Ps {
        self.grid
            .unwrap_or_default()
            .time(&self.clock, c)
            .max(self.t + 1)
    }
}

// TRLC-LINKS: REQ-SIM-016
/// Index of a core in the per-core arrays (M4 0, M0 1).
fn core_index(m4: bool) -> usize {
    if m4 {
        0
    } else {
        1
    }
}

// TRLC-LINKS: REQ-SIM-016
/// Drop cached code of the range `(a, l)` written by DMA, also as seen through the core's 0x0
/// shadow `sh`.
fn invalidate_with_shadow<C: ArmCore>(core: &mut C, (a, l): (u32, u32), sh: u32) {
    core.invalidate_code(a, l);
    if a >= sh && a - sh < 0x1000_0000 {
        core.invalidate_code(a - sh, l);
    }
}

// TRLC-LINKS: REQ-SIM-038
/// The state a core stop leaves the core in (None: it keeps running).
fn stop_state(why: CoreStop, reset_req: bool) -> Option<CoreState> {
    match why {
        CoreStop::Breakpoint(_)
        | CoreStop::Unimplemented
        | CoreStop::Lockup
        | CoreStop::Watchpoint(_) => Some(CoreState::Stopped(why)),
        _ if reset_req => Some(CoreState::Stopped(CoreStop::ResetRequested)),
        _ => None,
    }
}

/// Host ports by name: the UARTs, SSPs, I2C0 and I2S0 (pins go by their package name).
const HOST_PORTS: [(&str, Port); 8] = [
    ("USART0", Port::new(PortKind::Uart, 0)),
    ("UART1", Port::new(PortKind::Uart, 1)),
    ("USART2", Port::new(PortKind::Uart, 2)),
    ("USART3", Port::new(PortKind::Uart, 3)),
    ("SSP0", Port::new(PortKind::Spi, 0)),
    ("SSP1", Port::new(PortKind::Spi, 1)),
    ("I2C0", Port::new(PortKind::I2c, 0)),
    ("I2S0", I2S0_PORT),
];

/// Bus for the reset vector fetch of a core (memory only).
struct ResetBus<'a> {
    mem: &'a mut HostMem,
    shadow: u32,
    faults: &'a mut Vec<(Ps, Master, u32)>,
}
impl Bus for ResetBus<'_> {
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-016
    fn read(&mut self, addr: u32, size: Size, _attr: Attr) -> ReadResult {
        let a = if addr < 0x1000_0000 {
            self.shadow.wrapping_add(addr)
        } else {
            addr
        };
        let mut b = [0u8; 4];
        let n = size.bytes() as usize;
        if self.mem.read_bytes(a, &mut b[..n]) {
            Ok((u32::from_le_bytes(b), 0))
        } else {
            self.faults.push((0, Master::M0App, a));
            Err(BusFault)
        }
    }
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-016
    fn write(&mut self, (_addr, _size, _value): (u32, Size, u32), _attr: Attr) -> WriteResult {
        Err(BusFault)
    }
}

impl<C: ArmCore> Chip for HostChip<C> {
    // TRLC-LINKS: REQ-SIM-021
    fn name(&self) -> &str {
        "host"
    }
    // TRLC-LINKS: REQ-SIM-021
    fn now(&self) -> Ps {
        self.now_()
    }

    // TRLC-LINKS: REQ-SIM-021
    fn run(&mut self, until: Ps, io: &mut Io<'_>) {
        if self.rom_boot_pending {
            self.rom_boot_pending = false;
            self.rom_boot(io);
        }
        if self.ssp_burst {
            self.ssp_bursts(io);
        }
        // a restored copy of the core has lost its hooks
        for &a in &self.model.dump_pcs {
            self.m4.add_pc_hook(a);
        }
        while self.run_step(until, io) {}
        // Peripherals (SSP frames to the DSPs above all) reach `until` in this turn, while the
        // chips after the host in the quantum order have not yet run past their times.
        if self.chip.now() < until && self.stopped().is_none() {
            self.advance_chip(until, io);
            self.sync_irqs();
            self.emit(io);
        }
    }

    // TRLC-LINKS: REQ-SIM-021
    fn max_overrun(&self) -> Ps {
        // one longest non-interruptible step of a core (`core::MAX_ATOMIC_CYCLES`)
        let c = self.caches.clock_cache.1;
        if c.hz < 1_000_000 {
            return crate::cosim::LATE_CALL_PS;
        }
        c.cycles_to_ps(crate::core::MAX_ATOMIC_CYCLES)
            .max(crate::cosim::LATE_CALL_PS)
    }
    // TRLC-LINKS: REQ-SIM-021
    fn next_event(&self) -> Option<Ps> {
        if self.rom_boot_pending {
            return Some(self.now_());
        }
        // Idle fast-forward: with both cores asleep the board may jump to the next chip event
        // or core wake-up.
        if let Some(t) = self.idle_ff.then(|| self.idle_next()).flatten() {
            return t.map(|t| t.max(self.now_()));
        }
        if self.core_runs(true) || self.core_runs(false) {
            Some(self.now_())
        } else {
            self.next_due()
        }
    }

    // TRLC-LINKS: REQ-SIM-021
    fn halted(&self) -> bool {
        self.stopped().is_some()
    }

    // TRLC-LINKS: REQ-SIM-005
    fn input(&mut self, SignalIn { at, port, sig }: SignalIn<'_>, io: &mut Io<'_>) {
        // I2S0 as word-select slave (spec 05 §3.2): one word-select period (a word pair) from
        // the DSP master; for every word received the host transmits one, because both directions
        // share the clocks (spec 05 §3.2).
        if let (true, Signal::Audio(pair)) = (port == I2S0_PORT, sig) {
            let tx = self.chip.i2s_tx_slave(0, at);
            self.chip.i2s_receive(0, pair);
            let answer = sim_core::signal::AudioFrame {
                at,
                slots: (0..pair.slots.len())
                    .map(|k| tx.slots.get(k).copied().unwrap_or(0))
                    .collect(),
                slot_bits: pair.slot_bits,
            };
            io.send(I2S0_PORT, at, Signal::Audio(answer));
            self.sync_irqs();
            return;
        }
        match (port.kind, sig) {
            // Only the board's pull resistor holds the net: the pin reads its level (a board
            // pull dominates the pad's own weak pull or keeper; docs/open-questions.md, board).
            // The chip's own output drive still wins inside lpc43xx.
            (PortKind::Pin, Signal::Weak(v)) => {
                self.chip
                    .set_pin_input(at, port.index as pins::PinId, Some(*v))
            }
            (PortKind::Pin, Signal::Level(l)) => {
                self.chip.set_pin_input(at, port.index as pins::PinId, *l)
            }
            (PortKind::Uart, Signal::Uart(c)) => self.chip.uart_receive(port.index as usize, *c),
            _ => {}
        }
        self.sync_irqs();
        self.emit(io);
    }

    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-021
    fn call(&mut self, c: crate::cosim::CallIn<'_>, _io: &mut Io<'_>) -> Response {
        if c.port.kind == PortKind::I2c {
            if let Request::I2c(ev) = *c.req {
                let mut byte = 0u8;
                let ack = self
                    .chip
                    .i2c_slave(c.port.index as usize)
                    .event(c.at, ev, &mut byte);
                self.sync_irqs();
                return Response::I2c { ack, byte };
            }
        }
        Response::None
    }

    // TRLC-LINKS: REQ-SIM-021
    fn port_by_name(&self, name: &str) -> Option<Port> {
        HOST_PORTS
            .iter()
            .find(|(n, _)| *n == name)
            .map(|&(_, p)| p)
            .or_else(|| pins::pin(name).map(pin_port))
    }

    fn counters(&self) -> ChipCounters {
        ChipCounters {
            instructions: self.m4.instructions() + self.m0.instructions(),
            cycles: self.caches.cycles,
        }
    }

    // TRLC-LINKS: REQ-SIM-020
    fn snapshot(&self) -> Option<Box<dyn Chip>> {
        let mut c = self.clone();
        c.caches.diag_mark = self.chip.diag().mark();
        Some(Box::new(c))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn snapshot_reuse(&mut self, old: Option<Box<dyn Chip>>) -> Option<Box<dyn Chip>> {
        // the memories go into the old copy's buffers; everything else is cloned
        let mut spare = HostMem::empty();
        if let Some(mut o) = old {
            if let Some(h) = o.as_any_mut().downcast_mut::<Self>() {
                spare = std::mem::replace(&mut h.mem, HostMem::empty());
            }
        }
        let mem = std::mem::replace(&mut self.mem, HostMem::empty());
        let mut c = self.clone();
        self.mem = mem;
        spare.clone_from(&self.mem);
        c.mem = spare;
        c.caches.diag_mark = self.chip.diag().mark();
        Some(Box::new(c))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn after_restore(&mut self) {
        if let Some(l) = &self.emmc_faults.write_log {
            l.lock()
                .unwrap()
                .truncate(self.emmc_faults.write_log_entries);
        }
        if let Some(t) = &self.emmc_faults.trace {
            t.rewind();
        }
        // the lpc43xx diagnostics sink is shared between a chip and its copies: keep only the
        // notes this copy had
        self.chip.diag().rewind(&self.caches.diag_mark);
    }
    // TRLC-LINKS: REQ-SIM-020
    #[cfg(feature = "snapshot")]
    fn save(&self) -> Result<Vec<u8>, String> {
        lpc43xx::diag::save_scope(|| crate::cosim::save_state(self))
    }
    // TRLC-LINKS: REQ-SIM-020
    #[cfg(feature = "snapshot")]
    fn save_text(&self) -> Result<String, String> {
        lpc43xx::diag::save_scope(|| crate::cosim::state_text("host", self))
    }
    // TRLC-LINKS: REQ-SIM-020
    #[cfg(feature = "snapshot")]
    fn load(&mut self, data: &[u8]) -> Result<(), String> {
        let mut n: Self = lpc43xx::diag::load_scope(|| crate::cosim::load_state(data))?;
        n.m4.reattach(&mut self.m4);
        n.m0.reattach(&mut self.m0);
        if let (Some(a), Some(b)) = (n.emmc.as_mut(), self.emmc.as_ref()) {
            a.snapshot_rebase(b);
        }
        if let (Some(a), Some(b)) = (n.spifi.as_mut(), self.spifi.as_ref()) {
            a.snapshot_rebase(b);
        }
        *self = n;
        Ok(())
    }
    // TRLC-LINKS: REQ-SIM-020
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
    // TRLC-LINKS: REQ-SIM-020
    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::ScriptCore;
    use crate::cosim::{Board, NetKind, Pull};
    use crate::helix::Absent;
    use lpc43xx::clocks::ExtClocks;

    const SCU: u32 = 0x4008_6000;
    const GPIO_DIR: u32 = 0x400F_6000;
    const GPIO_CLR: u32 = 0x400F_6280;

    fn host(ops: &[(u32, u32)]) -> HostChip<ScriptCore> {
        let mut h = HostChip::new(
            Lpc4350::new(ExtClocks::default()),
            (ScriptCore::writes(ops), ScriptCore::default()),
            1 << 20,
        );
        let img = LoadImage {
            segments: vec![crate::image::Segment {
                addr: 0x1000_0000,
                data: vec![0; 16],
            }],
            entry: 0x1000_0001,
            sp: None,
        };
        h.load_resident(&img, 0x1000_1000).unwrap();
        h
    }

    /// A host with Arm cores and `data` loaded at 0x1000_0000 by the resident loader HLE,
    /// the M4 started at `entry` with stack `sp`.
    fn armv7m_host(data: Vec<u8>, entry: u32, sp: u32) -> HostChip<crate::core::Armv7mCore> {
        use crate::core::Armv7mCore;
        let mut h = HostChip::new(
            Lpc4350::new(ExtClocks::default()),
            (
                Armv7mCore::new(crate::assemble::m4_config()),
                Armv7mCore::new(crate::assemble::m0_config()),
            ),
            1 << 20,
        );
        let img = LoadImage {
            segments: vec![crate::image::Segment {
                addr: 0x1000_0000,
                data,
            }],
            entry,
            sp: None,
        };
        h.load_resident(&img, sp).unwrap();
        h
    }

    /// Identification and select of a sector-addressed card (JESD84-B50 §6.4), from time 0.
    fn select_card(card: &mut dyn SdCard) {
        let mut t = 0;
        card.command(t, 0, 0);
        for _ in 0..1000 {
            t += 1000 * PS_PER_US;
            let r = card.command(t, 1, 0x40FF_8080);
            if matches!(r.resp, sim_core::sd::SdResponse::R48(o) if o >> 31 == 1) {
                break;
            }
        }
        card.command(t, 2, 0);
        card.command(t, 3, 0x0001_0000);
        card.command(t, 7, 0x0001_0000);
    }

    // TRLC-LINKS: REQ-SIM-030
    /// `--emmc-write-log` on a sector-addressed card (JESD84-B50 §6.6.3: > 2 GiB): the LBA is
    /// the command's sector argument, seq the block-write count; a board restored to a
    /// snapshot (a speculative span run again) cuts the log back to the entries it had.
    #[test]
    fn write_log_sector_addressing_and_restore() {
        use crate::cosim::Board;
        use devices::emmc::{EmmcConfig, EmmcTiming};
        let mut h = armv7m_host(vec![0xFE, 0xE7], 0x1000_0001, 0x1000_1000);
        let mut cfg = EmmcConfig::new(4 << 30);
        cfg.timing = EmmcTiming::fast();
        assert!(cfg.sector_mode());
        h.emmc = Some(Emmc::in_memory(cfg));
        let p = std::env::temp_dir().join(format!("wlog-host-{}.log", std::process::id()));
        let l = EmmcWriteLog::create(&p, [7; 32], "c0ffee").unwrap();
        h.emmc_faults.write_log = Some(std::sync::Arc::new(std::sync::Mutex::new(l)));
        let mut b = Board::new();
        let id = b.add(Box::new(h));
        let card = |b: &mut Board, f: &dyn Fn(&mut dyn SdCard)| {
            b.with_chip(id, |c, io| {
                let h = c
                    .as_any_mut()
                    .downcast_mut::<HostChip<crate::core::Armv7mCore>>();
                h.unwrap().with_sd_card(io, |card| f(card))
            })
        };
        let write = |b: &mut Board, at: Ps, (sector, v): (u32, u8)| {
            card(b, &|card| {
                if at == 0 {
                    select_card(card);
                }
                let at = at + 2_000_000 * PS_PER_US;
                card.command(at, 24, sector);
                card.write_data(at, &[v; 512]).unwrap();
            })
        };
        write(&mut b, 0, (0x0076_5432, 0xA1));
        let snap = b.snapshot().unwrap();
        write(&mut b, 10_000_000 * PS_PER_US, (0x10, 0xB2));
        assert!(b.restore(&snap));
        write(&mut b, 20_000_000 * PS_PER_US, (0x20, 0xC3));
        let h: &mut HostChip<crate::core::Armv7mCore> = b.get_mut(id).unwrap();
        let l = h.emmc_faults.write_log.take().unwrap();
        assert_eq!(l.lock().unwrap().finish(), Ok(2));
        let f = std::fs::read(&p).unwrap();
        let _ = std::fs::remove_file(&p);
        assert_eq!(f.len() as u64, wlog::HEADER + 2 * wlog::ENTRY);
        assert_eq!(&f[16..48], &[7; 32]);
        assert_eq!(&f[48..54], b"c0ffee");
        let e = |i: usize, k: usize| {
            let o = wlog::HEADER as usize + i * wlog::ENTRY as usize + k * 8;
            u64::from_le_bytes(f[o..o + 8].try_into().unwrap())
        };
        assert_eq!(
            (e(0, 0), e(0, 2)),
            (1, 0x0076_5432),
            "sector index, not bytes"
        );
        assert_eq!((e(1, 0), e(1, 2)), (2, 0x20), "the undone write is gone");
        assert_eq!(f[f.len() - 1], 0xC3);
    }

    // TRLC-LINKS: REQ-SIM-017
    /// Spec 03 §2: GPIO4[12] on P9_0 is DSP 1's chip select. SCU SFS = 0x00 (function 0),
    /// DIR bit set, CLR: the net goes low.
    #[test]
    fn gpio_reaches_the_dsp_chip_select_net() {
        let p90 = pins::pin("P9_0").unwrap();
        let scu = SCU + pins::def(p90).scu_off as u32;
        let mut h = host(&[
            (scu, 0x00),
            (GPIO_DIR + 4 * 4, 1 << 12),
            (GPIO_CLR + 4 * 4, 1 << 12),
        ]);
        let clk = h.core_clock().hz;
        assert_eq!(
            clk, 204_000_000,
            "loader leaves BASE_M4_CLK at PLL1 204 MHz (spec 02 §3)"
        );
        let mut b = Board::new();
        let hid = b.add(Box::new(h));
        let d = b.add(Box::new(Absent::new("dsp1")));
        let dp = b.get_mut::<Absent>(d).unwrap().declare("SPIDS");
        b.connect(
            "dsp1_cs",
            NetKind::Wire(Pull::Up),
            &[(hid, pin_port(p90)), (d, dp)],
        );
        b.power_on();
        b.run_until(10 * PS_PER_US + b.now().max(1_000 * PS_PER_US));
        assert_eq!(b.net("dsp1_cs").unwrap().level(), Some(false));
        let a: &Absent = b.get(d).unwrap();
        assert!(a.received.iter().any(|r| r.2 == Signal::Level(Some(false))));
    }

    // TRLC-LINKS: REQ-SIM-080
    /// The boot ROM is a ROM: a core store to it changes nothing, and both the read and the
    /// store are recorded for the run report (its contents are not modelled).
    #[test]
    fn boot_rom_is_read_only_and_its_use_is_recorded() {
        use crate::core::Armv7mCore;
        // ldr r0,[pc,#4]; ldr r1,[r0]; str r0,[r0]; b .; .word 0x10400010
        let code: Vec<u8> = [0x4801u16, 0x6801, 0x6000, 0xE7FE]
            .iter()
            .flat_map(|h| h.to_le_bytes())
            .chain(0x1040_0010u32.to_le_bytes())
            .collect();
        let h = armv7m_host(code, 0x1000_0001, 0x1000_1000);
        let mut b = Board::new();
        let id = b.add(Box::new(h));
        let t = b.now() + 2_000 * PS_PER_US; // past the loader HLE's clock waits
        b.run_until(t);
        let h: &mut HostChip<Armv7mCore> = b.get_mut(id).unwrap();
        let u = h.mem.rom_use.clone();
        assert_eq!((u.reads, u.writes), (1, 1), "{u:?}");
        assert_eq!(
            u.first_read.map(|f| (f.1, f.2)),
            Some((Master::M4, 0x1040_0010))
        );
        assert_eq!(
            u.first_write.map(|f| (f.1, f.2)),
            Some((Master::M4, 0x1040_0010))
        );
        let site = |x: &RomSite| (x.master, x.pc, x.addr, x.phys, x.count);
        assert_eq!(
            u.sites.iter().map(site).collect::<Vec<_>>(),
            vec![(Master::M4, 0x1000_0002, 0x1040_0010, 0x1040_0010, 1)],
            "the read is grouped by its instruction (the ldr at 0x10000002)"
        );
        assert_eq!(
            h.mem.read32(0x1040_0010),
            Some(0),
            "a ROM keeps its contents"
        );
        assert!(h.faults.is_empty(), "{:?}", h.faults);
    }

    // TRLC-LINKS: REQ-SIM-048
    /// Semihosting SYS_EXIT with ADP_Stopped_ApplicationExit ends the run with code 0.
    #[test]
    fn semihosting_exit() {
        use crate::core::Armv7mCore;
        // movs r0,#0x18; ldr r1,[pc,#4]; bkpt 0xab; b .; .word 0x20026
        let code: Vec<u8> = [0x2018u16, 0x4901, 0xBEAB, 0xE7FE]
            .iter()
            .flat_map(|h| h.to_le_bytes())
            .chain(0x0002_0026u32.to_le_bytes())
            .collect();
        let h = armv7m_host(code, 0x1000_0001, 0x1000_1000);
        let mut b = Board::new();
        let id = b.add(Box::new(h));
        let t = b.now() + 2_000 * PS_PER_US;
        b.run_until(t);
        let h: &HostChip<Armv7mCore> = b.get(id).unwrap();
        assert_eq!(h.exit_code, Some(0));
    }

    // TRLC-LINKS: REQ-SIM-048
    /// SYS_WRITE0 puts the string into the semihosting output and the program continues to its
    /// SYS_EXIT.
    #[test]
    fn semihosting_write0_then_exit() {
        use crate::core::Armv7mCore;
        // movs r0,#4; ldr r1,[pc,#8]; bkpt 0xab; movs r0,#0x18; ldr r1,[pc,#4]; bkpt 0xab;
        // .word 0x10000014, 0x20026; "hi\n\0"
        let code: Vec<u8> = [0x2004u16, 0x4902, 0xBEAB, 0x2018, 0x4901, 0xBEAB]
            .iter()
            .flat_map(|h| h.to_le_bytes())
            .chain(0x1000_0014u32.to_le_bytes())
            .chain(0x0002_0026u32.to_le_bytes())
            .chain(*b"hi\n\0")
            .collect();
        let h = armv7m_host(code, 0x1000_0001, 0x1000_1000);
        let mut b = Board::new();
        let id = b.add(Box::new(h));
        let t = b.now() + 2_000 * PS_PER_US;
        b.run_until(t);
        let h: &HostChip<Armv7mCore> = b.get(id).unwrap();
        assert_eq!(
            (h.semihost_out.as_slice(), h.exit_code),
            (&b"hi\n"[..], Some(0))
        );
    }

    // TRLC-LINKS: REQ-SIM-038, REQ-SIM-039
    // ENGMODEL-LINKS: TR-CORE-RESET-REQUEST, TR-CORE-RESET-RESUME
    /// AIRCR.SYSRESETREQ stops the M4 with the reset reason (REQ-SIM-038); a debugger's
    /// continue then performs the system reset: the chip's CORE_RST and the boot ROM, which
    /// starts the M4 from its boot media (REQ-SIM-039).
    #[test]
    fn continue_after_a_reset_request_resets_the_chip() {
        use crate::core::Armv7mCore;
        // ldr r0,[pc,#4]; ldr r1,[pc,#8]; str r1,[r0]; b .; .word 0xE000ED0C, 0x05FA0004
        let code: Vec<u8> = [0x4801u16, 0x4902, 0x6001, 0xE7FE]
            .iter()
            .flat_map(|h| h.to_le_bytes())
            .chain(0xE000_ED0Cu32.to_le_bytes())
            .chain(0x05FA_0004u32.to_le_bytes())
            .collect();
        let mut h = armv7m_host(code, 0x1000_0001, 0x1000_1000);
        // SPIFI flash without a header (execute in place): SP, PC 0x1400_0009, `b .`
        let mut flash = 0x1000_2000u32.to_le_bytes().to_vec();
        flash.extend(0x1400_0009u32.to_le_bytes());
        flash.extend(0xE7FEu16.to_le_bytes());
        let mut nor = devices::spi_nor::SpiNor::new(devices::spi_nor::SpiNorConfig::default());
        nor.store().write(0, &flash);
        h.spifi = Some(nor);
        let mut b = Board::new();
        let id = b.add(Box::new(h));
        b.run_until(b.now() + 2_000 * PS_PER_US);
        let h: &mut HostChip<Armv7mCore> = b.get_mut(id).unwrap();
        assert_eq!(h.debug_stopped(true), Some(CoreStop::ResetRequested));
        assert!(h.boot_outcome.is_none(), "loaded directly, no boot ROM yet");
        h.debug_resume(true);
        b.run_until(b.now() + 100 * PS_PER_US);
        let h: &HostChip<Armv7mCore> = b.get(id).unwrap();
        let pc = h.m4.cpu.reg(15);
        assert_eq!(
            (h.debug_stopped(true), pc),
            (None, 0x1400_0008),
            "{:?}",
            h.boot_outcome
        );
    }

    /// Idle fast-forward gives the same result as plain stepping: a program sleeping in WFI
    /// with a 20 us SysTick (assembled from the source below) counts the same ticks, leaves
    /// the same memory and the same core cycle count, with far fewer board quanta.
    ///
    /// ```text
    /// _start: ldr r2,=0xE000ED08; ldr r3,=0x10000000; str r3,[r2]      @ VTOR
    ///         ldr r0,=0xE000E010; ldr r1,=4079; str r1,[r0,#4]           @ SYST_RVR
    ///         movs r1,#0; str r1,[r0,#8]; movs r1,#7; str r1,[r0]        @ CVR, CSR
    ///         cpsie i
    /// 1:      wfi; b 1b
    /// systick: ldr r0,=0x10001000; ldr r1,[r0]; adds r1,#1; str r1,[r0]  @ counter++
    ///         ldr r2,=0x10001004; ldr r3,=0xE000E018; ldr r3,[r3]; str r3,[r2]
    ///         bx lr
    /// ```
    // TRLC-LINKS: REQ-SIM-020
    #[test]
    fn idle_fast_forward_equals_stepping() {
        use crate::core::Armv7mCore;
        const CODE: [u8; 68] = [
            0x0c, 0x4a, 0x4f, 0xf0, 0x80, 0x53, 0x13, 0x60, 0x0b, 0x48, 0x40, 0xf6, 0xef, 0x71,
            0x41, 0x60, 0x00, 0x21, 0x81, 0x60, 0x07, 0x21, 0x01, 0x60, 0x62, 0xb6, 0x30, 0xbf,
            0xfd, 0xe7, 0x4f, 0xf0, 0x10, 0x20, 0x01, 0x68, 0x01, 0x31, 0x01, 0x60, 0x04, 0x4a,
            0x05, 0x4b, 0x1b, 0x68, 0x13, 0x60, 0x70, 0x47, 0x00, 0x00, 0x08, 0xed, 0x00, 0xe0,
            0x10, 0xe0, 0x00, 0xe0, 0x04, 0x10, 0x00, 0x10, 0x18, 0xe0, 0x00, 0xe0,
        ];
        let run = |ff: bool| {
            let mut img = vec![0u8; 0x40];
            img[0..4].copy_from_slice(&0x1000_2000u32.to_le_bytes());
            img[4..8].copy_from_slice(&0x1000_0041u32.to_le_bytes());
            img[15 * 4..16 * 4].copy_from_slice(&0x1000_005Fu32.to_le_bytes()); // SysTick
            img.extend_from_slice(&CODE);
            let mut h = armv7m_host(img, 0x1000_0041, 0x1000_2000);
            h.idle_ff = ff;
            let mut b = Board::new();
            let id = b.add(Box::new(h));
            let t = b.now() + 2 * sim_core::PS_PER_MS;
            b.run_until(t);
            let q = b.fabric.stats.quanta;
            let h: &HostChip<Armv7mCore> = b.get(id).unwrap();
            let count = u32::from_le_bytes(h.mem.sram1[0x1000..0x1004].try_into().unwrap());
            (count, h.mem.sram1.clone(), h.m4.cpu.cycles(), q)
        };
        let (c1, m1, cy1, q1) = run(false);
        let (c2, m2, cy2, q2) = run(true);
        // the loader HLE uses ~0.9 ms of the 2 ms (clock start-up waits)
        assert!(c1 >= 50, "ticks {c1}");
        assert!(
            (c1, cy1, &m1) == (c2, cy2, &m2),
            "ticks {c1}/{c2}, cycles {cy1}/{cy2}, memory equal: {}",
            m1 == m2
        );
        assert!(q2 * 5 < q1, "quanta {q1} vs {q2}");
    }

    /// Poll-loop fast-forward gives the same result as executing the loop: a program polls
    /// GPIO0[0] (P0_0) and sets GPIO0[1] (P0_1) once it is high; the board raises P0_0 at a
    /// fixed time. The output edge comes at the same time and the core ends with the same
    /// cycle count either way.
    ///
    /// ```text
    /// _start: ldr r2,=0x40086000; movs r1,#0x40; str r1,[r2]   @ SFS P0_0 = EZI, GPIO0[0]
    ///         ldr r2,=0x400F6000; movs r1,#2; str r1,[r2]      @ DIR0: GPIO0[1] out
    ///         ldr r0,=0x400F6100                                @ PIN0
    /// 1:      ldr r1,[r0]; lsls r1,r1,#31; beq 1b
    ///         ldr r2,=0x400F6200; movs r1,#2; str r1,[r2]      @ SET0
    /// 2:      b 2b
    /// ```
    // TRLC-LINKS: REQ-SIM-020
    #[test]
    fn poll_fast_forward_equals_stepping() {
        use crate::core::Armv7mCore;
        const CODE: [u8; 44] = [
            0x06, 0x4a, 0x40, 0x21, 0x11, 0x60, 0x06, 0x4a, 0x02, 0x21, 0x11, 0x60, 0x05, 0x48,
            0x01, 0x68, 0xc9, 0x07, 0xfc, 0xd0, 0x04, 0x4a, 0x02, 0x21, 0x11, 0x60, 0xfe, 0xe7,
            0x00, 0x60, 0x08, 0x40, 0x00, 0x60, 0x0f, 0x40, 0x00, 0x61, 0x0f, 0x40, 0x00, 0x62,
            0x0f, 0x40,
        ];
        let run = |ff: bool| {
            let mut img = vec![0u8; 0x40];
            img[0..4].copy_from_slice(&0x1000_2000u32.to_le_bytes());
            img[4..8].copy_from_slice(&0x1000_0041u32.to_le_bytes());
            img.extend_from_slice(&CODE);
            let mut h = armv7m_host(img, 0x1000_0041, 0x1000_2000);
            h.poll_ff = ff;
            let mut b = Board::new();
            let hid = b.add(Box::new(h));
            let peer = b.add(Box::new(Absent::new("peer")));
            let pin_in = b.get_mut::<Absent>(peer).unwrap().declare("IN");
            let pin_out = b.get_mut::<Absent>(peer).unwrap().declare("OUT");
            b.connect(
                "in",
                NetKind::Wire(Pull::None),
                &[(peer, pin_in), (hid, pin_port(pins::pin("P0_0").unwrap()))],
            );
            b.connect(
                "out",
                NetKind::Wire(Pull::None),
                &[(hid, pin_port(pins::pin("P0_1").unwrap())), (peer, pin_out)],
            );
            b.power_on();
            b.with_chip(peer, |_, io| io.drive(pin_in, 0, Some(false)));
            let t_edge = 1_500 * PS_PER_US + 123_456;
            b.run_until(1_400 * PS_PER_US);
            b.with_chip(peer, |_, io| io.drive(pin_in, t_edge, Some(true)));
            b.run_until(2_000 * PS_PER_US);
            let a: &Absent = b.get(peer).unwrap();
            let rise = a
                .received
                .iter()
                .find(|r| r.1 == "OUT" && r.2 == Signal::Level(Some(true)))
                .map(|r| r.0);
            let h: &HostChip<Armv7mCore> = b.get(hid).unwrap();
            (rise, h.m4.cpu.cycles(), h.polls_skipped)
        };
        let (r1, c1, s1) = run(false);
        let (r2, c2, s2) = run(true);
        assert!(r1.is_some(), "no reaction");
        assert!(
            s1 == 0 && s2 > 0,
            "polls skipped without/with fast-forward: {s1}/{s2}"
        );
        assert_eq!((r1, c1), (r2, c2), "output edge time and core cycles");
    }
}

/// Debugger access for the armv7m cores: memory through the host memories (no peripheral
/// side effects: peripheral reads are refused), run control by core state.
pub mod debug {
    use super::*;
    use crate::core::Armv7mCore;

    /// Memory-only bus for GDB (Kind::Debug accesses).
    pub struct DebugBus<'a> {
        pub mem: &'a mut HostMem,
        pub shadow: u32,
    }
    impl Bus for DebugBus<'_> {
        // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
        fn read(&mut self, addr: u32, size: Size, _attr: Attr) -> ReadResult {
            let a = if addr < 0x1000_0000 {
                self.shadow.wrapping_add(addr)
            } else {
                addr
            };
            let mut b = [0u8; 4];
            let n = size.bytes() as usize;
            if self.mem.read_bytes(a, &mut b[..n]) {
                Ok((u32::from_le_bytes(b), 0))
            } else {
                Err(BusFault)
            }
        }
        // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
        fn write(&mut self, (addr, size, value): (u32, Size, u32), _attr: Attr) -> WriteResult {
            let a = if addr < 0x1000_0000 {
                self.shadow.wrapping_add(addr)
            } else {
                addr
            };
            let n = size.bytes() as usize;
            if self.mem.write_bytes(a, &value.to_le_bytes()[..n]) {
                Ok(0)
            } else {
                Err(BusFault)
            }
        }
    }

    impl HostChip<Armv7mCore> {
        // TRLC-LINKS: REQ-SIM-043
        /// Run `f` with a GDB target for the M4 (`m4`) or the M0.
        pub fn with_gdb_target<R>(
            &mut self,
            m4: bool,
            f: impl FnOnce(&mut dyn armv7m::gdb::GdbTarget) -> R,
        ) -> R {
            let shadow = if m4 {
                self.chip.m4_memmap()
            } else {
                self.chip.m0app_memmap()
            };
            let mut bus = DebugBus {
                mem: &mut self.mem,
                shadow,
            };
            let cpu = if m4 {
                &mut self.m4.cpu
            } else {
                &mut self.m0.cpu
            };
            let mut t = armv7m::gdb::CpuTarget { cpu, bus: &mut bus };
            f(&mut t)
        }
        // ENGMODEL-LINKS: TR-CORE-DEBUG-STOP, EVT-DEBUG-STOP
        // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
        /// Stop a core for the debugger (the board halts with it).
        pub fn debug_halt(&mut self, m4: bool) {
            let s = if m4 { &mut self.s4 } else { &mut self.s0 };
            if *s == CoreState::Running {
                *s = CoreState::Stopped(CoreStop::Other);
            }
        }
        // ENGMODEL-LINKS: TR-CORE-RESUME, TR-CORE-RESET-RESUME, EVT-RUN
        // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044, REQ-SIM-039
        /// Let a stopped core run again; one stopped by its reset request goes through the
        /// system reset it asked for.
        pub fn debug_resume(&mut self, m4: bool) {
            let s = if m4 { &mut self.s4 } else { &mut self.s0 };
            match *s {
                CoreState::Stopped(CoreStop::ResetRequested) => self.system_reset(),
                CoreState::Stopped(_) => *s = CoreState::Running,
                _ => {}
            }
        }
        // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
        /// Whether the core is stopped, and why.
        pub fn debug_stopped(&self, m4: bool) -> Option<CoreStop> {
            match if m4 { self.s4 } else { self.s0 } {
                CoreState::Stopped(w) => Some(w),
                _ => None,
            }
        }
        // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
        /// Execute one instruction on a stopped core (memory and peripherals reachable).
        pub fn debug_step(&mut self, m4: bool, io: &mut Io<'_>) -> armv7m::StopReason {
            let clock = self.core_clock();
            let s = Slice {
                m4,
                t: self.core_time(m4),
                cyc0: self.core(m4).cycles(),
                clock,
                shadow: self.shadow_of(m4),
                grid: None,
                limit: Ps::MAX,
            };
            let (r, dt) = self.with_core_bus(&s, io, |core, bus| {
                let c0 = core.cpu.cycles();
                let r = core.cpu.step_instruction(bus);
                (r, clock.cycles_to_ps(core.cpu.cycles() - c0))
            });
            self.set_core_time(m4, s.t + dt);
            self.sync_irqs();
            r
        }
    }
}
