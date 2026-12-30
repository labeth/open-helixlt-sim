// ENGMODEL-OWNER-UNIT: FU-BOARD
//! HX Stomp board model for the simulator (see `docs/stomp-sim.md`).
//!
//! Hardware differences from the Helix LT and every `UNKNOWN` wiring detail are documented in
//! `docs/stomp-sim.md`. Every unverified wiring detail is configurable in [`StompOptions`] and
//! every stand-in is named explicitly in [`StompBoard::stand_ins`].
//!
//! - **Stage (a) (DSP-only):** single ADSP-21469 ([`DspChip`]), [`DaiTap`] audio I/O on DAI1..20,
//!   and [`StompHostStandIn`] (replaces the LPC4350 host).
//! - **Stage (b)/(c) (full board):** real LPC4350 [`HostChip`] (32 MiB SDRAM, 15-partition eMMC)
//!   wired to the single ADSP-21469 over `SSP0` and `I2S0`.

pub mod boot;
pub mod layout;
pub mod panel;
#[cfg(test)]
mod tests;
mod wire;

pub use boot::{StompHostBoot, StompHostStandIn};
pub use layout::{
    build_stomp_emmc, parse_stomp_host_image, place_stomp_record, stomp_partition, STOMP_DSP_NETS,
    STOMP_PARTITIONS, STOMP_SDRAM_BYTES,
};
pub use panel::{StompPanelEvent, StompPanelStandIn};

use crate::audio::{DaiTap, Pcm, Source};
use crate::core::Armv7mCore;
use crate::cosim::{Board, ChipId};
use crate::dsp::DspChip;
use crate::host::HostChip;
use crate::parts::Terminal;
use crate::storage::DEFAULT_SECTORS;
use crate::wiring::{DspClocks, DspPin};
use devices::emmc::Emmc;
use sim_core::{Ps, PS_PER_US};

/// HX Stomp board options. Defaults reflect documented facts where known and Helix LT values
/// where HX Stomp board wiring is UNKNOWN (see `docs/stomp-sim.md`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StompOptions {
    /// External audio clocks on the single DSP's DAI pins (board wiring UNKNOWN).
    pub dsp_clocks: DspClocks,
    /// DSP ready output pin (default FLAG3; UNKNOWN on HX Stomp).
    pub dsp_ready: DspPin,
    /// DSP SPI slave-select pin (ADSP-21469 data sheet: SPIDS on DPI4).
    pub dsp_spids: DspPin,
    /// DSP CLKIN frequency in Hz (default 25 MHz; UNKNOWN on HX Stomp).
    pub dsp_clkin_hz: u64,
    /// Optional DPI straps on the single DSP (empty by default).
    pub dsp_straps: Vec<(u8, bool)>,
    /// Host crystal frequency in Hz (12 MHz, `hxtra` SDRAM/clock setup, verified on unit).
    pub host_xtal_hz: u64,
    /// Host SDRAM size in bytes (32 MiB, `hxtra` SDRAM setup, verified on unit).
    pub sdram_bytes: usize,
    /// eMMC capacity in sectors (default 0x760000 = 3.69 GiB, sector-addressed).
    pub emmc_sectors: u64,
    /// Host GPIO pin wired to DSP `SPIDS` (default `P9_0`, Helix LT placeholder; UNVERIFIED).
    pub dsp_cs_pin: String,
    /// Host GPIO pin wired to DSP `RESET` (default `PE_1`, Helix LT placeholder; UNVERIFIED).
    pub dsp_reset_pin: String,
    /// Host GPIO pin wired to DSP `READY` (default `PE_0`, Helix LT placeholder; UNVERIFIED).
    pub dsp_ready_pin: String,
    /// DSP DAI pins bridged to host `I2S0` (`(dsp_tx_pin, dsp_rx_pin)`, UNVERIFIED on hardware).
    pub i2s0_pins: (Option<u8>, Option<u8>),
    /// Serial number reported by the identity device (placeholder, not a real unit).
    pub unit_serial: u32,
    /// Serial NOR JEDEC ID (`9F`: mfr, type, cap) for the SPIFI flash stand-in (physical part
    /// on HX Stomp is UNKNOWN).
    pub spifi_jedec_id: [u8; 3],
    /// Enable SSP DMA descriptor bursts on the host (faster SPI transfer to DSP).
    pub ssp_burst: bool,
    /// Optional initial `(addr, word)` writes into host RAM before M4 starts.
    pub host_words: Vec<(u32, u32)>,
    /// Optional timed front-panel events injected over I2C0 slave 0x40 (front-panel stand-in).
    pub panel_events: Vec<StompPanelEvent>,
    /// SPI clock rate used by [`StompHostStandIn`] when streaming boot frames.
    pub boot_spi_hz: u64,
    /// Pause after the 0x180-word boot kernel (768 frames) so the DSP kernel finishes setup.
    pub boot_kernel_pause_us: u64,
    /// Extra pause between 16-bit boot frames in nanoseconds (0 = continuous at `boot_spi_hz`).
    pub boot_frame_gap_ns: u64,
    /// Whether [`StompHostStandIn`] sends periodic 256-word framed SPI polls after boot.
    pub spi_poll: bool,
    /// Period of post-boot SPI poll frames in microseconds (default 1000 us = 1 kHz).
    pub spi_poll_period_us: u64,
}

impl Default for StompOptions {
    // TRLC-LINKS: REQ-SIM-120
    fn default() -> Self {
        // External 49.152 MHz MCLK on DAI07 and Philips I2S 1-SCLK delay on DAI 1, 2, 3, 6, 15,
        // 18, 19, 20 were observed in simulation from Entry 2's PCG/SPORT setup (UNVERIFIED on
        // physical hardware; see docs/stomp-sim.md).
        let dsp_clocks = DspClocks {
            mclk: Some((7, 49_152_000)),
            fs_hz: 48_000,
            frames: Vec::new(),
            forms: Vec::new(),
            data_delay: vec![
                (1, 1),
                (2, 1),
                (3, 1),
                (6, 1),
                (15, 1),
                (18, 1),
                (19, 1),
                (20, 1),
            ],
        };
        StompOptions {
            dsp_clocks,
            dsp_ready: DspPin::Flag(3),
            dsp_spids: DspPin::Dpi(4),
            dsp_clkin_hz: 25_000_000,
            dsp_straps: Vec::new(),
            host_xtal_hz: 12_000_000,
            sdram_bytes: STOMP_SDRAM_BYTES,
            emmc_sectors: DEFAULT_SECTORS,
            dsp_cs_pin: "P9_0".into(),
            dsp_reset_pin: "PE_1".into(),
            dsp_ready_pin: "PE_0".into(),
            i2s0_pins: (Some(20), Some(15)),
            unit_serial: 1_234_567,
            spifi_jedec_id: [0xEF, 0x40, 0x17],
            ssp_burst: false,
            host_words: Vec::new(),
            panel_events: Vec::new(),
            boot_spi_hz: 10_000_000,
            boot_kernel_pause_us: 2_000,
            boot_frame_gap_ns: 0,
            spi_poll: false,
            spi_poll_period_us: 1_000,
        }
    }
}

/// Chip IDs of the HX Stomp board (Stages a, b, and c).
#[derive(Clone, Copy, Debug)]
pub struct StompIds {
    pub host: ChipId,
    pub dsp: ChipId,
    pub daitap: ChipId,
    pub console: Option<ChipId>,
    pub midi: Option<ChipId>,
    pub ident: Option<ChipId>,
    pub observer: Option<ChipId>,
    pub panel: Option<ChipId>,
}

/// Optional storage media attached to a Stage (b)/(c) HX Stomp host board.
#[derive(Default)]
pub struct StompMedia {
    pub emmc: Option<Emmc>,
    pub spifi_flash: Option<Vec<u8>>,
}

impl std::fmt::Debug for StompMedia {
    // TRLC-LINKS: REQ-SIM-120
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("StompMedia")
            .field("has_emmc", &self.emmc.is_some())
            .field("spifi_bytes", &self.spifi_flash.as_ref().map(Vec::len))
            .finish()
    }
}

/// The HX Stomp simulated board:
/// - Stage (a): [`StompBoard::new_dsp_only`] (single ADSP-21469 + [`StompHostStandIn`] + [`DaiTap`]).
/// - Stage (b)/(c): [`StompBoard::new_full`] (real LPC4350 [`HostChip`] + single ADSP-21469 + [`DaiTap`]).
pub struct StompBoard {
    pub board: Board,
    pub ids: StompIds,
    pub opts: StompOptions,
    /// Names of stand-in components active in this configuration.
    pub stand_ins: Vec<&'static str>,
}

impl std::fmt::Debug for StompBoard {
    // TRLC-LINKS: REQ-SIM-120
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("StompBoard")
            .field("now", &self.board.now())
            .field("ids", &self.ids)
            .field("stand_ins", &self.stand_ins)
            .finish()
    }
}

impl StompBoard {
    // TRLC-LINKS: REQ-SIM-120
    /// Build a Stage (a) DSP-only HX Stomp board.
    pub fn new_dsp_only(ldr_record: Option<&[u8]>, opts: StompOptions) -> Result<Self, String> {
        wire::build_dsp_only(ldr_record, opts)
    }

    // TRLC-LINKS: REQ-SIM-120
    /// Build a Stage (b)/(c) full HX Stomp board with a real LPC4350 host MCU (`HostChip`,
    /// 32 MiB SDRAM, HX Stomp eMMC) wired to the single ADSP-21469 (`DspChip`).
    pub fn new_full(
        media: StompMedia,
        boot: StompHostBoot,
        opts: StompOptions,
    ) -> Result<Self, String> {
        wire::build_full(media, boot, opts)
    }

    // TRLC-LINKS: REQ-SIM-120
    pub fn now(&self) -> Ps {
        self.board.now()
    }

    // TRLC-LINKS: REQ-SIM-120
    pub fn run_until(&mut self, until: Ps) {
        self.board.run_until(until);
    }

    // TRLC-LINKS: REQ-SIM-120
    pub fn dsp(&self) -> &DspChip {
        self.board.get::<DspChip>(self.ids.dsp).unwrap()
    }

    // TRLC-LINKS: REQ-SIM-120
    pub fn dsp_mut(&mut self) -> &mut DspChip {
        self.board.get_mut::<DspChip>(self.ids.dsp).unwrap()
    }

    // TRLC-LINKS: REQ-SIM-120
    pub fn daitap(&self) -> &DaiTap {
        self.board.get::<DaiTap>(self.ids.daitap).unwrap()
    }

    // TRLC-LINKS: REQ-SIM-120
    pub fn daitap_mut(&mut self) -> &mut DaiTap {
        self.board.get_mut::<DaiTap>(self.ids.daitap).unwrap()
    }

    // TRLC-LINKS: REQ-SIM-120
    pub fn host_standin(&self) -> Option<&StompHostStandIn> {
        self.board.get::<StompHostStandIn>(self.ids.host)
    }

    // TRLC-LINKS: REQ-SIM-120
    pub fn host_standin_mut(&mut self) -> Option<&mut StompHostStandIn> {
        self.board.get_mut::<StompHostStandIn>(self.ids.host)
    }

    // TRLC-LINKS: REQ-SIM-120
    pub fn host(&self) -> Option<&HostChip<Armv7mCore>> {
        self.board.get::<HostChip<Armv7mCore>>(self.ids.host)
    }

    // TRLC-LINKS: REQ-SIM-120
    pub fn host_mut(&mut self) -> Option<&mut HostChip<Armv7mCore>> {
        self.board.get_mut::<HostChip<Armv7mCore>>(self.ids.host)
    }

    // TRLC-LINKS: REQ-SIM-120
    pub fn console_mut(&mut self) -> Option<&mut Terminal> {
        self.ids
            .console
            .and_then(|id| self.board.get_mut::<Terminal>(id))
    }

    // TRLC-LINKS: REQ-SIM-120
    /// Feed an audio source into slot `slot` of DAI pin `pin` (1..=20).
    pub fn set_dai_input(&mut self, pin: u8, slot: usize, source: Source) {
        let port = DaiTap::port(1, pin).index;
        self.daitap_mut().sources.insert((port, slot), source);
    }

    // TRLC-LINKS: REQ-SIM-120
    /// Recorded audio output from DAI pin `pin` (1..=20).
    pub fn dai_output_pcm(&self, pin: u8) -> Option<Pcm> {
        let rate = self.opts.dsp_clocks.fs_hz as u32;
        self.daitap().pcm(1, pin, rate)
    }

    // TRLC-LINKS: REQ-SIM-120
    /// Release DSP from reset (runs up to 20 us) and load an ELF directly into DSP memory.
    pub fn load_dsp_elf(&mut self, elf_bytes: &[u8]) -> Result<sharc::elf::DebugInfo, String> {
        if self.now() < 20 * PS_PER_US {
            self.run_until(20 * PS_PER_US);
        }
        let dsp = self.dsp_mut();
        let info = sharc::elf::load_elf(&mut dsp.sharc, elf_bytes)?;
        dsp.sharc.core.sysctl |= sharc::regs::sysctl::IIVT;
        dsp.sharc.core.idle = false;
        Ok(info)
    }
}
