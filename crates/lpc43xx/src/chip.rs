// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! The LPC4350 peripheral side as one object: address decode of the peripheral space, clock
//! distribution from the CGU/CCU to the blocks, reset distribution from the RGU, DMA request
//! routing (CREG DMAMUX, UM10503 Table 327), and the interrupt lines of both cores (Tables 75,
//! 76). The board owns the cores and memories; off-chip parts are reached through [`Ext`],
//! passed into every call, and the chip never keeps a reference to them.
//!
//! Protocol for the board: call [`Lpc4350::read`]/[`Lpc4350::write`] for every access in
//! 0x4000_0000..0x4010_2000 (they first catch up to `a.now`), [`Lpc4350::run_until`] at the
//! end of each slice, and use [`Lpc4350::next_event`] to size slices. After any call, the
//! interrupt levels are [`Lpc4350::m4_irqs`] / [`Lpc4350::m0_irqs`].

use crate::adc::Adc;
use crate::bus::{Access, BusError, DmaBus, Master, Peripheral};
use crate::clocks::{branch, Base, Branch, ClockTree, ExtClocks};
use crate::creg::Creg;
use crate::diag::Diag;
use crate::emc::{Emc, EmcCmd, SdramConfig};
use crate::eventrouter::{self, EventRouter};
use crate::ext::{SdCard, SerialFlash};
use crate::gima::{Gima, GimaSources};
use crate::gpdma::{DmaPort, Gpdma};
use crate::gpio::{Gpio, PinChange};
use crate::i2c::I2c;
use crate::i2s::I2s;
use crate::lcd::{Lcd, LcdFrame};
use crate::pins::PinId;
use crate::reset::WdtCause;
use crate::rgu::{out, ResetOut, Rgu};
use crate::rit::Rit;
use crate::rtc::{AlarmTimer, Rtc};
use crate::sct::Sct;
use crate::scu::Scu;
use crate::sdmmc::Sdmmc;
use crate::spifi::{self, Spifi};
use crate::ssp::Ssp;
use crate::stub::Stub;
use crate::timer::Timer;
use crate::uart::{Uart, UartKind};
use crate::usb::{UsbClocks, UsbController, UsbInstance};
use crate::wwdt::Wwdt;
use sim_core::signal::{AudioFrame, I2cTarget, SpiPeer, UartChar};
use sim_core::Ps;

/// The off-chip side, as seen by the chip during a call.
pub trait Ext {
    // TRLC-LINKS: REQ-SIM-017
    /// The card on the SD/MMC bus.
    fn sd_card(&mut self) -> Option<&mut dyn SdCard> {
        None
    }
    // TRLC-LINKS: REQ-SIM-017
    /// The device on SSP n's bus (SSEL handled by the peer or by GPIO).
    fn ssp_peer(&mut self, _n: u8) -> Option<&mut dyn SpiPeer> {
        None
    }
    // TRLC-LINKS: REQ-SIM-017
    /// The serial flash on SPIFI.
    fn spifi_flash(&mut self) -> Option<&mut dyn SerialFlash> {
        None
    }
    // TRLC-LINKS: REQ-SIM-017
    /// An I2C target on bus n.
    fn i2c_target(&mut self, _bus: u8, _addr7: u8) -> Option<&mut dyn I2cTarget> {
        None
    }
    // TRLC-LINKS: REQ-SIM-017
    /// ADC input voltage in mV.
    fn adc_input_mv(&mut self, _adc: u8, _ch: u8) -> u32 {
        0
    }
}

/// An `Ext` with nothing connected.
pub struct NoExt;
impl Ext for NoExt {}

/// Which block an address belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Blk {
    Cgu,
    Ccu1,
    Ccu2,
    Rgu,
    Creg,
    Scu,
    GpioPort,
    Pint,
    Gint(usize),
    Uart(usize),
    Ssp(usize),
    Gpdma,
    Timer(usize),
    Rit,
    Sdmmc,
    Emc,
    Lcd,
    Spifi,
    I2s(usize),
    Sct,
    Gima,
    I2c(usize),
    Adc(usize),
    Wwdt,
    Rtc,
    Atimer,
    EventRouter,
    Usb(usize),
    Stub(usize),
}

const STUBS: &[(u32, &str)] = &[
    (0x4000_C000, "FMCA"),
    (0x4000_D000, "FMCB"),
    (0x4000_E000, "EEPROM"),
    (0x4001_0000, "ETHERNET"),
    (0x4004_1000, "REGFILE"),
    (0x4004_2000, "PMC"),
    (0x4004_5000, "OTP"),
    (0x400A_0000, "MCPWM"),
    (0x400A_4000, "C_CAN1"),
    (0x400C_6000, "QEI"),
    (0x400E_1000, "DAC"),
    (0x400E_2000, "C_CAN0"),
    (0x400F_0000, "ADCHS"),
    (0x4010_0000, "SPI"),
    (0x4010_1000, "SGPIO"),
];

/// Register pages of the modelled blocks (UM10503 Table 4 memory map).
const PAGES: [(u32, Blk); 39] = [
    (0x4000_2000, Blk::Gpdma),
    (0x4000_4000, Blk::Sdmmc),
    (0x4000_5000, Blk::Emc),
    (0x4000_8000, Blk::Lcd),
    (0x4000_3000, Blk::Spifi),
    (0x4000_0000, Blk::Sct),
    (0x400C_7000, Blk::Gima),
    (0x400A_1000, Blk::I2c(0)),
    (0x400E_0000, Blk::I2c(1)),
    (0x400E_3000, Blk::Adc(0)),
    (0x400E_4000, Blk::Adc(1)),
    (0x4008_0000, Blk::Wwdt),
    (0x4004_6000, Blk::Rtc),
    (0x4004_0000, Blk::Atimer),
    (0x4004_4000, Blk::EventRouter),
    (0x400A_2000, Blk::I2s(0)),
    (0x400A_3000, Blk::I2s(1)),
    (0x4000_6000, Blk::Usb(0)),
    (0x4000_7000, Blk::Usb(1)),
    (0x4004_3000, Blk::Creg),
    (0x4005_0000, Blk::Cgu),
    (0x4005_1000, Blk::Ccu1),
    (0x4005_2000, Blk::Ccu2),
    (0x4005_3000, Blk::Rgu),
    (0x4008_1000, Blk::Uart(0)),
    (0x4008_2000, Blk::Uart(1)),
    (0x4008_3000, Blk::Ssp(0)),
    (0x4008_4000, Blk::Timer(0)),
    (0x4008_5000, Blk::Timer(1)),
    (0x4008_6000, Blk::Scu),
    (0x4008_7000, Blk::Pint),
    (0x4008_8000, Blk::Gint(0)),
    (0x4008_9000, Blk::Gint(1)),
    (0x400C_0000, Blk::Rit),
    (0x400C_1000, Blk::Uart(2)),
    (0x400C_2000, Blk::Uart(3)),
    (0x400C_3000, Blk::Timer(2)),
    (0x400C_4000, Blk::Timer(3)),
    (0x400C_5000, Blk::Ssp(1)),
];

/// What an access needs to know about its page, looked up once in the lists of this file.
#[derive(Clone, Copy)]
struct PageInfo {
    blk: Option<Blk>,
    clock: Option<Branch>,
    read: Option<RegRead>,
}

impl PageInfo {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-021
    fn search(addr: u32) -> Self {
        let blk = find_block(addr).map(|b| b.0);
        PageInfo {
            blk,
            clock: blk.and_then(reg_clock),
            read: blk.and_then(|b| REG_READS.iter().find(|e| e.0 == b).map(|e| e.1)),
        }
    }
}

/// The pages from 0x4000_0000 on; the few modelled ones above them are searched each time.
static PAGE_INFO: std::sync::LazyLock<[PageInfo; 0x100]> = std::sync::LazyLock::new(|| {
    std::array::from_fn(|i| PageInfo::search(0x4000_0000 + (u32::try_from(i).unwrap_or(0) << 12)))
});

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-021
#[inline]
fn page_info(addr: u32) -> PageInfo {
    let page = (addr.wrapping_sub(0x4000_0000) >> 12) as usize;
    match PAGE_INFO.get(page) {
        Some(p) => *p,
        None => PageInfo::search(addr),
    }
}

// TRLC-LINKS: REQ-SIM-008
/// The block of a register address and the offset in it.
#[inline]
fn decode(addr: u32) -> Option<(Blk, u32)> {
    let b = page_info(addr).blk?;
    let base = if b == Blk::GpioPort {
        0x400F_4000
    } else {
        addr & !0xFFF
    };
    Some((b, addr - base))
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-021
/// Registers that programs poll and whose read function has the block as `&self` (but for the
/// block's time): those of the SD/MMC controller without its FIFO, and of the USB controllers.
#[inline]
fn only_looks(addr: u32) -> bool {
    match page_info(addr).blk {
        Some(Blk::Sdmmc) => addr & 0xFFF < 0x100,
        Some(Blk::Usb(_)) => true,
        _ => false,
    }
}

// TRLC-LINKS: REQ-SIM-008
/// [`decode`] from the lists.
fn find_block(addr: u32) -> Option<(Blk, u32)> {
    let page = addr & !0xFFF;
    let off = addr & 0xFFF;
    if (0x400F_4000..=0x400F_7000).contains(&page) {
        return Some((Blk::GpioPort, addr - 0x400F_4000));
    }
    let known = PAGES.iter().find(|e| e.0 == page).map(|e| e.1);
    let b = known.or_else(|| STUBS.iter().position(|&(b, _)| b == page).map(Blk::Stub))?;
    Some((b, off))
}

/// Register-interface branch clocks of the blocks with one (UM10503 Table 154).
const REG_CLOCKS: [(Blk, Branch); 28] = [
    (Blk::Creg, branch::M4_CREG),
    (Blk::Scu, branch::M4_SCU),
    (Blk::GpioPort, branch::M4_GPIO),
    (Blk::Uart(0), branch::M4_USART0),
    (Blk::Uart(1), branch::M4_UART1),
    (Blk::Uart(2), branch::M4_USART2),
    (Blk::Uart(3), branch::M4_USART3),
    (Blk::Ssp(0), branch::M4_SSP0),
    (Blk::Ssp(1), branch::M4_SSP1),
    (Blk::Gpdma, branch::M4_DMA),
    (Blk::Timer(0), branch::M4_TIMER0),
    (Blk::Timer(1), branch::M4_TIMER1),
    (Blk::Timer(2), branch::M4_TIMER2),
    (Blk::Timer(3), branch::M4_TIMER3),
    (Blk::Rit, branch::M4_RITIMER),
    (Blk::Sdmmc, branch::M4_SDIO),
    (Blk::Emc, branch::M4_EMC),
    (Blk::Lcd, branch::M4_LCD),
    (Blk::Spifi, branch::M4_SPIFI),
    (Blk::I2s(0), branch::APB1_I2S),
    (Blk::Sct, branch::M4_SCT),
    (Blk::I2c(0), branch::APB1_I2C0),
    (Blk::I2c(1), branch::APB3_I2C1),
    (Blk::Adc(0), branch::APB3_ADC0),
    (Blk::Adc(1), branch::APB3_ADC1),
    (Blk::Wwdt, branch::M4_WWDT),
    (Blk::Usb(0), branch::M4_USB0),
    (Blk::Usb(1), branch::M4_USB1),
];

// TRLC-LINKS: REQ-SIM-008
/// A numbered block with an instance number past the last instance stands for the last one
/// (the `REG_CLOCKS` key).
fn clamp_instance(b: Blk) -> Blk {
    match b {
        Blk::Uart(n) => Blk::Uart(n.min(3)),
        Blk::Ssp(n) => Blk::Ssp(n.min(1)),
        Blk::Timer(n) => Blk::Timer(n.min(3)),
        Blk::I2c(n) => Blk::I2c(n.min(1)),
        Blk::Adc(n) => Blk::Adc(n.min(1)),
        Blk::Usb(n) => Blk::Usb(n.min(1)),
        other => other,
    }
}

// TRLC-LINKS: REQ-SIM-012
/// Register-interface branch clock of a block (None = always clocked).
fn reg_clock(b: Blk) -> Option<Branch> {
    // the GPIO blocks share one clock, and so do both I2S units
    let k = match b {
        Blk::Pint | Blk::Gint(_) => Blk::GpioPort,
        Blk::I2s(_) => Blk::I2s(0),
        other => clamp_instance(other),
    };
    REG_CLOCKS.iter().find(|e| e.0 == k).map(|e| e.1)
}

const UART_FUNC: [Branch; 4] = [
    branch::APB0_USART0,
    branch::APB0_UART1,
    branch::APB2_USART2,
    branch::APB2_USART3,
];

/// Everything except the GPDMA (so the DMA can reach the other blocks' registers).
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Periphs {
    pub diag: Diag,
    pub clocks: ClockTree,
    pub rgu: Rgu,
    pub creg: Creg,
    pub scu: Scu,
    pub gpio: Gpio,
    /// USART0, UART1, USART2, USART3 (index = UART number).
    pub uart: [Uart; 4],
    pub ssp: [Ssp; 2],
    pub timer: [Timer; 4],
    pub rit: Rit,
    pub sdmmc: Sdmmc,
    pub emc: Emc,
    pub lcd: Lcd,
    pub spifi: Spifi,
    pub i2s: [I2s; 2],
    pub sct: Sct,
    pub gima: Gima,
    gima_pins: PinFuncCache,
    /// Signals reaching a pad (SCU mux and EZI) for the peripheral-level links.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    routing: crate::routing::Routing,
    /// Per UART: frames need a pin muxed to Un_TXD / Un_RXD (with EZI). A board whose wiring
    /// connects a UART without naming its pins turns this off for that UART.
    #[cfg_attr(feature = "snapshot", serde(default = "all_true4"))]
    pub uart_pin_check: [bool; 4],
    /// Inputs of the last GIMA evaluation (SCU, pads, timer matches, SCT outputs, GIMA regs).
    gima_sig: (u64, u64, u32, u32, u64),
    pub i2c: [I2c; 2],
    pub adc: [Adc; 2],
    pub wwdt: Wwdt,
    pub rtc: Rtc,
    pub atimer: AlarmTimer,
    pub evr: EventRouter,
    pub usb: [UsbController; 2],
    pub stubs: Vec<Stub>,
    clock_gen: u64,
    #[cfg_attr(feature = "snapshot", serde(default))]
    wdt_cause: Option<WdtCause>,
    resets: Vec<ResetOut>,
    /// GPDMA accesses to the non-volatile memories ([`crate::reset::nonvolatile`]), when a run
    /// asks for them: the board does not see these itself.
    #[cfg_attr(feature = "snapshot", serde(default))]
    pub dma_watch: Option<Vec<DmaWatch>>,
    /// Writes that drive or reconfigure chosen pins, when somebody asks for them.
    pub pin_watch: Option<crate::pinwatch::PinWatch>,
    /// Pins the software has driven.
    driven: crate::driven::Driven,
}

/// One GPDMA access of the access log ([`crate::reset::logged`]): time, address, bytes, write.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct DmaWatch {
    pub at: Ps,
    pub addr: u32,
    pub len: usize,
    pub write: bool,
}

/// One register access in the peripheral trace (REQ-SIM-041).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct TraceEntry {
    pub at: Ps,
    pub master: Master,
    pub addr: u32,
    pub size: u8,
    pub write: bool,
    /// Value written, or value read.
    pub value: u32,
}

/// Clone gives an independent snapshot (the `Diag` sink is shared).
///
/// Serialised state is canonical: blocks the lazy step left behind are brought to `now` in a
/// copy first (see [`Lpc4350::settle`]), so a snapshot does not depend on the run_until call
/// pattern or on eager/lazy mode.
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Deserialize))]
// ENGMODEL-LINKS: IF-LPC43XX-PERIPH
pub struct Lpc4350 {
    pub p: Periphs,
    pub gpdma: Gpdma,
    now: Ps,
    last_irqs: (u64, u32),
    /// (capacity, entries) when tracing is on.
    trace: Option<(usize, Vec<TraceEntry>)>,
    /// Per-block next-event cache (see `NB`): `clean` bit i = `nx[i]` is current.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    nx: [Cell<Option<Ps>>; NB],
    #[cfg_attr(feature = "snapshot", serde(skip))]
    clean: Cell<u32>,
    /// The earliest of `nx`, current while `clean` has every block.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    nx_min: Cell<Option<Ps>>,
    /// All interrupt lines with the USB levels they were put together for, current while
    /// `irq_src` is empty.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    irq_all: Cell<((u64, u32), u8)>,
    /// Interrupt sources (see `NS`) whose levels may have changed since they were cached.
    #[cfg_attr(feature = "snapshot", serde(skip, default = "all_dirty"))]
    irq_src: Cell<u64>,
    /// Cached (M4, M0APP) contribution of each interrupt source.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    irq_contrib: [Cell<(u64, u32)>; NS],
    /// A register access or input happened: the next step must run in full.
    #[cfg_attr(feature = "snapshot", serde(skip, default = "yes"))]
    poke: Cell<bool>,
    /// USB interrupt levels at the last step (USB changes outside chip calls).
    #[cfg_attr(feature = "snapshot", serde(skip))]
    usb_seen: Cell<u8>,
    /// Debug/reference mode: advance every block at every step and recompute all interrupt
    /// levels (the behaviour the caches must reproduce exactly).
    #[cfg_attr(feature = "snapshot", serde(skip))]
    eager: bool,
    /// Times `run_until` saw the same event time twice and forced a full step (diagnostic; a
    /// correct cache needs this only for same-time cascades).
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pub stalls: u64,
}

/// Stands in for every peer and for memory during a settle step and records any use.
#[cfg(feature = "snapshot")]
#[derive(Default)]
struct SettleProbe {
    used: Cell<bool>,
}
#[cfg(feature = "snapshot")]
impl SettleProbe {
    // TRLC-LINKS: REQ-SIM-020
    fn hit(&self) {
        self.used.set(true);
    }
}
#[cfg(feature = "snapshot")]
impl Ext for SettleProbe {
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-020
    fn sd_card(&mut self) -> Option<&mut dyn SdCard> {
        Some(self)
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-020
    fn ssp_peer(&mut self, _n: u8) -> Option<&mut dyn SpiPeer> {
        Some(self)
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-020
    fn spifi_flash(&mut self) -> Option<&mut dyn SerialFlash> {
        Some(self)
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-020
    fn i2c_target(&mut self, _bus: u8, _addr7: u8) -> Option<&mut dyn I2cTarget> {
        Some(self)
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-020
    fn adc_input_mv(&mut self, _adc: u8, _ch: u8) -> u32 {
        self.hit();
        0
    }
}
#[cfg(feature = "snapshot")]
impl DmaBus for SettleProbe {
    // TRLC-LINKS: REQ-SIM-020
    fn dma_read(&mut self, addr: u32, _buf: &mut [u8]) -> Result<(), BusError> {
        self.hit();
        Err(BusError { addr })
    }
    // TRLC-LINKS: REQ-SIM-020
    fn dma_write(&mut self, addr: u32, _data: &[u8]) -> Result<(), BusError> {
        self.hit();
        Err(BusError { addr })
    }
}
#[cfg(feature = "snapshot")]
impl SpiPeer for SettleProbe {
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-020
    fn select(&mut self, _at: Ps, _selected: bool) {
        self.hit();
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-020
    fn exchange(&mut self, _: sim_core::signal::SpiWord) -> u32 {
        self.hit();
        0
    }
}
#[cfg(feature = "snapshot")]
impl SdCard for SettleProbe {
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-020
    fn command(&mut self, _at: Ps, _index: u8, _arg: u32) -> crate::ext::SdCmdResult {
        self.hit();
        crate::ext::SdCmdResult::r48(0)
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-020
    fn read_data(&mut self, _at: Ps, _b: &mut [u8]) -> Result<(), crate::ext::SdDataError> {
        self.hit();
        Ok(())
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-020
    fn write_data(&mut self, _at: Ps, _d: &[u8]) -> Result<Ps, crate::ext::SdDataError> {
        self.hit();
        Ok(0)
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-020
    fn read_access_ps(&self) -> Ps {
        self.hit();
        0
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-020
    fn present(&self) -> bool {
        self.hit();
        true
    }
}
#[cfg(feature = "snapshot")]
impl SerialFlash for SettleProbe {
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-020
    fn transfer(&mut self, _at: Ps, _x: crate::ext::FlashXfer<'_>) {
        self.hit();
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-020
    fn busy(&self, _at: Ps) -> bool {
        self.hit();
        false
    }
}
#[cfg(feature = "snapshot")]
impl I2cTarget for SettleProbe {
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-020
    fn event(&mut self, _at: Ps, _ev: sim_core::signal::I2cEvent, _out: &mut u8) -> bool {
        self.hit();
        false
    }
}

#[cfg(feature = "snapshot")]
impl serde::Serialize for Lpc4350 {
    // TRLC-LINKS: REQ-SIM-020
    fn serialize<S: serde::Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        // Same fields, same order as the derived Deserialize.
        #[derive(serde::Serialize)]
        struct Repr<'a> {
            p: &'a Periphs,
            gpdma: &'a Gpdma,
            now: &'a Ps,
            last_irqs: &'a (u64, u32),
            trace: &'a Option<(usize, Vec<TraceEntry>)>,
        }
        let settled;
        let c = match self.settled_copy() {
            Some(c) => {
                settled = c;
                &settled
            }
            None => self,
        };
        Repr {
            p: &c.p,
            gpdma: &c.gpdma,
            now: &c.now,
            last_irqs: &c.last_irqs,
            trace: &c.trace,
        }
        .serialize(s)
    }
}

// TRLC-LINKS: REQ-SIM-020
#[cfg(feature = "snapshot")]
fn all_dirty() -> Cell<u64> {
    Cell::new(u64::MAX)
}
// TRLC-LINKS: REQ-SIM-020
#[cfg(feature = "snapshot")]
fn yes() -> Cell<bool> {
    Cell::new(true)
}

/// Interrupt sources: 0-23 as the timed blocks (`NB`), 24 CREG events, 25 GPDMA, 26 GPIO pin and
/// group interrupts, 27 event router, 28-29 USB0/1.
const NS: usize = 30;
const S_CREG: usize = 24;
const S_GPDMA: usize = 25;
const S_GPIO: usize = 26;
const S_EVR: usize = 27;
const S_USB: usize = 28;

use std::cell::Cell;

/// Timed blocks with a cached next event: 0-3 UARTs, 4-5 SSP, 6-9 timers, 10 RIT, 11 SCT,
/// 12-13 I2C, 14-15 ADC, 16 WWDT, 17 RTC, 18 ATIMER, 19 SD/MMC, 20 LCD, 21 SPIFI, 22-23 I2S.
/// USB (driven by the board directly), GPDMA, PLL lock and SD busy are computed every time.
const NB: usize = 24;
/// `clean` with every block's cache current.
const ALL_BLOCKS: u32 = (1 << NB) - 1;
const B_UART: usize = 0;
const B_SSP: usize = 4;
const B_TIMER: usize = 6;
const B_RIT: usize = 10;
const B_SCT: usize = 11;
const B_I2C: usize = 12;
const B_ADC: usize = 14;
const B_WWDT: usize = 16;
const B_RTC: usize = 17;
const B_ATIMER: usize = 18;
const B_SDMMC: usize = 19;
const B_LCD: usize = 20;
const B_SPIFI: usize = 21;
const B_I2S: usize = 22;

/// Cache slots of the timed blocks with a single instance.
const SINGLE_SLOTS: [(Blk, usize); 8] = [
    (Blk::Rit, B_RIT),
    (Blk::Sct, B_SCT),
    (Blk::Wwdt, B_WWDT),
    (Blk::Rtc, B_RTC),
    (Blk::Atimer, B_ATIMER),
    (Blk::Sdmmc, B_SDMMC),
    (Blk::Lcd, B_LCD),
    (Blk::Spifi, B_SPIFI),
];

// TRLC-LINKS: REQ-SIM-021
/// Cache slot of a register block, if it is timed.
fn cache_slot(b: Blk) -> Option<usize> {
    match b {
        Blk::Uart(n) => Some(B_UART + n),
        Blk::Ssp(n) => Some(B_SSP + n),
        Blk::Timer(n) => Some(B_TIMER + n),
        Blk::I2c(n) => Some(B_I2C + n),
        Blk::Adc(n) => Some(B_ADC + n),
        Blk::I2s(n) => Some(B_I2S + n),
        other => SINGLE_SLOTS.iter().find(|e| e.0 == other).map(|e| e.1),
    }
}

/// Next event of each cached block, by cache slot (see `NB`).
const BLOCK_NEXT: [fn(&Periphs) -> Option<Ps>; NB] = [
    |p| p.uart[0].next_event(),
    |p| p.uart[1].next_event(),
    |p| p.uart[2].next_event(),
    |p| p.uart[3].next_event(),
    |p| p.ssp[0].next_event(),
    |p| p.ssp[1].next_event(),
    |p| p.timer[0].next_event(),
    |p| p.timer[1].next_event(),
    |p| p.timer[2].next_event(),
    |p| p.timer[3].next_event(),
    |p| p.rit.next_event(),
    |p| p.sct.next_event(),
    |p| p.i2c[0].next_event(),
    |p| p.i2c[1].next_event(),
    |p| p.adc[0].next_event(),
    |p| p.adc[1].next_event(),
    |p| p.wwdt.next_event(),
    |p| p.rtc.next_event(),
    |p| p.atimer.next_event(),
    |p| p.sdmmc.next_event(),
    |p| p.lcd.next_event(),
    |p| p.spifi.next_event(),
    |p| p.i2s[0].next_event(),
    |p| p.i2s[1].next_event(),
];

/// What the GPDMA sees: chip registers + external memory.
struct ChipPort<'a> {
    p: &'a mut Periphs,
    mem: &'a mut dyn DmaBus,
    now: Ps,
    ext: &'a mut dyn Ext,
}

type RegRead = fn(&mut Periphs, &Access, u32, u8) -> u32;
type RegWrite = fn(&mut Periphs, &Access, (u32, u8), u32);

/// Register reads of the blocks the GPDMA and the cores reach (stubs aside).
const REG_READS: [(Blk, RegRead); 39] = [
    (Blk::Cgu, |p, a, off, size| p.clocks.cgu.read(a, off, size)),
    (Blk::Ccu1, |p, a, off, size| {
        p.clocks.ccu1.read(a, off, size)
    }),
    (Blk::Ccu2, |p, a, off, size| {
        p.clocks.ccu2.read(a, off, size)
    }),
    (Blk::Rgu, |p, a, off, size| p.rgu.read(a, off, size)),
    (Blk::Creg, |p, a, off, size| p.creg.read(a, off, size)),
    (Blk::Scu, |p, a, off, size| p.scu.read(a, off, size)),
    (Blk::GpioPort, |p, a, off, size| {
        p.gpio.port_read((a, &p.scu), off, size)
    }),
    (Blk::Pint, |p, a, off, size| {
        p.gpio.pint_read((a, &p.scu), off, size)
    }),
    (Blk::Gint(0), |p, a, off, size| {
        p.gpio.gint_read((a, &p.scu), 0, (off, size))
    }),
    (Blk::Gint(1), |p, a, off, size| {
        p.gpio.gint_read((a, &p.scu), 1, (off, size))
    }),
    (Blk::Uart(0), |p, a, off, size| p.uart[0].read(a, off, size)),
    (Blk::Uart(1), |p, a, off, size| p.uart[1].read(a, off, size)),
    (Blk::Uart(2), |p, a, off, size| p.uart[2].read(a, off, size)),
    (Blk::Uart(3), |p, a, off, size| p.uart[3].read(a, off, size)),
    (Blk::Ssp(0), |p, a, off, size| p.ssp[0].read(a, off, size)),
    (Blk::Ssp(1), |p, a, off, size| p.ssp[1].read(a, off, size)),
    (Blk::Timer(0), |p, a, off, size| {
        p.timer[0].read(a, off, size)
    }),
    (Blk::Timer(1), |p, a, off, size| {
        p.timer[1].read(a, off, size)
    }),
    (Blk::Timer(2), |p, a, off, size| {
        p.timer[2].read(a, off, size)
    }),
    (Blk::Timer(3), |p, a, off, size| {
        p.timer[3].read(a, off, size)
    }),
    (Blk::Rit, |p, a, off, size| p.rit.read(a, off, size)),
    (Blk::Sdmmc, |p, a, off, size| p.sdmmc.read(a, off, size)),
    (Blk::Emc, |p, a, off, size| p.emc.read(a, off, size)),
    (Blk::Lcd, |p, a, off, size| p.lcd.read(a, off, size)),
    (Blk::Spifi, |p, a, off, size| p.spifi.read(a, off, size)),
    (Blk::I2s(0), |p, a, off, size| p.i2s[0].read(a, off, size)),
    (Blk::I2s(1), |p, a, off, size| p.i2s[1].read(a, off, size)),
    (Blk::Sct, |p, a, off, size| p.sct.read(a, off, size)),
    (Blk::Gima, |p, a, off, size| p.gima.read(a, off, size)),
    (Blk::I2c(0), |p, a, off, size| p.i2c[0].read(a, off, size)),
    (Blk::I2c(1), |p, a, off, size| p.i2c[1].read(a, off, size)),
    (Blk::Adc(0), |p, a, off, size| p.adc[0].read(a, off, size)),
    (Blk::Adc(1), |p, a, off, size| p.adc[1].read(a, off, size)),
    (Blk::Wwdt, |p, a, off, size| p.wwdt.read(a, off, size)),
    (Blk::Rtc, |p, a, off, size| p.rtc.read(a, off, size)),
    (Blk::Atimer, |p, a, off, size| p.atimer.read(a, off, size)),
    (Blk::EventRouter, |p, a, off, size| p.evr.read(a, off, size)),
    (Blk::Usb(0), |p, a, off, size| p.usb[0].read(a, off, size)),
    (Blk::Usb(1), |p, a, off, size| p.usb[1].read(a, off, size)),
];

/// Register writes of those blocks, with the follow-up a write needs.
const REG_WRITES: [(Blk, RegWrite); 39] = [
    (Blk::Cgu, |p, a, (off, size), value| {
        p.clocks.cgu.write(a, (off, size), value);
        p.clocks.bump();
    }),
    (Blk::Ccu1, |p, a, (off, size), value| {
        p.clocks.ccu1.write(a, (off, size), value);
        p.clocks.bump();
    }),
    (Blk::Ccu2, |p, a, (off, size), value| {
        p.clocks.ccu2.write(a, (off, size), value);
        p.clocks.bump();
    }),
    (Blk::Rgu, |p, a, (off, size), value| {
        p.rgu.write(a, (off, size), value)
    }),
    (Blk::Creg, |p, a, (off, size), value| {
        p.creg.write(a, (off, size), value);
        p.clocks.bump(); // CREG6 EMC_CLK_SEL feeds the EMC clock
    }),
    (Blk::Scu, |p, a, (off, size), value| {
        p.scu.write(a, (off, size), value);
        p.gpio.sync_scu(a.now, &p.scu);
    }),
    (Blk::GpioPort, |p, a, (off, size), value| {
        p.gpio.port_write((a, &p.scu), (off, size), value)
    }),
    (Blk::Pint, |p, a, (off, size), value| {
        p.gpio.pint_write((a, &p.scu), (off, size), value)
    }),
    (Blk::Gint(0), |p, a, (off, size), value| {
        p.gpio.gint_write((a, &p.scu), (0, off, size), value)
    }),
    (Blk::Gint(1), |p, a, (off, size), value| {
        p.gpio.gint_write((a, &p.scu), (1, off, size), value)
    }),
    (Blk::Uart(0), |p, a, (off, size), value| {
        p.uart[0].write(a, (off, size), value)
    }),
    (Blk::Uart(1), |p, a, (off, size), value| {
        p.uart[1].write(a, (off, size), value)
    }),
    (Blk::Uart(2), |p, a, (off, size), value| {
        p.uart[2].write(a, (off, size), value)
    }),
    (Blk::Uart(3), |p, a, (off, size), value| {
        p.uart[3].write(a, (off, size), value)
    }),
    (Blk::Ssp(0), |p, a, (off, size), value| {
        p.ssp[0].write(a, (off, size), value)
    }),
    (Blk::Ssp(1), |p, a, (off, size), value| {
        p.ssp[1].write(a, (off, size), value)
    }),
    (Blk::Timer(0), |p, a, (off, size), value| {
        p.timer[0].write(a, (off, size), value)
    }),
    (Blk::Timer(1), |p, a, (off, size), value| {
        p.timer[1].write(a, (off, size), value)
    }),
    (Blk::Timer(2), |p, a, (off, size), value| {
        p.timer[2].write(a, (off, size), value)
    }),
    (Blk::Timer(3), |p, a, (off, size), value| {
        p.timer[3].write(a, (off, size), value)
    }),
    (Blk::Rit, |p, a, (off, size), value| {
        p.rit.write(a, (off, size), value)
    }),
    (Blk::Sdmmc, |p, a, (off, size), value| {
        p.sdmmc.write(a, (off, size), value)
    }),
    (Blk::Emc, |p, a, (off, size), value| {
        p.emc.write(a, (off, size), value)
    }),
    (Blk::Lcd, |p, a, (off, size), value| {
        p.lcd.write(a, (off, size), value)
    }),
    (Blk::Spifi, |p, a, (off, size), value| {
        p.spifi.write(a, (off, size), value)
    }),
    (Blk::I2s(0), |p, a, (off, size), value| {
        p.i2s[0].write(a, (off, size), value)
    }),
    (Blk::I2s(1), |p, a, (off, size), value| {
        p.i2s[1].write(a, (off, size), value)
    }),
    (Blk::Sct, |p, a, (off, size), value| {
        p.sct.write(a, (off, size), value)
    }),
    (Blk::Gima, |p, a, (off, size), value| {
        p.gima.write(a, (off, size), value)
    }),
    (Blk::I2c(0), |p, a, (off, size), value| {
        p.i2c[0].write(a, (off, size), value)
    }),
    (Blk::I2c(1), |p, a, (off, size), value| {
        p.i2c[1].write(a, (off, size), value)
    }),
    (Blk::Adc(0), |p, a, (off, size), value| {
        p.adc[0].write(a, (off, size), value)
    }),
    (Blk::Adc(1), |p, a, (off, size), value| {
        p.adc[1].write(a, (off, size), value)
    }),
    (Blk::Wwdt, |p, a, (off, size), value| {
        p.wwdt.write(a, (off, size), value)
    }),
    (Blk::Rtc, |p, a, (off, size), value| {
        p.rtc.write(a, (off, size), value)
    }),
    (Blk::Atimer, |p, a, (off, size), value| {
        p.atimer.write(a, (off, size), value)
    }),
    (Blk::EventRouter, |p, a, (off, size), value| {
        p.evr.write(a, (off, size), value)
    }),
    (Blk::Usb(0), |p, a, (off, size), value| {
        p.usb[0].write(a, (off, size), value)
    }),
    (Blk::Usb(1), |p, a, (off, size), value| {
        p.usb[1].write(a, (off, size), value)
    }),
];

/// What an RGU reset output resets in `Periphs` (UM10503 Table 175).
type ResetFn = fn(&mut Periphs, Ps);

const RESET_ACTIONS: [(u8, ResetFn); 28] = [
    (out::CORE, |p, _| {
        p.clocks.reset();
        p.clock_gen = u64::MAX;
    }),
    (out::SCU, |p, _| p.scu.reset()),
    (out::CREG, |p, _| p.creg.reset()),
    (out::GPIO, |p, now| p.gpio.reset(now, &p.scu)),
    (out::UART0, |p, _| p.uart[0].reset()),
    (out::UART1, |p, _| p.uart[1].reset()),
    (out::UART2, |p, _| p.uart[2].reset()),
    (out::UART3, |p, _| p.uart[3].reset()),
    (out::SSP0, |p, _| p.ssp[0].reset()),
    (out::SSP1, |p, _| p.ssp[1].reset()),
    (out::TIMER0, |p, now| p.timer[0].reset(now)),
    (out::TIMER1, |p, now| p.timer[1].reset(now)),
    (out::TIMER2, |p, now| p.timer[2].reset(now)),
    (out::TIMER3, |p, now| p.timer[3].reset(now)),
    (out::RITIMER, |p, now| p.rit.reset(now)),
    (out::SCT, |p, now| p.sct.reset(now)),
    (out::I2C0, |p, _| p.i2c[0].reset()),
    (out::I2C1, |p, _| p.i2c[1].reset()),
    (out::ADC0, |p, _| p.adc[0].reset()),
    (out::ADC1, |p, _| p.adc[1].reset()),
    (out::WWDT, |p, _| {
        let clear = p.wwdt.opts.clear_wdtof;
        p.wwdt.reset(!clear)
    }),
    (out::SDIO, |p, _| p.sdmmc.reset()),
    (out::EMC, |p, _| p.emc.reset()),
    (out::LCD, |p, _| p.lcd.reset()),
    (out::SPIFI, |p, _| p.spifi.reset()),
    (out::I2S, |p, _| {
        p.i2s[0].reset();
        p.i2s[1].reset();
    }),
    (out::USB0, |p, _| p.usb[0].chip_reset()),
    (out::USB1, |p, _| p.usb[1].chip_reset()),
];

/// The stub block each remaining reset output resets.
const STUB_RESETS: [(u8, &str); 9] = [
    (out::MOTOCONPWM, "MCPWM"),
    (out::QEI, "QEI"),
    (out::DAC, "DAC"),
    (out::CAN0, "C_CAN0"),
    (out::CAN1, "C_CAN1"),
    (out::SGPIO, "SGPIO"),
    (out::SPI, "SPI"),
    (out::ADCHS, "ADCHS"),
    (out::ETHERNET, "ETHERNET"),
];

/// A DMA request source behind the DMAMUX.
#[derive(Clone, Copy)]
enum DmaSrc {
    None,
    /// Timer n, match channel m.
    Timer(usize, usize),
    /// UART n, receive side when true.
    Uart(usize, bool),
    /// SSP n, receive side when true.
    Ssp(usize, bool),
    /// I2S n, request 1 or 2.
    I2s(usize, u8),
    /// SCT request k.
    Sct(usize),
    /// ADC n.
    Adc(usize),
}

/// DMAMUX: the source of each GPDMA request line for each selection (UM10503 Table 327).
const DMAMUX: [[DmaSrc; 4]; 16] = {
    use DmaSrc::*;
    [
        [None, None, None, Timer(3, 1)],
        [Timer(0, 0), Uart(0, false), None, None],
        [Timer(0, 1), Uart(0, true), None, None],
        [Timer(1, 0), Uart(1, false), I2s(1, 1), Ssp(1, false)],
        [Timer(1, 1), Uart(1, true), I2s(1, 2), Ssp(1, true)],
        [Timer(2, 0), Uart(2, false), Ssp(1, false), None],
        [Timer(2, 1), Uart(2, true), Ssp(1, true), None],
        [Timer(3, 0), Uart(3, false), Sct(0), None],
        [Timer(3, 1), Uart(3, true), Sct(1), None],
        [Ssp(0, true), I2s(0, 1), Sct(1), None],
        [Ssp(0, false), I2s(0, 2), Sct(0), None],
        [Ssp(1, true), None, Uart(0, false), None],
        [Ssp(1, false), None, Uart(0, true), None],
        [Adc(0), None, Ssp(1, true), Uart(3, true)],
        [Adc(1), None, Ssp(1, false), Uart(3, false)],
        [None, None, None, Timer(3, 0)],
    ]
};

// TRLC-LINKS: REQ-SIM-008
/// The source on request line `line` with DMAMUX selection `sel`.
fn dma_source(line: u8, sel: u8) -> DmaSrc {
    let row = DMAMUX.get(line as usize);
    row.and_then(|r| r.get(sel as usize))
        .copied()
        .unwrap_or(DmaSrc::None)
}

impl Periphs {
    // TRLC-LINKS: REQ-SIM-008
    fn uart_index(n: usize) -> usize {
        n
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Request line state after DMAMUX (Table 327).
    fn dma_line(&self, line: u8) -> (bool, bool) {
        match dma_source(line, self.creg.dmamux_sel(line)) {
            DmaSrc::None => (false, false),
            DmaSrc::Timer(n, m) => (false, self.timer[n].dma_req(m)),
            DmaSrc::Uart(n, rx) => (false, self.uart_dma_req(n, rx)),
            DmaSrc::Ssp(n, rx) => self.ssp_dma_req(n, rx),
            DmaSrc::I2s(n, k) => (false, self.i2s_dma_req(n, k)),
            DmaSrc::Sct(k) => (false, self.sct.dma_req(k)),
            DmaSrc::Adc(n) => (false, self.adc[n].dma_req()),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DMA request of UART n (receive or transmit side).
    fn uart_dma_req(&self, n: usize, rx: bool) -> bool {
        let u = &self.uart[Self::uart_index(n)];
        if rx {
            u.dma_rx_req()
        } else {
            u.dma_tx_req()
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DMA request 1 or 2 of I2S n.
    fn i2s_dma_req(&self, n: usize, k: u8) -> bool {
        if k == 1 {
            self.i2s[n].dma_req1()
        } else {
            self.i2s[n].dma_req2()
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Single and burst request of SSP n (receive or transmit side).
    fn ssp_dma_req(&self, n: usize, rx: bool) -> (bool, bool) {
        let s = &self.ssp[n];
        if rx {
            (s.dma_rx_sreq(), s.dma_rx_breq())
        } else {
            (s.dma_tx_sreq(), s.dma_tx_breq())
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn dma_done(&mut self, line: u8) {
        match dma_source(line, self.creg.dmamux_sel(line)) {
            DmaSrc::Timer(n, m) => self.timer[n].dma_done(m),
            DmaSrc::Sct(k) => self.sct.dma_done(k),
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Register read of an on-chip block (no catch-up; the caller has done it).
    fn reg_read(&mut self, a: &Access, addr: u32, size: u8) -> Option<u32> {
        let (b, off) = decode(addr)?;
        let page = page_info(addr);
        let stopped = page.clock.filter(|br| !self.clocks.branch_running(*br));
        if let Some(br) = stopped {
            self.diag.misuse(
                a.now,
                "CHIP",
                format!("read of {addr:#010x} with {} stopped", br.name),
            );
            return Some(0);
        }
        if let Blk::Stub(i) = b {
            return Some(self.stubs[i].read(a, off, size));
        }
        let f = page
            .read
            .expect("GPDMA registers are not reachable from the GPDMA itself");
        Some(f(self, a, off, size))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// The register-interface branch clock of block `b`, if it has one and it is stopped.
    fn stopped_clock(&self, b: Blk) -> Option<Branch> {
        reg_clock(b).filter(|br| !self.clocks.branch_running(*br))
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-016
    /// The M0 is out of reset, but its branch clock is off (CLK_M4_M0APP, UM10503 Table 154):
    /// it stands still until the clock runs.
    fn m0_without_clock(&self) -> bool {
        !self.clocks.branch_running(branch::M4_M0APP) && !self.rgu.m0app_held()
    }

    // TRLC-LINKS: REQ-SIM-008
    fn reg_write(&mut self, a: &Access, (addr, size): (u32, u8), value: u32) -> bool {
        let Some((b, off)) = decode(addr) else {
            return false;
        };
        if let Some(br) = self.stopped_clock(b) {
            self.diag.misuse(
                a.now,
                "CHIP",
                format!("write of {addr:#010x} with {} stopped: ignored", br.name),
            );
            return true;
        }
        if let Blk::Stub(i) = b {
            self.stubs[i].write(a, (off, size), value);
            return true;
        }
        let pads = (&self.scu, &self.gpio);
        let watch = self.pin_watch.as_ref();
        let before = watch.and_then(|w| w.before(addr, pads));
        let m0_stood = self.m0_without_clock();
        let f = REG_WRITES.iter().find(|e| e.0 == b).map(|e| e.1);
        f.expect("GPDMA registers are not reachable from the GPDMA itself")(
            self,
            a,
            (off, size),
            value,
        );
        if self.m0_without_clock() && !m0_stood {
            self.diag.misuse(
                a.now,
                "CHIP",
                "the M0 is out of reset with M4_M0APP stopped: it does not execute",
            );
        }
        if matches!(b, Blk::Scu | Blk::GpioPort | Blk::Ssp(_) | Blk::I2s(_)) {
            self.look_at_pins(a.now);
        }
        if let (Some(w), Some(before)) = (self.pin_watch.as_mut(), before) {
            w.after(a, ((addr, size), value), (&before, &self.scu, &self.gpio));
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-110
    /// Note the pins the software drives now.
    fn look_at_pins(&mut self, now: Ps) {
        let roles = crate::driven::Roles {
            ssp_master: [0, 1].map(|n| self.ssp[n].master()),
            i2s_rx_slave: [0, 1].map(|n| self.i2s[n].rx_slave()),
            i2s_tx_slave: [0, 1].map(|n| self.i2s[n].tx_slave()),
        };
        self.driven.look(now, (&self.scu, &self.gpio.dir), roles);
    }

    // TRLC-LINKS: REQ-SIM-110
    /// The pins the software has driven so far (`driven.rs` names what is not seen).
    pub fn driven_pins(&self) -> Vec<sim_core::driven::DrivenPin> {
        self.driven.pins()
    }

    // TRLC-LINKS: REQ-SIM-012
    /// Push the clock tree into the blocks if it changed.
    fn push_clocks(&mut self, now: Ps) {
        if self.clock_gen == self.clocks.generation() {
            return;
        }
        self.clock_gen = self.clocks.generation();
        self.push_serial_clocks();
        self.push_timer_clocks(now);
        // 32 kHz oscillator runs when CREG0 PD32KHZ = 0 and RESET32KHZ = 0 (Table 94).
        let osc = self.clocks.cgu.ext.osc32k_hz;
        let on = self.creg.creg0 & 0xC == 0 && osc != 0;
        self.rtc.set_clock(now, on.then_some(osc));
        self.atimer.set_clock(now, on.then_some(osc));
        self.sdmmc.set_clock(self.clocks.branch_hz(branch::SDIO));
        self.push_emc_clock(now);
        self.spifi.set_clock(self.clocks.branch_hz(branch::SPIFI));
        self.push_av_clocks();
    }

    // TRLC-LINKS: REQ-SIM-012
    /// UART and SSP function clocks.
    fn push_serial_clocks(&mut self) {
        for (i, u) in self.uart.iter_mut().enumerate() {
            u.set_pclk(self.clocks.branch_hz(UART_FUNC[i]));
        }
        self.ssp[0].set_pclk(self.clocks.branch_hz(branch::APB0_SSP0));
        self.ssp[1].set_pclk(self.clocks.branch_hz(branch::APB2_SSP1));
    }

    // TRLC-LINKS: REQ-SIM-012
    /// Timer, RIT, SCT, I2C and ADC clocks.
    fn push_timer_clocks(&mut self, now: Ps) {
        let tb = [
            branch::M4_TIMER0,
            branch::M4_TIMER1,
            branch::M4_TIMER2,
            branch::M4_TIMER3,
        ];
        for (i, t) in self.timer.iter_mut().enumerate() {
            t.set_pclk(now, self.clocks.branch_hz(tb[i]));
        }
        self.rit
            .set_pclk(now, self.clocks.branch_hz(branch::M4_RITIMER));
        self.sct
            .set_clock(now, self.clocks.branch_hz(branch::M4_SCT));
        self.i2c[0].set_clock(self.clocks.branch_hz(branch::APB1_I2C0));
        self.i2c[1].set_clock(self.clocks.branch_hz(branch::APB3_I2C1));
        self.adc[0].set_clock(self.clocks.branch_hz(branch::APB3_ADC0));
        self.adc[1].set_clock(self.clocks.branch_hz(branch::APB3_ADC1));
    }

    // TRLC-LINKS: REQ-SIM-012
    /// EMC_CCLK: BASE_M4_CLK, halved when CREG6.EMC_CLK_SEL = 1 (Table 101); the CCU1
    /// EMCDIV branch divider must agree (Table 160 remark).
    fn push_emc_clock(&mut self, now: Ps) {
        let div2 = self.creg.emc_clk_div2();
        if div2 != ((self.clocks.ccu1.cfg(branch::M4_EMCDIV.off) >> 5) & 7 == 1) {
            self.diag.misuse(
                now,
                "EMC",
                "CREG6.EMC_CLK_SEL and CLK_M4_EMCDIV divider disagree",
            );
        }
        let f = self
            .clocks
            .branch_hz(branch::M4_EMC)
            .map(|f| if div2 { f / 2 } else { f });
        self.emc.set_clock(f);
    }

    // TRLC-LINKS: REQ-SIM-012
    /// I2S (APB1 and BASE_AUDIO) and LCD clocks.
    fn push_av_clocks(&mut self) {
        let (ip, ia) = (
            self.clocks.branch_hz(branch::APB1_I2S),
            self.clocks.base_hz(Base::Audio),
        );
        for i in self.i2s.iter_mut() {
            i.set_clocks(ip, ia);
        }
        // LCD CCLK = BASE_LCD_CLK; LCDCLKIN = the GP_CLKIN pin (Table 708).
        let gp = self.clocks.cgu.ext.gp_clkin_hz;
        self.lcd
            .set_clocks(self.clocks.base_hz(Base::Lcd), (gp != 0).then_some(gp));
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Apply pending RGU reset outputs to the blocks; keep them for the board.
    /// Returns true if the GPDMA (outside `Periphs`) must be reset too.
    fn apply_resets(&mut self, now: Ps) -> bool {
        let pending = self.rgu.take_pending();
        let mut dma = false;
        for r in pending {
            if r.active {
                dma |= self.reset_subtree(now, r.output);
            }
            self.resets.push(r);
        }
        dma
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Reset every block under reset output `o`; true if that includes the GPDMA.
    fn reset_subtree(&mut self, now: Ps, o: u8) -> bool {
        let mut sub = Rgu::subtree(o);
        // Tables 165 and 167 put BUS_RST and SCU_RST below PERIPH_RST
        if o == out::PERIPH && self.wwdt.opts.full {
            sub.extend([out::BUS, out::SCU]);
        }
        for &x in &sub {
            self.reset_block(now, x);
        }
        if o == out::CORE && self.wwdt.opts.full {
            self.reset_rgu(out::CORE);
        }
        sub.contains(&out::DMA)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Reset output `o` and what is below it, from outside the RGU's registers; true if that
    /// includes the GPDMA.
    pub(crate) fn reset_outputs(&mut self, now: Ps, o: u8) -> bool {
        self.rgu.take_pending();
        self.reset_subtree(now, o)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The RGU over a chip reset caused by output `o`: its reset values (Table 166), or, by
    /// option, its registers with the cause recorded; the M0s held either way (Table 169).
    fn reset_rgu(&mut self, o: u8) {
        if self.wwdt.opts.rgu_keeps_cause {
            self.rgu.hardware_reset(o);
            self.rgu.hold_m0();
        } else {
            self.rgu.power_on();
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// What only a power-on reset clears (Table 166 priority 0): CREG0, WDTOF, the alarm
    /// timer, the event router, the RGU and the RTC.
    pub(crate) fn power_on(&mut self, now: Ps) {
        let d = self.diag.clone();
        self.creg = Creg::new(d.clone());
        self.atimer = AlarmTimer::new(d.clone());
        self.evr = EventRouter::new(d);
        self.rtc.power_on(now);
        self.wwdt.reset(false);
        self.rgu.power_on();
        self.clock_gen = u64::MAX;
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn take_watchdog_cause(&mut self) -> Option<WdtCause> {
        self.wdt_cause.take()
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Reset outputs the board has not taken yet.
    pub(crate) fn resets(&self) -> &[ResetOut] {
        &self.resets
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-012
    /// The stopped register-interface clock of the block at `addr`.
    pub(crate) fn unclocked(&self, addr: u32) -> Option<&'static str> {
        if addr & !0xFFF == 0x4000_2000 {
            let b = branch::M4_DMA;
            return (!self.clocks.branch_running(b)).then_some(b.name);
        }
        let (b, _) = decode(addr)?;
        self.stopped_clock(b).map(|br| br.name)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn reset_block(&mut self, now: Ps, o: u8) {
        if let Some(&(_, f)) = RESET_ACTIONS.iter().find(|e| e.0 == o) {
            f(self, now);
            return;
        }
        // Remaining stubs reset with their outputs where they have one.
        let Some(&(_, n)) = STUB_RESETS.iter().find(|e| e.0 == o) else {
            return;
        };
        if let Some(s) = self.stubs.iter_mut().find(|s| s.name == n) {
            s.reset();
        }
    }
}

impl Periphs {
    // TRLC-LINKS: REQ-SIM-021
    /// Advance the due blocks (bit i of `due` = cache slot i) to `now` in the fixed order:
    /// peer-ordered events, slots 0-15, GIMA, slots 16-18, event router inputs, watchdog
    /// reset, slots 19-23, USB. True if GIMA or a watchdog reset changed other blocks.
    fn step_blocks(&mut self, now: Ps, due: u32, io: &mut Io<'_>) -> bool {
        if due & SSP_SLOTS != 0 {
            self.sync_routes();
        }
        if due & PEER_SLOTS != 0 {
            self.run_peer_events(now, io);
        }
        self.advance_slots(0..B_WWDT, (now, due), io);
        let gima_hit = self.update_gima(now);
        self.advance_slots(B_WWDT..B_SDMMC, (now, due), io);
        self.route_event_inputs();
        let reset = self.watchdog_reset(now);
        self.advance_slots(B_SDMMC..NB, (now, due), io);
        for u in self.usb.iter_mut() {
            u.advance(now, &mut *io.mem);
        }
        gima_hit || reset
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Advance the due blocks of the cache slots in `slots`, in slot order.
    fn advance_slots(
        &mut self,
        slots: std::ops::Range<usize>,
        (now, due): (Ps, u32),
        io: &mut Io<'_>,
    ) {
        for i in slots.filter(|i| due >> i & 1 != 0) {
            ADVANCE[i](self, now, io);
        }
    }

    // TRLC-LINKS: REQ-SIM-021, REQ-SIM-017
    /// Blocks with a synchronous external peer (SSP0/1, I2C0/1, SD/MMC, SPIFI): process their
    /// due events one at a time in global time order, so a peer pulled forward by one port
    /// never sees an earlier transaction of another port afterwards.
    fn run_peer_events(&mut self, now: Ps, io: &mut Io<'_>) {
        for _ in 0..100_000 {
            let Some((k, t)) = self.next_peer_event(now) else {
                break;
            };
            PEER_ADVANCE[k](self, t, io);
            // An advance that leaves its own event at t has nothing more to do now.
            if self.peer_next(k) == Some(t) {
                break;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Next event of peer block k (0-1 SSP, 2-3 I2C, 4 SD/MMC, 5 SPIFI).
    fn peer_next(&self, k: usize) -> Option<Ps> {
        match k {
            0 | 1 => self.ssp[k].next_event(),
            2 | 3 => self.i2c[k - 2].next_event(),
            4 => self.sdmmc.next_event(),
            _ => self.spifi.next_event(),
        }
    }

    // TRLC-LINKS: REQ-SIM-021
    /// The earliest peer block event at or before `now` (the first block on a tie).
    fn next_peer_event(&self, now: Ps) -> Option<(usize, Ps)> {
        (0..PEER_ADVANCE.len())
            .filter_map(|k| self.peer_next(k).filter(|&t| t <= now).map(|t| (k, t)))
            .min_by_key(|&(_, t)| t)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Re-evaluate GIMA when a timer capture or SCT input is in use and one of its inputs
    /// changed; feed the outputs to the timers and the SCT. True if an output changed.
    fn update_gima(&mut self, now: Ps) -> bool {
        let tm = self
            .timer
            .iter()
            .enumerate()
            .fold(0u32, |v, (i, t)| v | t.ext_match() << (4 * i));
        let sig = (
            self.scu.generation,
            self.gpio.gen,
            tm,
            self.sct.outputs(),
            self.gima.version,
        );
        let used = self.timer.iter().any(|t| t.capture_used()) || self.sct.io_used();
        if !used || sig == self.gima_sig {
            return false;
        }
        self.gima_sig = sig;
        self.refresh_pin_funcs();
        let (ch, pulses) = {
            let src = ChipGima { p: &*self };
            let mut g = self.gima.clone();
            let r = g.evaluate(&src);
            self.gima = g;
            r
        };
        let hit = !ch.is_empty() || !pulses.is_empty();
        self.apply_gima(now, (ch, pulses));
        hit
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Rebuild the pins-per-function map after an SCU change (GIMA pin sources).
    fn refresh_pin_funcs(&mut self) {
        if self.gima_pins.scu_gen == self.scu.generation {
            return;
        }
        let mut map: std::collections::HashMap<&'static str, Vec<PinId>> = Default::default();
        for id in 0..crate::pins::PINS.len() as PinId {
            map.entry(self.scu.function(id)).or_default().push(id);
        }
        self.gima_pins = PinFuncCache {
            scu_gen: self.scu.generation,
            map,
        };
    }

    // TRLC-LINKS: REQ-SIM-008
    /// GIMA outputs 0-15 to the timer capture inputs (levels, then pulses), 16-23 to the SCT.
    fn apply_gima(&mut self, now: Ps, (ch, pulses): (Vec<(usize, bool)>, Vec<usize>)) {
        for (i, lvl) in ch.into_iter().filter(|c| c.0 < 16) {
            self.timer[i / 4].capture_input(now, i % 4, lvl);
        }
        let ctin = (16..24).fold(0u32, |v, i| v | (self.gima.out[i] as u32) << (i - 16));
        self.sct.set_inputs(now, ctin);
        for i in pulses.into_iter().filter(|&i| i < 16) {
            self.timer[i / 4].capture_input(now, i % 4, true);
            self.timer[i / 4].capture_input(now, i % 4, false);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Event router inputs from the RTC domain, the watchdog, USB and SD/MMC (Table 82).
    fn route_event_inputs(&mut self) {
        let (ai, ri, wi) = (self.atimer.irq(), self.rtc.irq(), self.wwdt.irq());
        self.evr.set_input(eventrouter::input::ATIMER, ai);
        self.evr.set_input(eventrouter::input::RTC, ri);
        self.evr.set_input(eventrouter::input::WWDT, wi);
        let (u0, u1, sd) = (self.usb[0].irq(), self.usb[1].irq(), self.sdmmc.irq());
        self.evr.set_input(eventrouter::input::USB0, u0);
        self.evr.set_input(eventrouter::input::USB1, u1);
        self.evr.set_input(eventrouter::input::SDMMC, sd);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-016
    /// A watchdog reset resets the chip like the external reset (Table 166); true if one
    /// happened.
    pub(crate) fn watchdog_reset(&mut self, now: Ps) -> bool {
        let Some(why) = self.wwdt.take_reset() else {
            return false;
        };
        self.wdt_cause = Some(why);
        self.rgu.hardware_reset(out::WWDT);
        self.resets.push(ResetOut {
            output: out::CORE,
            active: true,
        });
        for o in Rgu::subtree(out::CORE)
            .into_iter()
            .filter(|&o| o != out::WWDT)
        {
            self.reset_block(now, o);
        }
        let o = self.wwdt.opts;
        self.wwdt.reset(!o.clear_wdtof);
        if o.full {
            self.reset_rgu(out::WWDT);
        }
        true
    }
}

/// What a step hands the blocks: the off-chip side and memory.
struct Io<'a> {
    ext: &'a mut dyn Ext,
    mem: &'a mut dyn DmaBus,
}

type SlotAdvance = fn(&mut Periphs, Ps, &mut Io<'_>);

/// Advance of each cached block to a time, by cache slot (see `NB`).
const ADVANCE: [SlotAdvance; NB] = [
    |p, now, _| p.uart[0].advance(now),
    |p, now, _| p.uart[1].advance(now),
    |p, now, _| p.uart[2].advance(now),
    |p, now, _| p.uart[3].advance(now),
    |p, now, io| p.ssp[0].advance(now, io.ext.ssp_peer(0)),
    |p, now, io| p.ssp[1].advance(now, io.ext.ssp_peer(1)),
    |p, now, _| p.timer[0].advance(now),
    |p, now, _| p.timer[1].advance(now),
    |p, now, _| p.timer[2].advance(now),
    |p, now, _| p.timer[3].advance(now),
    |p, now, _| p.rit.advance(now),
    |p, now, _| p.sct.advance(now),
    |p, now, io| p.i2c[0].advance(now, &mut *io.ext),
    |p, now, io| p.i2c[1].advance(now, &mut *io.ext),
    |p, now, io| p.adc[0].advance(now, &mut *io.ext),
    |p, now, io| p.adc[1].advance(now, &mut *io.ext),
    |p, now, _| p.wwdt.advance(now),
    |p, now, _| p.rtc.advance(now),
    |p, now, _| p.atimer.advance(now),
    |p, now, io| p.sdmmc.advance(now, io.ext.sd_card(), &mut *io.mem),
    |p, now, io| p.lcd.advance(now, &mut *io.mem),
    |p, now, io| p.spifi.advance(now, io.ext.spifi_flash()),
    |p, now, _| p.i2s[0].advance(now),
    |p, now, _| p.i2s[1].advance(now),
];

/// Cache slots of the SSPs and of all blocks with a synchronous external peer.
const SSP_SLOTS: u32 = 3 << B_SSP;
const PEER_SLOTS: u32 = SSP_SLOTS | 3 << B_I2C | 1 << B_SDMMC | 1 << B_SPIFI;

/// Advance of the peer blocks one event at a time (see `Periphs::peer_next`).
const PEER_ADVANCE: [SlotAdvance; 6] = [
    ADVANCE[B_SSP],
    ADVANCE[B_SSP + 1],
    ADVANCE[B_I2C],
    ADVANCE[B_I2C + 1],
    ADVANCE[B_SDMMC],
    ADVANCE[B_SPIFI],
];

/// Progress state of one `run_until`.
#[derive(Default)]
struct RunGuard {
    last: Option<Ps>,
    repeats: u32,
    steps: u32,
}

// TRLC-LINKS: REQ-SIM-007
/// Register offsets of block `b` whose reads count or pop (not pure).
fn impure_offsets(b: Blk) -> &'static [u32] {
    match b {
        Blk::Ssp(_) => &[0x08],
        // TC and PC count.
        Blk::Timer(_) => &[0x08, 0x10],
        Blk::Rit | Blk::I2s(_) => &[0x0C],
        Blk::Spifi => &[0x14],
        Blk::Sct => &[0x040],
        _ => &[],
    }
}

// TRLC-LINKS: REQ-SIM-008
/// (M4, M0APP) interrupt bits of one line: M4 IRQ `m4` and, if it has one, M0APP IRQ `m0`.
fn line(on: bool, m4: u32, m0: Option<u32>) -> (u64, u32) {
    if on {
        (1u64 << m4, m0.map_or(0, |m| 1u32 << m))
    } else {
        (0, 0)
    }
}

type SrcIrq = fn(&Lpc4350) -> (u64, u32);

/// (M4, M0APP) interrupt contribution of each source (see `NS`; UM10503 Tables 75, 76).
const SRC_IRQS: [SrcIrq; NS] = [
    |c| line(c.p.uart[0].irq(), 24, Some(24)),
    |c| line(c.p.uart[1].irq(), 25, Some(25)),
    |c| line(c.p.uart[2].irq(), 26, Some(26)),
    |c| line(c.p.uart[3].irq(), 27, Some(27)),
    |c| line(c.p.ssp[0].irq(), 22, Some(22)),
    |c| line(c.p.ssp[1].irq(), 23, Some(22)),
    |c| line(c.p.timer[0].irq(), 12, Some(12)),
    |c| line(c.p.timer[1].irq(), 13, None),
    |c| line(c.p.timer[2].irq(), 14, None),
    |c| line(c.p.timer[3].irq(), 15, Some(15)),
    |c| line(c.p.rit.irq(), 11, Some(11)),
    |c| line(c.p.sct.irq(), 10, Some(10)),
    |c| line(c.p.i2c[0].irq(), 18, Some(18)),
    |c| line(c.p.i2c[1].irq(), 19, Some(18)),
    |c| line(c.p.adc[0].irq(), 17, Some(17)),
    |c| line(c.p.adc[1].irq(), 21, Some(21)),
    |c| line(c.p.wwdt.irq(), 49, Some(11)),
    |c| line(c.p.rtc.irq(), 47, Some(0)),
    |c| line(c.p.atimer.irq(), 46, Some(4)),
    |c| line(c.p.sdmmc.irq(), 6, Some(6)),
    |c| line(c.p.lcd.irq(), 7, Some(7)),
    |c| line(c.p.spifi.irq(), 30, Some(30)),
    |c| line(c.p.i2s[0].irq(), 28, Some(28)),
    |c| line(c.p.i2s[1].irq(), 29, Some(28)),
    |c| {
        let m4 = line(c.p.creg.irq_to_m4(), 1, None).0;
        (m4, line(c.p.creg.irq_to_m0app(), 0, Some(1)).1)
    },
    |c| line(c.gpdma.irq(), 2, Some(2)),
    |c| c.gpio_irqs(),
    |c| line(c.p.evr.irq(), 42, Some(23)),
    |c| line(c.p.usb[0].irq(), 8, Some(8)),
    |c| line(c.p.usb[1].irq(), 9, Some(9)),
];

/// GIMA source levels from the chip state.
struct ChipGima<'a> {
    p: &'a Periphs,
}

/// Pins per SCU function name, rebuilt when the SCU changes (GIMA pin sources).
#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct PinFuncCache {
    #[cfg_attr(feature = "snapshot", serde(skip, default = "sim_core::snap::u64_max"))]
    scu_gen: u64,
    #[cfg_attr(feature = "snapshot", serde(skip))]
    map: std::collections::HashMap<&'static str, Vec<PinId>>,
}

impl GimaSources for ChipGima<'_> {
    // TRLC-LINKS: REQ-SIM-008
    fn pin_function(&self, func: &str) -> bool {
        let ids = self
            .p
            .gima_pins
            .map
            .get(func)
            .map(|v| v.as_slice())
            .unwrap_or(&[]);
        ids.iter().copied().any(|id| {
            self.p.scu.input_enabled(id) && self.p.gpio.pad_level(&self.p.scu, id) == Some(true)
        })
    }
    // TRLC-LINKS: REQ-SIM-008
    fn timer_match(&self, n: usize, m: usize) -> bool {
        self.p
            .timer
            .get(n)
            .is_some_and(|t| t.ext_match() >> m & 1 != 0)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn sct_out(&self, k: usize) -> bool {
        self.p.sct.outputs() >> k & 1 != 0
    }
}

impl ChipPort<'_> {
    // TRLC-LINKS: REQ-SIM-041
    fn watch(&mut self, addr: u32, len: usize, write: bool) {
        let at = self.now;
        if let Some(w) = self.p.dma_watch.as_mut() {
            if crate::reset::logged(addr, write).is_some() {
                w.push(DmaWatch {
                    at,
                    addr,
                    len,
                    write,
                });
            }
        }
    }
}

impl DmaBus for ChipPort<'_> {
    // TRLC-LINKS: REQ-SIM-008
    fn dma_read(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), BusError> {
        self.watch(addr, buf.len(), false);
        if (0x4000_0000..0x4010_2000).contains(&addr) {
            let a = Access {
                now: self.now,
                master: Master::Dma,
            };
            let v = self
                .p
                .reg_read(&a, addr, buf.len() as u8)
                .ok_or(BusError { addr })?;
            buf.copy_from_slice(&v.to_le_bytes()[..buf.len()]);
            return Ok(());
        }
        if let Some(off) = spifi::window_offset(addr) {
            return self
                .p
                .spifi
                .mem_read((self.now, off), buf, self.ext.spifi_flash());
        }
        self.mem.dma_read(addr, buf)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn dma_write(&mut self, addr: u32, data: &[u8]) -> Result<(), BusError> {
        self.watch(addr, data.len(), true);
        if (0x4000_0000..0x4010_2000).contains(&addr) {
            let a = Access {
                now: self.now,
                master: Master::Dma,
            };
            let mut w = [0u8; 4];
            w[..data.len()].copy_from_slice(data);
            if !self
                .p
                .reg_write(&a, (addr, data.len() as u8), u32::from_le_bytes(w))
            {
                return Err(BusError { addr });
            }
            return Ok(());
        }
        self.mem.dma_write(addr, data)
    }
}

impl DmaPort for ChipPort<'_> {
    // TRLC-LINKS: REQ-SIM-008
    fn dma_request(&self, line: u8) -> (bool, bool) {
        self.p.dma_line(line)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn dma_done(&mut self, line: u8) {
        self.p.dma_done(line);
    }
}

impl UsbClocks for ClockTree {
    // TRLC-LINKS: REQ-SIM-012
    fn usb_clk_hz(&self, n: UsbInstance) -> Option<u64> {
        self.branch_hz(if n == UsbInstance::Usb0 {
            branch::USB0
        } else {
            branch::USB1
        })
    }
    // TRLC-LINKS: REQ-SIM-012
    fn reg_clk_enabled(&self, n: UsbInstance) -> bool {
        self.branch_running(if n == UsbInstance::Usb0 {
            branch::M4_USB0
        } else {
            branch::M4_USB1
        })
    }
    // TRLC-LINKS: REQ-SIM-012
    fn phy_powered(&self, _n: UsbInstance) -> bool {
        // PHY power lives in CREG/SCU; see `Lpc4350::usb_clocks`.
        true
    }
}

/// The USB clock view of the chip (clock tree + CREG0 USB0PHY + SFSUSB).
pub struct ChipUsbClocks<'a> {
    pub clocks: &'a ClockTree,
    pub creg: &'a Creg,
    pub scu: &'a Scu,
}

impl UsbClocks for ChipUsbClocks<'_> {
    // TRLC-LINKS: REQ-SIM-012
    fn usb_clk_hz(&self, n: UsbInstance) -> Option<u64> {
        self.clocks.usb_clk_hz(n)
    }
    // TRLC-LINKS: REQ-SIM-012
    fn reg_clk_enabled(&self, n: UsbInstance) -> bool {
        self.clocks.reg_clk_enabled(n)
    }
    // TRLC-LINKS: REQ-SIM-012
    fn phy_powered(&self, n: UsbInstance) -> bool {
        match n {
            UsbInstance::Usb0 => self.creg.usb0_phy_powered(),
            // SFSUSB: USB_ESEA (bit 1) = 1 and USB_EPWR (bit 4) = 1 (Table 191).
            UsbInstance::Usb1 => self.scu.sfsusb & 0x12 == 0x12,
        }
    }
}

// TRLC-LINKS: REQ-SIM-020
#[cfg(feature = "snapshot")]
fn all_true4() -> [bool; 4] {
    [true; 4]
}

/// UART n's pad signal prefix (USART0 = U0, UART1 = U1, ...; data sheet Table 3).
const UART_SIG: [(&str, &str); 4] = [
    ("U0_TXD", "U0_RXD"),
    ("U1_TXD", "U1_RXD"),
    ("U2_TXD", "U2_RXD"),
    ("U3_TXD", "U3_RXD"),
];
const SSP_SIG: [[&str; 4]; 2] = [
    ["SSP0_SCK", "SSP0_MOSI", "SSP0_MISO", "SSP0_SSEL"],
    ["SSP1_SCK", "SSP1_MOSI", "SSP1_MISO", "SSP1_SSEL"],
];
/// I2S n signals: [RX_SCK, RX_WS, RX_SDA, TX_SCK, TX_WS, TX_SDA].
const I2S_SIG: [[&str; 6]; 2] = [
    [
        "I2S0_RX_SCK",
        "I2S0_RX_WS",
        "I2S0_RX_SDA",
        "I2S0_TX_SCK",
        "I2S0_TX_WS",
        "I2S0_TX_SDA",
    ],
    [
        "I2S1_RX_SCK",
        "I2S1_RX_WS",
        "I2S1_RX_SDA",
        "I2S1_TX_SCK",
        "I2S1_TX_WS",
        "I2S1_TX_SDA",
    ],
];

impl Periphs {
    // TRLC-LINKS: REQ-SIM-008
    /// All blocks at their reset state, sharing the diagnostics sink `diag`.
    fn new(ext: ExtClocks, diag: &Diag) -> Self {
        let d = || diag.clone();
        Periphs {
            clocks: ClockTree::new(ext, d()),
            rgu: Rgu::new(d()),
            creg: Creg::new(d()),
            scu: Scu::new(d()),
            gpio: Gpio::new(d()),
            uart: [
                Uart::new(UartKind::Usart(0), d()),
                Uart::new(UartKind::Uart1, d()),
                Uart::new(UartKind::Usart(2), d()),
                Uart::new(UartKind::Usart(3), d()),
            ],
            ssp: std::array::from_fn(|n| Ssp::new(n as u8, d())),
            timer: std::array::from_fn(|n| Timer::new(n as u8, d())),
            rit: Rit::new(d()),
            sdmmc: Sdmmc::new(d()),
            emc: Emc::new(d()),
            lcd: Lcd::new(d()),
            spifi: Spifi::new(d()),
            i2s: std::array::from_fn(|n| I2s::new(n as u8, d())),
            sct: Sct::new(d()),
            gima: Gima::new(d()),
            gima_pins: PinFuncCache {
                scu_gen: u64::MAX,
                ..Default::default()
            },
            gima_sig: (u64::MAX, 0, 0, 0, 0),
            routing: Default::default(),
            uart_pin_check: [true; 4],
            i2c: std::array::from_fn(|n| I2c::new(n as u8, d())),
            adc: std::array::from_fn(|n| Adc::new(n as u8, d())),
            wwdt: Wwdt::new(d()),
            rtc: Rtc::new(d()),
            atimer: AlarmTimer::new(d()),
            evr: EventRouter::new(d()),
            usb: [
                UsbController::new(UsbInstance::Usb0, d()),
                UsbController::new(UsbInstance::Usb1, d()),
            ],
            stubs: STUBS.iter().map(|&(_, n)| Stub::new(n, d())).collect(),
            clock_gen: u64::MAX,
            wdt_cause: None,
            resets: vec![],
            dma_watch: None,
            pin_watch: None,
            driven: Default::default(),
            diag: d(),
        }
    }

    // TRLC-LINKS: REQ-SIM-017
    /// Bring the pad routing of the peripheral-level links up to date with the SCU.
    fn sync_routes(&mut self) {
        self.routing.sync(&self.scu);
        for (n, sig) in SSP_SIG.iter().enumerate() {
            let r = &self.routing;
            self.ssp[n].set_pins(crate::ssp::SspPins {
                out: r.output(sig[0]) && r.output(sig[1]),
                miso: r.input(sig[2]),
                ssel: r.output(sig[3]),
            });
        }
    }
    // TRLC-LINKS: REQ-SIM-050
    /// I2S n's receive pins carry a frame: RX_SDA with EZI, and in slave mode the clock and
    /// WS inputs (the TX pair with RX4PIN).
    fn i2s_rx_routed(&self, n: usize) -> bool {
        let (s, r, i) = (&I2S_SIG[n], &self.routing, &self.i2s[n]);
        let clk = if i.rx_4pin() {
            (s[3], s[4])
        } else {
            (s[0], s[1])
        };
        let both = |a, b| r.input(a) && r.input(b);
        r.input(s[2]) && (!i.rx_slave() || both(clk.0, clk.1))
    }
    // TRLC-LINKS: REQ-SIM-050
    /// I2S n's transmitter sees an external frame clock (slave mode; the RX pair with TX4PIN).
    fn i2s_tx_clock_routed(&self, n: usize) -> bool {
        let (s, r, i) = (&I2S_SIG[n], &self.routing, &self.i2s[n]);
        let clk = if i.tx_4pin() {
            (s[0], s[1])
        } else {
            (s[3], s[4])
        };
        !i.tx_slave() || (r.input(clk.0) && r.input(clk.1))
    }
}

impl Lpc4350 {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(ext: ExtClocks) -> Self {
        let diag = Diag::new();
        let p = Periphs::new(ext, &diag);
        let mut c = Lpc4350 {
            gpdma: Gpdma::new(diag),
            p,
            now: 0,
            last_irqs: (0, 0),
            trace: None,
            nx: Default::default(),
            clean: Cell::new(0),
            nx_min: Cell::new(None),
            irq_all: Cell::new(((0, 0), u8::MAX)),
            irq_src: Cell::new(u64::MAX),
            irq_contrib: Default::default(),
            poke: Cell::new(true),
            usb_seen: Cell::new(0),
            eager: false,
            stalls: 0,
        };
        c.p.gpio.refresh(0, &c.p.scu);
        c.p.gpio.take_changes();
        c.p.push_clocks(0);
        c.gpdma.set_clock(c.p.clocks.branch_hz(branch::M4_DMA));
        c
    }

    // TRLC-LINKS: REQ-SIM-009
    pub fn diag(&self) -> &Diag {
        &self.p.diag
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn now(&self) -> Ps {
        self.now
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    /// Register read in the peripheral space. Unmapped addresses read 0 and are reported
    /// (a real AHB/APB decoder would return a bus error; see open questions).
    pub fn read(
        &mut self,
        a: &Access,
        (addr, size): (u32, u8),
        (ext, mem): (&mut dyn Ext, &mut dyn DmaBus),
    ) -> u32 {
        self.run_until(a.now, ext, mem);
        let v = self.read_now(a, (addr, size));
        self.mark_access(addr, size, false);
        self.after_access(a.now, ext, mem);
        self.record(a, (addr, size), (false, v));
        v
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008, REQ-SIM-021
    /// [`Lpc4350::read`] of a register whose read changes nothing, while nothing else is to be
    /// done up to `a.now`: the value and the chip's next event. Such a read leaves the chip as
    /// it was but for the time, as [`Lpc4350::run_idle_until`] does, so no block has to look at
    /// it. None: not such a read or not such a time; nothing has happened, use `read`.
    #[inline]
    pub fn look(&mut self, a: &Access, (addr, size): (u32, u8)) -> Option<(u32, Option<Ps>)> {
        if !only_looks(addr) {
            return None;
        }
        let next = self.next_event();
        if !self.run_idle_until(a.now, next) {
            return None;
        }
        let v = self.read_now(a, (addr, size));
        self.record(a, (addr, size), (false, v));
        debug_assert!(!self.touched() && next == self.next_event(), "{addr:#x}");
        Some((v, next))
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-021
    /// [`Lpc4350::irqs`] right after a [`Lpc4350::look`] that gave a value.
    #[inline]
    pub fn irqs_after_look(&self) -> (u64, u32) {
        let (all, usb) = self.irq_all.get();
        if self.irq_src.get() == 0 && usb == self.usb_seen.get() {
            debug_assert_eq!(all, self.refresh_irqs());
            return all;
        }
        self.refresh_irqs()
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    /// The register value at `addr` (blocks already at `a.now`).
    fn read_now(&mut self, a: &Access, (addr, size): (u32, u8)) -> u32 {
        if addr & !0xFFF == 0x4000_2000 {
            return self.gpdma_read(a, (addr, size));
        }
        if let Some(v) = self.p.reg_read(a, addr, size) {
            return v;
        }
        self.p.diag.misuse(
            a.now,
            "CHIP",
            format!("read of unmapped peripheral address {addr:#010x}"),
        );
        0
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008, REQ-SIM-012
    fn gpdma_read(&mut self, a: &Access, (addr, size): (u32, u8)) -> u32 {
        if !self.p.clocks.branch_running(branch::M4_DMA) {
            self.p
                .diag
                .misuse(a.now, "CHIP", "GPDMA read with CLK_M4_DMA stopped");
            return 0;
        }
        self.gpdma.read(a, addr & 0xFFF, size)
    }

    // TRLC-LINKS: REQ-SIM-041
    /// Record every register access with its simulated time (keeps the newest `cap` entries).
    pub fn enable_trace(&mut self, cap: usize) {
        self.trace = Some((cap, Vec::new()));
    }
    // TRLC-LINKS: REQ-SIM-041
    pub fn disable_trace(&mut self) {
        self.trace = None;
    }
    // TRLC-LINKS: REQ-SIM-041
    /// Trace entries recorded since the last call.
    pub fn take_trace(&mut self) -> Vec<TraceEntry> {
        self.trace
            .as_mut()
            .map(|t| std::mem::take(&mut t.1))
            .unwrap_or_default()
    }
    // TRLC-LINKS: REQ-SIM-041
    fn record(&mut self, a: &Access, (addr, size): (u32, u8), (write, value): (bool, u32)) {
        if let Some((cap, v)) = &mut self.trace {
            if v.len() >= *cap {
                v.remove(0);
            }
            v.push(TraceEntry {
                at: a.now,
                master: a.master,
                addr,
                size,
                write,
                value,
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    pub fn write(
        &mut self,
        a: &Access,
        (addr, size, value): (u32, u8, u32),
        (ext, mem): (&mut dyn Ext, &mut dyn DmaBus),
    ) {
        self.run_until(a.now, ext, mem);
        if addr & !0xFFF == 0x4000_2000 {
            self.gpdma_write(a, (addr, size), value);
        } else if !self.p.reg_write(a, (addr, size), value) {
            self.p.diag.misuse(
                a.now,
                "CHIP",
                format!("write of unmapped peripheral address {addr:#010x}"),
            );
        }
        self.record(a, (addr, size), (true, value));
        self.mark_access(addr, size, true);
        self.after_access(a.now, ext, mem);
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008, REQ-SIM-012
    fn gpdma_write(&mut self, a: &Access, (addr, size): (u32, u8), value: u32) {
        if self.p.clocks.branch_running(branch::M4_DMA) {
            self.gpdma.write(a, (addr & 0xFFF, size), value);
        } else {
            self.p.diag.misuse(
                a.now,
                "CHIP",
                "GPDMA write with CLK_M4_DMA stopped: ignored",
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-007
    /// A register access may change the accessed block's timing and any interrupt level.
    fn mark_access(&self, addr: u32, size: u8, write: bool) {
        self.poke.set(true);
        if addr & !0xFFF == 0x4000_2000 {
            self.irq_mark(S_GPDMA);
            return;
        }
        let Some((b, _)) = decode(addr) else {
            return;
        };
        if let Some(i) = cache_slot(b) {
            self.dirty(i);
        }
        if write || !self.read_is_pure(addr, size) {
            self.mark_irq_source(b);
        }
        // Clock, reset, pin and input-mux writes reach other blocks.
        if write
            && matches!(
                b,
                Blk::Cgu | Blk::Ccu1 | Blk::Ccu2 | Blk::Rgu | Blk::Creg | Blk::Gima | Blk::Scu
            )
        {
            self.dirty_all();
        }
    }

    // TRLC-LINKS: REQ-SIM-007
    /// The interrupt sources a state-changing access of block `b` may have changed.
    fn mark_irq_source(&self, b: Blk) {
        match b {
            Blk::GpioPort | Blk::Pint | Blk::Gint(_) => self.irq_mark(S_GPIO),
            Blk::Creg => self.irq_mark(S_CREG),
            Blk::EventRouter => self.irq_mark(S_EVR),
            _ if cache_slot(b).is_some() => {}
            // its lines are looked at every time
            Blk::Usb(_) => {}
            _ => self.irq_src.set(u64::MAX),
        }
    }

    // TRLC-LINKS: REQ-SIM-012
    /// Push clock-tree changes into the blocks (after register writes or HLE presets).
    pub fn sync_clocks(&mut self, now: Ps) {
        if self.p.clock_gen == self.p.clocks.generation() && self.gpdma.clocked() {
            debug_assert_eq!(
                self.gpdma.clock_hz(),
                self.p.clocks.branch_hz(branch::M4_DMA)
            );
            return;
        }
        if self.p.clock_gen != self.p.clocks.generation() {
            self.dirty_all();
        }
        self.p.push_clocks(now);
        self.gpdma
            .set_clock(self.p.clocks.branch_hz(branch::M4_DMA));
    }

    // TRLC-LINKS: REQ-SIM-007
    fn after_access(&mut self, now: Ps, ext: &mut dyn Ext, mem: &mut dyn DmaBus) {
        self.sync_clocks(now);
        let n = self.p.resets.len();
        if self.p.apply_resets(now) {
            self.gpdma.reset();
        }
        if self.p.resets.len() != n {
            self.dirty_all();
        }
        // A register write may have started something due now (SSP frame, DMA channel).
        self.step(now, ext, mem);
    }

    // TRLC-LINKS: REQ-SIM-021
    fn block_next(&self, i: usize) -> Option<Ps> {
        BLOCK_NEXT[i](&self.p)
    }
    // TRLC-LINKS: REQ-SIM-021
    /// Cached next event of block i.
    fn cached_next(&self, i: usize) -> Option<Ps> {
        let c = self.clean.get();
        if c >> i & 1 != 0 {
            return self.nx[i].get();
        }
        let v = self.block_next(i);
        self.nx[i].set(v);
        self.clean.set(c | 1 << i);
        v
    }
    // TRLC-LINKS: REQ-SIM-021
    fn dirty(&self, i: usize) {
        self.clean.set(self.clean.get() & !(1 << i));
        self.irq_mark(i);
        self.poke.set(true);
    }
    // TRLC-LINKS: REQ-SIM-021
    fn dirty_all(&self) {
        self.clean.set(0);
        self.irq_src.set(u64::MAX);
        self.poke.set(true);
    }
    // TRLC-LINKS: REQ-SIM-021
    fn irq_mark(&self, s: usize) {
        self.irq_src.set(self.irq_src.get() | 1 << s);
    }
    // TRLC-LINKS: REQ-SIM-020
    /// Reference/debug mode (see the `eager` field).
    pub fn set_eager(&mut self, on: bool) {
        self.eager = on;
        self.dirty_all();
    }
    // TRLC-LINKS: REQ-SIM-021
    /// Block i must be advanced to `now` (state changed since its cache entry, or due).
    fn due(&self, i: usize, now: Ps) -> bool {
        self.eager || self.clean.get() >> i & 1 == 0 || self.nx[i].get().is_some_and(|t| t <= now)
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Call after changing `self.p` directly (outside the chip API): drops the next-event and
    /// interrupt caches.
    pub fn invalidate(&self) {
        self.dirty_all();
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Earliest pending event of any block.
    pub fn next_event(&self) -> Option<Ps> {
        let p = &self.p;
        if self.clean.get() != ALL_BLOCKS {
            let all = (0..NB).filter_map(|i| self.cached_next(i)).min();
            self.nx_min.set(all);
        }
        let mut t = self.nx_min.get();
        let mut m = |x: Option<Ps>| {
            if let Some(x) = x {
                t = Some(t.map_or(x, |t: Ps| t.min(x)));
            }
        };
        m(p.clocks.cgu.next_lock(self.now));
        m(p.sdmmc.busy_end(self.now));
        for u in &p.usb {
            m(u.next_event());
        }
        m(self.gpdma.next_event());
        t.map(|x| x.max(self.now))
    }

    // TRLC-LINKS: REQ-SIM-020
    /// Bring every block's internal state to the chip's current time (one full step at
    /// `now`). Lazy stepping leaves blocks without due events behind; that is not observable
    /// but shows in serialised state. After `settle` the state is the same as the eager
    /// reference's, whatever the run_until call pattern was, so call it before saving or
    /// comparing snapshots.
    pub fn settle(&mut self, ext: &mut dyn Ext, mem: &mut dyn DmaBus) {
        self.dirty_all();
        self.step(self.now, ext, mem);
    }

    // TRLC-LINKS: REQ-SIM-020
    /// A copy with every block at `now`, when that is pure bookkeeping: no access or input
    /// pending (`poke`), no event due. A settle that would need memory or a peer means the
    /// lazy step skipped real work: reported, and the state is kept as it is.
    #[cfg(feature = "snapshot")]
    fn settled_copy(&self) -> Option<Self> {
        if self.settle_blocked() {
            return None;
        }
        let mut c = self.clone();
        let mut ext = SettleProbe::default();
        let mut mem = SettleProbe::default();
        c.settle(&mut ext, &mut mem);
        if ext.used.get() || mem.used.get() {
            debug_assert!(false, "settle needed a peer or memory at {}", self.now);
            self.p.diag.misuse(
                self.now,
                "CHIP",
                "snapshot: bringing lazy blocks up to date needed a peer or memory",
            );
            return None;
        }
        Some(c)
    }

    // TRLC-LINKS: REQ-SIM-020
    /// Eager mode, a pending access or input, a USB level change or a due event: the state
    /// cannot be settled as pure bookkeeping.
    #[cfg(feature = "snapshot")]
    fn settle_blocked(&self) -> bool {
        self.touched() || self.next_event().is_some_and(|t| t <= self.now)
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Whether an access, an input or a USB level waits for the blocks to take it in.
    #[inline]
    fn touched(&self) -> bool {
        self.eager || self.poke.get() || self.usb_levels() != self.usb_seen.get()
    }

    // TRLC-LINKS: REQ-SIM-021
    /// USB0/USB1 interrupt levels as bits 0/1.
    fn usb_levels(&self) -> u8 {
        (self.p.usb[0].irq() as u8) | (self.p.usb[1].irq() as u8) << 1
    }

    // TRLC-LINKS: REQ-SIM-021
    /// [`Lpc4350::run_until`] `t` when that is pure bookkeeping, without the event search:
    /// `next` is [`Lpc4350::next_event`] as the caller last asked it, with no access, input or
    /// other change to the chip since. True (only the chip's time moved) when no event is due
    /// by `t` and nothing is waiting (no access or input, every block's cache current, USB
    /// levels as last seen): then `run_until` would do exactly that. False: nothing done, call
    /// `run_until`.
    pub fn run_idle_until(&mut self, t: Ps, next: Option<Ps>) -> bool {
        if self.touched() || self.clean.get() != ALL_BLOCKS || next.is_some_and(|n| n <= t) {
            return false;
        }
        debug_assert_eq!(next, self.next_event(), "stale next event");
        if t >= self.now {
            self.now = t;
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Run all blocks to time `t`.
    pub fn run_until(&mut self, t: Ps, ext: &mut dyn Ext, mem: &mut dyn DmaBus) {
        // most calls come between two events: then only the time moves
        if self.run_idle_until(t, self.next_event()) {
            return;
        }
        let mut g = RunGuard::default();
        while let Some(n) = self.next_event() {
            if n > t || self.stuck_at(n, &mut g) {
                break;
            }
            self.step(n, ext, mem);
            if self.event_storm(n, &mut g) {
                break;
            }
        }
        self.step(t, ext, mem);
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Progress guard: the same event time again means the last step did not clear it.
    /// Several events at one time are legal (cascades), so force full steps for a while, then
    /// report and stop (true) instead of spinning.
    fn stuck_at(&mut self, n: Ps, g: &mut RunGuard) -> bool {
        if g.last != Some(n) {
            g.repeats = 0;
            g.last = Some(n);
            return false;
        }
        g.repeats += 1;
        self.stalls += 1;
        self.dirty_all();
        if g.repeats <= 64 {
            return false;
        }
        debug_assert!(false, "run_until made no progress at {n} ps");
        self.p.diag.misuse(
            n,
            "CHIP",
            "run_until: an event at this time is never cleared",
        );
        true
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Count a step of one run_until; true (reported) past 1e6 steps.
    fn event_storm(&mut self, n: Ps, g: &mut RunGuard) -> bool {
        g.steps += 1;
        if g.steps <= 1_000_000 {
            return false;
        }
        self.p.diag.misuse(
            n,
            "CHIP",
            "event storm: more than 1e6 events in one run_until",
        );
        true
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Advance every block to `now` and let the DMA react, until nothing changes.
    fn step(&mut self, now: Ps, ext: &mut dyn Ext, mem: &mut dyn DmaBus) {
        if now < self.now {
            return;
        }
        self.now = now;
        self.p.clocks.cgu.settle(now);
        if self.p.clock_gen != self.p.clocks.generation() {
            self.sync_clocks(now);
        }
        self.note_usb_levels();
        let mut io = Io { ext, mem };
        for _ in 0..64 {
            let due = self.due_mask(now);
            if self.idle(due, now) || !self.step_pass(now, due, &mut io) {
                return;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-021
    /// USB is driven by the board between chip calls: a change of its interrupt lines feeds
    /// the event router, so it forces a full step.
    fn note_usb_levels(&self) {
        let usb = self.usb_levels();
        if usb != self.usb_seen.get() {
            self.usb_seen.set(usb);
            self.poke.set(true);
        }
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Cache slots that must be advanced to `now`, as a bit mask.
    fn due_mask(&self, now: Ps) -> u32 {
        let current = !self.eager && self.clean.get() == ALL_BLOCKS;
        if current && self.nx_min.get().is_none_or(|t| t > now) {
            return 0;
        }
        (0..NB).fold(0, |m, i| m | (self.due(i, now) as u32) << i)
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Nothing to do at `now`: no block due, no event outside the per-block cache due (USB,
    /// GPDMA: everything `next_event` reports must count here), no access pending.
    fn idle(&self, due: u32, now: Ps) -> bool {
        if due != 0 || self.poke.get() || self.eager {
            return false;
        }
        let at = |t: Option<Ps>| t.is_some_and(|t| t <= now);
        !at(self.gpdma.next_event()) && !self.p.usb.iter().any(|u| at(u.next_event()))
    }

    // TRLC-LINKS: REQ-SIM-021
    /// One pass of `step`: advance the due blocks, then the GPDMA. True if the DMA moved data
    /// through peripheral registers (everything must be re-evaluated).
    fn step_pass(&mut self, now: Ps, due: u32, io: &mut Io<'_>) -> bool {
        self.poke.set(false);
        self.irq_mark(S_EVR);
        for i in (0..NB).filter(|i| due >> i & 1 != 0) {
            self.dirty(i);
        }
        let gima_hit = self.p.step_blocks(now, due, io);
        if self.p.wdt_cause.is_some() && self.p.wwdt.opts.full {
            self.gpdma.reset(); // GPDMA_RST is below CORE_RST (Table 165)
        }
        let mut port = ChipPort {
            p: &mut self.p,
            mem: &mut *io.mem,
            now,
            ext: &mut *io.ext,
        };
        let moved = self.gpdma.service(now, &mut port);
        if gima_hit || moved {
            self.dirty_all();
        }
        moved
    }

    // TRLC-LINKS: REQ-SIM-007
    /// True when reading `addr` has no side effect and its value cannot change before
    /// `next_event()` except through a register write or an external input (for poll-loop
    /// fast-forward). Conservative: anything not known to be pure is false.
    pub fn read_is_pure(&self, addr: u32, _size: u8) -> bool {
        if addr & !0xFFF == 0x4000_2000 {
            return true; // GPDMA status/config: changes only at DMA actions (events)
        }
        let Some((b, off)) = decode(addr) else {
            return false;
        };
        self.p.stopped_clock(b).is_none() && self.block_read_pure(b, off)
    }

    // TRLC-LINKS: REQ-SIM-007
    fn block_read_pure(&self, b: Blk, off: u32) -> bool {
        match b {
            Blk::Uart(n) => self.p.uart[n].read_is_pure(off),
            Blk::Sdmmc => off & !3 < 0x100,
            // ADC reads clear DONE or restart a parked burst; WWDT TV, RTC and alarm counters
            // count; USB depends on host traffic and the frame counter.
            Blk::Adc(_) | Blk::Wwdt | Blk::Rtc | Blk::Atimer | Blk::Usb(_) => false,
            // PLL lock times are events; everything else is plain configuration.
            _ => !impure_offsets(b).contains(&(off & !3)),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Level of each M4 NVIC input (bit n = IRQ n, UM10503 Table 75).
    fn m4_irqs_full(&self) -> u64 {
        let p = &self.p;
        let mut v = 0u64;
        let mut set = |n: u32, on: bool| {
            if on {
                v |= 1 << n;
            }
        };
        set(1, p.creg.irq_to_m4());
        set(2, self.gpdma.irq());
        set(6, p.sdmmc.irq());
        set(7, p.lcd.irq());
        set(8, p.usb[0].irq());
        set(9, p.usb[1].irq());
        set(10, p.sct.irq());
        set(11, p.rit.irq());
        set(17, p.adc[0].irq());
        set(18, p.i2c[0].irq());
        set(19, p.i2c[1].irq());
        set(21, p.adc[1].irq());
        set(42, p.evr.irq());
        set(46, p.atimer.irq());
        set(47, p.rtc.irq());
        set(49, p.wwdt.irq());
        set(30, p.spifi.irq());
        for i in 0..4 {
            set(12 + i as u32, p.timer[i].irq());
        }
        set(22, p.ssp[0].irq());
        set(23, p.ssp[1].irq());
        for i in 0..4 {
            set(24 + i as u32, p.uart[i].irq());
        }
        set(28, p.i2s[0].irq());
        set(29, p.i2s[1].irq());
        for i in 0..8 {
            set(32 + i as u32, p.gpio.pint_irq(i));
        }
        set(40, p.gpio.gint_irq(0));
        set(41, p.gpio.gint_irq(1));
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Level of each M0APP NVIC input (Table 76).
    fn m0_irqs_full(&self) -> u32 {
        let p = &self.p;
        let mut v = 0u32;
        let mut set = |n: u32, on: bool| {
            if on {
                v |= 1 << n;
            }
        };
        set(1, p.creg.irq_to_m0app());
        set(2, self.gpdma.irq());
        set(6, p.sdmmc.irq());
        set(7, p.lcd.irq());
        set(8, p.usb[0].irq());
        set(9, p.usb[1].irq());
        set(10, p.sct.irq());
        set(0, p.rtc.irq());
        set(4, p.atimer.irq());
        set(11, p.rit.irq() || p.wwdt.irq());
        set(17, p.adc[0].irq());
        set(18, p.i2c[0].irq() || p.i2c[1].irq());
        set(21, p.adc[1].irq());
        set(23, p.evr.irq());
        set(12, p.timer[0].irq());
        set(13, p.gpio.gint_irq(1));
        set(14, p.gpio.pint_irq(4));
        set(15, p.timer[3].irq());
        set(22, p.ssp[0].irq() || p.ssp[1].irq());
        set(24, p.uart[0].irq());
        set(25, p.uart[1].irq());
        set(26, p.uart[2].irq());
        set(27, p.uart[3].irq());
        set(28, p.i2s[0].irq() || p.i2s[1].irq());
        set(30, p.spifi.irq());
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    /// (M4, M0APP) interrupt contribution of one source (the per-source split of
    /// `m4_irqs_full` / `m0_irqs_full`; a test checks they agree).
    fn src_irqs(&self, s: usize) -> (u64, u32) {
        SRC_IRQS[s](self)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// GPIO pin interrupts 0-7 and group interrupts 0-1 (M4 32-41; M0APP 13 and 14).
    fn gpio_irqs(&self) -> (u64, u32) {
        let g = &self.p.gpio;
        let pint = (0..8).fold(0u64, |v, i| v | (g.pint_irq(i) as u64) << (32 + i));
        let (g0, g1) = (g.gint_irq(0), g.gint_irq(1));
        let m4 = pint | (g0 as u64) << 40 | (g1 as u64) << 41;
        let m0 = (g1 as u32) << 13 | (g.pint_irq(4) as u32) << 14;
        (m4, m0)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Bring the cached interrupt levels up to date: only dirty sources (and USB, which the
    /// board drives directly) are re-read.
    fn refresh_irqs(&self) -> (u64, u32) {
        if self.eager {
            return (self.m4_irqs_full(), self.m0_irqs_full());
        }
        let (all, usb) = self.irq_all.get();
        let levels = self.usb_levels();
        if self.irq_src.get() == 0 && usb == levels {
            return all;
        }
        let dirty = self.irq_src.get() | 3 << S_USB;
        self.irq_src.set(0);
        let (mut m4, mut m0) = (0u64, 0u32);
        for s in 0..NS {
            if dirty >> s & 1 != 0 {
                self.irq_contrib[s].set(self.src_irqs(s));
            }
            let (a, b) = self.irq_contrib[s].get();
            m4 |= a;
            m0 |= b;
        }
        self.irq_all.set(((m4, m0), levels));
        (m4, m0)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Level of each M4 NVIC input (bit n = IRQ n, UM10503 Table 75).
    pub fn m4_irqs(&self) -> u64 {
        self.refresh_irqs().0
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Level of each M0APP NVIC input (Table 76).
    pub fn m0_irqs(&self) -> u32 {
        self.refresh_irqs().1
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Both, from one refresh: [`Lpc4350::m4_irqs`] and [`Lpc4350::m0_irqs`].
    pub fn irqs(&self) -> (u64, u32) {
        self.refresh_irqs()
    }

    // TRLC-LINKS: REQ-SIM-008
    /// True once after the interrupt levels changed (lets the board end a core slice early).
    pub fn irqs_changed(&mut self) -> bool {
        let now = self.refresh_irqs();
        let ch = now != self.last_irqs;
        self.last_irqs = now;
        ch
    }

    // TRLC-LINKS: REQ-SIM-016
    /// SEV executed by a core.
    pub fn txev(&mut self, from: Master) {
        self.irq_mark(S_CREG);

        self.p.creg.txev(from);
    }
    // TRLC-LINKS: REQ-SIM-016
    /// M0APP held in reset (RGU RESET_CTRL1 bit 24).
    pub fn m0_held(&self) -> bool {
        self.p.rgu.m0app_held()
    }
    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-016
    /// The M0's branch clock runs (CLK_M4_M0APP): without it the core does not execute.
    #[inline]
    pub fn m0_clocked(&self) -> bool {
        self.p.clocks.branch_running(branch::M4_M0APP)
    }
    // TRLC-LINKS: REQ-SIM-016
    pub fn m4_memmap(&self) -> u32 {
        self.p.creg.m4_memmap()
    }
    // TRLC-LINKS: REQ-SIM-016
    pub fn m0app_memmap(&self) -> u32 {
        self.p.creg.m0app_memmap()
    }
    // TRLC-LINKS: REQ-SIM-016
    /// Reset outputs since the last call (CORE_RST, M4_RST, M0APP edges ... for the board).
    pub fn take_resets(&mut self) -> Vec<ResetOut> {
        std::mem::take(&mut self.p.resets)
    }
    // TRLC-LINKS: REQ-SIM-017
    /// A UART character arrived on RXD of UART n (0 = USART0, 1 = UART1, 2, 3).
    pub fn uart_receive(&mut self, n: usize, c: UartChar) {
        self.dirty(B_UART + n);
        self.p.routing.sync(&self.p.scu);
        if self.p.uart_pin_check[n] && !self.p.routing.input(UART_SIG[n].1) {
            // UM10503 Table 188: no pad with EZI = 1 carries RXD; the character never arrives.
            if self.p.routing.first_warning(n as u32) {
                self.p.diag.misuse(
                    self.now,
                    "CHIP",
                    format!(
                        "character for UART{n} but no pin with EZI = 1 carries {}: lost",
                        UART_SIG[n].1
                    ),
                );
            }
            return;
        }
        self.p.uart[n].receive(c);
    }
    // TRLC-LINKS: REQ-SIM-017
    pub fn take_uart_tx(&mut self, n: usize) -> Vec<UartChar> {
        let v = self.p.uart[n].take_tx();
        // called after every step: nothing sent is the common case (the routing is synced
        // where it is next used)
        if v.is_empty() {
            return v;
        }
        self.p.routing.sync(&self.p.scu);
        if self.p.uart_pin_check[n] && !self.p.routing.output(UART_SIG[n].0) {
            if self.p.routing.first_warning(4 + n as u32) {
                self.p.diag.misuse(
                    v[0].at,
                    "CHIP",
                    format!(
                        "UART{n} transmitted but no pin carries {}: characters dropped",
                        UART_SIG[n].0
                    ),
                );
            }
            return Vec::new();
        }
        v
    }
    // TRLC-LINKS: REQ-SIM-017
    pub fn set_pin_input(&mut self, now: Ps, pin: PinId, level: Option<bool>) {
        self.irq_mark(S_GPIO);
        self.poke.set(true);

        self.p.gpio.set_input((now, &self.p.scu), pin, level);
    }
    // TRLC-LINKS: REQ-SIM-017
    pub fn take_pin_changes(&mut self) -> Vec<PinChange> {
        self.p.gpio.take_changes()
    }
    // TRLC-LINKS: REQ-SIM-050
    /// I2S frames sent in master mode since the last call (n = 0, 1).
    pub fn take_i2s_frames(&mut self, n: usize) -> Vec<AudioFrame> {
        self.p.i2s[n].take_frames()
    }
    // TRLC-LINKS: REQ-SIM-050
    /// A frame arrived on I2S n's receive pins.
    pub fn i2s_receive(&mut self, n: usize, f: &AudioFrame) {
        self.dirty(B_I2S + n);
        self.p.routing.sync(&self.p.scu);
        if !self.p.i2s_rx_routed(n) {
            if self.p.routing.first_warning(8 + n as u32) {
                self.p.diag.misuse(
                f.at,
                "CHIP",
                format!("I2S{n} frame on the receive pins, but they are not muxed with EZI = 1: lost"),
                );
            }
            return;
        }
        self.p.i2s[n].receive(f);
    }
    // TRLC-LINKS: REQ-SIM-050
    /// I2S n in transmit slave mode: the external master starts a frame at `at`. Without the
    /// clock inputs on pads the transmitter sees no frame; without TX_SDA on a pin nothing is
    /// driven (the frame reads 0).
    pub fn i2s_tx_slave(&mut self, n: usize, at: Ps) -> AudioFrame {
        self.dirty(B_I2S + n);
        self.p.routing.sync(&self.p.scu);
        let clocked = self.p.i2s_tx_clock_routed(n);
        let driven = self.p.routing.output(I2S_SIG[n][5]);
        if !(clocked && driven) && self.p.routing.first_warning(10 + n as u32) {
            self.p.diag.misuse(
                at,
                "CHIP",
                format!(
                    "I2S{n} slave transmit frame, but its clock inputs or TX_SDA are not on pins"
                ),
            );
        }
        if !clocked {
            return AudioFrame {
                at,
                slots: vec![0, 0],
                slot_bits: 32,
            };
        }
        let mut f = self.p.i2s[n].tx_frame_slave(at);
        if !driven {
            f.slots.iter_mut().for_each(|s| *s = 0);
        }
        f
    }
    // TRLC-LINKS: REQ-SIM-017
    /// A core read of the SPIFI flash windows (0x1400_0000.., 0x8000_0000..): memory mode.
    pub fn spifi_read(
        &mut self,
        (now, addr): (Ps, u32),
        buf: &mut [u8],
        ext: &mut dyn Ext,
    ) -> Result<(), BusError> {
        let off = spifi::window_offset(addr).ok_or(BusError { addr })?;
        self.p.spifi.mem_read((now, off), buf, ext.spifi_flash())
    }
    // TRLC-LINKS: REQ-SIM-017
    /// Board-driven event router inputs (UM10503 Table 80): WAKEUP0-3 pins (0-3), BOD (6),
    /// RESET pin (19), BOD reset (20), deep power-down (21); see `eventrouter::input`.
    pub fn set_event_input(&mut self, n: u8, high: bool) {
        self.irq_mark(S_EVR);

        self.p.evr.set_input(n, high);
    }
    // TRLC-LINKS: REQ-SIM-017
    /// I2C n as a target for an external master on its bus (slave mode).
    pub fn i2c_slave(&mut self, n: usize) -> &mut dyn I2cTarget {
        self.dirty(B_I2C + n);

        &mut self.p.i2c[n]
    }
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-013
    /// Predict the next frames of SSP n while a GPDMA memory-to-SSP channel feeds it: the frame
    /// in progress, the TX FIFO, then the words the channel's linked list will supply (read from
    /// `mem` now), at most `max_words`. None if SSP n is not an enabled master or nothing is
    /// queued. The board runs the peer over `tx` and hands the answers to `ssp_burst_commit`.
    pub fn ssp_burst_preview(
        &mut self,
        n: usize,
        mem: &mut dyn DmaBus,
        max_words: usize,
    ) -> Option<crate::ssp::SspBurst> {
        self.p.sync_routes();
        let s = &self.p.ssp[n];
        let (first_at, mut tx) = s.burst_head(self.now)?;
        let mask = ((1u32 << s.bits()) - 1) as u16;
        // GPDMA request lines carrying SSP n transmit (Table 327 with the current DMAMUX).
        let lines: &[(u8, u8)] = if n == 0 {
            &[(10, 0)]
        } else {
            &[(3, 3), (5, 2), (12, 0), (14, 2)]
        };
        let mut starts = vec![];
        for &(line, sel) in lines {
            if self.p.creg.dmamux_sel(line) != sel {
                continue;
            }
            let room = max_words.saturating_sub(tx.len());
            let (items, bounds) = self.gpdma.predict_m2p(line, mem, room);
            if items.is_empty() {
                continue;
            }
            let base = tx.len();
            starts.extend(bounds.into_iter().map(|b| base + b));
            tx.extend(items.into_iter().map(|w| w as u16 & mask));
            break;
        }
        tx.truncate(max_words);
        starts.retain(|&i| i < tx.len());
        if tx.is_empty() {
            return None;
        }
        Some(crate::ssp::SspBurst {
            first_at,
            frame_ps: s.frame_ps()?,
            bits: s.bits(),
            mode: s.mode(),
            ssel_per_frame: s.ssel_per_frame(),
            tx,
            descriptor_starts: starts,
        })
    }
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-013
    /// Install the peer's answers for a previewed burst: SSP n takes MISO from `rx` for as long
    /// as the MOSI words equal `tx`, without calling `Ext::ssp_peer`; everything else runs as
    /// per frame. A mismatch ends the replay (see `take_ssp_burst_breaks`).
    pub fn ssp_burst_commit(&mut self, n: usize, tx: Vec<u16>, rx: Vec<u16>) {
        self.dirty(B_SSP + n);

        self.p.ssp[n].burst_commit(tx, rx);
    }
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-013
    pub fn ssp_burst_active(&self, n: usize) -> bool {
        self.p.ssp[n].burst_active()
    }
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-013
    /// (frame start, replay words consumed) for each replay the firmware broke.
    pub fn take_ssp_burst_breaks(&mut self, n: usize) -> Vec<(Ps, usize)> {
        self.p.ssp[n].take_burst_breaks()
    }
    // TRLC-LINKS: REQ-SIM-018
    /// LCD frames completed since the last call (LCDVD pin values; `to_rgb888()` for a 24-bit
    /// panel wired 1:1).
    pub fn take_lcd_frames(&mut self) -> Vec<LcdFrame> {
        self.p.lcd.take_frames()
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    /// Decoded SDRAM configuration of dynamic chip select `cs` (for the board's memory map).
    pub fn emc_sdram(&self, cs: usize) -> Option<SdramConfig> {
        self.p.emc.sdram_config(cs)
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    /// SDRAM commands issued by the EMC since the last call (apply to devices::Sdram).
    pub fn take_emc_commands(&mut self) -> Vec<(Ps, EmcCmd)> {
        self.p.emc.take_commands()
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    /// The board saw a core access to a DYCS window: in MODE state it loads the mode register.
    pub fn emc_sdram_access(&mut self, now: Ps, addr: u32) {
        self.p.emc.sdram_access(now, addr)
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    /// True while the EMC is in the MODE initialisation state (the board then reports SDRAM
    /// accesses through `emc_sdram_access`).
    pub fn emc_in_mode_state(&self) -> bool {
        self.p.emc.init_state() == 1
    }
    // TRLC-LINKS: REQ-SIM-012
    /// The USB clock view, for `usb::UsbPortRef`.
    pub fn usb_clocks(&self) -> ChipUsbClocks<'_> {
        ChipUsbClocks {
            clocks: &self.p.clocks,
            creg: &self.p.creg,
            scu: &self.p.scu,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::FlatMem;

    /// Pins of the board's SSP0/SSP1/USART0 links (spec 02 §8; data sheet Table 3 MODEs),
    /// inputs with EZI = 1.
    const LINK_PINS: &[(&str, u32)] = &[
        ("P3_0", 4),
        ("P9_1", 7 | 1 << 6),
        ("P9_2", 7),
        ("PF_4", 0),
        ("PF_6", 2 | 1 << 6),
        ("PF_7", 2),
        ("PF_10", 1),
        ("PF_11", 1 | 1 << 6),
    ];

    fn mux(c: &mut Lpc4350, pins: &[(&str, u32)]) {
        for &(name, v) in pins {
            c.p.scu.set_sfs(crate::pins::pin(name).unwrap(), v);
        }
    }

    /// A chip with the SSP and USART0 pads muxed, as firmware sets them up.
    fn chip() -> (Lpc4350, FlatMem) {
        let (mut c, m) = bare_chip();
        mux(&mut c, LINK_PINS);
        (c, m)
    }

    fn bare_chip() -> (Lpc4350, FlatMem) {
        let c = Lpc4350::new(ExtClocks::default());
        c.diag().set_strict(true);
        (c, FlatMem::new(0x1000_0000, 0x1_0000))
    }

    // TRLC-LINKS: REQ-SIM-016
    #[test]
    fn watchdog_timeout_resets_the_chip() {
        let (mut c, mut m) = chip();
        let mut e = NoExt;
        let a = Access::m4(0);
        let w = 0x4008_0000;
        c.write(&a, (w + 0x04, 4, 3000), (&mut e, &mut m)); // 1 ms
        c.write(&a, (w, 4, 3), (&mut e, &mut m)); // WDEN | WDRESET
        c.p.wwdt.finish_sync();
        c.write(&a, (w + 0x08, 4, 0xAA), (&mut e, &mut m));
        c.write(&a, (w + 0x08, 4, 0x55), (&mut e, &mut m));
        // Change a register the reset must restore: TIMER0 prescaler.
        c.write(&a, (0x4008_400C, 4, 7), (&mut e, &mut m));
        c.run_until(2 * sim_core::PS_PER_MS, &mut e, &mut m);
        assert!(c.take_resets().contains(&ResetOut {
            output: out::CORE,
            active: true
        }));
        let t = Access::m4(2 * sim_core::PS_PER_MS);
        assert_eq!(c.read(&t, (0x4008_400C, 4), (&mut e, &mut m)), 0);
        // WDTOF survives the reset it caused (Table 902).
        assert_eq!(c.read(&t, (w, 4), (&mut e, &mut m)) & 4, 4);
    }

    /// A peer whose MISO depends on the MOSI history (a running sum), so any misordering shows.
    struct SumPeer {
        acc: u32,
        log: Vec<(Ps, u32)>,
    }
    impl SpiPeer for SumPeer {
        fn select(&mut self, _at: Ps, _s: bool) {}
        fn exchange(&mut self, w: sim_core::signal::SpiWord) -> u32 {
            let sim_core::signal::SpiWord { at, mosi, .. } = w;
            self.acc = self.acc.wrapping_mul(31).wrapping_add(mosi);
            self.log.push((at, mosi));
            self.acc & 0xFFFF
        }
    }
    struct SspExt(SumPeer);
    impl Ext for SspExt {
        fn ssp_peer(&mut self, n: u8) -> Option<&mut dyn SpiPeer> {
            (n == 1).then_some(&mut self.0 as &mut dyn SpiPeer)
        }
    }

    /// The chip, memory and SSP1 peer of a test, with register access helpers.
    struct SspRig {
        c: Lpc4350,
        m: FlatMem,
        e: SspExt,
    }

    impl SspRig {
        /// A word write by the M4 at time `t`.
        fn w(&mut self, t: Ps, ad: u32, v: u32) {
            self.c
                .write(&Access::m4(t), (ad, 4, v), (&mut self.e, &mut self.m));
        }
        /// A word read by the M4 at time `t`.
        fn r(&mut self, t: Ps, ad: u32) -> u32 {
            self.c
                .read(&Access::m4(t), (ad, 4), (&mut self.e, &mut self.m))
        }
        /// Run to `end`, sampling the M4 IRQ lines at every event.
        fn run_traced(&mut self, end: Ps) -> Vec<(Ps, u64)> {
            let mut tr = vec![(self.c.now(), self.c.m4_irqs())];
            while let Some(t) = self.c.next_event().filter(|&t| t <= end) {
                self.c.run_until(t, &mut self.e, &mut self.m);
                if self.c.m4_irqs() != tr.last().unwrap().1 {
                    tr.push((t, self.c.m4_irqs()));
                }
            }
            self.c.run_until(end, &mut self.e, &mut self.m);
            tr
        }
    }

    const SSP1: u32 = 0x400C_5000;
    const GPDMA: u32 = 0x4000_2000;
    /// Second TX item of the SSP1 linked list: 32 halfwords, M2P.
    const CTL_TX: u32 = 32 | (1 << 18) | (1 << 21) | (1 << 26) | (1 << 25) | (1 << 31);
    /// SSP1 and GPDMA set-up of `ssp_dma_setup`. DMAMUX: line 12 (sel 0) = SSP1 TX, line 11
    /// (sel 0) = SSP1 RX (reset values).
    const SSP_DMA_REGS: [(u32, u32); 14] = [
        (SSP1, 0x0F | (4 << 8)), // 16 bits, SCR 4
        (SSP1 + 0x10, 2),        // 12 MHz / 10 = 1.2 MHz
        (SSP1 + 0x24, 3),        // RX + TX DMA
        (GPDMA + 0x030, 1),
        // ch0: SSP1 RX -> 0x1000_2000, 64 halfwords, P2M, TC interrupt.
        (GPDMA + 0x100, SSP1 + 8),
        (GPDMA + 0x104, 0x1000_2000),
        (
            GPDMA + 0x10C,
            64 | (1 << 18) | (1 << 21) | (1 << 27) | (1 << 24) | (1 << 31),
        ),
        (GPDMA + 0x110, 1 | (11 << 1) | (2 << 11) | (1 << 15)),
        // ch1: memory -> SSP1 TX, 32 halfwords then the LLI item, M2P.
        (GPDMA + 0x120, 0x1000_1000),
        (GPDMA + 0x124, SSP1 + 8),
        (GPDMA + 0x128, 0x1000_0800),
        (GPDMA + 0x12C, CTL_TX),
        (GPDMA + 0x130, 1 | (12 << 6) | (1 << 11) | (1 << 15)),
        (SSP1 + 4, 2), // enable SSP1
    ];

    /// An SSP peer that has seen nothing yet.
    fn sum_ext() -> SspExt {
        SspExt(SumPeer {
            acc: 0,
            log: vec![],
        })
    }

    /// SSP1 16-bit master fed by a 2-item GPDMA linked list (TX) with an RX channel and TC
    /// interrupts; returns the chip, memory and ext ready to run.
    fn ssp_dma_setup() -> SspRig {
        let (c, mut m) = chip();
        for i in 0..64u32 {
            m.data[0x1000 + 2 * i as usize..0x1002 + 2 * i as usize]
                .copy_from_slice(&((i * 0x0101 + 7) as u16).to_le_bytes());
        }
        // LLI at 0x1000_0800: second TX item, 32 more halfwords from 0x1000_1040.
        for (i, w) in [0x1000_1040u32, 0x400C_5008, 0, CTL_TX].iter().enumerate() {
            m.data[0x800 + 4 * i..0x804 + 4 * i].copy_from_slice(&w.to_le_bytes());
        }
        let mut r = SspRig { c, m, e: sum_ext() };
        for (ad, v) in SSP_DMA_REGS {
            r.w(0, ad, v);
        }
        r
    }

    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-012, REQ-SIM-008
    #[test]
    fn ssp_dma_burst_equals_per_frame() {
        let end = 2 * sim_core::PS_PER_MS;
        // Per frame: the peer is called for every frame.
        let mut r1 = ssp_dma_setup();
        let t1 = r1.run_traced(end);
        // Burst: preview, run a fresh peer over the words, commit, then run with no peer calls.
        let mut r2 = ssp_dma_setup();
        let b = r2.c.ssp_burst_preview(1, &mut r2.m, 4096).expect("burst");
        assert_eq!(b.tx.len(), 64);
        assert_eq!(b.descriptor_starts.len(), 1, "one LLI boundary");
        let mut offline = SumPeer {
            acc: 0,
            log: vec![],
        };
        let rx: Vec<u16> =
            b.tx.iter()
                .enumerate()
                .map(|(k, &w)| {
                    offline.exchange(sim_core::signal::SpiWord {
                        at: b.first_at + k as u64 * b.frame_ps,
                        mosi: w as u32,
                        bits: 16,
                        mode: b.mode,
                    }) as u16
                })
                .collect();
        r2.c.ssp_burst_commit(1, b.tx.clone(), rx);
        let t2 = r2.run_traced(end);
        assert!(r2.e.0.log.is_empty(), "no peer calls during the burst");
        assert_eq!(r1.m.data, r2.m.data, "same memory");
        assert_eq!(t1, t2, "same interrupt trace");
        assert_eq!(r2.c.take_ssp_burst_breaks(1), vec![]);
        // The predicted frame times match the per-frame run (frames back to back here).
        let times: Vec<Ps> = r1.e.0.log.iter().map(|x| x.0).collect();
        let pred: Vec<Ps> = (0..64)
            .map(|k| b.first_at + k as u64 * b.frame_ps)
            .collect();
        assert_eq!(times, pred);
    }

    // TRLC-LINKS: REQ-SIM-007
    #[test]
    fn pure_register_reads() {
        let (c, _) = chip();
        assert!(c.read_is_pure(0x400F_6100, 4), "GPIO PIN0");
        assert!(c.read_is_pure(0x4008_1014, 4), "USART0 LSR without errors");
        assert!(c.read_is_pure(0x4005_0040, 4), "PLL1_STAT");
    }

    // TRLC-LINKS: REQ-SIM-007
    #[test]
    fn impure_register_reads() {
        let (c, _) = chip();
        assert!(!c.read_is_pure(0x4008_4008, 4), "TIMER0 TC counts");
        assert!(!c.read_is_pure(0x4008_1000, 4), "USART0 RBR pops");
        assert!(!c.read_is_pure(0x6000_0000, 4), "not a peripheral");
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-021
    #[test]
    fn pll_lock_is_an_event() {
        let (mut c, mut m) = chip();
        // A PLL lock in progress is an event, so polling LOCK may skip to it.
        let v = 0x0100_0000 | (7 << 16) | (1 << 6);
        c.write(&Access::m4(0), (0x4005_0044, 4, v), (&mut NoExt, &mut m));
        assert_eq!(c.next_event(), Some(50 * sim_core::PS_PER_US));
    }

    /// A mixed workload run as a "CPU" script: SSP1 + GPDMA, a periodic TIMER0 match
    /// interrupt, RIT, USART0 transmit and receive, GPIO pin interrupts from board inputs, and
    /// polling reads in between. Returns memory, the (time, M4, M0) interrupt trace, UART output
    /// and the SSP peer log.
    #[allow(clippy::type_complexity)]
    type MixedRun = (
        Vec<u8>,
        Vec<(Ps, u64, u32)>,
        Vec<UartChar>,
        Vec<(Ps, u32)>,
        Vec<u8>,
    );
    fn mixed_run(eager: bool) -> MixedRun {
        mixed_run_sliced(eager, &[2 * sim_core::PS_PER_US])
    }
    /// The chip's serialised state (empty without the snapshot feature).
    #[cfg(feature = "snapshot")]
    fn state_bytes(c: &Lpc4350) -> Vec<u8> {
        postcard::to_stdvec(c).unwrap()
    }
    #[cfg(not(feature = "snapshot"))]
    fn state_bytes(_c: &Lpc4350) -> Vec<u8> {
        vec![]
    }
    const US: Ps = sim_core::PS_PER_US;
    const USART0: u32 = 0x4008_1000;
    /// TIMER0: MR0 = 1199 with interrupt + reset (100 us at 12 MHz); RIT every 37 us; USART0
    /// at 750 kBd with RX/THRE interrupts; pin interrupt 0 on GPIO0[8], both edges.
    const MIXED_REGS: [(u32, u32); 13] = [
        (0x4008_4018, 1199),
        (0x4008_4014, 3),
        (0x4008_4004, 1),
        (0x400C_0000, 444),
        (0x400C_0008, 0xA),
        (USART0 + 0x0C, 0x83),
        (USART0, 1),
        (USART0 + 0x0C, 0x03),
        (USART0 + 0x08, 0x07),
        (USART0 + 0x04, 3),
        (0x4008_6E00, 8),
        (0x4008_7008, 1),
        (0x4008_7014, 1),
    ];

    /// The mixed workload's chip: `ssp_dma_setup` plus USB0 VBUS, `MIXED_REGS` and P1_1 as
    /// GPIO0[8] input.
    fn mixed_setup(eager: bool) -> SspRig {
        let mut r = ssp_dma_setup();
        r.c.set_eager(eager);
        // USB0 with VBUS present: OTG debounce and the controller's time base run along.
        r.c.p.usb[0].set_vbus(0, true);
        r.c.invalidate();
        let (timer, rest) = MIXED_REGS.split_at(10);
        for &(ad, v) in timer {
            r.w(0, ad, v);
        }
        let pin = crate::pins::pin("P1_1").unwrap();
        r.w(0, 0x4008_6000 + crate::pins::def(pin).scu_off as u32, 0x50);
        for &(ad, v) in rest {
            r.w(0, ad, v);
        }
        r
    }

    impl SspRig {
        /// Acknowledge the TIMER0 and RIT interrupts the "CPU" polls for.
        fn ack_timer_and_rit(&mut self, t: Ps) {
            if self.r(t, 0x4008_4000) & 1 != 0 {
                self.w(t, 0x4008_4000, 1);
            }
            if self.r(t, 0x400C_0008) & 1 != 0 {
                self.w(t, 0x400C_0008, 0xB);
            }
        }
        /// Drain USART0's receiver; every 7th step send a byte when THR is empty.
        fn uart_echo(&mut self, step: u64, t: Ps) {
            let lsr = self.r(t, USART0 + 0x14);
            if lsr & 1 != 0 {
                self.r(t, USART0);
            }
            if step.is_multiple_of(7) && lsr & 0x20 != 0 {
                self.w(t, USART0, (step & 0xFF) as u32);
            }
        }
        /// Board inputs: a USART0 character every 11th step, a P1_1 edge every 13th.
        fn mixed_inputs(&mut self, (step, t): (u64, Ps), bit_ps: Ps) {
            if step.is_multiple_of(11) {
                let ch = UartChar {
                    at: t,
                    data: (step & 0xFF) as u16,
                    bits: 8,
                    framing_error: false,
                    bit_ps,
                    parity: None,
                    stop_bits: 1,
                };
                self.c.uart_receive(0, ch);
            }
            if step.is_multiple_of(13) {
                let pin = crate::pins::pin("P1_1").unwrap();
                self.c.set_pin_input(t, pin, Some(step.is_multiple_of(26)));
            }
        }
        /// One "CPU" poll of the mixed workload at step `step`.
        fn mixed_cpu(&mut self, step: u64, bit_ps: Ps) {
            let t = step * 3 * US + 1;
            self.ack_timer_and_rit(t);
            self.uart_echo(step, t);
            self.mixed_inputs((step, t), bit_ps);
            if self.r(t, 0x4008_7024) & 1 != 0 {
                self.w(t, 0x4008_7024, 1);
            }
            self.r(t, 0x4008_4008); // TC
        }
        /// run_until from `t` to `end` in slices of the lengths in `slices` (cycled from index
        /// `k`); returns the next index.
        fn run_sliced(&mut self, (t, end): (Ps, Ps), (slices, mut k): (&[Ps], usize)) -> usize {
            let mut s = t;
            while s < end {
                s = (s + slices[k % slices.len()]).min(end);
                k += 1;
                self.c.run_until(s, &mut self.e, &mut self.m);
            }
            k
        }
        /// (time, M4, M0APP) interrupt levels.
        fn irq_sample(&self, t: Ps) -> (Ps, u64, u32) {
            (t, self.c.m4_irqs(), self.c.m0_irqs())
        }
    }

    /// `mixed_run` with the 2 us idle gaps after each access batch run in run_until calls of
    /// the lengths in `slices` (cycled).
    fn mixed_run_sliced(eager: bool, slices: &[Ps]) -> MixedRun {
        let mut r = mixed_setup(eager);
        let bit = r.c.p.uart[0].bit_ps().unwrap();
        let mut trace = vec![];
        let mut k = 0;
        for step in 0..3000u64 {
            let t = step * 3 * US + 1;
            r.mixed_cpu(step, bit);
            r.c.irqs_changed();
            trace.push(r.irq_sample(t));
            k = r.run_sliced((t, t + 2 * US), (slices, k));
            trace.push(r.irq_sample(t + 2 * US));
        }
        let tx = r.c.take_uart_tx(0);
        let st = state_bytes(&r.c);
        (r.m.data.clone(), trace, tx, r.e.0.log.clone(), st)
    }

    /// The mixed workload run lazily and eagerly (computed once for the tests below).
    fn lazy_and_eager() -> &'static (MixedRun, MixedRun) {
        static RUNS: std::sync::OnceLock<(MixedRun, MixedRun)> = std::sync::OnceLock::new();
        RUNS.get_or_init(|| (mixed_run(false), mixed_run(true)))
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn caches_equal_eager_reference() {
        let (lazy, eager) = lazy_and_eager();
        assert_eq!(lazy.0, eager.0, "memory");
        if let Some(i) = (0..lazy.1.len()).find(|&i| lazy.1[i] != eager.1[i]) {
            panic!(
                "interrupt trace differs at {i}: lazy {:?} eager {:?} (prev {:?})",
                lazy.1[i],
                eager.1[i],
                &eager.1[i.saturating_sub(2)..i]
            );
        }
        assert_eq!(lazy.2, eager.2, "UART output");
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-020
    #[test]
    fn caches_equal_eager_reference_peer_and_state() {
        let (lazy, eager) = lazy_and_eager();
        assert_eq!(lazy.3, eager.3, "SSP peer log");
        assert!(lazy.4 == eager.4, "chip state");
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn mixed_workload_exercises_timer_uart_and_ssp() {
        let (lazy, _) = lazy_and_eager();
        assert!(
            lazy.1.iter().any(|x| x.1 & (1 << 12) != 0),
            "timer interrupts happened"
        );
        assert!(!lazy.2.is_empty() && !lazy.3.is_empty());
    }

    /// Lazy stepping equals the eager reference whatever the run_until call pattern (fine,
    /// coarse, pseudo-random lengths from 1 ps up): all observable outputs and, with the
    /// snapshot feature, the whole serialised chip state.
    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn lazy_equals_eager_at_any_slicing() {
        let ns = sim_core::PS_PER_US / 1000;
        let mut x = 0x2545_F491_4F6C_DD1Du64;
        let random: Vec<Ps> = (0..997)
            .map(|_| {
                x ^= x << 13;
                x ^= x >> 7;
                x ^= x << 17;
                1 + x % (3 * sim_core::PS_PER_US)
            })
            .collect();
        let r = mixed_run_sliced(true, &[2 * sim_core::PS_PER_US]);
        let cases: [(bool, &[Ps], &str); 5] = [
            (false, &[100 * ns], "lazy fine"),
            (false, &[2 * sim_core::PS_PER_US], "lazy coarse"),
            (false, &random, "lazy random"),
            (true, &[100 * ns], "eager fine"),
            (true, &random, "eager random"),
        ];
        for (eager, slices, name) in cases {
            let x = mixed_run_sliced(eager, slices);
            assert_eq!(x.0, r.0, "memory ({name})");
            assert_eq!(x.1, r.1, "interrupts ({name})");
            assert_eq!(x.2, r.2, "UART output ({name})");
            assert_eq!(x.3, r.3, "SSP peer log ({name})");
            let at = x.4.iter().zip(&r.4).position(|(a, b)| a != b);
            assert!(
                x.4 == r.4,
                "chip state ({name}), first difference at {at:?}"
            );
        }
    }

    /// A card that answers every command with R1 and holds DAT0 busy for 50 us (R1b).
    struct BusyCard;
    impl SdCard for BusyCard {
        fn command(&mut self, _at: Ps, index: u8, _arg: u32) -> crate::ext::SdCmdResult {
            let mut r = crate::ext::SdCmdResult::r48(0x900);
            if index == 6 {
                r.busy_ps = 50 * sim_core::PS_PER_US;
            }
            r
        }
        fn read_data(&mut self, _at: Ps, _b: &mut [u8]) -> Result<(), crate::ext::SdDataError> {
            Ok(())
        }
        fn write_data(&mut self, _at: Ps, _d: &[u8]) -> Result<Ps, crate::ext::SdDataError> {
            Ok(0)
        }
    }
    struct IdleExt(BusyCard);
    impl Ext for IdleExt {
        fn sd_card(&mut self) -> Option<&mut dyn SdCard> {
            Some(&mut self.0)
        }
    }

    const SDMMC: u32 = 0x4000_4000;
    /// SD/MMC: power, card clock (bypass), clock update, interrupts on.
    const SD_SETUP: [(u32, u32); 4] = [
        (SDMMC + 0x004, 1),
        (SDMMC + 0x010, 1),
        (SDMMC + 0x02C, (1 << 31) | (1 << 21)),
        (SDMMC + 0x024, 0xFFFF),
    ];
    /// SD/MMC CMD6 with R1b (BusyCard holds DAT0 busy for 50 us).
    const SD_CMD6: (u32, u32) = (SDMMC + 0x02C, (1 << 31) | (1 << 6) | 6);

    /// Word writes by the M4 at time 0.
    fn write_all(c: &mut Lpc4350, regs: &[(u32, u32)], (e, m): (&mut dyn Ext, &mut FlatMem)) {
        for &(ad, v) in regs {
            c.write(&Access::m4(0), (ad, 4, v), (&mut *e, &mut *m));
        }
    }

    /// The board's idle step until `end`: run to the chip's next event or a 100 us wake,
    /// whichever first, checking that every step makes progress. Returns the (time, M4, M0)
    /// trace.
    fn idle_trace(
        c: &mut Lpc4350,
        (e, m): (&mut IdleExt, &mut FlatMem),
        end: Ps,
    ) -> Vec<(Ps, u64, u32)> {
        let mut trace = vec![];
        let mut t = 0;
        while t < end {
            let wake = t + 100 * sim_core::PS_PER_US;
            let target = c.next_event().map_or(wake, |n| n.min(wake)).max(t + 1);
            c.run_until(target, &mut *e, &mut *m);
            assert!(
                c.next_event().is_none_or(|n| n > target),
                "event at or before {target} left pending"
            );
            c.irqs_changed();
            trace.push((target, c.m4_irqs(), c.m0_irqs()));
            t = target;
            assert!(trace.len() < 100_000, "no progress");
        }
        trace
    }

    /// The idle fast-forward pattern (cores asleep, board calls `run_until(next_event)`), with a
    /// pending USB0 VBUS debounce and an SD/MMC R1b busy period. Returns the (time, M4, M0)
    /// trace and checks run_until always makes progress.
    fn idle_run(eager: bool) -> Vec<(Ps, u64, u32)> {
        let (mut c, mut m) = chip();
        c.diag().set_strict(false);
        c.set_eager(eager);
        let mut e = IdleExt(BusyCard);
        write_all(&mut c, &SD_SETUP, (&mut e, &mut m));
        // FIFO reset, then CMD6 with R1b.
        write_all(&mut c, &[(SDMMC, 1 << 4), SD_CMD6], (&mut e, &mut m));
        // USB0: VBUS appears (debounced by the OTG logic: a pending USB event).
        c.p.usb[0].set_vbus(0, true);
        c.invalidate();
        let trace = idle_trace(&mut c, (&mut e, &mut m), 5 * sim_core::PS_PER_MS);
        assert_eq!(
            c.diag().count(crate::diag::Severity::Misuse),
            0,
            "{:?}",
            c.diag().snapshot()
        );
        assert_eq!(c.stalls, 0, "run_until needed its progress guard");
        trace
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn idle_fast_forward_with_usb_and_sd_busy_makes_progress() {
        let lazy = idle_run(false);
        let eager = idle_run(true);
        assert_eq!(lazy, eager);
        assert!(
            lazy.iter().any(|x| x.1 & (1 << 6) != 0),
            "SD/MMC interrupt seen"
        );
    }

    /// A read of `ad` at time `t` on a copy of the chip (the chip itself does not move).
    fn peek(c: &Lpc4350, (t, ad): (Ps, u32), (e, m): (&mut IdleExt, &mut FlatMem)) -> u32 {
        c.clone().read(&Access::m4(t), (ad, 4), (e, m))
    }

    /// Every pure one of `regs` reads the same at `t` and just before the next event `n`.
    fn check_pure_until(
        (c, regs): (&Lpc4350, &[u32]),
        (t, n): (Ps, Ps),
        em: (&mut IdleExt, &mut FlatMem),
    ) {
        let (e, m) = em;
        for &r in regs.iter().filter(|&&r| c.read_is_pure(r, 4)) {
            let now = peek(c, (t, r), (&mut *e, &mut *m));
            let late = peek(c, (n - 1, r), (&mut *e, &mut *m));
            assert_eq!(
                now, late,
                "pure reg {r:#x} changed in [{t}, {n}) before next_event"
            );
        }
    }

    /// read_is_pure contract during an SD/MMC R1b busy period: a pure register read anywhere
    /// before next_event() gives the same value as a read right now, and STATUS.DATA_BUSY
    /// (UM10503 22.6.6, bit 9) clears exactly at a reported event.
    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn pure_reads_hold_until_next_event_during_sd_busy() {
        let (mut c, mut m) = chip();
        c.diag().set_strict(false);
        let mut e = IdleExt(BusyCard);
        write_all(&mut c, &SD_SETUP, (&mut e, &mut m));
        write_all(&mut c, &[SD_CMD6], (&mut e, &mut m));
        let regs = [
            SDMMC + 0x040,
            SDMMC + 0x044,
            SDMMC + 0x048,
            0x4005_001C,
            0x4005_0040,
        ];
        let busy = |st: u32| st & (1 << 9) != 0;
        let mut t = 0;
        let (mut busy_seen, mut busy_cleared_at) = (false, None);
        for _ in 0..1000 {
            let Some(n) = c.next_event() else { break };
            check_pure_until((&c, &regs), (t, n), (&mut e, &mut m));
            let st = peek(&c, (n, SDMMC + 0x048), (&mut e, &mut m));
            let st0 = peek(&c, (t, SDMMC + 0x048), (&mut e, &mut m));
            busy_seen |= busy(st0);
            if busy(st0) && !busy(st) {
                busy_cleared_at = Some(n);
            }
            c.run_until(n, &mut e, &mut m);
            t = n;
        }
        assert!(busy_seen, "R1b busy observed in STATUS");
        assert!(
            busy_cleared_at.is_some(),
            "DATA_BUSY cleared at a reported event"
        );
    }

    /// Both SSPs with peers that log (frame end, port) into one shared list.
    struct OrderPeer {
        port: u8,
        log: std::rc::Rc<std::cell::RefCell<Vec<(Ps, u8)>>>,
        bits: u8,
        hz: u64,
    }
    impl SpiPeer for OrderPeer {
        fn select(&mut self, _at: Ps, _s: bool) {}
        fn exchange(&mut self, w: sim_core::signal::SpiWord) -> u32 {
            let sim_core::signal::SpiWord {
                at,
                mosi,
                bits,
                mode: m,
            } = w;
            self.bits = bits;
            self.hz = m.hz;
            let end = at + bits as u64 * sim_core::PS_PER_S / m.hz;
            self.log.borrow_mut().push((end, self.port));
            mosi
        }
    }
    struct TwoSsp(OrderPeer, OrderPeer);
    impl Ext for TwoSsp {
        fn ssp_peer(&mut self, n: u8) -> Option<&mut dyn SpiPeer> {
            Some(if n == 0 { &mut self.0 } else { &mut self.1 })
        }
    }

    /// Fill the TX FIFOs of SSP0 and SSP1 with 0x55 from the "CPU" at time `t` (while TNF).
    fn top_up_ssps(c: &mut Lpc4350, t: Ps, (e, m): (&mut TwoSsp, &mut FlatMem)) {
        for base in [0x4008_3000u32, 0x400C_5000] {
            while c.read(&Access::m4(t), (base + 0x0C, 4), (&mut *e, &mut *m)) & 2 != 0 {
                c.write(&Access::m4(t), (base + 8, 4, 0x55), (&mut *e, &mut *m));
            }
        }
    }

    /// Peer exchanges of SSP0 and SSP1 happen in frame-end order across the two ports, also
    /// when the CPU catches the chip up over many frames in one access.
    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-012, REQ-SIM-008
    #[test]
    fn two_ssp_exchanges_are_time_ordered() {
        let (mut c, mut m) = chip();
        let log = std::rc::Rc::new(std::cell::RefCell::new(vec![]));
        let mk = |port| OrderPeer {
            port,
            log: log.clone(),
            bits: 0,
            hz: 0,
        };
        let mut e = TwoSsp(mk(0), mk(1));
        // SSP0: 16 bits at 12 MHz / (2 * 3) = 2 MHz; SSP1: 8 bits at 12 MHz / (2 * 5) = 1.2 MHz.
        let regs = [
            (0x4008_3000u32, 0x0F | (2 << 8)),
            (0x4008_3010, 2),
            (0x4008_3004, 2),
            (0x400C_5000, 0x07 | (4 << 8)),
            (0x400C_5010, 2),
            (0x400C_5004, 2),
        ];
        write_all(&mut c, &regs, (&mut e, &mut m));
        // Keep both TX FIFOs topped up from the "CPU", touching the chip only every 40 us so
        // each access catches up across many frames of both ports.
        let mut t = 0;
        for _ in 0..200 {
            top_up_ssps(&mut c, t, (&mut e, &mut m));
            t += 40 * sim_core::PS_PER_US;
            c.run_until(t, &mut e, &mut m);
        }
        let l = log.borrow();
        assert!(l.iter().any(|x| x.1 == 0) && l.iter().any(|x| x.1 == 1));
        let late = l.windows(2).filter(|w| w[1].0 < w[0].0).count();
        assert_eq!(late, 0, "exchanges out of frame-end order");
    }

    /// The same with `step` called directly far ahead (no run_until in between): the ordering
    /// inside `step` must hold on its own.
    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-012, REQ-SIM-008
    #[test]
    fn two_ssp_exchanges_ordered_within_one_step() {
        let (mut c, mut m) = chip();
        let log = std::rc::Rc::new(std::cell::RefCell::new(vec![]));
        let mk = |port| OrderPeer {
            port,
            log: log.clone(),
            bits: 0,
            hz: 0,
        };
        let mut e = TwoSsp(mk(0), mk(1));
        let a = Access::m4(0);
        for (base, cr0) in [
            (0x4008_3000u32, 0x0F | (2 << 8)),
            (0x400C_5000, 0x07 | (4 << 8)),
        ] {
            c.write(&a, (base, 4, cr0), (&mut e, &mut m));
            c.write(&a, (base + 0x10, 4, 2), (&mut e, &mut m));
            c.write(&a, (base + 4, 4, 2), (&mut e, &mut m));
            for _ in 0..8 {
                c.write(&a, (base + 8, 4, 0x33), (&mut e, &mut m));
            }
        }
        log.borrow_mut().clear();
        c.step(200 * sim_core::PS_PER_US, &mut e, &mut m);
        let l = log.borrow();
        assert_eq!(l.iter().filter(|x| x.1 == 0).count(), 8);
        assert_eq!(l.iter().filter(|x| x.1 == 1).count(), 8);
        assert!(l.windows(2).all(|w| w[1].0 >= w[0].0), "{l:?}");
    }

    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-012, REQ-SIM-008
    #[test]
    fn per_source_irqs_match_full() {
        let SspRig {
            mut c,
            mut m,
            mut e,
        } = ssp_dma_setup();
        c.write(&Access::m4(0), (0x4008_4018, 4, 10), (&mut e, &mut m));
        c.write(&Access::m4(0), (0x4008_4014, 4, 3), (&mut e, &mut m));
        c.write(&Access::m4(0), (0x4008_4004, 4, 1), (&mut e, &mut m));
        for k in 1..200u64 {
            c.run_until(k * 997_000, &mut e, &mut m);
            c.txev(if k % 2 == 0 {
                Master::M4
            } else {
                Master::M0App
            });
            c.invalidate();
            assert_eq!(
                c.refresh_irqs(),
                (c.m4_irqs_full(), c.m0_irqs_full()),
                "k {k}"
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-012, REQ-SIM-008
    #[test]
    fn ssp_burst_breaks_on_a_cpu_write() {
        let SspRig {
            mut c,
            mut m,
            mut e,
        } = ssp_dma_setup();
        let b = c.ssp_burst_preview(1, &mut m, 8).unwrap();
        assert_eq!(b.tx.len(), 8);
        c.ssp_burst_commit(1, vec![0xDEAD; 8], vec![0; 8]); // a wrong prediction
        c.run_until(sim_core::PS_PER_MS, &mut e, &mut m);
        let br = c.take_ssp_burst_breaks(1);
        assert_eq!(br.len(), 1);
        assert_eq!(br[0].1, 0);
        assert!(!e.0.log.is_empty(), "falls back to the real peer");
    }

    // TRLC-LINKS: REQ-SIM-041
    #[test]
    fn trace_records_accesses() {
        let (mut c, mut m) = chip();
        let mut e = NoExt;
        c.enable_trace(2);
        c.write(&Access::m4(5), (0x4008_101C, 4, 0x5A), (&mut e, &mut m));
        assert_eq!(
            c.read(&Access::m4(6), (0x4008_101C, 4), (&mut e, &mut m)),
            0x5A
        );
        let t = c.take_trace();
        assert_eq!(t.len(), 2);
        assert!(t[0].write && !t[1].write && t[1].value == 0x5A && t[1].at == 6);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-016
    #[test]
    fn uart_through_chip_and_irq_line() {
        let (mut c, mut m) = chip();
        let mut e = NoExt;
        let a = Access::m4(0);
        let base = 0x4008_1000;
        c.write(&a, (base + 0x0C, 4, 0x83), (&mut e, &mut m));
        c.write(&a, (base, 4, 13), (&mut e, &mut m)); // 12e6/(16*13) ~ 57692
        c.write(&a, (base + 0x0C, 4, 0x03), (&mut e, &mut m));
        c.write(&a, (base + 0x08, 4, 0x07), (&mut e, &mut m));
        c.write(&a, (base + 0x04, 4, 2), (&mut e, &mut m));
        assert_eq!(
            c.m4_irqs() & (1 << 24),
            1 << 24,
            "THRE interrupt on USART0 = IRQ 24"
        );
        assert_eq!(c.m0_irqs() & (1 << 24), 1 << 24);
        c.write(&a, (base, 4, b'h' as u32), (&mut e, &mut m));
        let t = c.next_event().unwrap();
        c.run_until(t + 1_000_000_000, &mut e, &mut m);
        assert_eq!(c.take_uart_tx(0)[0].data, b'h' as u16);
    }

    /// SSP1 master, 8-bit frames at 204 MHz / 12 MHz SCK, one frame queued (PCLK = IRC here).
    fn ssp1_send(r: &mut SspRig, w: u32) -> u32 {
        let t = r.c.now;
        r.w(t, SSP1, 0x07); // CR0: 8 bits, SPI, SCR 0
        r.w(t, SSP1 + 0x10, 2); // CPSR 2
        r.w(t, SSP1 + 0x04, 2); // SSE
        r.w(t, SSP1 + 0x08, w);
        let t = r.c.next_event().unwrap();
        r.c.run_until(t + 10_000_000, &mut r.e, &mut r.m);
        let now = r.c.now;
        r.r(now, SSP1 + 0x08)
    }

    /// UM10503 Table 188: SSP1 reaches the bus only through pins muxed to its signals, and
    /// MISO needs the input buffer (EZI = 1).
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    #[test]
    fn ssp_needs_muxed_pins_and_ezi_on_miso() {
        let rig = |(c, m): (Lpc4350, FlatMem)| SspRig { c, m, e: sum_ext() };
        // Muxed as firmware does: the peer sees the frame and answers.
        let mut r = rig(chip());
        assert_eq!(ssp1_send(&mut r, 0x5A), 0x5A);
        assert_eq!(r.e.0.log.len(), 1);
        // MISO muxed without EZI: the peer still gets MOSI, the port receives 0.
        let mut r = rig(bare_chip());
        r.c.diag().set_strict(false);
        mux(&mut r.c, &[("PF_4", 0), ("PF_6", 2), ("PF_7", 2)]);
        assert_eq!(ssp1_send(&mut r, 0x5A), 0);
        assert_eq!(r.e.0.log.len(), 1);
        assert_eq!(r.c.diag().count(crate::diag::Severity::Misuse), 1);
        // Nothing muxed (SFS reset values): the bus sees no frame.
        let mut r = rig(bare_chip());
        r.c.diag().set_strict(false);
        assert_eq!(ssp1_send(&mut r, 0x5A), 0);
        assert!(r.e.0.log.is_empty());
        assert!(r
            .c
            .diag()
            .snapshot()
            .iter()
            .any(|n| n.msg.contains("SSP1_SCK")));
    }

    /// USART0 frames need U0_TXD on a pin, received characters U0_RXD with EZI = 1.
    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn uart_needs_muxed_pins() {
        let send = |c: &mut Lpc4350, m: &mut FlatMem| {
            let mut e = NoExt;
            let a = Access::m4(0);
            let base = 0x4008_1000;
            c.write(&a, (base + 0x0C, 4, 0x83), (&mut e, m));
            c.write(&a, (base, 4, 13), (&mut e, m));
            c.write(&a, (base + 0x0C, 4, 0x03), (&mut e, m));
            c.write(&a, (base + 0x08, 4, 0x07), (&mut e, m));
            c.write(&a, (base, 4, b'h' as u32), (&mut e, m));
            let t = c.next_event().unwrap();
            c.run_until(t + 1_000_000_000, &mut e, m);
        };
        let (mut c, mut m) = bare_chip();
        c.diag().set_strict(false);
        send(&mut c, &mut m);
        assert!(c.take_uart_tx(0).is_empty(), "U0_TXD not muxed");
        // Received character: lost while PF_11 has EZI = 0, kept once it is set.
        let bit_ps = c.p.uart[0].bit_ps().unwrap();
        let ch = |at| UartChar {
            at,
            data: b'x' as u16,
            bits: 8,
            framing_error: false,
            bit_ps,
            parity: None,
            stop_bits: 1,
        };
        mux(&mut c, &[("PF_11", 1)]);
        c.uart_receive(0, ch(c.now));
        let a = Access::m4(c.now + sim_core::PS_PER_MS);
        c.run_until(a.now, &mut NoExt, &mut m);
        assert_eq!(c.read(&a, (0x4008_1014, 4), (&mut NoExt, &mut m)) & 1, 0);
        mux(&mut c, &[("PF_11", 1 | 1 << 6)]);
        c.uart_receive(0, ch(a.now));
        let a = Access::m4(a.now + sim_core::PS_PER_MS);
        c.run_until(a.now, &mut NoExt, &mut m);
        assert_eq!(c.read(&a, (0x4008_1014, 4), (&mut NoExt, &mut m)) & 1, 1);
        // The pad check can be waived for a UART the board connects without pins.
        let (mut c, mut m) = bare_chip();
        c.p.uart_pin_check[0] = false;
        send(&mut c, &mut m);
        assert_eq!(c.take_uart_tx(0)[0].data, b'h' as u16);
    }

    /// I2S0 slave receive needs RX_SCK, RX_WS and RX_SDA with EZI = 1; the transmitter in
    /// 4-pin mode takes its clock from the RX pins and drives TX_SDA.
    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn i2s_slave_needs_muxed_pins() {
        let (mut c, mut m) = bare_chip();
        c.diag().set_strict(false);
        let mut e = NoExt;
        let a = Access::m4(0);
        let b = 0x400A_2000;
        c.write(
            &a,
            (b + 0x04, 4, 0x07E3 & !(1 << 4) & !(1 << 3) | 1 << 5),
            (&mut e, &mut m),
        );
        c.write(&a, (b, 4, 0x07E3 | 1 << 5), (&mut e, &mut m)); // DAO 32-bit, slave, unmuted
        c.write(&a, (b + 0x30, 4, 0x6), (&mut e, &mut m)); // TXMODE: RX clock, TX4PIN
        c.write(&a, (b + 0x08, 4, 0x1234_5678), (&mut e, &mut m));
        c.write(&a, (b + 0x08, 4, 0x9ABC_DEF0), (&mut e, &mut m));
        let f = AudioFrame {
            at: 0,
            slots: vec![1, 2],
            slot_bits: 32,
        };
        c.i2s_receive(0, &f);
        assert_eq!(
            c.p.i2s[0].read(&a, 0x10, 4) >> 8 & 0xF,
            0,
            "pins not muxed: lost"
        );
        assert_eq!(c.i2s_tx_slave(0, 0).slots, vec![0, 0]);
        // The board's pins (spec 02 §8.2): P6_0 RX_SCK, P3_1 RX_WS, P6_2 RX_SDA, P3_2 TX_SDA.
        mux(
            &mut c,
            &[
                ("P6_0", 4 | 1 << 6),
                ("P3_1", 1 | 1 << 6),
                ("P6_2", 3 | 1 << 6),
                ("P3_2", 0),
            ],
        );
        c.i2s_receive(0, &f);
        assert_eq!(c.p.i2s[0].read(&a, 0x10, 4) >> 8 & 0xF, 2);
        assert_eq!(c.i2s_tx_slave(0, 0).slots, vec![0x1234_5678, 0x9ABC_DEF0]);
    }

    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-012, REQ-SIM-008
    #[test]
    fn unclocked_access_is_reported_and_reset_releases_m0() {
        let (mut c, mut m) = chip();
        c.diag().set_strict(false);
        let mut e = NoExt;
        let a = Access::m4(0);
        // Stop CLK_M4_TIMER0, then touch TIMER0.
        c.write(
            &a,
            (0x4005_1000 + branch::M4_TIMER0.off as u32, 4, 0),
            (&mut e, &mut m),
        );
        c.write(&a, (0x4008_4004, 4, 1), (&mut e, &mut m));
        assert_eq!(c.diag().count(crate::diag::Severity::Misuse), 1);
        assert!(c.m0_held());
        c.write(&a, (0x4005_3104, 4, 0), (&mut e, &mut m));
        assert!(!c.m0_held());
        assert!(c.take_resets().contains(&ResetOut {
            output: out::M0APP,
            active: false
        }));
        // CLK_M4_M0APP off while the M0 is out of reset: noted once, and again at a release
        let misuses = |c: &Lpc4350| c.diag().count(crate::diag::Severity::Misuse);
        let clock = 0x4005_1000 + branch::M4_M0APP.off as u32;
        for (addr, v, notes) in [
            (clock, 0, 2),
            (clock, 0, 2),
            (0x4005_3104, 1 << 24, 2),
            (0x4005_3104, 0, 3),
            (clock, 1, 3),
        ] {
            c.write(&a, (addr, 4, v), (&mut e, &mut m));
            assert_eq!(misuses(&c), notes, "{addr:#x} = {v:#x}");
        }
        assert!(c.m0_clocked());
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-021
    /// A read that only looks gives what the plain read gives and changes nothing; with
    /// something to do, or at a register whose read does something, there is no such read.
    #[test]
    fn a_look_is_a_read_that_changes_nothing() {
        let (mut c, mut m) = chip();
        c.diag().set_strict(false);
        let mut e = NoExt;
        let us = |n: u64| Access::m4(n * sim_core::PS_PER_US);
        // USB0 as a device, with its 1 ms interrupt
        for (addr, v) in [(0x4000_61A8, 2), (0x4000_61A4, 1 << 29)] {
            c.write(&us(1), (addr, 4, v), (&mut e, &mut m));
        }
        c.run_until(us(2).now, &mut e, &mut m);
        assert!(c.next_event().is_some_and(|t| t < us(1100).now));
        let late = c.look(&us(1100), (0x4000_4048, 4));
        assert!(
            late.is_none() && c.now() == us(2).now,
            "an event comes first"
        );
        let polled = [
            0x4000_4044,
            0x4000_4048,
            0x4000_6144,
            0x4000_61A4,
            0x4000_61AC,
            0x4000_61BC,
        ];
        let mut seen = 0;
        for t in (3..2500).step_by(7) {
            for addr in polled {
                let mut plain = c.clone();
                let before = (c.irqs(), c.next_event());
                let v = plain.read(&us(t), (addr, 4), (&mut e, &mut m));
                let looked = c.look(&us(t), (addr, 4));
                if let Some((w, next)) = looked {
                    seen += 1;
                    assert_eq!((w, c.irqs_after_look()), (v, before.0), "{addr:#x}");
                    assert_eq!((next, c.next_event()), (before.1, before.1));
                    assert!(before.1.is_none_or(|n| n > us(t).now));
                } else {
                    c.read(&us(t), (addr, 4), (&mut e, &mut m));
                }
                assert_eq!((c.now(), c.irqs()), (plain.now(), plain.irqs()));
                assert_eq!(c.next_event(), plain.next_event(), "{addr:#x} at {t} us");
            }
            c.run_until(us(t).now, &mut e, &mut m);
        }
        assert!(seen > 1000, "{seen}");
        let t = us(2600);
        c.run_until(t.now, &mut e, &mut m);
        for addr in [0x4000_4100, 0x4008_4008, 0x4008_1000, 0x4000_2000] {
            assert!(c.look(&t, (addr, 4)).is_none(), "{addr:#x}");
        }
    }

    // TRLC-LINKS: REQ-SIM-016, REQ-SIM-012, REQ-SIM-008
    #[test]
    fn dma_memory_to_uart_paced_by_requests() {
        let (mut c, mut m) = chip();
        let mut e = NoExt;
        let a = Access::m4(0);
        let u = 0x4008_1000;
        c.write(&a, (u + 0x0C, 4, 0x83), (&mut e, &mut m));
        c.write(&a, (u, 4, 1), (&mut e, &mut m)); // 750 kBd
        c.write(&a, (u + 0x0C, 4, 0x03), (&mut e, &mut m));
        c.write(&a, (u + 0x08, 4, 0x0F), (&mut e, &mut m)); // FIFO + DMA mode
        m.data[..20].copy_from_slice(b"0123456789abcdefghij");
        // DMAMUX line 1 = USART0 TX (sel 1).
        c.write(&a, (0x4004_311C, 4, 1 << 2), (&mut e, &mut m));
        let g = 0x4000_2000;
        c.write(&a, (g + 0x030, 4, 1), (&mut e, &mut m));
        c.write(&a, (g + 0x100, 4, 0x1000_0000), (&mut e, &mut m));
        c.write(&a, (g + 0x104, 4, u), (&mut e, &mut m));
        // 20 bytes, byte widths, SI, dst master 1, TC interrupt.
        c.write(
            &a,
            (g + 0x10C, 4, 20 | (1 << 26) | (1 << 25) | (1 << 31)),
            (&mut e, &mut m),
        );
        c.write(
            &a,
            (g + 0x110, 4, 1 | (1 << 6) | (1 << 11) | (1 << 15)),
            (&mut e, &mut m),
        );
        // 16 bytes fit the FIFO at once; the rest follows the line.
        c.run_until(100_000_000, &mut e, &mut m);
        let ct = c.p.uart[0].char_ps().unwrap();
        c.run_until(30 * ct, &mut e, &mut m);
        let tx: Vec<u8> = c.take_uart_tx(0).iter().map(|x| x.data as u8).collect();
        assert_eq!(&tx[..], b"0123456789abcdefghij");
        assert_eq!(c.m4_irqs() & 4, 4, "GPDMA TC interrupt");
    }
}
