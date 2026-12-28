// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! The whole LPC177x/8x / LPC407x/8x chip minus the CPU core: address decode (UM10562 chapter 2,
//! Tables 3-6), peripheral clock gating by PCONP (§3.3.2.2), pads (IOCON function select, GPIO,
//! pull resistors, open drain, analog mode), interrupt lines (Table 50), reset and the boot ROM
//! decisions (UM10470 §37.3, Fig 172) with the ISP handler and IAP HLE.
//!
//! The board drives it: register accesses from the core ([`Lpc40xx::read`]/[`Lpc40xx::write`]),
//! time ([`Lpc40xx::advance`], [`Lpc40xx::next_event`]), pins, UART frames, and core control
//! ([`CoreEvent`]).

use crate::adc::Adc;
use crate::bus::BusError;
use crate::counter::Counter;
use crate::diag::{Diag, Policy};
use crate::ext::Ext;
use crate::flash::{Crp, Mem, RomIds, PSRAM_BASE, SRAM_BASE};
use crate::gpio::Gpio;
use crate::i2c::I2c;
use crate::iocon::{pins_in_port, AnalogRead, Iocon, IoconOptions, Pull};
use crate::isp::{Isp, IspAction, IspCtx};
use crate::part::Part;
use crate::pwm::{Pwm, PwmOut};
use crate::ssp::Ssp;
use crate::syscon::{ResetCause, Syscon, SysconOptions};
use crate::timer::Timer;
use crate::uart::{Uart, UartKind, WireFrame};
use sim_core::driven::{DrivenPin, FirstTimes};
use sim_core::{Ps, PS_PER_US};

/// What a pad drives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Drive {
    Low,
    High,
    /// Not driven (input, open-drain high, or an input function).
    Released,
    /// PWM waveform: high for `high_ps` of every `period_ps`, a rising edge at `phase`.
    Pwm {
        period_ps: Ps,
        high_ps: Ps,
        phase: Ps,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct PinEvent {
    pub at: Ps,
    pub port: u8,
    pub pin: u8,
    pub drive: Drive,
}

/// Instructions for the board's CPU core.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum CoreEvent {
    /// Hold the core (RESET low, or the ROM ISP handler runs instead of it).
    Hold { at: Ps },
    /// Reset the core and run from the vector table in flash (SP = word 0, PC = word 1).
    Reset { at: Ps },
    /// ISP `G`: run Thumb code at `pc` with stack pointer `sp`, core otherwise as left by ISP.
    Go { at: Ps, pc: u32, sp: u32 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Mode {
    /// RESET pin low (or before power-on).
    Reset,
    /// ROM boot code running; decision at the given time.
    RomBoot { decide_at: Ps },
    /// User code on the core.
    Run,
    /// ROM ISP command handler on UART0.
    Isp,
}

/// One register access, for peripheral traces (REQ-SIM-041).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct TraceRec {
    pub at: Ps,
    pub pc: u32,
    pub addr: u32,
    pub size: u8,
    pub value: u32,
    pub write: bool,
    #[cfg_attr(
        feature = "snapshot",
        serde(deserialize_with = "sim_core::snap::leak_str")
    )]
    pub block: sim_core::StaticStr,
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Config {
    pub iocon: IoconOptions,
    pub syscon: SysconOptions,
    /// Time from RESET release to the boot decision. UM10470 §37.3: "up to 3 ms" before P2.10
    /// is sampled.
    pub rom_boot_ps: Ps,
    pub rom_ids: RomIds,
    pub policy: Policy,
    pub trace: bool,
    /// Pattern the ROM leaves in the RAM it uses (None = leave RAM untouched).
    pub rom_ram_clobber: Option<u8>,
    /// Model the boot ROM (P2.10 / checksum / CRP decision, ISP). If false, RESET release
    /// starts user code at once.
    pub boot_rom: bool,
}

impl Default for Config {
    // TRLC-LINKS: REQ-SIM-008
    fn default() -> Self {
        Config {
            iocon: IoconOptions::default(),
            syscon: SysconOptions::default(),
            rom_boot_ps: 300 * PS_PER_US,
            rom_ids: RomIds::default(),
            policy: Policy::Continue,
            trace: false,
            rom_ram_clobber: Some(0xCD),
            boot_rom: true,
        }
    }
}

/// Function a pad is configured for, parsed from the IOCON FUNC name.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum PinFn {
    Gpio,
    UTxd(u8),
    URxd(u8),
    Pwm(u8, u8),
    PwmCap(u8, u8),
    Mat(u8, u8),
    Cap(u8, u8),
    Sda(u8),
    Scl(u8),
    Sck(u8),
    Mosi(u8),
    Miso(u8),
    Ssel(u8),
    Adc(u8),
    Eint(u8),
    /// Not modelled; reported when selected.
    Other(
        #[cfg_attr(
            feature = "snapshot",
            serde(deserialize_with = "sim_core::snap::leak_str")
        )]
        sim_core::StaticStr,
    ),
    Reserved,
}

// TRLC-LINKS: REQ-SIM-008
fn parse_fn(name: &'static str) -> PinFn {
    match name {
        "GPIO" => PinFn::Gpio,
        "" => PinFn::Reserved,
        _ => FN_PARSERS
            .iter()
            .find_map(|parse| parse(name))
            .unwrap_or(PinFn::Other(name)),
    }
}

/// Parsers for the IOCON function families, tried in order; `None` = not this family.
const FN_PARSERS: [fn(&'static str) -> Option<PinFn>; 7] = [
    parse_uart_fn,
    parse_pwm_fn,
    parse_timer_fn,
    parse_i2c_fn,
    parse_ssp_fn,
    parse_adc_fn,
    parse_eint_fn,
];

// TRLC-LINKS: REQ-SIM-008
fn fn_num(s: &str) -> Option<u8> {
    s.parse::<u8>().ok()
}

// TRLC-LINKS: REQ-SIM-008
/// "1_TXD" -> (1, "TXD").
fn unit_and_fn(s: &str) -> Option<(u8, &str)> {
    let (n, f) = s.split_once('_')?;
    Some((fn_num(n)?, f))
}

// TRLC-LINKS: REQ-SIM-008
fn parse_uart_fn(name: &'static str) -> Option<PinFn> {
    let (n, f) = unit_and_fn(name.strip_prefix('U')?)?;
    Some(match f {
        "TXD" => PinFn::UTxd(n),
        "RXD" => PinFn::URxd(n),
        _ => PinFn::Other(name),
    })
}

// TRLC-LINKS: REQ-SIM-008
/// "PWM1_CAP0" -> PwmCap(1, 0); "PWM1[4]" -> Pwm(1, 4).
fn parse_pwm_fn(name: &'static str) -> Option<PinFn> {
    let r = name.strip_prefix("PWM")?;
    let cap = |r: &str| {
        let (k, m) = r.split_once("_CAP")?;
        Some(PinFn::PwmCap(fn_num(k)?, fn_num(m)?))
    };
    let out = |r: &str| {
        let (k, n) = r.split_once('[')?;
        Some(PinFn::Pwm(fn_num(k)?, fn_num(n.trim_end_matches(']'))?))
    };
    cap(r).or_else(|| out(r))
}

// TRLC-LINKS: REQ-SIM-008
fn parse_timer_fn(name: &'static str) -> Option<PinFn> {
    let (t, f) = unit_and_fn(name.strip_prefix('T')?)?;
    let mat = f
        .strip_prefix("MAT")
        .and_then(fn_num)
        .map(|m| PinFn::Mat(t, m));
    mat.or_else(|| {
        f.strip_prefix("CAP")
            .and_then(fn_num)
            .map(|m| PinFn::Cap(t, m))
    })
}

// TRLC-LINKS: REQ-SIM-008
fn parse_i2c_fn(name: &'static str) -> Option<PinFn> {
    let (n, f) = unit_and_fn(name.strip_prefix("I2C")?)?;
    Some(match f {
        "SDA" => PinFn::Sda(n),
        "SCL" => PinFn::Scl(n),
        _ => PinFn::Other(name),
    })
}

// TRLC-LINKS: REQ-SIM-008
fn parse_ssp_fn(name: &'static str) -> Option<PinFn> {
    let (n, f) = unit_and_fn(name.strip_prefix("SSP")?)?;
    Some(match f {
        "SCK" => PinFn::Sck(n),
        "MOSI" => PinFn::Mosi(n),
        "MISO" => PinFn::Miso(n),
        "SSEL" => PinFn::Ssel(n),
        _ => PinFn::Other(name),
    })
}

// TRLC-LINKS: REQ-SIM-008
fn parse_adc_fn(name: &'static str) -> Option<PinFn> {
    let r = name
        .strip_prefix("ADC0")
        .or_else(|| name.strip_prefix("ADC"))?;
    fn_num(r.trim_start_matches('[').trim_end_matches(']')).map(PinFn::Adc)
}

// TRLC-LINKS: REQ-SIM-008
fn parse_eint_fn(name: &'static str) -> Option<PinFn> {
    name.strip_prefix("EINT").and_then(fn_num).map(PinFn::Eint)
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
fn level_drive(high: bool) -> Drive {
    if high {
        Drive::High
    } else {
        Drive::Low
    }
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
/// Drive of the functions whose pad level does not depend on peripheral state: an idle SSP
/// controller holds SCK and MOSI low and SSEL high; inputs leave the pad released.
fn fixed_drive(f: PinFn) -> Drive {
    match f {
        PinFn::Sck(s) if (s as usize) < 3 => Drive::Low,
        PinFn::Mosi(_) => Drive::Low,
        PinFn::Ssel(_) => Drive::High,
        _ => Drive::Released,
    }
}

/// Peripheral inputs routed to pads by IOCON, collected by `Lpc40xx::route_pin`.
#[derive(Default)]
struct Routes {
    eint: [Option<bool>; 4],
    rx: [bool; 5],
    sda: [bool; 3],
    scl: [bool; 3],
    ssel: [bool; 3],
    adc: [bool; 8],
}

/// One bus access to a peripheral block: time, offset in the block, size, written value.
#[derive(Clone, Copy)]
struct Acc {
    now: Ps,
    off: u32,
    size: u8,
    w: Option<u32>,
}

/// Which on-chip memory an address falls in.
#[derive(Clone, Copy)]
enum MemKind {
    Flash,
    Sram,
    Psram,
}

/// Blocks RSTCON0 resets (UM10562 Table 29): (bit, block), in reset order.
#[derive(Clone, Copy)]
enum Blk {
    Timer(usize),
    Uart(usize),
    Pwm(usize),
    I2c(usize),
    Ssp(usize),
    Adc,
    Gpio,
}

const RSTCON0: [(u32, Blk); 19] = [
    (1, Blk::Timer(0)),
    (2, Blk::Timer(1)),
    (22, Blk::Timer(2)),
    (23, Blk::Timer(3)),
    (3, Blk::Uart(0)),
    (4, Blk::Uart(1)),
    (24, Blk::Uart(2)),
    (25, Blk::Uart(3)),
    (8, Blk::Uart(4)),
    (5, Blk::Pwm(0)),
    (6, Blk::Pwm(1)),
    (7, Blk::I2c(0)),
    (19, Blk::I2c(1)),
    (26, Blk::I2c(2)),
    (21, Blk::Ssp(0)),
    (10, Blk::Ssp(1)),
    (20, Blk::Ssp(2)),
    (12, Blk::Adc),
    (15, Blk::Gpio),
];

// TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
/// Unit number from a block name ("UART3" -> 3).
fn unit_index(name: &str) -> usize {
    name.as_bytes()[name.len() - 1] as usize - b'0' as usize
}

// TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
/// A timer or PWM counter register read is pure unless it is TC/PC (offsets 0x08, 0x10) of a
/// running counter.
fn counter_read_pure<const N: usize>(c: &Counter<N>, off: u32) -> bool {
    !matches!(off, 0x08 | 0x10) || counter_frozen(c)
}

// TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
/// TC/PC do not move with time: counter disabled, held in reset, or counting pin edges.
fn counter_frozen<const N: usize>(c: &Counter<N>) -> bool {
    !c.enabled || c.reset_hold || c.count_mode
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
// ENGMODEL-LINKS: IF-LPC40XX-PERIPH
pub struct Lpc40xx {
    pub part: Part,
    pub cfg: Config,
    pub diag: Diag,
    pub mem: Mem,
    pub syscon: Syscon,
    pub iocon: Iocon,
    pub gpio: Gpio,
    pub uart: Vec<Uart>,
    pub i2c: Vec<I2c>,
    pub ssp: Vec<Ssp>,
    pub timer: Vec<Timer>,
    pub pwm: Vec<Pwm>,
    pub adc: Adc,
    pub mode: Mode,
    pub isp: Option<Isp>,
    now: Ps,
    pclk: u64,
    cclk: u64,
    pin_fn: [[PinFn; 32]; 6],
    ext: [[Option<bool>; 32]; 6],
    level: [u32; 6],
    din: [u32; 6],
    drive: [[Drive; 32]; 6],
    pin_events: Vec<PinEvent>,
    core_events: Vec<CoreEvent>,
    pub trace: Vec<TraceRec>,
    rx_routed: [bool; 5],
    floating: [u32; 6],
    reset_low: bool,
    powered: bool,
    /// Pads (32 per port) the chip has driven, with the pin function, and those the board drove
    /// at the same time.
    driven: FirstTimes,
    fights: FirstTimes,
}

const AHB: &[(u32, &str, i32)] = &[
    (0x2008_0000, "GPDMA", 29),
    (0x2008_4000, "ENET", 30),
    (0x2008_8000, "LCD", 0),
    (0x2008_C000, "USB", 31),
    (0x2009_0000, "CRC", -1),
    (0x2009_4000, "SPIFI", 16),
    (0x2009_8000, "GPIO", 15),
    (0x2009_C000, "EMC", 11),
];

/// APB blocks: (base, name, PCONP bit or -1, PCONP1 bit 3 = comparator as -2).
const APB: &[(u32, &str, i32)] = &[
    (0x4000_0000, "WDT", -1),
    (0x4000_4000, "TIMER0", 1),
    (0x4000_8000, "TIMER1", 2),
    (0x4000_C000, "UART0", 3),
    (0x4001_0000, "UART1", 4),
    (0x4001_4000, "PWM0", 5),
    (0x4001_8000, "PWM1", 6),
    (0x4001_C000, "I2C0", 7),
    (0x4002_0000, "CMP", -2),
    (0x4002_4000, "RTC", 9),
    (0x4002_8000, "GPIOINT", 15),
    (0x4002_C000, "IOCON", 15),
    (0x4003_0000, "SSP1", 10),
    (0x4003_4000, "ADC", 12),
    (0x4003_8000, "CANAFRAM", 13),
    (0x4003_C000, "CANAF", 13),
    (0x4004_0000, "CANCOMMON", 13),
    (0x4004_4000, "CAN1", 13),
    (0x4004_8000, "CAN2", 14),
    (0x4005_C000, "I2C1", 19),
    (0x4008_8000, "SSP0", 21),
    (0x4008_C000, "DAC", -1),
    (0x4009_0000, "TIMER2", 22),
    (0x4009_4000, "TIMER3", 23),
    (0x4009_8000, "UART2", 24),
    (0x4009_C000, "UART3", 25),
    (0x400A_0000, "I2C2", 26),
    (0x400A_4000, "UART4", 8),
    (0x400A_8000, "I2S", 27),
    (0x400A_C000, "SSP2", 20),
    (0x400B_8000, "MCPWM", 17),
    (0x400B_C000, "QEI", 18),
    (0x400C_0000, "SDC", 28),
    (0x400F_C000, "SYSCON", -1),
];

impl Lpc40xx {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(part: Part, cfg: Config) -> Self {
        let mut diag = Diag::new();
        diag.policy = cfg.policy;
        let mut mem = Mem::new(part.flash_size(), part.sram_size(), part.psram_size());
        mem.clobber = cfg.rom_ram_clobber;
        let mut c = Lpc40xx {
            part,
            diag,
            mem,
            syscon: Syscon::new(cfg.syscon),
            iocon: Iocon::new(part.family(), cfg.iocon),
            gpio: Gpio::new(),
            uart: vec![
                Uart::new(0, UartKind::Plain),
                Uart::new(1, UartKind::Modem),
                Uart::new(2, UartKind::Plain),
                Uart::new(3, UartKind::Plain),
                Uart::new(4, UartKind::Uart4),
            ],
            i2c: (0..3).map(I2c::new).collect(),
            ssp: (0..3).map(Ssp::new).collect(),
            timer: (0..4).map(Timer::new).collect(),
            pwm: (0..2).map(Pwm::new).collect(),
            adc: Adc::new(),
            mode: Mode::Reset,
            isp: None,
            now: 0,
            pclk: 0,
            cclk: 0,
            pin_fn: [[PinFn::Gpio; 32]; 6],
            ext: [[None; 32]; 6],
            level: [0; 6],
            din: [0; 6],
            drive: [[Drive::Released; 32]; 6],
            pin_events: Vec::new(),
            core_events: Vec::new(),
            trace: Vec::new(),
            rx_routed: [false; 5],
            floating: [0; 6],
            reset_low: true,
            powered: false,
            driven: FirstTimes::default(),
            fights: FirstTimes::default(),
            cfg,
        };
        c.reparse_all_pins();
        c
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Load a flash image at address 0 (rest of the flash erased).
    pub fn load_flash(&mut self, image: &[u8]) {
        self.mem.flash.fill(0xFF);
        let n = image.len().min(self.mem.flash.len());
        self.mem.flash[..n].copy_from_slice(&image[..n]);
    }

    // ------------------------------------------------------------ reset and boot

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// Power applied at `now` (POR). CRP is latched; with the RESET pin high the ROM boots.
    pub fn power_on(&mut self, now: Ps, reset_pin_low: bool) {
        self.powered = true;
        self.chip_reset(now, ResetCause::PowerOn);
        self.mem.latch_crp(now, &mut self.diag);
        self.reset_low = reset_pin_low;
        if reset_pin_low {
            self.mode = Mode::Reset;
            self.core_events.push(CoreEvent::Hold { at: now });
        } else {
            self.start_rom(now);
        }
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// RESET pin level from the board (true = low = reset asserted).
    pub fn set_reset_pin(&mut self, now: Ps, low: bool) {
        if !self.powered {
            self.power_on(now, low);
            return;
        }
        if low == self.reset_low {
            return;
        }
        self.reset_low = low;
        if low {
            self.advance_all(&mut crate::ext::NoExt, now);
            self.mode = Mode::Reset;
            self.isp = None;
            self.core_events.push(CoreEvent::Hold { at: now });
            self.chip_reset(now, ResetCause::External);
            self.diag.trace(now, "RESET asserted");
        } else {
            self.chip_reset(now, ResetCause::External);
            self.diag.trace(now, "RESET released");
            self.start_rom(now);
        }
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// A reset requested by the core (AIRCR.SYSRESETREQ) or a lockup.
    pub fn system_reset(&mut self, now: Ps, cause: ResetCause) {
        self.chip_reset(now, cause);
        self.isp = None;
        self.core_events.push(CoreEvent::Hold { at: now });
        self.start_rom(now);
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    fn chip_reset(&mut self, now: Ps, cause: ResetCause) {
        self.now = self.now.max(now);
        self.syscon.reset(cause);
        self.iocon.reset();
        self.gpio.reset();
        for u in &mut self.uart {
            u.reset(now);
        }
        for i in &mut self.i2c {
            i.reset();
        }
        for s in &mut self.ssp {
            s.reset();
        }
        for t in &mut self.timer {
            t.reset(now);
        }
        for p in &mut self.pwm {
            p.reset(now);
        }
        self.adc.reset();
        self.reparse_all_pins();
        self.clock_update(now);
        self.refresh(now);
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    fn start_rom(&mut self, now: Ps) {
        if !self.cfg.boot_rom {
            self.mode = Mode::Run;
            self.core_events.push(CoreEvent::Reset { at: now });
            return;
        }
        if let Some(p) = self.cfg.rom_ram_clobber {
            // §37.3.2.9: the boot code uses 0x1000_0120 and the top 32 bytes of RAM
            self.mem.sram[0x120..0x124].fill(p);
            let n = self.mem.sram.len();
            self.mem.sram[n - 32..].fill(p);
        }
        self.mode = Mode::RomBoot {
            decide_at: now + self.cfg.rom_boot_ps,
        };
    }

    /// The boot decision (UM10470 §37.3, Fig 172, Table 734).
    // TRLC-LINKS: REQ-SIM-014
    fn rom_decide(&mut self, now: Ps) {
        let valid = self.mem.valid_user_code();
        let crp = self.mem.crp;
        let p2_10_low = !self.digital_in(2, 10);
        let wdt_flag = self.syscon.rsid() & 4 != 0;
        let isp = if crp == Crp::Crp3 && valid {
            if p2_10_low {
                self.diag.danger(now, "rom.crp3.isp_ignored",
                    "boot: P2.10 low but CRP3 with valid code: ISP request ignored (UM10470 Table 734)");
            }
            false
        } else if p2_10_low && !wdt_flag {
            true
        } else {
            !valid
        };
        self.diag.info(
            now,
            "rom.boot",
            format!(
                "boot ROM: P2.10 {}, user code {}, CRP {:?} -> {}",
                if p2_10_low { "low" } else { "high" },
                if valid { "valid" } else { "invalid" },
                crp,
                if isp { "ISP" } else { "user code" }
            ),
        );
        self.diag.trace(
            now,
            format!("boot decision: {}", if isp { "ISP" } else { "user code" }),
        );
        if isp {
            self.enter_isp(now);
        } else {
            self.mode = Mode::Run;
            self.core_events.push(CoreEvent::Reset { at: now });
        }
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    fn enter_isp(&mut self, now: Ps) {
        self.mode = Mode::Isp;
        self.core_events.push(CoreEvent::Hold { at: now });
        self.syscon.rom_isp_clocks();
        self.syscon.pconp |= 1 << 3 | 1 << 15;
        // UART0 on P0.2 (TXD) / P0.3 (RXD), FUNC 1 (Table 83)
        let mut q = Diag::new();
        q.echo = false;
        self.iocon.write((now, &mut q), (2 * 4, 4), 0x31);
        self.iocon.write((now, &mut q), (3 * 4, 4), 0x31);
        self.reparse_all_pins();
        self.clock_update(now);
        if let Some(p) = self.cfg.rom_ram_clobber {
            // §37.3.2.8: ISP uses 0x1000_0118-0x1000_01FF and the top 32 bytes
            self.mem.sram[0x118..0x200].fill(p);
            let n = self.mem.sram.len();
            self.mem.sram[n - 32..].fill(p);
        }
        self.isp = Some(Isp::enter(now, &mut self.uart[0], &mut self.diag));
        self.refresh(now);
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// [`Lpc40xx::take_core_events`] would return something.
    pub fn has_core_events(&self) -> bool {
        !self.core_events.is_empty()
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    pub fn take_core_events(&mut self) -> Vec<CoreEvent> {
        std::mem::take(&mut self.core_events)
    }

    /// IAP entry reached (board PC hook at 0x1FFF_1FF0): r0 = command table, r1 = results.
    /// Returns the CPU cycles the call takes. Command 57 (re-invoke ISP) holds the core.
    // TRLC-LINKS: REQ-SIM-014
    pub fn iap(&mut self, now: Ps, r0: u32, r1: u32) -> u64 {
        let ids = self.cfg.rom_ids;
        let o = self
            .mem
            .iap((now, &mut self.diag), (r0, r1), (self.part.part_id(), &ids));
        if o.reinvoke_isp {
            self.diag.trace(now, "IAP 57: re-invoke ISP");
            self.enter_isp(now);
        }
        // the CPU waits in the ROM while the flash is busy
        (o.duration as u128 * self.cclk as u128 / sim_core::PS_PER_S as u128) as u64 + 50
    }

    // ------------------------------------------------------------ clocks

    // TRLC-LINKS: REQ-SIM-012
    /// Current CPU clock (the board runs the core at this rate).
    pub fn cclk_hz(&self) -> u64 {
        self.cclk
    }

    // TRLC-LINKS: REQ-SIM-012
    pub fn pclk_hz(&self) -> u64 {
        self.pclk
    }

    // TRLC-LINKS: REQ-SIM-012
    fn clock_update(&mut self, now: Ps) {
        self.syscon.clocks_changed = false;
        let pclk = self.syscon.pclk(now);
        let cclk = self.syscon.cclk(now);
        if pclk != self.pclk {
            self.pclk = pclk;
            self.propagate_pclk(now, pclk);
        }
        if cclk != self.cclk {
            self.cclk = cclk;
            self.diag
                .trace(now, format!("CCLK {cclk} Hz, PCLK {pclk} Hz"));
        }
        self.syscon.check_clocks(now, &mut self.diag);
    }

    // TRLC-LINKS: REQ-SIM-012
    /// A new PCLK for every peripheral that times on it.
    fn propagate_pclk(&mut self, now: Ps, pclk: u64) {
        self.uart.iter_mut().for_each(|u| u.set_pclk(pclk));
        self.i2c.iter_mut().for_each(|i| i.set_pclk(pclk));
        self.ssp.iter_mut().for_each(|s| s.set_pclk(pclk));
        self.timer.iter_mut().for_each(|t| t.set_pclk(now, pclk));
        self.pwm.iter_mut().for_each(|p| p.set_pclk(now, pclk));
        self.adc.set_pclk(pclk);
    }

    // ------------------------------------------------------------ time

    // TRLC-LINKS: REQ-SIM-021
    /// Next time something happens inside the chip.
    pub fn next_event(&self) -> Option<Ps> {
        let rom = match self.mode {
            Mode::RomBoot { decide_at } => Some(decide_at),
            _ => None,
        };
        let isp = self.isp.as_ref().and_then(|i| i.next_event(self.now));
        [
            rom,
            self.syscon.next_event(self.now),
            self.adc.next_event(),
            isp,
        ]
        .into_iter()
        .chain(self.uart.iter().map(Uart::next_event))
        .chain(self.i2c.iter().map(I2c::next_event))
        .chain(self.ssp.iter().map(Ssp::next_event))
        .chain(self.timer.iter().map(Timer::next_event))
        .chain(self.pwm.iter().map(Pwm::next_event))
        .flatten()
        .min()
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Run the chip up to `now`.
    pub fn advance(&mut self, ext: &mut dyn Ext, now: Ps) {
        self.advance_all(ext, now);
    }

    // TRLC-LINKS: REQ-SIM-021
    fn advance_all(&mut self, ext: &mut dyn Ext, now: Ps) {
        let mut guard = 0u64;
        loop {
            let t = match self.next_event() {
                Some(t) if t <= now => t.max(self.now),
                _ => break,
            };
            self.step_to(ext, t);
            guard += 1;
            if guard > 10_000_000 {
                self.diag
                    .unimpl(t, "chip.livelock", "chip event loop did not progress");
                break;
            }
        }
        self.step_to(ext, now);
    }

    // TRLC-LINKS: REQ-SIM-021
    fn step_to(&mut self, ext: &mut dyn Ext, t: Ps) {
        let t = t.max(self.now);
        self.now = t;
        if matches!(self.mode, Mode::RomBoot { decide_at } if decide_at <= t) {
            self.rom_decide(t);
        }
        if self.clocks_due(t) {
            self.clock_update(t);
        }
        let outs = self.advance_peripherals(ext, t);
        self.poll_isp(t);
        if outs || self.uart.iter().any(|u| u.break_on) {
            self.refresh(t);
        }
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-021
    /// A SYSCON clock event falls due at `t` or software changed a clock setting.
    fn clocks_due(&self, t: Ps) -> bool {
        self.syscon
            .next_event(t.saturating_sub(1))
            .is_some_and(|x| x <= t)
            || self.syscon.clocks_changed
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Run every peripheral to `t`; true when a timer match or PWM output changed.
    fn advance_peripherals(&mut self, ext: &mut dyn Ext, t: Ps) -> bool {
        for u in &mut self.uart {
            u.advance(t, &mut self.diag);
        }
        for i in &mut self.i2c {
            i.advance(ext, t, &mut self.diag);
        }
        for s in &mut self.ssp {
            s.advance(ext, t);
        }
        let mut outs = false;
        for x in &mut self.timer {
            x.advance(t);
            outs |= std::mem::take(&mut x.mat_changed);
        }
        for p in &mut self.pwm {
            p.advance(t);
            outs |= std::mem::take(&mut p.out_changed);
        }
        self.adc.advance(t, &mut self.diag);
        outs
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// In ISP mode, let the ROM command handler serve UART0 up to `t`.
    fn poll_isp(&mut self, t: Ps) {
        if self.mode != Mode::Isp {
            return;
        }
        let Some(isp) = &mut self.isp else {
            return;
        };
        let a = isp.poll(IspCtx {
            now: t,
            uart: &mut self.uart[0],
            mem: &mut self.mem,
            diag: &mut self.diag,
            part_id: self.part.part_id(),
            ids: &self.cfg.rom_ids,
        });
        self.uart[0].advance(t, &mut self.diag);
        if let Some(IspAction::Go { addr }) = a {
            self.isp_go(t, addr);
        }
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    fn isp_go(&mut self, t: Ps, addr: u32) {
        self.mode = Mode::Run;
        self.isp = None;
        if addr == 0 {
            // The manual does not say what "G 0 T" does on a Cortex-M part; the vector table is
            // not code, so the model starts from the vectors like a reset.
            self.diag.warn(t, "isp.go0",
                "ISP G 0 T: modelled as a start from the flash vector table (behaviour not documented)");
            self.core_events.push(CoreEvent::Reset { at: t });
        } else {
            let sp = Isp::go_sp(&self.mem);
            self.core_events.push(CoreEvent::Go {
                at: t,
                pc: addr | 1,
                sp,
            });
        }
    }

    // ------------------------------------------------------------ interrupts

    // TRLC-LINKS: REQ-SIM-008
    /// NVIC interrupt request lines, bit n = IRQ n (UM10562 Table 50).
    pub fn irq_lines(&self) -> u64 {
        let mut l = 0u64;
        let mut set = |n: u32, v: bool| {
            if v {
                l |= 1 << n;
            }
        };
        for (i, t) in self.timer.iter().enumerate() {
            set(1 + i as u32, t.irq());
        }
        for i in 0..4 {
            set(5 + i as u32, self.uart[i].irq());
        }
        set(35, self.part.has_uart4() && self.uart[4].irq());
        set(9, self.pwm[1].irq());
        set(39, self.pwm[0].irq());
        for i in 0..3 {
            set(10 + i as u32, self.i2c[i].irq());
        }
        set(14, self.ssp[0].irq());
        set(15, self.ssp[1].irq());
        set(36, self.ssp[2].irq());
        set(16, self.syscon.plock_irq(0, self.now));
        set(32, self.syscon.plock_irq(1, self.now));
        for n in 0..4 {
            set(18 + n as u32, self.syscon.eint_irq(n));
        }
        set(22, self.adc.irq());
        set(38, self.gpio.irq());
        if self.mode != Mode::Run {
            0
        } else {
            l
        }
    }

    // ------------------------------------------------------------ pads

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    fn reparse_all_pins(&mut self) {
        for port in 0..6u8 {
            for pin in 0..pins_in_port(port) {
                self.reparse_pin(port, pin);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    fn reparse_pin(&mut self, port: u8, pin: u8) {
        let f = parse_fn(self.iocon.func_name(port, pin));
        self.pin_fn[port as usize][pin as usize] = f;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// External drive on a pad from the board: `(port, pin, level)`, level None = released.
    pub fn set_input(
        &mut self,
        ext: &mut dyn Ext,
        now: Ps,
        (port, pin, level): (u8, u8, Option<bool>),
    ) {
        self.advance_all(ext, now);
        if (port as usize) < 6 && pin < 32 {
            self.ext[port as usize][pin as usize] = level;
        }
        self.refresh(now);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// What the chip drives on a pad.
    pub fn drive(&self, port: u8, pin: u8) -> Drive {
        self.drive[port as usize][pin as usize]
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    pub fn take_pin_changes(&mut self) -> Vec<PinEvent> {
        std::mem::take(&mut self.pin_events)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    fn pad_drive(&mut self, now: Ps, port: u8, pin: u8) -> Drive {
        let d = self.function_drive(now, port, pin);
        if self.iocon.open_drain(port, pin) && d == Drive::High {
            Drive::Released
        } else {
            d
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// What the pad's selected function drives (before open drain).
    fn function_drive(&mut self, now: Ps, port: u8, pin: u8) -> Drive {
        let (p, n) = (port as usize, pin as usize);
        match self.pin_fn[p][n] {
            PinFn::Gpio => self.gpio_drive(p, n),
            PinFn::UTxd(u) => self.txd_drive(u as usize),
            PinFn::Pwm(k, ch) => self.pwm_drive(now, k as usize, ch),
            PinFn::Mat(t, m) => self.mat_drive(t as usize, m as usize),
            PinFn::Other(name) => {
                self.diag.unimpl(now, &format!("pin.fn.{name}"), format!(
                    "P{port}.{pin} configured for {name}: function not modelled (pad left released)"));
                Drive::Released
            }
            f => fixed_drive(f),
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    fn gpio_drive(&self, p: usize, n: usize) -> Drive {
        if self.gpio.dir[p] >> n & 1 != 0 {
            level_drive(self.gpio.latch[p] >> n & 1 != 0)
        } else {
            Drive::Released
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// UARTn TXD idles high; LCR break holds it low.
    fn txd_drive(&self, u: usize) -> Drive {
        level_drive(!(u < self.uart.len() && self.uart[u].break_on))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    fn pwm_drive(&mut self, now: Ps, k: usize, ch: u8) -> Drive {
        if k >= 2 || !(1..=6).contains(&ch) {
            return Drive::Released;
        }
        match self.pwm[k].output(now, ch as usize) {
            PwmOut::Low => Drive::Low,
            PwmOut::High => Drive::High,
            PwmOut::Wave {
                period_ps,
                high_ps,
                phase,
            } => Drive::Pwm {
                period_ps,
                high_ps,
                phase,
            },
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    fn mat_drive(&self, t: usize, m: usize) -> Drive {
        if t < 4 && m < 4 {
            level_drive(self.timer[t].mat(m))
        } else {
            Drive::Released
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    fn pad_level(&mut self, now: Ps, (port, pin): (u8, u8), d: Drive) -> bool {
        let (p, n) = (port as usize, pin as usize);
        let ext = self.ext[p][n];
        let last = self.level[p] >> n & 1 != 0;
        self.floating[p] &= !(1 << n);
        match d {
            Drive::Low | Drive::High => {
                let v = d == Drive::High;
                self.warn_contention(now, (port, pin), (v, ext));
                v
            }
            Drive::Pwm {
                high_ps, period_ps, ..
            } => 2 * high_ps >= period_ps,
            Drive::Released => match ext {
                Some(e) => e,
                None => self.pulled_level((port, pin), last),
            },
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// The chip drives `v` while the board drives `ext`: report a fight.
    fn warn_contention(&mut self, now: Ps, (port, pin): (u8, u8), (v, ext): (bool, Option<bool>)) {
        let Some(e) = ext.filter(|&e| e != v) else {
            return;
        };
        self.diag.warn(
            now,
            &format!("pin.contention.P{port}.{pin}"),
            format!(
                "P{port}.{pin}: chip drives {} while the board drives {}",
                v as u8, e as u8
            ),
        );
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// Level of an undriven pad from its pull resistor mode (`last` = its previous level).
    fn pulled_level(&mut self, (port, pin): (u8, u8), last: bool) -> bool {
        match self.iocon.pull(port, pin) {
            Pull::Up => true,
            Pull::Down => false,
            Pull::Repeater => last,
            Pull::None => {
                if !self.iocon.analog_mode(port, pin) {
                    // reported when software reads it (an unused floating pad is normal)
                    self.floating[port as usize] |= 1 << pin;
                }
                last
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// Digital input value of a pin as GPIO PIN reads it (inversion and analog mode applied).
    pub fn digital_in(&self, port: u8, pin: u8) -> bool {
        self.din[port as usize] >> pin & 1 != 0
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    fn digital_of(&mut self, now: Ps, (port, pin): (u8, u8), level: bool) -> bool {
        if !self.iocon.analog_mode(port, pin) {
            return level ^ self.iocon.inverted(port, pin);
        }
        if self.pin_fn[port as usize][pin as usize] == PinFn::Gpio {
            self.diag.warn(now, &format!("pin.analog.P{port}.{pin}"), format!(
                "P{port}.{pin} is in analog mode: digital input not valid (UM10562 §8.5.1.3), read as {:?}",
                self.iocon.opts.analog_read));
        }
        match self.iocon.opts.analog_read {
            AnalogRead::Zero => false,
            AnalogRead::One => true,
            AnalogRead::PinLevel => level,
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// Re-resolve every pad; emit drive changes and input edges.
    fn refresh(&mut self, now: Ps) {
        for port in 0..6u8 {
            self.refresh_port(now, port);
        }
        let mut r = Routes::default();
        for port in 0..6u8 {
            for pin in 0..pins_in_port(port) {
                self.route_pin((port, pin), &mut r);
            }
        }
        self.apply_routes(&r);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// Re-resolve the pads of one port: drive, level and digital input.
    fn refresh_port(&mut self, now: Ps, port: u8) {
        let p = port as usize;
        let (mut lv, mut di) = (0u32, 0u32);
        for pin in 0..pins_in_port(port) {
            let (l, d) = self.resolve_pad(now, (port, pin));
            lv |= (l as u32) << pin;
            di |= (d as u32) << pin;
        }
        self.level[p] = lv;
        let old = self.din[p];
        self.din[p] = di;
        if old != di {
            self.input_edges(now, p, (old, di));
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// Drive (a change becomes a pin event), level and digital input of one pad.
    fn resolve_pad(&mut self, now: Ps, (port, pin): (u8, u8)) -> (bool, bool) {
        let (p, n) = (port as usize, pin as usize);
        let d = self.pad_drive(now, port, pin);
        if d != self.drive[p][n] {
            self.drive[p][n] = d;
            self.pin_events.push(PinEvent {
                at: now,
                port,
                pin,
                drive: d,
            });
        }
        self.note_driven(now, (port, pin), d);
        let l = self.pad_level(now, (port, pin), d);
        (l, self.digital_of(now, (port, pin), l))
    }

    // TRLC-LINKS: REQ-SIM-110
    /// Remember a pad that the chip drives, or that has a function going both ways (I2C) or not
    /// modelled. An open-drain line that the board pulls low too is no fight.
    fn note_driven(&mut self, now: Ps, (port, pin): (u8, u8), d: Drive) {
        let f = self.pin_fn[port as usize][pin as usize];
        let shared = matches!(f, PinFn::Sda(_) | PinFn::Scl(_) | PinFn::Other(_));
        if d == Drive::Released && !shared {
            return;
        }
        let n = port as usize * 32 + pin as usize;
        let func = u16::from(self.iocon.func(port, pin));
        self.driven.note(n, now, func);
        if d != Drive::Released && self.ext[port as usize][pin as usize].is_some() {
            self.fights.note(n, now, func);
        }
    }

    // TRLC-LINKS: REQ-SIM-110
    /// The pads the chip has driven so far.
    pub fn driven_pins(&self) -> Vec<DrivenPin> {
        let pads = (0..6u8).flat_map(|p| (0..32u8).map(move |n| (p, n)));
        pads.filter_map(|(port, pin)| {
            let n = port as usize * 32 + pin as usize;
            let (at, func) = self.driven.get(n)?;
            Some(DrivenPin {
                pin: format!("P{port}.{pin}"),
                at,
                by: self.iocon.func_name_at(port, pin, func).to_string(),
                fight: self.fights.get(n).map(|f| f.0),
            })
        })
        .collect()
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// Digital inputs of port `p` changed from `old` to `di`: GPIO interrupts and captures.
    fn input_edges(&mut self, now: Ps, p: usize, (old, di): (u32, u32)) {
        self.gpio.edges(p, old, di);
        let ch = old ^ di;
        for pin in (0..32u8).filter(|&pin| ch >> pin & 1 != 0) {
            let v = di >> pin & 1 != 0;
            self.capture_edge(now, self.pin_fn[p][pin as usize], v);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// An input edge on a timer or PWM capture pin.
    fn capture_edge(&mut self, now: Ps, f: PinFn, v: bool) {
        match f {
            PinFn::Cap(t, m) if (t as usize) < 4 && m < 2 => {
                self.timer[t as usize].cap_input(now, m as usize, v)
            }
            PinFn::PwmCap(k, m) if (k as usize) < 2 && m < 2 => {
                self.pwm[k as usize].cap_input(now, m as usize, v)
            }
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// Note which peripheral inputs pad (port, pin) routes (EINT, RXD, I2C, SSEL, ADC).
    fn route_pin(&self, (port, pin): (u8, u8), r: &mut Routes) {
        match self.pin_fn[port as usize][pin as usize] {
            PinFn::Eint(n) if n < 4 => r.eint[n as usize] = Some(self.digital_in(port, pin)),
            PinFn::URxd(u) if u < 5 => r.rx[u as usize] = true,
            PinFn::Sda(i) if i < 3 => r.sda[i as usize] = true,
            PinFn::Scl(i) if i < 3 => r.scl[i as usize] = true,
            PinFn::Ssel(s) if s < 3 => r.ssel[s as usize] = true,
            PinFn::Adc(a) if a < 8 => r.adc[a as usize] = self.iocon.analog_mode(port, pin),
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// Hand the routing found by `route_pin` to the peripherals.
    fn apply_routes(&mut self, r: &Routes) {
        for (n, e) in r.eint.iter().enumerate() {
            match e {
                Some(v) => self.syscon.eint_input(n, *v, true),
                None => self.syscon.eint_input(n, true, false),
            }
        }
        for i in 0..3 {
            self.i2c[i].routed = r.sda[i] && r.scl[i];
            self.ssp[i].ssel_routed = r.ssel[i];
        }
        self.adc.routed = r.adc;
        self.rx_routed = r.rx;
    }

    // ------------------------------------------------------------ UART frames

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// A frame arrives on UARTn RXD (the board picks the UART from its wiring).
    ///
    /// Frames may be handed over before their start time (a whole message at once): the UART
    /// samples each at its own time; the chip is not advanced past its current time here.
    pub fn uart_rx(&mut self, ext: &mut dyn Ext, n: usize, f: WireFrame) {
        let _ = ext;
        if !self.rx_routed[n] {
            self.diag.warn(
                f.start,
                &format!("uart{n}.rx.pins"),
                format!("frame for UART{n} RXD but no pin selects U{n}_RXD: lost"),
            );
            return;
        }
        if !self.powered_on(n) {
            self.diag.warn(
                f.start,
                &format!("uart{n}.rx.off"),
                format!("frame for UART{n} while its PCONP bit is 0: lost"),
            );
            return;
        }
        if n == 0 && self.isp_autobaud(&f) {
            return;
        }
        self.uart[n].receive(f);
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// In ISP mode before autobaud, UART0 frames go to the ROM's synchronisation; true if taken.
    fn isp_autobaud(&mut self, f: &WireFrame) -> bool {
        if self.mode != Mode::Isp {
            return false;
        }
        let Some(isp) = self.isp.as_mut().filter(|i| i.wants_autobaud()) else {
            return false;
        };
        isp.sync_frame(f.start, f, (&mut self.uart[0], &mut self.diag));
        true
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    fn powered_on(&self, uart: usize) -> bool {
        let bit = [3, 4, 24, 25, 8][uart];
        self.syscon.pconp >> bit & 1 != 0
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// Frames transmitted on UARTn TXD since the last call (only if a pin selects Un_TXD).
    pub fn take_uart_tx(&mut self, n: usize) -> Vec<WireFrame> {
        let v = std::mem::take(&mut self.uart[n].tx_out);
        // called after every step: nothing sent is the common case, and the pin scan below is
        // not free
        if v.is_empty() {
            return v;
        }
        let routed = (0..6u8).any(|p| {
            (0..pins_in_port(p))
                .any(|q| self.pin_fn[p as usize][q as usize] == PinFn::UTxd(n as u8))
        });
        if !routed {
            self.diag.warn(
                v[0].start,
                &format!("uart{n}.tx.pins"),
                format!("UART{n} transmitted but no pin selects U{n}_TXD: frames dropped"),
            );
            return Vec::new();
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// Set an ADC input voltage `(channel, volts)` (channel n = AD0[n]).
    pub fn set_analog(&mut self, ext: &mut dyn Ext, now: Ps, (ch, volts): (usize, f64)) {
        self.advance_all(ext, now);
        self.adc.set_input(ch, volts);
    }

    // ------------------------------------------------------------ bus

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    /// True when reading `addr` now has no side effect and its value cannot change before
    /// `next_event()` except through a write, a pin input or a UART frame from the board: a
    /// core spinning on it may skip to the next event. Conservative: false when unsure
    /// (free-running counters, FIFO data registers, read-to-clear status with flags set).
    pub fn read_is_pure(&self, addr: u32, size: u8) -> bool {
        if self.mem_of(addr, size as u32).is_some() {
            return true;
        }
        let Some((base, name, bit)) = Self::block_of(addr) else {
            return false;
        };
        self.block_powered(bit) && self.block_read_pure(name, addr - base)
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    /// `read_is_pure` for a powered peripheral block at offset `off`.
    fn block_read_pure(&self, name: &str, off: u32) -> bool {
        let w = off & !3;
        if let Some(pure) = self.counter_pure(name, w) {
            return pure;
        }
        match name {
            "GPIO" | "GPIOINT" | "IOCON" | "I2C0" | "I2C1" | "I2C2" => true,
            "SYSCON" => !matches!(w, 0x08C | 0x0AC),
            "UART0" | "UART1" | "UART2" | "UART3" | "UART4" => {
                self.uart[unit_index(name)].read_is_pure(off)
            }
            "SSP0" | "SSP1" | "SSP2" => w != 0x08,
            // data registers clear DONE/OVERRUN when read
            "ADC" => !(0x04..=0x2C).contains(&w),
            _ => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    /// `read_is_pure` of timer and PWM registers (None for other blocks): TC/PC count
    /// continuously; the rest is static between events.
    fn counter_pure(&self, name: &str, off: u32) -> Option<bool> {
        match name {
            "TIMER0" | "TIMER1" | "TIMER2" | "TIMER3" => {
                Some(counter_read_pure(&self.timer[unit_index(name)].c, off))
            }
            "PWM0" | "PWM1" => Some(counter_read_pure(&self.pwm[unit_index(name)].c, off)),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    /// The on-chip memory holding all `n` bytes at `addr`, and the offset in it.
    fn mem_of(&self, addr: u32, n: u32) -> Option<(MemKind, usize)> {
        let m = &self.mem;
        if (addr as u64 + n as u64) <= m.flash.len() as u64 {
            Some((MemKind::Flash, addr as usize))
        } else if addr >= SRAM_BASE && addr - SRAM_BASE + n <= m.sram.len() as u32 {
            Some((MemKind::Sram, (addr - SRAM_BASE) as usize))
        } else if addr >= PSRAM_BASE && addr - PSRAM_BASE + n <= m.psram.len() as u32 {
            Some((MemKind::Psram, (addr - PSRAM_BASE) as usize))
        } else {
            None
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn block_of(addr: u32) -> Option<(u32, &'static str, i32)> {
        let tab = if addr >= 0x4000_0000 { APB } else { AHB };
        let base = addr & !0x3FFF;
        tab.iter().find(|b| b.0 == base).copied()
    }

    // TRLC-LINKS: REQ-SIM-008
    fn block_powered(&self, bit: i32) -> bool {
        match bit {
            -1 => true,
            -2 => self.syscon.read_pconp1() & 8 != 0,
            b => self.syscon.pconp >> b & 1 != 0,
        }
    }

    /// Register or memory read by the core at `(now, pc)` of `(addr, size)`. Returns (value,
    /// wait cycles).
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009, REQ-SIM-041
    pub fn read(
        &mut self,
        ext: &mut dyn Ext,
        (now, pc): (Ps, u32),
        (addr, size): (u32, u8),
    ) -> Result<(u32, u32), BusError> {
        let v = self.access(ext, (now, pc), (addr, size, None))?;
        Ok((v, 0))
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    /// Register or memory write by the core at `(now, pc)` of `(addr, size, value)`. Returns
    /// wait cycles.
    pub fn write(
        &mut self,
        ext: &mut dyn Ext,
        (now, pc): (Ps, u32),
        (addr, size, value): (u32, u8, u32),
    ) -> Result<u32, BusError> {
        self.access(ext, (now, pc), (addr, size, Some(value)))?;
        Ok(0)
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    fn mem_rw(buf: &mut [u8], off: usize, (size, w): (u8, Option<u32>)) -> u32 {
        let n = size as usize;
        match w {
            Some(v) => {
                buf[off..off + n].copy_from_slice(&v.to_le_bytes()[..n]);
                0
            }
            None => {
                let mut b = [0u8; 4];
                b[..n].copy_from_slice(&buf[off..off + n]);
                u32::from_le_bytes(b)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    fn access(
        &mut self,
        ext: &mut dyn Ext,
        (now, pc): (Ps, u32),
        (addr, size, w): (u32, u8, Option<u32>),
    ) -> Result<u32, BusError> {
        // memories first (hot path, no time advance needed)
        if let Some(m) = self.mem_of(addr, size as u32) {
            return Ok(self.mem_access((now, pc), m, (addr, size, w)));
        }
        self.diag.pc = Some(pc);
        let r = self.access_slow(ext, now, (addr, size, w));
        self.diag.pc = None;
        if let (true, Ok(v)) = (self.cfg.trace, r) {
            self.trace.push(TraceRec {
                at: now,
                pc,
                addr,
                size,
                value: w.unwrap_or(v),
                write: w.is_some(),
                block: Self::block_of(addr).map(|b| b.1).unwrap_or("MEM"),
            });
        }
        r
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    /// Access to on-chip memory `m` (kind, offset); flash is read-only on the bus.
    fn mem_access(
        &mut self,
        (now, pc): (Ps, u32),
        (kind, off): (MemKind, usize),
        (addr, size, w): (u32, u8, Option<u32>),
    ) -> u32 {
        let buf = match (kind, w) {
            (MemKind::Flash, Some(v)) => {
                self.diag.pc = Some(pc);
                self.diag.warn(now, "flash.write", format!(
                    "write of {v:#x} to flash address {addr:#x}: flash is programmed only through IAP/ISP; ignored"));
                self.diag.pc = None;
                return 0;
            }
            (MemKind::Flash, None) => &mut self.mem.flash,
            (MemKind::Sram, _) => &mut self.mem.sram,
            (MemKind::Psram, _) => &mut self.mem.psram,
        };
        Self::mem_rw(buf, off, (size, w))
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    fn access_slow(
        &mut self,
        ext: &mut dyn Ext,
        now: Ps,
        (addr, size, w): (u32, u8, Option<u32>),
    ) -> Result<u32, BusError> {
        if (0x1FFF_0000..0x1FFF_8000).contains(&addr) {
            return Self::boot_rom_read(addr, w);
        }
        if (0x0020_0000..0x0020_1000).contains(&addr) {
            return Ok(self.flash_ctl(now, addr - 0x0020_0000, w));
        }
        if !(0x2008_0000..0x200A_0000).contains(&addr)
            && !(0x4000_0000..0x4010_0000).contains(&addr)
        {
            self.report_undecoded(now, addr, w);
            return Err(BusError { addr });
        }
        Ok(self.peripheral_access(
            ext,
            addr,
            Acc {
                now,
                off: 0,
                size,
                w,
            },
        ))
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    /// Boot ROM: content not public. Reads return a Thumb "BX LR" at the IAP entry (the
    /// board's PC hook normally intercepts it first) and 0 elsewhere; writes are bus errors.
    fn boot_rom_read(addr: u32, w: Option<u32>) -> Result<u32, BusError> {
        if w.is_some() {
            return Err(BusError { addr });
        }
        let off = addr - 0x1FFF_1FF0;
        let stub: u32 = 0x4770;
        Ok(if addr & !3 == 0x1FFF_1FF0 {
            (stub >> (8 * (off & 3))) & 0xFFFF
        } else {
            0
        })
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    /// An access outside the peripheral areas and on-chip memories: unmodelled external
    /// memory or a bus error.
    fn report_undecoded(&mut self, now: Ps, addr: u32, w: Option<u32>) {
        let region = match addr {
            0x2800_0000..=0x28FF_FFFF => Some("SPIFI memory"),
            0x8000_0000..=0xDFFF_FFFF => Some("EMC memory"),
            _ => None,
        };
        if let Some(r) = region {
            self.diag.unimpl(
                now,
                &format!("mem.{r}"),
                format!("access to {r} at {addr:#x}: no external memory modelled on this board"),
            );
        } else {
            self.diag.warn(
                now,
                &format!("bus.unmapped.{:x}", addr & !0xFFF),
                format!(
                    "bus error: {} {addr:#x} is not decoded (UM10562 Table 3)",
                    if w.is_some() { "write" } else { "read" }
                ),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    /// Access to the AHB/APB peripheral areas (`a.off` ignored: computed from `addr`).
    fn peripheral_access(&mut self, ext: &mut dyn Ext, addr: u32, a: Acc) -> u32 {
        let now = a.now;
        let Some((base, name, bit)) = Self::block_of(addr) else {
            self.diag.unimpl(
                now,
                &format!("bus.reserved.{:x}", addr & !0x3FFF),
                format!("access to reserved peripheral slot {addr:#x}: read as 0, write ignored"),
            );
            return 0;
        };
        if !self.block_powered(bit) {
            self.diag.warn(now, &format!("pconp.{name}"), format!(
                "{name} accessed at {addr:#x} with its PCONP bit {bit} = 0: no valid access (UM10562 §3.3.2.2); \
                 read as 0, write ignored"));
            return 0;
        }
        self.advance_all(ext, now);
        let off = addr - base;
        let r = self.dispatch(ext, name, Acc { off, ..a });
        if self.syscon.clocks_changed {
            self.clock_update(now);
        }
        if a.w.is_some() {
            self.after_write(now);
        }
        r.unwrap_or_else(|| self.no_register(now, name, off))
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    fn no_register(&mut self, now: Ps, name: &str, off: u32) -> u32 {
        self.diag.warn(
            now,
            &format!("reg.{name}.{off:x}"),
            format!("{name}+{off:#x}: no register at this offset: read as 0, write ignored"),
        );
        0
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    fn after_write(&mut self, now: Ps) {
        let (r0, r1) = std::mem::take(&mut self.syscon.reset_request);
        if r0 != 0 || r1 != 0 {
            self.peripheral_resets(now, r0, r1);
        }
        self.refresh(now);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// RSTCON0/1 (Tables 29, 30): reset the selected blocks.
    fn peripheral_resets(&mut self, now: Ps, r0: u32, r1: u32) {
        for (k, blk) in RSTCON0 {
            if r0 >> k & 1 != 0 {
                self.reset_block(now, blk);
            }
        }
        if r1 & 1 != 0 {
            self.iocon.reset();
            self.reparse_all_pins();
        }
        let modelled = RSTCON0.iter().fold(0u32, |m, (k, _)| m | 1 << k);
        if r0 & !modelled != 0 || r1 & !1 != 0 {
            self.diag.unimpl(
                now,
                "syscon.rstcon",
                format!(
                    "RSTCON reset of unmodelled blocks {:#x}/{:#x}",
                    r0 & !modelled,
                    r1 & !1
                ),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn reset_block(&mut self, now: Ps, blk: Blk) {
        match blk {
            Blk::Timer(i) => self.timer[i].reset(now),
            Blk::Uart(i) => self.uart[i].reset(now),
            Blk::Pwm(i) => self.pwm[i].reset(now),
            Blk::I2c(i) => self.i2c[i].reset(),
            Blk::Ssp(i) => self.ssp[i].reset(),
            Blk::Adc => self.adc.reset(),
            Blk::Gpio => self.gpio.reset(),
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    fn flash_ctl(&mut self, now: Ps, off: u32, w: Option<u32>) -> u32 {
        match w {
            None => self.flash_ctl_read(now, off),
            Some(v) => self.flash_ctl_write(now, off, v),
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Flash signature generation registers (UM10470 §37.10): FMSSTART, FMSSTOP, FMSW0-3,
    /// FMSTAT.
    fn flash_ctl_read(&mut self, now: Ps, off: u32) -> u32 {
        let m = &self.mem;
        let done = m.fms_done_at.is_some_and(|t| now >= t);
        match off {
            0x20 => m.fms_start,
            0x24 => m.fms_stop,
            0x2C..=0x38 if done => m.fms_w[((off - 0x2C) / 4) as usize],
            0x2C..=0x38 => 0,
            0xFE0 => (done as u32) << 2,
            _ => self.flash_ctl_unimpl(now, off),
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    fn flash_ctl_write(&mut self, now: Ps, off: u32, v: u32) -> u32 {
        match off {
            0x20 => self.mem.fms_start = v & 0x1_FFFF,
            0x24 => self.write_fmsstop(now, v),
            0xFE8 if v & 4 != 0 => self.mem.fms_done_at = None,
            0xFE8 => {}
            _ => return self.flash_ctl_unimpl(now, off),
        }
        0
    }

    // TRLC-LINKS: REQ-SIM-014
    /// FMSSTOP; bit 17 starts the signature generation over FMSSTART..stop.
    fn write_fmsstop(&mut self, now: Ps, v: u32) {
        let m = &mut self.mem;
        m.fms_stop = v & 0x3_FFFF;
        if v & (1 << 17) == 0 {
            return;
        }
        let (s, e) = (m.fms_start, v & 0x1_FFFF);
        m.fms_w = m.signature(s, e);
        // §37.10.2: int(60 / tcy + 3) AHB clocks per 128-bit word
        let tcy_ns = 1e9 / self.cclk.max(1) as f64;
        let clocks = ((60.0 / tcy_ns) as u64 + 3) * (e.saturating_sub(s) as u64 + 1);
        let ps = (clocks as u128 * sim_core::PS_PER_S as u128 / self.cclk.max(1) as u128) as Ps;
        m.fms_done_at = Some(now + ps);
    }

    // TRLC-LINKS: REQ-SIM-014
    fn flash_ctl_unimpl(&mut self, now: Ps, off: u32) -> u32 {
        self.diag.unimpl(
            now,
            &format!("flashctl.{off:x}"),
            format!("flash controller / EEPROM register 0x0020_0000+{off:#x} not modelled"),
        );
        0
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    fn dispatch(&mut self, ext: &mut dyn Ext, name: &'static str, a: Acc) -> Option<u32> {
        match name {
            "SYSCON" => match a.w {
                None => self.syscon.read(a.now, a.off, a.size),
                Some(v) => (self.syscon)
                    .write((a.now, &mut self.diag), (a.off, a.size), v)
                    .then_some(0),
            },
            "IOCON" => self.iocon_rw(a),
            "GPIO" => self.gpio_rw(a),
            "GPIOINT" => match a.w {
                None => self.gpio.int_read(a.off, a.size),
                Some(v) => self.gpio.int_write(a.off, a.size, v).then_some(0),
            },
            _ => self.dispatch_unit(ext, name, a),
        }
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    /// Numbered peripheral units (UARTn, I2Cn, SSPn, TIMERn, PWMn, ADC) and unmodelled blocks.
    fn dispatch_unit(&mut self, ext: &mut dyn Ext, name: &'static str, a: Acc) -> Option<u32> {
        match name {
            "UART0" | "UART1" | "UART2" | "UART3" | "UART4" => self.uart_rw(unit_index(name), a),
            "I2C0" | "I2C1" | "I2C2" => self.i2c_rw(ext, unit_index(name), a),
            "SSP0" | "SSP1" | "SSP2" => self.ssp_rw(ext, unit_index(name), a),
            "TIMER0" | "TIMER1" | "TIMER2" | "TIMER3" => self.timer_rw(unit_index(name), a),
            "PWM0" | "PWM1" => self.pwm_rw(unit_index(name), a),
            "ADC" => self.adc_rw(a),
            other => {
                self.diag.unimpl(a.now, &format!("block.{other}"), format!(
                    "{other} {} at offset {:#x}: peripheral not modelled (read as 0, write ignored)",
                    if a.w.is_some() { "write" } else { "read" }, a.off));
                Some(0)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    fn iocon_rw(&mut self, a: Acc) -> Option<u32> {
        let Some(v) = a.w else {
            return self.iocon.read(a.off, a.size);
        };
        let r = self
            .iocon
            .write((a.now, &mut self.diag), (a.off, a.size), v);
        if let Some((p, q)) = r {
            self.reparse_pin(p, q);
        }
        r.map(|_| 0)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    fn gpio_rw(&mut self, a: Acc) -> Option<u32> {
        match a.w {
            None => {
                self.warn_floating_read(a);
                let din = self.din;
                self.gpio.read(a.off, a.size, |p| din[p])
            }
            Some(_) if a.off >= 0xC0 => None,
            Some(v) => {
                self.gpio.write(a.off, a.size, v);
                Some(0)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    /// A GPIO PIN read that samples a floating input pad (no pull, not driven).
    fn warn_floating_read(&mut self, a: Acc) {
        let port = (a.off >> 5) as usize;
        if a.off & 0x1C != 0x14 || port >= 6 {
            return;
        }
        let g = &self.gpio;
        let f = self.floating[port]
            & !g.mask[port]
            & !g.dir[port]
            & crate::bus::lane_mask(a.off, a.size);
        if f != 0 {
            let pin = f.trailing_zeros();
            self.diag.warn(
                a.now,
                &format!("pin.float.P{port}.{pin}"),
                format!(
                    "P{port}.{pin} read while floating (no pull, not driven): reads its last level"
                ),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn uart_rw(&mut self, i: usize, a: Acc) -> Option<u32> {
        let d = &mut self.diag;
        if i == 4 && !self.part.has_uart4() {
            d.warn(
                a.now,
                "uart4.absent",
                format!("UART4 accessed on {} (not present)", self.part.name()),
            );
            return Some(0);
        }
        match a.w {
            None => self.uart[i].read((a.now, d), (a.off, a.size)),
            Some(v) => self.uart[i]
                .write((a.now, d), (a.off, a.size), v)
                .then_some(0),
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    fn i2c_rw(&mut self, ext: &mut dyn Ext, i: usize, a: Acc) -> Option<u32> {
        let d = &mut self.diag;
        let r = match a.w {
            None => self.i2c[i].read((a.now, d), (a.off, a.size)),
            Some(v) => self.i2c[i]
                .write((a.now, d), (a.off, a.size), v)
                .then_some(0),
        };
        self.i2c[i].advance(ext, a.now, &mut self.diag);
        r
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    fn ssp_rw(&mut self, ext: &mut dyn Ext, i: usize, a: Acc) -> Option<u32> {
        let d = &mut self.diag;
        match a.w {
            None => self.ssp[i].read((a.now, d), (a.off, a.size)),
            Some(v) => self.ssp[i]
                .write((ext, a.now, d), (a.off, a.size), v)
                .then_some(0),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn timer_rw(&mut self, i: usize, a: Acc) -> Option<u32> {
        let d = &mut self.diag;
        match a.w {
            None => self.timer[i].read((a.now, d), (a.off, a.size)),
            Some(v) => self.timer[i]
                .write((a.now, d), (a.off, a.size), v)
                .then_some(0),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn pwm_rw(&mut self, i: usize, a: Acc) -> Option<u32> {
        let d = &mut self.diag;
        match a.w {
            None => self.pwm[i].read((a.now, d), (a.off, a.size)),
            Some(v) => self.pwm[i]
                .write((a.now, d), (a.off, a.size), v)
                .then_some(0),
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
    fn adc_rw(&mut self, a: Acc) -> Option<u32> {
        let d = &mut self.diag;
        match a.w {
            None => self.adc.read((a.now, d), (a.off, a.size)),
            Some(v) => self.adc.write((a.now, d), (a.off, a.size), v).then_some(0),
        }
    }
}
