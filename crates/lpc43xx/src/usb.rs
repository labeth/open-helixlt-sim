// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! USB0 (high-speed OTG, on-chip UTMI+ PHY) and USB1 (on-chip full-speed PHY or external ULPI
//! PHY) controllers in device mode, UM10503 chapters 24 and 25.
//!
//! The two controllers are the same EHCI-derived device controller with different sizes
//! ([`UsbInstance`]): USB0 has 6 logical endpoints (§24.4.5), OTGSC and a 480 MHz UTMI+ PHY;
//! USB1 has 4 logical endpoints (§25.3), the ULPI viewport and a choice of PHY (PORTSC1.PTS,
//! §25.6.15).
//!
//! What is modelled (device mode only):
//! - Registers of Tables 458/519 with device-mode semantics, reset values and access types.
//! - Endpoint queue heads (dQH, §24.9.1) and transfer descriptors (dTD, §24.9.2) in system
//!   memory, reached through [`DmaBus`]: priming (ENDPTPRIME), flushing, ENDPTSTAT,
//!   ENDPTCOMPLETE, queue advance, write-back of the dTD token, error retire (§24.10.7,
//!   §24.10.11.6), the variable-length packet protocol with ZLT (Tables 507/508).
//! - Control endpoints: setup buffer, ENDPTSETUPSTAT, setup lockout or tripwire (SUTW),
//!   automatic stall clearing, USBADRA staged address (§24.6.7, §24.10.8).
//! - Bus response matrices for bulk/interrupt, control and isochronous endpoints (Tables 509,
//!   510, 511), data toggles (§24.10.5.3), NAK reporting (ENDPTNAK/ENDPTNAKEN, NAKI), NYET and
//!   PING at high speed.
//! - Isochronous: priming deferred to the next SOF, MULT / MultO packets per (micro)frame with
//!   DATA2/DATA1/DATA0 and MDATA, fulfillment errors, FRAME_N write-back (§24.9.2.1, §24.10.9).
//! - Port: attach (pull-up when Run/Stop, device mode, VBUS and a working PHY + clock), bus
//!   reset (§24.10.3), high-speed chirp unless PFSC, suspend/resume and remote wakeup
//!   (§24.10.4, PORTSC1.FPR/SUSP/PHCD), FRINDEX from SOF (§24.6.6.1), SRI including the
//!   1 ms SOF substitute before connect (Table 467), interrupt threshold (USBCMD.ITC).
//! - OTGSC session inputs with the 1 ms debounce, the 1 ms timer, ID pin (Table 487).
//! - Clock and PHY preconditions through [`UsbClocks`] (Tables 452 and 516, CREG0.USB0PHY,
//!   SFSUSB), the ULPI viewport with an optional [`UlpiPhy`] (Table 542).
//!
//! Not modelled: host mode (USBMODE.CM = 3, reported), port test modes, ES = 1 (big-endian
//! buffers), the SOF/VF indicator output, frame-length adjust, bus-level errors (CRC, timeouts:
//! the bus of `sim_core::usb` is error-free). Timing: a prime takes effect at the next
//! [`UsbController::advance`] (ENDPTPRIME reads 1 until then); DMA moves a whole packet at the
//! time of its token.
//!
//! Wiring: the chip glue maps registers ([`Peripheral`]), polls [`UsbController::irq`] (USB0 =
//! NVIC slot 8, USB1 = slot 9, §24.2/§25.2), calls `advance` at `next_event` and before register
//! accesses, and connects the cable through [`UsbPortRef`], which implements
//! [`sim_core::usb::UsbDevicePort`].

use crate::bus::{lane_merge, lane_read, Access, BusError, DmaBus, Peripheral};
use crate::diag::Diag;
use sim_core::usb::{DataPid, Handshake, InResponse, UsbDevicePort, UsbSpeed, UsbToken};
use sim_core::{Ps, PS_PER_MS, PS_PER_US};

/// Which controller.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum UsbInstance {
    #[default]
    Usb0,
    Usb1,
}

impl UsbInstance {
    // TRLC-LINKS: REQ-SIM-061
    /// Logical endpoints (UM10503 §24.4.5: 6 for USB0; §25.3: 4 for USB1).
    pub fn endpoints(self) -> usize {
        match self {
            UsbInstance::Usb0 => 6,
            UsbInstance::Usb1 => 4,
        }
    }
    // TRLC-LINKS: REQ-SIM-061
    pub fn name(self) -> &'static str {
        match self {
            UsbInstance::Usb0 => "USB0",
            UsbInstance::Usb1 => "USB1",
        }
    }
    // TRLC-LINKS: REQ-SIM-061
    /// Mask of valid bits in the ENDPTxxx registers (RX bits n, TX bits 16+n).
    fn ep_mask(self) -> u32 {
        let m = (1u32 << self.endpoints()) - 1;
        m | (m << 16)
    }
}

/// Clock and PHY state the controller depends on; the chip glue implements it from CGU, CCU,
/// CREG and SCU.
pub trait UsbClocks {
    /// Frequency of the USB clock reaching the controller (USB0: BASE_USB0_CLK / CLK_USB0, which
    /// must be 480 MHz from PLL0USB, Table 452; USB1: CLK_USB1, 60 MHz for the on-chip
    /// full-speed PHY, Table 516). `None` when the base clock is powered down, its source is not
    /// running, or the branch clock is off.
    fn usb_clk_hz(&self, n: UsbInstance) -> Option<u64>;
    /// Register interface / AHB master clock running (CLK_M4_USB0 or CLK_M4_USB1).
    fn reg_clk_enabled(&self, n: UsbInstance) -> bool;
    /// PHY powered: USB0 = CREG0 bit 5 (USB0PHY) is 0 (§24.2, Table 94); USB1 = the on-chip
    /// full-speed PHY is enabled in SFSUSB (USB_ESEA = 1 and pads powered, Table 191).
    fn phy_powered(&self, n: UsbInstance) -> bool;
}

/// Fixed clock state, for tests and simple boards.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct FixedClocks {
    pub usb0_hz: Option<u64>,
    pub usb1_hz: Option<u64>,
    pub reg_clk: bool,
    pub phy: bool,
}

impl FixedClocks {
    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-061
    /// Everything configured as the manual requires.
    pub fn good() -> Self {
        FixedClocks {
            usb0_hz: Some(480_000_000),
            usb1_hz: Some(60_000_000),
            reg_clk: true,
            phy: true,
        }
    }
}

impl UsbClocks for FixedClocks {
    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-061
    fn usb_clk_hz(&self, n: UsbInstance) -> Option<u64> {
        match n {
            UsbInstance::Usb0 => self.usb0_hz,
            UsbInstance::Usb1 => self.usb1_hz,
        }
    }
    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-061
    fn reg_clk_enabled(&self, _: UsbInstance) -> bool {
        self.reg_clk
    }
    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-061
    fn phy_powered(&self, _: UsbInstance) -> bool {
        self.phy
    }
}

/// An external ULPI PHY on USB1 (register access per the ULPI 1.1 specification).
pub trait UlpiPhy: Send + UlpiPhyClone {
    fn read(&mut self, addr: u8) -> u8;
    fn write(&mut self, addr: u8, v: u8);
    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-061
    /// The PHY supplies the 60 MHz ULPI clock (§25.2.2).
    fn clock_running(&self) -> bool {
        true
    }
    // TRLC-LINKS: REQ-SIM-061
    fn high_speed(&self) -> bool {
        true
    }
}

/// Cloning a boxed PHY, so the controller (and the whole board) can be snapshotted. Any
/// `UlpiPhy + Clone` gets it automatically.
pub trait UlpiPhyClone {
    fn box_clone(&self) -> Box<dyn UlpiPhy>;
}

impl<T: UlpiPhy + Clone + 'static> UlpiPhyClone for T {
    // TRLC-LINKS: REQ-SIM-061
    fn box_clone(&self) -> Box<dyn UlpiPhy> {
        Box::new(self.clone())
    }
}

impl Clone for Box<dyn UlpiPhy> {
    // TRLC-LINKS: REQ-SIM-061
    fn clone(&self) -> Self {
        self.box_clone()
    }
}

/// A plain ULPI PHY register file: IDs at 0x00..0x03, the set/clear register triplets of ULPI
/// 1.1 (write at +1 sets, +2 clears) for 0x04..0x12, scratch at 0x16..0x18.
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct GenericUlpiPhy {
    #[cfg_attr(feature = "snapshot", serde(with = "sim_core::snap::arr"))]
    pub regs: [u8; 0x40],
}

impl GenericUlpiPhy {
    // TRLC-LINKS: REQ-SIM-061
    pub fn new(vendor: u16, product: u16) -> Self {
        let mut regs = [0u8; 0x40];
        regs[0] = vendor as u8;
        regs[1] = (vendor >> 8) as u8;
        regs[2] = product as u8;
        regs[3] = (product >> 8) as u8;
        regs[0x04] = 0x41; // Function Control reset: XcvrSelect = 01 (FS), SuspendM = 1
        GenericUlpiPhy { regs }
    }
}

impl UlpiPhy for GenericUlpiPhy {
    // TRLC-LINKS: REQ-SIM-061
    fn read(&mut self, addr: u8) -> u8 {
        let a = addr as usize & 0x3F;
        // Set/clear aliases read the base register.
        let base = match a {
            0x04..=0x12 => 0x04 + (a - 0x04) / 3 * 3,
            0x16..=0x18 => 0x16,
            _ => a,
        };
        self.regs[base]
    }
    // TRLC-LINKS: REQ-SIM-061
    fn write(&mut self, addr: u8, v: u8) {
        let a = addr as usize & 0x3F;
        let (base, op) = match a {
            0x00..=0x03 => return,
            0x04..=0x12 => (0x04 + (a - 0x04) / 3 * 3, (a - 0x04) % 3),
            0x16..=0x18 => (0x16, a - 0x16),
            _ => (a, 0),
        };
        match op {
            0 => self.regs[base] = v,
            1 => self.regs[base] |= v,
            _ => self.regs[base] &= !v,
        }
    }
}

// Register offsets (Table 458 / Table 519).
const CAPLENGTH: u32 = 0x100;
const HCSPARAMS: u32 = 0x104;
const HCCPARAMS: u32 = 0x108;
const DCIVERSION: u32 = 0x120;
const DCCPARAMS: u32 = 0x124;
const USBCMD: u32 = 0x140;
const USBSTS: u32 = 0x144;
const USBINTR: u32 = 0x148;
const FRINDEX: u32 = 0x14C;
const DEVICEADDR: u32 = 0x154;
const ENDPOINTLISTADDR: u32 = 0x158;
const TTCTRL: u32 = 0x15C;
const BURSTSIZE: u32 = 0x160;
const TXFILLTUNING: u32 = 0x164;
const ULPIVIEWPORT: u32 = 0x170;
const BINTERVAL: u32 = 0x174;
const ENDPTNAK: u32 = 0x178;
const ENDPTNAKEN: u32 = 0x17C;
const PORTSC1: u32 = 0x184;
const OTGSC: u32 = 0x1A4;
const USBMODE: u32 = 0x1A8;
const ENDPTSETUPSTAT: u32 = 0x1AC;
const ENDPTPRIME: u32 = 0x1B0;
const ENDPTFLUSH: u32 = 0x1B4;
const ENDPTSTAT: u32 = 0x1B8;
const ENDPTCOMPLETE: u32 = 0x1BC;
const ENDPTCTRL0: u32 = 0x1C0;

// USBSTS / USBINTR bits, device mode (Tables 467, 469).
pub const STS_UI: u32 = 1 << 0;
pub const STS_UEI: u32 = 1 << 1;
pub const STS_PCI: u32 = 1 << 2;
pub const STS_URI: u32 = 1 << 6;
pub const STS_SRI: u32 = 1 << 7;
pub const STS_SLI: u32 = 1 << 8;
pub const STS_NAKI: u32 = 1 << 16;
const STS_WC: u32 = STS_UI | STS_UEI | STS_PCI | STS_URI | STS_SRI | STS_SLI;
const INTR_MASK: u32 = STS_WC | STS_NAKI;

// USBCMD (Table 464).
const CMD_RS: u32 = 1 << 0;
const CMD_RST: u32 = 1 << 1;
const CMD_SUTW: u32 = 1 << 13;
const CMD_ATDTW: u32 = 1 << 14;
const CMD_ITC: u32 = 0xFF << 16;

// PORTSC1 device mode (Tables 484, 546).
const PSC_CCS: u32 = 1 << 0;
const PSC_PE: u32 = 1 << 2;
const PSC_FPR: u32 = 1 << 6;
const PSC_SUSP: u32 = 1 << 7;
const PSC_PR: u32 = 1 << 8;
const PSC_HSP: u32 = 1 << 9;
const PSC_PIC: u32 = 3 << 14;
const PSC_PTC: u32 = 0xF << 16;
const PSC_PHCD: u32 = 1 << 23;
const PSC_PFSC: u32 = 1 << 24;
const PSC_PTS: u32 = 3 << 30;

// USBMODE (Table 488).
const MODE_CM: u32 = 3;
const MODE_ES: u32 = 1 << 2;
const MODE_SLOM: u32 = 1 << 3;
const MODE_SDIS: u32 = 1 << 4;

// dTD token (Table 503).
pub const TOK_ACTIVE: u32 = 1 << 7;
pub const TOK_HALTED: u32 = 1 << 6;
pub const TOK_BUFERR: u32 = 1 << 5;
pub const TOK_XACTERR: u32 = 1 << 3;
pub const TOK_IOC: u32 = 1 << 15;

// dQH capabilities (Table 499).
const CAP_IOS: u32 = 1 << 15;
const CAP_ZLT: u32 = 1 << 29;

/// A USB high-speed microframe.
const UFRAME_PS: Ps = 125 * PS_PER_US;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum EpType {
    Control,
    Iso,
    Bulk,
    Interrupt,
}

/// Bus side state of the port (§24.10.2, Fig 65; the controller only knows these states, the
/// Address/Configured distinction is the DCD's).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum PortState {
    /// No pull-up (Powered state, or Run/Stop = 0).
    #[default]
    Detached,
    /// Pull-up on, waiting for the host's first reset.
    Attached,
    /// Host drives reset.
    Reset,
    /// Default FS/HS (and the DCD's Address/Configured).
    Operational,
}

/// The dTD currently executed by one endpoint direction (the overlay of §24.9.1.3).
#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Xfer {
    td: u32,
    token: u32,
    total: u32,
    left: u32,
    pages: [u32; 5],
    maxp: u32,
    /// Non-iso: packets still to move per the variable length protocol (Tables 507/508).
    packets_left: u32,
    /// Iso: transactions per (micro)frame (MULT or MultO) and those done in this frame.
    mult: u32,
    iso_done: u32,
    /// Iso: primed but not yet started (prime takes effect after the next SOF, §24.10.9).
    iso_wait_sof: bool,
    /// IN: leading data of the next packet, already in the endpoint's TX FIFO. The controller
    /// stores it when it loads the dTD ("After the device has loaded the dTD, the leading data
    /// in the packet is stored in a FIFO", §24.10.6.1), so a later change of the buffer in
    /// memory does not change it. `None`: not fetched (OUT, or a bus error on the fetch).
    lead: Option<Vec<u8>>,
}

/// Leading data the TX FIFO of one IN endpoint holds: 128 x 36 bit (§24.10.6.1), 32 data bits
/// per entry.
const TX_FIFO_BYTES: u32 = 512;

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct EpDir {
    xfer: Option<Xfer>,
    /// Next DATA PID expected (OUT) or sent (IN).
    toggle: DataPid,
}

impl Default for EpDir {
    // TRLC-LINKS: REQ-SIM-061
    fn default() -> Self {
        EpDir {
            xfer: None,
            toggle: DataPid::Data0,
        }
    }
}

/// Faults of a controller for tests of its driver; UM10503 describes none of them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct UsbFaults {
    /// USBCMD.RST, once written, reads 1 for ever, and the controller stays off the bus.
    pub in_reset: bool,
    /// Bits written to ENDPTPRIME from this time on stay there, and no endpoint gets ready. A
    /// flush clears them.
    pub primes_stick: Option<Ps>,
}

/// How often the [`UsbFaults`] have struck.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct UsbStruck {
    pub in_reset: u32,
    pub primes: u32,
}

/// One LPC43xx USB device controller (USB0 or USB1). `Clone` gives a snapshot; the clone
/// shares the `Diag` sink. `Default` is a field-wise zero state, not a reset controller: use
/// [`UsbController::new`].
#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct UsbController {
    inst: UsbInstance,
    diag: Diag,
    // --- registers
    cmd: u32,
    sts: u32,
    intr: u32,
    usbadr: u8,
    staged_adr: Option<u8>,
    frindex: u32,
    eplist: u32,
    ttctrl: u32,
    burstsize: u32,
    txfilltuning: u32,
    binterval: u32,
    ulpi_vp: u32,
    nak: u32,
    naken: u32,
    /// Writable PORTSC1 bits (PIC, PTC, PHCD, PFSC, PTS, and FPR as written by software).
    portsc_w: u32,
    otg_ctl: u32,
    otg_sts: u32,
    mode: u32,
    mode_cm_written: bool,
    setupstat: u32,
    prime_pending: u32,
    stat: u32,
    complete: u32,
    epctrl: [u32; 6],
    ep: [[EpDir; 2]; 6],
    // --- port / bus
    state: PortState,
    speed: Option<UsbSpeed>,
    suspended: bool,
    suspended_at: Ps,
    resume_detected: bool,
    vbus: bool,
    vbus_debounced: bool,
    vbus_change_at: Option<Ps>,
    /// So many flushes of a primed endpoint are still to be refused.
    refuse_flushes: u32,
    /// Faults a test asks for, and how often each has struck.
    faults: UsbFaults,
    struck: UsbStruck,
    id_pin: bool,
    id_debounced: bool,
    sri_next: Option<Ps>,
    /// Interrupt threshold: UI/UEI are visible to the IRQ line from this time on.
    itc_open_at: Option<Ps>,
    itc_visible: bool,
    itc_last_issue: Option<Ps>,
    ms1_ref: Ps,
    ms1_sts_ms: u64,
    /// Not saved in snapshots (an external PHY is attached again after a load).
    #[cfg_attr(feature = "snapshot", serde(skip))]
    ulpi: Option<Box<dyn UlpiPhy>>,
    clock_problem: Option<String>,
    host_hs_hint: bool,
    /// Per control endpoint: wLength of the last SETUP if it was device-to-host, and the IN
    /// bytes primed since (for the babble diagnostic).
    ctl_in_budget: [Option<(u32, u32)>; 6],
    now: Ps,
}

// TRLC-LINKS: REQ-SIM-061
fn pidx(dir_in: bool) -> usize {
    dir_in as usize
}

// TRLC-LINKS: REQ-SIM-061
fn ep_bit(ep: usize, dir_in: bool) -> u32 {
    1 << (ep + if dir_in { 16 } else { 0 })
}

// TRLC-LINKS: REQ-SIM-061
/// (endpoint, IN) for each endpoint in `eps`, OUT before IN.
fn ep_dirs(eps: std::ops::Range<usize>) -> impl Iterator<Item = (usize, bool)> {
    eps.flat_map(|ep| [(ep, false), (ep, true)])
}

// TRLC-LINKS: REQ-SIM-061
/// (IN, OUT) direction of ENDPTCTRLn value `v` is a control endpoint (EP0 always).
fn ctl_dirs(n: usize, v: u32) -> (bool, bool) {
    (n == 0 || (v >> 18) & 3 == 0, n == 0 || (v >> 2) & 3 == 0)
}

// TRLC-LINKS: REQ-SIM-061
/// USBSTS bits for a retired dTD: UI on IOC or a short packet, UEI on an error (Table 467).
fn retire_sts(token: u32, status: u32, short: bool) -> u32 {
    let ui = if token & TOK_IOC != 0 || short {
        STS_UI
    } else {
        0
    };
    let uei = if status & (TOK_HALTED | TOK_BUFERR | TOK_XACTERR) != 0 {
        STS_UEI
    } else {
        0
    };
    ui | uei
}

// TRLC-LINKS: REQ-SIM-061
/// FRINDEX after a SOF for `frame`: [13:3] follow the frame number, [2:0] count microframes
/// (§24.6.6.1).
fn next_frindex(frindex: u32, frame: u16) -> u32 {
    let f = (frame as u32) & 0x7FF;
    if (frindex >> 3) & 0x7FF != f {
        f << 3
    } else {
        (f << 3) | ((frindex + 1) & 7)
    }
}

// TRLC-LINKS: REQ-SIM-012, REQ-SIM-061
/// Within 500 ppm of `want` (USB 2.0 §7.1.11).
fn near(hz: Option<u64>, want: u64) -> bool {
    hz.is_some_and(|h| h.abs_diff(want) * 2000 <= want)
}

/// Clock and PHY requirements of an on-chip PHY, with the texts of their reports.
struct PhyReq {
    hz: u64,
    rule: &'static str,
    phy_off: &'static str,
}

const USB0_PHY: PhyReq = PhyReq {
    hz: 480_000_000,
    rule: "Table 452 requires 480 MHz (PLL0USB)",
    phy_off: "USB0 PHY powered down (CREG0 bit 5 = 1, §24.2)",
};

const USB1_PHY: PhyReq = PhyReq {
    hz: 60_000_000,
    rule: "Table 516 requires 60 MHz for the FS PHY",
    phy_off: "USB1 full-speed PHY not enabled (SFSUSB, §25.2)",
};

// TRLC-LINKS: REQ-SIM-012, REQ-SIM-061
/// The clock or PHY power problem of controller `n` with an on-chip PHY, if any.
fn phy_clock_problem(clocks: &dyn UsbClocks, n: UsbInstance, r: &PhyReq) -> Option<String> {
    let hz = clocks.usb_clk_hz(n);
    if !near(hz, r.hz) {
        Some(format!("{} clock {hz:?} Hz, {}", n.name(), r.rule))
    } else if !clocks.phy_powered(n) {
        Some(r.phy_off.into())
    } else {
        None
    }
}

type RegGet = fn(&UsbController) -> u32;

/// Register reads with no side effect (Table 458 / Table 519); ULPIVIEWPORT, OTGSC and
/// ENDPTCTRLn are decoded separately.
const REG_READS: [(u32, RegGet); 24] = [
    (CAPLENGTH, |_| 0x0100_0040),
    (HCSPARAMS, |_| 0x0001_0011),
    // Table 458 gives 0x6 for USB0, Table 519 0x5 for USB1.
    (HCCPARAMS, |c| [0x6, 0x5][c.inst as usize]),
    (DCIVERSION, |_| 0x1),
    // Table 458: 0x186 (DEN = 6) for USB0; Table 519: 0x184 (DEN = 4) for USB1.
    (DCCPARAMS, |c| [0x186, 0x184][c.inst as usize]),
    (USBCMD, |c| c.cmd),
    (USBSTS, |c| c.usbsts()),
    (USBINTR, |c| c.intr),
    (FRINDEX, |c| c.frindex),
    (DEVICEADDR, |c| c.deviceaddr_read()),
    (ENDPOINTLISTADDR, |c| c.eplist),
    (TTCTRL, |c| c.ttctrl),
    (BURSTSIZE, |c| c.burstsize),
    (TXFILLTUNING, |c| c.txfilltuning),
    (BINTERVAL, |c| c.binterval),
    (ENDPTNAK, |c| c.nak),
    (ENDPTNAKEN, |c| c.naken),
    (PORTSC1, |c| c.portsc_read()),
    (USBMODE, |c| c.mode),
    (ENDPTSETUPSTAT, |c| c.setupstat),
    (ENDPTPRIME, |c| c.prime_pending),
    (ENDPTFLUSH, |_| 0),
    (ENDPTSTAT, |c| c.stat),
    (ENDPTCOMPLETE, |c| c.complete),
];

type RegSet = fn(&mut UsbController, Ps, u32);

/// Register writes of both controllers (ULPIVIEWPORT, OTGSC and ENDPTCTRLn aside).
const REG_WRITES: [(u32, RegSet); 24] = [
    (CAPLENGTH, |_, _, _| {}),
    (HCSPARAMS, |_, _, _| {}),
    (HCCPARAMS, |_, _, _| {}),
    (DCIVERSION, |_, _, _| {}),
    (DCCPARAMS, |_, _, _| {}),
    (ENDPTSTAT, |_, _, _| {}),
    (USBCMD, |c, now, v| c.write_usbcmd(now, v)),
    (USBSTS, |c, _, v| c.write_usbsts(v)),
    (USBINTR, |c, _, v| c.intr = v & INTR_MASK),
    (FRINDEX, |_, _, _| {}), // read-only in device mode (§24.6.6.1)
    (DEVICEADDR, |c, _, v| c.write_deviceaddr(v)),
    (ENDPOINTLISTADDR, |c, _, v| c.eplist = v & 0xFFFF_F800),
    (TTCTRL, |c, _, v| c.ttctrl = v & 0x7F00_0000),
    (BURSTSIZE, |c, _, v| c.burstsize = v & 0xFFFF),
    (TXFILLTUNING, |c, _, v| c.txfilltuning = v & 0x003F_1FFF),
    (BINTERVAL, |c, _, v| c.binterval = v & 0xF),
    (ENDPTNAK, |c, _, v| c.nak &= !(v & c.inst.ep_mask())),
    (ENDPTNAKEN, |c, _, v| c.naken = v & c.inst.ep_mask()),
    (PORTSC1, |c, now, v| c.write_portsc(now, v)),
    (USBMODE, |c, now, v| c.write_usbmode(now, v)),
    (ENDPTSETUPSTAT, |c, _, v| {
        c.setupstat &= !(v & ((1 << c.nep()) - 1))
    }),
    (ENDPTPRIME, |c, now, v| {
        c.write_prime(now, v & c.inst.ep_mask())
    }),
    (ENDPTFLUSH, |c, _, v| c.flush_command(v & c.inst.ep_mask())),
    (ENDPTCOMPLETE, |c, _, v| {
        c.complete &= !(v & c.inst.ep_mask())
    }),
];

impl UsbController {
    // TRLC-LINKS: REQ-SIM-061
    pub fn new(inst: UsbInstance, diag: Diag) -> Self {
        let mut c = UsbController {
            inst,
            diag,
            // IDPU resets to 1 (Table 487).
            otg_ctl: 1 << 5,
            id_pin: true,
            id_debounced: true,
            ..Default::default()
        };
        c.controller_reset();
        c
    }

    // TRLC-LINKS: REQ-SIM-061
    pub fn instance(&self) -> UsbInstance {
        self.inst
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Attach an external ULPI PHY (USB1 only).
    pub fn attach_ulpi(&mut self, phy: Box<dyn UlpiPhy>) {
        self.ulpi = Some(phy);
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Chip reset (USB0_RST / USB1_RST, reset #17/#18): everything, including OTGSC and the
    /// PORTSC1 bits that survive USBCMD.RST.
    pub fn chip_reset(&mut self) {
        self.otg_ctl = 1 << 5;
        self.otg_sts = 0;
        self.portsc_w = 0;
        self.controller_reset();
        self.state = PortState::Detached;
    }

    // TRLC-LINKS: REQ-SIM-061
    /// USBCMD.RST (Table 464, §24.6.1): registers to reset values except OTGSC and the PORTSC1
    /// PHY/indicator bits; the controller returns to idle mode and detaches.
    fn controller_reset(&mut self) {
        // ITC resets to 8 (Table 464, Table 525).
        self.cmd = 0x0008_0000;
        self.sts = 0;
        self.intr = 0;
        self.usbadr = 0;
        self.staged_adr = None;
        self.frindex = 0;
        self.eplist = 0;
        self.ttctrl = 0;
        // RXPBURST/TXPBURST field resets 0x10 (Table 479).
        self.burstsize = 0x1010;
        self.txfilltuning = 0;
        self.binterval = 0;
        self.nak = 0;
        self.naken = 0;
        // PTS, PHCD, PIC survive (§24.6.1); FPR, PTC, PFSC do not.
        self.portsc_w &= PSC_PTS | PSC_PHCD | PSC_PIC;
        self.mode = 0;
        self.mode_cm_written = false;
        self.setupstat = 0;
        self.prime_pending = 0;
        self.stat = 0;
        self.complete = 0;
        // TXR (bit 22) is listed with reset 1 in Table 496 but is write-1-to-set: it reads 0.
        self.epctrl = [0; 6];
        self.ep = Default::default();
        self.state = PortState::Detached;
        self.speed = None;
        self.suspended = false;
        self.resume_detected = false;
        self.sri_next = None;
        self.itc_open_at = None;
        self.itc_visible = false;
        self.itc_last_issue = None;
    }

    // ------------------------------------------------------------------ status helpers

    // TRLC-LINKS: REQ-SIM-061
    fn device_mode(&self) -> bool {
        self.mode & MODE_CM == 2
    }

    // TRLC-LINKS: REQ-SIM-061
    fn running(&self) -> bool {
        self.device_mode() && self.cmd & CMD_RS != 0
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-061
    fn itc_ps(&self) -> Ps {
        ((self.cmd & CMD_ITC) >> 16) as Ps * UFRAME_PS
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Set USBSTS bits. UI and UEI reach the IRQ line at the next interrupt threshold
    /// (Table 469: "issue an interrupt at the next interrupt threshold").
    fn set_sts(&mut self, bits: u32) {
        self.sts |= bits & STS_WC;
        if bits & (STS_UI | STS_UEI) != 0 && !self.itc_visible && self.itc_open_at.is_none() {
            let open = match self.itc_last_issue {
                Some(t) => (t + self.itc_ps()).max(self.now),
                None => self.now,
            };
            if open <= self.now {
                self.itc_visible = true;
                self.itc_last_issue = Some(self.now);
            } else {
                self.itc_open_at = Some(open);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    fn usbsts(&self) -> u32 {
        let mut v = self.sts;
        if self.nak & self.naken != 0 {
            v |= STS_NAKI;
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Level of the controller's interrupt line (NVIC slot 8 for USB0, 9 for USB1).
    pub fn irq(&self) -> bool {
        let mut pend = self.usbsts() & self.intr;
        if !self.itc_visible {
            pend &= !(STS_UI | STS_UEI);
        }
        if pend != 0 {
            return true;
        }
        self.inst == UsbInstance::Usb0
            && ((self.otg_sts_now(self.now) >> 16) & (self.otg_ctl >> 24) & 0x7F) != 0
    }

    // ------------------------------------------------------------------ time

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-061
    /// Earliest time at which [`advance`](Self::advance) has work.
    pub fn next_event(&self) -> Option<Ps> {
        let mut t: Option<Ps> = None;
        let mut take = |x: Option<Ps>| {
            if let Some(x) = x {
                t = Some(t.map_or(x, |t| t.min(x)));
            }
        };
        if self.prime_pending != 0 && !self.primes_stick() {
            take(Some(self.now));
        }
        take(self.itc_open_at);
        take(self.vbus_change_at);
        if self.sri_active() {
            take(self.sri_next);
        }
        if self.inst == UsbInstance::Usb0 && self.otg_ctl & (1 << 29) != 0 {
            take(Some((self.now / PS_PER_MS + 1) * PS_PER_MS));
        }
        t
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-061
    /// Run deferred work up to `now`: primes, interrupt threshold, OTG debounce, SOF substitute.
    pub fn advance(&mut self, now: Ps, mem: &mut dyn DmaBus) {
        self.now = self.now.max(now);
        self.advance_vbus();
        self.advance_itc();
        self.advance_sri();
        if self.prime_pending != 0 && !self.primes_stick() {
            let bits = std::mem::take(&mut self.prime_pending);
            self.do_prime(bits, mem);
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    /// The 1 ms OTG debounce of a VBUS change has run out.
    fn advance_vbus(&mut self) {
        if self.vbus_change_at.is_some_and(|t| self.now >= t) {
            self.vbus_change_at = None;
            self.debounce_vbus();
        }
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-061
    /// The interrupt threshold has passed: pending UI/UEI reach the IRQ line.
    fn advance_itc(&mut self) {
        let Some(t) = self.itc_open_at.filter(|&t| self.now >= t) else {
            return;
        };
        self.itc_open_at = None;
        if self.sts & (STS_UI | STS_UEI) != 0 {
            self.itc_visible = true;
            self.itc_last_issue = Some(t);
        }
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-061
    /// SOF substitute: SRI once per (micro)frame period without SOFs (Table 467).
    fn advance_sri(&mut self) {
        if !self.sri_active() {
            return;
        }
        let Some(mut t) = self.sri_next.filter(|&t| self.now >= t) else {
            return;
        };
        let p = self.sof_period();
        while t <= self.now {
            t += p;
        }
        self.sts |= STS_SRI;
        self.sri_next = Some(t);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-061
    fn sof_period(&self) -> Ps {
        if self.speed == Some(UsbSpeed::High) {
            UFRAME_PS
        } else {
            PS_PER_MS
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    /// SRI is set about every 1 ms (FS) / 125 µs (HS) even without SOFs, "synchronized to the
    /// actual SOF", including before connect (Table 467).
    fn sri_active(&self) -> bool {
        self.running() && !self.suspended && self.portsc_w & PSC_PHCD == 0
    }

    // ------------------------------------------------------------------ OTG inputs

    // TRLC-LINKS: REQ-SIM-061
    /// VBUS on the USB0_VBUS / USB1_VBUS pin (or SFSUSB.USB_VBUS for USB1).
    pub fn set_vbus(&mut self, at: Ps, on: bool) {
        self.now = self.now.max(at);
        if on == self.vbus {
            return;
        }
        self.vbus = on;
        if !on {
            self.detach("VBUS removed");
        }
        // OTGSC status inputs are debounced with a 1 ms time constant (§24.6.16).
        self.vbus_change_at = Some(at + PS_PER_MS);
    }

    // TRLC-LINKS: REQ-SIM-061
    /// USB0_ID pin level (true = high = B-device, the default with IDPU).
    pub fn set_id(&mut self, at: Ps, high: bool) {
        self.now = self.now.max(at);
        self.id_pin = high;
        if self.otg_ctl & (1 << 5) != 0 && self.id_debounced != high {
            self.id_debounced = high;
            self.otg_sts |= 1 << 16; // IDIS
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    fn debounce_vbus(&mut self) {
        if self.vbus_debounced == self.vbus {
            return;
        }
        self.vbus_debounced = self.vbus;
        // AVVIS, ASVIS, BSVIS on either edge; BSEIS when VBUS falls below B-session end.
        self.otg_sts |= (1 << 17) | (1 << 18) | (1 << 19);
        if !self.vbus {
            self.otg_sts |= 1 << 20;
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    fn otg_sts_now(&self, now: Ps) -> u32 {
        let mut s = self.otg_sts;
        if now / PS_PER_MS > self.ms1_sts_ms.max(self.ms1_ref / PS_PER_MS) {
            s |= 1 << 21; // ms1S: set once every millisecond
        }
        s
    }

    // TRLC-LINKS: REQ-SIM-061
    fn otgsc_read(&self, now: Ps) -> u32 {
        let mut v = self.otg_ctl & 0x7F00_00FF;
        if self.id_debounced {
            v |= 1 << 8;
        }
        if self.vbus_debounced {
            v |= (1 << 9) | (1 << 10) | (1 << 11); // AVV, ASV, BSV
        } else {
            v |= 1 << 12; // BSE
        }
        if (now / PS_PER_MS) & 1 != 0 {
            v |= 1 << 13; // MS1T toggles once per millisecond
        }
        v | (self.otg_sts_now(now) & 0x007F_0000)
    }

    // ------------------------------------------------------------------ port

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-061
    fn clocks_ok(&mut self, clocks: &dyn UsbClocks) -> bool {
        let problem = self.clock_problem_now(clocks);
        if problem != self.clock_problem {
            if let Some(p) = &problem {
                self.diag
                    .misuse(self.now, self.inst.name(), format!("cannot attach: {p}"));
            }
            self.clock_problem = problem.clone();
        }
        problem.is_none()
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-061
    /// Why the controller cannot attach with these clocks (None: it can).
    fn clock_problem_now(&self, clocks: &dyn UsbClocks) -> Option<String> {
        let n = self.inst;
        if !clocks.reg_clk_enabled(n) {
            return Some(format!("CLK_M4_{} branch clock off", n.name()));
        }
        match n {
            UsbInstance::Usb0 => phy_clock_problem(clocks, n, &USB0_PHY),
            UsbInstance::Usb1 => self.usb1_problem(clocks),
        }
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-061
    /// USB1 by PORTSC1.PTS: the on-chip full-speed PHY or an external ULPI PHY.
    fn usb1_problem(&self, clocks: &dyn UsbClocks) -> Option<String> {
        match self.portsc_w & PSC_PTS {
            PSC_PTS => phy_clock_problem(clocks, UsbInstance::Usb1, &USB1_PHY),
            x if x == 2 << 30 => self.ulpi_problem(),
            _ => Some(format!(
                "USB1 PORTSC1.PTS = {} (reserved; 2 = ULPI, 3 = FS PHY)",
                self.portsc_w >> 30
            )),
        }
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-061
    fn ulpi_problem(&self) -> Option<String> {
        match &self.ulpi {
            None => Some("USB1 PTS = ULPI but no ULPI PHY attached".into()),
            Some(p) if !p.clock_running() => Some("ULPI PHY clock not running".into()),
            Some(_) => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    /// D+ pull-up: Run/Stop = 1 in device mode with VBUS present (Table 456: USB0_DP) and a
    /// clocked, powered PHY.
    fn pulled_up(&mut self, clocks: &dyn UsbClocks) -> bool {
        if !(self.running() && self.vbus) {
            return false;
        }
        if !self.clocks_ok(clocks) {
            return false;
        }
        if self.state == PortState::Detached {
            self.state = PortState::Attached;
            if self.inst == UsbInstance::Usb0 && self.otg_ctl & (1 << 3) == 0 {
                self.diag
                    .misuse(self.now, "USB0", "OTGSC.OT = 0 in device mode (Table 487)");
            }
            self.diag
                .info(self.now, self.inst.name(), "D+ pull-up on (attached)");
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-061
    fn detach(&mut self, why: &str) {
        if self.state != PortState::Detached {
            self.diag
                .info(self.now, self.inst.name(), format!("detached: {why}"));
        }
        self.state = PortState::Detached;
        self.speed = None;
        self.suspended = false;
        self.resume_detected = false;
    }

    // TRLC-LINKS: REQ-SIM-061
    fn hs_capable(&self) -> bool {
        match self.inst {
            UsbInstance::Usb0 => true,
            UsbInstance::Usb1 => {
                self.portsc_w & PSC_PTS == 2 << 30
                    && self.ulpi.as_ref().is_some_and(|p| p.high_speed())
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    fn portsc_read(&self) -> u32 {
        let mut v = PSC_PE | (self.portsc_w & (PSC_PIC | PSC_PTC | PSC_PHCD | PSC_PFSC));
        if self.inst == UsbInstance::Usb1 {
            v |= self.portsc_w & PSC_PTS;
        }
        v | self.portsc_status()
    }

    // TRLC-LINKS: REQ-SIM-061
    /// The PORTSC1 status bits the port state sets (CCS, PR, SUSP, FPR, HSP/PSPD).
    fn portsc_status(&self) -> u32 {
        let fpr = self.resume_detected || (self.suspended && self.portsc_w & PSC_FPR != 0);
        let flags = [
            (self.state == PortState::Operational, PSC_CCS),
            (self.state == PortState::Reset, PSC_PR),
            (self.suspended, PSC_SUSP),
            (fpr, PSC_FPR),
            // PSPD = 2: high speed (Table 484)
            (self.speed == Some(UsbSpeed::High), PSC_HSP | (2 << 26)),
        ];
        flags.iter().filter(|f| f.0).fold(0, |v, f| v | f.1)
    }

    // ------------------------------------------------------------------ endpoint helpers

    // TRLC-LINKS: REQ-SIM-061
    fn nep(&self) -> usize {
        self.inst.endpoints()
    }

    // TRLC-LINKS: REQ-SIM-061
    fn dqh(&self, ep: usize, dir_in: bool) -> u32 {
        (self.eplist & 0xFFFF_F800) + (2 * ep as u32 + dir_in as u32) * 0x40
    }

    // TRLC-LINKS: REQ-SIM-061
    fn ep_type(&self, ep: usize, dir_in: bool) -> EpType {
        if ep == 0 {
            return EpType::Control;
        }
        let c = self.epctrl[ep];
        match if dir_in { (c >> 18) & 3 } else { (c >> 2) & 3 } {
            0 => EpType::Control,
            1 => EpType::Iso,
            2 => EpType::Bulk,
            _ => EpType::Interrupt,
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    fn ep_enabled(&self, ep: usize, dir_in: bool) -> bool {
        ep == 0 || self.epctrl[ep] & if dir_in { 1 << 23 } else { 1 << 7 } != 0
    }

    // TRLC-LINKS: REQ-SIM-061
    fn stalled(&self, ep: usize, dir_in: bool) -> bool {
        self.epctrl[ep] & if dir_in { 1 << 16 } else { 1 } != 0
    }

    // TRLC-LINKS: REQ-SIM-061
    fn rd(&mut self, mem: &mut dyn DmaBus, addr: u32) -> u32 {
        match mem.read_u32(addr) {
            Ok(v) => v,
            Err(e) => {
                self.diag.misuse(
                    self.now,
                    self.inst.name(),
                    format!("DMA read bus error at {:#010x}", e.addr),
                );
                0
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    fn wr(&mut self, mem: &mut dyn DmaBus, addr: u32, v: u32) {
        if let Err(e) = mem.write_u32(addr, v) {
            self.diag.misuse(
                self.now,
                self.inst.name(),
                format!("DMA write bus error at {:#010x}", e.addr),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Byte address of offset `off` into a transfer buffer described by five page pointers
    /// (Table 504). `None` past the fifth page.
    fn buf_addr(pages: &[u32; 5], off: u32) -> Option<u32> {
        let o = (pages[0] & 0xFFF) + off;
        let p = (o >> 12) as usize;
        if p > 4 {
            return None;
        }
        Some((pages[p] & 0xFFFF_F000) + (o & 0xFFF))
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Visit the memory chunks of `len` bytes at transfer offset `off` of a buffer (split at
    /// page boundaries, Table 504); `f` moves one chunk (address, range of the data). False
    /// (reported) past page 4 or on a bus error.
    fn buf_chunks(
        &mut self,
        (pages, off): (&[u32; 5], u32),
        len: usize,
        mut f: impl FnMut(u32, std::ops::Range<usize>) -> Result<(), BusError>,
    ) -> bool {
        let mut i = 0usize;
        while i < len {
            let Some(a) = Self::buf_addr(pages, off + i as u32) else {
                self.diag.misuse(
                    self.now,
                    self.inst.name(),
                    "transfer runs past buffer page 4",
                );
                return false;
            };
            let k = (len - i).min(0x1000 - (a & 0xFFF) as usize);
            if let Err(e) = f(a, i..i + k) {
                self.diag.misuse(
                    self.now,
                    self.inst.name(),
                    format!("DMA bus error at {:#010x}", e.addr),
                );
                return false;
            }
            i += k;
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Read `data.len()` bytes of the transfer buffer at transfer offset `at.1`.
    fn buf_read(&mut self, mem: &mut dyn DmaBus, at: (&[u32; 5], u32), data: &mut [u8]) -> bool {
        let n = data.len();
        self.buf_chunks(at, n, |a, r| mem.dma_read(a, &mut data[r]))
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Write `data` into the transfer buffer at transfer offset `at.1`.
    fn buf_write(&mut self, mem: &mut dyn DmaBus, at: (&[u32; 5], u32), data: &[u8]) -> bool {
        self.buf_chunks(at, data.len(), |a, r| mem.dma_write(a, &data[r]))
    }

    // ------------------------------------------------------------------ priming / retire

    // TRLC-LINKS: REQ-SIM-061
    fn do_prime(&mut self, bits: u32, mem: &mut dyn DmaBus) {
        for (ep, dir_in) in ep_dirs(0..self.nep()) {
            if bits & ep_bit(ep, dir_in) != 0 {
                self.prime_one(mem, (ep, dir_in));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    /// ENDPTPRIME for one endpoint direction: load the dTD the dQH points to.
    fn prime_one(&mut self, mem: &mut dyn DmaBus, (ep, dir_in): (usize, bool)) {
        let b = ep_bit(ep, dir_in);
        if self.stat & b != 0 {
            return; // already primed: the dQH keeps its dTD
        }
        if self.ep_type(ep, dir_in) == EpType::Control && self.setupstat & (1 << ep) != 0 {
            // A prime of a control endpoint fails while a setup is pending
            // (§24.10.8.2: "If a prime fails ... a setup arriving during the prime").
            self.diag.info(
                self.now,
                self.inst.name(),
                format!("prime {b:#010x} failed: setup pending"),
            );
            return;
        }
        let qh = self.dqh(ep, dir_in);
        let next = self.rd(mem, qh + 8);
        if next & 1 != 0 {
            return; // terminate bit: nothing to prime
        }
        self.load(mem, (ep, dir_in), next & !0x1F);
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Copy dTD `td` into the dQH overlay and make it the current transfer (prime or queue
    /// advance, §24.9.1). Returns false if the dTD is not active.
    fn load(&mut self, mem: &mut dyn DmaBus, (ep, dir_in): (usize, bool), td: u32) -> bool {
        let token = self.rd(mem, td + 4);
        let b = ep_bit(ep, dir_in);
        if token & TOK_ACTIVE == 0 {
            self.stat &= !b;
            return false;
        }
        let qh = self.dqh(ep, dir_in);
        let words = self.copy_overlay(mem, qh, td);
        let cap = self.rd(mem, qh);
        let maxp = self.checked_maxp(qh, cap);
        let total = (token >> 16) & 0x7FFF;
        let typ = self.ep_type(ep, dir_in);
        let (packets_left, mult) = if typ == EpType::Iso {
            (0, self.iso_mult(cap, token, dir_in))
        } else {
            (self.packet_count(cap, token, maxp), 0)
        };
        if dir_in && typ == EpType::Control {
            self.check_ctl_in_length(ep, total);
        }
        self.ep[ep][pidx(dir_in)].xfer = Some(Xfer {
            td,
            token,
            total,
            left: total,
            pages: [words[2], words[3], words[4], words[5], words[6]],
            maxp,
            packets_left,
            mult,
            iso_done: 0,
            iso_wait_sof: typ == EpType::Iso,
            lead: None,
        });
        self.stat |= b;
        if dir_in {
            self.fetch_lead(mem, ep);
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Copy the 7 words of dTD `td` into the overlay of dQH `qh` and set its current dTD
    /// pointer; returns the words.
    fn copy_overlay(&mut self, mem: &mut dyn DmaBus, qh: u32, td: u32) -> [u32; 7] {
        let mut words = [0u32; 7];
        for (k, w) in words.iter_mut().enumerate() {
            *w = self.rd(mem, td + 4 * k as u32);
        }
        for (k, w) in words.iter().enumerate() {
            self.wr(mem, qh + 8 + 4 * k as u32, *w);
        }
        self.wr(mem, qh + 4, td);
        words
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Max_packet_length of dQH capabilities `cap` (Table 499), clamped to 1..=1024 with a
    /// report.
    fn checked_maxp(&mut self, qh: u32, cap: u32) -> u32 {
        let maxp = (cap >> 16) & 0x7FF;
        if maxp == 0 || maxp > 1024 {
            self.diag.misuse(
                self.now,
                self.inst.name(),
                format!("dQH {qh:#010x} Max_packet_length {maxp}"),
            );
            return maxp.clamp(1, 1024);
        }
        maxp
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Iso transactions per (micro)frame: MultO of an IN dTD, else the dQH MULT (§24.9.2.1).
    fn iso_mult(&mut self, cap: u32, token: u32, dir_in: bool) -> u32 {
        let multo = (token >> 10) & 3;
        let m = if dir_in && multo != 0 {
            multo
        } else {
            cap >> 30
        };
        if m != 0 {
            return m;
        }
        self.diag.misuse(
            self.now,
            self.inst.name(),
            "iso dQH with MULT = 0 (Table 499)",
        );
        1
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Non-iso: packets of the dTD per the variable length protocol.
    fn packet_count(&mut self, cap: u32, token: u32, maxp: u32) -> u32 {
        if cap >> 30 != 0 || (token >> 10) & 3 != 0 {
            self.diag.misuse(
                self.now,
                self.inst.name(),
                "MULT/MultO nonzero on a non-iso endpoint",
            );
        }
        // Tables 507/508: N = INT(bytes / maxp) + 1 with ZLT = 0, CEILING with ZLT = 1; a
        // zero-length dTD is one zero-length transaction (Table 503).
        let total = (token >> 16) & 0x7FFF;
        if cap & CAP_ZLT != 0 {
            total.div_ceil(maxp).max(1)
        } else {
            total / maxp + 1
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Fill the TX FIFO of IN endpoint `ep` with the leading data of its next packet
    /// (§24.10.6.1): at dTD load and, behind a sent packet, for the packet after it.
    fn fetch_lead(&mut self, mem: &mut dyn DmaBus, ep: usize) {
        let Some(x) = self.ep[ep][1].xfer.clone() else {
            return;
        };
        let k = x.maxp.min(x.left).min(TX_FIFO_BYTES);
        let mut data = vec![0u8; k as usize];
        let ok = self.buf_read(mem, (&x.pages, x.total - x.left), &mut data);
        if let Some(x) = self.ep[ep][1].xfer.as_mut() {
            x.lead = ok.then_some(data);
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    /// The next IN packet of `ep`: the FIFO's leading data, the rest (packets longer than the
    /// FIFO) read from memory now. `None` on a bus error.
    fn in_packet(&mut self, mem: &mut dyn DmaBus, x: &Xfer) -> Option<Vec<u8>> {
        let n = x.maxp.min(x.left);
        let mut data = x.lead.clone()?;
        let k = n.min(TX_FIFO_BYTES); // what fetch_lead stored
        if n > k {
            let mut rest = vec![0u8; (n - k) as usize];
            if !self.buf_read(mem, (&x.pages, x.total - x.left + k), &mut rest) {
                return None;
            }
            data.extend_from_slice(&rest);
        }
        Some(data)
    }

    // TRLC-LINKS: REQ-SIM-061
    /// A device must not return more than wLength in a control IN data stage (USB 2.0 §9.3.5);
    /// the hardware sends whatever the dTDs hold and the host reports babble (Linux
    /// -EOVERFLOW). Flag the firmware bug when the primed IN bytes exceed wLength.
    fn check_ctl_in_length(&mut self, ep: usize, total: u32) {
        let Some((wlen, queued)) = self.ctl_in_budget[ep].as_mut() else {
            return;
        };
        *queued += total;
        if *queued > *wlen {
            let (w, q) = (*wlen, *queued);
            self.ctl_in_budget[ep] = None; // once per setup
            self.diag.misuse(
                self.now,
                self.inst.name(),
                format!("EP{ep} IN data stage primed with {q} bytes for wLength {w}: the host will see babble (USB 2.0 §9.3.5)"),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    fn write_overlay_bytes(&mut self, mem: &mut dyn DmaBus, ep: usize, dir_in: bool) {
        let Some(x) = &self.ep[ep][pidx(dir_in)].xfer else {
            return;
        };
        let tok = (x.token & !(0x7FFF << 16)) | (x.left << 16);
        let qh = self.dqh(ep, dir_in);
        self.wr(mem, qh + 0xC, tok);
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Retire the current dTD (§24.10.7, §24.10.11.4): write back the token, set
    /// ENDPTCOMPLETE and USBSTS, follow the next pointer.
    fn retire(
        &mut self,
        mem: &mut dyn DmaBus,
        (ep, dir_in): (usize, bool),
        (status, short): (u32, bool),
    ) {
        let Some(x) = self.ep[ep][pidx(dir_in)].xfer.take() else {
            return;
        };
        let b = ep_bit(ep, dir_in);
        let qh = self.dqh(ep, dir_in);
        let tok = (x.token & !(0x7FFF << 16) & !0xFF) | (x.left << 16) | status;
        self.wr(mem, qh + 0xC, tok);
        self.wr(mem, x.td + 4, tok);
        if self.ep_type(ep, dir_in) == EpType::Iso {
            self.write_frame_n(mem, x.td);
        }
        self.complete |= b;
        let s = retire_sts(x.token, status, short);
        // Queue advance: the hazard region for adding a dTD (USBCMD.ATDTW, Table 464).
        self.cmd &= !CMD_ATDTW;
        if status & TOK_HALTED != 0 {
            // Overflow: the dQH stays on the dTD in error, the endpoint is flushed and the
            // remaining dTDs are not executed (§24.10.7, §24.10.11.6).
            self.stat &= !b;
        } else {
            self.advance_queue(mem, (ep, dir_in), x.td);
        }
        if s != 0 {
            self.set_sts(s);
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    /// FRAME_N (Table 504, page 1 bits 10:0) of iso dTD `td`: the frame in which the packet
    /// finished.
    fn write_frame_n(&mut self, mem: &mut dyn DmaBus, td: u32) {
        let p1 = self.rd(mem, td + 0xC);
        let f = (self.frindex >> 3) & 0x7FF;
        self.wr(mem, td + 0xC, (p1 & !0x7FF) | f);
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Follow the next pointer of retired dTD `td`: load the next dTD, or end the queue.
    fn advance_queue(&mut self, mem: &mut dyn DmaBus, (ep, dir_in): (usize, bool), td: u32) {
        let next = self.rd(mem, td);
        let qh = self.dqh(ep, dir_in);
        self.wr(mem, qh + 8, next);
        if next & 1 != 0 || !self.load(mem, (ep, dir_in), next & !0x1F) {
            self.stat &= !ep_bit(ep, dir_in);
        }
    }

    // TRLC-LINKS: REQ-SIM-061, REQ-SIM-118
    /// The next `n` writes of ENDPTFLUSH that name a primed endpoint are refused, as when a packet
    /// is in progress (UM10503 §24.10.11.5): ENDPTFLUSH reads 0, ENDPTSTAT still has the bits.
    pub fn refuse_flushes(&mut self, n: u32) {
        self.refuse_flushes = n;
    }

    // TRLC-LINKS: REQ-SIM-061, REQ-SIM-118
    /// The faults from now on. What hung under a fault that is not among them ends.
    pub fn set_faults(&mut self, f: UsbFaults) {
        self.faults = f;
        if !f.in_reset {
            self.cmd &= !CMD_RST;
        }
    }

    // TRLC-LINKS: REQ-SIM-118
    pub fn struck(&self) -> UsbStruck {
        self.struck
    }

    // TRLC-LINKS: REQ-SIM-061, REQ-SIM-118
    fn primes_stick(&self) -> bool {
        self.faults.primes_stick.is_some_and(|t| self.now >= t)
    }

    // TRLC-LINKS: REQ-SIM-061, REQ-SIM-118
    fn write_prime(&mut self, now: Ps, bits: u32) {
        self.prime_pending |= bits;
        if bits != 0 && self.faults.primes_stick.is_some_and(|t| now >= t) {
            self.struck.primes += 1;
            let t = format!("injected: the prime of endpoints {bits:#x} does not end");
            self.diag.info(now, self.inst.name(), t);
        }
    }

    // TRLC-LINKS: REQ-SIM-118
    /// Refusals still to come.
    pub fn flushes_to_refuse(&self) -> u32 {
        self.refuse_flushes
    }

    // TRLC-LINKS: REQ-SIM-061, REQ-SIM-118
    fn flush_command(&mut self, bits: u32) {
        let primed = bits & (self.stat | self.prime_pending);
        match self.refuse_flushes.checked_sub(1) {
            Some(left) if primed != 0 => {
                self.refuse_flushes = left;
                let t = format!("injected: flush refused, endpoints {primed:#x} stay primed");
                self.diag.info(self.now, self.inst.name(), t);
            }
            _ => self.flush(bits),
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    fn flush(&mut self, bits: u32) {
        for (ep, dir_in) in ep_dirs(0..self.nep()) {
            if bits & ep_bit(ep, dir_in) != 0 {
                self.ep[ep][pidx(dir_in)].xfer = None;
            }
        }
        self.stat &= !bits;
        self.prime_pending &= !bits;
    }

    // ------------------------------------------------------------------ bus side

    // TRLC-LINKS: REQ-SIM-061
    fn bus_ok(&mut self, at: Ps, addr: u8, clocks: &dyn UsbClocks) -> bool {
        self.now = self.now.max(at);
        if self.state != PortState::Operational || self.suspended || !self.pulled_up(clocks) {
            return false;
        }
        if self.portsc_w & PSC_PHCD != 0 {
            return false; // PHY clock disabled
        }
        // The default address 0 "will match all incoming addresses" (§24.6.7.1).
        self.usbadr == 0 || addr == self.usbadr
    }

    // TRLC-LINKS: REQ-SIM-061
    fn bus_setup(&mut self, mem: &mut dyn DmaBus, ep: u8, pkt: [u8; 8]) -> Option<Handshake> {
        let ep = ep as usize;
        if let Some(r) = self.setup_refused(ep) {
            return r;
        }
        // A setup cancels the primed data/status stages of this endpoint (§24.10.8.2) and
        // clears both stall bits (Table 506).
        self.flush(ep_bit(ep, false) | ep_bit(ep, true));
        self.epctrl[ep] &= !((1 << 16) | 1);
        let qh = self.dqh(ep, false);
        if let Err(e) = mem.dma_write(qh + 0x28, &pkt) {
            self.diag.misuse(
                self.now,
                self.inst.name(),
                format!("setup buffer write bus error {:#010x}", e.addr),
            );
        }
        self.setupstat |= 1 << ep;
        let wlen = u16::from_le_bytes([pkt[6], pkt[7]]) as u32;
        self.ctl_in_budget[ep] = (pkt[0] & 0x80 != 0).then_some((wlen, 0));
        self.cmd &= !CMD_SUTW; // tripwire: a new setup is the hazard
        if ep == 0 {
            self.staged_adr = None; // OUT/SETUP on EP0: USBADR not updated (Table 474)
        }
        // SETUP is DATA0; the data and status stages start with DATA1 (USB 2.0 §8.5.3).
        self.ep[ep][0].toggle = DataPid::Data1;
        self.ep[ep][1].toggle = DataPid::Data1;
        let cap = self.rd(mem, qh);
        if cap & CAP_IOS != 0 {
            self.set_sts(STS_UI);
        }
        Some(Handshake::Ack)
    }

    // TRLC-LINKS: REQ-SIM-061
    /// The answer to a SETUP that endpoint `ep` does not take (Tables 509-511, setup
    /// lockout); None if it takes it.
    fn setup_refused(&self, ep: usize) -> Option<Option<Handshake>> {
        if !self.ep_open(ep, false) {
            return Some(None);
        }
        match self.ep_type(ep, false) {
            EpType::Iso => return Some(Some(Handshake::Stall)), // Table 511
            EpType::Bulk | EpType::Interrupt => return Some(None), // Table 509: ignore
            EpType::Control => {}
        }
        // setup lockout engaged (§24.10.8.1)
        (self.mode & MODE_SLOM == 0 && self.setupstat & (1 << ep) != 0).then_some(None)
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Endpoint `ep` exists on this controller and its direction is enabled.
    fn ep_open(&self, ep: usize, dir_in: bool) -> bool {
        ep < self.nep() && self.ep_enabled(ep, dir_in)
    }

    // TRLC-LINKS: REQ-SIM-061
    fn bus_in(&mut self, mem: &mut dyn DmaBus, ep: u8, max: usize) -> Option<InResponse> {
        let ep = ep as usize;
        if !self.ep_open(ep, true) {
            return None;
        }
        if self.ep_type(ep, true) == EpType::Iso {
            return Some(self.iso_in(mem, ep, max));
        }
        if self.stalled(ep, true) {
            return Some(InResponse::Stall);
        }
        let Some(x) = self.ep[ep][1].xfer.clone() else {
            self.nak |= ep_bit(ep, true);
            return Some(InResponse::Nak);
        };
        let n = x.maxp.min(x.left);
        let Some(data) = self.in_packet(mem, &x) else {
            self.retire(mem, (ep, true), (TOK_HALTED | TOK_XACTERR, false));
            return None;
        };
        if n as usize > max {
            self.diag.misuse(
                self.now,
                self.inst.name(),
                format!("IN {ep}: packet {n} > host limit {max} (babble)"),
            );
        }
        let pid = self.ep[ep][1].toggle;
        self.ep[ep][1].toggle = pid.toggled();
        self.in_sent(mem, ep, n);
        if ep == 0 {
            self.load_staged_address();
        }
        Some(InResponse::Data(pid, data))
    }

    // TRLC-LINKS: REQ-SIM-061
    /// A non-iso IN packet of `n` bytes went out: count it, retire the dTD after its last
    /// packet or fetch the next packet's leading data.
    fn in_sent(&mut self, mem: &mut dyn DmaBus, ep: usize, n: u32) {
        let x = self.ep[ep][1].xfer.as_mut().unwrap();
        x.left -= n;
        x.packets_left -= 1;
        let done = x.packets_left == 0;
        self.write_overlay_bytes(mem, ep, true);
        if done {
            self.retire(mem, (ep, true), (0, false));
        } else {
            self.fetch_lead(mem, ep);
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    /// IN ACKed on EP0: USBADR loaded from the staging register (Table 474).
    fn load_staged_address(&mut self) {
        if let Some(a) = self.staged_adr.take() {
            self.usbadr = a;
            self.diag
                .info(self.now, self.inst.name(), format!("address {a} active"));
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    fn iso_in(&mut self, mem: &mut dyn DmaBus, ep: usize, max: usize) -> InResponse {
        let null = InResponse::Data(DataPid::Data0, Vec::new());
        if self.stalled(ep, true) {
            return null; // Table 511: STALL -> NULL packet
        }
        let Some(x) = self.ep[ep][1].xfer.clone() else {
            return null;
        };
        if x.iso_wait_sof {
            return null;
        }
        let k = x.mult - x.iso_done;
        let n = x.maxp.min(x.left);
        let Some(data) = self.in_packet(mem, &x) else {
            self.retire(mem, (ep, true), (TOK_XACTERR, false));
            return null;
        };
        if n as usize > max {
            self.diag.misuse(
                self.now,
                self.inst.name(),
                format!("iso IN {ep}: packet {n} > host limit {max}"),
            );
        }
        // §24.9.2.1: the PID counts down to DATA0 on the last transaction of the frame.
        let pid = match k {
            3 => DataPid::Data2,
            2 => DataPid::Data1,
            _ => DataPid::Data0,
        };
        let x = self.ep[ep][1].xfer.as_mut().unwrap();
        x.left -= n;
        x.iso_done += 1;
        let done = x.iso_done >= x.mult;
        self.write_overlay_bytes(mem, ep, true);
        if done {
            self.retire(mem, (ep, true), (0, false));
        } else {
            self.fetch_lead(mem, ep);
        }
        InResponse::Data(pid, data)
    }

    // TRLC-LINKS: REQ-SIM-061
    fn bus_out(
        &mut self,
        mem: &mut dyn DmaBus,
        (ep, pid): (u8, DataPid),
        data: &[u8],
    ) -> Option<Handshake> {
        let ep = ep as usize;
        if !self.ep_open(ep, false) {
            return None;
        }
        if self.ep_type(ep, false) == EpType::Iso {
            self.iso_out(mem, (ep, pid), data);
            return None;
        }
        if matches!(pid, DataPid::Data2 | DataPid::MData) {
            return None; // invalid for non-iso: ignored
        }
        if ep == 0 {
            self.staged_adr = None;
        }
        if self.stalled(ep, false) {
            return Some(Handshake::Stall);
        }
        self.out_packet(mem, (ep, pid), data)
    }

    // TRLC-LINKS: REQ-SIM-061
    /// A non-iso OUT data packet to an enabled, unstalled endpoint (Table 509).
    fn out_packet(
        &mut self,
        mem: &mut dyn DmaBus,
        (ep, pid): (usize, DataPid),
        data: &[u8],
    ) -> Option<Handshake> {
        let Some(x) = self.ep[ep][0].xfer.clone() else {
            self.nak |= ep_bit(ep, false);
            return Some(Handshake::Nak);
        };
        let rxi = ep != 0 && self.epctrl[ep] & (1 << 5) != 0;
        if pid != self.ep[ep][0].toggle && !rxi {
            // Toggle mismatch: a retry of a packet already received; ACK and discard
            // (§24.10.5.3.2).
            return Some(Handshake::Ack);
        }
        let done = match self.out_store(mem, (ep, pid), (&x, data)) {
            Ok(done) => done,
            Err(r) => return r,
        };
        Some(self.out_handshake(done))
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Store an OUT packet in transfer `x` of `ep`; Ok(dTD done), or Err(answer) on a long
    /// packet or a bus error.
    fn out_store(
        &mut self,
        mem: &mut dyn DmaBus,
        (ep, pid): (usize, DataPid),
        (x, data): (&Xfer, &[u8]),
    ) -> Result<bool, Option<Handshake>> {
        let len = data.len() as u32;
        if len > x.maxp || len > x.left {
            // Long packet: buffer error, endpoint flushed, Table 509 "Overflow: NAK".
            self.diag.info(
                self.now,
                self.inst.name(),
                format!(
                    "OUT {ep}: {len} bytes, maxp {} left {}: buffer error",
                    x.maxp, x.left
                ),
            );
            self.retire(mem, (ep, false), (TOK_HALTED | TOK_BUFERR, false));
            return Err(Some(Handshake::Nak));
        }
        if !self.buf_write(mem, (&x.pages, x.total - x.left), data) {
            self.retire(mem, (ep, false), (TOK_HALTED | TOK_XACTERR, false));
            return Err(None);
        }
        self.ep[ep][0].toggle = pid.toggled();
        Ok(self.out_received(mem, ep, len))
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Count a stored OUT packet of `len` bytes; retire the dTD when it is done (all packets,
    /// or a short packet, §24.10.7). Returns whether it is done.
    fn out_received(&mut self, mem: &mut dyn DmaBus, ep: usize, len: u32) -> bool {
        let x = self.ep[ep][0].xfer.as_mut().unwrap();
        x.left -= len;
        x.packets_left = x.packets_left.saturating_sub(1);
        // Short packet: fewer bytes than expected (Table 467 UI); it ends the dTD (§24.10.7).
        let short = len < x.maxp && x.left > 0;
        let done = x.packets_left == 0 || len < x.maxp;
        self.write_overlay_bytes(mem, ep, false);
        if done {
            self.retire(mem, (ep, false), (0, short));
        }
        done
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Table 509 note 2: NYET unless the dTD has packets remaining; with stream disable every
    /// packet is NYETed at high speed (Table 488).
    fn out_handshake(&self, done: bool) -> Handshake {
        let hs = self.speed == Some(UsbSpeed::High);
        if hs && (done || self.mode & MODE_SDIS != 0) {
            Handshake::Nyet
        } else {
            Handshake::Ack
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    fn iso_out(&mut self, mem: &mut dyn DmaBus, (ep, pid): (usize, DataPid), data: &[u8]) {
        if self.stalled(ep, false) {
            return; // Table 511: ignore
        }
        let Some(x) = self.ep[ep][0].xfer.clone().filter(|x| !x.iso_wait_sof) else {
            return;
        };
        let len = data.len() as u32;
        if len > x.maxp || len > x.left {
            // Table 511 overflow: drop packet
            self.retire(mem, (ep, false), (TOK_BUFERR, false));
            return;
        }
        if !self.buf_write(mem, (&x.pages, x.total - x.left), data) {
            self.retire(mem, (ep, false), (TOK_XACTERR, false));
            return;
        }
        self.iso_received(mem, (ep, pid), len);
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Count a stored iso OUT packet; RX is retired when MULT transactions occurred or a
    /// non-MDATA PID arrives (§24.10.9).
    fn iso_received(&mut self, mem: &mut dyn DmaBus, (ep, pid): (usize, DataPid), len: u32) {
        let x = self.ep[ep][0].xfer.as_mut().unwrap();
        x.left -= len;
        x.iso_done += 1;
        let done = x.iso_done >= x.mult || pid != DataPid::MData;
        self.write_overlay_bytes(mem, ep, false);
        if done {
            self.retire(mem, (ep, false), (0, false));
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    fn bus_ping(&mut self, ep: u8) -> Option<Handshake> {
        let ep = ep as usize;
        if self.speed != Some(UsbSpeed::High) || ep >= self.nep() || !self.ep_enabled(ep, false) {
            return None;
        }
        if self.ep_type(ep, false) == EpType::Iso {
            return None; // Table 511: ignore
        }
        if self.stalled(ep, false) {
            return Some(Handshake::Stall);
        }
        if self.ep[ep][0].xfer.is_none() {
            self.nak |= ep_bit(ep, false);
            return Some(Handshake::Nak);
        }
        Some(Handshake::Ack)
    }

    // TRLC-LINKS: REQ-SIM-061
    fn bus_sof(&mut self, mem: &mut dyn DmaBus, frame: u16) {
        self.frindex = next_frindex(self.frindex, frame);
        self.sts |= STS_SRI;
        self.sri_next = Some(self.now + self.sof_period() * 3 / 2);
        // Iso: a frame boundary ends partial transactions (fulfillment error) and starts primed
        // dTDs (§24.10.9).
        for (ep, dir_in) in ep_dirs(1..self.nep()) {
            if self.ep_type(ep, dir_in) == EpType::Iso {
                self.iso_frame_boundary(mem, (ep, dir_in));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    /// A (micro)frame boundary on iso endpoint direction `ep`.
    fn iso_frame_boundary(&mut self, mem: &mut dyn DmaBus, (ep, dir_in): (usize, bool)) {
        let partial = self.ep[ep][pidx(dir_in)]
            .xfer
            .as_ref()
            .is_some_and(|x| !x.iso_wait_sof && x.iso_done > 0 && x.iso_done < x.mult);
        if partial {
            self.retire(mem, (ep, dir_in), (TOK_XACTERR, false));
        }
        if let Some(x) = self.ep[ep][pidx(dir_in)].xfer.as_mut() {
            x.iso_wait_sof = false;
        }
    }

    // TRLC-LINKS: REQ-SIM-061
    /// Injected fault: endpoint `addr` (bit 7: IN) is disabled as ENDPTCTRL's enable bit 0
    /// leaves it (Table 494); primed transfers stay. False if the endpoint does not exist or
    /// was not enabled.
    pub fn disable_endpoint(&mut self, addr: u8) -> bool {
        let (ep, dir_in) = ((addr & 0xF) as usize, addr & 0x80 != 0);
        if ep == 0 || ep >= self.nep() || !self.ep_enabled(ep, dir_in) {
            return false;
        }
        self.epctrl[ep] &= !(if dir_in { 1 << 23 } else { 1 << 7 });
        true
    }

    // TRLC-LINKS: REQ-SIM-061
    fn bus_reset_start(&mut self) {
        // §24.10.3: address 0, endpoints 1..n disabled, primed transfers cancelled.
        self.state = PortState::Reset;
        self.usbadr = 0;
        self.staged_adr = None;
        for ep in 1..self.nep() {
            self.epctrl[ep] &= !((1 << 23) | (1 << 7));
        }
        let all = self.inst.ep_mask();
        self.flush(all);
        for e in self.ep.iter_mut() {
            for d in e.iter_mut() {
                d.toggle = DataPid::Data0;
            }
        }
        self.speed = None;
        self.suspended = false;
        self.resume_detected = false;
        self.portsc_w &= !PSC_FPR;
        self.set_sts(STS_URI);
        self.diag.info(self.now, self.inst.name(), "bus reset");
    }

    // TRLC-LINKS: REQ-SIM-061
    fn bus_reset_end(&mut self, host_hs: bool) -> UsbSpeed {
        let hs = host_hs && self.portsc_w & PSC_PFSC == 0 && self.hs_capable();
        let sp = if hs { UsbSpeed::High } else { UsbSpeed::Full };
        self.speed = Some(sp);
        self.state = PortState::Operational;
        self.sri_next = Some(self.now + self.sof_period() * 3 / 2);
        self.set_sts(STS_PCI);
        self.diag.info(
            self.now,
            self.inst.name(),
            format!("reset end: {sp:?} speed"),
        );
        sp
    }

    // ------------------------------------------------------------------ registers

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    fn reg_read(&mut self, now: Ps, off: u32) -> u32 {
        if let Some(v) = self.reg_value(now, off) {
            return v;
        }
        self.diag.unimpl(
            now,
            self.inst.name(),
            format!("read of reserved offset {off:#05x}"),
        );
        0
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    /// Value of the register at `off` (Table 458 / Table 519); None for a reserved offset.
    fn reg_value(&self, now: Ps, off: u32) -> Option<u32> {
        let usb0 = self.inst == UsbInstance::Usb0;
        match off {
            ULPIVIEWPORT if !usb0 => Some(self.ulpi_vp_read()),
            OTGSC if usb0 => Some(self.otgsc_read(now)),
            _ => match self.epctrl_index(off) {
                Some(n) => Some(self.epctrl_read(n)),
                None => REG_READS.iter().find(|e| e.0 == off).map(|e| (e.1)(self)),
            },
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    /// ULPIVIEWPORT reads ULPISS = 1 while a PHY is attached (Table 542).
    fn ulpi_vp_read(&self) -> u32 {
        let ss = if self.ulpi.is_some() { 1 << 27 } else { 0 };
        (self.ulpi_vp & !(1 << 27)) | ss
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    fn deviceaddr_read(&self) -> u32 {
        ((self.usbadr as u32) << 25) | ((self.staged_adr.is_some() as u32) << 24)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    /// Endpoint number of an ENDPTCTRLn offset of this controller.
    fn epctrl_index(&self, off: u32) -> Option<usize> {
        let regs = ENDPTCTRL0..ENDPTCTRL0 + 4 * self.nep() as u32;
        regs.contains(&off)
            .then(|| ((off - ENDPTCTRL0) / 4) as usize)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    fn epctrl_read(&self, n: usize) -> u32 {
        let v = self.epctrl[n] & !((1 << 22) | (1 << 6)); // TXR/RXR read 0
        if n == 0 {
            // EP0: always enabled, always control (Table 495).
            (v & 0x0001_0001) | (1 << 23) | (1 << 7)
        } else {
            v
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    fn reg_write(&mut self, now: Ps, off: u32, v: u32) {
        let usb0 = self.inst == UsbInstance::Usb0;
        match off {
            ULPIVIEWPORT if !usb0 => self.ulpi_viewport(now, v),
            OTGSC if usb0 => self.write_otgsc(now, v),
            _ => self.reg_write_common(now, off, v),
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    /// Writes of the registers both controllers have, and of reserved offsets.
    fn reg_write_common(&mut self, now: Ps, off: u32, v: u32) {
        if let Some(n) = self.epctrl_index(off) {
            return self.write_epctrl(now, n, v);
        }
        match REG_WRITES.iter().find(|e| e.0 == off) {
            Some(e) => (e.1)(self, now, v),
            None => self.diag.unimpl(
                now,
                self.inst.name(),
                format!("write {v:#010x} to reserved offset {off:#05x}"),
            ),
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    fn write_usbcmd(&mut self, now: Ps, v: u32) {
        if self.cmd & CMD_RST != 0 {
            return; // a reset that never ends (`UsbFaults::in_reset`)
        }
        if v & CMD_RST != 0 {
            // Reset completes at once: RST reads 0 afterwards (Table 464).
            self.controller_reset();
            self.diag
                .info(now, self.inst.name(), "controller reset (USBCMD.RST)");
            if self.faults.in_reset {
                self.cmd |= CMD_RST;
                self.struck.in_reset += 1;
                let t = "injected: the controller reset does not end";
                self.diag.info(now, self.inst.name(), t);
            }
            return;
        }
        let was = self.cmd & CMD_RS != 0;
        if v & 0x0000_00FC != 0 && self.device_mode() {
            self.diag.misuse(
                now,
                self.inst.name(),
                format!("USBCMD host-mode bits {v:#010x} in device mode"),
            );
        }
        self.cmd = v & (CMD_RS | CMD_SUTW | CMD_ATDTW | CMD_ITC);
        if !matches!((v & CMD_ITC) >> 16, 0 | 1 | 2 | 8 | 0x10 | 0x20 | 0x40) {
            self.diag.misuse(
                now,
                self.inst.name(),
                format!("USBCMD.ITC reserved value {:#x}", (v & CMD_ITC) >> 16),
            );
        }
        self.run_stop_change(now, (was, v & CMD_RS != 0));
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    /// USBCMD.RS changed from `was` to `is`.
    fn run_stop_change(&mut self, now: Ps, (was, is): (bool, bool)) {
        match (was, is) {
            (true, false) => self.detach("Run/Stop = 0"),
            // FS SOF substitute every 1 ms in the prelude to connect (Table 467).
            (false, true) => self.sri_next = Some(now + PS_PER_MS),
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    fn write_usbsts(&mut self, v: u32) {
        self.sts &= !(v & STS_WC);
        if self.sts & (STS_UI | STS_UEI) == 0 {
            self.itc_visible = false;
            self.itc_open_at = None;
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    /// DEVICEADDR: USBADRA = 1 stages the address until the status IN (Table 474).
    fn write_deviceaddr(&mut self, v: u32) {
        let a = (v >> 25) as u8;
        if v & (1 << 24) != 0 {
            self.staged_adr = Some(a);
        } else {
            self.usbadr = a;
            self.staged_adr = None;
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    fn write_portsc(&mut self, now: Ps, v: u32) {
        let mut w = PSC_FPR | PSC_PIC | PSC_PTC | PSC_PHCD | PSC_PFSC;
        if self.inst != UsbInstance::Usb0 {
            w |= PSC_PTS;
        }
        if v & PSC_PTC != 0 {
            self.diag.unimpl(
                now,
                self.inst.name(),
                format!("port test mode PTC = {}", (v >> 16) & 0xF),
            );
        }
        if v & PSC_FPR != 0 && self.portsc_w & PSC_FPR == 0 {
            self.check_fpr_set(now);
        }
        self.portsc_w = v & w;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    /// Software sets PORTSC1.FPR (remote wakeup): only while suspended, 5 ms after suspend.
    fn check_fpr_set(&self, now: Ps) {
        if !self.suspended {
            self.diag
                .misuse(now, self.inst.name(), "FPR set while not suspended");
        } else if now < self.suspended_at + 5 * PS_PER_MS {
            self.diag.misuse(
                now,
                self.inst.name(),
                "FPR set less than 5 ms after suspend (Table 484)",
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    fn write_otgsc(&mut self, now: Ps, v: u32) {
        self.otg_sts &= !(v & 0x007F_0000);
        if v & (1 << 21) != 0 {
            self.ms1_sts_ms = now / PS_PER_MS;
        }
        if v & 0x43 != 0 {
            self.diag.unimpl(
                now,
                "USB0",
                format!("OTGSC VBUS charge/discharge or data pulse {v:#x}"),
            );
        }
        if self.otg_ctl & (1 << 5) == 0 && v & (1 << 5) != 0 && self.id_debounced != self.id_pin {
            self.id_debounced = self.id_pin;
            self.otg_sts |= 1 << 16;
        }
        self.otg_ctl = v & 0x7F00_00FF;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    fn write_usbmode(&mut self, now: Ps, v: u32) {
        if self.mode_cm_written && (v & MODE_CM) != (self.mode & MODE_CM) {
            self.diag.misuse(
                now,
                self.inst.name(),
                "USBMODE.CM written twice without reset (Table 488)",
            );
        }
        let cm = if self.mode_cm_written {
            self.mode & MODE_CM
        } else {
            v & MODE_CM
        };
        if v & MODE_CM != 0 {
            self.mode_cm_written = true;
        }
        self.mode = cm | (v & (MODE_ES | MODE_SLOM | MODE_SDIS));
        if cm == 3 {
            self.diag.unimpl(now, self.inst.name(), "host mode");
        }
        if v & MODE_ES != 0 {
            self.diag
                .unimpl(now, self.inst.name(), "USBMODE.ES = 1 (big-endian buffers)");
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    fn write_epctrl(&mut self, now: Ps, n: usize, v: u32) {
        let v = self.epctrl_value(n, v);
        if v & (1 << 22) != 0 {
            self.ep[n][1].toggle = DataPid::Data0; // TXR
        }
        if v & (1 << 6) != 0 {
            self.ep[n][0].toggle = DataPid::Data0; // RXR
        }
        if n != 0 {
            self.check_epctrl(now, n, v);
        }
        self.epctrl[n] = v & !((1 << 22) | (1 << 6));
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    /// ENDPTCTRLn as written, reserved bits dropped. On a control endpoint the stall bits
    /// keep being cleared while the endpoint's ENDPTSETUPSTAT bit is set (Tables 495/496).
    fn epctrl_value(&self, n: usize, v: u32) -> u32 {
        let v = if n == 0 {
            v & 0x0001_0001
        } else {
            v & 0x00EF_00EF
        };
        if self.setupstat & (1 << n) == 0 {
            return v;
        }
        let (ctl_in, ctl_out) = ctl_dirs(n, v);
        v & !(((ctl_in as u32) << 16) | ctl_out as u32)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    /// Report ENDPTCTRLn settings of endpoints 1..n that the manual forbids.
    fn check_epctrl(&self, now: Ps, n: usize, v: u32) {
        let (ctl_in, ctl_out) = ctl_dirs(n, v);
        let unused_ctl = match (v & (1 << 7) != 0, v & (1 << 23) != 0) {
            (true, false) => ctl_in,
            (false, true) => ctl_out,
            _ => false,
        };
        if unused_ctl {
            self.diag.misuse(
                now,
                self.inst.name(),
                format!("ENDPTCTRL{n} {v:#010x}: unused direction left as control type (§24.6.24)"),
            );
        }
        if v & ((1 << 21) | (1 << 5)) != 0 {
            self.diag.misuse(
                now,
                self.inst.name(),
                format!("ENDPTCTRL{n}: data toggle inhibit (test only)"),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    fn ulpi_viewport(&mut self, now: Ps, v: u32) {
        self.check_ulpi_request(now, v);
        // ULPIDATWR, ULPIADDR, ULPIPORT, ULPIRW
        let vp = v & 0x27FF_00FF;
        let rd = if v & (1 << 30) != 0 {
            self.ulpi_run(now, v)
        } else {
            self.ulpi_vp & 0xFF00
        };
        // Operations complete at once: ULPIRUN / ULPIWU read 0 afterwards.
        self.ulpi_vp = vp | rd;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    /// Report a viewport request the manual forbids (Table 542).
    fn check_ulpi_request(&self, now: Ps, v: u32) {
        let run = v & (1 << 30) != 0;
        let wu = v & (1 << 31) != 0;
        if run && wu {
            self.diag.misuse(
                now,
                "USB1",
                "ULPI viewport: wake-up and read/write together (Table 542)",
            );
        }
        if (run || wu) && (v >> 24) & 7 != 0 {
            self.diag
                .misuse(now, "USB1", "ULPI viewport: ULPIPORT must be 0");
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-061
    /// ULPIRUN: one PHY register access; returns ULPIDATRD (bits 15:8).
    fn ulpi_run(&mut self, now: Ps, v: u32) -> u32 {
        let addr = (v >> 16) as u8;
        let Some(p) = self.ulpi.as_mut() else {
            self.diag.misuse(
                now,
                "USB1",
                "ULPI read/write with no PHY (ULPISS = 0: undefined)",
            );
            return 0;
        };
        if v & (1 << 29) != 0 {
            p.write(addr, v as u8);
            0
        } else {
            (p.read(addr) as u32) << 8
        }
    }
}

impl Peripheral for UsbController {
    // TRLC-LINKS: REQ-SIM-061
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        self.now = self.now.max(a.now);
        let v = self.reg_read(a.now, off & !3);
        lane_read(v, off, size)
    }
    // TRLC-LINKS: REQ-SIM-061
    fn write(&mut self, a: &Access, (off, size): (u32, u8), value: u32) {
        self.now = self.now.max(a.now);
        let o = off & !3;
        let v = if size >= 4 {
            value
        } else {
            // Narrow writes: merge with the current value, but never write 1s to the
            // write-one-to-clear/set lanes that were not addressed.
            let base = match o {
                USBSTS | ENDPTSETUPSTAT | ENDPTCOMPLETE | ENDPTNAK | ENDPTPRIME | ENDPTFLUSH => 0,
                OTGSC => self.reg_read(a.now, o) & !0x007F_0000,
                _ => self.reg_read(a.now, o),
            };
            lane_merge(base, (off, size), value)
        };
        self.reg_write(a.now, o, v);
    }
}

/// A controller together with the memory its DMA reaches and its clocks: the device end of the
/// USB cable.
pub struct UsbPortRef<'a> {
    pub ctrl: &'a mut UsbController,
    pub mem: &'a mut dyn DmaBus,
    pub clocks: &'a dyn UsbClocks,
}

impl UsbPortRef<'_> {
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-061
    fn sync(&mut self, at: Ps) {
        self.ctrl.advance(at, self.mem);
    }
}

impl UsbDevicePort for UsbPortRef<'_> {
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-061
    fn set_vbus(&mut self, at: Ps, on: bool) {
        self.sync(at);
        self.ctrl.set_vbus(at, on);
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-061
    fn pullup(&mut self, at: Ps) -> Option<UsbSpeed> {
        self.sync(at);
        self.ctrl.pulled_up(self.clocks).then_some(UsbSpeed::Full)
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-061
    fn bus_reset_start(&mut self, at: Ps, host_hs: bool) {
        self.sync(at);
        self.ctrl.host_hs_hint = host_hs;
        if self.ctrl.pulled_up(self.clocks) {
            self.ctrl.bus_reset_start();
        }
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-061
    fn bus_reset_end(&mut self, at: Ps) -> Option<UsbSpeed> {
        self.sync(at);
        if self.ctrl.state != PortState::Reset || !self.ctrl.pulled_up(self.clocks) {
            return None;
        }
        // Chirp (USB 2.0 §7.1.7.5): high speed only if the host answered, see `host_hs`.
        Some(self.ctrl.bus_reset_end(self.ctrl.host_hs_hint))
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-061
    fn sof(&mut self, at: Ps, frame: u16) {
        self.sync(at);
        if self.ctrl.state == PortState::Operational
            && !self.ctrl.suspended
            && self.ctrl.pulled_up(self.clocks)
        {
            self.ctrl.bus_sof(self.mem, frame);
        }
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-061
    fn suspend(&mut self, at: Ps) {
        self.sync(at);
        let c = &mut *self.ctrl;
        if c.state == PortState::Operational && !c.suspended {
            c.suspended = true;
            c.suspended_at = at;
            c.sts |= STS_SLI; // DCSuspend (Table 467)
            c.diag.info(at, c.inst.name(), "suspend");
        }
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-061
    fn resume(&mut self, at: Ps, end: bool) {
        self.sync(at);
        let c = &mut *self.ctrl;
        if !c.suspended {
            return;
        }
        if !end {
            // J-to-K while suspended: FPR = 1 and PCI (Table 484); PHCD cleared by hardware.
            if !c.resume_detected && c.portsc_w & PSC_FPR == 0 {
                c.resume_detected = true;
                c.set_sts(STS_PCI);
            }
            c.portsc_w &= !PSC_PHCD;
        } else {
            c.suspended = false;
            c.resume_detected = false;
            c.portsc_w &= !(PSC_FPR | PSC_PHCD);
            c.sts &= !STS_SLI; // cleared by the controller on exit from suspend (Table 467)
            c.sri_next = Some(at + c.sof_period() * 3 / 2);
            c.set_sts(STS_PCI);
            c.diag.info(at, c.inst.name(), "resume");
        }
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-061
    fn remote_wakeup(&mut self, at: Ps) -> bool {
        self.sync(at);
        let c = &*self.ctrl;
        c.suspended && c.portsc_w & PSC_FPR != 0 && c.portsc_w & PSC_PHCD == 0
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-061
    fn setup(&mut self, UsbToken { at, addr, ep }: UsbToken, pkt: [u8; 8]) -> Option<Handshake> {
        self.sync(at);
        if !self.ctrl.bus_ok(at, addr, self.clocks) {
            return None;
        }
        self.ctrl.bus_setup(self.mem, ep, pkt)
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-061
    fn out(
        &mut self,
        UsbToken { at, addr, ep }: UsbToken,
        pid: DataPid,
        data: &[u8],
    ) -> Option<Handshake> {
        self.sync(at);
        if !self.ctrl.bus_ok(at, addr, self.clocks) {
            return None;
        }
        self.ctrl.bus_out(self.mem, (ep, pid), data)
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-061
    fn ping(&mut self, UsbToken { at, addr, ep }: UsbToken) -> Option<Handshake> {
        self.sync(at);
        if !self.ctrl.bus_ok(at, addr, self.clocks) {
            return None;
        }
        self.ctrl.bus_ping(ep)
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-061
    fn input(&mut self, UsbToken { at, addr, ep }: UsbToken, max: usize) -> Option<InResponse> {
        self.sync(at);
        if !self.ctrl.bus_ok(at, addr, self.clocks) {
            return None;
        }
        self.ctrl.bus_in(self.mem, ep, max)
    }
}

#[cfg(test)]
#[path = "usb_tests.rs"]
mod tests;
