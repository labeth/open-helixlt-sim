// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! Part selection: LPC177x/8x (UM10470, Cortex-M3) or LPC407x/8x (UM10562, Cortex-M4).
//!
//! The two families share the memory map and almost all peripherals; the differences that
//! matter to firmware are the core (CPUID, FPU), memory sizes, the part ID returned by ISP `J`
//! and IAP 54, which peripherals are present, and the IOCON pin types (type W pins with an
//! analog mode on LPC407x/8x, see [`crate::iocon`]).

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Family {
    /// LPC178x/177x, UM10470.
    Lpc17xx,
    /// LPC408x/407x, UM10562.
    Lpc40xx,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Part {
    Lpc1774,
    Lpc1776,
    Lpc1778,
    Lpc1788,
    Lpc4074,
    Lpc4076,
    Lpc4078,
    Lpc4088,
}

/// Name and part identification number of each part, in `Part` order (UM10470 Table 747,
/// UM10562 §38.7.11 table).
const PART_INFO: [(&str, u32); 8] = [
    ("LPC1774", 0x2701_1132),
    ("LPC1776", 0x2719_1F43),
    ("LPC1778", 0x2719_3F47),
    ("LPC1788", 0x281D_3F47),
    ("LPC4074", 0x4701_1132),
    ("LPC4076", 0x4719_1F43),
    ("LPC4078", 0x4719_3F47),
    ("LPC4088", 0x481D_3F47),
];

impl Part {
    // TRLC-LINKS: REQ-SIM-008
    pub fn family(self) -> Family {
        match self {
            Part::Lpc1774 | Part::Lpc1776 | Part::Lpc1778 | Part::Lpc1788 => Family::Lpc17xx,
            _ => Family::Lpc40xx,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn name(self) -> &'static str {
        PART_INFO[self as usize].0
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Flash size in bytes (UM10470 Table 732 / data sheet ordering options; UM10562 Table 2).
    pub fn flash_size(self) -> u32 {
        match self {
            Part::Lpc1774 | Part::Lpc4074 => 128 << 10,
            Part::Lpc1776 | Part::Lpc4076 => 256 << 10,
            _ => 512 << 10,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Main (local) SRAM at 0x1000_0000 (UM10562 Table 3).
    pub fn sram_size(self) -> u32 {
        match self {
            Part::Lpc1774 | Part::Lpc4074 => 32 << 10,
            _ => 64 << 10,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Peripheral SRAM at 0x2000_0000: 8 KiB on the 128 KiB parts, 16 KiB on the 256 KiB parts,
    /// 32 KiB (two banks) on the 512 KiB parts (data sheets: total SRAM 40 / 80 / 96 KiB).
    pub fn psram_size(self) -> u32 {
        match self {
            Part::Lpc1774 | Part::Lpc4074 => 8 << 10,
            Part::Lpc1776 | Part::Lpc4076 => 16 << 10,
            _ => 32 << 10,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Part identification number (UM10470 Table 747, UM10562 §38.7.11 table).
    pub fn part_id(self) -> u32 {
        PART_INFO[self as usize].1
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Cortex-M4 with FPU (only LPC4088 of these parts: UM10562 Table 2, §1 "The FPU is not
    /// available on LPC4074", ordering table FPU column).
    pub fn has_fpu(self) -> bool {
        self == Part::Lpc4088
    }

    // TRLC-LINKS: REQ-SIM-001
    pub fn is_cortex_m4(self) -> bool {
        self.family() == Family::Lpc40xx
    }

    // TRLC-LINKS: REQ-SIM-008
    /// UART4 is absent on LPC1774FBD144 and LPC4074 (data sheet Table 2 note [2]; UM10562
    /// Table 2: 4 UARTs).
    pub fn has_uart4(self) -> bool {
        !matches!(self, Part::Lpc1774 | Part::Lpc4074)
    }

    // TRLC-LINKS: REQ-SIM-005
    /// Number of NVIC interrupt lines (UM10562 Table 50: IRQ 0..40).
    pub fn nvic_irqs(self) -> u32 {
        41
    }

    // TRLC-LINKS: REQ-SIM-005
    /// NVIC priority bits (UM10562 §5.1: 32 priority levels).
    pub fn nvic_prio_bits(self) -> u32 {
        5
    }
}
