// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Core configuration: architecture variant and the IMPLEMENTATION DEFINED choices.

/// Architecture profile variant.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Arch {
    /// Armv6-M (Cortex-M0).
    V6M,
    /// Armv7-M (Cortex-M3).
    V7M,
    /// Armv7E-M: Armv7-M with the DSP extension (Cortex-M4).
    V7EM,
}

/// Which TRM cycle table applies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Timing {
    /// Cortex-M0 TRM (DDI 0432C) table 3-1.
    M0,
    /// Cortex-M3 (r2p1 TRM table 3-1; same structure as the M4 except long multiplies).
    M3,
    /// Cortex-M4 TRM (DDI 0439B) tables 3-1, 3-2, 7-1.
    M4,
}

/// What the core does when software touches behaviour that is not modelled (REQ-SIM-009).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum UnimplPolicy {
    /// Record a diagnostic and continue (RAZ/WI for registers).
    Continue,
    /// Record a diagnostic and stop `step` with `StopReason::Unimplemented`.
    Stop,
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Config {
    /// Name used in diagnostics and traces.
    pub name: String,
    pub arch: Arch,
    /// FPv4-SP floating-point unit present (Cortex-M4F).
    pub fpu: bool,
    /// Number of external interrupt lines (1..=496).
    pub nirq: u32,
    /// Implemented priority bits (Cortex-M4: 3..=8; Armv6-M: 2).
    pub prio_bits: u32,
    pub cpuid: u32,
    /// Number of MPU regions (0: no MPU, MPU registers RAZ/WI).
    pub mpu_regions: u8,
    /// VTOR implemented (always on Armv7-M; not on the Cortex-M0).
    pub has_vtor: bool,
    pub has_systick: bool,
    /// Bit-band regions (Cortex-M3/M4 TRM "Bit-banding").
    pub bitband: bool,
    /// SYST_CALIB value (IMPLEMENTATION DEFINED, from the SoC).
    pub systick_calib: u32,
    /// Core cycles per SysTick external reference tick (CLKSOURCE = 0). 0: no reference clock
    /// (the counter does not count with CLKSOURCE = 0).
    pub systick_ext_div: u32,
    /// Cortex-M0 multiplier: 1 (fast) or 32 (iterative) cycles.
    pub mul_cycles: u8,
    pub timing: Timing,
    pub unimpl_policy: UnimplPolicy,
    /// VTOR reset value (the vector table read at reset).
    pub reset_vtor: u32,
    /// Extra Armv7-M ID register values: ID_PFR0..ID_ISAR4 (0xE000ED40..0xE000ED70).
    pub id_regs: [u32; 13],
    pub mvfr: [u32; 2],
    /// FPB instruction comparators (BPU comparators on Armv6-M) and FPB literal comparators.
    pub fpb_code: u8,
    pub fpb_lit: u8,
    /// DWT comparators.
    pub dwt_comps: u8,
}

impl Config {
    // TRLC-LINKS: REQ-SIM-001
    /// Cortex-M4 with FPU (r0p1, CPUID 0x410FC241), ID registers per Cortex-M4 TRM table 4-1
    /// and table 7-4.
    pub fn cortex_m4f(nirq: u32, prio_bits: u32) -> Self {
        Config {
            name: "m4".into(),
            arch: Arch::V7EM,
            fpu: true,
            nirq,
            prio_bits,
            cpuid: 0x410F_C241,
            mpu_regions: 8,
            has_vtor: true,
            has_systick: true,
            bitband: true,
            systick_calib: 0,
            systick_ext_div: 0,
            mul_cycles: 1,
            timing: Timing::M4,
            unimpl_policy: UnimplPolicy::Continue,
            reset_vtor: 0,
            id_regs: [
                0x0000_0030,
                0x0000_0200,
                0x0010_0000,
                0,
                0x0000_0030,
                0,
                0,
                0,
                0x0114_1110,
                0x0211_2000,
                0x2123_2231,
                0x0111_1131,
                0x0131_0102,
            ],
            mvfr: [0x1011_0021, 0x1100_0011],
            // Cortex-M4 TRM 8.3 and 9.2: full FPB (6 + 2) and DWT (4 comparators)
            fpb_code: 6,
            fpb_lit: 2,
            dwt_comps: 4,
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Cortex-M4 without FPU.
    pub fn cortex_m4(nirq: u32, prio_bits: u32) -> Self {
        Config {
            fpu: false,
            mvfr: [0, 0],
            ..Self::cortex_m4f(nirq, prio_bits)
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Cortex-M3 r2p1 (CPUID 0x412FC231).
    pub fn cortex_m3(nirq: u32, prio_bits: u32) -> Self {
        Config {
            name: "m3".into(),
            arch: Arch::V7M,
            fpu: false,
            cpuid: 0x412F_C231,
            timing: Timing::M3,
            id_regs: [
                0x0000_0030,
                0x0000_0200,
                0x0010_0000,
                0,
                0x0000_0030,
                0,
                0,
                0,
                0x0114_1110,
                0x0211_1000,
                0x2111_2231,
                0x0111_1110,
                0x0131_0102,
            ],
            mvfr: [0, 0],
            ..Self::cortex_m4f(nirq, prio_bits)
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Cortex-M0 r0p0 (CPUID 0x410CC200): 32 IRQs max, 2 priority bits, no VTOR, no MPU.
    pub fn cortex_m0(nirq: u32) -> Self {
        Config {
            name: "m0".into(),
            arch: Arch::V6M,
            fpu: false,
            nirq: nirq.min(32),
            prio_bits: 2,
            cpuid: 0x410C_C200,
            mpu_regions: 0,
            has_vtor: false,
            has_systick: true,
            bitband: false,
            systick_calib: 0,
            systick_ext_div: 0,
            mul_cycles: 1,
            timing: Timing::M0,
            unimpl_policy: UnimplPolicy::Continue,
            reset_vtor: 0,
            id_regs: [0; 13],
            mvfr: [0, 0],
            // Cortex-M0 TRM 6.1.3, 6.1.4: maximum configuration (4 breakpoints, 2 watchpoints)
            fpb_code: 4,
            fpb_lit: 0,
            dwt_comps: 2,
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    pub fn v7(&self) -> bool {
        self.arch != Arch::V6M
    }
    // TRLC-LINKS: REQ-SIM-001
    pub fn dsp(&self) -> bool {
        self.arch == Arch::V7EM
    }
}
