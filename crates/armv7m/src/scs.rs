// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Private Peripheral Bus: System Control Space (SCB, NVIC, SysTick, MPU, FP control, debug
//! control), ITM, DWT and FPB register files (Armv7-M ARM B3.2-B3.5, C1; Armv6-M ARM B3).
//! The PPB is word-addressed; byte and halfword accesses are supported where the ARM ARM
//! allows them (IPR, SHPR, CFSR fields, ITM stimulus ports) and are word read-modify-writes
//! with a byte mask elsewhere.

use crate::bus::{Bus, Size};
use crate::cpu::{bit, setbit, Cpu, Fault};
use crate::exc::*;

// TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
/// The default memory map: only its execute-never regions fault a fetch.
fn default_map(addr: u32, fetch: bool) -> Result<Option<(u32, u32)>, ()> {
    if fetch && crate::cpu::default_xn(addr) {
        Err(())
    } else {
        Ok(None)
    }
}

// TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
/// An enabled region (of at least 32 bytes) holds `addr`, in a subregion not disabled
/// (regions of 256 bytes and more have eight subregions).
fn region_hits((rasr, rbar): (u32, u32), addr: u32) -> bool {
    let size_f = (rasr >> 1) & 0x1F;
    if rasr & 1 == 0 || size_f < 4 {
        return false;
    }
    let size: u64 = 1u64 << (size_f + 1);
    let base = (rbar as u64) & !(size - 1);
    let a = addr as u64;
    if a < base || a >= base + size {
        return false;
    }
    size < 256 || rasr >> (8 + (a - base) / (size / 8)) & 1 == 0
}

// TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
/// Access permissions (AP, B3.5.9): privileged read/write, unprivileged read/write.
fn ap_allows(ap: u32, (write, privileged): (bool, bool)) -> bool {
    const AP: [[bool; 4]; 8] = [
        [false, false, false, false],
        [true, true, false, false],
        [true, true, true, false],
        [true, true, true, true],
        [false, false, false, false],
        [true, false, false, false],
        [true, false, true, false],
        [true, false, true, false],
    ];
    let [pr, pw, ur, uw] = AP[ap as usize];
    match (privileged, write) {
        (true, true) => pw,
        (true, false) => pr,
        (false, true) => uw,
        (false, false) => ur,
    }
}

/// The feature a PPB register depends on.
#[derive(Clone, Copy)]
enum Gate {
    Any,
    V7,
    /// Armv7-M, or Armv6-M with DWT comparators
    Dwt,
    Systick,
    Vtor,
    Mpu,
    Fpu,
}

/// A PPB word write: address, written value and byte mask, and the merged word.
#[derive(Clone, Copy)]
struct PpbW {
    a: u32,
    val: u32,
    mask: u32,
    full: u32,
}

type PpbRd = fn(&mut Cpu, u32) -> u32;
type PpbWr = fn(&mut Cpu, PpbW);
type PpbPeek = fn(&Cpu, u32) -> u32;

const MPU_RBAR: [u32; 4] = [0xE000_ED9C, 0xE000_EDA4, 0xE000_EDAC, 0xE000_EDB4];
const MPU_RASR: [u32; 4] = [0xE000_EDA0, 0xE000_EDA8, 0xE000_EDB0, 0xE000_EDB8];

/// PPB words readable (first, last, implemented when, value), first match wins: ITM (C1.7),
/// DWT (C1.8), FPB (C1.11; BPU on Armv6-M, C1.8), SCS.
const PPB_READS: &[(u32, u32, Gate, PpbRd)] = &[
    (0xE000_0E00, 0xE000_0E00, Gate::V7, |c, _| c.st.itm.ter),
    (0xE000_0E40, 0xE000_0E40, Gate::V7, |c, _| c.st.itm.tpr),
    (0xE000_0E80, 0xE000_0E80, Gate::V7, |c, _| c.st.itm.tcr),
    (0xE000_0FB4, 0xE000_0FB4, Gate::V7, |c, _| {
        (!c.st.itm.lar_unlocked as u32) << 1 | 1
    }),
    (0xE000_0000, 0xE000_007C, Gate::V7, |c, _| c.st.itm.tcr & 1),
    (0xE000_1000, 0xE000_1000, Gate::Dwt, |c, _| c.st.dwt.ctrl),
    (0xE000_1004, 0xE000_1004, Gate::V7, |c, _| c.dwt_cyccnt()),
    (0xE000_1008, 0xE000_1008, Gate::V7, |c, _| c.st.dwt.cpicnt),
    (0xE000_100C, 0xE000_100C, Gate::V7, |c, _| c.st.dwt.exccnt),
    (0xE000_1010, 0xE000_1010, Gate::V7, |c, _| c.st.dwt.sleepcnt),
    (0xE000_1014, 0xE000_1014, Gate::V7, |c, _| c.st.dwt.lsucnt),
    (0xE000_1018, 0xE000_1018, Gate::V7, |c, _| c.st.dwt.foldcnt),
    (0xE000_101C, 0xE000_101C, Gate::Dwt, |c, _| c.cur),
    (0xE000_1020, 0xE000_105C, Gate::Any, Cpu::dwt_comp_read),
    (0xE000_2000, 0xE000_2024, Gate::Any, |c, a| c.fpb_read(a)),
    (0xE000_E004, 0xE000_E004, Gate::V7, |c, _| {
        c.cfg.nirq.div_ceil(32).saturating_sub(1)
    }),
    (0xE000_E008, 0xE000_E008, Gate::Any, |c, _| c.st.scb.actlr),
    (0xE000_E010, 0xE000_E010, Gate::Systick, Cpu::systick_read),
    (0xE000_E014, 0xE000_E014, Gate::Systick, |c, _| {
        c.st.systick.rvr
    }),
    (0xE000_E018, 0xE000_E018, Gate::Systick, Cpu::systick_read),
    (0xE000_E01C, 0xE000_E01C, Gate::Systick, |c, _| {
        c.cfg.systick_calib
    }),
    (0xE000_E100, 0xE000_E13F, Gate::Any, |c, a| {
        c.enabled_word((a - 0xE000_E100) / 4)
    }),
    (0xE000_E180, 0xE000_E1BF, Gate::Any, |c, a| {
        c.enabled_word((a - 0xE000_E180) / 4)
    }),
    (0xE000_E200, 0xE000_E23F, Gate::Any, |c, a| {
        c.irq_word(&c.st.nvic.pending, (a - 0xE000_E200) * 8)
    }),
    (0xE000_E280, 0xE000_E2BF, Gate::Any, |c, a| {
        c.irq_word(&c.st.nvic.pending, (a - 0xE000_E280) * 8)
    }),
    (0xE000_E300, 0xE000_E33F, Gate::V7, |c, a| {
        c.irq_word(&c.st.nvic.active, (a - 0xE000_E300) * 8)
    }),
    (0xE000_E400, 0xE000_E5EF, Gate::Any, |c, a| {
        c.prio_word(16 + (a - 0xE000_E400))
    }),
    (0xE000_ED00, 0xE000_ED00, Gate::Any, |c, _| c.cfg.cpuid),
    (0xE000_ED04, 0xE000_ED04, Gate::Any, |c, _| c.icsr()),
    (0xE000_ED08, 0xE000_ED08, Gate::Vtor, |c, _| c.st.scb.vtor),
    (0xE000_ED0C, 0xE000_ED0C, Gate::Any, |c, _| {
        0xFA05_0000 | ((c.st.scb.prigroup as u32) << 8)
    }),
    (0xE000_ED10, 0xE000_ED10, Gate::Any, |c, _| c.st.scb.scr),
    (0xE000_ED14, 0xE000_ED14, Gate::Any, |c, _| c.st.scb.ccr),
    (0xE000_ED18, 0xE000_ED18, Gate::V7, |c, _| c.prio_word(4)),
    (0xE000_ED1C, 0xE000_ED1C, Gate::Any, |c, _| c.prio_word(8)),
    (0xE000_ED20, 0xE000_ED20, Gate::Any, |c, _| c.prio_word(12)),
    (0xE000_ED24, 0xE000_ED24, Gate::V7, |c, _| c.shcsr()),
    (0xE000_ED28, 0xE000_ED28, Gate::V7, |c, _| c.st.scb.cfsr),
    (0xE000_ED2C, 0xE000_ED2C, Gate::V7, |c, _| c.st.scb.hfsr),
    (0xE000_ED30, 0xE000_ED30, Gate::Any, |c, _| c.st.scb.dfsr),
    (0xE000_ED34, 0xE000_ED34, Gate::V7, |c, _| c.st.scb.mmfar),
    (0xE000_ED38, 0xE000_ED38, Gate::V7, |c, _| c.st.scb.bfar),
    (0xE000_ED3C, 0xE000_ED3C, Gate::V7, |c, _| c.st.scb.afsr),
    (0xE000_ED40, 0xE000_ED70, Gate::V7, |c, a| {
        c.cfg.id_regs[((a - 0xE000_ED40) / 4) as usize]
    }),
    (0xE000_ED88, 0xE000_ED88, Gate::V7, |c, _| c.st.scb.cpacr),
    (0xE000_ED90, 0xE000_ED90, Gate::Any, |c, _| {
        (c.cfg.mpu_regions as u32) << 8
    }),
    (0xE000_ED94, 0xE000_ED94, Gate::Mpu, |c, _| c.st.mpu.ctrl),
    (0xE000_ED98, 0xE000_ED98, Gate::Mpu, |c, _| c.st.mpu.rnr),
    (MPU_RBAR[0], MPU_RBAR[0], Gate::Mpu, |c, _| {
        c.mpu_rbar_read()
    }),
    (MPU_RBAR[1], MPU_RBAR[1], Gate::Mpu, |c, _| {
        c.mpu_rbar_read()
    }),
    (MPU_RBAR[2], MPU_RBAR[2], Gate::Mpu, |c, _| {
        c.mpu_rbar_read()
    }),
    (MPU_RBAR[3], MPU_RBAR[3], Gate::Mpu, |c, _| {
        c.mpu_rbar_read()
    }),
    (MPU_RASR[0], MPU_RASR[0], Gate::Mpu, |c, _| c.mpu_rasr()),
    (MPU_RASR[1], MPU_RASR[1], Gate::Mpu, |c, _| c.mpu_rasr()),
    (MPU_RASR[2], MPU_RASR[2], Gate::Mpu, |c, _| c.mpu_rasr()),
    (MPU_RASR[3], MPU_RASR[3], Gate::Mpu, |c, _| c.mpu_rasr()),
    (0xE000_EDF0, 0xE000_EDF0, Gate::Any, |c, _| c.dhcsr_read()),
    (0xE000_EDF8, 0xE000_EDF8, Gate::Any, |c, _| c.st.scb.dcrdr),
    (0xE000_EDFC, 0xE000_EDFC, Gate::Any, |c, _| c.st.scb.demcr),
    (0xE000_EF00, 0xE000_EF00, Gate::Any, |_, _| 0),
    (0xE000_EF34, 0xE000_EF34, Gate::Fpu, |c, _| c.st.scb.fpccr),
    (0xE000_EF38, 0xE000_EF38, Gate::Fpu, |c, _| c.st.scb.fpcar),
    (0xE000_EF3C, 0xE000_EF3C, Gate::Fpu, |c, _| c.st.scb.fpdscr),
    (0xE000_EF40, 0xE000_EF40, Gate::Fpu, |c, _| c.cfg.mvfr[0]),
    (0xE000_EF44, 0xE000_EF44, Gate::Fpu, |c, _| c.cfg.mvfr[1]),
];

/// PPB words writable (first, last, implemented when, write), first match wins; AIRCR is
/// handled before (it may reset the core through the bus).
const PPB_WRITES: &[(u32, u32, Gate, PpbWr)] = &[
    (0xE000_0E00, 0xE000_0E00, Gate::V7, |c, w| {
        c.st.itm.ter = w.full
    }),
    (0xE000_0E40, 0xE000_0E40, Gate::V7, |c, w| {
        c.st.itm.tpr = w.full & 0xF
    }),
    (0xE000_0E80, 0xE000_0E80, Gate::V7, |c, w| {
        c.st.itm.tcr = w.full & 0x00FF_0F3F
    }),
    (0xE000_0FB0, 0xE000_0FB0, Gate::V7, |c, w| {
        c.st.itm.lar_unlocked = w.val == 0xC5AC_CE55
    }),
    (0xE000_1000, 0xE000_1000, Gate::V7, |c, w| {
        c.dwt_ctrl_write(w.full)
    }),
    (0xE000_1004, 0xE000_1004, Gate::V7, |c, w| {
        c.st.dwt.cyccnt = w.full;
        c.st.dwt.cyc_last = c.st.cycles;
    }),
    (0xE000_1008, 0xE000_1008, Gate::V7, |c, w| {
        c.st.dwt.cpicnt = w.full & 0xFF
    }),
    (0xE000_100C, 0xE000_100C, Gate::V7, |c, w| {
        c.st.dwt.exccnt = w.full & 0xFF
    }),
    (0xE000_1010, 0xE000_1010, Gate::V7, |c, w| {
        c.st.dwt.sleepcnt = w.full & 0xFF
    }),
    (0xE000_1014, 0xE000_1014, Gate::V7, |c, w| {
        c.st.dwt.lsucnt = w.full & 0xFF
    }),
    (0xE000_1018, 0xE000_1018, Gate::V7, |c, w| {
        c.st.dwt.foldcnt = w.full & 0xFF
    }),
    (0xE000_1020, 0xE000_105C, Gate::Any, Cpu::dwt_comp_write),
    (0xE000_2000, 0xE000_2000, Gate::Any, |c, w| {
        c.fpb_ctrl_write(w.val)
    }),
    (0xE000_2004, 0xE000_2004, Gate::V7, |c, w| {
        c.st.fpb[1] = w.full & 0x1FFF_FFE0
    }),
    (0xE000_2008, 0xE000_2024, Gate::Any, Cpu::fpb_comp_write),
    (0xE000_E008, 0xE000_E008, Gate::Any, |c, w| {
        c.st.scb.actlr = if c.cfg.v7() { w.full & 0x307 } else { 0 }
    }),
    (0xE000_E010, 0xE000_E018, Gate::Systick, Cpu::systick_write),
    (0xE000_E01C, 0xE000_E01C, Gate::Systick, |_, _| {}),
    (0xE000_E100, 0xE000_E13F, Gate::Any, Cpu::nvic_bits_write),
    (0xE000_E180, 0xE000_E1BF, Gate::Any, Cpu::nvic_bits_write),
    (0xE000_E200, 0xE000_E23F, Gate::Any, Cpu::nvic_bits_write),
    (0xE000_E280, 0xE000_E2BF, Gate::Any, Cpu::nvic_bits_write),
    (0xE000_E300, 0xE000_E33F, Gate::V7, |_, _| {}),
    (0xE000_E400, 0xE000_E5EF, Gate::Any, Cpu::ipr_write),
    (0xE000_ED04, 0xE000_ED04, Gate::Any, |c, w| {
        c.icsr_write(w.val)
    }),
    (0xE000_ED08, 0xE000_ED08, Gate::Vtor, |c, w| {
        c.st.scb.vtor = w.full & if c.cfg.v7() { 0x3FFF_FF80 } else { 0xFFFF_FF80 }
    }),
    (0xE000_ED10, 0xE000_ED10, Gate::Any, |c, w| {
        c.st.scb.scr = w.full & 0x16
    }),
    (0xE000_ED14, 0xE000_ED14, Gate::Any, |c, w| {
        if c.cfg.v7() {
            c.st.scb.ccr = w.full & 0x31B;
        }
    }),
    (0xE000_ED18, 0xE000_ED18, Gate::V7, |c, w| {
        c.write_prio_word(4, w.full)
    }),
    (0xE000_ED1C, 0xE000_ED1C, Gate::Any, |c, w| {
        c.write_prio_word(8, w.full)
    }),
    (0xE000_ED20, 0xE000_ED20, Gate::Any, |c, w| {
        c.write_prio_word(12, w.full)
    }),
    (0xE000_ED24, 0xE000_ED24, Gate::V7, Cpu::shcsr_write),
    (0xE000_ED28, 0xE000_ED28, Gate::V7, |c, w| {
        c.st.scb.cfsr &= !(w.val & w.mask)
    }),
    (0xE000_ED2C, 0xE000_ED2C, Gate::V7, |c, w| {
        c.st.scb.hfsr &= !(w.val & w.mask)
    }),
    (0xE000_ED30, 0xE000_ED30, Gate::Any, |c, w| {
        c.st.scb.dfsr &= !(w.val & w.mask)
    }),
    (0xE000_ED34, 0xE000_ED34, Gate::V7, |c, w| {
        c.st.scb.mmfar = w.full
    }),
    (0xE000_ED38, 0xE000_ED38, Gate::V7, |c, w| {
        c.st.scb.bfar = w.full
    }),
    (0xE000_ED3C, 0xE000_ED3C, Gate::V7, |c, w| {
        c.st.scb.afsr &= !(w.val & w.mask)
    }),
    (0xE000_ED40, 0xE000_ED70, Gate::V7, |_, _| {}),
    (0xE000_ED88, 0xE000_ED88, Gate::V7, |c, w| {
        c.st.scb.cpacr = if c.cfg.fpu { w.full & 0x00F0_0000 } else { 0 }
    }),
    (0xE000_ED90, 0xE000_ED90, Gate::Any, |_, _| {}),
    (0xE000_ED94, 0xE000_ED94, Gate::Mpu, |c, w| {
        c.mpu_ctrl_write(w.full)
    }),
    (0xE000_ED98, 0xE000_ED98, Gate::Mpu, Cpu::mpu_rnr_write),
    (MPU_RBAR[0], MPU_RBAR[0], Gate::Mpu, |c, w| {
        c.mpu_rbar_write(w.full)
    }),
    (MPU_RBAR[1], MPU_RBAR[1], Gate::Mpu, |c, w| {
        c.mpu_rbar_write(w.full)
    }),
    (MPU_RBAR[2], MPU_RBAR[2], Gate::Mpu, |c, w| {
        c.mpu_rbar_write(w.full)
    }),
    (MPU_RBAR[3], MPU_RBAR[3], Gate::Mpu, |c, w| {
        c.mpu_rbar_write(w.full)
    }),
    (MPU_RASR[0], MPU_RASR[0], Gate::Mpu, |c, w| {
        c.mpu_rasr_write(w.full)
    }),
    (MPU_RASR[1], MPU_RASR[1], Gate::Mpu, |c, w| {
        c.mpu_rasr_write(w.full)
    }),
    (MPU_RASR[2], MPU_RASR[2], Gate::Mpu, |c, w| {
        c.mpu_rasr_write(w.full)
    }),
    (MPU_RASR[3], MPU_RASR[3], Gate::Mpu, |c, w| {
        c.mpu_rasr_write(w.full)
    }),
    // Only a debugger can set C_DEBUGEN (C1.6.2); software writes keep it.
    (0xE000_EDF0, 0xE000_EDF0, Gate::Any, |c, w| {
        if w.val >> 16 == 0xA05F {
            c.st.scb.dhcsr = (c.st.scb.dhcsr & 1) | (w.val & 0x2E);
        }
    }),
    (0xE000_EDF4, 0xE000_EDF4, Gate::Any, |c, w| {
        let pc = c.cur;
        c.diag(
            pc,
            Some(w.a),
            "DCRSR write by software: not modelled".into(),
        )
    }),
    (0xE000_EDF8, 0xE000_EDF8, Gate::Any, |c, w| {
        c.st.scb.dcrdr = w.full
    }),
    (0xE000_EDFC, 0xE000_EDFC, Gate::Any, |c, w| {
        c.demcr_write(w.full)
    }),
    (0xE000_EF00, 0xE000_EF00, Gate::Any, |c, w| {
        c.stir_write(w.val)
    }),
    (0xE000_EF34, 0xE000_EF34, Gate::Fpu, |c, w| {
        c.st.scb.fpccr = w.full & 0xC000_017B
    }),
    (0xE000_EF38, 0xE000_EF38, Gate::Fpu, |c, w| {
        c.st.scb.fpcar = w.full & !7
    }),
    (0xE000_EF3C, 0xE000_EF3C, Gate::Fpu, |c, w| {
        c.st.scb.fpdscr = w.full & 0x07C0_0000
    }),
    (0xE000_EF40, 0xE000_EF44, Gate::Fpu, |_, _| {}),
];

/// Current values for a read-modify-write (no read side effects; others read 0).
const PPB_PEEKS: &[(u32, u32, PpbPeek)] = &[
    (0xE000_0E00, 0xE000_0E00, |c, _| c.st.itm.ter),
    (0xE000_0E40, 0xE000_0E40, |c, _| c.st.itm.tpr),
    (0xE000_0E80, 0xE000_0E80, |c, _| c.st.itm.tcr),
    (0xE000_1000, 0xE000_1000, |c, _| c.st.dwt.ctrl),
    (0xE000_1004, 0xE000_1004, |c, _| c.dwt_cyccnt()),
    (0xE000_1008, 0xE000_1008, |c, _| c.st.dwt.cpicnt),
    (0xE000_100C, 0xE000_100C, |c, _| c.st.dwt.exccnt),
    (0xE000_1010, 0xE000_1010, |c, _| c.st.dwt.sleepcnt),
    (0xE000_1014, 0xE000_1014, |c, _| c.st.dwt.lsucnt),
    (0xE000_1018, 0xE000_1018, |c, _| c.st.dwt.foldcnt),
    (0xE000_1020, 0xE000_105C, |c, a| {
        let i = ((a - 0xE000_1020) / 16) as usize;
        let j = (((a - 0xE000_1020) % 16) / 4) as usize;
        if j < 3 {
            c.st.dwt.cmp[i][j]
        } else {
            0
        }
    }),
    (0xE000_2000, 0xE000_2024, |c, a| {
        c.st.fpb[((a - 0xE000_2000) / 4) as usize]
    }),
    (0xE000_E008, 0xE000_E008, |c, _| c.st.scb.actlr),
    (0xE000_E010, 0xE000_E010, |c, _| c.st.systick.csr),
    (0xE000_E014, 0xE000_E014, |c, _| c.st.systick.rvr),
    (0xE000_E400, 0xE000_E5EF, |c, a| {
        c.prio_word(16 + (a - 0xE000_E400))
    }),
    (0xE000_ED08, 0xE000_ED08, |c, _| c.st.scb.vtor),
    (0xE000_ED10, 0xE000_ED10, |c, _| c.st.scb.scr),
    (0xE000_ED14, 0xE000_ED14, |c, _| c.st.scb.ccr),
    (0xE000_ED18, 0xE000_ED18, |c, _| c.prio_word(4)),
    (0xE000_ED1C, 0xE000_ED1C, |c, _| c.prio_word(8)),
    (0xE000_ED20, 0xE000_ED20, |c, _| c.prio_word(12)),
    (0xE000_ED24, 0xE000_ED24, |c, _| c.shcsr()),
    (0xE000_ED34, 0xE000_ED34, |c, _| c.st.scb.mmfar),
    (0xE000_ED38, 0xE000_ED38, |c, _| c.st.scb.bfar),
    (0xE000_ED88, 0xE000_ED88, |c, _| c.st.scb.cpacr),
    (0xE000_ED94, 0xE000_ED94, |c, _| c.st.mpu.ctrl),
    (0xE000_ED98, 0xE000_ED98, |c, _| c.st.mpu.rnr),
    (MPU_RBAR[0], MPU_RBAR[0], |c, _| {
        c.st.mpu.rbar[c.st.mpu.rnr as usize & 15]
    }),
    (MPU_RBAR[1], MPU_RBAR[1], |c, _| {
        c.st.mpu.rbar[c.st.mpu.rnr as usize & 15]
    }),
    (MPU_RBAR[2], MPU_RBAR[2], |c, _| {
        c.st.mpu.rbar[c.st.mpu.rnr as usize & 15]
    }),
    (MPU_RBAR[3], MPU_RBAR[3], |c, _| {
        c.st.mpu.rbar[c.st.mpu.rnr as usize & 15]
    }),
    (MPU_RASR[0], MPU_RASR[0], |c, _| c.mpu_rasr()),
    (MPU_RASR[1], MPU_RASR[1], |c, _| c.mpu_rasr()),
    (MPU_RASR[2], MPU_RASR[2], |c, _| c.mpu_rasr()),
    (MPU_RASR[3], MPU_RASR[3], |c, _| c.mpu_rasr()),
    (0xE000_EDF8, 0xE000_EDF8, |c, _| c.st.scb.dcrdr),
    (0xE000_EDFC, 0xE000_EDFC, |c, _| c.st.scb.demcr),
    (0xE000_EF34, 0xE000_EF34, |c, _| c.st.scb.fpccr),
    (0xE000_EF38, 0xE000_EF38, |c, _| c.st.scb.fpcar),
    (0xE000_EF3C, 0xE000_EF3C, |c, _| c.st.scb.fpdscr),
];

impl Cpu {
    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
    /// MPU_RBAR of the selected region, with the region number.
    fn mpu_rbar_read(&self) -> u32 {
        let r = self.st.mpu.rnr as usize & 15;
        self.st.mpu.rbar[r] | self.st.mpu.rnr & 0xF
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
    /// MPU_RASR of the selected region.
    fn mpu_rasr(&self) -> u32 {
        self.st.mpu.rasr[self.st.mpu.rnr as usize & 15]
    }
}

impl Cpu {
    /// PPB read (0xE000_0000..0xE004_0000).
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-009
    pub(crate) fn ppb_read<B: Bus>(
        &mut self,
        _bus: &mut B,
        (addr, size): (u32, Size),
        privileged: bool,
    ) -> Result<u32, Fault> {
        let wa = addr & !3;
        let is_stim = wa < 0xE000_0080;
        if !privileged && !is_stim {
            return Err(Fault::BusData(addr));
        }
        let w = self.ppb_read_word(wa);
        let sh = (addr & 3) * 8;
        Ok(match size {
            Size::B32 => w,
            Size::B16 => (w >> sh) & 0xFFFF,
            Size::B8 => (w >> sh) & 0xFF,
        })
    }

    /// PPB write.
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-009
    pub(crate) fn ppb_write<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size, v): (u32, Size, u32),
        privileged: bool,
    ) -> Result<(), Fault> {
        let wa = addr & !3;
        let sh = (addr & 3) * 8;
        let (val, mask) = match size {
            Size::B32 => (v, 0xFFFF_FFFFu32),
            Size::B16 => ((v & 0xFFFF) << sh, 0xFFFFu32 << sh),
            Size::B8 => ((v & 0xFF) << sh, 0xFFu32 << sh),
        };
        if wa < 0xE000_0080 {
            let port = (wa - 0xE000_0000) / 4;
            self.itm_stim_write(bus, (port, v, size), privileged);
            return Ok(());
        }
        // STIR is writable from unprivileged code when CCR.USERSETMPEND is set (B3.2.8).
        let user_stir = wa == 0xE000_EF00 && self.st.scb.ccr & 2 != 0;
        if !privileged && !user_stir {
            return Err(Fault::BusData(addr));
        }
        self.ppb_write_word(bus, wa, (val, mask));
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-008
    /// ITM stimulus port write: unprivileged writes allowed where ITM_TPR permits (C1.7.4);
    /// it reaches the bus with the ITM and the port enabled.
    fn itm_stim_write<B: Bus>(
        &mut self,
        bus: &mut B,
        (port, v, size): (u32, u32, Size),
        privileged: bool,
    ) {
        let allowed = privileged || self.st.itm.tpr & (1 << (port / 8)) == 0;
        let enabled = self.st.itm.tcr & 1 != 0 && self.st.itm.ter & (1 << port) != 0;
        if allowed && enabled {
            {
                self.drop_regions();
                &mut *bus
            }
            .itm_write(port as u8, v, size);
        }
    }

    // TRLC-LINKS: REQ-SIM-009
    fn unimpl_reg(&mut self, a: u32, write: bool) {
        let pc = self.cur;
        self.diag(
            pc,
            Some(a),
            format!(
                "unmodelled PPB register {} {a:#010x} (RAZ/WI)",
                if write { "write" } else { "read" }
            ),
        );
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-008
    fn icsr(&self) -> u32 {
        let s = &self.st;
        let mut v = s.ipsr as u32;
        if s.ipsr != 0 && self.ret_to_base() {
            v |= 1 << 11;
        }
        if let Some((n, _)) = self.best_pending() {
            v |= n << 12;
        }
        let flags = [
            (22, self.irq_pending()),
            (26, bit(&s.nvic.pending, SYSTICK)),
            (28, bit(&s.nvic.pending, PENDSV)),
            (31, bit(&s.nvic.pending, NMI)),
        ];
        for (b, on) in flags {
            v |= (on as u32) << b;
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-008
    /// RETTOBASE: no active exception besides the current one.
    fn ret_to_base(&self) -> bool {
        let a = &self.st.nvic.active;
        let others =
            a.iter().map(|w| w.count_ones()).sum::<u32>() - bit(a, self.st.ipsr as u32) as u32;
        others == 0
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-008
    /// ISRPENDING: an external interrupt is pending.
    fn irq_pending(&self) -> bool {
        let p = &self.st.nvic.pending;
        p.first().is_some_and(|&w| w & 0xFFFF_0000 != 0) || p.iter().skip(1).any(|&w| w != 0)
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-008
    fn shcsr(&self) -> u32 {
        let a = &self.st.nvic.active;
        let p = &self.st.nvic.pending;
        (bit(a, MEMMANAGE) as u32)
            | (bit(a, BUSFAULT) as u32) << 1
            | (bit(a, USAGEFAULT) as u32) << 3
            | (bit(a, SVCALL) as u32) << 7
            | (bit(a, DEBUGMON) as u32) << 8
            | (bit(a, PENDSV) as u32) << 10
            | (bit(a, SYSTICK) as u32) << 11
            | (bit(p, USAGEFAULT) as u32) << 12
            | (bit(p, MEMMANAGE) as u32) << 13
            | (bit(p, BUSFAULT) as u32) << 14
            | (bit(p, SVCALL) as u32) << 15
            | self.st.scb.shcsr_ena
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-008
    fn irq_word(&self, v: &[u32], base_irq: u32) -> u32 {
        // Bits for IRQ base_irq .. base_irq+31 (exception numbers +16) from an exception-number
        // indexed bitmap.
        let mut w = 0;
        for b in 0..32 {
            let irq = base_irq + b;
            if irq < self.cfg.nirq && bit(v, 16 + irq) {
                w |= 1 << b;
            }
        }
        w
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-008
    fn prio_word(&self, first_exc: u32) -> u32 {
        let mut w = 0;
        for k in 0..4 {
            let n = first_exc + k;
            if (n as usize) < self.st.nvic.prio.len() && self.prio_implemented(n) {
                w |= (self.st.nvic.prio[n as usize] as u32) << (8 * k);
            }
        }
        w
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-008
    fn prio_implemented(&self, n: u32) -> bool {
        match n {
            0..=3 => false,
            4..=6 => self.cfg.v7(),
            11 | 14 | 15 => true,
            12 => self.cfg.v7(),
            7..=10 | 13 => false,
            _ => n < 16 + self.cfg.nirq,
        }
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    fn ppb_read_word(&mut self, a: u32) -> u32 {
        match PPB_READS
            .iter()
            .find(|e| (e.0..=e.1).contains(&a) && self.gate(e.2))
        {
            Some(e) => (e.3)(self, a),
            None => {
                self.unimpl_reg(a, false);
                0
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    /// The feature a register depends on is implemented.
    fn gate(&self, g: Gate) -> bool {
        match g {
            Gate::Any => true,
            Gate::V7 => self.cfg.v7(),
            Gate::Dwt => self.has_dwt(),
            Gate::Systick => self.cfg.has_systick,
            Gate::Vtor => self.cfg.has_vtor,
            Gate::Mpu => self.cfg.mpu_regions > 0,
            Gate::Fpu => self.cfg.fpu,
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-043
    /// A DWT: always on Armv7-M, with comparators on Armv6-M.
    fn has_dwt(&self) -> bool {
        self.cfg.v7() || self.cfg.dwt_comps > 0
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-043
    /// DWT_COMPn / DWT_MASKn / DWT_FUNCTIONn of the implemented comparators.
    fn dwt_comp_read(&mut self, a: u32) -> u32 {
        let i = ((a - 0xE000_1020) / 16) as usize;
        let j = (((a - 0xE000_1020) % 16) / 4) as usize;
        if i >= self.cfg.dwt_comps as usize {
            return 0;
        }
        match j {
            2 => self.dwt_function_read(i),
            0 | 1 => self.st.dwt.cmp[i][j],
            _ => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-043
    /// FP_CTRL, FP_REMAP (Armv7-M) and the implemented comparators.
    fn fpb_read(&self, a: u32) -> u32 {
        let i = ((a - 0xE000_2000) / 4) as usize;
        let n = 2 + (self.cfg.fpb_code + self.cfg.fpb_lit) as usize;
        if i < n && (self.cfg.v7() || i != 1) {
            self.st.fpb[i]
        } else {
            0
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// SYST_CSR (COUNTFLAG clears on read) and SYST_CVR read current values.
    fn systick_read(&mut self, a: u32) -> u32 {
        self.systick_advance();
        self.recompute_timer_deadline();
        if a == 0xE000_E018 {
            return self.st.systick.cvr;
        }
        let v = self.st.systick.csr | ((self.st.systick.countflag as u32) << 16);
        self.st.systick.countflag = false;
        v
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-008
    /// NVIC_ISER/ICER word `k`: the enabled interrupts.
    fn enabled_word(&self, k: u32) -> u32 {
        let mut w = 0;
        for b in 0..32 {
            let irq = k * 32 + b;
            if irq < self.cfg.nirq && bit(&self.st.nvic.enabled, irq) {
                w |= 1 << b;
            }
        }
        w
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-043
    /// DHCSR with the status bits: S_REGRDY, S_HALT, S_SLEEP, S_LOCKUP.
    fn dhcsr_read(&self) -> u32 {
        let st = &self.st;
        let mut v = st.scb.dhcsr & 0xFFFF;
        v |= 1 << 16;
        if v & 2 != 0 {
            v |= 1 << 17;
        }
        if st.sleep != crate::cpu::Sleep::Awake {
            v |= 1 << 18;
        }
        if st.lockup {
            v |= 1 << 19;
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    fn rmw(old: u32, val: u32, mask: u32) -> u32 {
        (old & !mask) | (val & mask)
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    fn ppb_write_word<B: Bus>(&mut self, bus: &mut B, a: u32, (val, mask): (u32, u32)) {
        if a == 0xE000_ED0C {
            return self.aircr_write(bus, val);
        }
        let w = PpbW {
            a,
            val,
            mask,
            full: Self::rmw(self.ppb_peek(a), val, mask),
        };
        match PPB_WRITES
            .iter()
            .find(|e| (e.0..=e.1).contains(&a) && self.gate(e.2))
        {
            Some(e) => (e.3)(self, w),
            None => self.unimpl_reg(a, true),
        }
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-008
    /// AIRCR (with VECTKEY): PRIGROUP, SYSRESETREQ, VECTCLRACTIVE (debug use: clear all
    /// active state and IPSR), VECTRESET (local core reset).
    fn aircr_write<B: Bus>(&mut self, bus: &mut B, val: u32) {
        if val >> 16 != 0x05FA {
            return;
        }
        let v7 = self.cfg.v7();
        if v7 {
            self.st.scb.prigroup = ((val >> 8) & 7) as u8;
            self.attn = true;
        }
        if val & 4 != 0 {
            self.request_reset(bus);
        }
        if val & 2 != 0 {
            self.st.nvic.active.fill(0);
            self.st.ipsr = 0;
            self.update_sp_sel();
            self.attn = true;
        }
        if val & 1 != 0 && v7 {
            let pc = self.cur;
            self.diag(
                pc,
                Some(0xE000_ED0C),
                "AIRCR.VECTRESET: local core reset".into(),
            );
            self.reset(bus);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-043
    fn dwt_ctrl_write(&mut self, full: u32) {
        self.dwt_sync();
        self.st.dwt.ctrl = (self.st.dwt.ctrl & 0xF000_0000) | (full & 0x0FFF_FFFF);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-043
    /// DWT_COMPn, DWT_MASKn, DWT_FUNCTIONn of an implemented comparator.
    fn dwt_comp_write(&mut self, w: PpbW) {
        let i = ((w.a - 0xE000_1020) / 16) as usize;
        let j = (((w.a - 0xE000_1020) % 16) / 4) as usize;
        if i >= self.cfg.dwt_comps as usize || j >= 3 {
            return;
        }
        self.st.dwt.cmp[i][j] = match j {
            0 => w.full,
            1 => w.full & 0x1F,
            _ => (self.st.dwt.cmp[i][2] & (1 << 24)) | (w.full & self.dwt_function_mask(i)),
        };
        self.debug_units_changed();
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-043
    /// Writable DWT_FUNCTION bits: FUNCTION, EMITRANGE, CYCMATCH (comparator 0), DATAVMATCH
    /// (comparator 1), DATAVSIZE, DATAVADDR0/1; MATCHED is read-only.
    fn dwt_function_mask(&self, i: usize) -> u32 {
        let v7 = self.cfg.v7();
        let mut m = if v7 { 0x000F_FDAF } else { 0xF };
        if !v7 || i != 0 {
            m &= !0x80;
        }
        if !v7 || i != 1 {
            m &= !0x100;
        }
        m
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-043
    fn fpb_ctrl_write(&mut self, val: u32) {
        if val & 2 != 0 {
            self.st.fpb[0] = (self.st.fpb[0] & !1) | (val & 1);
            self.debug_units_changed();
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-043
    fn fpb_comp_write(&mut self, w: PpbW) {
        let i = ((w.a - 0xE000_2000) / 4) as usize;
        if i < 2 + (self.cfg.fpb_code + self.cfg.fpb_lit) as usize {
            self.st.fpb[i] = w.full & 0xDFFF_FFFD;
            self.debug_units_changed();
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// SYST_CSR, SYST_RVR, SYST_CVR (any write clears it and COUNTFLAG).
    fn systick_write(&mut self, w: PpbW) {
        self.systick_advance();
        match w.a {
            0xE000_E010 => {
                self.st.systick.csr = w.full & 7;
                self.st.systick.last = self.st.cycles;
            }
            0xE000_E014 => self.st.systick.rvr = w.full & 0xFF_FFFF,
            _ => {
                self.st.systick.cvr = 0;
                self.st.systick.countflag = false;
            }
        }
        self.recompute_timer_deadline();
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-008
    /// NVIC_ISER/ICER/ISPR/ICPR: set or clear enables or pending state of the written bits.
    fn nvic_bits_write(&mut self, w: PpbW) {
        let base = w.a & !0x7F;
        let k = (w.a - base) / 4;
        for b in (0..32).filter(|b| w.val >> b & 1 != 0) {
            let irq = k * 32 + b;
            if irq >= self.cfg.nirq {
                continue;
            }
            match base {
                0xE000_E100 => setbit(&mut self.st.nvic.enabled, irq, true),
                0xE000_E180 => setbit(&mut self.st.nvic.enabled, irq, false),
                0xE000_E200 => self.set_pending(16 + irq),
                _ => self.clear_pending(16 + irq),
            }
        }
        if base == 0xE000_E100 {
            self.attn = true;
        }
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-008
    fn ipr_write(&mut self, w: PpbW) {
        if !self.cfg.v7() && w.mask != 0xFFFF_FFFF {
            let pc = self.cur;
            self.diag(
                pc,
                Some(w.a),
                "Armv6-M NVIC_IPR sub-word write (UNPREDICTABLE)".into(),
            );
        }
        self.write_prio_word(16 + (w.a - 0xE000_E400), w.full);
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-008
    /// ICSR: NMIPENDSET, PENDSVSET/CLR, PENDSTSET/CLR.
    fn icsr_write(&mut self, val: u32) {
        if val >> 31 & 1 != 0 {
            self.set_pending(NMI);
        }
        for (set, clr, n) in [(28, 27, PENDSV), (26, 25, SYSTICK)] {
            if val >> set & 1 != 0 {
                self.set_pending(n);
            } else if val >> clr & 1 != 0 {
                self.clear_pending(n);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-008
    /// SHCSR: the active and pending bits written, and the fault enables.
    fn shcsr_write(&mut self, w: PpbW) {
        let act = [
            (0, MEMMANAGE),
            (1, BUSFAULT),
            (3, USAGEFAULT),
            (7, SVCALL),
            (8, DEBUGMON),
            (10, PENDSV),
            (11, SYSTICK),
        ];
        for (b, n) in act.into_iter().filter(|e| w.mask >> e.0 & 1 != 0) {
            setbit(&mut self.st.nvic.active, n, w.full >> b & 1 != 0);
        }
        let pend = [
            (12, USAGEFAULT),
            (13, MEMMANAGE),
            (14, BUSFAULT),
            (15, SVCALL),
        ];
        for (b, n) in pend.into_iter().filter(|e| w.mask >> e.0 & 1 != 0) {
            setbit(&mut self.st.nvic.pending, n, w.full >> b & 1 != 0);
        }
        self.st.scb.shcsr_ena = w.full & 0x7_0000;
        self.attn = true;
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
    fn mpu_ctrl_write(&mut self, full: u32) {
        self.st.mpu.ctrl = full & 7;
        self.update_slow_mem();
        self.forget_mpu_windows();
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
    fn mpu_rnr_write(&mut self, w: PpbW) {
        if (w.full & 0xFF) < self.cfg.mpu_regions as u32 {
            self.st.mpu.rnr = w.full & 0xFF;
        } else {
            let pc = self.cur;
            self.diag(
                pc,
                Some(w.a),
                "MPU_RNR beyond implemented regions (UNPREDICTABLE)".into(),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
    /// MPU_RBAR (and aliases): VALID selects the region first.
    fn mpu_rbar_write(&mut self, full: u32) {
        if full & 0x10 != 0 && (full & 0xF) < self.cfg.mpu_regions as u32 {
            self.st.mpu.rnr = full & 0xF;
        }
        let r = self.st.mpu.rnr as usize & 15;
        self.st.mpu.rbar[r] = full & !0x1F;
        self.forget_mpu_windows();
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
    fn mpu_rasr_write(&mut self, full: u32) {
        let r = self.st.mpu.rnr as usize & 15;
        self.st.mpu.rasr[r] = full & 0x173F_FF3F;
        self.forget_mpu_windows();
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-043
    /// DEMCR: MON_PEND pends the DebugMonitor exception.
    fn demcr_write(&mut self, full: u32) {
        self.st.scb.demcr = full
            & if self.cfg.v7() {
                0x010F_07F1
            } else {
                0x0100_0401
            };
        self.debug_units_changed();
        if full & (1 << 17) != 0 {
            self.set_pending(DEBUGMON);
        }
        self.attn = true;
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-008
    /// STIR: pends an implemented interrupt.
    fn stir_write(&mut self, val: u32) {
        let id = val & 0x1FF;
        if id < self.cfg.nirq {
            self.set_pending(16 + id);
        }
    }

    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    /// Current value of a PPB word without read side effects (for read-modify-write).
    fn ppb_peek(&self, a: u32) -> u32 {
        match PPB_PEEKS.iter().find(|e| (e.0..=e.1).contains(&a)) {
            Some(e) => (e.2)(self, a),
            None => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-008
    fn write_prio_word(&mut self, first_exc: u32, w: u32) {
        for k in 0..4 {
            let n = first_exc + k;
            if (n as usize) < self.st.nvic.prio.len() && self.prio_implemented(n) {
                self.st.nvic.prio[n as usize] = ((w >> (8 * k)) as u8) & self.prio_mask;
            }
        }
        self.attn = true;
    }

    // ------------------------------------------------------------------ MPU (PMSAv7, B3.5)

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
    /// The MPU's registers may have changed: no window is known any more.
    pub(crate) fn forget_mpu_windows(&mut self) {
        self.fetch_ok = (1, 0, false);
        self.data_ok = [(1, 0, false); 2];
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
    /// The aligned block around `addr`, of 1 MiB at most, in which every enabled region applies
    /// to all addresses or to none, and so has the same permissions throughout. Regions are
    /// aligned to their size, and so are their eight subregions.
    fn mpu_window(&self, addr: u32) -> (u32, u32) {
        // sizes less one
        let mut last = (1u32 << 20) - 1;
        for r in 0..self.cfg.mpu_regions as usize {
            let (rasr, rbar) = (self.st.mpu.rasr[r], self.st.mpu.rbar[r]);
            let size_f = (rasr >> 1) & 0x1F;
            if rasr & 1 == 0 || size_f < 4 {
                continue;
            }
            let size = u32::MAX >> (31 - size_f);
            let inside = (addr ^ rbar) & !size == 0;
            last = last.min(if inside && size >= 255 {
                size >> 3
            } else {
                size
            });
        }
        (addr & !last, addr | last)
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
    /// MPU permission check. Ok(Some(lo, hi)) when an enabled region (or the default map)
    /// grants access and the window [lo, hi] has the same permissions; Err on a violation.
    pub(crate) fn mpu_lookup(
        &self,
        addr: u32,
        (write, fetch): (bool, bool),
        privileged: bool,
    ) -> Result<Option<(u32, u32)>, ()> {
        let ctrl = self.st.mpu.ctrl;
        if ctrl & 1 == 0 {
            return Ok(None);
        }
        if self.mpu_default_map(addr) {
            return default_map(addr, fetch);
        }
        let Some(rasr) = self.mpu_hit(addr) else {
            return self.mpu_background(addr, (fetch, privileged));
        };
        let xn = fetch && rasr & (1 << 28) != 0;
        if !ap_allows((rasr >> 24) & 7, (write, privileged)) || xn {
            return Err(());
        }
        Ok(Some(self.mpu_window(addr)))
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
    /// No region holds `addr`: PRIVDEFENA lets privileged accesses use the default map;
    /// others fault.
    fn mpu_background(
        &self,
        addr: u32,
        (fetch, privileged): (bool, bool),
    ) -> Result<Option<(u32, u32)>, ()> {
        if privileged && self.st.mpu.ctrl & 4 != 0 {
            // the default map is the same within any 1 MiB below the PPB
            return default_map(addr, fetch).map(|_| Some(self.mpu_window(addr)));
        }
        Err(())
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
    /// PPB and (with HFNMIENA clear) priority < 0 use the default memory map (B3.5.1).
    fn mpu_default_map(&self, addr: u32) -> bool {
        let ppb = (0xE000_0000..0xE010_0000).contains(&addr);
        ppb || (self.st.mpu.ctrl & 2 == 0 && self.exec_prio() < 0)
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
    /// RASR of the highest numbered enabled region whose enabled subregion holds `addr`.
    fn mpu_hit(&self, addr: u32) -> Option<u32> {
        (0..self.cfg.mpu_regions as usize)
            .rev()
            .map(|r| (self.st.mpu.rasr[r], self.st.mpu.rbar[r]))
            .find(|&(rasr, rbar)| region_hits((rasr, rbar), addr))
            .map(|(rasr, _)| rasr)
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
    /// True if the MPU region holding `addr` is Strongly-ordered (TEX=0, C=0, B=0).
    pub(crate) fn mpu_region_so(&self, addr: u32) -> bool {
        for r in (0..self.cfg.mpu_regions as usize).rev() {
            let rasr = self.st.mpu.rasr[r];
            let size_f = (rasr >> 1) & 0x1F;
            if rasr & 1 == 0 || size_f < 4 {
                continue;
            }
            let size: u64 = 1u64 << (size_f + 1);
            let base = (self.st.mpu.rbar[r] as u64) & !(size - 1);
            if (addr as u64) >= base && (addr as u64) < base + size {
                return (rasr >> 16) & 0x3F == 0;
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Config;

    // TRLC-LINKS: REQ-SIM-005
    /// Whatever the regions, every address of a window that was granted is granted itself, for
    /// reads, writes and fetches, with and without privilege.
    #[test]
    fn an_mpu_window_has_the_same_permissions_throughout() {
        let mut x = 1u64;
        let mut rnd = |n: u32| {
            x = x.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            u32::try_from(x >> 33).unwrap() % n
        };
        let mut wide = 0;
        for _ in 0..400 {
            let mut c = Cpu::new(Config::cortex_m4f(53, 3));
            c.st.mpu.ctrl = 1 | rnd(2) << 2;
            for r in 0..4 {
                let size_f = 4 + rnd(16);
                let sub = rnd(256) & rnd(256);
                c.st.mpu.rbar[r] = 0x1000_0000 + rnd(1 << 11) * 0x400;
                c.st.mpu.rasr[r] = rnd(7) << 24
                    | (rnd(4) / 3) << 28
                    | sub << 8
                    | size_f << 1
                    | u32::from(rnd(4) > 0);
            }
            for _ in 0..60 {
                let addr = 0x1000_0000 + rnd(1 << 21);
                let how = ((rnd(2) == 1, false), rnd(2) == 1);
                let how = if rnd(3) == 0 {
                    ((false, true), how.1)
                } else {
                    how
                };
                let Ok(Some((lo, hi))) = c.mpu_lookup(addr, how.0, how.1) else {
                    continue;
                };
                assert!(lo <= addr && addr <= hi && hi - lo >= 31);
                wide += u32::from(hi - lo > 31);
                for a in [lo, hi, lo + rnd(hi - lo + 1)] {
                    assert!(c.mpu_lookup(a, how.0, how.1).is_ok(), "{addr:#x} {a:#x}");
                }
            }
        }
        assert!(wide > 1000);
    }
}
