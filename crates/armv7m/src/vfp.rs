// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! FPv4-SP instruction execution (Armv7-M ARM A7.7.2xx), using the bit-exact arithmetic in
//! `fpu.rs`. Every instruction starts with ExecuteFPCheck (CPACR, lazy preservation, FP
//! context creation). Cycle counts per Cortex-M4 TRM table 7-1.

use crate::bus::{Bus, Size};
use crate::cpu::{Cpu, Fault};
use crate::decode::{Op, VOp, VUn};
use crate::fpu::Fp;

// TRLC-LINKS: REQ-SIM-003
#[inline]
fn neg(x: u32) -> u32 {
    x ^ 0x8000_0000
}

// TRLC-LINKS: REQ-SIM-003
/// `neg(x)` when `c`.
#[inline]
fn neg_if(x: u32, c: bool) -> u32 {
    if c {
        neg(x)
    } else {
        x
    }
}

/// Multiply-accumulate forms: (op, fused, negate the accumulator, negate the product).
const ACCUMULATE: [(VOp, bool, bool, bool); 8] = [
    (VOp::Mla, false, false, false),
    (VOp::Mls, false, false, true),
    (VOp::Nmla, false, true, true),
    (VOp::Nmls, false, true, false),
    (VOp::Fma, true, false, false),
    (VOp::Fms, true, false, true),
    (VOp::Fnma, true, true, true),
    (VOp::Fnms, true, true, false),
];

// TRLC-LINKS: REQ-SIM-003
/// The result of a three-register data-processing op on (Sd, Sn, Sm).
fn v3_result(fp: &mut Fp, op: VOp, (sd, sn, sm): (u32, u32, u32)) -> u32 {
    match op {
        VOp::Mul => fp.mul(sn, sm),
        VOp::Nmul => neg(fp.mul(sn, sm)),
        VOp::Add => fp.add(sn, sm, false),
        VOp::Sub => fp.add(sn, sm, true),
        VOp::Div => fp.div(sn, sm),
        _ => accumulate(fp, op, (sd, sn, sm)),
    }
}

// TRLC-LINKS: REQ-SIM-003
/// VMLA/VMLS/VNMLA/VNMLS (product rounded, then the sum) and VFMA/VFMS/VFNMA/VFNMS (fused).
fn accumulate(fp: &mut Fp, op: VOp, (sd, sn, sm): (u32, u32, u32)) -> u32 {
    let &(_, fused, neg_d, neg_p) = ACCUMULATE
        .iter()
        .find(|a| a.0 == op)
        .expect("an accumulate op");
    let d = neg_if(sd, neg_d);
    if fused {
        return fp.mul_add(d, neg_if(sn, neg_p), sm);
    }
    let p = fp.mul(sn, sm);
    fp.add(d, neg_if(p, neg_p), false)
}

// TRLC-LINKS: REQ-SIM-010
/// Cycles of a three-register op (Cortex-M4 TRM table 7-1).
fn v3_cycles(op: VOp) -> u64 {
    match op {
        VOp::Div => 14,
        VOp::Mul | VOp::Nmul | VOp::Add | VOp::Sub => 1,
        _ => 3,
    }
}

// TRLC-LINKS: REQ-SIM-003
/// VCVT between floating point and fixed point in place on `x` (16- or 32-bit fixed).
fn cvt_fx(fp: &mut Fp, x: u32, (to_fixed, unsigned, size16, fbits): (bool, bool, bool, u8)) -> u32 {
    let bits = if size16 { 16 } else { 32 };
    if !to_fixed {
        return fp.from_fixed(x, (bits, fbits as u32), (unsigned, true));
    }
    let r = fp.to_fixed(x, (bits, fbits as u32), (unsigned, true));
    if size16 && !unsigned {
        r as u16 as i16 as i32 as u32
    } else {
        r
    }
}

impl Cpu {
    // TRLC-LINKS: REQ-SIM-003
    pub(crate) fn exec_fp<B: Bus>(&mut self, bus: &mut B, op: Op) -> Result<(), Fault> {
        self.fp_check(bus)?;
        let mut fp = Fp::new(self.st.fpscr);
        match op {
            Op::V3 { op, d, n, m } => self.fp_v3(&mut fp, op, [d, n, m]),
            Op::V2 { op, d, m } => self.fp_v2(&mut fp, op, (d, m)),
            Op::VCmp { d, m, e, zero } => self.fp_cmp(&mut fp, (d, m), (e, zero)),
            Op::VCvtFI { .. } | Op::VCvtIF { .. } | Op::VCvtFx { .. } | Op::VCvtH { .. } => {
                self.fp_convert(&mut fp, op)
            }
            Op::Vldr { .. } => self.fp_vldr(bus, op)?,
            Op::Vlsm { .. } => self.fp_vlsm(bus, op)?,
            _ => self.fp_move(op),
        }
        self.st.fpscr |= fp.flags;
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-003, REQ-SIM-010
    fn fp_v3(&mut self, fp: &mut Fp, op: VOp, [d, n, m]: [u8; 3]) {
        let [sd, sn, sm] = [d, n, m].map(|r| self.st.s[r as usize]);
        let r = v3_result(fp, op, (sd, sn, sm));
        self.st.cycles += v3_cycles(op);
        self.st.s[d as usize] = r;
    }

    // TRLC-LINKS: REQ-SIM-003, REQ-SIM-010
    fn fp_v2(&mut self, fp: &mut Fp, op: VUn, (d, m): (u8, u8)) {
        let sm = self.st.s[m as usize];
        let r = match op {
            VUn::Mov => sm,
            VUn::Abs => sm & 0x7FFF_FFFF,
            VUn::Neg => neg(sm),
            VUn::Sqrt => fp.sqrt(sm),
        };
        self.st.cycles += if op == VUn::Sqrt { 14 } else { 1 };
        self.st.s[d as usize] = r;
    }

    // TRLC-LINKS: REQ-SIM-003
    /// VCMP/VCMPE of Sd with Sm (or zero): FPSCR.NZCV.
    fn fp_cmp(&mut self, fp: &mut Fp, (d, m): (u8, u8), (e, zero): (bool, bool)) {
        self.st.cycles += 1;
        let b = if zero { 0 } else { self.st.s[m as usize] };
        let nzcv = fp.compare(self.st.s[d as usize], b, e);
        self.st.fpscr = (self.st.fpscr & 0x0FFF_FFFF) | (nzcv << 28);
    }

    // TRLC-LINKS: REQ-SIM-003
    /// The VCVT forms (one cycle each).
    fn fp_convert(&mut self, fp: &mut Fp, op: Op) {
        self.st.cycles += 1;
        let s = &mut self.st.s;
        match op {
            Op::VCvtFI { d, m, signed, rz } => {
                s[d as usize] = fp.to_fixed(s[m as usize], (32, 0), (!signed, rz));
            }
            Op::VCvtIF { d, m, signed } => {
                s[d as usize] = fp.from_fixed(s[m as usize], (32, 0), (!signed, false));
            }
            Op::VCvtFx {
                d,
                to_fixed,
                unsigned,
                size16,
                fbits,
            } => s[d as usize] = cvt_fx(fp, s[d as usize], (to_fixed, unsigned, size16, fbits)),
            Op::VCvtH { d, m, to_half, top } => self.fp_cvt_half(fp, (d, m), (to_half, top)),
            _ => unreachable!("not a VCVT: {op:?}"),
        }
    }

    // TRLC-LINKS: REQ-SIM-003
    /// VCVTB/VCVTT: between Sm and the bottom (or `top`) half of Sd, or the reverse.
    fn fp_cvt_half(&mut self, fp: &mut Fp, (d, m): (u8, u8), (to_half, top): (bool, bool)) {
        let lowbit = if top { 16 } else { 0 };
        if to_half {
            let h = fp.single_to_half(self.st.s[m as usize]);
            let old = self.st.s[d as usize];
            self.st.s[d as usize] = (old & !(0xFFFF << lowbit)) | (h << lowbit);
        } else {
            let h = (self.st.s[m as usize] >> lowbit) & 0xFFFF;
            self.st.s[d as usize] = fp.half_to_single(h);
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Moves between core and FP registers and the FPSCR.
    fn fp_move(&mut self, op: Op) {
        match op {
            Op::VMovI { d, imm } => {
                self.st.cycles += 1;
                self.st.s[d as usize] = imm;
            }
            Op::VMovRS { rt, n, to_core } => {
                self.st.cycles += 2;
                self.mov_core_s((rt, n), to_core);
            }
            Op::VMovRRS {
                rt,
                rt2,
                m,
                to_core,
            } => {
                self.st.cycles += 2;
                let m2 = ((m as usize + 1) & 31) as u8;
                self.mov_core_s((rt, m), to_core);
                self.mov_core_s((rt2, m2), to_core);
            }
            Op::VMovScalar { rt, s, to_core } => {
                self.st.cycles += 1;
                self.mov_core_s((rt, s), to_core);
            }
            Op::Vmrs { rt } => self.vmrs(rt),
            Op::Vmsr { rt } => {
                self.st.cycles += 1;
                self.st.fpscr = self.st.r[rt as usize] & 0xF7C0_009F;
            }
            _ => unreachable!("not an FP op: {op:?}"),
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Copy between core register Rt and Sn (to the core if `to_core`).
    fn mov_core_s(&mut self, (rt, n): (u8, u8), to_core: bool) {
        if to_core {
            self.st.r[rt as usize] = self.st.s[n as usize];
        } else {
            self.st.s[n as usize] = self.st.r[rt as usize];
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// VMRS: FPSCR to Rt, or its NZCV to the APSR flags for Rt = 15.
    fn vmrs(&mut self, rt: u8) {
        self.st.cycles += 1;
        let v = self.st.fpscr;
        if rt != 15 {
            self.st.r[rt as usize] = v;
            return;
        }
        self.st.n = v >> 31 != 0;
        self.st.z = v >> 30 & 1 != 0;
        self.st.c = v >> 29 & 1 != 0;
        self.st.v = v >> 28 & 1 != 0;
    }

    // TRLC-LINKS: REQ-SIM-001
    /// The base of an FP load/store: Rn, or the word-aligned PC for Rn = 15.
    fn fp_base(&self, rn: u8) -> u32 {
        if rn == 15 {
            self.st.r[15] & !3
        } else {
            self.st.r[rn as usize]
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// VLDR/VSTR of one or two words.
    fn fp_vldr<B: Bus>(&mut self, bus: &mut B, op: Op) -> Result<(), Fault> {
        let Op::Vldr {
            load,
            d,
            words,
            rn,
            imm,
        } = op
        else {
            unreachable!("not VLDR/VSTR: {op:?}")
        };
        let addr = self.fp_base(rn).wrapping_add(imm as u32);
        let p = self.privileged();
        self.st.cycles += 1 + words as u64;
        if addr & 3 != 0 {
            return Err(Fault::Unaligned);
        }
        if !load {
            let v = self.st.s[d as usize];
            self.write(bus, (addr, Size::B32, v), p)?;
            if words == 2 {
                let v = self.st.s[d as usize + 1];
                self.write(bus, (addr.wrapping_add(4), Size::B32, v), p)?;
            }
            return Ok(());
        }
        let a = self.read(bus, (addr, Size::B32), p)?;
        let b = if words == 2 {
            self.read(bus, (addr.wrapping_add(4), Size::B32), p)?
        } else {
            0
        };
        self.st.s[d as usize] = a;
        if words == 2 {
            self.st.s[d as usize + 1] = b;
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// VLDM/VSTM/VPUSH/VPOP.
    fn fp_vlsm<B: Bus>(&mut self, bus: &mut B, op: Op) -> Result<(), Fault> {
        let Op::Vlsm {
            load,
            db,
            wback,
            rn,
            d,
            words,
            wb_bytes,
        } = op
        else {
            unreachable!("not VLDM/VSTM: {op:?}")
        };
        // More than 32 registers is UNPREDICTABLE (reported at decode); transfer 32.
        let words = words.min(32);
        let base = self.fp_base(rn);
        let start = if db {
            base.wrapping_sub(wb_bytes as u32)
        } else {
            base
        };
        let p = self.privileged();
        self.st.cycles += 1 + words as u64;
        if start & 3 != 0 {
            return Err(Fault::Unaligned);
        }
        self.fp_transfer(bus, (load, start, p), (d, words))?;
        if wback {
            let nb = if db {
                base.wrapping_sub(wb_bytes as u32)
            } else {
                base.wrapping_add(wb_bytes as u32)
            };
            self.st.r[rn as usize] = if rn == 13 { nb & !3 } else { nb };
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Transfer `words` registers from Sd on (wrapping at S31) to or from memory at `start`.
    fn fp_transfer<B: Bus>(
        &mut self,
        bus: &mut B,
        (load, start, p): (bool, u32, bool),
        (d, words): (u8, u8),
    ) -> Result<(), Fault> {
        if load {
            self.fp_load_regs(bus, (start, p), (d, words))
        } else {
            self.fp_store_regs(bus, (start, p), (d, words))
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Load `words` registers from Sd on: the registers are written only once every read has
    /// succeeded.
    fn fp_load_regs<B: Bus>(
        &mut self,
        bus: &mut B,
        (start, p): (u32, bool),
        (d, words): (u8, u8),
    ) -> Result<(), Fault> {
        let mut vals = [0u32; 32];
        for (i, v) in vals.iter_mut().enumerate().take(words as usize) {
            *v = self.read(bus, (start.wrapping_add(4 * i as u32), Size::B32), p)?;
        }
        for (i, &v) in vals.iter().enumerate().take(words as usize) {
            self.st.s[(d as usize + i) & 31] = v;
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Store `words` registers from Sd on.
    fn fp_store_regs<B: Bus>(
        &mut self,
        bus: &mut B,
        (start, p): (u32, bool),
        (d, words): (u8, u8),
    ) -> Result<(), Fault> {
        for i in 0..words as usize {
            let v = self.st.s[(d as usize + i) & 31];
            self.write(bus, (start.wrapping_add(4 * i as u32), Size::B32, v), p)?;
        }
        Ok(())
    }
}
