// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Integer instruction execution, one arm per decoded [`Op`], following the Operation
//! pseudocode of Armv7-M ARM A7.7 (and B5.2 for the system instructions). Cycle counts per
//! Cortex-M4 TRM tables 3-1/3-2 (Cortex-M0 TRM table 3-1 with `Timing::M0`).

use crate::alu::{add_with_carry, shift_c, signed_sat_q, unsigned_sat_q};
use crate::bus::{Bus, Kind, Size};
use crate::config::Timing;
use crate::cpu::{Cpu, Fault, Sleep};
use crate::decode::*;
use crate::exc::*;

// TRLC-LINKS: REQ-SIM-001
#[inline]
fn lo16(x: u32) -> i32 {
    x as u16 as i16 as i32
}
// TRLC-LINKS: REQ-SIM-001
#[inline]
fn hi16(x: u32) -> i32 {
    (x >> 16) as u16 as i16 as i32
}

// TRLC-LINKS: REQ-SIM-010
/// Whether an access with base and index registers `(rn, rm)` uses register `r` for addressing.
#[inline(always)]
fn uses_reg((rn, rm): (u8, Option<u8>), r: u8) -> bool {
    rn == r || rm == Some(r)
}

// TRLC-LINKS: REQ-SIM-001
/// Access size of a single load/store kind.
#[inline(always)]
fn ls_size(k: Lk) -> Size {
    match k {
        Lk::Ldr | Lk::Str => Size::B32,
        Lk::Ldrh | Lk::Ldrsh | Lk::Strh => Size::B16,
        _ => Size::B8,
    }
}

// TRLC-LINKS: REQ-SIM-001
/// Access size of an exclusive load/store of `size` bytes.
#[inline(always)]
fn excl_size(size: u8) -> Size {
    match size {
        1 => Size::B8,
        2 => Size::B16,
        _ => Size::B32,
    }
}

// TRLC-LINKS: REQ-SIM-001
/// Lane `i` of `x` for a parallel operation on `bits`-bit lanes, sign- or zero-extended.
#[inline]
fn par_lane(x: u32, i: u32, (bits, signed): (u32, bool)) -> i64 {
    let v = (x >> (bits * i)) & ((1u32 << bits) - 1);
    if signed {
        ((v << (32 - bits)) as i32 >> (32 - bits)) as i64
    } else {
        v as i64
    }
}

// TRLC-LINKS: REQ-SIM-001
/// For result lane `i`: the lane of the second operand it uses and whether it adds
/// (A7.7 pseudocode; ASX/SAX exchange the halves of the second operand).
#[inline]
fn par_lanes(op: ParOp, i: u32) -> (u32, bool) {
    match op {
        ParOp::Add16 | ParOp::Add8 => (i, true),
        ParOp::Sub16 | ParOp::Sub8 => (i, false),
        ParOp::Asx => (1 - i, i == 1),
        ParOp::Sax => (1 - i, i == 0),
    }
}

// TRLC-LINKS: REQ-SIM-001
/// Lane value and GE bit of a parallel operation's exact lane result `r` for kind `k`.
#[inline]
fn par_result(k: ParK, r: i64, (bits, add): (u32, bool)) -> (u32, bool) {
    match k {
        ParK::S => (r as u32, r >= 0),
        ParK::U => (r as u32, if add { r >= 1 << bits } else { r >= 0 }),
        ParK::Q => (signed_sat_q(r, bits).0, false),
        ParK::Uq => (unsigned_sat_q(r, bits).0, false),
        ParK::Sh | ParK::Uh => ((r >> 1) as u32, false),
    }
}

/// A single load or store: address and size, privilege, base write-back (register, value)
/// and the addressing registers (for the pipelining rule).
#[derive(Clone, Copy)]
struct LsAccess {
    at: (u32, Size),
    p: bool,
    wb: Option<(u8, u32)>,
    regs: (u8, Option<u8>),
}

impl Cpu {
    // TRLC-LINKS: REQ-SIM-001
    #[inline(always)]
    fn r(&self, n: u8) -> u32 {
        self.st.r[n as usize]
    }
    // TRLC-LINKS: REQ-SIM-001
    #[inline(always)]
    fn w(&mut self, n: u8, v: u32) {
        if n == 13 {
            if v & 3 != 0 {
                self.sp_unaligned(v);
            }
            self.st.r[13] = v & !3;
        } else {
            self.st.r[n as usize] = v;
        }
    }
    // TRLC-LINKS: REQ-SIM-001
    #[cold]
    fn sp_unaligned(&mut self, v: u32) {
        // SP<1:0> are SBZP: a non-zero write is UNPREDICTABLE; reads return zero (A5.1.3,
        // B1.4.1), so the core keeps them zero.
        self.diag(
            self.cur,
            Some(v),
            "SP written with bits[1:0] != 0 (UNPREDICTABLE)".into(),
        );
    }
    // TRLC-LINKS: REQ-SIM-001
    #[inline(always)]
    fn setflags(&self, s: S) -> bool {
        match s {
            S::No => false,
            S::Yes => true,
            S::NotIt => !self.in_it(),
        }
    }
    // TRLC-LINKS: REQ-SIM-001
    #[inline(always)]
    fn nz(&mut self, v: u32) {
        self.st.n = v >> 31 != 0;
        self.st.z = v == 0;
    }
    // TRLC-LINKS: REQ-SIM-001
    #[inline]
    fn m0(&self) -> bool {
        self.cfg.timing == Timing::M0
    }

    // TRLC-LINKS: REQ-SIM-001
    /// BranchWritePC (A2.3.1).
    #[inline]
    fn branch(&mut self, target: u32) {
        let t = target & !1;
        if self.poll.on && t <= self.cur {
            self.poll_branch(t);
        }
        self.next = t;
        self.st.cycles += self.branch_penalty(t);
    }

    // TRLC-LINKS: REQ-SIM-001
    /// BXWritePC / LoadWritePC: interworking branch with exception return in Handler mode.
    #[inline]
    pub(crate) fn bx_write(&mut self, v: u32) {
        if self.handler_mode() && v >> 28 == 0xF {
            self.exc_return_req = Some(v);
            return;
        }
        self.st.t = v & 1 != 0;
        if !self.st.t {
            self.attn = true;
        }
        self.branch(v);
    }

    // TRLC-LINKS: REQ-SIM-001
    /// ALUWritePC (A2.3.1): BranchWritePC in M profile.
    #[inline]
    fn alu_write_pc(&mut self, v: u32) {
        self.branch(v);
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Load/store cycles (Cortex-M4 TRM 3.3.2): a load is 2 cycles, or 1 when it pipelines
    /// with a preceding load/store whose loaded register it does not use for addressing;
    /// a store with an immediate offset is 1 cycle. `prev`: the destination + 1 of the
    /// preceding pipelinable load (0: none); `regs`: base and index register (None: immediate
    /// offset); `load_rt`: the loaded register, None for a store.
    #[inline]
    fn ls_cost(&mut self, prev: u8, regs: (u8, Option<u8>), load_rt: Option<u8>) {
        if self.m0() {
            self.st.cycles += 2;
            return;
        }
        let pipelined = prev != 0 && !uses_reg(regs, prev - 1);
        match load_rt {
            Some(rt) => {
                self.st.cycles += 2 - pipelined as u64;
                self.st.pipe = rt + 1;
            }
            None => self.st.cycles += 2 - (pipelined || regs.1.is_none()) as u64,
        }
    }

    /// Execute one decoded instruction whose condition passed.
    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010, REQ-SIM-006
    #[inline(always)]
    pub(crate) fn execute<B: Bus>(&mut self, bus: &mut B, op: Op) -> Result<(), Fault> {
        let prev_pipe = self.st.pipe;
        self.st.pipe = 0;
        // the most frequent instructions first, the rest by group
        match op {
            Op::DpI { .. } => self.x_dp_i(op),
            Op::DpR { .. } => self.x_dp_r(op),
            Op::B { .. } => self.x_b(op),
            Op::It { .. } => self.x_it(op),
            Op::Ls { .. } => return self.x_ls(bus, op, prev_pipe),
            _ => return self.exec_group(bus, op, prev_pipe),
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Instructions by group: branches, memory, system, then data processing and FP.
    #[inline(always)]
    fn exec_group<B: Bus>(&mut self, bus: &mut B, op: Op, prev_pipe: u8) -> Result<(), Fault> {
        match op {
            Op::B { .. }
            | Op::Bl { .. }
            | Op::Bx { .. }
            | Op::Blx { .. }
            | Op::Cbz { .. }
            | Op::Tb { .. } => self.exec_branch(bus, op),
            Op::Ls { .. }
            | Op::Ld2 { .. }
            | Op::Ldrex { .. }
            | Op::Strex { .. }
            | Op::Clrex
            | Op::Lsm { .. } => self.exec_mem(bus, op, prev_pipe),
            Op::Mrs { .. }
            | Op::Msr { .. }
            | Op::Cps { .. }
            | Op::Svc { .. }
            | Op::Bkpt { .. }
            | Op::It { .. }
            | Op::Hint(_)
            | Op::Barrier(_)
            | Op::Nop
            | Op::Undef
            | Op::Nocp
            | Op::FpUndef => self.exec_sys(bus, op),
            _ => self.exec_data(bus, op),
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Data processing (with and without multiplication) and the FP instructions.
    #[inline(always)]
    fn exec_data<B: Bus>(&mut self, bus: &mut B, op: Op) -> Result<(), Fault> {
        match op {
            Op::DpI { .. }
            | Op::DpR { .. }
            | Op::ShR { .. }
            | Op::Adr { .. }
            | Op::Movw { .. }
            | Op::Movt { .. }
            | Op::Bfx { .. }
            | Op::Bfi { .. }
            | Op::Ext { .. }
            | Op::Par { .. }
            | Op::Q { .. }
            | Op::Rev { .. }
            | Op::Clz { .. }
            | Op::Sel { .. }
            | Op::Pkh { .. } => {
                self.exec_alu(op);
                Ok(())
            }
            Op::Mul { .. }
            | Op::Mla { .. }
            | Op::MulL { .. }
            | Op::Div { .. }
            | Op::Smlaxy { .. }
            | Op::Smlaw { .. }
            | Op::Smlad { .. }
            | Op::Smmla { .. }
            | Op::Usada8 { .. }
            | Op::Smlalxy { .. }
            | Op::Smlald { .. }
            | Op::Sat { .. }
            | Op::Sat16 { .. } => self.exec_mul(op),
            fp => self.exec_fp(bus, fp),
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Data processing without multiplication: moves and ALU operations, bit fields,
    /// extends, parallel and saturating arithmetic, byte reversal and selection.
    #[inline(always)]
    fn exec_alu(&mut self, op: Op) {
        match op {
            Op::DpI { .. }
            | Op::DpR { .. }
            | Op::ShR { .. }
            | Op::Adr { .. }
            | Op::Movw { .. }
            | Op::Movt { .. } => self.exec_move(op),
            Op::Bfx { .. } | Op::Bfi { .. } | Op::Ext { .. } | Op::Par { .. } | Op::Q { .. } => {
                self.exec_bits(op)
            }
            _ => self.exec_bytes(op),
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Data processing with immediate or shifted register, register-shifted shifts, ADR,
    /// MOVW, MOVT.
    #[inline(always)]
    fn exec_move(&mut self, op: Op) {
        match op {
            Op::DpI { .. } => self.x_dp_i(op),
            Op::DpR { .. } => self.x_dp_r(op),
            Op::ShR { .. } => self.x_sh_r(op),
            Op::Adr { .. } => self.x_adr(op),
            Op::Movw { .. } => self.x_movw(op),
            _ => self.x_movt(op),
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Bit field extract and insert, extends, parallel add/subtract, saturating add/subtract.
    #[inline(always)]
    fn exec_bits(&mut self, op: Op) {
        match op {
            Op::Bfx { .. } => self.x_bfx(op),
            Op::Bfi { .. } => self.x_bfi(op),
            Op::Ext { .. } => self.x_ext(op),
            Op::Par { .. } => self.x_par(op),
            _ => self.x_q(op),
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Byte reversal, count leading zeros, select by GE flags, pack halfwords.
    #[inline(always)]
    fn exec_bytes(&mut self, op: Op) {
        match op {
            Op::Rev { .. } => self.x_rev(op),
            Op::Clz { .. } => self.x_clz(op),
            Op::Sel { .. } => self.x_sel(op),
            _ => self.x_pkh(op),
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Multiply, multiply-accumulate, divide and saturate.
    #[inline(always)]
    fn exec_mul(&mut self, op: Op) -> Result<(), Fault> {
        match op {
            Op::Div { .. } => return self.x_div(op),
            Op::Mul { .. }
            | Op::Mla { .. }
            | Op::MulL { .. }
            | Op::Smlaxy { .. }
            | Op::Smlaw { .. }
            | Op::Smlad { .. } => self.exec_mul32(op),
            _ => self.exec_mul_dsp(op),
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// MUL, MLA/MLS, the long multiplies, SMLA<x><y>, SMLAW<y>, SMLAD/SMLSD.
    #[inline(always)]
    fn exec_mul32(&mut self, op: Op) {
        match op {
            Op::Mul { .. } => self.x_mul(op),
            Op::Mla { .. } => self.x_mla(op),
            Op::MulL { .. } => self.x_mul_l(op),
            Op::Smlaxy { .. } => self.x_smlaxy(op),
            Op::Smlaw { .. } => self.x_smlaw(op),
            _ => self.x_smlad(op),
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// SMMLA/SMMLS, USADA8, SMLAL<x><y>, SMLALD/SMLSLD, SSAT/USAT, SSAT16/USAT16.
    #[inline(always)]
    fn exec_mul_dsp(&mut self, op: Op) {
        match op {
            Op::Smmla { .. } => self.x_smmla(op),
            Op::Usada8 { .. } => self.x_usada8(op),
            Op::Smlalxy { .. } => self.x_smlalxy(op),
            Op::Smlald { .. } => self.x_smlald(op),
            Op::Sat { .. } => self.x_sat(op),
            _ => self.x_sat16(op),
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Branches: B, BL, BX, BLX, CBZ/CBNZ, TBB/TBH.
    #[inline(always)]
    fn exec_branch<B: Bus>(&mut self, bus: &mut B, op: Op) -> Result<(), Fault> {
        match op {
            Op::Tb { .. } => return self.x_tb(bus, op),
            Op::B { .. } => self.x_b(op),
            Op::Bl { .. } => self.x_bl(op),
            Op::Bx { .. } => self.x_bx(op),
            Op::Blx { .. } => self.x_blx(op),
            _ => self.x_cbz(op),
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Loads and stores: single, dual, exclusive, multiple.
    #[inline(always)]
    fn exec_mem<B: Bus>(&mut self, bus: &mut B, op: Op, prev_pipe: u8) -> Result<(), Fault> {
        match op {
            Op::Ls { .. } => self.x_ls(bus, op, prev_pipe),
            Op::Ld2 { .. } => self.x_ld2(bus, op),
            Op::Ldrex { .. } => self.x_ldrex(bus, op, prev_pipe),
            Op::Strex { .. } => self.x_strex(bus, op, prev_pipe),
            Op::Lsm { .. } => self.lsm(bus, op),
            _ => {
                self.x_clrex();
                Ok(())
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010, REQ-SIM-006
    /// System instructions: special registers, CPS, SVC, BKPT, IT, hints, barriers, NOP and
    /// the UNDEFINED encodings.
    #[inline(always)]
    fn exec_sys<B: Bus>(&mut self, bus: &mut B, op: Op) -> Result<(), Fault> {
        match op {
            Op::Svc { .. } => return self.x_svc(bus),
            Op::Bkpt { .. } => return self.x_bkpt(),
            Op::Undef | Op::Nocp | Op::FpUndef => return self.x_undef(bus, op),
            Op::Hint(_) => self.x_hint(bus, op),
            _ => self.exec_state(op),
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// MRS, MSR, CPS, IT, barriers, NOP.
    #[inline(always)]
    fn exec_state(&mut self, op: Op) {
        match op {
            Op::Mrs { .. } => self.x_mrs(op),
            Op::Msr { .. } => self.x_msr(op),
            Op::Cps { .. } => self.x_cps(op),
            Op::It { .. } => self.x_it(op),
            Op::Barrier(_) => self.x_barrier(op),
            _ => self.x_nop(),
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Data processing with a modified immediate (A7.7, "(immediate)" forms); `c` selects the
    /// shifter carry: 0 keeps C, 1 clears it, 2 sets it.
    #[inline(always)]
    fn x_dp_i(&mut self, op: Op) {
        let Op::DpI {
            op,
            s,
            rd,
            rn,
            imm,
            c,
        } = op
        else {
            unreachable!()
        };
        self.st.cycles += 1;
        let carry = match c {
            0 => self.st.c,
            1 => false,
            _ => true,
        };
        let a = self.r(rn);
        self.dp(op, (self.setflags(s), rd), (a, imm, carry));
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Data processing with a shifted register (A7.7, "(register)" forms).
    #[inline(always)]
    fn x_dp_r(&mut self, op: Op) {
        let Op::DpR {
            op,
            s,
            rd,
            rn,
            rm,
            sh,
            amt,
        } = op
        else {
            unreachable!()
        };
        self.st.cycles += 1;
        let (b, carry) = shift_c(self.r(rm), (sh, amt as u32), self.st.c);
        let a = self.r(rn);
        self.dp(op, (self.setflags(s), rd), (a, b, carry));
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_sh_r(&mut self, op: Op) {
        let Op::ShR { s, rd, rn, rm, sh } = op else {
            unreachable!()
        };
        self.st.cycles += 1;
        let amt = self.r(rm) & 0xFF;
        let (v, c) = shift_c(self.r(rn), (sh, amt), self.st.c);
        self.w(rd, v);
        if self.setflags(s) {
            self.nz(v);
            self.st.c = c;
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_adr(&mut self, op: Op) {
        let Op::Adr { rd, imm } = op else {
            unreachable!()
        };
        self.st.cycles += 1;
        let v = (self.st.r[15] & !3).wrapping_add(imm as u32);
        self.w(rd, v);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_movw(&mut self, op: Op) {
        let Op::Movw { rd, imm } = op else {
            unreachable!()
        };
        self.st.cycles += 1;
        self.w(rd, imm as u32);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_movt(&mut self, op: Op) {
        let Op::Movt { rd, imm } = op else {
            unreachable!()
        };
        self.st.cycles += 1;
        let v = (self.r(rd) & 0xFFFF) | ((imm as u32) << 16);
        self.w(rd, v);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_mul(&mut self, op: Op) {
        let Op::Mul { s, rd, rn, rm } = op else {
            unreachable!()
        };
        self.st.cycles += if self.m0() {
            self.cfg.mul_cycles as u64
        } else {
            1
        };
        let v = self.r(rn).wrapping_mul(self.r(rm));
        self.w(rd, v);
        if self.setflags(s) {
            self.nz(v);
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_mla(&mut self, op: Op) {
        let Op::Mla {
            rd,
            rn,
            rm,
            ra,
            sub,
        } = op
        else {
            unreachable!()
        };
        self.st.cycles += 2;
        let p = self.r(rn).wrapping_mul(self.r(rm));
        let v = if sub {
            self.r(ra).wrapping_sub(p)
        } else {
            self.r(ra).wrapping_add(p)
        };
        self.w(rd, v);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_mul_l(&mut self, op: Op) {
        let Op::MulL { op, lo, hi, rn, rm } = op else {
            unreachable!()
        };
        let (n, m) = (self.r(rn), self.r(rm));
        let acc = ((self.r(hi) as u64) << 32) | self.r(lo) as u64;
        let res: u64 = match op {
            MulL::Smull => ((n as i32 as i64) * (m as i32 as i64)) as u64,
            MulL::Umull => (n as u64) * (m as u64),
            MulL::Smlal => {
                ((n as i32 as i64).wrapping_mul(m as i32 as i64) as u64).wrapping_add(acc)
            }
            MulL::Umlal => ((n as u64) * (m as u64)).wrapping_add(acc),
            MulL::Umaal => (n as u64) * (m as u64) + self.r(hi) as u64 + self.r(lo) as u64,
        };
        self.st.cycles += match self.cfg.timing {
            // Cortex-M3: 3..5 cycles with early termination (approximated by operand size).
            Timing::M3 => {
                if (n | m) >> 16 == 0 {
                    3
                } else {
                    5
                }
            }
            _ => 1,
        };
        self.w(lo, res as u32);
        self.w(hi, (res >> 32) as u32);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_div(&mut self, op: Op) -> Result<(), Fault> {
        let Op::Div { signed, rd, rn, rm } = op else {
            unreachable!()
        };
        let (n, m) = (self.r(rn), self.r(rm));
        if m == 0 {
            if self.st.scb.ccr & (1 << 4) != 0 {
                return Err(Fault::DivByZero);
            }
            self.st.cycles += 2;
            self.w(rd, 0);
        } else {
            let v = if signed {
                (n as i32).wrapping_div(m as i32) as u32
            } else {
                n / m
            };
            // 2..12 cycles with early termination (TRM table 3-1 note a): approximated
            // from the number of quotient bits, 4 per cycle.
            let (un, um) = if signed {
                ((n as i32).unsigned_abs(), (m as i32).unsigned_abs())
            } else {
                (n, m)
            };
            let qbits = if un < um {
                0
            } else {
                um.leading_zeros() - un.leading_zeros() + 1
            };
            self.st.cycles += (2 + qbits.div_ceil(4) as u64).min(12);
            self.w(rd, v);
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_smlaxy(&mut self, op: Op) {
        let Op::Smlaxy {
            rd,
            rn,
            rm,
            ra,
            nh,
            mh,
        } = op
        else {
            unreachable!()
        };
        self.st.cycles += 1;
        let a = if nh {
            hi16(self.r(rn))
        } else {
            lo16(self.r(rn))
        };
        let b = if mh {
            hi16(self.r(rm))
        } else {
            lo16(self.r(rm))
        };
        let p = (a * b) as i64;
        if ra == 15 {
            self.w(rd, p as u32);
        } else {
            let res = p + self.r(ra) as i32 as i64;
            if res != res as i32 as i64 {
                self.st.q = true;
            }
            self.w(rd, res as u32);
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_smlaw(&mut self, op: Op) {
        let Op::Smlaw { rd, rn, rm, ra, mh } = op else {
            unreachable!()
        };
        self.st.cycles += 1;
        let b = if mh {
            hi16(self.r(rm))
        } else {
            lo16(self.r(rm))
        } as i64;
        let p = (self.r(rn) as i32 as i64) * b;
        if ra == 15 {
            self.w(rd, (p >> 16) as u32);
        } else {
            let res = p + ((self.r(ra) as i32 as i64) << 16);
            let v = (res >> 16) as u32;
            if (res >> 16) != v as i32 as i64 {
                self.st.q = true;
            }
            self.w(rd, v);
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_smlad(&mut self, op: Op) {
        let Op::Smlad {
            rd,
            rn,
            rm,
            ra,
            x,
            sub,
        } = op
        else {
            unreachable!()
        };
        self.st.cycles += 1;
        let n = self.r(rn);
        let m = if x {
            self.r(rm).rotate_right(16)
        } else {
            self.r(rm)
        };
        let p1 = (lo16(n) * lo16(m)) as i64;
        let p2 = (hi16(n) * hi16(m)) as i64;
        let mut res = if sub { p1 - p2 } else { p1 + p2 };
        if ra != 15 {
            res += self.r(ra) as i32 as i64;
        }
        if res != res as i32 as i64 {
            self.st.q = true;
        }
        self.w(rd, res as u32);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_smmla(&mut self, op: Op) {
        let Op::Smmla {
            rd,
            rn,
            rm,
            ra,
            r,
            sub,
        } = op
        else {
            unreachable!()
        };
        self.st.cycles += 1;
        let p = (self.r(rn) as i32 as i128) * (self.r(rm) as i32 as i128);
        let acc = if ra == 15 {
            0
        } else {
            (self.r(ra) as i32 as i128) << 32
        };
        let mut res = if sub { acc - p } else { acc + p };
        if r {
            res += 0x8000_0000;
        }
        self.w(rd, (res >> 32) as u32);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_usada8(&mut self, op: Op) {
        let Op::Usada8 { rd, rn, rm, ra } = op else {
            unreachable!()
        };
        self.st.cycles += 1;
        let (n, m) = (self.r(rn), self.r(rm));
        let mut sum: u32 = if ra == 15 { 0 } else { self.r(ra) };
        for i in 0..4 {
            let a = (n >> (8 * i)) & 0xFF;
            let b = (m >> (8 * i)) & 0xFF;
            sum = sum.wrapping_add(a.abs_diff(b));
        }
        self.w(rd, sum);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_smlalxy(&mut self, op: Op) {
        let Op::Smlalxy {
            lo,
            hi,
            rn,
            rm,
            nh,
            mh,
        } = op
        else {
            unreachable!()
        };
        self.st.cycles += 1;
        let a = if nh {
            hi16(self.r(rn))
        } else {
            lo16(self.r(rn))
        };
        let b = if mh {
            hi16(self.r(rm))
        } else {
            lo16(self.r(rm))
        };
        let acc = ((self.r(hi) as u64) << 32) | self.r(lo) as u64;
        let res = acc.wrapping_add((a * b) as i64 as u64);
        self.w(lo, res as u32);
        self.w(hi, (res >> 32) as u32);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_smlald(&mut self, op: Op) {
        let Op::Smlald {
            lo,
            hi,
            rn,
            rm,
            x,
            sub,
        } = op
        else {
            unreachable!()
        };
        self.st.cycles += 1;
        let n = self.r(rn);
        let m = if x {
            self.r(rm).rotate_right(16)
        } else {
            self.r(rm)
        };
        let p1 = (lo16(n) * lo16(m)) as i64;
        let p2 = (hi16(n) * hi16(m)) as i64;
        let acc = ((self.r(hi) as u64) << 32) | self.r(lo) as u64;
        let res = acc.wrapping_add((if sub { p1 - p2 } else { p1 + p2 }) as u64);
        self.w(lo, res as u32);
        self.w(hi, (res >> 32) as u32);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_sat(&mut self, op: Op) {
        let Op::Sat {
            unsigned,
            rd,
            rn,
            sat,
            asr,
            amt,
        } = op
        else {
            unreachable!()
        };
        self.st.cycles += 1;
        let (op, _) = shift_c(
            self.r(rn),
            (if asr { Shift::Asr } else { Shift::Lsl }, amt as u32),
            self.st.c,
        );
        let (v, q) = if unsigned {
            unsigned_sat_q(op as i32 as i64, sat as u32)
        } else {
            signed_sat_q(op as i32 as i64, sat as u32)
        };
        if q {
            self.st.q = true;
        }
        self.w(rd, v);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_sat16(&mut self, op: Op) {
        let Op::Sat16 {
            unsigned,
            rd,
            rn,
            sat,
        } = op
        else {
            unreachable!()
        };
        self.st.cycles += 1;
        let n = self.r(rn);
        let f = |x: i32| {
            if unsigned {
                unsigned_sat_q(x as i64, sat as u32)
            } else {
                signed_sat_q(x as i64, sat as u32)
            }
        };
        let (a, qa) = f(lo16(n));
        let (b, qb) = f(hi16(n));
        if qa || qb {
            self.st.q = true;
        }
        self.w(rd, (a & 0xFFFF) | (b << 16));
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_bfx(&mut self, op: Op) {
        let Op::Bfx {
            signed,
            rd,
            rn,
            lsb,
            width,
        } = op
        else {
            unreachable!()
        };
        self.st.cycles += 1;
        let n = self.r(rn);
        let (lsb, width) = (lsb as u32, width as u32);
        let v = if lsb + width > 32 {
            0
        } else if signed {
            (((n << (32 - lsb - width)) as i32) >> (32 - width)) as u32
        } else {
            (n >> lsb)
                & (if width == 32 {
                    u32::MAX
                } else {
                    (1 << width) - 1
                })
        };
        self.w(rd, v);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_bfi(&mut self, op: Op) {
        let Op::Bfi { rd, rn, lsb, msb } = op else {
            unreachable!()
        };
        self.st.cycles += 1;
        if msb >= lsb {
            let width = (msb - lsb + 1) as u32;
            let mask = (if width == 32 {
                u32::MAX
            } else {
                (1u32 << width) - 1
            }) << lsb;
            let src = if rn == 15 { 0 } else { self.r(rn) << lsb };
            let v = (self.r(rd) & !mask) | (src & mask);
            self.w(rd, v);
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_ext(&mut self, op: Op) {
        let Op::Ext { k, rd, rn, rm, rot } = op else {
            unreachable!()
        };
        self.st.cycles += 1;
        let x = self.r(rm).rotate_right(rot as u32);
        let add = if rn == 15 { 0 } else { self.r(rn) };
        let v = match k {
            ExtK::Sxtb => add.wrapping_add(x as u8 as i8 as i32 as u32),
            ExtK::Uxtb => add.wrapping_add(x & 0xFF),
            ExtK::Sxth => add.wrapping_add(x as u16 as i16 as i32 as u32),
            ExtK::Uxth => add.wrapping_add(x & 0xFFFF),
            ExtK::Sxtb16 => {
                let l = (add as u16).wrapping_add(x as u8 as i8 as i16 as u16);
                let h = ((add >> 16) as u16).wrapping_add((x >> 16) as u8 as i8 as i16 as u16);
                (l as u32) | ((h as u32) << 16)
            }
            ExtK::Uxtb16 => {
                let l = (add as u16).wrapping_add((x & 0xFF) as u16);
                let h = ((add >> 16) as u16).wrapping_add(((x >> 16) & 0xFF) as u16);
                (l as u32) | ((h as u32) << 16)
            }
        };
        self.w(rd, v);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Parallel add/subtract (A7.7: SADD16 ... UHSUB8).
    #[inline(always)]
    fn x_par(&mut self, op: Op) {
        let Op::Par { op, k, rd, rn, rm } = op else {
            unreachable!()
        };
        self.st.cycles += 1;
        let v = self.parallel((op, k), (self.r(rn), self.r(rm)));
        self.w(rd, v);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_q(&mut self, op: Op) {
        let Op::Q { op, rd, rn, rm } = op else {
            unreachable!()
        };
        self.st.cycles += 1;
        let m = self.r(rm) as i32 as i64;
        let n = self.r(rn) as i32 as i64;
        let (nn, q1) = match op {
            QOp::Qdadd | QOp::Qdsub => signed_sat_q(2 * n, 32),
            _ => (n as u32, false),
        };
        let nn = nn as i32 as i64;
        let (v, q2) = match op {
            QOp::Qadd | QOp::Qdadd => signed_sat_q(m + nn, 32),
            _ => signed_sat_q(m - nn, 32),
        };
        if q1 || q2 {
            self.st.q = true;
        }
        self.w(rd, v);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_rev(&mut self, op: Op) {
        let Op::Rev { k, rd, rm } = op else {
            unreachable!()
        };
        self.st.cycles += 1;
        let m = self.r(rm);
        let v = match k {
            RevK::Rev => m.swap_bytes(),
            RevK::Rev16 => ((m & 0x00FF_00FF) << 8) | ((m >> 8) & 0x00FF_00FF),
            RevK::Revsh => (((m & 0xFF) << 8) | ((m >> 8) & 0xFF)) as u16 as i16 as i32 as u32,
            RevK::Rbit => m.reverse_bits(),
        };
        self.w(rd, v);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_clz(&mut self, op: Op) {
        let Op::Clz { rd, rm } = op else {
            unreachable!()
        };
        self.st.cycles += 1;
        let v = self.r(rm).leading_zeros();
        self.w(rd, v);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_sel(&mut self, op: Op) {
        let Op::Sel { rd, rn, rm } = op else {
            unreachable!()
        };
        self.st.cycles += 1;
        let (n, m) = (self.r(rn), self.r(rm));
        let mut v = 0;
        for i in 0..4 {
            let src = if self.st.ge >> i & 1 != 0 { n } else { m };
            v |= src & (0xFF << (8 * i));
        }
        self.w(rd, v);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_pkh(&mut self, op: Op) {
        let Op::Pkh {
            rd,
            rn,
            rm,
            tb,
            amt,
        } = op
        else {
            unreachable!()
        };
        self.st.cycles += 1;
        let n = self.r(rn);
        let v = if tb {
            let (s, _) = shift_c(self.r(rm), (Shift::Asr, amt as u32), false);
            (n & 0xFFFF_0000) | (s & 0xFFFF)
        } else {
            let (s, _) = shift_c(self.r(rm), (Shift::Lsl, amt as u32), false);
            (n & 0xFFFF) | (s & 0xFFFF_0000)
        };
        self.w(rd, v);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_b(&mut self, op: Op) {
        let Op::B { cond, off } = op else {
            unreachable!()
        };
        self.st.cycles += 1;
        if cond >= 14 || self.cond_pass(cond) {
            let t = self.st.r[15].wrapping_add(off as u32);
            self.branch(t);
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_bl(&mut self, op: Op) {
        let Op::Bl { off } = op else { unreachable!() };
        self.st.cycles += if self.m0() { 2 } else { 1 };
        self.st.r[14] = self.next | 1;
        let t = self.st.r[15].wrapping_add(off as u32);
        self.branch(t);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_bx(&mut self, op: Op) {
        let Op::Bx { rm } = op else { unreachable!() };
        self.st.cycles += 1;
        let v = self.r(rm);
        self.bx_write(v);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_blx(&mut self, op: Op) {
        let Op::Blx { rm } = op else { unreachable!() };
        self.st.cycles += 1;
        let v = self.r(rm);
        self.st.r[14] = self.next | 1;
        // BLXWritePC: no exception return.
        self.st.t = v & 1 != 0;
        if !self.st.t {
            self.attn = true;
        }
        self.branch(v);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_cbz(&mut self, op: Op) {
        let Op::Cbz { nz, rn, off } = op else {
            unreachable!()
        };
        self.st.cycles += 1;
        if (self.r(rn) != 0) == nz {
            let t = self.st.r[15].wrapping_add(off as u32);
            self.branch(t);
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_tb<B: Bus>(&mut self, bus: &mut B, op: Op) -> Result<(), Fault> {
        let Op::Tb { h, rn, rm } = op else {
            unreachable!()
        };
        let base = self.r(rn);
        let p = self.privileged();
        let off = if h {
            self.read_u(bus, (base.wrapping_add(self.r(rm) << 1), Size::B16), p)?
        } else {
            self.read_u(bus, (base.wrapping_add(self.r(rm)), Size::B8), p)?
        };
        // TRM 3.3.2: at least two cycles for the load, one for the add, and three for
        // the pipeline reload.
        self.st.cycles += 3;
        let t = self.st.r[15].wrapping_add(2 * off);
        self.next = t;
        self.st.cycles += 3;
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// LDR/STR (byte, halfword, word; signed loads; unprivileged forms) in all addressing modes.
    #[inline(always)]
    fn x_ls<B: Bus>(&mut self, bus: &mut B, op: Op, prev_pipe: u8) -> Result<(), Fault> {
        let Op::Ls {
            k,
            rt,
            rn,
            am,
            unpriv,
        } = op
        else {
            unreachable!()
        };
        let p = !unpriv && self.privileged();
        let (addr, wb, rm) = self.ls_address(rn, am);
        let acc = LsAccess {
            at: (addr, ls_size(k)),
            p,
            wb: wb.map(|w| (rn, w)),
            regs: (rn, rm),
        };
        if k.is_load() {
            self.ldr(bus, (acc, k, rt), prev_pipe)
        } else {
            let v = self.r(rt);
            self.write_u(bus, (addr, acc.at.1, v), p)?;
            self.write_back(acc.wb);
            self.ls_cost(prev_pipe, acc.regs, None);
            Ok(())
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// The load half of [`Self::x_ls`]: read, extend, write back the base, then the
    /// destination (LDR PC is an interworking branch).
    #[inline(always)]
    fn ldr<B: Bus>(
        &mut self,
        bus: &mut B,
        (acc, k, rt): (LsAccess, Lk, u8),
        prev_pipe: u8,
    ) -> Result<(), Fault> {
        let raw = self.read_u(bus, acc.at, acc.p)?;
        let v = match k {
            Lk::Ldrsh => raw as u16 as i16 as i32 as u32,
            Lk::Ldrsb => raw as u8 as i8 as i32 as u32,
            _ => raw,
        };
        self.write_back(acc.wb);
        if rt == 15 {
            self.ldr_pc(acc.at.0, v);
        } else {
            self.ls_cost(prev_pipe, acc.regs, Some(rt));
            self.w(rt, v);
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// LDR to PC from `addr` with value `v`: LoadWritePC; blocking, two load cycles plus
    /// three refill (TRM 3.3.2).
    #[cold]
    fn ldr_pc(&mut self, addr: u32, v: u32) {
        if addr & 3 != 0 {
            self.diag(
                self.cur,
                Some(addr),
                "LDR to PC from an unaligned address (UNPREDICTABLE)".into(),
            );
        }
        self.st.cycles += 2;
        self.bx_write(v);
        if self.exc_return_req.is_none() {
            self.st.cycles += 3 - self.branch_penalty(v & !1).min(3);
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Address, write-back value and index register (None: no register offset) of a load or
    /// store with base `rn` in addressing mode `am` (A7.7.43 ff.).
    #[inline(always)]
    fn ls_address(&self, rn: u8, am: Am) -> (u32, Option<u32>, Option<u8>) {
        let base = self.r(rn);
        match am {
            Am::Off(i) => (base.wrapping_add(i as u32), None, None),
            Am::Pre(i) => {
                let a = base.wrapping_add(i as u32);
                (a, Some(a), None)
            }
            Am::Post(i) => (base, Some(base.wrapping_add(i as u32)), None),
            Am::Reg(rm, sh) => (base.wrapping_add(self.r(rm) << sh), None, Some(rm)),
            Am::Lit(i) => ((self.st.r[15] & !3).wrapping_add(i as u32), None, None),
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Base register write-back: (register, value), if any.
    #[inline(always)]
    fn write_back(&mut self, wb: Option<(u8, u32)>) {
        if let Some((rn, w)) = wb {
            self.w(rn, w);
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// LDRD/STRD (A7.7.50, A7.7.166).
    #[inline(always)]
    fn x_ld2<B: Bus>(&mut self, bus: &mut B, op: Op) -> Result<(), Fault> {
        let Op::Ld2 {
            load,
            rt,
            rt2,
            rn,
            am,
        } = op
        else {
            unreachable!()
        };
        let p = self.privileged();
        let (addr, wb, _) = self.ls_address(rn, am);
        let wb = wb.map(|w| (rn, w));
        self.st.cycles += 3;
        if load {
            let a = self.read_a(bus, (addr, Size::B32), p)?;
            let b = self.read_a(bus, (addr.wrapping_add(4), Size::B32), p)?;
            self.write_back(wb);
            self.w(rt, a);
            self.w(rt2, b);
        } else {
            let (a, b) = (self.r(rt), self.r(rt2));
            self.write_a(bus, (addr, Size::B32, a), p)?;
            self.write_a(bus, (addr.wrapping_add(4), Size::B32, b), p)?;
            self.write_back(wb);
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// LDREX/LDREXB/LDREXH (A7.7.52 ff.): load and set the local exclusive monitor.
    #[inline(always)]
    fn x_ldrex<B: Bus>(&mut self, bus: &mut B, op: Op, prev_pipe: u8) -> Result<(), Fault> {
        let Op::Ldrex { size, rt, rn, imm } = op else {
            unreachable!()
        };
        let addr = self.r(rn).wrapping_add(imm as u32);
        if addr & (size as u32 - 1) != 0 {
            return Err(Fault::Unaligned);
        }
        let p = self.privileged();
        let v = self.read_k(bus, (addr, excl_size(size)), (p, Kind::Data, true))?;
        self.st.monitor = Some((addr, size));
        self.ls_cost(prev_pipe, (rn, None), Some(rt));
        self.w(rt, v);
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// STREX/STREXB/STREXH (A7.7.167 ff.): store if the local and global monitors pass;
    /// Rd = 0 on success, 1 on failure; the local monitor is cleared either way.
    #[inline(always)]
    fn x_strex<B: Bus>(&mut self, bus: &mut B, op: Op, prev_pipe: u8) -> Result<(), Fault> {
        let Op::Strex {
            size,
            rd,
            rt,
            rn,
            imm,
        } = op
        else {
            unreachable!()
        };
        let addr = self.r(rn).wrapping_add(imm as u32);
        let sz = excl_size(size);
        if addr & (size as u32 - 1) != 0 {
            return Err(Fault::Unaligned);
        }
        let p = self.privileged();
        // ExclusiveMonitorsPass checks the access permissions first.
        if self.st.mpu.ctrl & 1 != 0 && self.mpu_lookup(addr, (true, false), p).is_err() {
            return Err(Fault::MemData(addr));
        }
        let pass = self.st.monitor == Some((addr, size)) && {
            self.drop_regions();
            &mut *bus
        }
        .exclusive_store_ok(addr, sz);
        self.st.monitor = None;
        if pass {
            let v = self.r(rt);
            self.write_k(bus, (addr, sz, v), (p, Kind::Data, true))?;
        }
        self.ls_cost(prev_pipe, (rn, None), Some(rd));
        self.w(rd, (!pass) as u32);
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_clrex(&mut self) {
        self.st.cycles += 1;
        self.st.monitor = None;
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_mrs(&mut self, op: Op) {
        let Op::Mrs { rd, sysm } = op else {
            unreachable!()
        };
        self.st.cycles += if self.m0() { 4 } else { 1 };
        let v = self.mrs(sysm);
        self.w(rd, v);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_msr(&mut self, op: Op) {
        let Op::Msr { rn, sysm, mask } = op else {
            unreachable!()
        };
        self.st.cycles += if self.m0() { 4 } else { 2 };
        let v = self.r(rn);
        self.msr(sysm, mask, v);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_cps(&mut self, op: Op) {
        let Op::Cps { disable, i, f } = op else {
            unreachable!()
        };
        self.st.cycles += 1;
        if self.privileged() {
            if i {
                self.st.primask = disable;
            }
            if f && (!disable || self.exec_prio() > -1) {
                self.st.faultmask = disable;
            }
            self.attn = true;
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_svc<B: Bus>(&mut self, bus: &mut B) -> Result<(), Fault> {
        if self.exec_prio() < 0 {
            // SVC at priority -1 or higher is treated as UNDEFINED (B1.5.15).
            return Err(Fault::Undef);
        }
        self.pend_sync(bus, SVCALL, FORCED);
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    /// BKPT: a debug halt when halting debug (or the debugger) takes it, else DebugMonitor/HardFault.
    fn x_bkpt(&mut self) -> Result<(), Fault> {
        if self.debug_halt_on_bkpt || self.halting_debug() {
            self.st.scb.dfsr |= 1 << 1;
            self.st.scb.dhcsr |= 2;
            self.stop = Some(crate::cpu::StopReason::Breakpoint(self.cur));
            self.attn = true;
            return Err(Fault::Stop);
        }
        Err(Fault::Bkpt)
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_it(&mut self, op: Op) {
        let Op::It { firstcond, mask } = op else {
            unreachable!()
        };
        // IT folding onto a preceding 16-bit instruction (TRM table 3-1 note d).
        let fold = !self.m0() && self.st.prev16 && self.st.scb.actlr & 4 == 0;
        self.st.cycles += if fold { 0 } else { 1 };
        self.st.it = (firstcond << 4) | mask;
        if fold {
            self.st.dwt.foldcnt = self.st.dwt.foldcnt.wrapping_add(1) & 0xFF;
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010, REQ-SIM-006
    /// NOP, YIELD, SEV, WFE, WFI (A7.7.x, B1.5.18 ff.).
    #[inline(always)]
    fn x_hint<B: Bus>(&mut self, bus: &mut B, op: Op) {
        let Op::Hint(h) = op else { unreachable!() };
        self.st.cycles += 1;
        match h {
            Hint::Nop | Hint::Yield => {}
            Hint::Sev => {
                self.st.event = true;
                {
                    self.drop_regions();
                    &mut *bus
                }
                .send_event();
            }
            Hint::Wfe => self.wfe(bus),
            Hint::Wfi => self.wfi(bus),
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010, REQ-SIM-006
    /// WFE: consume a pending event, or sleep until one (B1.5.18).
    fn wfe<B: Bus>(&mut self, bus: &mut B) {
        self.st.cycles += self.m0() as u64;
        if self.st.event {
            self.st.event = false;
            return;
        }
        self.st.sleep = Sleep::Wfe;
        {
            self.drop_regions();
            &mut *bus
        }
        .sleep(Some(self.st.scb.scr & 4 != 0));
        self.attn = true;
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// WFI: sleep unless a wake-up condition is already pending (B1.5.19).
    fn wfi<B: Bus>(&mut self, bus: &mut B) {
        self.st.cycles += self.m0() as u64;
        if !self.wfi_wake() {
            self.st.sleep = Sleep::Wfi;
            {
                self.drop_regions();
                &mut *bus
            }
            .sleep(Some(self.st.scb.scr & 4 != 0));
        }
        self.attn = true;
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_barrier(&mut self, op: Op) {
        let Op::Barrier(b) = op else { unreachable!() };
        self.st.cycles += match (self.m0(), b) {
            (true, _) => 4,
            (false, Barrier::Isb) => 3,
            _ => 1,
        };
        if b == Barrier::Isb {
            self.attn = true;
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn x_nop(&mut self) {
        self.st.cycles += 1;
    }

    // TRLC-LINKS: REQ-SIM-001
    /// UNDEFINED, coprocessor not present, and FP encodings that are UNDEFINED once the FPU
    /// access check has passed.
    #[inline(always)]
    fn x_undef<B: Bus>(&mut self, bus: &mut B, op: Op) -> Result<(), Fault> {
        match op {
            Op::Undef => Err(Fault::Undef),
            Op::Nocp => Err(Fault::Nocp),
            _ => {
                self.fp_check(bus)?;
                Err(Fault::Undef)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// LDM/STM/PUSH/POP (A7.7.40, A7.7.159): `n` registers from `start` (always ascending
    /// addresses), base written back with the address past the block.
    #[inline(never)]
    fn lsm<B: Bus>(&mut self, bus: &mut B, op: Op) -> Result<(), Fault> {
        let Op::Lsm {
            load,
            db,
            rn,
            list,
            wback,
        } = op
        else {
            unreachable!()
        };
        let n = list.count_ones();
        let base = self.r(rn);
        let start = if db { base.wrapping_sub(4 * n) } else { base };
        let end = if db { start } else { base.wrapping_add(4 * n) };
        self.st.cycles += 1 + n as u64;
        if start & 3 != 0 {
            return Err(Fault::Unaligned);
        }
        let wb = wback.then_some((rn, end));
        if load {
            self.ldm(bus, (start, list), wb)
        } else {
            self.stm(bus, (start, list), wb)
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// LDM body: load the `list` registers from `start` up, then write back `wb` (register,
    /// value), then the registers (PC last, as an interworking branch).
    fn ldm<B: Bus>(
        &mut self,
        bus: &mut B,
        (start, list): (u32, u16),
        wb: Option<(u8, u32)>,
    ) -> Result<(), Fault> {
        let p = self.privileged();
        let mut vals = [0u32; 16];
        let mut a = start;
        for (i, v) in vals.iter_mut().enumerate() {
            if list >> i & 1 != 0 {
                *v = self.read(bus, (a, Size::B32), p)?;
                a = a.wrapping_add(4);
            }
        }
        self.write_back(wb);
        self.ldm_regs(&vals, list);
        if list & 0x8000 != 0 {
            self.st.cycles += self.m0() as u64;
            self.bx_write(vals[15]);
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Write the loaded values of the `list` registers R0-R14 (PC is the caller's).
    #[inline(always)]
    fn ldm_regs(&mut self, vals: &[u32; 16], list: u16) {
        for (i, &v) in vals.iter().enumerate().take(15) {
            if list >> i & 1 != 0 {
                self.w(i as u8, v);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// STM body: store the `list` registers from `start` up, then write back `wb`.
    fn stm<B: Bus>(
        &mut self,
        bus: &mut B,
        (start, list): (u32, u16),
        wb: Option<(u8, u32)>,
    ) -> Result<(), Fault> {
        let p = self.privileged();
        let mut a = start;
        for i in 0..16 {
            if list >> i & 1 != 0 {
                let v = self.st.r[i];
                self.write(bus, (a, Size::B32, v), p)?;
                a = a.wrapping_add(4);
            }
        }
        self.write_back(wb);
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Data-processing core shared by the immediate and register forms: `dst` = (setflags,
    /// Rd), `ops` = (Rn value, shifted operand, shifter carry).
    #[inline(always)]
    fn dp(&mut self, op: Dp, (setf, rd): (bool, u8), ops: (u32, u32, bool)) {
        let (res, c, v) = self.dp_result(op, ops);
        let write = !matches!(op, Dp::Tst | Dp::Teq | Dp::Cmp | Dp::Cmn);
        if write && rd == 15 {
            self.alu_write_pc(res);
            return;
        }
        if write {
            self.w(rd, res);
        }
        if setf {
            self.nz(res);
            self.st.c = c;
            // logical operations leave V alone
            self.st.v = v.unwrap_or(self.st.v);
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Result, carry and overflow (None: unchanged) of a data-processing operation on
    /// (Rn value, shifted operand, shifter carry): logical operations take C from the shifter,
    /// arithmetic ones are AddWithCarry with the operands and carry-in the operation selects.
    #[inline(always)]
    fn dp_result(&self, op: Dp, (a, b, carry): (u32, u32, bool)) -> (u32, bool, Option<bool>) {
        let inv = matches!(
            op,
            Dp::Bic | Dp::Orn | Dp::Mvn | Dp::Sbc | Dp::Sub | Dp::Cmp
        );
        let nb = b ^ 0u32.wrapping_sub(inv as u32);
        match op {
            Dp::And | Dp::Tst | Dp::Bic => (a & nb, carry, None),
            Dp::Orr | Dp::Orn => (a | nb, carry, None),
            Dp::Eor | Dp::Teq => (a ^ nb, carry, None),
            Dp::Mov | Dp::Mvn => (nb, carry, None),
            _ => {
                // AddWithCarry: RSB inverts the first operand; the carry-in is 1 for
                // subtraction, C for ADC/SBC, 0 for addition
                let na = if op == Dp::Rsb { !a } else { a };
                let cin = if matches!(op, Dp::Adc | Dp::Sbc) {
                    self.st.c
                } else {
                    matches!(op, Dp::Sub | Dp::Cmp | Dp::Rsb)
                };
                let (r, c, v) = add_with_carry(na, nb, cin);
                (r, c, Some(v))
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Parallel add/subtract (A7.7: SADD16 ... UHSUB8) of `(n, m)`; the S and U forms set GE.
    fn parallel(&mut self, (op, k): (ParOp, ParK), (n, m): (u32, u32)) -> u32 {
        let signed = matches!(k, ParK::S | ParK::Q | ParK::Sh);
        let bits = if matches!(op, ParOp::Add8 | ParOp::Sub8) {
            8u32
        } else {
            16
        };
        let mask = (1u32 << bits) - 1;
        let mut out = 0u32;
        let mut ge = 0u8;
        for i in 0..32 / bits {
            let (mi, add) = par_lanes(op, i);
            let a = par_lane(n, i, (bits, signed));
            let b = par_lane(m, mi, (bits, signed));
            let r = if add { a + b } else { a - b };
            let (val, ge_bit) = par_result(k, r, (bits, add));
            out |= (val & mask) << (bits * i);
            let ge_mask = if bits == 16 { 3 << (2 * i) } else { 1 << i };
            ge |= ge_mask * ge_bit as u8;
        }
        if matches!(k, ParK::S | ParK::U) {
            self.st.ge = ge;
        }
        out
    }

    // TRLC-LINKS: REQ-SIM-001
    /// MRS (B5.2.2).
    fn mrs(&self, sysm: u8) -> u32 {
        let p = self.privileged();
        match sysm >> 3 {
            0 => self.mrs_psr(sysm, p),
            1 if p => match sysm & 7 {
                0 => self.msp(),
                1 => self.psp(),
                _ => 0,
            },
            2 => self.mrs_mask(sysm, p),
            _ => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// MRS of the xPSR group (SYSm 0-7): IPSR (privileged), APSR (with GE when DSP), EPSR
    /// reads as zero.
    fn mrs_psr(&self, sysm: u8, p: bool) -> u32 {
        let mut v = 0;
        if sysm & 1 != 0 && p {
            v |= self.st.ipsr as u32;
        }
        if sysm & 4 == 0 {
            let apsr_mask = if self.cfg.dsp() {
                0xF80F_0000
            } else {
                0xF800_0000
            };
            v |= self.apsr() & apsr_mask;
        }
        if !self.cfg.v7() {
            v &= 0xF000_01FF;
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-001
    /// MRS of PRIMASK, BASEPRI, BASEPRI_MAX, FAULTMASK, CONTROL (SYSm 16-20).
    fn mrs_mask(&self, sysm: u8, p: bool) -> u32 {
        let v7 = self.cfg.v7();
        match sysm & 7 {
            0 => (p && self.st.primask) as u32,
            1 | 2 if v7 => (p as u32) * self.st.basepri as u32,
            3 if v7 => (p && self.st.faultmask) as u32,
            4 => self.control() & (3 | (self.cfg.fpu as u32) << 2),
            _ => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// MSR (B5.2.3).
    fn msr(&mut self, sysm: u8, mask: u8, v: u32) {
        let p = self.privileged();
        match sysm >> 3 {
            0 if sysm & 4 == 0 => {
                self.set_apsr_bits(v, mask & 2 != 0, mask & 1 != 0);
                if !self.cfg.v7() {
                    self.st.q = false;
                }
            }
            1 if p => match sysm & 7 {
                0 => self.set_reg(17, v),
                1 => self.set_reg(18, v),
                _ => {}
            },
            2 if p => {
                self.msr_mask(sysm, v);
                self.attn = true;
            }
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Privileged MSR of PRIMASK, BASEPRI, BASEPRI_MAX, FAULTMASK, CONTROL (SYSm 16-20).
    fn msr_mask(&mut self, sysm: u8, v: u32) {
        let v7 = self.cfg.v7();
        match sysm & 7 {
            0 => self.st.primask = v & 1 != 0,
            1 if v7 => self.st.basepri = (v as u8) & self.prio_mask,
            2 if v7 => self.basepri_max(v),
            3 if v7 && self.exec_prio() > -1 => self.st.faultmask = v & 1 != 0,
            4 => self.msr_control(v),
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// BASEPRI_MAX: raise BASEPRI only (a lower non-zero value, or from zero).
    fn basepri_max(&mut self, v: u32) {
        let nv = (v as u8) & self.prio_mask;
        if nv != 0 && (nv < self.st.basepri || self.st.basepri == 0) {
            self.st.basepri = nv;
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// MSR CONTROL: nPRIV (Armv7-M), SPSEL (Thread mode only), FPCA (with an FPU).
    fn msr_control(&mut self, v: u32) {
        if self.cfg.v7() {
            self.st.npriv = v & 1 != 0;
        }
        if !self.handler_mode() {
            self.st.spsel = v & 2 != 0;
        }
        if self.cfg.fpu {
            self.st.fpca = v & 4 != 0;
        }
        self.update_sp_sel();
    }
}
