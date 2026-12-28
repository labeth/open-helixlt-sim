// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Thumb / Thumb-2 decoder (Armv7-M ARM DDI 0403E chapter A5, A6; Armv6-M ARM DDI 0419E A5).
//!
//! An instruction is decoded once into an [`Op`] and cached by address (see `cpu.rs`). The
//! decoder follows the encoding tables of A5.2/A5.3/A6.4-A6.7 exactly; table section numbers
//! are cited at each class. UNPREDICTABLE encodings decode to the instruction they most
//! naturally are and set [`Decoded::unpredictable`], which the core reports (REQ-SIM-009).

/// Architecture variant the decoder accepts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Isa {
    /// Armv7-M (else Armv6-M: only the A5 v6-M subset is allocated).
    pub v7: bool,
    /// DSP extension (Armv7E-M).
    pub dsp: bool,
    /// FPv4-SP (coprocessors 10 and 11).
    pub fpu: bool,
}

/// How a 16-bit data-processing instruction sets flags.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum S {
    No,
    Yes,
    /// `setflags = !InITBlock()` (most 16-bit encodings).
    NotIt,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Dp {
    And,
    Bic,
    Orr,
    Orn,
    Eor,
    Add,
    Adc,
    Sbc,
    Sub,
    Rsb,
    Mov,
    Mvn,
    Tst,
    Teq,
    Cmp,
    Cmn,
}

/// Shift type (A7.4.2 SRType).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Shift {
    Lsl,
    Lsr,
    Asr,
    Ror,
    Rrx,
}

/// Addressing mode of a load/store.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Am {
    /// `[Rn, #imm]` (imm signed).
    Off(i32),
    /// `[Rn, #imm]!` (pre-indexed with write-back).
    Pre(i32),
    /// `[Rn], #imm` (post-indexed).
    Post(i32),
    /// `[Rn, Rm, LSL #sh]`.
    Reg(u8, u8),
    /// [Align(PC,4), #imm].
    Lit(i32),
}

/// Single load/store kinds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Lk {
    Ldr,
    Ldrh,
    Ldrsh,
    Ldrb,
    Ldrsb,
    Str,
    Strh,
    Strb,
}

impl Lk {
    // TRLC-LINKS: REQ-SIM-001
    pub fn is_load(self) -> bool {
        !matches!(self, Lk::Str | Lk::Strh | Lk::Strb)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum MulL {
    Smull,
    Umull,
    Smlal,
    Umlal,
    Umaal,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum ExtK {
    Sxth,
    Uxth,
    Sxtb16,
    Uxtb16,
    Sxtb,
    Uxtb,
}

/// Parallel add/sub operation (A5.3.13/14 op1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum ParOp {
    Add16,
    Asx,
    Sax,
    Sub16,
    Add8,
    Sub8,
}

/// Parallel add/sub flavour: signed/unsigned x plain(GE)/saturating/halving.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum ParK {
    S,
    Q,
    Sh,
    U,
    Uq,
    Uh,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum QOp {
    Qadd,
    Qdadd,
    Qsub,
    Qdsub,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum RevK {
    Rev,
    Rev16,
    Rbit,
    Revsh,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Hint {
    Nop,
    Yield,
    Wfe,
    Wfi,
    Sev,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Barrier {
    Dsb,
    Dmb,
    Isb,
}

/// Three-operand floating-point arithmetic (A6.4 Table A6-5).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum VOp {
    Mla,
    Mls,
    Nmla,
    Nmls,
    Mul,
    Nmul,
    Add,
    Sub,
    Div,
    Fma,
    Fms,
    Fnma,
    Fnms,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum VUn {
    Mov,
    Abs,
    Neg,
    Sqrt,
}

/// A decoded instruction. Register fields are 0..15 (core) or 0..31 (S registers).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Op {
    /// UNDEFINED encoding (UsageFault UNDEFINSTR; HardFault on Armv6-M).
    Undef,
    /// Coprocessor instruction for a coprocessor that is not present (UsageFault NOCP).
    Nocp,
    /// UNDEFINED encoding in the CP10/CP11 space: NOCP if the FPU is disabled, else UNDEFINSTR.
    FpUndef,
    /// Memory hints (PLD/PLI) and unallocated hints.
    Nop,

    // ---- data processing
    /// `op` with an immediate operand. `c`: carry out of ThumbExpandImm_C: 0 = unchanged,
    /// 1 = clear, 2 = set.
    DpI {
        op: Dp,
        s: S,
        rd: u8,
        rn: u8,
        imm: u32,
        c: u8,
    },
    /// `op` with a register operand shifted by an immediate.
    DpR {
        op: Dp,
        s: S,
        rd: u8,
        rn: u8,
        rm: u8,
        sh: Shift,
        amt: u8,
    },
    /// Shift by register: `Rd = Rn <sh> Rm<7:0>`.
    ShR {
        s: S,
        rd: u8,
        rn: u8,
        rm: u8,
        sh: Shift,
    },
    /// ADR: Rd = Align(PC,4) + imm.
    Adr {
        rd: u8,
        imm: i32,
    },
    Movw {
        rd: u8,
        imm: u16,
    },
    Movt {
        rd: u8,
        imm: u16,
    },
    Mul {
        s: S,
        rd: u8,
        rn: u8,
        rm: u8,
    },
    Mla {
        rd: u8,
        rn: u8,
        rm: u8,
        ra: u8,
        sub: bool,
    },
    MulL {
        op: MulL,
        lo: u8,
        hi: u8,
        rn: u8,
        rm: u8,
    },
    Div {
        signed: bool,
        rd: u8,
        rn: u8,
        rm: u8,
    },
    /// `SMLA<x><y>` (ra != 15) / `SMUL<x><y>` (ra == 15).
    Smlaxy {
        rd: u8,
        rn: u8,
        rm: u8,
        ra: u8,
        nh: bool,
        mh: bool,
    },
    /// `SMLAW<y>` / `SMULW<y>`.
    Smlaw {
        rd: u8,
        rn: u8,
        rm: u8,
        ra: u8,
        mh: bool,
    },
    /// SMLAD{X}/SMUAD{X} (sub false), SMLSD{X}/SMUSD{X} (sub true).
    Smlad {
        rd: u8,
        rn: u8,
        rm: u8,
        ra: u8,
        x: bool,
        sub: bool,
    },
    /// SMMLA{R}/SMMUL{R} (sub false), SMMLS{R} (sub true).
    Smmla {
        rd: u8,
        rn: u8,
        rm: u8,
        ra: u8,
        r: bool,
        sub: bool,
    },
    /// USADA8 / USAD8 (ra == 15).
    Usada8 {
        rd: u8,
        rn: u8,
        rm: u8,
        ra: u8,
    },
    Smlalxy {
        lo: u8,
        hi: u8,
        rn: u8,
        rm: u8,
        nh: bool,
        mh: bool,
    },
    /// SMLALD{X} (sub false), SMLSLD{X} (sub true).
    Smlald {
        lo: u8,
        hi: u8,
        rn: u8,
        rm: u8,
        x: bool,
        sub: bool,
    },
    /// SSAT/USAT: saturate (Rn shifted) to `sat` bits (signed: sat = 1..32; unsigned: 0..31).
    Sat {
        unsigned: bool,
        rd: u8,
        rn: u8,
        sat: u8,
        asr: bool,
        amt: u8,
    },
    Sat16 {
        unsigned: bool,
        rd: u8,
        rn: u8,
        sat: u8,
    },
    Bfx {
        signed: bool,
        rd: u8,
        rn: u8,
        lsb: u8,
        width: u8,
    },
    /// BFI (rn != 15) / BFC (rn == 15).
    Bfi {
        rd: u8,
        rn: u8,
        lsb: u8,
        msb: u8,
    },
    /// SXT*/UXT* (rn == 15) and SXTA*/UXTA*.
    Ext {
        k: ExtK,
        rd: u8,
        rn: u8,
        rm: u8,
        rot: u8,
    },
    Par {
        op: ParOp,
        k: ParK,
        rd: u8,
        rn: u8,
        rm: u8,
    },
    Q {
        op: QOp,
        rd: u8,
        rn: u8,
        rm: u8,
    },
    Rev {
        k: RevK,
        rd: u8,
        rm: u8,
    },
    Clz {
        rd: u8,
        rm: u8,
    },
    Sel {
        rd: u8,
        rn: u8,
        rm: u8,
    },
    /// PKHBT (tb false, LSL) / PKHTB (tb true, ASR).
    Pkh {
        rd: u8,
        rn: u8,
        rm: u8,
        tb: bool,
        amt: u8,
    },

    // ---- branches
    /// B (cond 14 = always). Offset from PC (instruction address + 4).
    B {
        cond: u8,
        off: i32,
    },
    Bl {
        off: i32,
    },
    Bx {
        rm: u8,
    },
    Blx {
        rm: u8,
    },
    Cbz {
        nz: bool,
        rn: u8,
        off: u8,
    },
    Tb {
        h: bool,
        rn: u8,
        rm: u8,
    },

    // ---- loads and stores
    Ls {
        k: Lk,
        rt: u8,
        rn: u8,
        am: Am,
        unpriv: bool,
    },
    /// LDRD/STRD.
    Ld2 {
        load: bool,
        rt: u8,
        rt2: u8,
        rn: u8,
        am: Am,
    },
    /// LDREX{B,H} (size 1/2/4).
    Ldrex {
        size: u8,
        rt: u8,
        rn: u8,
        imm: u16,
    },
    Strex {
        size: u8,
        rd: u8,
        rt: u8,
        rn: u8,
        imm: u16,
    },
    Clrex,
    /// LDM/STM (db: decrement before; else increment after).
    Lsm {
        load: bool,
        db: bool,
        rn: u8,
        list: u16,
        wback: bool,
    },

    // ---- system
    Mrs {
        rd: u8,
        sysm: u8,
    },
    Msr {
        rn: u8,
        sysm: u8,
        mask: u8,
    },
    Cps {
        disable: bool,
        i: bool,
        f: bool,
    },
    Svc {
        imm: u8,
    },
    Bkpt {
        imm: u8,
    },
    It {
        firstcond: u8,
        mask: u8,
    },
    Hint(Hint),
    Barrier(Barrier),

    // ---- floating point (FPv4-SP)
    /// Three-register arithmetic on S registers.
    V3 {
        op: VOp,
        d: u8,
        n: u8,
        m: u8,
    },
    V2 {
        op: VUn,
        d: u8,
        m: u8,
    },
    VMovI {
        d: u8,
        imm: u32,
    },
    /// VCMP{E} Sd, Sm (zero: compare with +0.0).
    VCmp {
        d: u8,
        m: u8,
        e: bool,
        zero: bool,
    },
    /// VCVT{R}.S32/U32.F32 Sd, Sm.
    VCvtFI {
        d: u8,
        m: u8,
        signed: bool,
        rz: bool,
    },
    /// VCVT.F32.S32/U32 Sd, Sm.
    VCvtIF {
        d: u8,
        m: u8,
        signed: bool,
    },
    /// VCVT between F32 and fixed point in Sd (size16: 16-bit fixed).
    VCvtFx {
        d: u8,
        to_fixed: bool,
        unsigned: bool,
        size16: bool,
        fbits: u8,
    },
    /// VCVTB/VCVTT (top) between F32 and F16.
    VCvtH {
        d: u8,
        m: u8,
        to_half: bool,
        top: bool,
    },
    /// VMOV Rt <-> Sn.
    VMovRS {
        rt: u8,
        n: u8,
        to_core: bool,
    },
    /// VMOV Rt, Rt2 <-> Sm, Sm+1 (double: <-> Dm, `m` is then 2*Dm).
    VMovRRS {
        rt: u8,
        rt2: u8,
        m: u8,
        to_core: bool,
    },
    /// `VMOV Rt <-> Dd[x]`: `s` is the S register index (2d + x).
    VMovScalar {
        rt: u8,
        s: u8,
        to_core: bool,
    },
    /// VMRS Rt, FPSCR (rt == 15: APSR_nzcv).
    Vmrs {
        rt: u8,
    },
    Vmsr {
        rt: u8,
    },
    /// VLDR/VSTR: `d` = first S register; `words` = 1 or 2.
    Vldr {
        load: bool,
        d: u8,
        words: u8,
        rn: u8,
        imm: i32,
    },
    /// VLDM/VSTM/VPUSH/VPOP: `d` = first S register, `words` S registers; `wb_bytes` =
    /// write-back amount in bytes (imm8 * 4).
    Vlsm {
        load: bool,
        db: bool,
        wback: bool,
        rn: u8,
        d: u8,
        words: u8,
        wb_bytes: u16,
    },
}

/// One decoded instruction.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Decoded {
    pub op: Op,
    /// Length in bytes (2 or 4).
    pub len: u8,
    /// The encoding is UNPREDICTABLE in the ARM ARM; the core reports it.
    pub unpredictable: bool,
}

// TRLC-LINKS: REQ-SIM-001
#[inline]
fn d(op: Op, len: u8) -> Decoded {
    Decoded {
        op,
        len,
        unpredictable: false,
    }
}
// TRLC-LINKS: REQ-SIM-001
#[inline]
fn du(op: Op, len: u8, unp: bool) -> Decoded {
    Decoded {
        op,
        len,
        unpredictable: unp,
    }
}

// TRLC-LINKS: REQ-SIM-001
/// True if `hw` is the first halfword of a 32-bit instruction (A5.1).
#[inline]
pub fn is_32bit(hw: u16) -> bool {
    (hw >> 11) >= 0b11101
}

// TRLC-LINKS: REQ-SIM-001
/// DecodeImmShift (A7.4.2).
#[inline]
fn imm_shift(ty: u32, imm5: u32) -> (Shift, u8) {
    match ty {
        0 => (Shift::Lsl, imm5 as u8),
        1 => (Shift::Lsr, if imm5 == 0 { 32 } else { imm5 as u8 }),
        2 => (Shift::Asr, if imm5 == 0 { 32 } else { imm5 as u8 }),
        _ => {
            if imm5 == 0 {
                (Shift::Rrx, 1)
            } else {
                (Shift::Ror, imm5 as u8)
            }
        }
    }
}

// TRLC-LINKS: REQ-SIM-001
/// ThumbExpandImm_C (A5.3.2). Returns (imm32, carry code, unpredictable).
pub fn thumb_expand_imm(imm12: u32) -> (u32, u8, bool) {
    let imm8 = imm12 & 0xFF;
    if imm12 >> 10 == 0 {
        let v = match (imm12 >> 8) & 3 {
            0 => imm8,
            1 => (imm8 << 16) | imm8,
            2 => (imm8 << 24) | (imm8 << 8),
            _ => imm8 * 0x0101_0101,
        };
        (v, 0, (imm12 >> 8) & 3 != 0 && imm8 == 0)
    } else {
        let unrot = 0x80 | (imm12 & 0x7F);
        let v = unrot.rotate_right(imm12 >> 7);
        (v, if v >> 31 != 0 { 2 } else { 1 }, false)
    }
}

// TRLC-LINKS: REQ-SIM-001
/// VFPExpandImm for F32 (A6.4.1).
pub fn vfp_expand_imm32(imm8: u32) -> u32 {
    let sign = (imm8 >> 7) & 1;
    let b6 = (imm8 >> 6) & 1;
    let exp = ((b6 ^ 1) << 7) | (if b6 != 0 { 0x7C } else { 0 }) | ((imm8 >> 4) & 3);
    let frac = (imm8 & 0xF) << 19;
    (sign << 31) | (exp << 23) | frac
}

// TRLC-LINKS: REQ-SIM-001
/// Decode one instruction. `hw2` is ignored for 16-bit instructions.
pub fn decode(isa: Isa, hw1: u16, hw2: u16) -> Decoded {
    if is_32bit(hw1) {
        if isa.v7 {
            decode32(isa, hw1 as u32, hw2 as u32)
        } else {
            decode32_v6m(hw1 as u32, hw2 as u32)
        }
    } else {
        decode16(isa, hw1 as u32)
    }
}

// TRLC-LINKS: REQ-SIM-001
fn dp16(op: Dp, (rd, rn, rm): (u32, u32, u32)) -> Op {
    Op::DpR {
        op,
        s: S::NotIt,
        rd: rd as u8,
        rn: rn as u8,
        rm: rm as u8,
        sh: Shift::Lsl,
        amt: 0,
    }
}

// TRLC-LINKS: REQ-SIM-001
/// 16-bit Thumb (A5.2), by opcode bits 15-11.
fn decode16(isa: Isa, h: u32) -> Decoded {
    T16[(h >> 11) as usize](isa, h)
}

type Dec16 = fn(Isa, u32) -> Decoded;

/// 16-bit encodings by bits 15-11 (0b11101 and up are 32-bit prefixes).
const T16: [Dec16; 29] = [
    t16_mov_reg,
    t16_shift_imm,
    t16_shift_imm,
    t16_add_sub3,
    |_, h| d(dp16i(Dp::Mov, (r8(h), 0), h & 0xFF), 2),
    |_, h| t16_cmp_imm(h),
    |_, h| d(dp16i(Dp::Add, (r8(h), r8(h)), h & 0xFF), 2),
    |_, h| d(dp16i(Dp::Sub, (r8(h), r8(h)), h & 0xFF), 2),
    t16_dp_special,
    |_, h| t16_ldr_lit(h),
    |_, h| t16_ls_reg(h),
    |_, h| t16_ls_reg(h),
    |_, h| t16_ls_imm(h),
    |_, h| t16_ls_imm(h),
    |_, h| t16_ls_imm(h),
    |_, h| t16_ls_imm(h),
    |_, h| t16_ls_imm(h),
    |_, h| t16_ls_imm(h),
    |_, h| t16_ls_sp(h),
    |_, h| t16_ls_sp(h),
    |_, h| t16_adr(h),
    |_, h| t16_add_sp(h),
    decode16_misc,
    decode16_misc,
    |_, h| t16_stm(h),
    |_, h| t16_ldm(h),
    |_, h| t16_bcond(h),
    |_, h| t16_bcond(h),
    |_, h| t16_b(h),
];

// TRLC-LINKS: REQ-SIM-001
/// Register number in the 3-bit field at bit `sh` of `h` (below 8, so the low byte is exact).
fn reg3(h: u32, sh: u32) -> u8 {
    ((h >> sh) & 7).to_le_bytes()[0]
}
// TRLC-LINKS: REQ-SIM-001
fn r0(h: u32) -> u32 {
    h & 7
}
// TRLC-LINKS: REQ-SIM-001
fn r3(h: u32) -> u32 {
    (h >> 3) & 7
}
// TRLC-LINKS: REQ-SIM-001
fn r6(h: u32) -> u32 {
    (h >> 6) & 7
}
// TRLC-LINKS: REQ-SIM-001
fn r8(h: u32) -> u32 {
    (h >> 8) & 7
}

// TRLC-LINKS: REQ-SIM-001
/// 16-bit data processing with an immediate, flags set outside an IT block.
fn dp16i(op: Dp, (rd, rn): (u32, u32), imm: u32) -> Op {
    Op::DpI {
        op,
        s: S::NotIt,
        rd: rd as u8,
        rn: rn as u8,
        imm,
        c: 0,
    }
}

// TRLC-LINKS: REQ-SIM-001
/// A5.2.1 shift (immediate) LSL #0: MOV (register) T2 (MOVS Rd, Rm), UNPREDICTABLE in an IT
/// block.
fn t16_mov_reg(_: Isa, h: u32) -> Decoded {
    let imm5 = (h >> 6) & 31;
    d(
        Op::DpR {
            op: Dp::Mov,
            s: S::NotIt,
            rd: reg3(h, 0),
            rn: 0,
            rm: reg3(h, 3),
            sh: Shift::Lsl,
            amt: imm5 as u8,
        },
        2,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// A5.2.1 LSR/ASR (immediate).
fn t16_shift_imm(_: Isa, h: u32) -> Decoded {
    let (sh, amt) = imm_shift(h >> 11, (h >> 6) & 31);
    d(
        Op::DpR {
            op: Dp::Mov,
            s: S::NotIt,
            rd: reg3(h, 0),
            rn: 0,
            rm: reg3(h, 3),
            sh,
            amt,
        },
        2,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// A5.2.1 ADD/SUB (register or 3-bit immediate).
fn t16_add_sub3(_: Isa, h: u32) -> Decoded {
    let op = if h & (1 << 9) != 0 { Dp::Sub } else { Dp::Add };
    if h & (1 << 10) != 0 {
        d(dp16i(op, (r0(h), r3(h)), r6(h)), 2)
    } else {
        d(dp16(op, (r0(h), r3(h), r6(h))), 2)
    }
}

// TRLC-LINKS: REQ-SIM-001
fn t16_cmp_imm(h: u32) -> Decoded {
    d(
        Op::DpI {
            op: Dp::Cmp,
            s: S::Yes,
            rd: 0,
            rn: reg3(h, 8),
            imm: h & 0xFF,
            c: 0,
        },
        2,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// A5.2.2 data processing, or A5.2.3 special data and branch/exchange.
fn t16_dp_special(isa: Isa, h: u32) -> Decoded {
    if h & (1 << 10) != 0 {
        return t16_special(isa, h);
    }
    d(DP16[((h >> 6) & 0xF) as usize](r0(h), r3(h)), 2)
}

/// A5.2.2 data processing by opcode, on (Rdn, Rm).
const DP16: [fn(u32, u32) -> Op; 16] = [
    |n, m| dp16(Dp::And, (n, n, m)),
    |n, m| dp16(Dp::Eor, (n, n, m)),
    |n, m| shr16(Shift::Lsl, n, m),
    |n, m| shr16(Shift::Lsr, n, m),
    |n, m| shr16(Shift::Asr, n, m),
    |n, m| dp16(Dp::Adc, (n, n, m)),
    |n, m| dp16(Dp::Sbc, (n, n, m)),
    |n, m| shr16(Shift::Ror, n, m),
    |n, m| test16(Dp::Tst, n, m),
    |n, m| Op::DpI {
        op: Dp::Rsb,
        s: S::NotIt,
        rd: n as u8,
        rn: m as u8,
        imm: 0,
        c: 0,
    },
    |n, m| test16(Dp::Cmp, n, m),
    |n, m| test16(Dp::Cmn, n, m),
    |n, m| dp16(Dp::Orr, (n, n, m)),
    |n, m| Op::Mul {
        s: S::NotIt,
        rd: n as u8,
        rn: m as u8,
        rm: n as u8,
    },
    |n, m| dp16(Dp::Bic, (n, n, m)),
    |n, m| dp16(Dp::Mvn, (n, 0, m)),
];

// TRLC-LINKS: REQ-SIM-001
/// Shift by register: Rdn = Rdn `sh` Rm.
fn shr16(sh: Shift, rdn: u32, rm: u32) -> Op {
    Op::ShR {
        s: S::NotIt,
        rd: rdn as u8,
        rn: rdn as u8,
        rm: rm as u8,
        sh,
    }
}

// TRLC-LINKS: REQ-SIM-001
/// TST/CMP/CMN (register): flags only.
fn test16(op: Dp, rn: u32, rm: u32) -> Op {
    Op::DpR {
        op,
        s: S::Yes,
        rd: 0,
        rn: rn as u8,
        rm: rm as u8,
        sh: Shift::Lsl,
        amt: 0,
    }
}

// TRLC-LINKS: REQ-SIM-001
/// A5.2.3 special data and branch/exchange: high register ADD/CMP/MOV, BX/BLX.
fn t16_special(isa: Isa, h: u32) -> Decoded {
    let dn = ((h >> 4) & 8) | r0(h);
    let rm = (h >> 3) & 0xF;
    match (h >> 8) & 3 {
        0 => t16_add_high(isa, dn, rm),
        1 => t16_cmp_high(dn, rm),
        2 => d(
            Op::DpR {
                op: Dp::Mov,
                s: S::No,
                rd: dn as u8,
                rn: 0,
                rm: rm as u8,
                sh: Shift::Lsl,
                amt: 0,
            },
            2,
        ),
        _ => t16_bx(h, rm),
    }
}

// TRLC-LINKS: REQ-SIM-001
/// BX / BLX (register).
fn t16_bx(h: u32, rm: u32) -> Decoded {
    let unp = h & 7 != 0;
    if h & (1 << 7) != 0 {
        du(Op::Blx { rm: rm as u8 }, 2, unp || rm == 15)
    } else {
        du(Op::Bx { rm: rm as u8 }, 2, unp)
    }
}

// TRLC-LINKS: REQ-SIM-001
/// CMP (register) T2: UNPREDICTABLE with two low registers or the PC.
fn t16_cmp_high(dn: u32, rm: u32) -> Decoded {
    let low = dn < 8 && rm < 8;
    let unp = low || dn == 15 || rm == 15;
    du(test16(Dp::Cmp, dn, rm), 2, unp)
}

// TRLC-LINKS: REQ-SIM-001
/// ADD (register) T2 / ADD (SP plus register).
fn t16_add_high(isa: Isa, dn: u32, rm: u32) -> Decoded {
    let both_pc = dn == 15 && rm == 15;
    let v6_low = !isa.v7 && dn < 8 && rm < 8;
    du(
        Op::DpR {
            op: Dp::Add,
            s: S::No,
            rd: dn as u8,
            rn: dn as u8,
            rm: rm as u8,
            sh: Shift::Lsl,
            amt: 0,
        },
        2,
        both_pc || v6_low,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// A 16-bit load/store `k` of Rt with base `rn` and addressing `am`.
fn ls16(k: Lk, (rt, rn): (u32, u32), am: Am) -> Decoded {
    d(
        Op::Ls {
            k,
            rt: rt as u8,
            rn: rn as u8,
            am,
            unpriv: false,
        },
        2,
    )
}

// TRLC-LINKS: REQ-SIM-001
fn t16_ldr_lit(h: u32) -> Decoded {
    ls16(Lk::Ldr, (r8(h), 15), Am::Lit(((h & 0xFF) << 2) as i32))
}

// TRLC-LINKS: REQ-SIM-001
/// A5.2.4 load/store, register offset.
fn t16_ls_reg(h: u32) -> Decoded {
    const K: [Lk; 8] = [
        Lk::Str,
        Lk::Strh,
        Lk::Strb,
        Lk::Ldrsb,
        Lk::Ldr,
        Lk::Ldrh,
        Lk::Ldrb,
        Lk::Ldrsh,
    ];
    let k = K[((h >> 9) & 7) as usize];
    ls16(k, (r0(h), r3(h)), Am::Reg(reg3(h, 6), 0))
}

// TRLC-LINKS: REQ-SIM-001
/// Load/store word, byte or halfword with a scaled 5-bit immediate offset.
fn t16_ls_imm(h: u32) -> Decoded {
    let imm5 = (h >> 6) & 31;
    let load = h & (1 << 11) != 0;
    let (k, imm) = match h >> 12 {
        0b0110 => (if load { Lk::Ldr } else { Lk::Str }, imm5 << 2),
        0b0111 => (if load { Lk::Ldrb } else { Lk::Strb }, imm5),
        _ => (if load { Lk::Ldrh } else { Lk::Strh }, imm5 << 1),
    };
    ls16(k, (r0(h), r3(h)), Am::Off(imm as i32))
}

// TRLC-LINKS: REQ-SIM-001
/// Load/store word SP-relative.
fn t16_ls_sp(h: u32) -> Decoded {
    let k = if h & (1 << 11) != 0 { Lk::Ldr } else { Lk::Str };
    ls16(k, (r8(h), 13), Am::Off(((h & 0xFF) << 2) as i32))
}

// TRLC-LINKS: REQ-SIM-001
fn t16_adr(h: u32) -> Decoded {
    d(
        Op::Adr {
            rd: reg3(h, 8),
            imm: ((h & 0xFF) << 2) as i32,
        },
        2,
    )
}

// TRLC-LINKS: REQ-SIM-001
fn t16_add_sp(h: u32) -> Decoded {
    d(
        Op::DpI {
            op: Dp::Add,
            s: S::No,
            rd: reg3(h, 8),
            rn: 13,
            imm: (h & 0xFF) << 2,
            c: 0,
        },
        2,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// STM (increment after, writeback).
fn t16_stm(h: u32) -> Decoded {
    let list = (h & 0xFF) as u16;
    du(
        Op::Lsm {
            load: false,
            db: false,
            rn: reg3(h, 8),
            list,
            wback: true,
        },
        2,
        list == 0,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// LDM: writeback unless the base is in the list.
fn t16_ldm(h: u32) -> Decoded {
    let list = (h & 0xFF) as u16;
    let wback = list & (1 << r8(h)) == 0;
    du(
        Op::Lsm {
            load: true,
            db: false,
            rn: reg3(h, 8),
            list,
            wback,
        },
        2,
        list == 0,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// Conditional branch, UDF (cond 14), SVC (cond 15).
fn t16_bcond(h: u32) -> Decoded {
    let cond = (h >> 8) & 0xF;
    let imm8 = h & 0xFF;
    match cond {
        14 => d(Op::Undef, 2),
        15 => d(Op::Svc { imm: imm8 as u8 }, 2),
        _ => d(
            Op::B {
                cond: cond as u8,
                off: ((imm8 as i8) as i32) << 1,
            },
            2,
        ),
    }
}

// TRLC-LINKS: REQ-SIM-001
fn t16_b(h: u32) -> Decoded {
    let off = (((h & 0x7FF) << 21) as i32) >> 20;
    d(Op::B { cond: 14, off }, 2)
}

// TRLC-LINKS: REQ-SIM-001
/// A5.2.5 miscellaneous 16-bit instructions, by opcode bits 11-9 and 8 (h bits 11-8).
fn decode16_misc(isa: Isa, h: u32) -> Decoded {
    MISC16[((h >> 8) & 0xF) as usize](isa, h)
}

/// A5.2.5 by bits 11-8.
const MISC16: [Dec16; 16] = [
    |_, h| t16_sp_adjust(h),
    t16_cbz,
    |_, h| t16_extend(h),
    t16_cbz,
    |_, h| t16_push(h),
    |_, h| t16_push(h),
    t16_cps,
    |_, _| d(Op::Undef, 2),
    |_, _| d(Op::Undef, 2),
    t16_cbz,
    |_, h| t16_rev(h),
    t16_cbz,
    |_, h| t16_pop(h),
    |_, h| t16_pop(h),
    |_, h| {
        d(
            Op::Bkpt {
                imm: (h & 0xFF) as u8,
            },
            2,
        )
    },
    t16_it_hint,
];

// TRLC-LINKS: REQ-SIM-001
/// ADD/SUB SP, SP, #imm7 x 4.
fn t16_sp_adjust(h: u32) -> Decoded {
    let op = if h & (1 << 7) != 0 { Dp::Sub } else { Dp::Add };
    d(
        Op::DpI {
            op,
            s: S::No,
            rd: 13,
            rn: 13,
            imm: (h & 0x7F) << 2,
            c: 0,
        },
        2,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// CBZ/CBNZ (Armv7-M).
fn t16_cbz(isa: Isa, h: u32) -> Decoded {
    if !isa.v7 {
        return d(Op::Undef, 2);
    }
    let off = ((((h >> 9) & 1) << 6) | (((h >> 3) & 31) << 1)) as u8;
    d(
        Op::Cbz {
            nz: h & (1 << 11) != 0,
            rn: reg3(h, 0),
            off,
        },
        2,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// SXTH, SXTB, UXTH, UXTB.
fn t16_extend(h: u32) -> Decoded {
    const K: [ExtK; 4] = [ExtK::Sxth, ExtK::Sxtb, ExtK::Uxth, ExtK::Uxtb];
    d(
        Op::Ext {
            k: K[((h >> 6) & 3) as usize],
            rd: reg3(h, 0),
            rn: 15,
            rm: reg3(h, 3),
            rot: 0,
        },
        2,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// PUSH (register list with LR).
fn t16_push(h: u32) -> Decoded {
    let list = ((h & 0xFF) | ((h & 0x100) << 6)) as u16;
    du(
        Op::Lsm {
            load: false,
            db: true,
            rn: 13,
            list,
            wback: true,
        },
        2,
        list == 0,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// POP (register list with PC).
fn t16_pop(h: u32) -> Decoded {
    let list = ((h & 0xFF) | ((h & 0x100) << 7)) as u16;
    du(
        Op::Lsm {
            load: true,
            db: false,
            rn: 13,
            list,
            wback: true,
        },
        2,
        list == 0,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// CPS (opcode 0110011); the rest of its group is UNDEFINED. Armv6-M has no FAULTMASK: the F
/// flag is ignored.
fn t16_cps(isa: Isa, h: u32) -> Decoded {
    if (h >> 5) & 0x7F != 0b0110011 {
        return d(Op::Undef, 2);
    }
    let i = h & 2 != 0;
    let f = h & 1 != 0;
    let none = !i && !f;
    let v6_f = f && !isa.v7;
    let unp = h & 0xC != 0 || none || v6_f;
    du(
        Op::Cps {
            disable: h & 0x10 != 0,
            i,
            f: f && isa.v7,
        },
        2,
        unp,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// REV, REV16, REVSH (opcode 1010 10x is UNDEFINED).
fn t16_rev(h: u32) -> Decoded {
    let k = match (h >> 6) & 3 {
        0 => RevK::Rev,
        1 => RevK::Rev16,
        2 => return d(Op::Undef, 2),
        _ => RevK::Revsh,
    };
    d(
        Op::Rev {
            k,
            rd: reg3(h, 0),
            rm: reg3(h, 3),
        },
        2,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// Hint by its opcode (unallocated hints execute as NOP).
fn hint(op: u32) -> Hint {
    match op {
        1 => Hint::Yield,
        2 => Hint::Wfe,
        3 => Hint::Wfi,
        4 => Hint::Sev,
        _ => Hint::Nop,
    }
}

// TRLC-LINKS: REQ-SIM-001
/// IT (Armv7-M), or a hint.
fn t16_it_hint(isa: Isa, h: u32) -> Decoded {
    let op_a = (h >> 4) & 0xF;
    let op_b = h & 0xF;
    if op_b == 0 {
        return d(Op::Hint(hint(op_a)), 2);
    }
    if !isa.v7 {
        return d(Op::Undef, 2);
    }
    let unp = op_a == 15 || (op_a == 14 && op_b.count_ones() != 1);
    du(
        Op::It {
            firstcond: op_a as u8,
            mask: op_b as u8,
        },
        2,
        unp,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// Armv6-M 32-bit instructions: BL, MSR, MRS, DMB, DSB, ISB, UDF.W (DDI 0419E A5.3).
fn decode32_v6m(h1: u32, h2: u32) -> Decoded {
    let isa = Isa {
        v7: false,
        dsp: false,
        fpu: false,
    };
    if (h1 >> 11) == 0b11110 && h2 & 0x8000 != 0 {
        let r = decode32_branch(isa, h1, h2);
        match r.op {
            Op::Bl { .. } | Op::Msr { .. } | Op::Mrs { .. } | Op::Barrier(_) | Op::Undef => {
                return r
            }
            _ => {}
        }
    }
    d(Op::Undef, 4)
}

// TRLC-LINKS: REQ-SIM-001
/// 32-bit Thumb (A5.3, Table A5-9).
fn decode32(isa: Isa, h1: u32, h2: u32) -> Decoded {
    let op2 = (h1 >> 4) & 0x7F;
    let table: &[(u32, u32, Dec32)] = match (h1 >> 11) & 3 {
        0b01 => &T32_01,
        0b10 => return decode32_10(isa, h1, h2),
        _ => &T32_11,
    };
    match table.iter().find(|e| op2 & e.0 == e.1) {
        Some(e) => (e.2)(isa, h1, h2),
        None => d(Op::Undef, 4),
    }
}

type Dec32 = fn(Isa, u32, u32) -> Decoded;

/// op1 = 01 by op2 (mask, value): load/store multiple, dual/exclusive, data processing
/// (shifted register), coprocessor.
const T32_01: [(u32, u32, Dec32); 4] = [
    (0x64, 0x00, |_, h1, h2| decode32_ldm(h1, h2)),
    (0x64, 0x04, |_, h1, h2| decode32_dual(h1, h2)),
    (0x60, 0x20, decode32_dp_shreg),
    (0, 0, decode32_cop),
];

/// op1 = 11 by op2 (mask, value): stores, loads, data processing (register), multiplies,
/// coprocessor; otherwise UNDEFINED.
const T32_11: [(u32, u32, Dec32); 9] = [
    (0x71, 0x00, |_, h1, h2| decode32_store(h1, h2)),
    (0x67, 0x01, |_, h1, h2| decode32_load(h1, h2, 0)),
    (0x67, 0x03, |_, h1, h2| decode32_load(h1, h2, 1)),
    (0x67, 0x05, |_, h1, h2| decode32_load(h1, h2, 2)),
    (0x67, 0x07, |_, _, _| d(Op::Undef, 4)),
    (0x70, 0x20, decode32_dp_reg),
    (0x78, 0x30, decode32_mul),
    (0x78, 0x38, decode32_mull),
    (0x40, 0x40, decode32_cop),
];

// TRLC-LINKS: REQ-SIM-001
/// op1 = 10: branches and miscellaneous control, data processing (modified or plain
/// immediate).
fn decode32_10(isa: Isa, h1: u32, h2: u32) -> Decoded {
    if h2 & 0x8000 != 0 {
        decode32_branch(isa, h1, h2)
    } else if h1 & (1 << 9) == 0 {
        decode32_dp_modimm(h1, h2)
    } else {
        decode32_dp_plain(isa, h1, h2)
    }
}

// TRLC-LINKS: REQ-SIM-001, REQ-SIM-009
/// True if any of the conditions holds (an UNPREDICTABLE condition list).
fn any(conds: &[bool]) -> bool {
    conds.contains(&true)
}

// TRLC-LINKS: REQ-SIM-001
/// A5.3.5 load/store multiple.
fn decode32_ldm(h1: u32, h2: u32) -> Decoded {
    let op = (h1 >> 7) & 3;
    let w = h1 & (1 << 5) != 0;
    let load = h1 & (1 << 4) != 0;
    let rn = (h1 & 0xF) as u8;
    let list = h2 as u16;
    if op != 0b01 && op != 0b10 {
        return d(Op::Undef, 4);
    }
    let base_written = w && list & (1 << rn) != 0;
    let common = [rn == 15, list.count_ones() < 2, base_written];
    // STM / STMDB / PUSH: PC and SP not allowed in the list; LDM: SP not, PC and LR not both
    let list_unp = if load {
        list & 0x2000 != 0 || list & 0xC000 == 0xC000
    } else {
        list & 0xA000 != 0
    };
    du(
        Op::Lsm {
            load,
            db: op == 2,
            rn,
            list,
            wback: w,
        },
        4,
        any(&common) || list_unp,
    )
}

/// The fields of a load/store dual or exclusive: Rn, Rt, Rt2 (Rd), imm8.
struct DualRegs {
    rn: u8,
    rt: u8,
    rt2: u8,
    imm8: u32,
}

// TRLC-LINKS: REQ-SIM-001, REQ-SIM-009
fn bad_reg(r: u8) -> bool {
    r == 13 || r == 15
}

// TRLC-LINKS: REQ-SIM-001
/// A5.3.6 load/store dual or exclusive, table branch.
fn decode32_dual(h1: u32, h2: u32) -> Decoded {
    let op1 = (h1 >> 7) & 3;
    let op2 = (h1 >> 4) & 3;
    let r = DualRegs {
        rn: (h1 & 0xF) as u8,
        rt: (h2 >> 12) as u8,
        rt2: ((h2 >> 8) & 0xF) as u8,
        imm8: h2 & 0xFF,
    };
    match (op1, op2) {
        (0, 0) => t32_strex(&r),
        (0, 1) => {
            let unp = any(&[bad_reg(r.rt), r.rn == 15, r.rt2 != 15]);
            du(
                Op::Ldrex {
                    size: 4,
                    rt: r.rt,
                    rn: r.rn,
                    imm: (r.imm8 << 2) as u16,
                },
                4,
                unp,
            )
        }
        (1, 0) => t32_strex_bh(&r, h2),
        (1, 1) => t32_tb_ldrex_bh(&r, h2),
        _ => t32_ldrd_strd(&r, h1),
    }
}

// TRLC-LINKS: REQ-SIM-001
/// STREX (word).
fn t32_strex(r: &DualRegs) -> Decoded {
    let rd = r.rt2;
    let unp = any(&[
        bad_reg(rd),
        bad_reg(r.rt),
        r.rn == 15,
        rd == r.rn,
        rd == r.rt,
    ]);
    du(
        Op::Strex {
            size: 4,
            rd,
            rt: r.rt,
            rn: r.rn,
            imm: (r.imm8 << 2) as u16,
        },
        4,
        unp,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// STREXB / STREXH.
fn t32_strex_bh(r: &DualRegs, h2: u32) -> Decoded {
    let rd = (h2 & 0xF) as u8;
    let size = match (h2 >> 4) & 0xF {
        4 => 1,
        5 => 2,
        _ => return d(Op::Undef, 4),
    };
    let unp = any(&[
        bad_reg(rd),
        bad_reg(r.rt),
        r.rn == 15,
        rd == r.rn,
        rd == r.rt,
        r.rt2 != 15,
    ]);
    du(
        Op::Strex {
            size,
            rd,
            rt: r.rt,
            rn: r.rn,
            imm: 0,
        },
        4,
        unp,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// TBB/TBH, LDREXB/LDREXH.
fn t32_tb_ldrex_bh(r: &DualRegs, h2: u32) -> Decoded {
    let rm = (h2 & 0xF) as u8;
    let op3 = (h2 >> 4) & 0xF;
    match op3 {
        0 | 1 => {
            let unp = any(&[r.rn == 13, bad_reg(rm), (h2 >> 8) != 0xF0]);
            du(
                Op::Tb {
                    h: op3 == 1,
                    rn: r.rn,
                    rm,
                },
                4,
                unp,
            )
        }
        4 | 5 => {
            let unp = any(&[bad_reg(r.rt), r.rn == 15, (h2 & 0xF0F) != 0xF0F]);
            du(
                Op::Ldrex {
                    size: if op3 == 4 { 1 } else { 2 },
                    rt: r.rt,
                    rn: r.rn,
                    imm: 0,
                },
                4,
                unp,
            )
        }
        _ => d(Op::Undef, 4),
    }
}

// TRLC-LINKS: REQ-SIM-001
/// LDRD/STRD (immediate / literal): P = h1<8>, U = h1<7>, W = h1<5>.
fn t32_ldrd_strd(r: &DualRegs, h1: u32) -> Decoded {
    let w = h1 & (1 << 5) != 0;
    let load = h1 & (1 << 4) != 0;
    let am = dual_am(h1, r.rn, r.imm8);
    let (rn, rt, rt2) = (r.rn, r.rt, r.rt2);
    let wb_overlap = w && (rn == rt || rn == rt2);
    let unp = if load {
        any(&[
            wb_overlap,
            bad_reg(rt),
            bad_reg(rt2),
            rt == rt2,
            rn == 15 && w,
        ])
    } else {
        any(&[wb_overlap, rn == 15, bad_reg(rt), bad_reg(rt2)])
    };
    du(
        Op::Ld2 {
            load,
            rt,
            rt2,
            rn,
            am,
        },
        4,
        unp,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// The addressing mode of LDRD/STRD: literal (load from PC), post-indexed, pre-indexed or
/// offset.
fn dual_am(h1: u32, rn: u8, imm8: u32) -> Am {
    let p = h1 & (1 << 8) != 0;
    let u = h1 & (1 << 7) != 0;
    let w = h1 & (1 << 5) != 0;
    let load = h1 & (1 << 4) != 0;
    let imm = (imm8 << 2) as i32;
    let imm = if u { imm } else { -imm };
    if load && rn == 15 {
        Am::Lit(imm)
    } else if !p {
        Am::Post(imm)
    } else if w {
        Am::Pre(imm)
    } else {
        Am::Off(imm)
    }
}

// TRLC-LINKS: REQ-SIM-001
/// The operation of a 32-bit data-processing opcode and whether the encoding is
/// UNPREDICTABLE (Rd == 15 without S selects the flag-setting test form).
fn dp_from(op4: u32, (rn, rd): (u32, u32), s: bool) -> Option<(Dp, bool)> {
    let t = |plain: Dp, test: Dp| Some(dp_test_form((plain, test), rd, s));
    match op4 {
        0b0000 => t(Dp::And, Dp::Tst),
        0b0001 => Some((Dp::Bic, false)),
        0b0010 => Some((pc_selects(rn, (Dp::Orr, Dp::Mov)), false)),
        0b0011 => Some((pc_selects(rn, (Dp::Orn, Dp::Mvn)), false)),
        0b0100 => t(Dp::Eor, Dp::Teq),
        0b1000 => t(Dp::Add, Dp::Cmn),
        _ => dp_from_arith(op4, t),
    }
}

// TRLC-LINKS: REQ-SIM-001
/// Rn = PC selects the move form of ORR/ORN.
fn pc_selects(rn: u32, (plain, mov): (Dp, Dp)) -> Dp {
    if rn == 15 {
        mov
    } else {
        plain
    }
}

// TRLC-LINKS: REQ-SIM-001
/// Rd = PC selects the flag-setting test form (UNPREDICTABLE without S).
fn dp_test_form((plain, test): (Dp, Dp), rd: u32, s: bool) -> (Dp, bool) {
    if rd == 15 {
        (test, !s)
    } else {
        (plain, false)
    }
}

// TRLC-LINKS: REQ-SIM-001
/// The arithmetic half of [`dp_from`]; `t` picks the plain or test form.
fn dp_from_arith(op4: u32, t: impl Fn(Dp, Dp) -> Option<(Dp, bool)>) -> Option<(Dp, bool)> {
    match op4 {
        0b1010 => Some((Dp::Adc, false)),
        0b1011 => Some((Dp::Sbc, false)),
        0b1101 => t(Dp::Sub, Dp::Cmp),
        0b1110 => Some((Dp::Rsb, false)),
        _ => None,
    }
}

// TRLC-LINKS: REQ-SIM-001, REQ-SIM-009
/// Register restrictions of 32-bit data-processing (A5.1.3).
fn dp_regs_unpredictable(op: Dp, (rd, rn, rm): (u32, u32, u32)) -> bool {
    let bad = |r: u32| r == 13 || r == 15;
    match op {
        Dp::Tst | Dp::Teq | Dp::Cmp | Dp::Cmn => dp_test_regs_unpredictable(op, (rn, rm)),
        Dp::Mov | Dp::Mvn => {
            let mvn_sp = op == Dp::Mvn && (rd == 13 || rm == 13);
            any(&[rd == 15, rm == 15, mvn_sp])
        }
        Dp::Add | Dp::Sub => any(&[rd == 13 && rn != 13, rd == 15, rn == 15, bad(rm)]),
        _ => any(&[bad(rd), bad(rn), bad(rm)]),
    }
}

// TRLC-LINKS: REQ-SIM-001, REQ-SIM-009
/// Register restrictions of TST/TEQ and CMP/CMN (register).
fn dp_test_regs_unpredictable(op: Dp, (rn, rm): (u32, u32)) -> bool {
    let bad = |r: u32| r == 13 || r == 15;
    if matches!(op, Dp::Tst | Dp::Teq) {
        bad(rn) || bad(rm)
    } else {
        rn == 15 || bad(rm)
    }
}

// TRLC-LINKS: REQ-SIM-001
/// A5.3.11 data processing (shifted register).
fn decode32_dp_shreg(isa: Isa, h1: u32, h2: u32) -> Decoded {
    let op4 = (h1 >> 5) & 0xF;
    let s = h1 & (1 << 4) != 0;
    let rn = h1 & 0xF;
    let rd = (h2 >> 8) & 0xF;
    let rm = h2 & 0xF;
    let imm5 = ((h2 >> 10) & 0x1C) | ((h2 >> 6) & 3);
    let ty = (h2 >> 4) & 3;
    if op4 == 0b0110 {
        return t32_pkh(isa, h1, h2);
    }
    let Some((op, unp)) = dp_from(op4, (rn, rd), s) else {
        return d(Op::Undef, 4);
    };
    let (sh, amt) = imm_shift(ty, imm5);
    let unp = any(&[
        unp,
        dp_regs_unpredictable(op, (rd, rn, rm)),
        h2 & 0x8000 != 0,
    ]);
    let s = if s { S::Yes } else { S::No };
    du(
        Op::DpR {
            op,
            s,
            rd: rd as u8,
            rn: rn as u8,
            rm: rm as u8,
            sh,
            amt,
        },
        4,
        unp,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// PKHBT/PKHTB (DSP).
fn t32_pkh(isa: Isa, h1: u32, h2: u32) -> Decoded {
    if !isa.dsp {
        return d(Op::Undef, 4);
    }
    let s = h1 & (1 << 4) != 0;
    let (rn, rd, rm) = (h1 & 0xF, (h2 >> 8) & 0xF, h2 & 0xF);
    let imm5 = ((h2 >> 10) & 0x1C) | ((h2 >> 6) & 3);
    let tb = h2 & (1 << 5) != 0;
    let (_, amt) = imm_shift(if tb { 2 } else { 0 }, imm5);
    let bad = [rd, rn, rm].iter().any(|&r| r == 13 || r == 15);
    let unp = any(&[s, h2 & (1 << 4) != 0, h2 & 0x8000 != 0, bad]);
    du(
        Op::Pkh {
            rd: rd as u8,
            rn: rn as u8,
            rm: rm as u8,
            tb,
            amt,
        },
        4,
        unp,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// A5.3.1 data processing (modified immediate).
fn decode32_dp_modimm(h1: u32, h2: u32) -> Decoded {
    let op4 = (h1 >> 5) & 0xF;
    let s = h1 & (1 << 4) != 0;
    let rn = h1 & 0xF;
    let rd = (h2 >> 8) & 0xF;
    let imm12 = ((h1 >> 10) & 1) << 11 | ((h2 >> 12) & 7) << 8 | (h2 & 0xFF);
    let Some((op, unp)) = dp_from(op4, (rn, rd), s) else {
        return d(Op::Undef, 4);
    };
    let (imm, c, u2) = thumb_expand_imm(imm12);
    let unp = any(&[unp, u2, dp_imm_regs_unpredictable(op, (rd, rn))]);
    let s = if s { S::Yes } else { S::No };
    du(
        Op::DpI {
            op,
            s,
            rd: rd as u8,
            rn: rn as u8,
            imm,
            c,
        },
        4,
        unp,
    )
}

// TRLC-LINKS: REQ-SIM-001, REQ-SIM-009
/// Register restrictions of 32-bit data-processing with an immediate (A5.1.3).
fn dp_imm_regs_unpredictable(op: Dp, (rd, rn): (u32, u32)) -> bool {
    let bad = |r: u32| r == 13 || r == 15;
    match op {
        Dp::Tst | Dp::Teq => bad(rn),
        Dp::Cmp | Dp::Cmn => rn == 15,
        Dp::Mov | Dp::Mvn => bad(rd),
        Dp::Add | Dp::Sub => any(&[rd == 13 && rn != 13, rd == 15, rn == 15]),
        _ => bad(rd) || bad(rn),
    }
}

/// Fields of a plain binary immediate encoding.
struct PlainImm {
    op: u32,
    rn: u8,
    rd: u8,
    imm12: u32,
    imm5: u32,
    /// Rd is SP/PC, or a should-be-zero bit of a saturate/bit-field encoding is set
    unp_rd: bool,
}

impl PlainImm {
    // TRLC-LINKS: REQ-SIM-001
    fn new(h1: u32, h2: u32) -> PlainImm {
        let op = (h1 >> 4) & 0x1F;
        let rd = ((h2 >> 8) & 0xF) as u8;
        // Saturate and bit-field encodings have (0) at h1<10> and h2<5>.
        let sbz = op >= 0b10000 && (h1 & (1 << 10) != 0 || h2 & (1 << 5) != 0);
        PlainImm {
            op,
            rn: (h1 & 0xF) as u8,
            rd,
            imm12: ((h1 >> 10) & 1) << 11 | ((h2 >> 12) & 7) << 8 | (h2 & 0xFF),
            imm5: ((h2 >> 10) & 0x1C) | ((h2 >> 6) & 3),
            unp_rd: bad_reg(rd) || sbz,
        }
    }
}

// TRLC-LINKS: REQ-SIM-001
/// A5.3.3 data processing (plain binary immediate).
fn decode32_dp_plain(isa: Isa, h1: u32, h2: u32) -> Decoded {
    let f = PlainImm::new(h1, h2);
    let (op, rd) = (f.op, f.rd);
    let imm16 = (((h1 & 0xF) << 12) | f.imm12) as u16;
    match op {
        0b00000 | 0b01010 => t32_addw_subw(&f),
        0b00100 => du(Op::Movw { rd, imm: imm16 }, 4, f.unp_rd),
        0b01100 => du(Op::Movt { rd, imm: imm16 }, 4, f.unp_rd),
        0b10000 | 0b10010 | 0b11000 | 0b11010 => t32_sat(isa, &f, h2),
        0b10100 | 0b11100 => t32_bfx(&f, h2),
        0b10110 => t32_bfi(&f, h2),
        _ => d(Op::Undef, 4),
    }
}

// TRLC-LINKS: REQ-SIM-001
/// SBFX/UBFX.
fn t32_bfx(f: &PlainImm, h2: u32) -> Decoded {
    let width = (h2 & 0x1F) as u8 + 1;
    let lsb = f.imm5 as u8;
    let unp = any(&[f.unp_rd, bad_reg(f.rn), lsb as u32 + width as u32 > 32]);
    let signed = f.op == 0b10100;
    let (rd, rn) = (f.rd, f.rn);
    du(
        Op::Bfx {
            signed,
            rd,
            rn,
            lsb,
            width,
        },
        4,
        unp,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// BFI/BFC.
fn t32_bfi(f: &PlainImm, h2: u32) -> Decoded {
    let msb = (h2 & 0x1F) as u8;
    let lsb = f.imm5 as u8;
    let unp = any(&[f.unp_rd, f.rn == 13, msb < lsb]);
    let (rd, rn) = (f.rd, f.rn);
    du(Op::Bfi { rd, rn, lsb, msb }, 4, unp)
}

// TRLC-LINKS: REQ-SIM-001
/// ADDW/SUBW, or ADR with Rn = PC.
fn t32_addw_subw(f: &PlainImm) -> Decoded {
    let sub = f.op == 0b01010;
    let (rd, rn) = (f.rd, f.rn);
    if rn == 15 {
        let imm = f.imm12 as i32;
        let imm = if sub { -imm } else { imm };
        return du(Op::Adr { rd, imm }, 4, f.unp_rd);
    }
    let unp = rd == 15 || (rd == 13 && rn != 13);
    du(
        Op::DpI {
            op: if sub { Dp::Sub } else { Dp::Add },
            s: S::No,
            rd,
            rn,
            imm: f.imm12,
            c: 0,
        },
        4,
        unp,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// SSAT/USAT, and SSAT16/USAT16 (DSP) for ASR #0.
fn t32_sat(isa: Isa, f: &PlainImm, h2: u32) -> Decoded {
    let unsigned = f.op & 0b01000 != 0;
    let asr = f.op & 0b00010 != 0;
    let sat_imm = (h2 & 0x1F) as u8;
    let (rd, rn) = (f.rd, f.rn);
    let unp = any(&[f.unp_rd, bad_reg(rn), h2 & (1 << 5) != 0]);
    if !asr || f.imm5 != 0 {
        let sat = if unsigned { sat_imm } else { sat_imm + 1 };
        let (_, amt) = imm_shift(if asr { 2 } else { 0 }, f.imm5);
        return du(
            Op::Sat {
                unsigned,
                rd,
                rn,
                sat,
                asr,
                amt,
            },
            4,
            unp,
        );
    }
    if !isa.dsp {
        return d(Op::Undef, 4);
    }
    t32_sat16((unsigned, sat_imm), (rd, rn), unp || h2 & 0x10 != 0)
}

// TRLC-LINKS: REQ-SIM-001
/// SSAT16/USAT16.
fn t32_sat16((unsigned, sat_imm): (bool, u8), (rd, rn): (u8, u8), unp: bool) -> Decoded {
    let sat = if unsigned {
        sat_imm & 0xF
    } else {
        (sat_imm & 0xF) + 1
    };
    du(
        Op::Sat16 {
            unsigned,
            rd,
            rn,
            sat,
        },
        4,
        unp,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// A5.3.4 branches and miscellaneous control.
fn decode32_branch(isa: Isa, h1: u32, h2: u32) -> Decoded {
    match (h2 >> 12) & 0b101 {
        0b000 => t32_bcond_misc(isa, h1, h2),
        // BLX (immediate) to Arm state: UNDEFINED in M profile.
        0b100 => d(Op::Undef, 4),
        _ => t32_b_bl(h1, h2),
    }
}

// TRLC-LINKS: REQ-SIM-001
/// B<c>.W, or miscellaneous control (op = 0111xxx).
fn t32_bcond_misc(isa: Isa, h1: u32, h2: u32) -> Decoded {
    let op = (h1 >> 4) & 0x7F;
    if op & 0x38 == 0x38 {
        return t32_misc_control(isa, op, (h1, h2));
    }
    let s = (h1 >> 10) & 1;
    let j1 = (h2 >> 13) & 1;
    let j2 = (h2 >> 11) & 1;
    let cond = ((h1 >> 6) & 0xF) as u8;
    let imm = (s << 20) | (j2 << 19) | (j1 << 18) | ((h1 & 0x3F) << 12) | ((h2 & 0x7FF) << 1);
    let off = ((imm << 11) as i32) >> 11;
    d(Op::B { cond, off }, 4)
}

// TRLC-LINKS: REQ-SIM-001
/// B.W / BL.
fn t32_b_bl(h1: u32, h2: u32) -> Decoded {
    let s = (h1 >> 10) & 1;
    let j1 = (h2 >> 13) & 1;
    let j2 = (h2 >> 11) & 1;
    let i1 = (j1 ^ s) ^ 1;
    let i2 = (j2 ^ s) ^ 1;
    let imm = (s << 24) | (i1 << 23) | (i2 << 22) | ((h1 & 0x3FF) << 12) | ((h2 & 0x7FF) << 1);
    let off = ((imm << 7) as i32) >> 7;
    if (h2 >> 12) & 0b100 != 0 {
        d(Op::Bl { off }, 4)
    } else {
        d(Op::B { cond: 14, off }, 4)
    }
}

// TRLC-LINKS: REQ-SIM-001
/// MSR, hints, barriers and CLREX, MRS.
fn t32_misc_control(isa: Isa, op: u32, (h1, h2): (u32, u32)) -> Decoded {
    match op {
        0b0111000 | 0b0111001 => t32_msr(isa, (h1 & 0xF) as u8, h2),
        0b0111010 => {
            if (h2 >> 8) & 7 != 0 {
                return d(Op::Undef, 4);
            }
            d(Op::Hint(hint(h2 & 0xFF)), 4)
        }
        0b0111011 => t32_barrier(isa, h2),
        0b0111110 | 0b0111111 => t32_mrs(isa, h2),
        _ => d(Op::Undef, 4),
    }
}

// TRLC-LINKS: REQ-SIM-001, REQ-SIM-009
/// A special register number the model knows (APSR..xPSR, MSP, PSP, PRIMASK..CONTROL).
fn sysm_valid(sysm: u8) -> bool {
    matches!(sysm, 0..=3 | 5..=9 | 16..=20)
}

// TRLC-LINKS: REQ-SIM-001
fn t32_msr(isa: Isa, rn: u8, h2: u32) -> Decoded {
    let mask = ((h2 >> 10) & 3) as u8;
    let sysm = (h2 & 0xFF) as u8;
    let v6_bad = !isa.v7 && (mask != 2 || matches!(sysm, 17..=19));
    let unp = any(&[
        mask == 0,
        mask != 2 && sysm > 3,
        bad_reg(rn),
        !sysm_valid(sysm),
        v6_bad,
    ]);
    du(Op::Msr { rn, sysm, mask }, 4, unp)
}

// TRLC-LINKS: REQ-SIM-001
fn t32_barrier(isa: Isa, h2: u32) -> Decoded {
    match (h2 >> 4) & 0xF {
        2 if isa.v7 => d(Op::Clrex, 4),
        4 => d(Op::Barrier(Barrier::Dsb), 4),
        5 => d(Op::Barrier(Barrier::Dmb), 4),
        6 => d(Op::Barrier(Barrier::Isb), 4),
        _ => d(Op::Undef, 4),
    }
}

// TRLC-LINKS: REQ-SIM-001
fn t32_mrs(isa: Isa, h2: u32) -> Decoded {
    let rd = ((h2 >> 8) & 0xF) as u8;
    let sysm = (h2 & 0xFF) as u8;
    let v6_bad = !isa.v7 && matches!(sysm, 17..=19);
    let unp = any(&[bad_reg(rd), !sysm_valid(sysm), v6_bad]);
    du(Op::Mrs { rd, sysm }, 4, unp)
}

// TRLC-LINKS: REQ-SIM-001
/// Post-indexed, pre-indexed (writeback) or offset addressing.
fn idx_am(p: bool, w: bool, imm: i32) -> Am {
    if !p {
        Am::Post(imm)
    } else if w {
        Am::Pre(imm)
    } else {
        Am::Off(imm)
    }
}

// TRLC-LINKS: REQ-SIM-001
/// A 32-bit load/store `k` of Rt with base Rn.
fn ls32((k, rt, rn): (Lk, u8, u8), (am, unpriv): (Am, bool), unp: bool) -> Decoded {
    du(
        Op::Ls {
            k,
            rt,
            rn,
            am,
            unpriv,
        },
        4,
        unp,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// A5.3.10 store single data item.
fn decode32_store(h1: u32, h2: u32) -> Decoded {
    let op1 = (h1 >> 5) & 7;
    let rn = (h1 & 0xF) as u8;
    let rt = (h2 >> 12) as u8;
    let Some(k) = store_kind(op1) else {
        return d(Op::Undef, 4);
    };
    if rn == 15 {
        return d(Op::Undef, 4);
    }
    let bad_rt = store_rt_bad(k, rt);
    if op1 & 4 != 0 {
        return ls32((k, rt, rn), (Am::Off((h2 & 0xFFF) as i32), false), bad_rt);
    }
    if h2 & (1 << 11) != 0 {
        return t32_store_imm8((k, rt, rn), h2, bad_rt);
    }
    if (h2 >> 6) & 0x3F != 0 {
        return d(Op::Undef, 4);
    }
    let rm = (h2 & 0xF) as u8;
    let am = Am::Reg(rm, ((h2 >> 4) & 3) as u8);
    ls32((k, rt, rn), (am, false), bad_rt || bad_reg(rm))
}

// TRLC-LINKS: REQ-SIM-001
fn store_kind(op1: u32) -> Option<Lk> {
    match op1 & 3 {
        0 => Some(Lk::Strb),
        1 => Some(Lk::Strh),
        2 => Some(Lk::Str),
        _ => None,
    }
}

// TRLC-LINKS: REQ-SIM-001, REQ-SIM-009
/// A store of Rt = PC, or of SP but by a word store, is UNPREDICTABLE.
fn store_rt_bad(k: Lk, rt: u8) -> bool {
    rt == 15 || (k != Lk::Str && rt == 13)
}

// TRLC-LINKS: REQ-SIM-001
/// The P, U, W bits and the signed offset of an 8-bit immediate load/store.
fn imm8_fields(h2: u32) -> (bool, bool, bool, i32) {
    let p = h2 & (1 << 10) != 0;
    let u = h2 & (1 << 9) != 0;
    let w = h2 & (1 << 8) != 0;
    let imm = (h2 & 0xFF) as i32;
    (p, u, w, if u { imm } else { -imm })
}

// TRLC-LINKS: REQ-SIM-001
/// P = 1, U = 1, W = 0: the unprivileged (LDRT/STRT) form.
fn is_unpriv(p: bool, u: bool, w: bool) -> bool {
    p && u && !w
}

// TRLC-LINKS: REQ-SIM-001
/// Store with an 8-bit immediate: unprivileged (STRT), indexed, or offset.
fn t32_store_imm8((k, rt, rn): (Lk, u8, u8), h2: u32, bad_rt: bool) -> Decoded {
    let (p, u, w, imm) = imm8_fields(h2);
    if is_unpriv(p, u, w) {
        return ls32((k, rt, rn), (Am::Off(imm), true), bad_rt);
    }
    if !p && !w {
        return d(Op::Undef, 4);
    }
    let unp = bad_rt || (w && rn == rt);
    ls32((k, rt, rn), (idx_am(p, w, imm), false), unp)
}

// TRLC-LINKS: REQ-SIM-001
/// A5.3.7/8/9 loads (size 0 byte, 1 halfword, 2 word).
fn decode32_load(h1: u32, h2: u32, size: u32) -> Decoded {
    let rn = (h1 & 0xF) as u8;
    let rt = (h2 >> 12) as u8;
    let Some(k) = load_kind(size, h1 & (1 << 8) != 0) else {
        return d(Op::Undef, 4);
    };
    // Rt == 15 for byte/halfword loads: preload / unallocated hints (NOP) or UNPREDICTABLE.
    let hint = rt == 15 && size != 2;
    let (am, unpriv, unp) = match load_addressing((h1, h2), (rn, rt), hint) {
        Ok(a) => a,
        Err(e) => return e,
    };
    if hint {
        return du(Op::Nop, 4, unp);
    }
    let unp = any(&[unp, size != 2 && rt == 13, unpriv && bad_reg(rt)]);
    ls32((k, rt, rn), (am, unpriv), unp)
}

// TRLC-LINKS: REQ-SIM-001
/// The load of `size` (0 byte, 1 halfword, 2 word), sign extended with `signed`.
fn load_kind(size: u32, signed: bool) -> Option<Lk> {
    match (size, signed) {
        (0, false) => Some(Lk::Ldrb),
        (0, true) => Some(Lk::Ldrsb),
        (1, false) => Some(Lk::Ldrh),
        (1, true) => Some(Lk::Ldrsh),
        (2, false) => Some(Lk::Ldr),
        _ => None,
    }
}

// TRLC-LINKS: REQ-SIM-001
/// The addressing of a load: (mode, unprivileged, UNPREDICTABLE), or the whole decoding
/// when the encoding ends there (UNDEFINED, or a preload hint).
fn load_addressing(
    (h1, h2): (u32, u32),
    (rn, rt): (u8, u8),
    hint: bool,
) -> Result<(Am, bool, bool), Decoded> {
    let u_imm12 = h1 & (1 << 7) != 0;
    if rn == 15 {
        let imm = (h2 & 0xFFF) as i32;
        return Ok((Am::Lit(if u_imm12 { imm } else { -imm }), false, false));
    }
    if u_imm12 {
        return Ok((Am::Off((h2 & 0xFFF) as i32), false, false));
    }
    if h2 & (1 << 11) != 0 {
        return load_imm8(h2, (rn, rt), hint);
    }
    if (h2 >> 6) & 0x3F != 0 {
        return Err(d(Op::Undef, 4));
    }
    let rm = (h2 & 0xF) as u8;
    Ok((Am::Reg(rm, ((h2 >> 4) & 3) as u8), false, bad_reg(rm)))
}

// TRLC-LINKS: REQ-SIM-001
/// P = 0, W = 0 is UNDEFINED; a preload hint in the unprivileged or write-back form is
/// UNPREDICTABLE.
fn load_imm8_special((p, w): (bool, bool), (hint, unpriv): (bool, bool)) -> Option<Decoded> {
    if !p && !w {
        return Some(d(Op::Undef, 4));
    }
    let wb_hint = hint && (unpriv || w);
    wb_hint.then(|| du(Op::Nop, 4, true))
}

// TRLC-LINKS: REQ-SIM-001
/// Load with an 8-bit immediate: unprivileged (LDRT), indexed, or offset. Preload hints in
/// the unprivileged or write-back forms are UNPREDICTABLE.
fn load_imm8(h2: u32, (rn, rt): (u8, u8), hint: bool) -> Result<(Am, bool, bool), Decoded> {
    let (p, u, w, imm) = imm8_fields(h2);
    let unpriv = is_unpriv(p, u, w);
    if let Some(e) = load_imm8_special((p, w), (hint, unpriv)) {
        return Err(e);
    }
    if unpriv {
        return Ok((Am::Off(imm), true, false));
    }
    Ok((idx_am(p, w, imm), false, w && rn == rt))
}

// TRLC-LINKS: REQ-SIM-001
/// A5.3.12 data processing (register), with A5.3.13/14/15.
fn decode32_dp_reg(isa: Isa, h1: u32, h2: u32) -> Decoded {
    if (h2 >> 12) != 0xF {
        return d(Op::Undef, 4);
    }
    let ops = ((h1 >> 4) & 0xF, (h2 >> 4) & 0xF);
    let r = Regs3 {
        rd: ((h2 >> 8) & 0xF) as u8,
        rn: (h1 & 0xF) as u8,
        rm: (h2 & 0xF) as u8,
    };
    match DP_REG.iter().find(|e| (e.0)(ops.0, ops.1)) {
        Some(e) => (e.1)(isa, ops, &r),
        None => d(Op::Undef, 4),
    }
}

/// Rd, Rn, Rm of a register data-processing encoding.
struct Regs3 {
    rd: u8,
    rn: u8,
    rm: u8,
}

impl Regs3 {
    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-009
    /// Any of the three registers is SP or PC.
    fn any_bad(&self) -> bool {
        any(&[bad_reg(self.rd), bad_reg(self.rn), bad_reg(self.rm)])
    }
}

type DecReg = fn(Isa, (u32, u32), &Regs3) -> Decoded;

/// A5.3.12 by (op1, op2): shifts, extends, parallel add/subtract, miscellaneous.
/// Selects an A5.3.12 group by (op1, op2).
type RegGroup = fn(u32, u32) -> bool;

const DP_REG: [(RegGroup, DecReg); 4] = [
    (
        |op1, op2| op1 & 8 == 0 && op2 == 0,
        |_, ops, r| t32_shift_reg(ops.0, r),
    ),
    (|op1, op2| op1 < 6 && op2 & 8 != 0, t32_extend),
    (|op1, op2| op1 & 8 != 0 && op2 & 8 == 0, t32_parallel),
    (|op1, op2| op1 & 0xC == 8 && op2 & 0xC == 8, t32_misc_dp),
];

// TRLC-LINKS: REQ-SIM-001
/// LSL/LSR/ASR/ROR (register).
fn t32_shift_reg(op1: u32, r: &Regs3) -> Decoded {
    const SH: [Shift; 4] = [Shift::Lsl, Shift::Lsr, Shift::Asr, Shift::Ror];
    let sh = SH[(op1 >> 1) as usize];
    let s = if op1 & 1 != 0 { S::Yes } else { S::No };
    let (rd, rn, rm) = (r.rd, r.rn, r.rm);
    du(Op::ShR { s, rd, rn, rm, sh }, 4, r.any_bad())
}

// TRLC-LINKS: REQ-SIM-001
/// SXTH/UXTH/SXTB16/UXTB16/SXTB/UXTB with rotation, and the accumulating forms (DSP).
fn t32_extend(isa: Isa, (op1, op2): (u32, u32), r: &Regs3) -> Decoded {
    const K: [ExtK; 6] = [
        ExtK::Sxth,
        ExtK::Uxth,
        ExtK::Sxtb16,
        ExtK::Uxtb16,
        ExtK::Sxtb,
        ExtK::Uxtb,
    ];
    let k = K[op1 as usize];
    let needs_dsp = r.rn != 15 || matches!(k, ExtK::Sxtb16 | ExtK::Uxtb16);
    if needs_dsp && !isa.dsp {
        return d(Op::Undef, 4);
    }
    let unp = any(&[bad_reg(r.rd), bad_reg(r.rm), r.rn == 13, op2 & 4 != 0]);
    du(
        Op::Ext {
            k,
            rd: r.rd,
            rn: r.rn,
            rm: r.rm,
            rot: ((op2 & 3) * 8) as u8,
        },
        4,
        unp,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// Parallel add/subtract (DSP).
fn t32_parallel(isa: Isa, (op1, op2): (u32, u32), r: &Regs3) -> Decoded {
    const OPS: [Option<ParOp>; 8] = [
        Some(ParOp::Add8),
        Some(ParOp::Add16),
        Some(ParOp::Asx),
        None,
        Some(ParOp::Sub8),
        Some(ParOp::Sub16),
        Some(ParOp::Sax),
        None,
    ];
    const KINDS: [ParK; 6] = [ParK::S, ParK::Q, ParK::Sh, ParK::U, ParK::Uq, ParK::Uh];
    if !isa.dsp {
        return d(Op::Undef, 4);
    }
    let Some(op) = OPS[(op1 & 7) as usize] else {
        return d(Op::Undef, 4);
    };
    if op2 & 3 == 3 {
        return d(Op::Undef, 4);
    }
    let unsigned = op2 & 4 != 0;
    let k = KINDS[(unsigned as usize) * 3 + (op2 & 3) as usize];
    let (rd, rn, rm) = (r.rd, r.rn, r.rm);
    du(Op::Par { op, k, rd, rn, rm }, 4, r.any_bad())
}

// TRLC-LINKS: REQ-SIM-001
/// Saturating add/subtract (DSP), reverse bits/bytes, SEL (DSP), CLZ.
fn t32_misc_dp(isa: Isa, (op1, op2): (u32, u32), r: &Regs3) -> Decoded {
    let (a, b) = (op1 & 3, op2 & 3);
    let (rd, rn, rm) = (r.rd, r.rn, r.rm);
    // REV*, RBIT, CLZ repeat Rm in Rn
    let unp_1 = any(&[rm != rn, bad_reg(rd), bad_reg(rm)]);
    let dsp = isa.dsp;
    match a {
        0 if dsp => {
            const Q: [QOp; 4] = [QOp::Qadd, QOp::Qdadd, QOp::Qsub, QOp::Qdsub];
            let op = Q[b as usize];
            du(Op::Q { op, rd, rn, rm }, 4, r.any_bad())
        }
        1 => {
            const K: [RevK; 4] = [RevK::Rev, RevK::Rev16, RevK::Rbit, RevK::Revsh];
            du(
                Op::Rev {
                    k: K[b as usize],
                    rd,
                    rm,
                },
                4,
                unp_1,
            )
        }
        2 if b == 0 && dsp => du(Op::Sel { rd, rn, rm }, 4, r.any_bad()),
        3 if b == 0 => du(Op::Clz { rd, rm }, 4, unp_1),
        _ => d(Op::Undef, 4),
    }
}

// TRLC-LINKS: REQ-SIM-001
/// A5.3.16 multiply, multiply accumulate, absolute difference.
fn decode32_mul(isa: Isa, h1: u32, h2: u32) -> Decoded {
    if (h2 >> 6) & 3 != 0 {
        return d(Op::Undef, 4);
    }
    let op1 = (h1 >> 4) & 7;
    let op2 = (h2 >> 4) & 3;
    let m = MulRegs {
        rd: ((h2 >> 8) & 0xF) as u8,
        rn: (h1 & 0xF) as u8,
        rm: (h2 & 0xF) as u8,
        ra: (h2 >> 12) as u8,
    };
    if op1 != 0 && !isa.dsp {
        return d(Op::Undef, 4);
    }
    let unp = any(&[bad_reg(m.rd), bad_reg(m.rn), bad_reg(m.rm), m.ra == 13]);
    match MUL_OPS[op1 as usize](&m, op2) {
        // the subtracting forms need an accumulator
        Some((op, sub)) => du(op, 4, unp || (sub && m.ra == 15)),
        None => d(Op::Undef, 4),
    }
}

/// Rd, Rn, Rm, Ra of a multiply.
struct MulRegs {
    rd: u8,
    rn: u8,
    rm: u8,
    ra: u8,
}

/// A5.3.16 by op1, on the registers and op2: the operation and whether Ra = PC is
/// UNPREDICTABLE for it.
/// A multiply by op2: the operation and whether Ra = PC is UNPREDICTABLE for it.
type MulDec = fn(&MulRegs, u32) -> Option<(Op, bool)>;

const MUL_OPS: [MulDec; 8] = [
    mul_mla,
    |m, op2| {
        let (rd, rn, rm, ra) = (m.rd, m.rn, m.rm, m.ra);
        let (nh, mh) = (op2 & 2 != 0, op2 & 1 != 0);
        Some((
            Op::Smlaxy {
                rd,
                rn,
                rm,
                ra,
                nh,
                mh,
            },
            false,
        ))
    },
    |m, op2| smlad(m, op2, false),
    |m, op2| {
        let (rd, rn, rm, ra) = (m.rd, m.rn, m.rm, m.ra);
        let mh = op2 & 1 != 0;
        (op2 < 2).then_some((Op::Smlaw { rd, rn, rm, ra, mh }, false))
    },
    |m, op2| smlad(m, op2, true),
    |m, op2| smmla(m, op2, false),
    |m, op2| smmla(m, op2, true),
    |m, op2| {
        let (rd, rn, rm, ra) = (m.rd, m.rn, m.rm, m.ra);
        (op2 == 0).then_some((Op::Usada8 { rd, rn, rm, ra }, false))
    },
];

// TRLC-LINKS: REQ-SIM-001
/// MUL (Ra = PC) / MLA, MLS.
fn mul_mla(m: &MulRegs, op2: u32) -> Option<(Op, bool)> {
    let (rd, rn, rm, ra) = (m.rd, m.rn, m.rm, m.ra);
    match op2 {
        0 if ra == 15 => Some((
            Op::Mul {
                s: S::No,
                rd,
                rn,
                rm,
            },
            false,
        )),
        0 => Some((
            Op::Mla {
                rd,
                rn,
                rm,
                ra,
                sub: false,
            },
            false,
        )),
        1 => Some((
            Op::Mla {
                rd,
                rn,
                rm,
                ra,
                sub: true,
            },
            true,
        )),
        _ => None,
    }
}

// TRLC-LINKS: REQ-SIM-001
/// SMLAD/SMLSD{X}.
fn smlad(m: &MulRegs, op2: u32, sub: bool) -> Option<(Op, bool)> {
    let (rd, rn, rm, ra) = (m.rd, m.rn, m.rm, m.ra);
    let x = op2 & 1 != 0;
    (op2 < 2).then_some((
        Op::Smlad {
            rd,
            rn,
            rm,
            ra,
            x,
            sub,
        },
        false,
    ))
}

// TRLC-LINKS: REQ-SIM-001
/// SMMLA/SMMLS{R}.
fn smmla(m: &MulRegs, op2: u32, sub: bool) -> Option<(Op, bool)> {
    let (rd, rn, rm, ra) = (m.rd, m.rn, m.rm, m.ra);
    let r = op2 & 1 != 0;
    (op2 < 2).then_some((
        Op::Smmla {
            rd,
            rn,
            rm,
            ra,
            r,
            sub,
        },
        sub,
    ))
}

/// RdLo, RdHi, Rn, Rm of a long multiply.
struct MulLRegs {
    lo: u8,
    hi: u8,
    rn: u8,
    rm: u8,
}

// TRLC-LINKS: REQ-SIM-001
/// A5.3.17 long multiply, long multiply accumulate, divide.
fn decode32_mull(isa: Isa, h1: u32, h2: u32) -> Decoded {
    let op1 = (h1 >> 4) & 7;
    let op2 = (h2 >> 4) & 0xF;
    let m = MulLRegs {
        lo: (h2 >> 12) as u8,
        hi: ((h2 >> 8) & 0xF) as u8,
        rn: (h1 & 0xF) as u8,
        rm: (h2 & 0xF) as u8,
    };
    const BASIC: [MulL; 4] = [MulL::Smull, MulL::Umull, MulL::Smlal, MulL::Umlal];
    match (op1, op2) {
        (0 | 2 | 4 | 6, 0) => mull(&m, BASIC[(op1 / 2) as usize]),
        (1, 15) | (3, 15) => t32_div(&m, op1 == 1),
        _ if !isa.dsp => d(Op::Undef, 4),
        _ => t32_mull_dsp(&m, (op1, op2)),
    }
}

// TRLC-LINKS: REQ-SIM-001, REQ-SIM-009
fn mull_unp(m: &MulLRegs) -> bool {
    let (lo, hi) = (m.lo, m.hi);
    any(&[
        bad_reg(lo),
        bad_reg(hi),
        bad_reg(m.rn),
        bad_reg(m.rm),
        lo == hi,
    ])
}

// TRLC-LINKS: REQ-SIM-001
fn mull(m: &MulLRegs, op: MulL) -> Decoded {
    let (lo, hi, rn, rm) = (m.lo, m.hi, m.rn, m.rm);
    du(Op::MulL { op, lo, hi, rn, rm }, 4, mull_unp(m))
}

// TRLC-LINKS: REQ-SIM-001
/// SDIV/UDIV.
fn t32_div(m: &MulLRegs, signed: bool) -> Decoded {
    let unp = any(&[bad_reg(m.hi), bad_reg(m.rn), bad_reg(m.rm), m.lo != 15]);
    du(
        Op::Div {
            signed,
            rd: m.hi,
            rn: m.rn,
            rm: m.rm,
        },
        4,
        unp,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// UMAAL, SMLAL<x><y>, SMLALD/SMLSLD (DSP).
fn t32_mull_dsp(m: &MulLRegs, (op1, op2): (u32, u32)) -> Decoded {
    let (lo, hi, rn, rm) = (m.lo, m.hi, m.rn, m.rm);
    let unp = mull_unp(m);
    let x = op2 & 1 != 0;
    let op = match (op1, op2) {
        (6, 6) => return mull(m, MulL::Umaal),
        (4, 8..=11) => Op::Smlalxy {
            lo,
            hi,
            rn,
            rm,
            nh: op2 & 2 != 0,
            mh: x,
        },
        (4, 12) | (4, 13) => Op::Smlald {
            lo,
            hi,
            rn,
            rm,
            x,
            sub: false,
        },
        (5, 12) | (5, 13) => Op::Smlald {
            lo,
            hi,
            rn,
            rm,
            x,
            sub: true,
        },
        _ => return d(Op::Undef, 4),
    };
    du(op, 4, unp)
}

// TRLC-LINKS: REQ-SIM-001
/// A5.3.18 coprocessor instructions, and A6 floating point for CP10/CP11.
fn decode32_cop(isa: Isa, h1: u32, h2: u32) -> Decoded {
    let op1 = (h1 >> 4) & 0x3F;
    // 00000x is unallocated (Table A5-30 note a: "0xxxx0 but not 000x0x", and 00010x are MCRR/MRRC).
    if op1 & 0b111110 == 0 {
        return d(Op::Undef, 4);
    }
    let coproc = (h2 >> 8) & 0xF;
    if coproc & 0xE != 0xA || !isa.fpu {
        return d(Op::Nocp, 4);
    }
    if h1 & (1 << 12) != 0 {
        // T == 1: FPv5 instructions (VSEL, VMAXNM, VRINT*, VCVT{A,N,P,M}) are not in FPv4-SP.
        return d(Op::FpUndef, 4);
    }
    decode_vfp(op1, h1, h2)
}

// TRLC-LINKS: REQ-SIM-001
/// Floating point (CP10/CP11) by op1.
fn decode_vfp(op1: u32, h1: u32, h2: u32) -> Decoded {
    if op1 & 0b110000 == 0b100000 {
        if h2 & 0x10 == 0 {
            decode_vfp_dp(h1, h2)
        } else {
            decode_vfp_xfer32(h1, h2)
        }
    } else if op1 & 0b111110 == 0b000100 {
        decode_vfp_xfer64(h1, h2)
    } else if op1 & 0b100000 == 0 {
        decode_vfp_ls(h1, h2)
    } else {
        d(Op::FpUndef, 4)
    }
}

// TRLC-LINKS: REQ-SIM-001
#[inline]
fn sreg(v4: u32, bit: u32) -> u8 {
    ((v4 << 1) | bit) as u8
}

// TRLC-LINKS: REQ-SIM-001
/// A6.4 floating-point data processing (Table A6-5), FPv4-SP subset.
fn decode_vfp_dp(h1: u32, h2: u32) -> Decoded {
    if h2 & (1 << 8) != 0 {
        // sz == 1: double-precision arithmetic, not in FPv4-SP.
        return d(Op::FpUndef, 4);
    }
    let opc1 = ((h1 >> 5) & 4) | ((h1 >> 4) & 3);
    if opc1 == 7 {
        return vfp_other(h1, h2);
    }
    let b6 = (h2 >> 6) & 1 != 0;
    let dd = sreg((h2 >> 12) & 0xF, (h1 >> 6) & 1);
    let n = sreg(h1 & 0xF, (h2 >> 7) & 1);
    let m = sreg(h2 & 0xF, (h2 >> 5) & 1);
    let (plain, alt) = V3_OPS[opc1 as usize];
    match if b6 { alt } else { Some(plain) } {
        Some(op) => d(Op::V3 { op, d: dd, n, m }, 4),
        None => d(Op::FpUndef, 4),
    }
}

/// Three-register operations by opc1: with bit 6 clear, and with it set (None: UNDEFINED).
const V3_OPS: [(VOp, Option<VOp>); 7] = [
    (VOp::Mla, Some(VOp::Mls)),
    (VOp::Nmls, Some(VOp::Nmla)),
    (VOp::Mul, Some(VOp::Nmul)),
    (VOp::Add, Some(VOp::Sub)),
    (VOp::Div, None),
    (VOp::Fnms, Some(VOp::Fnma)),
    (VOp::Fma, Some(VOp::Fms)),
];

/// Destination, source and bit 7 of a two-register operation.
struct V2Regs {
    dd: u8,
    m: u8,
    b7: bool,
}

// TRLC-LINKS: REQ-SIM-001
/// opc1 = 111: VMOV (immediate), or the other operations by opc2.
fn vfp_other(h1: u32, h2: u32) -> Decoded {
    let dd = sreg((h2 >> 12) & 0xF, (h1 >> 6) & 1);
    if (h2 >> 6) & 1 == 0 {
        let imm8 = ((h1 & 0xF) << 4) | (h2 & 0xF);
        let unp = h2 & 0xB0 != 0;
        let imm = vfp_expand_imm32(imm8);
        return du(Op::VMovI { d: dd, imm }, 4, unp);
    }
    let opc2 = h1 & 0xF;
    let r = V2Regs {
        dd,
        m: sreg(h2 & 0xF, (h2 >> 5) & 1),
        b7: (h2 >> 7) & 1 != 0,
    };
    if opc2 < 8 {
        vfp_unary_cmp(opc2, &r, h2)
    } else {
        vfp_convert(opc2, &r, h2)
    }
}

// TRLC-LINKS: REQ-SIM-001
/// VMOV/VABS, VNEG/VSQRT, VCVTB/VCVTT, VCMP{E}.
fn vfp_unary_cmp(opc2: u32, r: &V2Regs, h2: u32) -> Decoded {
    let (dd, m, b7) = (r.dd, r.m, r.b7);
    match opc2 {
        0b0000 | 0b0001 => vfp_v2(opc2, r),
        0b0010 | 0b0011 => {
            let to_half = opc2 & 1 != 0;
            d(
                Op::VCvtH {
                    d: dd,
                    m,
                    to_half,
                    top: b7,
                },
                4,
            )
        }
        0b0100 => d(
            Op::VCmp {
                d: dd,
                m,
                e: b7,
                zero: false,
            },
            4,
        ),
        0b0101 => {
            let unp = h2 & 0x2F != 0;
            du(
                Op::VCmp {
                    d: dd,
                    m: 0,
                    e: b7,
                    zero: true,
                },
                4,
                unp,
            )
        }
        _ => d(Op::FpUndef, 4),
    }
}

// TRLC-LINKS: REQ-SIM-001
/// VMOV/VABS (opc2 0), VNEG/VSQRT (opc2 1).
fn vfp_v2(opc2: u32, r: &V2Regs) -> Decoded {
    let op = match (opc2, r.b7) {
        (0, false) => VUn::Mov,
        (0, true) => VUn::Abs,
        (_, false) => VUn::Neg,
        (_, true) => VUn::Sqrt,
    };
    d(
        Op::V2 {
            op,
            d: r.dd,
            m: r.m,
        },
        4,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// VCVT between floating point and integer or fixed point.
fn vfp_convert(opc2: u32, r: &V2Regs, h2: u32) -> Decoded {
    let (dd, m, b7) = (r.dd, r.m, r.b7);
    match opc2 {
        0b1000 => d(
            Op::VCvtIF {
                d: dd,
                m,
                signed: b7,
            },
            4,
        ),
        0b1010 | 0b1011 | 0b1110 | 0b1111 => vfp_cvt_fixed(opc2, dd, (b7, h2)),
        0b1100 | 0b1101 => {
            let signed = opc2 & 1 != 0;
            d(
                Op::VCvtFI {
                    d: dd,
                    m,
                    signed,
                    rz: b7,
                },
                4,
            )
        }
        _ => d(Op::FpUndef, 4),
    }
}

// TRLC-LINKS: REQ-SIM-001
/// VCVT between floating point and fixed point (16-bit size when bit 7 is clear).
fn vfp_cvt_fixed(opc2: u32, dd: u8, (b7, h2): (bool, u32)) -> Decoded {
    let to_fixed = opc2 & 4 != 0;
    let unsigned = opc2 & 1 != 0;
    let size16 = !b7;
    let imm5 = ((h2 & 0xF) << 1) | ((h2 >> 5) & 1);
    let size = if size16 { 16 } else { 32 };
    let unp = size16 && imm5 > 16;
    let fbits = (size as u32).wrapping_sub(imm5) as u8;
    du(
        Op::VCvtFx {
            d: dd,
            to_fixed,
            unsigned,
            size16,
            fbits,
        },
        4,
        unp,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// A6.6 32-bit transfers between core and FP registers (Table A6-8).
fn decode_vfp_xfer32(h1: u32, h2: u32) -> Decoded {
    let c = h2 & (1 << 8) != 0;
    let a = (h1 >> 5) & 7;
    let b = (h2 >> 5) & 3;
    match (c, a) {
        (false, 0) => vfp_mov_rs(h1, h2),
        (false, 7) => vfp_mrs_msr(h1, h2),
        (true, 0 | 1) if b == 0 => vfp_mov_scalar(h1, h2),
        _ => d(Op::FpUndef, 4),
    }
}

// TRLC-LINKS: REQ-SIM-001
/// VMOV between a core register and an S register.
fn vfp_mov_rs(h1: u32, h2: u32) -> Decoded {
    let rt = (h2 >> 12) as u8;
    let n = sreg(h1 & 0xF, (h2 >> 7) & 1);
    let unp = bad_reg(rt) || h2 & 0x6F != 0;
    let to_core = h1 & (1 << 4) != 0;
    du(Op::VMovRS { rt, n, to_core }, 4, unp)
}

// TRLC-LINKS: REQ-SIM-001
/// VMRS/VMSR. Only FPSCR exists in the M-profile FP system register space (B1.6.2, Table
/// B1-10).
fn vfp_mrs_msr(h1: u32, h2: u32) -> Decoded {
    let rt = (h2 >> 12) as u8;
    if h1 & 0xF != 1 {
        return du(Op::FpUndef, 4, true);
    }
    let unp = h2 & 0xEF != 0 || rt == 13;
    if h1 & (1 << 4) != 0 {
        du(Op::Vmrs { rt }, 4, unp)
    } else {
        du(Op::Vmsr { rt }, 4, unp || rt == 15)
    }
}

// TRLC-LINKS: REQ-SIM-001
/// VMOV between a core register and a D register half.
fn vfp_mov_scalar(h1: u32, h2: u32) -> Decoded {
    let rt = (h2 >> 12) as u8;
    let x = (h1 >> 5) & 1;
    let dreg = (((h2 >> 7) & 1) << 4) | (h1 & 0xF);
    if dreg >= 16 {
        return d(Op::FpUndef, 4);
    }
    let s = (dreg * 2 + x) as u8;
    let unp = bad_reg(rt) || h2 & 0xF != 0;
    let to_core = h1 & (1 << 4) != 0;
    du(Op::VMovScalar { rt, s, to_core }, 4, unp)
}

// TRLC-LINKS: REQ-SIM-001
/// A6.7 64-bit transfers (Table A6-9).
fn decode_vfp_xfer64(h1: u32, h2: u32) -> Decoded {
    let to_core = h1 & (1 << 4) != 0;
    let c = h2 & (1 << 8) != 0;
    let op = (h2 >> 4) & 0xF;
    if op & 0b1101 != 0b0001 {
        return d(Op::FpUndef, 4);
    }
    let rt = (h2 >> 12) as u8;
    let rt2 = (h1 & 0xF) as u8;
    let Some(m) = xfer64_reg(c, h2) else {
        return d(Op::FpUndef, 4);
    };
    let unp = any(&[
        bad_reg(rt),
        bad_reg(rt2),
        to_core && rt == rt2,
        !c && m == 31,
    ]);
    du(
        Op::VMovRRS {
            rt,
            rt2,
            m,
            to_core,
        },
        4,
        unp,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// The first S register of a 64-bit transfer: two S registers, or a D register (`c`; None
/// beyond D15).
fn xfer64_reg(c: bool, h2: u32) -> Option<u8> {
    if !c {
        return Some(sreg(h2 & 0xF, (h2 >> 5) & 1));
    }
    let dm = (((h2 >> 5) & 1) << 4) | (h2 & 0xF);
    (dm < 16).then_some((dm * 2) as u8)
}

// TRLC-LINKS: REQ-SIM-001
/// A6.5 extension register load/store (Table A6-7).
fn decode_vfp_ls(h1: u32, h2: u32) -> Decoded {
    let p = h1 & (1 << 8) != 0;
    let u = h1 & (1 << 7) != 0;
    let w = h1 & (1 << 5) != 0;
    let Some(first) = vfp_ls_first(h1, h2) else {
        return d(Op::FpUndef, 4);
    };
    if p && !w {
        return vfp_ldr_str(h1, h2, first);
    }
    if p == u {
        // P=1,U=1,W=1 and P=0,U=0 (not handled above) are UNDEFINED.
        return d(Op::FpUndef, 4);
    }
    vfp_lsm(h1, h2, first)
}

// TRLC-LINKS: REQ-SIM-001
/// VLDM/VSTM (VPUSH/VPOP).
fn vfp_lsm(h1: u32, h2: u32, first: u32) -> Decoded {
    let p = h1 & (1 << 8) != 0;
    let w = h1 & (1 << 5) != 0;
    let double = h2 & (1 << 8) != 0;
    let load = h1 & (1 << 4) != 0;
    let rn = (h1 & 0xF) as u8;
    let imm8 = h2 & 0xFF;
    let words = if double { imm8 & !1 } else { imm8 };
    let pc_base = rn == 15 && (w || !load);
    let unp = any(&[
        words == 0,
        first + words > 32,
        double && imm8 / 2 > 16,
        pc_base,
        double && imm8 & 1 != 0,
    ]);
    du(
        Op::Vlsm {
            load,
            db: p,
            wback: w,
            rn,
            d: first as u8,
            words: words as u8,
            wb_bytes: (imm8 * 4) as u16,
        },
        4,
        unp,
    )
}

// TRLC-LINKS: REQ-SIM-001
/// First S register: Sd = Vd:D; Dd = D:Vd (2 S registers each; None beyond D15).
fn vfp_ls_first(h1: u32, h2: u32) -> Option<u32> {
    let dbit = (h1 >> 6) & 1;
    let vd = (h2 >> 12) & 0xF;
    if h2 & (1 << 8) == 0 {
        return Some((vd << 1) | dbit);
    }
    let dreg = (dbit << 4) | vd;
    (dreg < 16).then_some(dreg * 2)
}

// TRLC-LINKS: REQ-SIM-001
/// VLDR/VSTR.
fn vfp_ldr_str(h1: u32, h2: u32, first: u32) -> Decoded {
    let u = h1 & (1 << 7) != 0;
    let load = h1 & (1 << 4) != 0;
    let rn = (h1 & 0xF) as u8;
    let imm = ((h2 & 0xFF) << 2) as i32;
    let words = if h2 & (1 << 8) != 0 { 2 } else { 1 };
    du(
        Op::Vldr {
            load,
            d: first as u8,
            words,
            rn,
            imm: if u { imm } else { -imm },
        },
        4,
        !load && rn == 15,
    )
}
