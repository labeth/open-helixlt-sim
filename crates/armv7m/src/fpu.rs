// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! FPv4-SP arithmetic, bit-exact to the Armv7-M ARM pseudocode (A2.5.x: FPUnpack, FPRound,
//! FPAdd, FPMul, FPDiv, FPMulAdd, FPSqrt, FPCompare, FPToFixed, FixedToFP, FPHalfToSingle,
//! FPSingleToHalf). No host floating point is used: every result is computed exactly and
//! rounded once by `round`, so rounding modes, flush-to-zero, default NaN and the cumulative
//! exception flags follow the pseudocode.
//!
//! Every operation is a method of [`Fp`], which holds the FPSCR control value and collects the
//! cumulative exception flags (FPSCR bit positions) of the operations run through it. The FPv4 trap enables are RAZ on Cortex-M4 (TRM 7.2.7),
//! so no trap is ever taken.

pub const IOC: u32 = 1 << 0;
pub const DZC: u32 = 1 << 1;
pub const OFC: u32 = 1 << 2;
pub const UFC: u32 = 1 << 3;
pub const IXC: u32 = 1 << 4;
pub const IDC: u32 = 1 << 7;
pub const FZ: u32 = 1 << 24;
pub const DN: u32 = 1 << 25;
pub const AHP: u32 = 1 << 26;

pub const DEFAULT_NAN: u32 = 0x7FC0_0000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Ty {
    Zero,
    Num,
    Inf,
    QNaN,
    SNaN,
}

/// Unpacked operand: value = (-1)^sign * mant * 2^exp for `Num`.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Unp {
    ty: Ty,
    sign: bool,
    mant: u64,
    exp: i32,
}

impl Unp {
    // TRLC-LINKS: REQ-SIM-003
    /// A zero, infinity or NaN.
    fn special(ty: Ty, sign: bool) -> Unp {
        Unp {
            ty,
            sign,
            mant: 0,
            exp: 0,
        }
    }
    // TRLC-LINKS: REQ-SIM-003
    /// A finite nonzero number.
    fn num(sign: bool, mant: u64, exp: i32) -> Unp {
        Unp {
            ty: Ty::Num,
            sign,
            mant,
            exp,
        }
    }
}

/// An exact signed value (sign, mantissa, exponent): (-1)^sign * mant * 2^exp.
type Exact = (bool, u128, i32);

/// A signed term (sign, mantissa, exponent) of a sum, mant < 2^56.
type Term = (bool, u64, i32);

// TRLC-LINKS: REQ-SIM-003
/// Infinity or NaN class of an all-ones exponent: fraction `f`, `quiet` its quiet bit.
fn inf_or_nan(f: u32, quiet: u32) -> Ty {
    if f == 0 {
        Ty::Inf
    } else if f & quiet != 0 {
        Ty::QNaN
    } else {
        Ty::SNaN
    }
}

// TRLC-LINKS: REQ-SIM-003
/// FPUnpack for N = 16 (no flush-to-zero; AHP selects the alternative format).
fn unpack16(x: u32, fpscr: u32) -> Unp {
    let sign = (x >> 15) & 1 != 0;
    let e = (x >> 10) & 0x1F;
    let f = x & 0x3FF;
    if e == 0 {
        return if f == 0 {
            Unp::special(Ty::Zero, sign)
        } else {
            Unp::num(sign, f as u64, -24)
        };
    }
    if e == 0x1F && fpscr & AHP == 0 {
        return Unp::special(inf_or_nan(f, 0x200), sign);
    }
    Unp::num(sign, (f | 0x400) as u64, e as i32 - 25)
}

// TRLC-LINKS: REQ-SIM-003
#[inline]
fn is_nan(t: Ty) -> bool {
    matches!(t, Ty::QNaN | Ty::SNaN)
}

// TRLC-LINKS: REQ-SIM-003
#[inline]
fn zero(sign: bool) -> u32 {
    (sign as u32) << 31
}
// TRLC-LINKS: REQ-SIM-003
#[inline]
fn inf(sign: bool) -> u32 {
    ((sign as u32) << 31) | 0x7F80_0000
}

/// Destination format of `round`.
#[derive(Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Fmt {
    F32,
    F16,
}

impl Fmt {
    // TRLC-LINKS: REQ-SIM-003
    /// (exponent bits, fraction bits, minimum normal exponent).
    fn params(self) -> (i32, i32, i32) {
        match self {
            Fmt::F32 => (8, 23, -126),
            Fmt::F16 => (5, 10, -14),
        }
    }
}

// TRLC-LINKS: REQ-SIM-003
/// `m >> s` (1 <= s < 128) and the class of the bits shifted out: 0 exact, 1 below half,
/// 2 half, 3 above half.
fn shr_class(m: u128, s: u32) -> (u128, u8) {
    let rem = m & ((1u128 << s) - 1);
    let half = 1u128 << (s - 1);
    let e = if rem == 0 {
        0
    } else if rem < half {
        1
    } else if rem == half {
        2
    } else {
        3
    };
    (m >> s, e)
}

// TRLC-LINKS: REQ-SIM-003
/// `mant` scaled by 2^-shift as an integer mantissa and the class of the remainder (a shift
/// past every bit leaves a nonzero remainder below half).
fn split_round(mant: u128, shift: i32) -> (u64, u8) {
    if shift <= 0 {
        return ((mant << (-shift) as u32) as u64, 0);
    }
    if shift > 125 {
        return (0, 1);
    }
    let (q, e) = shr_class(mant, shift as u32);
    (q as u64, e)
}

// TRLC-LINKS: REQ-SIM-003
/// Round to nearest, ties to even: up above half, or at half when the result is odd.
fn nearest_up(err: u8, odd: bool) -> bool {
    err == 3 || (err == 2 && odd)
}

// TRLC-LINKS: REQ-SIM-003
/// For rounding mode `rmode` (FPSCR.RMode): whether the magnitude rounds up given the
/// remainder class `err` and the parity `odd`, and whether an overflow goes to infinity.
fn round_decision(rmode: u32, (err, odd): (u8, bool), sign: bool) -> (bool, bool) {
    match rmode {
        0 => (nearest_up(err, odd), true),
        1 => (err != 0 && !sign, !sign),
        2 => (err != 0 && sign, sign),
        _ => (false, false),
    }
}

// TRLC-LINKS: REQ-SIM-003
/// Increment the mantissa `m` (biased exponent `b`) of a format with `f_bits` fraction bits:
/// a denormal can become normal, a carry out renormalises.
fn carry_up(m: u64, b: i32, f_bits: i32) -> (u64, i32) {
    let (mut m, mut b) = (m + 1, b);
    if m == 1u64 << f_bits {
        b = 1;
    }
    if m == 1u64 << (f_bits + 1) {
        b += 1;
        m >>= 1;
    }
    (m, b)
}

// TRLC-LINKS: REQ-SIM-003
/// Bring a term's mantissa MSB to bit 55 (the exponent compensates).
fn normalise((s, m, e): Term) -> Exact {
    let n = m.leading_zeros() as i32 - 8;
    (s, (m << n) as u128, e - n)
}

// TRLC-LINKS: REQ-SIM-003
/// Exact sum of two signed terms m * 2^e (m < 2^56), returned as (sign, mant, exp) ready
/// for `round`, or None for an exact zero. Implements value1 + value2 of the pseudocode
/// with a sticky bit for a term too small to align.
fn add_terms(t1: Term, t2: Term) -> Option<Exact> {
    if t1.1 == 0 && t2.1 == 0 {
        return None;
    }
    if t2.1 == 0 {
        return Some((t1.0, t1.1 as u128, t1.2));
    }
    if t1.1 == 0 {
        return Some((t2.0, t2.1 as u128, t2.2));
    }
    // Normalised, the larger exponent is the larger magnitude (or equal exponents).
    let (n1, n2) = (normalise(t1), normalise(t2));
    if n1.2 >= n2.2 {
        sum_aligned(n1, n2)
    } else {
        sum_aligned(n2, n1)
    }
}

// TRLC-LINKS: REQ-SIM-003
/// Sum of two normalised values, `a` the larger exponent: worked 64 bits below `a` plus one
/// half-unit bit for the sticky of `b`.
fn sum_aligned((sa, ma, ea): Exact, (sb, mb, eb): Exact) -> Option<Exact> {
    let a = ma << 65;
    let d = (ea - eb) as u32;
    let b_full = mb << 65;
    let (b, sticky) = if d >= 121 {
        (0u128, true)
    } else {
        (b_full >> d, (b_full & ((1u128 << d) - 1)) != 0)
    };
    let b = b | sticky as u128;
    let exp = ea - 65;
    if sa == sb {
        return Some((sa, a + b, exp));
    }
    match a.cmp(&b) {
        std::cmp::Ordering::Equal => None,
        std::cmp::Ordering::Greater => Some((sa, a - b, exp)),
        std::cmp::Ordering::Less => Some((sb, b - a, exp)),
    }
}

// TRLC-LINKS: REQ-SIM-003
fn exact_zero_sign(fpscr: u32) -> bool {
    (fpscr >> 22) & 3 == 2
}

/// Infinity, zero and sign of an addend (for the special cases of a sum).
#[derive(Clone, Copy)]
struct Kind {
    inf: bool,
    zero: bool,
    sign: bool,
}

impl Kind {
    // TRLC-LINKS: REQ-SIM-003
    /// The kind of `u` with sign `sign`.
    fn of(u: &Unp, sign: bool) -> Kind {
        Kind {
            inf: u.ty == Ty::Inf,
            zero: u.ty == Ty::Zero,
            sign,
        }
    }
}

// TRLC-LINKS: REQ-SIM-003
/// The kind of the product of `a` and `b` (neither NaN, not infinity times zero).
fn product_kind(a: &Unp, b: &Unp) -> Kind {
    Kind {
        inf: a.ty == Ty::Inf || b.ty == Ty::Inf,
        zero: a.ty == Ty::Zero || b.ty == Ty::Zero,
        sign: a.sign != b.sign,
    }
}

// TRLC-LINKS: REQ-SIM-003
/// The exact product of `a` and `b` as a term (mantissa 0 for a zero product).
fn product_term(a: &Unp, b: &Unp, k: Kind) -> Term {
    if k.zero {
        (k.sign, 0, 0)
    } else {
        (k.sign, a.mant * b.mant, a.exp + b.exp)
    }
}

// TRLC-LINKS: REQ-SIM-003
/// Infinity times zero (either order).
fn inf_times_zero(a: Ty, b: Ty) -> bool {
    matches!((a, b), (Ty::Inf, Ty::Zero) | (Ty::Zero, Ty::Inf))
}

// TRLC-LINKS: REQ-SIM-003
fn isqrt(n: u128) -> u128 {
    if n == 0 {
        return 0;
    }
    let mut x = 1u128 << ((128 - n.leading_zeros()).div_ceil(2));
    loop {
        let y = (x + n / x) >> 1;
        if y >= x {
            return x;
        }
        x = y;
    }
}

// TRLC-LINKS: REQ-SIM-003
/// Signed magnitude key of a non-NaN operand: (class, exponent of the MSB, normalised
/// mantissa), so that ordering the keys orders the magnitudes exactly.
fn magnitude(u: &Unp) -> (u8, i32, u128) {
    match u.ty {
        Ty::Zero => (0, 0, 0),
        Ty::Inf => (2, 0, 0),
        _ => {
            let lz = u.mant.leading_zeros() as i32;
            (1, u.exp - lz, (u.mant << lz) as u128)
        }
    }
}

// TRLC-LINKS: REQ-SIM-003
/// Negative and not zero.
fn below_zero(u: &Unp) -> bool {
    u.sign && u.ty != Ty::Zero
}

// TRLC-LINKS: REQ-SIM-003
fn cmp_values(a: &Unp, b: &Unp) -> std::cmp::Ordering {
    if a.ty == Ty::Zero && b.ty == Ty::Zero {
        return std::cmp::Ordering::Equal;
    }
    let (sa, sb) = (below_zero(a), below_zero(b));
    let m = magnitude(a).cmp(&magnitude(b));
    // a negative value is below a positive one; two negatives order by reversed magnitude
    sb.cmp(&sa).then(if sa { m.reverse() } else { m })
}

// TRLC-LINKS: REQ-SIM-003
/// |value| * 2^fbits of a non-NaN operand as an integer and the class of the fraction
/// dropped (see [`shr_class`]); infinity and huge values saturate far above any range.
fn scaled(a: &Unp, fbits: u32) -> (u128, u8) {
    match a.ty {
        Ty::Num => scaled_num(a.mant, a.exp + fbits as i32),
        Ty::Inf => (u128::MAX >> 1, 0),
        _ => (0, 0),
    }
}

// TRLC-LINKS: REQ-SIM-003
/// `mant` * 2^sh as an integer and the class of the fraction dropped.
fn scaled_num(mant: u64, sh: i32) -> (u128, u8) {
    if sh > 64 {
        return (u128::MAX >> 1, 0);
    }
    if sh >= 0 {
        return ((mant as u128) << sh, 0);
    }
    let s = (-sh) as u32;
    if s > 100 {
        (0, 1)
    } else {
        shr_class(mant as u128, s)
    }
}

// TRLC-LINKS: REQ-SIM-003
/// RoundDown(value) and the class of error = value - RoundDown(value), with
/// value = +-(q + frac) and `err` the class of frac.
fn floor_signed(neg: bool, (q, err): (u128, u8)) -> (i128, u8) {
    if !neg {
        return (q as i128, err);
    }
    if err == 0 {
        return (-(q as i128), 0);
    }
    // floor(-(q+f)) = -q-1, error = 1 - f
    let e = match err {
        1 => 3,
        2 => 2,
        _ => 1,
    };
    (-(q as i128) - 1, e)
}

// TRLC-LINKS: REQ-SIM-003
/// Whether an integer rounded down (`int_result`, error class `error`) rounds up in mode
/// `rmode`.
fn int_round_up(rmode: u32, (int_result, error): (i128, u8)) -> bool {
    match rmode {
        0 => nearest_up(error, int_result & 1 != 0),
        1 => error != 0,
        2 => false,
        _ => error != 0 && int_result < 0,
    }
}

// TRLC-LINKS: REQ-SIM-003
/// Saturate `v` to an `m_bits` integer (unsigned or signed): the M-bit pattern and whether
/// it saturated.
fn saturate(v: i128, (m_bits, unsigned): (u32, bool)) -> (u32, bool) {
    let (min, max) = if unsigned {
        (0, (1i128 << m_bits) - 1)
    } else {
        (-(1i128 << (m_bits - 1)), (1i128 << (m_bits - 1)) - 1)
    };
    if v > max {
        (max as u32, true)
    } else if v < min {
        (min as u32, true)
    } else {
        (v as u32, false)
    }
}

// TRLC-LINKS: REQ-SIM-003
/// The low `m_bits` bits.
fn low_mask(m_bits: u32) -> u32 {
    if m_bits == 32 {
        u32::MAX
    } else {
        (1 << m_bits) - 1
    }
}

// TRLC-LINKS: REQ-SIM-003
/// The value of the M-bit operand `op` (16 or 32 bits, signed or unsigned).
fn fixed_value(op: u32, (m_bits, unsigned): (u32, bool)) -> i64 {
    match (m_bits == 16, unsigned) {
        (true, true) => (op & 0xFFFF) as i64,
        (true, false) => (op as u16 as i16) as i64,
        (false, true) => op as i64,
        (false, false) => op as i32 as i64,
    }
}

/// The FPSCR control value (rounding mode, flush-to-zero, default NaN, AHP) of a sequence
/// of operations and the cumulative exception flags they raise.
#[derive(Clone, Copy, Debug)]
pub struct Fp {
    fpscr: u32,
    /// Cumulative exception flags in FPSCR bit positions (IOC, DZC, OFC, UFC, IXC, IDC).
    pub flags: u32,
}

impl Fp {
    // TRLC-LINKS: REQ-SIM-003
    /// Operations under FPSCR value `fpscr`, no flag raised yet.
    pub fn new(fpscr: u32) -> Fp {
        Fp { fpscr, flags: 0 }
    }

    // TRLC-LINKS: REQ-SIM-003
    /// FPUnpack for N = 32.
    fn unpack(&mut self, x: u32) -> Unp {
        let sign = x >> 31 != 0;
        let e = (x >> 23) & 0xFF;
        let f = x & 0x7F_FFFF;
        if e == 0 {
            return self.unpack_small(sign, f);
        }
        if e == 0xFF {
            return Unp::special(inf_or_nan(f, 0x40_0000), sign);
        }
        Unp::num(sign, (f | 0x80_0000) as u64, e as i32 - 150)
    }

    // TRLC-LINKS: REQ-SIM-003
    /// FPUnpack of a zero exponent: zero, a denormal, or a denormal flushed to zero (IDC).
    fn unpack_small(&mut self, sign: bool, f: u32) -> Unp {
        if f != 0 && self.fpscr & FZ == 0 {
            return Unp::num(sign, f as u64, -149);
        }
        if f != 0 {
            self.flags |= IDC;
        }
        Unp::special(Ty::Zero, sign)
    }

    // TRLC-LINKS: REQ-SIM-003
    /// FPProcessNaN.
    fn process_nan(&mut self, (t, op): (Ty, u32)) -> u32 {
        let mut r = op;
        if t == Ty::SNaN {
            r |= 0x40_0000;
            self.flags |= IOC;
        }
        if self.fpscr & DN != 0 {
            r = DEFAULT_NAN;
        }
        r
    }

    // TRLC-LINKS: REQ-SIM-003
    /// FPProcessNaNs / FPProcessNaNs3: the first signalling NaN, else the first quiet NaN.
    fn process_nans(&mut self, xs: &[(Ty, u32)]) -> Option<u32> {
        let first = |k: Ty| xs.iter().find(|x| x.0 == k).copied();
        let x = first(Ty::SNaN).or_else(|| first(Ty::QNaN))?;
        Some(self.process_nan(x))
    }

    // TRLC-LINKS: REQ-SIM-003
    /// FPRound: round `v` = (-1)^sign * mant * 2^exp (mant != 0, mant < 2^124) to the
    /// destination format. Bits of `mant` below the destination precision act as the exact
    /// remainder, so a caller that cannot represent a value exactly ORs a sticky 1 into a bit
    /// far below it.
    fn round(&mut self, (sign, mant, exp): Exact, fmt: Fmt) -> u32 {
        debug_assert!(mant != 0);
        let (_, f_bits, min_exp) = fmt.params();
        let exponent = 127 - mant.leading_zeros() as i32 + exp;
        if fmt == Fmt::F32 && self.fpscr & FZ != 0 && exponent < min_exp {
            self.flags |= UFC;
            return zero(sign);
        }
        let biased = (exponent - min_exp + 1).max(0);
        let eff = if biased == 0 { min_exp } else { exponent };
        let (int_mant, err) = split_round(mant, (eff - f_bits) - exp);
        if biased == 0 && err != 0 {
            self.flags |= UFC;
        }
        self.round_bits((sign, int_mant, biased), err, fmt)
    }

    // TRLC-LINKS: REQ-SIM-003
    /// The rounding step of FPRound: the truncated mantissa `int_mant` (biased exponent
    /// `biased`) with remainder class `err`, rounded per FPSCR.RMode and packed.
    fn round_bits(&mut self, (sign, int_mant, biased): (bool, u64, i32), err: u8, fmt: Fmt) -> u32 {
        let f_bits = fmt.params().1;
        let rmode = (self.fpscr >> 22) & 3;
        let (up, overflow_to_inf) = round_decision(rmode, (err, int_mant & 1 != 0), sign);
        let (int_mant, biased) = if up {
            carry_up(int_mant, biased, f_bits)
        } else {
            (int_mant, biased)
        };
        let (result, inexact) =
            self.pack((sign, int_mant, biased), fmt, (err != 0, overflow_to_inf));
        if inexact {
            self.flags |= IXC;
        }
        result
    }

    // TRLC-LINKS: REQ-SIM-003
    /// Pack a rounded value: overflow gives infinity or the largest finite value (OFC, always
    /// inexact), or in the alternative half format the largest value (IOC, exact). Returns the
    /// pattern and whether the result is inexact.
    fn pack(
        &mut self,
        (sign, int_mant, biased): (bool, u64, i32),
        fmt: Fmt,
        (inexact, overflow_to_inf): (bool, bool),
    ) -> (u32, bool) {
        let (e_bits, f_bits, _) = fmt.params();
        let frac_mask = (1u64 << f_bits) - 1;
        let sbit = (sign as u32) << (e_bits + f_bits);
        let normal = sbit | ((biased as u32) << f_bits) | (int_mant & frac_mask) as u32;
        if fmt == Fmt::F16 && self.fpscr & AHP != 0 {
            if biased >= 1 << e_bits {
                self.flags |= IOC;
                return (sbit | 0x7FFF, false);
            }
            return (normal, inexact);
        }
        if biased < (1 << e_bits) - 1 {
            return (normal, inexact);
        }
        self.flags |= OFC;
        let r = if overflow_to_inf {
            sbit | (((1u32 << e_bits) - 1) << f_bits)
        } else {
            sbit | (((1u32 << e_bits) - 2) << f_bits) | frac_mask as u32
        };
        (r, true)
    }

    // TRLC-LINKS: REQ-SIM-003
    /// The special cases of a sum of `a` and `b` (no NaN): opposite infinities are invalid,
    /// an infinity wins, two zeros of the same sign keep it.
    fn add_special(&mut self, a: Kind, b: Kind) -> Option<u32> {
        if a.inf || b.inf {
            return Some(self.inf_sum(a, b));
        }
        (a.zero && b.zero && a.sign == b.sign).then(|| zero(a.sign))
    }

    // TRLC-LINKS: REQ-SIM-003
    /// A sum with an infinite addend: opposite infinities are invalid, else the infinity wins.
    fn inf_sum(&mut self, a: Kind, b: Kind) -> u32 {
        if a.inf && b.inf && a.sign != b.sign {
            self.flags |= IOC;
            return DEFAULT_NAN;
        }
        inf(if a.inf { a.sign } else { b.sign })
    }

    // TRLC-LINKS: REQ-SIM-003
    /// Round the exact sum of two terms (an exact zero is +0, or -0 rounding to minus infinity).
    fn round_sum(&mut self, t1: Term, t2: Term) -> u32 {
        match add_terms(t1, t2) {
            None => zero(exact_zero_sign(self.fpscr)),
            Some(v) => self.round(v, Fmt::F32),
        }
    }

    // TRLC-LINKS: REQ-SIM-003
    /// FPAdd / FPSub (sub negates op2 for the value; NaN processing uses the original op2).
    pub fn add(&mut self, op1: u32, op2: u32, sub: bool) -> u32 {
        let a = self.unpack(op1);
        let b = self.unpack(op2);
        if let Some(r) = self.process_nans(&[(a.ty, op1), (b.ty, op2)]) {
            return r;
        }
        let bsign = b.sign ^ sub;
        if let Some(r) = self.add_special(Kind::of(&a, a.sign), Kind::of(&b, bsign)) {
            return r;
        }
        self.round_sum((a.sign, a.mant, a.exp), (bsign, b.mant, b.exp))
    }

    // TRLC-LINKS: REQ-SIM-003
    /// The special cases of a product or quotient's operands `a` and `b` (no NaN).
    fn mul_special(&mut self, (a, b): (Ty, Ty), s: bool) -> Option<u32> {
        match (a, b) {
            (Ty::Inf, Ty::Zero) | (Ty::Zero, Ty::Inf) => {
                self.flags |= IOC;
                Some(DEFAULT_NAN)
            }
            (Ty::Inf, _) | (_, Ty::Inf) => Some(inf(s)),
            (Ty::Zero, _) | (_, Ty::Zero) => Some(zero(s)),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-003
    /// FPMul.
    pub fn mul(&mut self, op1: u32, op2: u32) -> u32 {
        let a = self.unpack(op1);
        let b = self.unpack(op2);
        if let Some(r) = self.process_nans(&[(a.ty, op1), (b.ty, op2)]) {
            return r;
        }
        let s = a.sign != b.sign;
        if let Some(r) = self.mul_special((a.ty, b.ty), s) {
            return r;
        }
        self.round((s, (a.mant * b.mant) as u128, a.exp + b.exp), Fmt::F32)
    }

    // TRLC-LINKS: REQ-SIM-003
    /// The special cases of a quotient (no NaN): inf/inf and 0/0 are invalid, x/0 divides by
    /// zero (DZC) unless x is infinite.
    fn div_special(&mut self, (a, b): (Ty, Ty), s: bool) -> Option<u32> {
        match (a, b) {
            (Ty::Inf, Ty::Inf) | (Ty::Zero, Ty::Zero) => {
                self.flags |= IOC;
                Some(DEFAULT_NAN)
            }
            (Ty::Inf, _) => Some(inf(s)),
            (_, Ty::Zero) => {
                self.flags |= DZC;
                Some(inf(s))
            }
            (Ty::Zero, _) | (_, Ty::Inf) => Some(zero(s)),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-003
    /// FPDiv.
    pub fn div(&mut self, op1: u32, op2: u32) -> u32 {
        let a = self.unpack(op1);
        let b = self.unpack(op2);
        if let Some(r) = self.process_nans(&[(a.ty, op1), (b.ty, op2)]) {
            return r;
        }
        let s = a.sign != b.sign;
        if let Some(r) = self.div_special((a.ty, b.ty), s) {
            return r;
        }
        let n = (a.mant as u128) << 80;
        let q = n / b.mant as u128;
        let r = n % b.mant as u128;
        let m = (q << 1) | (r != 0) as u128;
        self.round((s, m, a.exp - b.exp - 81), Fmt::F32)
    }

    // TRLC-LINKS: REQ-SIM-003
    /// FPMulAdd: addend + op1 * op2 with one rounding.
    pub fn mul_add(&mut self, addend: u32, op1: u32, op2: u32) -> u32 {
        let ua = self.unpack(addend);
        let u1 = self.unpack(op1);
        let u2 = self.unpack(op2);
        let done = self.process_nans(&[(ua.ty, addend), (u1.ty, op1), (u2.ty, op2)]);
        let inf_zero = inf_times_zero(u1.ty, u2.ty);
        if ua.ty == Ty::QNaN && inf_zero {
            self.flags |= IOC;
            return DEFAULT_NAN;
        }
        if let Some(r) = done {
            return r;
        }
        if inf_zero {
            self.flags |= IOC;
            return DEFAULT_NAN;
        }
        let p = product_kind(&u1, &u2);
        if let Some(r) = self.add_special(Kind::of(&ua, ua.sign), p) {
            return r;
        }
        self.round_sum((ua.sign, ua.mant, ua.exp), product_term(&u1, &u2, p))
    }

    // TRLC-LINKS: REQ-SIM-003
    /// FPSqrt.
    pub fn sqrt(&mut self, op: u32) -> u32 {
        let a = self.unpack(op);
        match a.ty {
            Ty::QNaN | Ty::SNaN => self.process_nan((a.ty, op)),
            Ty::Zero => zero(a.sign),
            Ty::Inf if !a.sign => inf(false),
            _ if a.sign => {
                self.flags |= IOC;
                DEFAULT_NAN
            }
            _ => self.sqrt_num(a.mant as u128, a.exp),
        }
    }

    // TRLC-LINKS: REQ-SIM-003
    /// The square root of the positive number m * 2^e, rounded once.
    fn sqrt_num(&mut self, m: u128, e: i32) -> u32 {
        let (m, e) = if e & 1 != 0 { (m << 1, e - 1) } else { (m, e) };
        let k = 48;
        let big = m << (2 * k);
        let r = isqrt(big);
        let rem = big - r * r;
        self.round(
            (false, (r << 1) | (rem != 0) as u128, e / 2 - k - 1),
            Fmt::F32,
        )
    }

    // TRLC-LINKS: REQ-SIM-003
    /// FPCompare: returns NZCV in bits 3..0.
    pub fn compare(&mut self, op1: u32, op2: u32, quiet_nan_exc: bool) -> u32 {
        let a = self.unpack(op1);
        let b = self.unpack(op2);
        if self.unordered((a.ty, b.ty), quiet_nan_exc) {
            return 0b0011;
        }
        match cmp_values(&a, &b) {
            std::cmp::Ordering::Equal => 0b0110,
            std::cmp::Ordering::Less => 0b1000,
            std::cmp::Ordering::Greater => 0b0010,
        }
    }

    // TRLC-LINKS: REQ-SIM-003
    /// Whether a comparison is unordered (a NaN operand); a signalling NaN, or any NaN when
    /// `quiet_nan_exc`, is invalid.
    fn unordered(&mut self, (a, b): (Ty, Ty), quiet_nan_exc: bool) -> bool {
        if !is_nan(a) && !is_nan(b) {
            return false;
        }
        if a == Ty::SNaN || b == Ty::SNaN || quiet_nan_exc {
            self.flags |= IOC;
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-003
    /// FPToFixed(operand, M, fbits, unsigned, round_towards_zero) for N = 32. `m_bits` is 16
    /// or 32; the result is the M-bit pattern (sign- or zero-extension is done by the caller).
    pub fn to_fixed(
        &mut self,
        op: u32,
        (m_bits, fbits): (u32, u32),
        (unsigned, rz): (bool, bool),
    ) -> u32 {
        let saved = self.fpscr;
        if rz {
            self.fpscr |= 3 << 22;
        }
        let r = self.fixed_rounded(op, (m_bits, fbits), unsigned);
        self.fpscr = saved;
        r
    }

    // TRLC-LINKS: REQ-SIM-003
    /// FPToFixed in the current rounding mode.
    fn fixed_rounded(&mut self, op: u32, (m_bits, fbits): (u32, u32), unsigned: bool) -> u32 {
        let a = self.unpack(op);
        if is_nan(a.ty) {
            self.flags |= IOC;
        }
        let neg = below_zero(&a) && !is_nan(a.ty);
        let (mut int_result, error) = floor_signed(neg, scaled(&a, fbits));
        if int_round_up((self.fpscr >> 22) & 3, (int_result, error)) {
            int_result += 1;
        }
        let (res, ovf) = saturate(int_result, (m_bits, unsigned));
        if ovf {
            self.flags |= IOC;
        } else if error != 0 {
            self.flags |= IXC;
        }
        res & low_mask(m_bits)
    }

    // TRLC-LINKS: REQ-SIM-003
    /// FixedToFP(operand<M-1:0>, 32, fbits, unsigned, round_to_nearest).
    pub fn from_fixed(
        &mut self,
        op: u32,
        (m_bits, fbits): (u32, u32),
        (unsigned, rn): (bool, bool),
    ) -> u32 {
        let v = fixed_value(op, (m_bits, unsigned));
        if v == 0 {
            return 0;
        }
        let saved = self.fpscr;
        if rn {
            self.fpscr &= !(3 << 22);
        }
        let r = self.round((v < 0, v.unsigned_abs() as u128, -(fbits as i32)), Fmt::F32);
        self.fpscr = saved;
        r
    }

    // TRLC-LINKS: REQ-SIM-003
    /// FPHalfToSingle.
    pub fn half_to_single(&mut self, h: u32) -> u32 {
        let u = unpack16(h, self.fpscr);
        match u.ty {
            Ty::QNaN | Ty::SNaN => self.half_nan_to_single(h, u),
            Ty::Inf => inf(u.sign),
            Ty::Zero => zero(u.sign),
            Ty::Num => self.round((u.sign, u.mant as u128, u.exp), Fmt::F32),
        }
    }

    // TRLC-LINKS: REQ-SIM-003
    /// A half-precision NaN `h` (unpacked `u`) as a single-precision NaN.
    fn half_nan_to_single(&mut self, h: u32, u: Unp) -> u32 {
        let r = if self.fpscr & DN != 0 {
            DEFAULT_NAN
        } else {
            ((u.sign as u32) << 31) | 0x7FC0_0000 | ((h & 0x1FF) << 13)
        };
        if u.ty == Ty::SNaN {
            self.flags |= IOC;
        }
        r
    }

    // TRLC-LINKS: REQ-SIM-003
    /// FPSingleToHalf.
    pub fn single_to_half(&mut self, x: u32) -> u32 {
        let u = self.unpack(x);
        let s16 = (u.sign as u32) << 15;
        match u.ty {
            Ty::QNaN | Ty::SNaN => self.nan_to_half(x, u),
            Ty::Inf => self.inf_to_half(s16),
            Ty::Zero => s16,
            Ty::Num => self.round((u.sign, u.mant as u128, u.exp), Fmt::F16),
        }
    }

    // TRLC-LINKS: REQ-SIM-003
    /// A single-precision NaN `x` (unpacked `u`) as a half: zero in the alternative format
    /// (invalid), the default NaN, or the NaN with its payload kept.
    fn nan_to_half(&mut self, x: u32, u: Unp) -> u32 {
        let s16 = (u.sign as u32) << 15;
        let ahp = self.fpscr & AHP != 0;
        let r = if ahp {
            s16
        } else if self.fpscr & DN != 0 {
            0x7E00
        } else {
            s16 | 0x7E00 | ((x >> 13) & 0x1FF)
        };
        if u.ty == Ty::SNaN || ahp {
            self.flags |= IOC;
        }
        r
    }

    // TRLC-LINKS: REQ-SIM-003
    /// An infinity of sign bit `s16` as a half: the largest value in the alternative format
    /// (invalid), else infinity.
    fn inf_to_half(&mut self, s16: u32) -> u32 {
        if self.fpscr & AHP != 0 {
            self.flags |= IOC;
            s16 | 0x7FFF
        } else {
            s16 | 0x7C00
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn f(x: f32) -> u32 {
        x.to_bits()
    }

    /// (result, flags) of `op` run under `fpscr`.
    fn run(fpscr: u32, op: impl FnOnce(&mut Fp) -> u32) -> (u32, u32) {
        let mut fp = Fp::new(fpscr);
        let r = op(&mut fp);
        (r, fp.flags)
    }

    /// One case: `got` (result, flags) and `want` (result, flags if given).
    type Case = ((u32, u32), (u32, Option<u32>));

    /// Check each case: `got` against `want`.
    fn check(cases: &[Case]) {
        for (i, &(got, want)) in cases.iter().enumerate() {
            assert_eq!((got.0, want.1.map(|_| got.1)), want, "case {i}");
        }
    }

    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn add_basic_and_rounding_modes() {
        // 1 + 2^-24 is a tie: RNE stays at 1.0, RP goes up, RZ/RM stay.
        let tiny = f(5.960_464_5e-8);
        check(&[
            (
                run(0, |fp| fp.add(f(1.0), f(2.0), false)),
                (f(3.0), Some(0)),
            ),
            (
                run(0, |fp| fp.add(f(1.0), tiny, false)),
                (f(1.0), Some(IXC)),
            ),
            (
                run(1 << 22, |fp| fp.add(f(1.0), tiny, false)),
                (0x3F80_0001, None),
            ),
            (
                run(3 << 22, |fp| fp.add(f(1.0), tiny, false)),
                (f(1.0), None),
            ),
            // x - x = +0, or -0 in round-to-minus-infinity mode
            (run(0, |fp| fp.add(f(1.5), f(1.5), true)), (0, None)),
            (
                run(2 << 22, |fp| fp.add(f(1.5), f(1.5), true)),
                (0x8000_0000, None),
            ),
            // inf - inf
            (
                run(0, |fp| fp.add(inf(false), inf(false), true)),
                (DEFAULT_NAN, Some(IOC)),
            ),
        ]);
    }

    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn add_far_apart_sticky() {
        // 1.0 - 2^-100 rounds to 1.0 in RNE but to the next value below 1.0 in RZ/RM.
        let small = 0x0D80_0000; // 2^-100
        check(&[
            (run(0, |fp| fp.add(f(1.0), small, true)), (f(1.0), None)),
            (
                run(3 << 22, |fp| fp.add(f(1.0), small, true)),
                (0x3F7F_FFFF, None),
            ),
            (
                run(2 << 22, |fp| fp.add(f(1.0), small, true)),
                (0x3F7F_FFFF, None),
            ),
            (
                run(1 << 22, |fp| fp.add(f(1.0), small, true)),
                (f(1.0), None),
            ),
        ]);
    }

    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn nan_propagation_and_default_nan() {
        let snan = 0x7F80_0001;
        check(&[
            (
                run(0, |fp| fp.add(f(1.0), snan, false)),
                (0x7FC0_0001, Some(IOC)),
            ),
            (
                run(0, |fp| fp.add(0xFFC0_1234, f(1.0), false)),
                (0xFFC0_1234, Some(0)),
            ),
            (
                run(DN, |fp| fp.add(0xFFC0_1234, f(1.0), false)),
                (DEFAULT_NAN, None),
            ),
            // a signalling NaN in either position wins over a quiet NaN before it
            (
                run(0, |fp| fp.mul(0x7FC0_0005, 0x7F80_0007)),
                (0x7FC0_0007, Some(IOC)),
            ),
        ]);
    }

    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn denormals_and_flush_to_zero() {
        check(&[
            // smallest denormal * 0.5: underflow + inexact, result 0 (RNE ties to even)
            (run(0, |fp| fp.mul(1, f(0.5))), (0, Some(UFC | IXC))),
            // exact denormal result: no underflow flag
            (run(0, |fp| fp.mul(2, f(0.5))), (1, Some(0))),
            // FZ: denormal input flushed (IDC), tiny result flushed (UFC, not IXC)
            (run(FZ, |fp| fp.add(1, f(0.0), false)), (0, Some(IDC))),
            (run(FZ, |fp| fp.mul(0x0080_0000, f(0.5))), (0, Some(UFC))),
        ]);
    }

    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn overflow_by_mode() {
        let max = 0x7F7F_FFFF;
        check(&[
            (
                run(0, |fp| fp.mul(max, f(2.0))),
                (0x7F80_0000, Some(OFC | IXC)),
            ),
            (run(3 << 22, |fp| fp.mul(max, f(2.0))), (max, None)),
            (run(1 << 22, |fp| fp.mul(max, f(-2.0))), (0xFF7F_FFFF, None)),
            (run(2 << 22, |fp| fp.mul(max, f(-2.0))), (0xFF80_0000, None)),
        ]);
    }

    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn div_sqrt_fma() {
        // fused: (1+2^-12)^2 - 1 - 2^-11 = 2^-24 exactly
        let a = f(1.0 + 1.0 / 4096.0);
        let c = f(-(1.0 + 1.0 / 2048.0));
        check(&[
            (
                run(0, |fp| fp.div(f(1.0), f(3.0))),
                (f(1.0 / 3.0), Some(IXC)),
            ),
            (run(0, |fp| fp.div(f(1.0), 0)), (0x7F80_0000, Some(DZC))),
            (
                run(0, |fp| fp.sqrt(f(2.0))),
                (f(std::f32::consts::SQRT_2), None),
            ),
            (run(0, |fp| fp.sqrt(f(16.0))), (f(4.0), None)),
            (run(0, |fp| fp.sqrt(f(-1.0))), (DEFAULT_NAN, Some(IOC))),
            (run(0, |fp| fp.sqrt(0x8000_0000)), (0x8000_0000, None)),
            (
                run(0, |fp| fp.mul_add(c, a, a)),
                (f(5.960_464_5e-8), Some(0)),
            ),
        ]);
    }

    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn conversions() {
        let to = |(x, fpscr): (u32, u32), (m, fb): (u32, u32), (u, rz): (bool, bool)| {
            run(fpscr, |fp| fp.to_fixed(x, (m, fb), (u, rz)))
        };
        check(&[
            (to((f(2.5), 0), (32, 0), (false, false)), (2, Some(IXC))),
            (to((f(3.5), 0), (32, 0), (false, false)), (4, None)),
            (
                to((f(-2.5), 0), (32, 0), (false, true)),
                ((-2i32) as u32, None),
            ),
            (
                to((f(-2.5), 2 << 22), (32, 0), (false, false)),
                ((-3i32) as u32, None),
            ),
            (to((f(-1.0), 0), (32, 0), (true, true)), (0, Some(IOC))),
            (to((DEFAULT_NAN, 0), (32, 0), (false, true)), (0, Some(IOC))),
            (
                to((f(1e20), 0), (32, 0), (false, true)),
                (0x7FFF_FFFF, None),
            ),
            (to((f(1.5), 0), (16, 4), (false, true)), (24, None)),
            (
                run(0, |fp| fp.from_fixed(0x8000_0000, (32, 0), (false, false))),
                (f(-2147483648.0), Some(0)),
            ),
            (
                run(0, |fp| fp.from_fixed(0xFFFF_FFFF, (32, 0), (true, false))),
                (f(4294967296.0), Some(IXC)),
            ),
            (
                run(0, |fp| fp.from_fixed(0x18, (16, 4), (false, true))),
                (f(1.5), None),
            ),
        ]);
    }

    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn half_precision() {
        check(&[
            (run(0, |fp| fp.single_to_half(f(1.0))), (0x3C00, None)),
            (run(0, |fp| fp.half_to_single(0x3C00)), (f(1.0), None)),
            (run(0, |fp| fp.single_to_half(f(65520.0))), (0x7C00, None)),
            (run(AHP, |fp| fp.single_to_half(f(65520.0))), (0x7C00, None)),
            (
                run(AHP, |fp| fp.single_to_half(f(200000.0))),
                (0x7FFF, None),
            ),
            (run(AHP, |fp| fp.half_to_single(0x7C00)), (f(65536.0), None)),
            (
                run(0, |fp| fp.half_to_single(0x0001)),
                (f(5.960_464_5e-8), None),
            ),
            (run(0, |fp| fp.single_to_half(f(5.960_464_5e-8))), (1, None)),
            // FZ does not apply to the half-precision result
            (
                run(FZ, |fp| fp.single_to_half(f(5.960_464_5e-8))),
                (1, Some(0)),
            ),
        ]);
    }

    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn compare_flags() {
        check(&[
            (
                run(0, |fp| fp.compare(f(1.0), f(2.0), false)),
                (0b1000, Some(0)),
            ),
            (
                run(0, |fp| fp.compare(f(2.0), f(2.0), false)),
                (0b0110, Some(0)),
            ),
            (
                run(0, |fp| fp.compare(f(-0.0), f(0.0), false)),
                (0b0110, Some(0)),
            ),
            (
                run(0, |fp| fp.compare(f(-3.0), f(-2.0), false)),
                (0b1000, Some(0)),
            ),
            (
                run(0, |fp| fp.compare(DEFAULT_NAN, f(2.0), false)),
                (0b0011, Some(0)),
            ),
            (
                run(0, |fp| fp.compare(DEFAULT_NAN, f(2.0), true)),
                (0b0011, Some(IOC)),
            ),
        ]);
    }

    /// Cross-check exactly-representable cases against host IEEE arithmetic (RNE, no FZ):
    /// host f32 ops are correctly rounded, so results must match bit for bit.
    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn host_cross_check_rne() {
        let mut seed = 0x1234_5678_9abc_def0u64;
        let mut next = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed as u32
        };
        for _ in 0..200_000 {
            let a = next();
            let b = next();
            let (fa, fb) = (f32::from_bits(a), f32::from_bits(b));
            if fa.is_nan() || fb.is_nan() {
                continue;
            }
            let mut fp = Fp::new(0);
            // NaN-ness decides, not the host's NaN bits: Rust leaves them unspecified, and an
            // optimised build folds a select on is_nan() into the host's own NaN (0xFFC00000)
            let chk = |ours: u32, host: f32| {
                if host.is_nan() {
                    assert_eq!(ours, DEFAULT_NAN, "{a:08x} {b:08x}");
                } else {
                    assert_eq!(ours, host.to_bits(), "{a:08x} {b:08x}");
                }
            };
            chk(fp.add(a, b, false), fa + fb);
            chk(fp.add(a, b, true), fa - fb);
            chk(fp.mul(a, b), fa * fb);
            chk(fp.div(a, b), fa / fb);
            chk(fp.mul_add(a, b, a), fb.mul_add(fa, fa));
            chk(fp.sqrt(a), fa.sqrt());
        }
    }
}
