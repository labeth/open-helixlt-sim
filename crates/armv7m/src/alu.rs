// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Integer helper functions of the Armv7-M ARM pseudocode (A2.2, A7.4).

use crate::decode::Shift;

// TRLC-LINKS: REQ-SIM-001
/// Shift_C (A7.4.2) of `v` by `(sh, amount)`. `amount` 0 returns the value and carry unchanged.
#[inline]
pub fn shift_c(v: u32, (sh, amount): (Shift, u32), carry: bool) -> (u32, bool) {
    if amount == 0 && sh != Shift::Rrx {
        return (v, carry);
    }
    match sh {
        Shift::Lsl => lsl_c(v, amount),
        Shift::Lsr => lsr_c(v, amount),
        Shift::Asr => asr_c(v, amount),
        Shift::Ror => {
            let r = v.rotate_right(amount & 31);
            (r, r >> 31 != 0)
        }
        Shift::Rrx => (((carry as u32) << 31) | (v >> 1), v & 1 != 0),
    }
}

// TRLC-LINKS: REQ-SIM-001
/// LSL_C (A7.4.2) for `amount` >= 1.
#[inline]
fn lsl_c(v: u32, amount: u32) -> (u32, bool) {
    if amount < 32 {
        (v << amount, (v >> (32 - amount)) & 1 != 0)
    } else if amount == 32 {
        (0, v & 1 != 0)
    } else {
        (0, false)
    }
}

// TRLC-LINKS: REQ-SIM-001
/// LSR_C (A7.4.2) for `amount` >= 1.
#[inline]
fn lsr_c(v: u32, amount: u32) -> (u32, bool) {
    if amount < 32 {
        (v >> amount, (v >> (amount - 1)) & 1 != 0)
    } else if amount == 32 {
        (0, v >> 31 != 0)
    } else {
        (0, false)
    }
}

// TRLC-LINKS: REQ-SIM-001
/// ASR_C (A7.4.2) for `amount` >= 1.
#[inline]
fn asr_c(v: u32, amount: u32) -> (u32, bool) {
    if amount < 32 {
        (((v as i32) >> amount) as u32, (v >> (amount - 1)) & 1 != 0)
    } else {
        let s = ((v as i32) >> 31) as u32;
        (s, s & 1 != 0)
    }
}

// TRLC-LINKS: REQ-SIM-001
/// AddWithCarry (A2.2.1): (result, carry_out, overflow).
#[inline]
pub fn add_with_carry(x: u32, y: u32, c: bool) -> (u32, bool, bool) {
    let (s1, c1) = x.overflowing_add(y);
    let (s2, c2) = s1.overflowing_add(c as u32);
    let v = ((x ^ s2) & (y ^ s2)) >> 31 != 0;
    (s2, c1 | c2, v)
}

// TRLC-LINKS: REQ-SIM-001
/// SignedSatQ (A2.2.1): saturate `i` to an `n`-bit signed value (1 <= n <= 32).
#[inline]
pub fn signed_sat_q(i: i64, n: u32) -> (u32, bool) {
    let max = (1i64 << (n - 1)) - 1;
    let min = -(1i64 << (n - 1));
    if i > max {
        (max as u32, true)
    } else if i < min {
        (min as u32, true)
    } else {
        (i as u32, false)
    }
}

// TRLC-LINKS: REQ-SIM-001
/// UnsignedSatQ (A2.2.1): saturate `i` to an `n`-bit unsigned value (0 <= n <= 31).
#[inline]
pub fn unsigned_sat_q(i: i64, n: u32) -> (u32, bool) {
    let max = (1i64 << n) - 1;
    if i > max {
        (max as u32, true)
    } else if i < 0 {
        (0, true)
    } else {
        (i as u32, false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-001
    #[test]
    fn shifts_per_pseudocode() {
        let cases = [
            (0x8000_0001, Shift::Lsl, 1, false, (2, true)),
            (0x8000_0001, Shift::Lsl, 32, false, (0, true)),
            (0x8000_0001, Shift::Lsl, 33, true, (0, false)),
            (0x8000_0001, Shift::Lsr, 32, false, (0, true)),
            (0x8000_0000, Shift::Asr, 40, false, (0xFFFF_FFFF, true)),
            (0x8000_0001, Shift::Ror, 32, false, (0x8000_0001, true)),
            (0x8000_0001, Shift::Ror, 0, false, (0x8000_0001, false)),
            (3, Shift::Rrx, 1, true, (0x8000_0001, true)),
            (5, Shift::Lsr, 0, true, (5, true)),
        ];
        for (v, sh, n, c, want) in cases {
            assert_eq!(shift_c(v, (sh, n), c), want, "{v:#x} {sh:?} {n} {c}");
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    #[test]
    fn add_with_carry_flags() {
        let cases = [
            (0x7FFF_FFFF, 1, false, (0x8000_0000, false, true)),
            (0xFFFF_FFFF, 1, false, (0, true, false)),
            (0xFFFF_FFFF, 0, true, (0, true, false)),
            // SUB 0 - 1 = NOT(1) + 1
            (0, !1, true, (0xFFFF_FFFF, false, false)),
            (0x8000_0000, !1, true, (0x7FFF_FFFF, true, true)),
        ];
        for (x, y, c, want) in cases {
            assert_eq!(add_with_carry(x, y, c), want, "{x:#x} + {y:#x} + {c}");
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    #[test]
    fn saturation() {
        let signed = [
            (200, 8, (127, true)),
            (-200, 8, (0xFFFF_FF80, true)),
            (-5, 32, (-5i32 as u32, false)),
        ];
        for (i, n, want) in signed {
            assert_eq!(signed_sat_q(i, n), want, "SignedSatQ({i}, {n})");
        }
        let unsigned = [(-1, 8, (0, true)), (300, 8, (255, true)), (5, 0, (0, true))];
        for (i, n, want) in unsigned {
            assert_eq!(unsigned_sat_q(i, n), want, "UnsignedSatQ({i}, {n})");
        }
    }
}
