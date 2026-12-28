// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Disassembly of decoded instructions for traces and the debugger (UAL-like syntax).

use crate::decode::*;

const REG: [&str; 16] = [
    "r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "sp", "lr",
    "pc",
];
const COND: [&str; 16] = [
    "eq", "ne", "cs", "cc", "mi", "pl", "vs", "vc", "hi", "ls", "ge", "lt", "gt", "le", "", "",
];

// TRLC-LINKS: REQ-SIM-040
fn r(n: u8) -> &'static str {
    REG[n as usize & 15]
}

// TRLC-LINKS: REQ-SIM-040
fn sh(s: Shift, a: u8) -> String {
    match (s, a) {
        (Shift::Lsl, 0) => String::new(),
        (Shift::Rrx, _) => ", rrx".into(),
        (s, a) => format!(", {} #{a}", format!("{s:?}").to_lowercase()),
    }
}

// TRLC-LINKS: REQ-SIM-040
fn list(l: u16) -> String {
    let v: Vec<&str> = (0..16)
        .filter(|i| l >> i & 1 != 0)
        .map(|i| REG[i])
        .collect();
    format!("{{{}}}", v.join(", "))
}

// TRLC-LINKS: REQ-SIM-040
/// `s` if `b`, else nothing.
fn opt(b: bool, s: &'static str) -> &'static str {
    if b {
        s
    } else {
        ""
    }
}

// TRLC-LINKS: REQ-SIM-040
/// `t` if `b`, else `f`.
fn pick(b: bool, t: &'static str, f: &'static str) -> &'static str {
    if b {
        t
    } else {
        f
    }
}

// TRLC-LINKS: REQ-SIM-040
/// `t` if `b`, else `f`.
fn pick_n(b: bool, t: u32, f: u32) -> u32 {
    if b {
        t
    } else {
        f
    }
}

// TRLC-LINKS: REQ-SIM-040
/// The lower-case name of a decoded field.
fn lc(x: &dyn std::fmt::Debug) -> String {
    format!("{x:?}").to_lowercase()
}

// TRLC-LINKS: REQ-SIM-040
/// The size suffix of LDREX/STREX (1 byte, 2 halfword, else word).
fn size_sfx(size: u8) -> &'static str {
    match size {
        1 => "b",
        2 => "h",
        _ => "",
    }
}

// TRLC-LINKS: REQ-SIM-040
/// Whether a load/store multiple is written as PUSH/POP: SP with writeback, loading
/// incrementing after or storing decrementing before.
fn stack_form(rn: u8, wback: bool, pop_or_push: bool) -> bool {
    rn == 13 && wback && pop_or_push
}

// TRLC-LINKS: REQ-SIM-040
/// The text of an IT instruction (then/else pattern and first condition).
fn it_text(firstcond: u8, mask: u8) -> String {
    let mut s = String::from("it");
    let tz = mask.trailing_zeros();
    for k in (tz + 1..4).rev() {
        let b = (mask >> k) & 1;
        s.push(if b == (firstcond & 1) { 't' } else { 'e' });
    }
    format!("{s} {}", COND[firstcond as usize & 15])
}

// TRLC-LINKS: REQ-SIM-040
fn sfx(s: S) -> &'static str {
    match s {
        S::No => "",
        _ => "s",
    }
}

// TRLC-LINKS: REQ-SIM-040
fn am(rn: u8, a: Am, pc: u32) -> String {
    match a {
        Am::Off(0) => format!("[{}]", r(rn)),
        Am::Off(i) => format!("[{}, #{i}]", r(rn)),
        Am::Pre(i) => format!("[{}, #{i}]!", r(rn)),
        Am::Post(i) => format!("[{}], #{i}", r(rn)),
        Am::Reg(m, 0) => format!("[{}, {}]", r(rn), r(m)),
        Am::Reg(m, s) => format!("[{}, {}, lsl #{s}]", r(rn), r(m)),
        Am::Lit(i) => format!("[pc, #{i}] ; {:#x}", ((pc + 4) & !3).wrapping_add(i as u32)),
    }
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble `op` located at `pc`.
pub fn disasm(op: &Op, pc: u32) -> String {
    GROUPS
        .iter()
        .find_map(|g| g(op, pc))
        .unwrap_or_else(|| format!("{op:?}"))
}

/// The disassemblers of the instruction groups (each returns None for the other groups).
type DisFn = fn(&Op, u32) -> Option<String>;
const GROUPS: [DisFn; 20] = [
    dis_dpi, dis_dpr, dis_ldst, dis_excl, dis_branch, dis_lsm, dis_simple, dis_sys, dis_mul,
    dis_smla, dis_smlad, dis_long, dis_sat, dis_bits, dis_ext, dis_varith, dis_vcvt, dis_vmov,
    dis_vls, dis_vlsm,
];

// TRLC-LINKS: REQ-SIM-040
/// Disassemble data processing with an immediate, register-shifted shifts, ADR, MOVW.
fn dis_dpi(op: &Op, pc: u32) -> Option<String> {
    Some(match *op {
        Op::DpI {
            op, s, rd, rn, imm, ..
        } => match op {
            Dp::Mov | Dp::Mvn => format!("{}{} {}, #{imm:#x}", lc(&op), sfx(s), r(rd)),
            Dp::Tst | Dp::Teq | Dp::Cmp | Dp::Cmn => format!("{} {}, #{imm:#x}", lc(&op), r(rn)),
            _ => format!("{}{} {}, {}, #{imm:#x}", lc(&op), sfx(s), r(rd), r(rn)),
        },
        Op::ShR { s, rd, rn, rm, sh } => {
            format!("{}{} {}, {}, {}", lc(&sh), sfx(s), r(rd), r(rn), r(rm))
        }
        Op::Adr { rd, imm } => format!(
            "adr {}, {:#x}",
            r(rd),
            ((pc + 4) & !3).wrapping_add(imm as u32)
        ),
        Op::Movw { rd, imm } => format!("movw {}, #{imm:#x}", r(rd)),
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble data processing with a (shifted) register.
fn dis_dpr(op: &Op, _pc: u32) -> Option<String> {
    Some(match *op {
        Op::DpR {
            op,
            s,
            rd,
            rn,
            rm,
            sh: t,
            amt,
        } => match op {
            Dp::Mov if t != Shift::Lsl || amt != 0 => {
                format!("{}{} {}, {}, #{amt}", lc(&t), sfx(s), r(rd), r(rm))
            }
            Dp::Mov | Dp::Mvn => {
                format!("{}{} {}, {}{}", lc(&op), sfx(s), r(rd), r(rm), sh(t, amt))
            }
            Dp::Tst | Dp::Teq | Dp::Cmp | Dp::Cmn => {
                format!("{} {}, {}{}", lc(&op), r(rn), r(rm), sh(t, amt))
            }
            _ => format!(
                "{}{} {}, {}, {}{}",
                lc(&op),
                sfx(s),
                r(rd),
                r(rn),
                r(rm),
                sh(t, amt)
            ),
        },
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble single and dual loads and stores, table branches.
fn dis_ldst(op: &Op, pc: u32) -> Option<String> {
    Some(match *op {
        Op::Tb { h, rn, rm } => {
            if h {
                format!("tbh [{}, {}, lsl #1]", r(rn), r(rm))
            } else {
                format!("tbb [{}, {}]", r(rn), r(rm))
            }
        }
        Op::Ls {
            k,
            rt,
            rn,
            am: a,
            unpriv,
        } => format!(
            "{}{} {}, {}",
            lc(&k),
            opt(unpriv, "t"),
            r(rt),
            am(rn, a, pc)
        ),
        Op::Ld2 {
            load,
            rt,
            rt2,
            rn,
            am: a,
        } => format!(
            "{} {}, {}, {}",
            pick(load, "ldrd", "strd"),
            r(rt),
            r(rt2),
            am(rn, a, pc)
        ),
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble exclusive loads and stores.
fn dis_excl(op: &Op, _pc: u32) -> Option<String> {
    Some(match *op {
        Op::Ldrex { size, rt, rn, imm } => {
            let s = size_sfx(size);
            format!("ldrex{s} {}, [{}, #{imm}]", r(rt), r(rn))
        }
        Op::Strex {
            size,
            rd,
            rt,
            rn,
            imm,
        } => {
            let s = size_sfx(size);
            format!("strex{s} {}, {}, [{}, #{imm}]", r(rd), r(rt), r(rn))
        }
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble branches.
fn dis_branch(op: &Op, pc: u32) -> Option<String> {
    Some(match *op {
        Op::B { cond, off } => format!(
            "b{} {:#x}",
            COND[cond as usize & 15],
            (pc + 4).wrapping_add(off as u32)
        ),
        Op::Bl { off } => format!("bl {:#x}", (pc + 4).wrapping_add(off as u32)),
        Op::Bx { rm } => format!("bx {}", r(rm)),
        Op::Blx { rm } => format!("blx {}", r(rm)),
        Op::Cbz { nz, rn, off } => {
            format!("cb{}z {}, {:#x}", opt(nz, "n"), r(rn), pc + 4 + off as u32)
        }
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble load/store multiple, IT, VMSR.
fn dis_lsm(op: &Op, _pc: u32) -> Option<String> {
    Some(match *op {
        Op::Lsm {
            load,
            db,
            rn,
            list: l,
            wback,
        } => {
            if stack_form(rn, wback, load != db) {
                format!("{} {}", pick(load, "pop", "push"), list(l))
            } else {
                format!(
                    "{}{} {}{}, {}",
                    pick(load, "ldm", "stm"),
                    opt(db, "db"),
                    r(rn),
                    opt(wback, "!"),
                    list(l)
                )
            }
        }
        Op::It { firstcond, mask } => it_text(firstcond, mask),
        Op::Vmsr { rt } => format!("vmsr fpscr, {}", r(rt)),
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble instructions without operands, CLREX and SVC.
fn dis_simple(op: &Op, _pc: u32) -> Option<String> {
    Some(match *op {
        Op::Undef => "udf".into(),
        Op::Nocp => "cdp/ldc/mcr (no coprocessor)".into(),
        Op::FpUndef => "vfp (undefined)".into(),
        Op::Nop => "nop".into(),
        Op::Clrex => "clrex".into(),
        Op::Svc { imm } => format!("svc #{imm}"),
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble BKPT, hints, barriers and special-register access.
fn dis_sys(op: &Op, _pc: u32) -> Option<String> {
    Some(match *op {
        Op::Bkpt { imm } => format!("bkpt #{imm}"),
        Op::Hint(h) => lc(&h),
        Op::Barrier(b) => format!("{} sy", lc(&b)),
        Op::Mrs { rd, sysm } => format!("mrs {}, {}", r(rd), sysreg(sysm)),
        Op::Msr { rn, sysm, .. } => format!("msr {}, {}", sysreg(sysm), r(rn)),
        Op::Cps { disable, i, f } => format!(
            "cps{} {}{}",
            pick(disable, "id", "ie"),
            opt(i, "i"),
            opt(f, "f")
        ),
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble MOVT, multiplies, divides and byte reversal.
fn dis_mul(op: &Op, _pc: u32) -> Option<String> {
    Some(match *op {
        Op::Movt { rd, imm } => format!("movt {}, #{imm:#x}", r(rd)),
        Op::Mul { s, rd, rn, rm } => format!("mul{} {}, {}, {}", sfx(s), r(rd), r(rn), r(rm)),
        Op::Mla {
            rd,
            rn,
            rm,
            ra,
            sub,
        } => format!(
            "{} {}, {}, {}, {}",
            pick(sub, "mls", "mla"),
            r(rd),
            r(rn),
            r(rm),
            r(ra)
        ),
        Op::MulL { op, lo, hi, rn, rm } => {
            format!("{} {}, {}, {}, {}", lc(&op), r(lo), r(hi), r(rn), r(rm))
        }
        Op::Div { signed, rd, rn, rm } => format!(
            "{}div {}, {}, {}",
            pick(signed, "s", "u"),
            r(rd),
            r(rn),
            r(rm)
        ),
        Op::Rev { k, rd, rm } => format!("{} {}, {}", lc(&k), r(rd), r(rm)),
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble halfword and word multiply-accumulates, USADA8.
fn dis_smla(op: &Op, _pc: u32) -> Option<String> {
    Some(match *op {
        Op::Smlaxy {
            rd,
            rn,
            rm,
            ra,
            nh,
            mh,
        } => {
            let x = pick(nh, "t", "b");
            let y = pick(mh, "t", "b");
            if ra == 15 {
                format!("smul{x}{y} {}, {}, {}", r(rd), r(rn), r(rm))
            } else {
                format!("smla{x}{y} {}, {}, {}, {}", r(rd), r(rn), r(rm), r(ra))
            }
        }
        Op::Smlaw { rd, rn, rm, ra, mh } => {
            let y = pick(mh, "t", "b");
            if ra == 15 {
                format!("smulw{y} {}, {}, {}", r(rd), r(rn), r(rm))
            } else {
                format!("smlaw{y} {}, {}, {}, {}", r(rd), r(rn), r(rm), r(ra))
            }
        }
        Op::Usada8 { rd, rn, rm, ra } => {
            if ra == 15 {
                format!("usad8 {}, {}, {}", r(rd), r(rn), r(rm))
            } else {
                format!("usada8 {}, {}, {}, {}", r(rd), r(rn), r(rm), r(ra))
            }
        }
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble dual and most-significant-word multiply-accumulates.
fn dis_smlad(op: &Op, _pc: u32) -> Option<String> {
    Some(match *op {
        Op::Smlad {
            rd,
            rn,
            rm,
            ra,
            x,
            sub,
        } => {
            let x = opt(x, "x");
            match (ra == 15, sub) {
                (true, false) => format!("smuad{x} {}, {}, {}", r(rd), r(rn), r(rm)),
                (true, true) => format!("smusd{x} {}, {}, {}", r(rd), r(rn), r(rm)),
                (false, s) => format!(
                    "{}{x} {}, {}, {}, {}",
                    pick(s, "smlsd", "smlad"),
                    r(rd),
                    r(rn),
                    r(rm),
                    r(ra)
                ),
            }
        }
        Op::Smmla {
            rd,
            rn,
            rm,
            ra,
            r: rr,
            sub,
        } => {
            let x = opt(rr, "r");
            if ra == 15 && !sub {
                format!("smmul{x} {}, {}, {}", r(rd), r(rn), r(rm))
            } else {
                format!(
                    "{}{x} {}, {}, {}, {}",
                    pick(sub, "smmls", "smmla"),
                    r(rd),
                    r(rn),
                    r(rm),
                    r(ra)
                )
            }
        }
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble long halfword and dual multiply-accumulates.
fn dis_long(op: &Op, _pc: u32) -> Option<String> {
    Some(match *op {
        Op::Smlalxy {
            lo,
            hi,
            rn,
            rm,
            nh,
            mh,
        } => {
            format!(
                "smlal{}{} {}, {}, {}, {}",
                pick(nh, "t", "b"),
                pick(mh, "t", "b"),
                r(lo),
                r(hi),
                r(rn),
                r(rm)
            )
        }
        Op::Smlald {
            lo,
            hi,
            rn,
            rm,
            x,
            sub,
        } => {
            format!(
                "{}{} {}, {}, {}, {}",
                pick(sub, "smlsld", "smlald"),
                opt(x, "x"),
                r(lo),
                r(hi),
                r(rn),
                r(rm)
            )
        }
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble saturation.
fn dis_sat(op: &Op, _pc: u32) -> Option<String> {
    Some(match *op {
        Op::Sat {
            unsigned,
            rd,
            rn,
            sat,
            asr,
            amt,
        } => {
            let s = if amt == 0 && !asr {
                String::new()
            } else {
                format!(", {} #{amt}", pick(asr, "asr", "lsl"))
            };
            format!(
                "{}sat {}, #{sat}, {}{s}",
                pick(unsigned, "u", "s"),
                r(rd),
                r(rn)
            )
        }
        Op::Sat16 {
            unsigned,
            rd,
            rn,
            sat,
        } => format!(
            "{}sat16 {}, #{sat}, {}",
            pick(unsigned, "u", "s"),
            r(rd),
            r(rn)
        ),
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble bit fields, parallel and saturating arithmetic, CLZ.
fn dis_bits(op: &Op, _pc: u32) -> Option<String> {
    Some(match *op {
        Op::Bfx {
            signed,
            rd,
            rn,
            lsb,
            width,
        } => format!(
            "{}bfx {}, {}, #{lsb}, #{width}",
            pick(signed, "s", "u"),
            r(rd),
            r(rn)
        ),
        Op::Bfi { rd, rn, lsb, msb } => {
            if rn == 15 {
                format!("bfc {}, #{lsb}, #{}", r(rd), msb as i32 - lsb as i32 + 1)
            } else {
                format!(
                    "bfi {}, {}, #{lsb}, #{}",
                    r(rd),
                    r(rn),
                    msb as i32 - lsb as i32 + 1
                )
            }
        }
        Op::Par { op, k, rd, rn, rm } => {
            format!("{}{} {}, {}, {}", lc(&k), lc(&op), r(rd), r(rn), r(rm))
        }
        Op::Q { op, rd, rn, rm } => format!("{} {}, {}, {}", lc(&op), r(rd), r(rm), r(rn)),
        Op::Clz { rd, rm } => format!("clz {}, {}", r(rd), r(rm)),
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble extends, SEL, PKH.
fn dis_ext(op: &Op, _pc: u32) -> Option<String> {
    Some(match *op {
        Op::Ext { k, rd, rn, rm, rot } => {
            let name = lc(&k);
            let rs = if rot != 0 {
                format!(", ror #{rot}")
            } else {
                String::new()
            };
            if rn == 15 {
                format!("{name} {}, {}{rs}", r(rd), r(rm))
            } else {
                let n = name.replacen("xt", "xta", 1);
                format!("{n} {}, {}, {}{rs}", r(rd), r(rn), r(rm))
            }
        }
        Op::Sel { rd, rn, rm } => format!("sel {}, {}, {}", r(rd), r(rn), r(rm)),
        Op::Pkh {
            rd,
            rn,
            rm,
            tb,
            amt,
        } => {
            if tb {
                format!("pkhtb {}, {}, {}, asr #{amt}", r(rd), r(rn), r(rm))
            } else {
                format!("pkhbt {}, {}, {}, lsl #{amt}", r(rd), r(rn), r(rm))
            }
        }
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble VFP arithmetic, immediate moves, compares and float-to-integer conversion.
fn dis_varith(op: &Op, _pc: u32) -> Option<String> {
    Some(match *op {
        Op::V3 { op, d, n, m } => format!("v{}.f32 s{d}, s{n}, s{m}", lc(&op)),
        Op::V2 { op, d, m } => format!("v{}.f32 s{d}, s{m}", lc(&op)),
        Op::VMovI { d, imm } => format!("vmov.f32 s{d}, #{}", f32::from_bits(imm)),
        Op::VCmp { d, m, e, zero } => {
            if zero {
                format!("vcmp{}.f32 s{d}, #0.0", opt(e, "e"))
            } else {
                format!("vcmp{}.f32 s{d}, s{m}", opt(e, "e"))
            }
        }
        Op::VCvtFI { d, m, signed, rz } => format!(
            "vcvt{}.{}32.f32 s{d}, s{m}",
            pick(rz, "", "r"),
            pick(signed, "s", "u")
        ),
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble VFP integer, fixed-point and half-precision conversions.
fn dis_vcvt(op: &Op, _pc: u32) -> Option<String> {
    Some(match *op {
        Op::VCvtIF { d, m, signed } => {
            format!("vcvt.f32.{}32 s{d}, s{m}", pick(signed, "s", "u"))
        }
        Op::VCvtFx {
            d,
            to_fixed,
            unsigned,
            size16,
            fbits,
        } => {
            let t = format!("{}{}", pick(unsigned, "u", "s"), pick_n(size16, 16, 32));
            if to_fixed {
                format!("vcvt.{t}.f32 s{d}, s{d}, #{fbits}")
            } else {
                format!("vcvt.f32.{t} s{d}, s{d}, #{fbits}")
            }
        }
        Op::VCvtH { d, m, to_half, top } => {
            let tb = pick(top, "t", "b");
            if to_half {
                format!("vcvt{tb}.f16.f32 s{d}, s{m}")
            } else {
                format!("vcvt{tb}.f32.f16 s{d}, s{m}")
            }
        }
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble VFP moves to and from core registers.
fn dis_vmov(op: &Op, _pc: u32) -> Option<String> {
    Some(match *op {
        Op::VMovRS { rt, n, to_core } => {
            if to_core {
                format!("vmov {}, s{n}", r(rt))
            } else {
                format!("vmov s{n}, {}", r(rt))
            }
        }
        Op::VMovRRS {
            rt,
            rt2,
            m,
            to_core,
        } => {
            if to_core {
                format!("vmov {}, {}, s{m}, s{}", r(rt), r(rt2), m + 1)
            } else {
                format!("vmov s{m}, s{}, {}, {}", m + 1, r(rt), r(rt2))
            }
        }
        Op::VMovScalar { rt, s, to_core } => {
            if to_core {
                format!("vmov {}, d{}[{}]", r(rt), s / 2, s & 1)
            } else {
                format!("vmov d{}[{}], {}", s / 2, s & 1, r(rt))
            }
        }
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble VMRS and VFP single loads and stores.
fn dis_vls(op: &Op, _pc: u32) -> Option<String> {
    Some(match *op {
        Op::Vmrs { rt } => {
            if rt == 15 {
                "vmrs APSR_nzcv, fpscr".into()
            } else {
                format!("vmrs {}, fpscr", r(rt))
            }
        }
        Op::Vldr {
            load,
            d,
            words,
            rn,
            imm,
        } => {
            let reg = if words == 2 {
                format!("d{}", d / 2)
            } else {
                format!("s{d}")
            };
            format!("{} {reg}, [{}, #{imm}]", pick(load, "vldr", "vstr"), r(rn))
        }
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-040
/// Disassemble VFP load/store multiple.
fn dis_vlsm(op: &Op, _pc: u32) -> Option<String> {
    Some(match *op {
        Op::Vlsm {
            load,
            db,
            wback,
            rn,
            d,
            words,
            ..
        } => {
            let regs = format!("{{s{d}-s{}}}", d as u32 + words as u32 - 1);
            if stack_form(rn, wback, load != db) {
                format!("{} {regs}", pick(load, "vpop", "vpush"))
            } else {
                format!(
                    "{}{} {}{}, {regs}",
                    pick(load, "vldm", "vstm"),
                    pick(db, "db", "ia"),
                    r(rn),
                    opt(wback, "!")
                )
            }
        }
        _ => return None,
    })
}

/// The names of the special registers by SYSm (B5.1.1).
const SYSREG: [(u8, &str); 14] = [
    (0, "apsr"),
    (1, "iapsr"),
    (2, "eapsr"),
    (3, "xpsr"),
    (5, "ipsr"),
    (6, "epsr"),
    (7, "iepsr"),
    (8, "msp"),
    (9, "psp"),
    (16, "primask"),
    (17, "basepri"),
    (18, "basepri_max"),
    (19, "faultmask"),
    (20, "control"),
];

// TRLC-LINKS: REQ-SIM-040
fn sysreg(s: u8) -> String {
    SYSREG
        .iter()
        .find(|e| e.0 == s)
        .map_or_else(|| format!("sysm{s}"), |e| e.1.into())
}
