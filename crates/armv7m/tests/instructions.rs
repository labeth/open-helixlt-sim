// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Per-instruction tests: expected values computed by hand from the Operation pseudocode of
//! Armv7-M ARM A7.7 (encodings of our own test instructions shown as assembly).
mod common;
use common::*;

const N: u32 = 1 << 31;
const Z: u32 = 1 << 30;
const C: u32 = 1 << 29;
const V: u32 = 1 << 28;
const Q: u32 = 1 << 27;
const NZCV: u32 = N | Z | C | V;
const GE: u32 = 0xF << 16;

struct Case {
    asm: &'static str,
    enc: &'static [u8],
    init: &'static [(usize, u32)],
    apsr_in: u32,
    expect: &'static [(usize, u32)],
    mask: u32,
    apsr: u32,
}

/// A case: (instruction, encoding), (initial registers, APSR in), (expected registers, APSR
/// mask, expected APSR).
const fn c(
    (asm, enc): (&'static str, &'static [u8]),
    (init, apsr_in): (&'static [(usize, u32)], u32),
    (expect, mask, apsr): (&'static [(usize, u32)], u32, u32),
) -> Case {
    Case {
        asm,
        enc,
        init,
        apsr_in,
        expect,
        mask,
        apsr,
    }
}

#[rustfmt::skip]
const CASES: &[Case] = &[
    // ---- arithmetic and flags (A2.2.1 AddWithCarry)
    c(("adds r0, r1, r2", &[0x88, 0x18]), (&[(1, 0x7FFF_FFFF), (2, 1)], 0), (&[(0, 0x8000_0000)], NZCV, N | V)),
    c(("subs r0, r1, r2", &[0x88, 0x1a]), (&[(1, 0), (2, 1)], 0), (&[(0, 0xFFFF_FFFF)], NZCV, N)),
    c(("adcs r0, r1, r2", &[0x51, 0xeb, 0x02, 0x00]), (&[(1, 0xFFFF_FFFF), (2, 0)], C), (&[(0, 0)], NZCV, Z | C)),
    c(("sbcs r0, r1, r2", &[0x71, 0xeb, 0x02, 0x00]), (&[(1, 5), (2, 3)], 0), (&[(0, 1)], NZCV, C)),
    c(("rsbs r0, r1, #0", &[0x48, 0x42]), (&[(1, 0x8000_0000)], 0), (&[(0, 0x8000_0000)], NZCV, N | V)),
    c(("cmp r1, r2", &[0x91, 0x42]), (&[(0, 9), (1, 3), (2, 3)], N | V), (&[(0, 9)], NZCV, Z | C)),
    c(("cmn r1, r2", &[0xd1, 0x42]), (&[(1, 0xFFFF_FFFF), (2, 1)], 0), (&[], NZCV, Z | C)),
    // ---- shifts (A7.4.2 Shift_C): carry out, V unchanged
    c(("lsls r0, r1, #1", &[0x48, 0x00]), (&[(1, 0x8000_0001)], V), (&[(0, 2)], NZCV, C | V)),
    c(("lsrs r0, r1, #32", &[0x08, 0x08]), (&[(1, 0x8000_0000)], 0), (&[(0, 0)], NZCV, Z | C)),
    c(("asrs r0, r1, #32", &[0x08, 0x10]), (&[(1, 0x8000_0000)], 0), (&[(0, 0xFFFF_FFFF)], NZCV, N | C)),
    c(("lsls r0, r1 (by 32)", &[0x88, 0x40]), (&[(0, 1), (1, 32)], 0), (&[(0, 0)], NZCV, Z | C)),
    c(("rors.w r0, r1, r2", &[0x71, 0xfa, 0x02, 0xf0]), (&[(1, 0x8000_0001), (2, 1)], 0), (&[(0, 0xC000_0000)], NZCV, N | C)),
    c(("rrx r0, r1", &[0x4f, 0xea, 0x31, 0x00]), (&[(1, 3)], C), (&[(0, 0x8000_0001)], NZCV, C)),
    // ---- modified immediates (A5.3.2 ThumbExpandImm_C carry)
    c(("movs.w r0, #0x80000000", &[0x5f, 0xf0, 0x00, 0x40]), (&[], 0), (&[(0, 0x8000_0000)], NZCV, N | C)),
    c(("ands.w r0, r1, #0xff00ff00", &[0x11, 0xf0, 0xff, 0x20]), (&[(1, 0x1234_5678)], C), (&[(0, 0x1200_5600)], NZCV, C)),
    c(("orn r0, r1, r2", &[0x61, 0xea, 0x02, 0x00]), (&[(1, 0x0F), (2, 0xFFFF_FF00)], 0), (&[(0, 0xFF)], 0, 0)),
    c(("teq.w r1, #0x80000000", &[0x91, 0xf0, 0x00, 0x4f]), (&[(1, 0x8000_0000)], 0), (&[], NZCV, Z | C)),
    // ---- multiplies
    c(("mul r0, r1, r2", &[0x01, 0xfb, 0x02, 0xf0]), (&[(1, 0x1234_5678), (2, 9)], 0), (&[(0, 0xA3D7_0A38)], NZCV, 0)),
    c(("mla r0, r1, r2, r3", &[0x01, 0xfb, 0x02, 0x30]), (&[(1, 3), (2, 4), (3, 5)], 0), (&[(0, 17)], 0, 0)),
    c(("mls r0, r1, r2, r3", &[0x01, 0xfb, 0x12, 0x30]), (&[(1, 3), (2, 4), (3, 5)], 0), (&[(0, 0xFFFF_FFF9)], 0, 0)),
    c(("smull r0, r3, r1, r2", &[0x81, 0xfb, 0x02, 0x03]), (&[(1, 0xFFFF_FFFE), (2, 3)], 0), (&[(0, 0xFFFF_FFFA), (3, 0xFFFF_FFFF)], 0, 0)),
    c(("umull r0, r3, r1, r2", &[0xa1, 0xfb, 0x02, 0x03]), (&[(1, 0xFFFF_FFFF), (2, 0xFFFF_FFFF)], 0), (&[(0, 1), (3, 0xFFFF_FFFE)], 0, 0)),
    c(("smlal r0, r3, r1, r2", &[0xc1, 0xfb, 0x02, 0x03]), (&[(0, 0xFFFF_FFFF), (3, 1), (1, 1), (2, 1)], 0), (&[(0, 0), (3, 2)], 0, 0)),
    c(("umaal r0, r3, r1, r2", &[0xe1, 0xfb, 0x62, 0x03]), (&[(0, 0xFFFF_FFFF), (3, 0xFFFF_FFFF), (1, 0xFFFF_FFFF), (2, 0xFFFF_FFFF)], 0), (&[(0, 0xFFFF_FFFF), (3, 0xFFFF_FFFF)], 0, 0)),
    c(("sdiv r0, r1, r2", &[0x91, 0xfb, 0xf2, 0xf0]), (&[(1, (-7i32) as u32), (2, 2)], 0), (&[(0, (-3i32) as u32)], 0, 0)),
    c(("sdiv r0, r1, r2 (overflow)", &[0x91, 0xfb, 0xf2, 0xf0]), (&[(1, 0x8000_0000), (2, 0xFFFF_FFFF)], 0), (&[(0, 0x8000_0000)], 0, 0)),
    c(("udiv r0, r1, r2 (by 0)", &[0xb1, 0xfb, 0xf2, 0xf0]), (&[(0, 9), (1, 7), (2, 0)], 0), (&[(0, 0)], 0, 0)),
    // ---- parallel add/subtract (GE flags)
    c(("sadd16 r0, r1, r2", &[0x91, 0xfa, 0x02, 0xf0]), (&[(1, 0x7FFF_0001), (2, 0x0001_FFFE)], 0), (&[(0, 0x8000_FFFF)], GE, 0xC << 16)),
    c(("uadd8 r0, r1, r2", &[0x81, 0xfa, 0x42, 0xf0]), (&[(1, 0xFF80_0102), (2, 0x0180_0203)], 0), (&[(0, 0x0000_0305)], GE, 0xC << 16)),
    c(("ssub8 r0, r1, r2", &[0xc1, 0xfa, 0x02, 0xf0]), (&[(1, 0x0102_0380), (2, 0x0201_0201)], 0), (&[(0, 0xFF01_017F)], GE, 0x6 << 16)),
    c(("qadd r0, r1, r2", &[0x82, 0xfa, 0x81, 0xf0]), (&[(1, 0x7FFF_FFFF), (2, 1)], 0), (&[(0, 0x7FFF_FFFF)], Q, Q)),
    c(("qdsub r0, r1, r2", &[0x82, 0xfa, 0xb1, 0xf0]), (&[(1, 0), (2, 0x4000_0000)], 0), (&[(0, 0x8000_0001)], Q, Q)),
    c(("qadd16 r0, r1, r2", &[0x91, 0xfa, 0x12, 0xf0]), (&[(1, 0x7FFF_8000), (2, 0x0001_8000)], 0), (&[(0, 0x7FFF_8000)], Q | GE, 0)),
    c(("uqsub8 r0, r1, r2", &[0xc1, 0xfa, 0x52, 0xf0]), (&[(1, 0x10FF_0005), (2, 0x2001_0003)], 0), (&[(0, 0x00FE_0002)], Q | GE, 0)),
    c(("shadd16 r0, r1, r2", &[0x91, 0xfa, 0x22, 0xf0]), (&[(1, 0x7FFF_0001), (2, 0x7FFF_0002)], 0), (&[(0, 0x7FFF_0001)], 0, 0)),
    c(("uhsub16 r0, r1, r2", &[0xd1, 0xfa, 0x62, 0xf0]), (&[(1, 0x0000_0001), (2, 0x0001_0003)], 0), (&[(0, 0xFFFF_FFFF)], 0, 0)),
    c(("sasx r0, r1, r2", &[0xa1, 0xfa, 0x02, 0xf0]), (&[(1, 0x0005_0003), (2, 0x0001_0007)], 0), (&[(0, 0x000C_0002)], GE, GE)),
    c(("usax r0, r1, r2", &[0xe1, 0xfa, 0x42, 0xf0]), (&[(1, 0x0003_FFFF), (2, 0x0005_0001)], 0), (&[(0, 0x0002_0004)], GE, GE)),
    c(("sel r0, r1, r2", &[0xa1, 0xfa, 0x82, 0xf0]), (&[(1, 0x1122_3344), (2, 0xAABB_CCDD)], 0x5 << 16), (&[(0, 0xAA22_CC44)], 0, 0)),
    // ---- DSP multiplies
    c(("smlabb r0, r1, r2, r3", &[0x11, 0xfb, 0x02, 0x30]), (&[(1, 0x8000), (2, 0x8000), (3, 0x4000_0000)], 0), (&[(0, 0x8000_0000)], Q, Q)),
    c(("smulwt r0, r1, r2", &[0x31, 0xfb, 0x12, 0xf0]), (&[(1, 0x0001_0000), (2, 0xFFFE_0000)], 0), (&[(0, 0xFFFF_FFFE)], Q, 0)),
    c(("smlad r0, r1, r2, r3", &[0x21, 0xfb, 0x02, 0x30]), (&[(1, 0x0002_0003), (2, 0x0004_0005), (3, 100)], 0), (&[(0, 123)], Q, 0)),
    c(("smusdx r0, r1, r2", &[0x41, 0xfb, 0x12, 0xf0]), (&[(1, 0x0002_0003), (2, 0x0004_0005)], 0), (&[(0, 2)], 0, 0)),
    c(("smmulr r0, r1, r2", &[0x51, 0xfb, 0x12, 0xf0]), (&[(1, 0x4000_0000), (2, 3)], 0), (&[(0, 1)], 0, 0)),
    c(("smmls r0, r1, r2, r3", &[0x61, 0xfb, 0x02, 0x30]), (&[(1, 2), (2, 3), (3, 1)], 0), (&[(0, 0)], 0, 0)),
    c(("smlalbt r0, r3, r1, r2", &[0xc1, 0xfb, 0x92, 0x03]), (&[(0, 5), (3, 0), (1, 0xFFFF), (2, 0x0002_0000)], 0), (&[(0, 3), (3, 0)], 0, 0)),
    c(("smlsld r0, r3, r1, r2", &[0xd1, 0xfb, 0xc2, 0x03]), (&[(0, 0xFFFF_FFFF), (3, 0xFFFF_FFFF), (1, 0x0001_0002), (2, 0x0003_0004)], 0), (&[(0, 4), (3, 0)], 0, 0)),
    c(("usada8 r0, r1, r2, r3", &[0x71, 0xfb, 0x02, 0x30]), (&[(1, 0x00FF_0501), (2, 0x1000_0204), (3, 10)], 0), (&[(0, 0x11F)], 0, 0)),
    // ---- saturation (A2.2.1 SignedSatQ / UnsignedSatQ)
    c(("ssat r0, #8, r1", &[0x01, 0xf3, 0x07, 0x00]), (&[(1, 200)], 0), (&[(0, 127)], Q, Q)),
    c(("usat r0, #8, r1, asr #4", &[0xa1, 0xf3, 0x08, 0x10]), (&[(1, 0xFFFF_0000)], 0), (&[(0, 0)], Q, Q)),
    c(("ssat16 r0, #4, r1", &[0x21, 0xf3, 0x03, 0x00]), (&[(1, 0x0009_FFF0)], 0), (&[(0, 0x0007_FFF8)], Q, Q)),
    c(("usat16 r0, #4, r1", &[0xa1, 0xf3, 0x04, 0x00]), (&[(1, 0x0009_FFFF)], 0), (&[(0, 0x0009_0000)], Q, Q)),
    // ---- bit fields, extends, reversal
    c(("sbfx r0, r1, #4, #8", &[0x41, 0xf3, 0x07, 0x10]), (&[(1, 0x0000_0F80)], 0), (&[(0, 0xFFFF_FFF8)], 0, 0)),
    c(("ubfx r0, r1, #28, #4", &[0xc1, 0xf3, 0x03, 0x70]), (&[(1, 0xA000_0000)], 0), (&[(0, 0xA)], 0, 0)),
    c(("bfi r0, r1, #8, #4", &[0x61, 0xf3, 0x0b, 0x20]), (&[(0, 0xFFFF_FFFF), (1, 5)], 0), (&[(0, 0xFFFF_F5FF)], 0, 0)),
    c(("bfc r0, #0, #16", &[0x6f, 0xf3, 0x0f, 0x00]), (&[(0, 0x1234_5678)], 0), (&[(0, 0x1234_0000)], 0, 0)),
    c(("sxtab r0, r1, r2, ror #8", &[0x41, 0xfa, 0x92, 0xf0]), (&[(1, 1000), (2, 0x8000)], 0), (&[(0, 872)], 0, 0)),
    c(("uxtb16 r0, r1", &[0x3f, 0xfa, 0x81, 0xf0]), (&[(1, 0x1234_5678)], 0), (&[(0, 0x0034_0078)], 0, 0)),
    c(("sxtah r0, r1, r2", &[0x01, 0xfa, 0x82, 0xf0]), (&[(1, 0x1_0000), (2, 0xFFFF_8000)], 0), (&[(0, 0x8000)], 0, 0)),
    c(("rev r0, r1", &[0x08, 0xba]), (&[(1, 0x1234_5678)], 0), (&[(0, 0x7856_3412)], 0, 0)),
    c(("rev16 r0, r1", &[0x48, 0xba]), (&[(1, 0x1234_5678)], 0), (&[(0, 0x3412_7856)], 0, 0)),
    c(("revsh r0, r1", &[0xc8, 0xba]), (&[(1, 0x1234_5680)], 0), (&[(0, 0xFFFF_8056)], 0, 0)),
    c(("rbit r0, r1", &[0x91, 0xfa, 0xa1, 0xf0]), (&[(1, 1)], 0), (&[(0, 0x8000_0000)], 0, 0)),
    c(("clz r0, r1", &[0xb1, 0xfa, 0x81, 0xf0]), (&[(1, 0x0001_0000)], 0), (&[(0, 15)], 0, 0)),
    c(("pkhbt r0, r1, r2, lsl #16", &[0xc1, 0xea, 0x02, 0x40]), (&[(1, 0x1111_2222), (2, 0x3333_4444)], 0), (&[(0, 0x4444_2222)], 0, 0)),
    c(("pkhtb r0, r1, r2, asr #16", &[0xc1, 0xea, 0x22, 0x40]), (&[(1, 0x1111_2222), (2, 0x3333_4444)], 0), (&[(0, 0x1111_3333)], 0, 0)),
    c(("movw r0, #0xbeef", &[0x4b, 0xf6, 0xef, 0x60]), (&[(0, 0xFFFF_FFFF)], 0), (&[(0, 0xBEEF)], 0, 0)),
    c(("movt r0, #0xdead", &[0xcd, 0xf6, 0xad, 0x60]), (&[(0, 0xBEEF)], 0), (&[(0, 0xDEAD_BEEF)], 0, 0)),
];

fn run_case(k: &Case) {
    let mut m = M::m4();
    m.load(0x200, k.enc)
        .load(0x200 + k.enc.len() as u32, &[0xfe, 0xe7])
        .reset();
    for &(r, v) in k.init {
        m.cpu.set_reg(r, v);
    }
    m.cpu.set_reg(16, k.apsr_in | (1 << 24));
    m.steps(1);
    assert_eq!(
        m.cpu.pc(),
        0x200 + k.enc.len() as u32,
        "{}: no fault",
        k.asm
    );
    for &(r, v) in k.expect {
        assert_eq!(
            m.r(r),
            v,
            "{}: r{r} = {:#x}, expected {v:#x}",
            k.asm,
            m.r(r)
        );
    }
    assert_eq!(m.r(16) & k.mask, k.apsr, "{}: APSR {:#x}", k.asm, m.r(16));
}

// TRLC-LINKS: REQ-SIM-001
#[test]
fn data_processing_and_dsp_table() {
    for k in CASES {
        run_case(k);
    }
}

// ---- programs (assembled at 0x200)
/// ldr r0, =0x8000 ; ldr r1, =0x11223344 ; str r1, [r0, #4]! ; ldrb r2, [r0], #1 ; ldrsh r3, [r0, #1] ; strh r1, [r0, #-1] ; ldr r4, [r0, #-1] ; ldr r5, [r0, #-2] ; b .
const LDST: &[u8] = &[
    0x07, 0x48, 0x08, 0x49, 0x40, 0xf8, 0x04, 0x1f, 0x10, 0xf8, 0x01, 0x2b, 0xb0, 0xf9, 0x01, 0x30,
    0x20, 0xf8, 0x01, 0x1c, 0x50, 0xf8, 0x01, 0x4c, 0x50, 0xf8, 0x02, 0x5c, 0xfe, 0xe7, 0x00, 0xbf,
    0x00, 0x80, 0x00, 0x00, 0x44, 0x33, 0x22, 0x11,
];
/// ldr r0, =0x8000 ; movs r1, #5 ; ldrex r2, [r0] ; strex r3, r1, [r0] ; strex r4, r1, [r0] ; ldrex r2, [r0] ; clrex ; strex r5, r1, [r0] ; b .
const EXCL: &[u8] = &[
    0x07, 0x48, 0x05, 0x21, 0x50, 0xe8, 0x00, 0x2f, 0x40, 0xe8, 0x00, 0x13, 0x40, 0xe8, 0x00, 0x14,
    0x50, 0xe8, 0x00, 0x2f, 0xbf, 0xf3, 0x2f, 0x8f, 0x40, 0xe8, 0x00, 0x15, 0xfe, 0xe7, 0x00, 0xbf,
    0x00, 0x80, 0x00, 0x00,
];
/// movs r0, #0 ; cmp r0, #0 ; itte eq ; addeq r1, r0, #1 ; movseq r2, #0x80 ; movne r3, #1 ; adds r4, r0, #0 ; b .
const ITBLK: &[u8] = &[
    0x00, 0x20, 0x00, 0x28, 0x06, 0xbf, 0x41, 0x1c, 0x5f, 0xf0, 0x80, 0x02, 0x01, 0x23, 0x04, 0x1c,
    0xfe, 0xe7,
];
/// movs r0, #2 ; tbb [pc, r0] ; .byte 2, 3, 4, 5 ; movs r1, #1 ; movs r1, #2 ; movs r1, #3 ; movs r1, #4 ; b .
const TBB: &[u8] = &[
    0x02, 0x20, 0xdf, 0xe8, 0x00, 0xf0, 0x02, 0x03, 0x04, 0x05, 0x01, 0x21, 0x02, 0x21, 0x03, 0x21,
    0x04, 0x21, 0xfe, 0xe7,
];
/// ldr r0, =0x1111 ; ldr r1, =0x2222 ; ldr r7, =0x7777 ; push {r0, r1, r7, lr} ; movs r0, #0 ; movs r1, #0 ; movs r7, #0 ; pop {r0, r1, r7} ; b .
const PUSHPOP: &[u8] = &[
    0x04, 0x48, 0x05, 0x49, 0x05, 0x4f, 0x83, 0xb5, 0x00, 0x20, 0x00, 0x21, 0x00, 0x27, 0x83, 0xbc,
    0xfe, 0xe7, 0x00, 0xbf, 0x11, 0x11, 0x00, 0x00, 0x22, 0x22, 0x00, 0x00, 0x77, 0x77, 0x00, 0x00,
];
/// vmov.f32 s0, #1.5 ; vmov.f32 s1, #-2.0 ; vcmp.f32 s0, s1 ; vmrs APSR_nzcv, fpscr ; vcvt.s32.f32 s2, s1 ; vmov r0, s2 ; vmov.f32 s3, #0.5 ; vadd.f32 s4, s0, s3 ; vcvtr.s32.f32 s5, s3 ; vmov r1, s5 ; vmov r2, r3, s0, s1 ; vstr s4, [sp, #-4] ; vldr s6, [sp, #-4] ; vpush {s0, s1} ; vpop {s8, s9} ; b .
const FP: &[u8] = &[
    0xb7, 0xee, 0x08, 0x0a, 0xf8, 0xee, 0x00, 0x0a, 0xb4, 0xee, 0x60, 0x0a, 0xf1, 0xee, 0x10, 0xfa,
    0xbd, 0xee, 0xe0, 0x1a, 0x11, 0xee, 0x10, 0x0a, 0xf6, 0xee, 0x00, 0x1a, 0x30, 0xee, 0x21, 0x2a,
    0xfd, 0xee, 0x61, 0x2a, 0x12, 0xee, 0x90, 0x1a, 0x53, 0xec, 0x10, 0x2a, 0x0d, 0xed, 0x01, 0x2a,
    0x1d, 0xed, 0x01, 0x3a, 0x2d, 0xed, 0x02, 0x0a, 0xbd, 0xec, 0x02, 0x4a, 0xfe, 0xe7,
];
/// ldr r0, =0x22000084 ; movs r1, #1 ; str r1, [r0] ; ldr r2, =0x20000004 ; ldr r3, [r2] ; ldr r4, [r0] ; ldr r5, [r0, #4] ; b .
const BITBAND: &[u8] = &[
    0x03, 0x48, 0x01, 0x21, 0x01, 0x60, 0x03, 0x4a, 0x13, 0x68, 0x04, 0x68, 0x45, 0x68, 0xfe, 0xe7,
    0x84, 0x00, 0x00, 0x22, 0x04, 0x00, 0x00, 0x20,
];
/// movs r0, #1 ; adds r0, r0, r0 ; mul r1, r0, r0 ; ldr r2, [sp] ; ldr r3, [sp, #4] ; str r3, [sp, #8] ; nop ; b .
const CYC: &[u8] = &[
    0x01, 0x20, 0x00, 0x18, 0x00, 0xfb, 0x00, 0xf1, 0x00, 0x9a, 0x01, 0x9b, 0x02, 0x93, 0x00, 0xbf,
    0xfe, 0xe7,
];

/// movs r0, #1 ; adds r0, r0, r0 ; muls r0, r0 ; ldr r2, [sp] ; ldr r3, [sp, #4] ; str r3, [sp, #8] ; nop ; b .
const CYC0: &[u8] = &[
    0x01, 0x20, 0x00, 0x18, 0x40, 0x43, 0x00, 0x9a, 0x01, 0x9b, 0x02, 0x93, 0x00, 0xbf, 0xfe, 0xe7,
];

fn prog(code: &[u8]) -> M {
    let mut m = M::m4();
    m.load(0x200, code).reset();
    m
}

/// Load/store addressing modes, write-back, sign extension and an unaligned word load split
/// into byte/halfword transfers (A7.7.4x, TRM 3.3.2).
// TRLC-LINKS: REQ-SIM-001
#[test]
fn load_store_addressing() {
    let mut m = prog(LDST);
    m.run_to(0x21c, 100);
    assert_eq!(m.r(0), 0x8005, "write-back");
    assert_eq!((m.r(2), m.r(3)), (0x44, 0x1122), "byte and halfword loads");
    assert_eq!((m.r(4), m.r(5)), (0x1122_3344, 0x2233_4400), "word loads");
    assert_eq!(m.rd32(0x8004), 0x1122_3344);
}

/// LDREX/STREX and the local monitor: STREX succeeds once after LDREX; CLREX clears it.
// TRLC-LINKS: REQ-SIM-001
#[test]
fn exclusive_monitor() {
    let mut m = prog(EXCL);
    m.run_to(0x21c, 100);
    assert_eq!(m.r(3), 0, "first STREX succeeds");
    assert_eq!(m.r(4), 1, "second fails: monitor cleared");
    assert_eq!(m.r(5), 1, "after CLREX");
    assert_eq!((m.r(2), m.rd32(0x8000)), (5, 5), "loaded and stored value");
}

/// IT block: 16-bit data processing does not set flags inside IT; 32-bit S forms do; the
/// else slot is skipped (A7.3).
// TRLC-LINKS: REQ-SIM-001
#[test]
fn it_block_semantics() {
    let mut m = prog(ITBLK);
    m.run_to(0x20e, 100);
    assert_eq!(m.r(1), 1);
    assert_eq!(m.r(2), 0x80);
    assert_eq!(
        m.r(3),
        1,
        "else slot (NE) runs: MOVS.W in the block cleared Z"
    );
    assert_eq!(
        m.r(16) & 0xF000_0000,
        0x2000_0000,
        "MOVS.W #0x80 cleared Z, kept C (unrotated immediate)"
    );
    m.steps(1);
    assert_eq!(m.r(16) & 0xC000_0000, 0x4000_0000, "ADDS outside IT sets Z");
    assert_eq!(m.cpu.st.it, 0);
}

/// TBB: PC-relative byte table (A7.7.185).
// TRLC-LINKS: REQ-SIM-001
#[test]
fn table_branch_byte() {
    let mut m = prog(TBB);
    m.steps(2);
    assert_eq!(m.cpu.pc(), 0x206 + 2 * 4);
}

/// PUSH/POP order and SP update.
// TRLC-LINKS: REQ-SIM-001
#[test]
fn push_pop() {
    let mut m = prog(PUSHPOP);
    m.run_to(0x210, 100);
    assert_eq!((m.r(0), m.r(1), m.r(7)), (0x1111, 0x2222, 0x7777));
    assert_eq!(m.r(13), SP0 - 4);
    assert_eq!(
        m.rd32(SP0 - 16),
        0x1111,
        "lowest register at the lowest address"
    );
    assert_eq!(m.rd32(SP0 - 4), 0xFFFF_FFFF, "LR (reset value)");
}

/// FP compare and flag transfer, conversions with both rounding selections, transfers.
// TRLC-LINKS: REQ-SIM-003
#[test]
fn fp_program() {
    let mut m = prog(FP);
    m.ppb_w(0xE000_ED88, 0xF << 20);
    let end = 0x200 + FP.len() as u32 - 2;
    m.run_to(end, 200);
    assert_eq!(m.r(16) & 0xF000_0000, 0x2000_0000, "1.5 > -2.0: C only");
    let two = 2.0f32.to_bits();
    assert_eq!(
        (m.r(0), m.cpu.sreg(4), m.cpu.sreg(6)),
        ((-2i32) as u32, two, two),
        "conversions"
    );
    assert_eq!(m.r(1), 0, "VCVTR rounds 0.5 to even (0)");
    let pair = (1.5f32.to_bits(), (-2.0f32).to_bits());
    assert_eq!(
        ((m.r(2), m.r(3)), (m.cpu.sreg(8), m.cpu.sreg(9)), m.r(13)),
        (pair, pair, SP0),
        "transfers, SP"
    );
    assert_eq!(m.cpu.fpscr() & 0x9F, 0x10, "0.5 -> 0 is inexact");
}

/// Bit-band alias writes and reads one bit of the SRAM word (Cortex-M4 TRM 3.7).
// TRLC-LINKS: REQ-SIM-001
#[test]
fn bitband_alias() {
    let mut bus = FlatBus::new(0x2000_0000, 0x1_0000);
    bus.write32(0x2000_0000, 0x2000_8000);
    bus.write32(0x2000_0004 + 0x100, 0); // unused
    let mut cpu = Cpu::new(Config {
        reset_vtor: 0x2000_0000,
        ..Config::cortex_m4f(8, 3)
    });
    bus.write32(0x2000_0004, 0x2000_0201);
    bus.load(0x2000_0200, BITBAND);
    cpu.reset(&mut bus);
    let mut m = M { cpu, bus };
    m.bus.write32(0x2000_0004, 0); // the word the alias targets (vector already read)
    m.run_to(0x2000_020e, 100);
    assert_eq!(m.r(3), 2, "bit 1 of 0x20000004 set through the alias");
    assert_eq!(m.r(4), 1);
    assert_eq!(m.r(5), 0);
}

/// Cycle counts of simple sequences (Cortex-M4 TRM table 3-1 and 3.3.2 pipelining).
// TRLC-LINKS: REQ-SIM-010
#[test]
fn cycle_counts_m4() {
    let mut m = prog(CYC);
    let c0 = m.cpu.cycles();
    m.run_to(0x210, 100);
    // movs 1, adds 1, mul 1, ldr 2, ldr (pipelined) 1, str (after ldr) 1, nop 1
    assert_eq!(m.cpu.cycles() - c0, 8);
}

/// Cortex-M0 TRM table 3-1: loads and stores 2 cycles, no pipelining.
// TRLC-LINKS: REQ-SIM-010
#[test]
fn cycle_counts_m0() {
    let mut m = M::m0();
    m.load(0x200, CYC0).reset();
    let c0 = m.cpu.cycles();
    m.run_to(0x20e, 100);
    assert_eq!(m.cpu.cycles() - c0, 10);
}

/// Armv6-M rejects Armv7-M-only encodings as UNDEFINED (HardFault).
// TRLC-LINKS: REQ-SIM-001
#[test]
fn m0_rejects_thumb2_data_processing() {
    let mut m = M::m0();
    // movw r0, #0xbeef (32-bit, Armv7-M only)
    m.load(0x200, &[0x4b, 0xf6, 0xef, 0x60])
        .vector(3, 0x500)
        .load(0x500, &[0xfe, 0xe7])
        .reset();
    m.run_to(0x500, 50);
    assert_eq!(m.cpu.st.ipsr, 3);
}

/// movs r0, #0 ; cmp r0, #0 ; it eq ; b.w skip ; movs r1, #1 ; skip: movs r2, #2 ;
/// cbz r0, there ; movs r3, #3 ; there: b .
const IT_BRANCH: &[u8] = &[
    0x00, 0x20, 0x00, 0x28, 0x08, 0xbf, 0x00, 0xf0, 0x01, 0xb8, 0x01, 0x21, 0x02, 0x22, 0x00, 0xb1,
    0x03, 0x23, 0xfe, 0xe7,
];

/// A branch as the last instruction of an IT block, and CBZ (A7.7.21).
// TRLC-LINKS: REQ-SIM-001
#[test]
fn it_branch_and_cbz() {
    let mut m = prog(IT_BRANCH);
    m.run_to(0x212, 100);
    assert_eq!((m.r(1), m.r(2), m.r(3)), (0, 2, 0));
}
