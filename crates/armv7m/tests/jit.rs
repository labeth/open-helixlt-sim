// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! The JIT tier against the interpreter: random programs, random step slices, identical
//! state, cycles and memory after every slice (feature `jit`).
#![cfg(feature = "jit")]
use armv7m::decode::{decode, Am, Isa, Op};
use armv7m::*;

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 16) as u32
    }
}

/// Whether an op is wanted in the generated programs: low destination registers (or a
/// compare), loads and stores through R8-R11.
fn ok(op: &Op) -> bool {
    match *op {
        Op::Ls { .. } | Op::Ld2 { .. } | Op::Lsm { .. } => mem_ok(op),
        Op::DpI { .. } | Op::DpR { .. } => dp_ok(op),
        Op::MulL { lo, hi, .. } => lo.max(hi) <= 7,
        _ => dest(op).is_some_and(|rd| rd <= 7),
    }
}

/// The destination register of the other wanted data-processing ops.
fn dest(op: &Op) -> Option<u8> {
    match *op {
        Op::ShR { rd, .. }
        | Op::Movw { rd, .. }
        | Op::Movt { rd, .. }
        | Op::Adr { rd, .. }
        | Op::Mul { rd, .. }
        | Op::Mla { rd, .. }
        | Op::Div { rd, .. }
        | Op::Smlaxy { rd, .. }
        | Op::Smlad { rd, .. } => Some(rd),
        Op::Sat { rd, .. }
        | Op::Sat16 { rd, .. }
        | Op::Bfx { rd, .. }
        | Op::Bfi { rd, .. }
        | Op::Ext { rd, .. } => Some(rd),
        Op::Par { rd, .. }
        | Op::Q { rd, .. }
        | Op::Rev { rd, .. }
        | Op::Clz { rd, .. }
        | Op::Sel { rd, .. }
        | Op::Pkh { rd, .. } => Some(rd),
        _ => None,
    }
}

/// Data processing into a low register, or a compare/test.
fn dp_ok(op: &Op) -> bool {
    use decode::Dp;
    let (Op::DpI { op: d, rd, .. } | Op::DpR { op: d, rd, .. }) = *op else {
        return false;
    };
    rd <= 7 || matches!(d, Dp::Cmp | Dp::Cmn | Dp::Tst | Dp::Teq)
}

/// Loads and stores of low registers through R8-R11 (the data area).
fn mem_ok(op: &Op) -> bool {
    match *op {
        Op::Ls { .. } => ls_ok(op),
        Op::Ld2 { .. } => ld2_ok(op),
        Op::Lsm {
            rn, list, wback, ..
        } => {
            let low_list = list != 0 && list & 0xFF00 == 0;
            data_base(rn) && !wback && low_list
        }
        _ => false,
    }
}

/// A base register of the data area (R8-R11).
fn data_base(rn: u8) -> bool {
    (8..=11).contains(&rn)
}

/// LDR/STR (privileged) of a low register at a small immediate offset from the data area.
fn ls_ok(op: &Op) -> bool {
    let Op::Ls {
        rt,
        rn,
        am,
        unpriv: false,
        ..
    } = *op
    else {
        return false;
    };
    let off = matches!(am, Am::Off(i) if (-255..=1020).contains(&i));
    rt <= 7 && data_base(rn) && off
}

/// LDRD/STRD of two distinct low registers at an immediate offset from the data area.
fn ld2_ok(op: &Op) -> bool {
    let Op::Ld2 {
        rt, rt2, rn, am, ..
    } = *op
    else {
        return false;
    };
    let regs = rt.max(rt2) <= 7 && rt != rt2;
    regs && data_base(rn) && matches!(am, Am::Off(_))
}

/// Encoding templates (fixed bits, random bits of each halfword), by instruction class.
const TEMPLATES: [(u16, u16, u16, u16); 15] = [
    // LDR.W/STR.W Rt, [R8, #4]: the same address again and again
    (0xF8D8, 0x0000, 0x0004, 0x7000),
    (0xF8C8, 0x0000, 0x0004, 0x7000),
    // SSAT/USAT Rd, #sat, Rn{, shift}
    (0xF300, 0x00AF, 0x0000, 0x7FDF),
    // SMULL/UMULL/SMLAL/UMLAL/UMAAL (low registers)
    (0xFB80, 0x0067, 0x0000, 0x77F7),
    (0xFB80, 0x0067, 0x0060, 0x7707),
    // LDRD/STRD Rt, Rt2, [R8-R11, #imm8*4]
    (0xE9D8, 0x0003, 0x0000, 0x77FF),
    (0xE9C8, 0x0003, 0x0000, 0x77FF),
    // LDM/STMDB R8-R11, {low registers} (no writeback)
    (0xE898, 0x0003, 0x0000, 0x00FF),
    (0xE908, 0x0003, 0x0000, 0x00FF),
    // LSLS/LSRS/ASRS/RORS Rdn, Rm (16-bit)
    (0x4080, 0x003F, 0, 0),
    (0x40C0, 0x003F, 0, 0),
    (0x4100, 0x003F, 0, 0),
    (0x41C0, 0x003F, 0, 0),
    // LSL/LSR/ASR/ROR{S}.W Rd, Rn, Rm
    (0xFA00, 0x007F, 0xF000, 0x0F0F),
    // ...and with Rm holding a small amount: MOVS Rm, #imm8 is generated elsewhere
    (0x2000, 0x07FF, 0, 0),
];

const ISA: Isa = Isa {
    v7: true,
    dsp: true,
    fpu: true,
};

/// A random program of at least `n` halfwords.
fn program(rng: &mut Rng, n: usize) -> Vec<u8> {
    let mut code = vec![];
    while code.len() < 2 * n {
        match pick_class(rng) {
            0 => push_ls(rng, &mut code),
            1 => push_it_block(rng, &mut code),
            2 => push_template(rng, &mut code),
            _ => push_random(rng, &mut code),
        }
    }
    code
}

/// The class of the next instruction: 0 load/store (1/3), 1 IT block (of the rest 1/7),
/// 2 template (then 1/3), 3 random encoding.
fn pick_class(rng: &mut Rng) -> u8 {
    if rng.next().is_multiple_of(3) {
        return 0;
    }
    if rng.next().is_multiple_of(7) {
        return 1;
    }
    if rng.next().is_multiple_of(3) {
        return 2;
    }
    3
}

/// Append an instruction of `len` bytes.
fn push(code: &mut Vec<u8>, (h1, h2): (u16, u16), len: u8) {
    code.extend_from_slice(&h1.to_le_bytes());
    if len == 4 {
        code.extend_from_slice(&h2.to_le_bytes());
    }
}

/// Append `(h1, h2)` if it decodes to a wanted, predictable op.
fn push_if_ok(code: &mut Vec<u8>, (h1, h2): (u16, u16)) {
    let d = decode(ISA, h1, h2);
    if !d.unpredictable && ok(&d.op) {
        push(code, (h1, h2), d.len);
    }
}

/// A load or store: LDR/STR{B,H,SB,SH}.W Rt, [R8-R11, #imm12].
fn push_ls(rng: &mut Rng, code: &mut Vec<u8>) {
    const OPS: [u16; 8] = [
        0xF8D0, 0xF8C0, 0xF890, 0xF880, 0xF8B0, 0xF8A0, 0xF9B0, 0xF990,
    ];
    let h1 = OPS[(rng.next() % 8) as usize] | (8 + (rng.next() % 4) as u16);
    let h2 = (((rng.next() % 8) as u16) << 12) | ((rng.next() % 1020) as u16);
    push(code, (h1, h2), 4);
}

/// An IT block of data-processing instructions (what the JIT compiles under IT).
fn push_it_block(rng: &mut Rng, code: &mut Vec<u8>) {
    let firstcond = (rng.next() % 14) as u16;
    let mask = 1 + (rng.next() % 15) as u16;
    let n = 4 - mask.trailing_zeros() as usize;
    let mut body = vec![];
    while body.len() < n {
        body.extend(it_body_insn(rng));
    }
    code.extend_from_slice(&(0xBF00 | (firstcond << 4) | mask).to_le_bytes());
    for (h, len) in body {
        push(code, h, len);
    }
}

/// A candidate instruction for an IT block (None: not wanted).
fn it_body_insn(rng: &mut Rng) -> Option<((u16, u16), u8)> {
    let h = if rng.next().is_multiple_of(4) {
        (
            0xFA00 | (rng.next() as u16 & 0x7F),
            0xF000 | (rng.next() as u16 & 0x0F0F),
        )
    } else {
        ((rng.next() % 0x4800) as u16, 0)
    };
    let d = decode(ISA, h.0, h.1);
    let wanted = ok(&d.op) && !matches!(d.op, Op::It { .. });
    (!d.unpredictable && wanted).then_some((h, d.len))
}

/// An encoding of a class the JIT compiles natively (or is meant to).
fn push_template(rng: &mut Rng, code: &mut Vec<u8>) {
    let (f1, r1, f2, r2) = TEMPLATES[(rng.next() as usize) % TEMPLATES.len()];
    let h1 = f1 | (rng.next() as u16 & r1);
    let h2 = f2 | (rng.next() as u16 & r2);
    push_if_ok(code, (h1, h2));
}

/// A random 16-bit or 32-bit encoding.
fn push_random(rng: &mut Rng, code: &mut Vec<u8>) {
    let h1 = rng.next() as u16;
    let h2 = rng.next() as u16;
    let h1 = if rng.next().is_multiple_of(3) {
        h1 | 0xE800
    } else {
        h1 & 0x7FFF
    };
    push_if_ok(code, (h1, h2));
}

/// A bus whose direct regions are 2 KiB pieces, one of them read-only and one with a wait
/// state, so loads and stores move between regions (and fall back to `read`/`write`).
struct MBus {
    mem: FlatBus,
    split: bool,
}

impl std::ops::Deref for MBus {
    type Target = FlatBus;
    fn deref(&self) -> &FlatBus {
        &self.mem
    }
}
impl std::ops::DerefMut for MBus {
    fn deref_mut(&mut self) -> &mut FlatBus {
        &mut self.mem
    }
}

impl Bus for MBus {
    fn read(&mut self, a: u32, s: Size, at: Attr) -> ReadResult {
        let r = self.mem.read(a, s, at);
        if self.split && (0x9800..0xA000).contains(&a) {
            r.map(|(v, _)| (v, 1))
        } else {
            r
        }
    }
    fn write(&mut self, (a, s, v): (u32, Size, u32), at: Attr) -> WriteResult {
        let r = self.mem.write((a, s, v), at);
        if self.split && (0x9800..0xA000).contains(&a) {
            r.map(|_| 1)
        } else {
            r
        }
    }
    fn code_stable(&self, a: u32) -> bool {
        self.mem.code_stable(a)
    }
    fn direct_region(&mut self, a: u32) -> Option<DirectRegion> {
        let full = self.mem.direct_region(a)?;
        if !self.split {
            return Some(full);
        }
        let base = a & !0x7FF;
        let (writable, wait) = match base {
            0x9000 => (false, 0),
            0x9800 => (true, 1),
            _ => (true, 0),
        };
        // SAFETY: base lies inside the FlatBus region (0x800-aligned piece of it).
        let ptr = unsafe { full.host_ptr().add((base - full.base()) as usize) };
        // SAFETY: a piece of the FlatBus region, same contract.
        Some(unsafe { DirectRegion::new((base, 0x800), ptr, (writable, wait)) })
    }
}

/// BL from `from` to `to` (T1 encoding).
fn bl(from: u32, to: u32) -> [u16; 2] {
    let off = to.wrapping_sub(from + 4) as i32;
    let s = (off < 0) as u16;
    let imm10 = ((off >> 12) & 0x3FF) as u16;
    let imm11 = ((off >> 1) & 0x7FF) as u16;
    let i1 = ((off >> 23) & 1) as u16;
    let i2 = ((off >> 22) & 1) as u16;
    let j1 = (1 - i1) ^ s;
    let j2 = (1 - i2) ^ s;
    [
        0xF000 | (s << 10) | imm10,
        0xD000 | (j1 << 13) | (j2 << 11) | imm11,
    ]
}

/// How a test machine runs: compiled or interpreted, with split direct regions or not.
#[derive(Clone, Copy)]
struct Mode {
    jit: bool,
    split: bool,
}

/// A Cortex-M4F running `code` at 0x200 in a loop (a self-loop, or a call of a random
/// subroutine at 0x1000 and a branch back), random data at 0x8000..0xC000.
fn machine(code: &[u8], seed: u64, mode: Mode) -> (Cpu, MBus) {
    let mut bus = MBus {
        mem: FlatBus::new(0, 0x1_0000),
        split: mode.split,
    };
    bus.write32(0, 0xF000);
    bus.write32(4, 0x201);
    for n in 2..48 {
        bus.write32(4 * n, 0x101);
    }
    bus.load(0x100, &[0xfe, 0xe7]);
    let mut rng = Rng(seed | 1);
    for a in (0x8000..0xC000).step_by(4) {
        bus.write32(a, rng.next());
    }
    bus.load(0x200, code);
    let end = 0x200 + code.len() as u32;
    if seed % 4 == 1 {
        self_loop(&mut bus, end);
    } else {
        call_loop(&mut bus, end, seed);
    }
    let mut cpu = Cpu::new(Config::cortex_m4f(16, 3));
    cpu.jit_enabled = mode.jit;
    cpu.reset(&mut bus);
    for r in 0..8 {
        cpu.set_reg(r, rng.next());
    }
    for r in 8..12 {
        cpu.set_reg(r, 0x9000 + 0x400 * (r as u32 - 8));
    }
    (cpu, bus)
}

/// `b 0x200` at `a` alone: the block is a self-loop (run again inside compiled code).
fn self_loop(bus: &mut MBus, a: u32) {
    let back = (0x200i32 - (a as i32 + 4)) >> 1;
    bus.load(a, &(0xE000u16 | (back as u16 & 0x7FF)).to_le_bytes());
    bus.load(a + 2, &[0xfe, 0xe7]);
}

/// `bl 0x1000 ; b 0x200` at `a` and a random subroutine at 0x1000 (PUSH/POP or BX LR).
fn call_loop(bus: &mut MBus, a: u32, seed: u64) {
    let [b1, b2] = bl(a, 0x1000);
    match decode(ISA, b1, b2).op {
        Op::Bl { off } => assert_eq!(a.wrapping_add(4).wrapping_add(off as u32), 0x1000),
        o => panic!("{o:?}"),
    }
    bus.load(a, &b1.to_le_bytes());
    bus.load(a + 2, &b2.to_le_bytes());
    let back = (0x200i32 - (a as i32 + 8)) >> 1;
    let bw = 0xE000u16 | (back as u16 & 0x7FF);
    bus.load(a + 4, &bw.to_le_bytes());
    bus.load(0x1000, &subroutine(seed));
}

/// A random subroutine body with PUSH {r4-r7, lr} ... POP {r4-r7, pc} or ... BX LR.
fn subroutine(seed: u64) -> Vec<u8> {
    let mut srng = Rng(seed.wrapping_mul(31) | 1);
    let len = 2 + (srng.next() % 12) as usize;
    let body = program(&mut srng, len);
    let pushpop = !seed.is_multiple_of(3);
    let mut sub = vec![];
    if pushpop {
        sub.extend_from_slice(&0xB5F0u16.to_le_bytes()); // push {r4-r7, lr}
    }
    sub.extend_from_slice(&body);
    let ret: u16 = if pushpop { 0xBDF0 } else { 0x4770 }; // pop {r4-r7, pc} / bx lr
    sub.extend_from_slice(&ret.to_le_bytes());
    sub
}

/// The interpreted (`x`) and compiled (`y`) machines agree on counters, registers, flags,
/// timing state and memory.
fn assert_same(x: (&Cpu, &MBus), y: (&Cpu, &MBus), at: &str) {
    let (sa, sb) = (x.0.snapshot(), y.0.snapshot());
    assert_eq!(
        (sa.cycles, sa.instret),
        (sb.cycles, sb.instret),
        "{at}: counters"
    );
    assert_eq!(
        (sa.r, (sa.n, sa.z, sa.c, sa.v, sa.q, sa.ge)),
        (sb.r, (sb.n, sb.z, sb.c, sb.v, sb.q, sb.ge)),
        "{at}: registers, flags"
    );
    assert_eq!(
        (sa.pipe, sa.prev16),
        (sb.pipe, sb.prev16),
        "{at}: timing state"
    );
    assert!(x.1.mem.mem == y.1.mem.mem, "{at}: memory");
}

// TRLC-LINKS: REQ-SIM-001, REQ-SIM-007
#[test]
fn jit_matches_interpreter_on_random_programs() {
    let mut compiled = 0;
    for seed in 1..=60u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let n = 4 + (rng.next() % 24) as usize;
        let code = program(&mut rng, n);
        let split = seed.is_multiple_of(2);
        let (mut a, mut ba) = machine(&code, seed, Mode { jit: false, split });
        let (mut b, mut bb) = machine(&code, seed, Mode { jit: true, split });
        let mut srng = Rng(seed + 7);
        for slice in 0..400 {
            let budget = 1 + (srng.next() % 300) as u64;
            a.step(&mut ba, budget);
            b.step(&mut bb, budget);
            assert_same((&a, &ba), (&b, &bb), &format!("seed {seed} slice {slice}"));
        }
        compiled += b.jit_functions();
    }
    assert!(compiled > 40, "JIT used: {compiled}");
}

/// SSAT setting Q, compiled and interpreted (directed: the random programs rarely leave Q
/// observable).
// TRLC-LINKS: REQ-SIM-001
#[test]
fn jit_saturation_sets_q() {
    // movs r4, #0 ; msr apsr_nzcvq, r4 (clears Q) ; ssat r0, #8, r1 ; usat r2, #4, r3, asr #3
    let code = [
        0x00, 0x24, 0x84, 0xF3, 0x00, 0x88, 0x01, 0xF3, 0x07, 0x00, 0x23, 0xF3, 0xC4, 0x02,
    ];
    for seed in 1..5u64 {
        let (mut a, mut ba) = machine(
            &code,
            seed,
            Mode {
                jit: false,
                split: false,
            },
        );
        let (mut b, mut bb) = machine(
            &code,
            seed,
            Mode {
                jit: true,
                split: false,
            },
        );
        a.set_reg(1, 0x1234);
        b.set_reg(1, 0x1234);
        let mut saw_q = false;
        for _ in 0..50 {
            a.step(&mut ba, 37);
            b.step(&mut bb, 37);
            let (sa, sb) = (a.snapshot(), b.snapshot());
            assert_eq!((sa.r, sa.q, sa.cycles), (sb.r, sb.q, sb.cycles));
            saw_q |= sa.q;
        }
        assert!(saw_q, "saturated");
        assert!(b.jit_functions() > 0);
    }
}
