// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Predecoded basic blocks: the fast execution path.
//!
//! A block is a run of decoded instructions from one start address up to (and including) the
//! first instruction that can change control flow or the core's state in a way that needs the
//! run loop (branches, PC writes, SVC/BKPT, CPS/MSR, WFI/WFE/SEV, ISB, UNDEFINED). IT blocks are
//! resolved at build time: each instruction carries its condition and the ITSTATE before and
//! after it, so execution is identical to the per-instruction path (`Cpu::exec_one`), which
//! remains in use for tracing, single-stepping and MPU-enabled code.
//!
//! Exactness: the run loop checks interrupts, timers, stop requests and code invalidation after
//! every instruction of a block, so exceptions are taken at the same instruction boundaries as
//! without blocks. Every memory access is still issued exactly once.

use crate::bus::Bus;
use crate::cpu::{default_xn, Cpu, Fault};
use crate::decode::{self, Am, Barrier, Dp, Hint, Lk, Op};

/// One instruction of a block.
#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct BOp {
    pub op: Op,
    pub pc: u32,
    pub len: u8,
    /// Condition (14 = always).
    pub cond: u8,
    pub it_before: u8,
    pub it_after: u8,
    /// Fetch wait cycles of this instruction.
    pub wait: u8,
}

pub(crate) struct Block {
    pub start: u32,
    /// Address after the last instruction.
    pub end: u32,
    pub ops: Vec<BOp>,
    /// Some instruction is inside an IT block (ITSTATE must be maintained).
    pub has_it: bool,
    /// The start address has a PC hook or breakpoint.
    pub hook: bool,
    /// Executions (for the JIT's hotness threshold).
    #[cfg_attr(not(feature = "jit"), allow(dead_code))]
    pub hits: u32,
    #[cfg(feature = "jit")]
    pub jit: Option<crate::jit::JitCode>,
}

pub(crate) const BLOCK_BITS: u32 = 16;
pub(crate) const BLOCK_SLOTS: usize = 1 << BLOCK_BITS;
const MAX_OPS: usize = 64;
/// Code lines for invalidation bookkeeping.
pub(crate) const LINE_SHIFT: u32 = 8;

// TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
/// Whether `op` must end a block (it may change PC or state the run loop must look at).
fn ends_block(op: &Op) -> bool {
    match *op {
        Op::B { .. }
        | Op::Bl { .. }
        | Op::Bx { .. }
        | Op::Blx { .. }
        | Op::Cbz { .. }
        | Op::Tb { .. }
        | Op::Svc { .. }
        | Op::Bkpt { .. }
        | Op::Undef
        | Op::Nocp
        | Op::FpUndef
        | Op::Cps { .. }
        | Op::Msr { .. } => true,
        Op::Hint(h) => !matches!(h, Hint::Nop | Hint::Yield),
        Op::Barrier(b) => b == Barrier::Isb,
        _ => writes_pc(op),
    }
}

// TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
/// Whether a load, data-processing or shift instruction writes the PC (or a load/store
/// writes back to it).
fn writes_pc(op: &Op) -> bool {
    match *op {
        Op::Ls {
            k: Lk::Ldr, rt: 15, ..
        }
        | Op::ShR { rd: 15, .. }
        | Op::Ls {
            am: Am::Pre(_) | Am::Post(_),
            rn: 15,
            ..
        } => true,
        Op::Lsm {
            load: true, list, ..
        } => list & 0x8000 != 0,
        Op::DpI { op, rd: 15, .. } | Op::DpR { op, rd: 15, .. } => {
            !matches!(op, Dp::Tst | Dp::Teq | Dp::Cmp | Dp::Cmn)
        }
        _ => false,
    }
}

// TRLC-LINKS: REQ-SIM-001
/// ITSTATE after an instruction executed with ITSTATE `it` (ITAdvance, A7.3.3; IT itself
/// starts the block).
fn it_advance(it: u8, op: &Op) -> u8 {
    match *op {
        Op::It { firstcond, mask } if it & 0xF == 0 => (firstcond << 4) | mask,
        _ if it & 7 == 0 => 0,
        _ => (it & 0xE0) | ((it << 1) & 0x1F),
    }
}

// TRLC-LINKS: REQ-SIM-001
/// The condition of an instruction executed with ITSTATE `it` (14 = always, A7.3.2).
fn it_cond(it: u8) -> u8 {
    if it & 0xF != 0 {
        it >> 4
    } else {
        14
    }
}

// TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
/// Whether the code of the fetched instruction `f` at `a` is stable (blocks over unstable
/// code are not cached).
fn fetch_stable<B: Bus>(bus: &B, a: u32, f: &Fetch) -> bool {
    bus.code_stable(a) && (!f.len32 || bus.code_stable(a.wrapping_add(2)))
}

/// The halfwords of one fetched instruction and its fetch wait cycles.
struct Fetch {
    h1: u16,
    h2: u16,
    len32: bool,
    wait: u32,
}

impl Fetch {
    // TRLC-LINKS: REQ-SIM-009
    /// The instruction encoding, as reported in diagnostics.
    fn enc(&self) -> u32 {
        if self.len32 {
            ((self.h1 as u32) << 16) | self.h2 as u32
        } else {
            self.h1 as u32
        }
    }
}

/// A block being built.
struct BlockBuild {
    ops: Vec<BOp>,
    /// Address of the next instruction.
    a: u32,
    /// ITSTATE before the next instruction.
    it: u8,
    has_it: bool,
    cacheable: bool,
    privileged: bool,
}

impl BOp {
    // TRLC-LINKS: REQ-SIM-001
    /// The address of the next instruction in sequence.
    #[inline(always)]
    fn seq(&self) -> u32 {
        self.pc.wrapping_add(self.len as u32)
    }
}

impl Cpu {
    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Decode the block starting at `pc`. Err if the first instruction cannot be fetched.
    pub(crate) fn build_block<B: Bus>(
        &mut self,
        bus: &mut B,
        pc: u32,
    ) -> Result<(Block, bool), Fault> {
        let mut b = BlockBuild {
            ops: Vec::with_capacity(8),
            a: pc,
            it: self.st.it,
            has_it: self.st.it & 0xF != 0,
            cacheable: true,
            privileged: self.privileged(),
        };
        while b.ops.len() < MAX_OPS && (b.a == pc || !self.has_hook(b.a)) {
            match self.fetch_insn(bus, b.a, b.privileged) {
                Ok(f) if self.add_op(bus, &mut b, &f) => {}
                Ok(_) => break,
                Err(f) if b.ops.is_empty() => return Err(f),
                Err(_) => break,
            }
        }
        let hook = self.has_hook(pc);
        Ok((
            Block {
                start: pc,
                end: b.a,
                ops: b.ops,
                has_it: b.has_it,
                hook,
                hits: 0,
                #[cfg(feature = "jit")]
                jit: None,
            },
            b.cacheable,
        ))
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-043
    /// Whether `a` has a PC hook or breakpoint.
    fn has_hook(&self, a: u32) -> bool {
        !self.hooks.is_empty() && self.hooks.contains_key(&a)
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Fetch the instruction at `a` for a block: MemInstr for execute-never memory, BusInstr
    /// for a bus error.
    fn fetch_insn<B: Bus>(
        &mut self,
        bus: &mut B,
        a: u32,
        privileged: bool,
    ) -> Result<Fetch, Fault> {
        if default_xn(a) {
            return Err(Fault::MemInstr);
        }
        self.decodes += 1;
        let (h1, wait) = self.fetch_half(bus, a, privileged)?;
        let len32 = decode::is_32bit(h1);
        if !len32 {
            let h2 = 0;
            return Ok(Fetch {
                h1,
                h2,
                len32,
                wait,
            });
        }
        if default_xn(a.wrapping_add(2)) {
            return Err(Fault::MemInstr);
        }
        let (h2, w2) = self.fetch_half(bus, a.wrapping_add(2), privileged)?;
        let wait = wait + w2;
        Ok(Fetch {
            h1,
            h2,
            len32,
            wait,
        })
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// One instruction halfword fetch through the bus.
    fn fetch_half<B: Bus>(
        &mut self,
        bus: &mut B,
        a: u32,
        privileged: bool,
    ) -> Result<(u16, u32), Fault> {
        self.drop_regions();
        bus.fetch16(a, privileged).map_err(|_| Fault::BusInstr)
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Decode the fetched instruction `f` and append it to the block. Returns false when the
    /// block ends (before it, if its code is not stable, or after it).
    fn add_op<B: Bus>(&mut self, bus: &mut B, b: &mut BlockBuild, f: &Fetch) -> bool {
        if !fetch_stable(bus, b.a, f) {
            if !b.ops.is_empty() {
                return false;
            }
            b.cacheable = false;
        }
        let d = decode::decode(self.isa, f.h1, f.h2);
        if d.unpredictable {
            let msg = format!(
                "UNPREDICTABLE encoding {:#x}: executed as {:?}",
                f.enc(),
                d.op
            );
            self.diag(b.a, None, msg);
        }
        let it = b.it;
        let it_after = it_advance(it, &d.op);
        b.has_it |= it & 0xF == 0 && matches!(d.op, Op::It { .. });
        b.ops.push(BOp {
            op: d.op,
            pc: b.a,
            len: d.len,
            cond: it_cond(it),
            it_before: it,
            it_after,
            wait: f.wait.min(255) as u8,
        });
        b.it = it_after;
        b.a = b.a.wrapping_add(d.len as u32);
        !ends_block(&d.op) && b.cacheable
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Mark the code lines of a cached block so that stores to them invalidate it.
    fn register_block_lines(&mut self, start: u32, end: u32) {
        let mut l = start >> LINE_SHIFT;
        let last = end.wrapping_sub(1) >> LINE_SHIFT;
        loop {
            let li = l as usize;
            self.code_lines[li >> 6] |= 1 << (li & 63);
            self.line_blocks.entry(l).or_default().push(start);
            if l == last {
                break;
            }
            l = l.wrapping_add(1);
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Remove the blocks touching the code lines of [addr, addr+len).
    pub(crate) fn invalidate_blocks(&mut self, addr: u32, len: u32) {
        let mut l = addr >> LINE_SHIFT;
        let last = addr.wrapping_add(len.max(1) - 1) >> LINE_SHIFT;
        loop {
            self.drop_line_blocks(l);
            let li = l as usize;
            self.code_lines[li >> 6] &= !(1 << (li & 63));
            if l == last {
                break;
            }
            l = l.wrapping_add(1);
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Remove the blocks registered on code line `l`.
    fn drop_line_blocks(&mut self, l: u32) {
        let Some(v) = self.line_blocks.remove(&l) else {
            return;
        };
        for s in v {
            self.drop_block(s);
        }
        self.code_gen = self.code_gen.wrapping_add(1);
        self.attn = true;
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Remove the block starting at `s` (and its compiled code).
    fn drop_block(&mut self, s: u32) {
        #[cfg(feature = "jit")]
        if let Some(j) = self.jit.as_mut() {
            j.clear_cell(s);
        }
        let i = ((s >> 1) as usize) & (BLOCK_SLOTS - 1);
        if matches!(&self.blocks[i], Some(b) if b.start == s) {
            self.blocks[i] = None;
        }
    }

    /// Execute (part of) the block at PC: stops after any instruction that needs the run loop
    /// (interrupt state changed, timer due, stop request, code modified) or at the block end.
    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-004, REQ-SIM-007
    #[inline(always)]
    pub(crate) fn exec_block<B: Bus>(&mut self, bus: &mut B, lim: u64) {
        let pc = self.st.r[15];
        let i = ((pc >> 1) as usize) & (BLOCK_SLOTS - 1);
        // The block is taken out of its slot while it runs and put back afterwards unless the
        // code changed meanwhile (`code_gen`).
        let Some((blk, cacheable)) = self.take_block(bus, pc, i) else {
            return;
        };
        let gen = self.code_gen;
        #[cfg(feature = "jit")]
        let blk = {
            let mut blk = blk;
            self.count_hit::<B>(&mut blk, cacheable);
            blk
        };
        #[cfg(feature = "jit")]
        let ran = self.jit_run(bus, &blk, lim);
        #[cfg(not(feature = "jit"))]
        let ran = false;
        if !ran {
            self.run_block(bus, &blk, lim);
        }
        if cacheable && self.code_gen == gen {
            self.blocks[i] = Some(blk);
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// The block at `pc` (slot `i`) taken out of its slot, or a new one, with whether it may
    /// be cached; None after a fetch fault.
    #[inline(always)]
    fn take_block<B: Bus>(&mut self, bus: &mut B, pc: u32, i: usize) -> Option<(Box<Block>, bool)> {
        match self.blocks[i].take() {
            Some(b) if b.start == pc => Some((b, true)),
            other => {
                self.blocks[i] = other;
                self.new_block(bus, pc)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Build the block at `pc` and register its code lines if it may be cached; on a fetch
    /// fault, raise it and return None.
    fn new_block<B: Bus>(&mut self, bus: &mut B, pc: u32) -> Option<(Box<Block>, bool)> {
        match self.build_block(bus, pc) {
            Ok((b, cacheable)) => {
                if cacheable {
                    self.register_block_lines(b.start, b.end);
                }
                Some((Box::new(b), cacheable))
            }
            Err(f) => {
                self.raise_fault(bus, f);
                None
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Count an execution of a cacheable block and compile it when it reaches the JIT's
    /// hotness threshold.
    #[cfg(feature = "jit")]
    fn count_hit<B: Bus>(&mut self, blk: &mut Block, cacheable: bool) {
        let eligible = cacheable && self.jit_enabled && !self.jit_retire;
        if blk.jit.is_some() || !eligible {
            return;
        }
        blk.hits += 1;
        if blk.hits != self.jit_threshold.max(1) {
            return;
        }
        self.compile_block::<B>(blk);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Compile `blk` (starting the JIT on first use).
    #[cfg(feature = "jit")]
    fn compile_block<B: Bus>(&mut self, blk: &mut Block) {
        if self.jit.is_none() {
            self.jit = crate::jit::Jit::new().map(Box::new);
        }
        if let Some(jit) = self.jit.as_mut() {
            blk.jit = jit.compile::<B>(blk, self.cfg.timing);
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Run the compiled code of `blk` if it has some and it may run now. Returns false if the
    /// interpreter must run the block instead.
    #[cfg(feature = "jit")]
    fn jit_run<B: Bus>(&mut self, bus: &mut B, blk: &Block, lim: u64) -> bool {
        use crate::jit::*;
        let Some(j) = blk.jit else {
            return false;
        };
        if !self.jit_may_run::<B>(blk, &j, lim) {
            return false;
        }
        self.skip_hook = None;
        let env = JitEnv {
            code_lines: self.code_lines.as_ptr(),
            lim,
        };
        // SAFETY: `j.f` was compiled for this core and bus type `B` (checked by `key`); it
        // accesses the core through the pointer for the duration of the call only, the bus only
        // through `h_op::<B>`, guest memory only through `fast_dr` (valid under the
        // `DirectRegion` contract; compiled code re-reads it after every helper call, and every
        // bus call clears it), and the block's ops, which outlive the call.
        let code = unsafe {
            (j.tramp)(
                j.f,
                self as *mut Cpu,
                (bus as *mut B).cast::<u8>(),
                &raw const env,
            )
        };
        if self.poll.on {
            self.jit_poll_report(blk, code);
        }
        if code == EXIT_INTERP {
            self.jit_resume_interp(bus, blk, lim);
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Whether the compiled code `j` of `blk` may run now: no hook at the block, no slow
    /// memory, JIT on, its static cycles within `lim`, compiled for bus type `B`.
    #[cfg(feature = "jit")]
    fn jit_may_run<B: Bus>(&self, blk: &Block, j: &crate::jit::JitCode, lim: u64) -> bool {
        let held = blk.hook || self.slow_mem || !self.jit_enabled;
        !held && self.st.cycles + j.static_cycles < lim && j.key == crate::jit::helper_key::<B>()
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Report to the polling detector what the interpreter would have: memory accesses made
    /// natively, and a taken backward branch ending the block.
    #[cfg(feature = "jit")]
    fn jit_poll_report(&mut self, blk: &Block, code: u32) {
        if std::mem::take(&mut self.jit_touch) != 0 {
            self.poll_spoil();
        }
        if code != crate::jit::EXIT_DONE {
            return;
        }
        let Some(o) = blk.ops.last() else {
            return;
        };
        let t = self.st.r[15];
        let branch = matches!(
            o.op,
            Op::B { .. }
                | Op::Cbz { .. }
                | Op::Bl { .. }
                | Op::Bx { .. }
                | Op::Blx { .. }
                | Op::Lsm { .. }
        );
        if branch && t <= o.pc {
            self.poll_branch_done(t);
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// The instruction at PC needs the interpreter: run the rest of the block there (of a
    /// block chained to, the dispatcher runs it from PC).
    #[cfg(feature = "jit")]
    fn jit_resume_interp<B: Bus>(&mut self, bus: &mut B, blk: &Block, lim: u64) {
        let pc = self.st.r[15];
        let Some(k) = blk.ops.iter().position(|o| o.pc == pc) else {
            return;
        };
        if k == 0 && blk.hook {
            self.skip_hook = Some(pc);
        }
        self.run_block_from(bus, (blk, k), lim);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// The interpreter for one instruction of a compiled block (outside IT). Returns true when
    /// the compiled code must stop: fault, PC changed, attention, or the `rem` static cycles of
    /// the rest of the block would reach `lim`.
    #[cfg(feature = "jit")]
    pub(crate) fn interp_op<B: Bus>(
        &mut self,
        bus: &mut B,
        o: &BOp,
        (rem, lim): (u64, u64),
    ) -> bool {
        if self.prof.is_some() {
            self.prof_count(o, 1, false);
        }
        if let Err(f) = self.exec_bop(bus, o) {
            self.op_fault(bus, o, f);
            return true;
        }
        self.retire_bop(o);
        self.st.r[15] = self.next;
        if self.take_exc_return(bus) {
            return true;
        }
        self.next != o.seq() || self.attn || self.st.cycles + rem >= lim
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Execute one block instruction: PC and fetch wait cycles, then the instruction if its
    /// condition passes (a failed condition takes one cycle).
    #[inline(always)]
    fn exec_bop<B: Bus>(&mut self, bus: &mut B, o: &BOp) -> Result<(), Fault> {
        self.cur = o.pc;
        self.next = o.seq();
        self.st.r[15] = o.pc.wrapping_add(4);
        self.st.cycles += o.wait as u64;
        if o.cond == 14 || self.cond_pass(o.cond) {
            self.execute(bus, o.op)
        } else {
            self.st.cycles += 1;
            self.st.pipe = 0;
            Ok(())
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-004
    /// A block instruction faulted: PC back to it, and the fault raised (unless it is a stop).
    #[inline(always)]
    fn op_fault<B: Bus>(&mut self, bus: &mut B, o: &BOp, f: Fault) {
        self.st.r[15] = o.pc;
        if f != Fault::Stop {
            self.raise_fault(bus, f);
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Count a completed block instruction.
    #[inline(always)]
    fn retire_bop(&mut self, o: &BOp) {
        self.st.prev16 = o.len == 2;
        self.st.instret += 1;
    }

    // TRLC-LINKS: REQ-SIM-005
    /// Perform an exception return an instruction requested; true if there was one.
    #[inline(always)]
    fn take_exc_return<B: Bus>(&mut self, bus: &mut B) -> bool {
        let Some(v) = self.exc_return_req.take() else {
            return false;
        };
        self.exception_return(bus, v);
        true
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    #[inline(always)]
    fn run_block<B: Bus>(&mut self, bus: &mut B, blk: &Block, lim: u64) {
        self.run_block_from(bus, (blk, 0), lim)
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Interpret `blk` from op `first` (an earlier part ran as compiled code).
    #[inline(always)]
    fn run_block_from<B: Bus>(&mut self, bus: &mut B, (blk, first): (&Block, usize), lim: u64) {
        if blk.hook && first == 0 && self.hook_at(bus, blk.start) {
            return;
        }
        self.skip_hook = None;
        for o in blk.ops[first..].iter() {
            if !self.block_op(bus, o, blk.has_it) {
                return;
            }
            // `attn` is also set by stop requests and code invalidation.
            if self.must_leave_block(o, lim) {
                break;
            }
        }
        self.st.r[15] = self.next;
        self.take_exc_return(bus);
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// Interpret one instruction of a block, maintaining ITSTATE if the block has IT
    /// instructions. False after a fault.
    #[inline(always)]
    fn block_op<B: Bus>(&mut self, bus: &mut B, o: &BOp, has_it: bool) -> bool {
        if self.prof.is_some() {
            self.prof_count(o, 0, has_it);
        }
        if has_it {
            self.st.it = o.it_before;
        }
        if let Err(f) = self.exec_bop(bus, o) {
            self.op_fault(bus, o, f);
            return false;
        }
        if has_it {
            self.st.it = o.it_after;
        }
        self.retire_bop(o);
        true
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-004, REQ-SIM-010
    /// Whether the run loop must look at the core after block instruction `o`: PC changed,
    /// attention requested, or the cycle limit reached.
    #[inline(always)]
    fn must_leave_block(&self, o: &BOp, lim: u64) -> bool {
        self.next != o.seq() || self.attn || self.st.cycles >= lim
    }
}
