// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! JIT tier (feature `jit`): hot basic blocks compiled to native code with Cranelift.
//!
//! A block (see `block.rs`) that has run `HOT` times and contains no IT instruction is
//! compiled. Data processing with immediate or immediate-shifted operands, MOVW/MOVT/ADR,
//! loads and stores to the first direct RAM region, and the block-ending B/BL/CBZ are native;
//! every other instruction calls the interpreter for that one instruction (`h_op`), so all
//! blocks can be compiled.
//!
//! Exactness: compiled code performs exactly the interpreter's state changes and cycle counts
//! (computed at compile time from the same rules). It runs only when the block cannot reach the
//! cycle limit (`cycles + static < lim`), so the run loop sees the same instruction
//! boundaries. A native memory access that is not a plain aligned access inside the direct
//! region (or a store into a line holding code) leaves before the instruction changes anything,
//! and the interpreter executes it: the bus sees every access once, from the interpreter.
//! Interpreter helper calls return whether the block must stop (fault, branch, attention, or
//! the remaining static cycles would reach the limit).

#[cfg(feature = "jit")]
pub(crate) use imp::*;

#[cfg(feature = "jit")]
mod imp {
    use std::mem::{align_of, offset_of, size_of};

    use cranelift_codegen::ir::condcodes::IntCC;
    use cranelift_codegen::ir::{
        types, AbiParam, InstBuilder, MemFlagsData, Signature, StackSlotData, StackSlotKind, Value,
    };
    use cranelift_codegen::isa::CallConv;
    use cranelift_codegen::settings::{self, Configurable};
    use cranelift_frontend::{FunctionBuilder, FunctionBuilderContext, Variable};
    use cranelift_jit::{JITBuilder, JITModule};
    use cranelift_module::{default_libcall_names, Linkage, Module};

    use crate::block::{BOp, Block};
    use crate::bus::Bus;
    use crate::config::Timing;
    use crate::cpu::{Cpu, FastRegion, State};
    use crate::decode::{Am, Dp, Hint, Lk, Op, Shift, S};

    const T8: types::Type = types::I8;
    const T32: types::Type = types::I32;
    const T64: types::Type = types::I64;

    /// Per-call environment passed to compiled code.
    #[repr(C)]
    pub(crate) struct JitEnv {
        pub code_lines: *const u64,
        pub lim: u64,
    }

    /// Context built on the trampoline stack and passed by pointer as `env` to compiled blocks
    /// and as `ctx` to `h_op`.
    ///
    /// Keeping `h_op` to plain pointer and scalar parameters avoids any dependency on host
    /// by-value aggregate-passing ABI rules.
    #[repr(C)]
    struct JitCallCtx {
        code_lines: *const u64,
        lim: u64,
        cpu: *mut Cpu,
        bus: *mut u8,
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Identifies the bus type compiled code was made for.
    pub(crate) fn helper_key<B: Bus>() -> usize {
        h_op::<B> as *const () as usize
    }

    /// Enters a compiled block (tail-call convention) from Rust: `tramp(f, cpu, bus, env)`.
    pub(crate) type Tramp = unsafe extern "C" fn(u64, *mut Cpu, *mut u8, *const JitEnv) -> u32;

    /// Where compiled code finds the compiled block at an address to continue in directly
    /// (`f` 0: none). Cleared when that code is invalidated.
    #[repr(C)]
    pub(crate) struct ChainCell {
        f: u64,
        key: u64,
        static_cycles: u64,
    }

    /// Compiled code of one block.
    #[derive(Clone, Copy)]
    pub(crate) struct JitCode {
        /// Entry of the compiled block (tail-call convention), called through `tramp`.
        pub f: u64,
        pub tramp: Tramp,
        /// Address of the `h_op::<B>` it calls: identifies the bus type it was compiled for.
        pub key: usize,
        /// Cycles of the native part (helper cycles are checked at run time).
        pub static_cycles: u64,
    }

    /// Exit codes of compiled code.
    pub(crate) const EXIT_DONE: u32 = 0;
    /// Stopped early (fault, branch out, attention, limit): state is complete, PC set.
    pub(crate) const EXIT_STOP: u32 = 1;
    /// The instruction at PC needs the interpreter (nothing of it has been done).
    pub(crate) const EXIT_INTERP: u32 = 2;

    // TRLC-LINKS: REQ-SIM-001
    /// The interpreter for one instruction of a compiled block. Returns 1 to leave the block.
    ///
    /// # Safety
    /// Called only from compiled code with a pointer to the trampoline's live `JitCallCtx`
    /// (holding the live core, its bus of type `B`, and the cycle limit), an op of a live
    /// block, and the static cycles of the native code after this op.
    ///
    /// ABI: takes only three plain pointer/scalar arguments (`*const JitCallCtx`, `*const BOp`,
    /// `u64`) so the call does not depend on host aggregate-passing rules.
    unsafe extern "C" fn h_op<B: Bus>(ctx: *const JitCallCtx, op: *const BOp, rem: u64) -> u32 {
        // SAFETY: compiled code passes the trampoline's live `JitCallCtx` (holding the live
        // core and its bus of type `B`, checked by the code's key) and an op of the JIT's arena;
        // neither `cpu` nor `bus` is aliased during the call.
        let ctx = unsafe { &*ctx };
        // SAFETY: see above.
        let cpu = unsafe { &mut *ctx.cpu };
        // SAFETY: see above.
        let bus = unsafe { &mut *ctx.bus.cast::<B>() };
        // SAFETY: see above.
        let o = unsafe { &*op };
        cpu.interp_op(bus, o, (rem, ctx.lim)) as u32
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Direct region lookup for compiled code after a miss in the fast region: host pointer
    /// of `addr` or null. `addr_and_n` packs guest `addr` in bits `[31:0]` and byte count `n`
    /// in bits `[63:32]`.
    ///
    /// # Safety
    /// Called only from compiled code with the live core and its bus of type `B`.
    ///
    /// ABI: takes only three plain pointer/scalar arguments (`*mut Cpu`, `*mut u8`, `u64`) so
    /// the call does not depend on host aggregate-passing rules.
    unsafe extern "C" fn h_mem<B: Bus>(cpu: *mut Cpu, bus: *mut u8, addr_and_n: u64) -> u64 {
        // SAFETY: compiled code passes the live core, not aliased during the call.
        let cpu = unsafe { &mut *cpu };
        // SAFETY: the bus of type `B` the code was compiled for (key), not aliased.
        let bus = unsafe { &mut *bus.cast::<B>() };
        let addr = addr_and_n as u32;
        let n = (addr_and_n >> 32) as u32;
        cpu.jit_region(bus, addr, n) as u64
    }

    pub(crate) struct Jit {
        module: JITModule,
        ctx: cranelift_codegen::Context,
        fctx: FunctionBuilderContext,
        n: u32,
        tramp: Tramp,
        /// Chain cells by guest address (boxed: compiled code holds their addresses).
        cells: std::collections::HashMap<u32, Box<ChainCell>>,
        /// Copies of the compiled blocks: compiled code passes pointers to their ops to the
        /// helpers, so they live as long as the code (the cache may drop its block earlier).
        #[allow(clippy::vec_box)] // the boxes keep the blocks in place while the Vec grows
        arena: Vec<Box<Block>>,
        /// Direct-mapped (guest address + 1, chain cell) by address bits [12:1]: where compiled
        /// code looks up a computed branch target.
        table: Box<[[u64; 2]]>,
    }

    // SAFETY: the module owns its code memory and is used only through `&mut Jit` by the
    // core that owns it; nothing is shared between threads.
    unsafe impl Send for Jit {}

    // TRLC-LINKS: REQ-SIM-001
    fn fl() -> MemFlagsData {
        MemFlagsData::trusted()
    }

    const ST: usize = offset_of!(Cpu, st);
    // TRLC-LINKS: REQ-SIM-001
    fn off_r(n: u8) -> i32 {
        (ST + offset_of!(State, r) + 4 * n as usize) as i32
    }
    const OFF_N: i32 = (ST + offset_of!(State, n)) as i32;
    const OFF_Z: i32 = (ST + offset_of!(State, z)) as i32;
    const OFF_C: i32 = (ST + offset_of!(State, c)) as i32;
    const OFF_V: i32 = (ST + offset_of!(State, v)) as i32;
    const OFF_CYC: i32 = (ST + offset_of!(State, cycles)) as i32;
    const OFF_INSTRET: i32 = (ST + offset_of!(State, instret)) as i32;
    const OFF_PREV16: i32 = (ST + offset_of!(State, prev16)) as i32;
    const OFF_PIPE: i32 = (ST + offset_of!(State, pipe)) as i32;
    const E_LINES: i32 = offset_of!(JitCallCtx, code_lines) as i32;
    const FD: usize = offset_of!(Cpu, fast_dr);
    const E_PTR: i32 = (FD + offset_of!(FastRegion, ptr)) as i32;
    const E_BASE: i32 = (FD + offset_of!(FastRegion, base)) as i32;
    const E_LEN: i32 = (FD + offset_of!(FastRegion, len)) as i32;
    const E_LIM: i32 = offset_of!(JitCallCtx, lim) as i32;
    const C_CPU: i32 = offset_of!(JitCallCtx, cpu) as i32;
    const C_BUS: i32 = offset_of!(JitCallCtx, bus) as i32;
    const OFF_TOUCH: i32 = offset_of!(Cpu, jit_touch) as i32;
    const OFF_IPSR: i32 = (ST + offset_of!(State, ipsr)) as i32;
    const OFF_IT: i32 = (ST + offset_of!(State, it)) as i32;
    const OFF_Q: i32 = (ST + offset_of!(State, q)) as i32;
    const OFF_ATTN: i32 = offset_of!(Cpu, attn) as i32;
    const OFF_SLOW: i32 = offset_of!(Cpu, slow_mem) as i32;
    const OFF_JIT_EN: i32 = offset_of!(Cpu, jit_enabled) as i32;
    const OFF_POLL_ON: i32 =
        (offset_of!(Cpu, poll) + offset_of!(crate::poll::PollState, on)) as i32;
    const OFF_ACTLR: i32 =
        (ST + offset_of!(State, scb) + offset_of!(crate::cpu::Scb, actlr)) as i32;
    const OFF_FOLDCNT: i32 =
        (ST + offset_of!(State, dwt) + offset_of!(crate::cpu::Dwt, foldcnt)) as i32;

    /// Entries of the computed-target table.
    const TABLE: usize = 4096;

    // TRLC-LINKS: REQ-SIM-001
    /// Signature of compiled blocks: fn(cpu, bus, env) -> exit code, tail-call convention (a
    /// block continues in the next one with `return_call`).
    fn block_sig() -> Signature {
        let mut sig = Signature::new(CallConv::Tail);
        for _ in 0..3 {
            sig.params.push(AbiParam::new(T64));
        }
        sig.returns.push(AbiParam::new(T32));
        sig
    }

    /// How an op is compiled.
    #[derive(Clone, Copy, PartialEq)]
    enum Kind {
        Native,
        Helper,
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Whether `o` is compiled natively.
    /// Flags set by an op with `s` (S::NotIt: only outside an IT block).
    fn setflags(s: S, o: &BOp) -> bool {
        match s {
            S::No => false,
            S::Yes => true,
            S::NotIt => o.it_before & 0xF == 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Ops compiled under an IT condition: one cycle whether they execute or not, pipe 0
    /// after either (or BX, which ends the block).
    fn cond_ok(op: &Op, m0: bool) -> bool {
        matches!(
            op,
            Op::DpI { .. }
                | Op::DpR { .. }
                | Op::Movw { .. }
                | Op::Movt { .. }
                | Op::Adr { .. }
                | Op::ShR { .. }
                | Op::Ext { .. }
                | Op::Bfx { .. }
                | Op::Bfi { .. }
                | Op::Clz { .. }
                | Op::Rev { .. }
                | Op::Bx { .. }
        ) || matches!(op, Op::Mul { .. }) && !m0
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Registers an op compiled under a condition reads or writes (loaded before the
    /// condition so both paths define them).
    fn cond_regs(op: &Op) -> Vec<u8> {
        match *op {
            Op::DpR { rd, rn, rm, .. }
            | Op::ShR { rd, rn, rm, .. }
            | Op::Mul { rd, rn, rm, .. }
            | Op::Ext { rd, rn, rm, .. } => vec![rd, rn, rm],
            Op::DpI { rd, rn, .. } | Op::Bfx { rd, rn, .. } | Op::Bfi { rd, rn, .. } => {
                vec![rd, rn]
            }
            Op::Movw { rd, .. } | Op::Movt { rd, .. } | Op::Adr { rd, .. } => vec![rd],
            Op::Clz { rd, rm } | Op::Rev { rd, rm, .. } => vec![rd, rm],
            Op::Bx { rm } => vec![rm],
            _ => vec![],
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// SP or PC: registers the native tier never writes or uses as a write-back base.
    fn sp_pc(r: u8) -> bool {
        r == 13 || r == 15
    }

    // TRLC-LINKS: REQ-SIM-001
    /// How `o` is compiled: natively when its condition and its operands allow it.
    fn classify(o: &BOp, t: Timing) -> Kind {
        let unconditional = o.cond == 14 || cond_ok(&o.op, t == Timing::M0);
        if unconditional && native_ok(&o.op, t) {
            Kind::Native
        } else {
            Kind::Helper
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Whether the native tier implements `op` (any condition aside).
    fn native_ok(op: &Op, t: Timing) -> bool {
        match *op {
            Op::Ls { .. } | Op::Ld2 { .. } | Op::Lsm { .. } => mem_ok(op),
            Op::It { .. }
            | Op::B { .. }
            | Op::Bl { .. }
            | Op::Cbz { .. }
            | Op::Bx { .. }
            | Op::Blx { .. }
            | Op::Nop
            | Op::Hint(_) => flow_ok(op, t),
            Op::Mul { .. } | Op::Mla { .. } | Op::MulL { .. } | Op::ShR { .. } | Op::Sat { .. } => {
                mul_ok(op, t)
            }
            _ => alu_ok(op),
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Branches, IT and hints the native tier implements.
    fn flow_ok(op: &Op, t: Timing) -> bool {
        match *op {
            Op::It { .. } => t != Timing::M0,
            Op::B { .. } | Op::Bl { .. } | Op::Cbz { .. } => true,
            Op::Nop | Op::Hint(Hint::Nop) | Op::Hint(Hint::Yield) => true,
            Op::Bx { rm } | Op::Blx { rm } => rm < 15,
            _ => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Moves, bit field and extend ops the native tier implements.
    fn alu_ok(op: &Op) -> bool {
        match *op {
            Op::DpI { rd, .. }
            | Op::DpR { rd, .. }
            | Op::Movw { rd, .. }
            | Op::Movt { rd, .. }
            | Op::Adr { rd, .. } => !sp_pc(rd),
            Op::Bfx { .. } => bfx_ok(op),
            Op::Bfi { .. } => bfi_ok(op),
            Op::Ext { k, rd, rn, rm, .. } => ext_ok(k, rd, (rn, rm)),
            Op::Clz { rd, rm } | Op::Rev { rd, rm, .. } => dst_src_ok(rd, &[rm]),
            _ => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// A destination below SP and source registers below PC.
    fn dst_src_ok(rd: u8, srcs: &[u8]) -> bool {
        rd < 13 && srcs.iter().all(|&r| r < 15)
    }

    // TRLC-LINKS: REQ-SIM-001
    /// SBFX/UBFX: a destination below SP, a field inside the word.
    fn bfx_ok(op: &Op) -> bool {
        let Op::Bfx {
            rd, rn, lsb, width, ..
        } = *op
        else {
            return false;
        };
        rd < 13 && rn != 15 && (lsb as u32 + width as u32) <= 32
    }

    // TRLC-LINKS: REQ-SIM-001
    /// BFI/BFC: a destination below SP, a source other than SP, a non-empty field.
    fn bfi_ok(op: &Op) -> bool {
        let Op::Bfi { rd, rn, lsb, msb } = *op else {
            return false;
        };
        rd < 13 && rn != 13 && msb >= lsb
    }

    // TRLC-LINKS: REQ-SIM-001
    /// SXTB/UXTB/SXTH/UXTH (and the accumulating forms) with ordinary registers.
    fn ext_ok(k: crate::decode::ExtK, rd: u8, (rn, rm): (u8, u8)) -> bool {
        use crate::decode::ExtK;
        let regs = rn != 13 && dst_src_ok(rd, &[rm]);
        regs && !matches!(k, ExtK::Sxtb16 | ExtK::Uxtb16)
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Multiplies, register shifts and saturation the native tier implements.
    fn mul_ok(op: &Op, t: Timing) -> bool {
        let timing_ok = match op {
            Op::Mul { .. } => t != Timing::M0,
            // Cortex-M3 long multiplies take 3..5 cycles (interpreter)
            Op::MulL { .. } => t == Timing::M4,
            _ => true,
        };
        timing_ok && mul_regs_ok(op)
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Registers of multiplies, register shifts and saturation the native tier allows.
    fn mul_regs_ok(op: &Op) -> bool {
        let all_below = |rs: &[u8], n: u8| rs.iter().all(|&r| r < n);
        match *op {
            Op::Mul { rd, rn, rm, .. } => dst_src_ok(rd, &[rn, rm]),
            Op::Mla { rd, rn, rm, ra, .. } => dst_src_ok(rd, &[rn, rm, ra]),
            Op::ShR { rd, rn, rm, .. } => all_below(&[rd, rn, rm], 13),
            Op::Sat { rd, rn, .. } => all_below(&[rd, rn], 13),
            Op::MulL { .. } => mull_ok(op),
            _ => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Long multiplies: distinct result registers, all registers below SP.
    fn mull_ok(op: &Op) -> bool {
        let Op::MulL { lo, hi, rn, rm, .. } = *op else {
            return false;
        };
        lo != hi && [lo, hi, rn, rm].iter().all(|&r| r < 13)
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Loads and stores the native tier implements.
    fn mem_ok(op: &Op) -> bool {
        match *op {
            Op::Ls {
                rt, rn, am, unpriv, ..
            } => !unpriv && ls_ok(rt, rn, am),
            Op::Ld2 { .. } => ld2_ok(op),
            Op::Lsm { load, rn, list, .. } => lsm_ok(load, rn, list),
            _ => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Write-back addressing (pre- or post-indexed).
    fn writes_back(am: Am) -> bool {
        matches!(am, Am::Pre(_) | Am::Post(_))
    }

    // TRLC-LINKS: REQ-SIM-001
    /// LDR/STR (all sizes): no SP/PC transfer register, base or offset register, no
    /// write-back into the transfer register.
    fn ls_ok(rt: u8, rn: u8, am: Am) -> bool {
        let base_ok = !writes_back(am) || !(sp_pc(rn) || rn == rt);
        let off_ok = !matches!(am, Am::Reg(rm, _) if sp_pc(rm));
        !sp_pc(rt) && base_ok && off_ok
    }

    // TRLC-LINKS: REQ-SIM-001
    /// LDRD/STRD with ordinary, distinct (for LDRD) transfer registers and a native address.
    fn ld2_ok(op: &Op) -> bool {
        let Op::Ld2 {
            load,
            rt,
            rt2,
            rn,
            am,
        } = *op
        else {
            return false;
        };
        let distinct = !load || rt != rt2;
        rt.max(rt2) < 13 && distinct && ld2_addr_ok(rn, am, (rt, rt2))
    }

    // TRLC-LINKS: REQ-SIM-001
    /// LDRD/STRD addressing: an immediate offset, PC only as a base without write-back and a
    /// write-back base that is no transfer register.
    fn ld2_addr_ok(rn: u8, am: Am, (rt, rt2): (u8, u8)) -> bool {
        let base = !writes_back(am) || ![15, rt, rt2].contains(&rn);
        let pc_base = rn != 15 || matches!(am, Am::Lit(_) | Am::Off(_));
        base && pc_base && !matches!(am, Am::Reg(..))
    }

    // TRLC-LINKS: REQ-SIM-001
    /// LDM/STM: base below SP, a non-empty list without SP, PC only loaded.
    fn lsm_ok(load: bool, rn: u8, list: u16) -> bool {
        let list_ok = list & (1 << 13) == 0 && list != 0;
        let pc_ok = load || list & 0x8000 == 0;
        rn < 14 && list_ok && pc_ok
    }

    // TRLC-LINKS: REQ-SIM-001
    /// The host's code generator: optimised, absolute addresses, frame pointers kept.
    fn host_isa() -> Option<cranelift_codegen::isa::OwnedTargetIsa> {
        let mut fb = settings::builder();
        fb.set("use_colocated_libcalls", "false").ok()?;
        fb.set("is_pic", "false").ok()?;
        fb.set("opt_level", "speed").ok()?;
        // tail calls between compiled blocks need frame pointers (Cranelift x64)
        fb.set("preserve_frame_pointers", "true").ok()?;
        cranelift_native::builder()
            .ok()?
            .finish(settings::Flags::new(fb))
            .ok()
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Emits the trampoline body: builds a `JitCallCtx` on the trampoline stack and calls
    /// `f(cpu, bus, &ctx)` in the tail convention.
    fn emit_tramp_body(b: &mut FunctionBuilder<'_>, tsig: cranelift_codegen::ir::SigRef) {
        let e = b.create_block();
        b.append_block_params_for_function_params(e);
        b.switch_to_block(e);
        let p = b.block_params(e).to_vec();
        let slot = b.create_sized_stack_slot(StackSlotData::new(
            StackSlotKind::ExplicitSlot,
            size_of::<JitCallCtx>() as u32,
            align_of::<JitCallCtx>().trailing_zeros() as u8,
        ));
        let ctx = b.ins().stack_addr(T64, slot, 0);
        let lines = b
            .ins()
            .load(T64, fl(), p[3], offset_of!(JitEnv, code_lines) as i32);
        let lim = b
            .ins()
            .load(T64, fl(), p[3], offset_of!(JitEnv, lim) as i32);
        b.ins().store(fl(), lines, ctx, E_LINES);
        b.ins().store(fl(), lim, ctx, E_LIM);
        b.ins().store(fl(), p[1], ctx, C_CPU);
        b.ins().store(fl(), p[2], ctx, C_BUS);
        let call = b.ins().call_indirect(tsig, p[0], &[p[1], p[2], ctx]);
        let r = b.inst_results(call)[0];
        b.ins().return_(&[r]);
    }

    // TRLC-LINKS: REQ-SIM-001
    /// The trampoline `fn(f, cpu, bus, env) -> u32 { f(cpu, bus, &ctx) }` (f in the tail
    /// convention), compiled and finalized in `module`.
    fn build_tramp(
        module: &mut JITModule,
        ctx: &mut cranelift_codegen::Context,
        fctx: &mut FunctionBuilderContext,
    ) -> Option<Tramp> {
        let mut sig = module.make_signature();
        for _ in 0..4 {
            sig.params.push(AbiParam::new(T64));
        }
        sig.returns.push(AbiParam::new(T32));
        let id = module
            .declare_function("tramp", Linkage::Local, &sig)
            .ok()?;
        ctx.func.signature = sig;
        let mut b = FunctionBuilder::new(&mut ctx.func, fctx);
        let tsig = b.import_signature(block_sig());
        emit_tramp_body(&mut b, tsig);
        b.seal_all_blocks();
        b.finalize(module.target_config());
        module.define_function(id, ctx).ok()?;
        module.clear_context(ctx);
        module.finalize_definitions().ok()?;
        let p = module.get_finalized_function(id);
        // SAFETY: `p` is the trampoline just finalized, signature
        // `fn(u64, *mut Cpu, *mut u8, *const JitEnv) -> u32` in the host's convention.
        Some(unsafe { std::mem::transmute::<*const u8, Tramp>(p) })
    }

    impl Jit {
        // TRLC-LINKS: REQ-SIM-001
        pub(crate) fn new() -> Option<Jit> {
            let mut module =
                JITModule::new(JITBuilder::with_isa(host_isa()?, default_libcall_names()));
            let mut ctx = module.make_context();
            let mut fctx = FunctionBuilderContext::new();
            let tramp = build_tramp(&mut module, &mut ctx, &mut fctx)?;
            Some(Jit {
                module,
                ctx,
                fctx,
                n: 0,
                tramp,
                cells: Default::default(),
                arena: Vec::new(),
                table: vec![[0u64; 2]; TABLE].into_boxed_slice(),
            })
        }

        // TRLC-LINKS: REQ-SIM-001
        fn cell(&mut self, pc: u32) -> u64 {
            let c = self.cells.entry(pc).or_insert_with(|| {
                Box::new(ChainCell {
                    f: 0,
                    key: 0,
                    static_cycles: 0,
                })
            });
            &raw const **c as u64
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Code at `pc` changed: nothing may continue into its old translation.
        pub(crate) fn clear_cell(&mut self, pc: u32) {
            if let Some(c) = self.cells.get_mut(&pc) {
                c.f = 0;
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        pub(crate) fn clear_cells(&mut self) {
            for c in self.cells.values_mut() {
                c.f = 0;
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Number of compiled functions (code memory is freed only with the whole `Jit`).
        pub(crate) fn functions(&self) -> u32 {
            self.n
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Compile `blk` for bus type `B`.
        pub(crate) fn compile<B: Bus>(&mut self, blk: &Block, timing: Timing) -> Option<JitCode> {
            let ptr = self.module.target_config().pointer_type();
            if ptr != T64 || blk.ops.is_empty() || helper_inside_it(blk, timing) {
                return None;
            }
            let sig = block_sig();
            let name = format!("b{}", self.n);
            let id = self
                .module
                .declare_function(&name, Linkage::Local, &sig)
                .ok()?;
            self.n += 1;
            self.ctx.func.signature = sig;
            let (hsig, msig) = self.helper_sigs();
            let key = helper_key::<B>();
            let mem_fn = h_mem::<B> as *const () as usize;
            // SAFETY: the copy lives in a box of the arena, never moved or dropped before the
            // Jit; nothing else borrows it mutably.
            let blk: &Block = unsafe { &*self.keep(blk) };
            let cells: std::collections::HashMap<u32, u64> = branch_targets(blk)
                .into_iter()
                .map(|t| (t, self.cell(t)))
                .collect();
            let static_cycles = {
                let mut b = FunctionBuilder::new(&mut self.ctx.func, &mut self.fctx);
                let cfg = GenCfg {
                    hsig: b.import_signature(hsig),
                    msig: (b.import_signature(msig), mem_fn),
                    tsig: b.import_signature(block_sig()),
                    key,
                    timing,
                    cells,
                    table: self.table.as_ptr() as u64,
                };
                let static_cycles = Gen::new(&mut b, cfg).body(blk);
                b.seal_all_blocks();
                b.finalize(self.module.target_config());
                static_cycles
            };
            let f = self.define(id, blk.start)?;
            self.install(blk.start, (f, key as u64), static_cycles);
            Some(JitCode {
                f,
                tramp: self.tramp,
                key,
                static_cycles,
            })
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Signatures of `h_op` (ctx, op, rem) and `h_mem` (cpu, bus, addr_and_n) in the host's
        /// convention.
        fn helper_sigs(&self) -> (Signature, Signature) {
            let mut hsig = Signature::new(self.module.isa().default_call_conv());
            for _ in 0..3 {
                hsig.params.push(AbiParam::new(T64));
            }
            hsig.returns.push(AbiParam::new(T32));
            let mut msig = Signature::new(self.module.isa().default_call_conv());
            for _ in 0..3 {
                msig.params.push(AbiParam::new(T64));
            }
            msig.returns.push(AbiParam::new(T64));
            (hsig, msig)
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Keeps a copy of `blk` in the arena: the compiled code refers to its ops.
        fn keep(&mut self, blk: &Block) -> *const Block {
            self.arena.push(Box::new(Block {
                start: blk.start,
                end: blk.end,
                ops: blk.ops.clone(),
                has_it: blk.has_it,
                hook: blk.hook,
                hits: 0,
                jit: None,
            }));
            std::ptr::from_ref::<Block>(&**self.arena.last().unwrap())
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Defines the function built in the context (dumping its IR and machine code with
        /// `ARMV7M_JIT_DUMP`) and returns its entry.
        fn define(&mut self, id: cranelift_module::FuncId, start: u32) -> Option<u64> {
            let dump = std::env::var_os("ARMV7M_JIT_DUMP").is_some();
            if dump {
                self.ctx.set_disasm(true);
                eprintln!("; block {start:#x}\n{}", self.ctx.func.display());
            }
            let r = self.module.define_function(id, &mut self.ctx);
            if dump {
                if let Some(v) = self.ctx.compiled_code().and_then(|c| c.vcode.clone()) {
                    eprintln!("{v}");
                }
            }
            self.module.clear_context(&mut self.ctx);
            r.ok()?;
            self.module.finalize_definitions().ok()?;
            Some(self.module.get_finalized_function(id) as u64)
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Publishes the compiled block at `start` (entry and bus key) in its chain cell and
        /// the computed-target table.
        fn install(&mut self, start: u32, (f, key): (u64, u64), static_cycles: u64) {
            let c = self.cell(start) as *mut ChainCell;
            // SAFETY: `c` points to a live boxed cell of this Jit, not otherwise borrowed.
            let cell = unsafe { &mut *c };
            cell.f = f;
            cell.key = key;
            cell.static_cycles = static_cycles;
            self.table[((start >> 1) as usize) & (TABLE - 1)] = [start as u64 + 1, c as u64];
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Inside an IT block every op must be native (helpers run outside IT only).
    fn helper_inside_it(blk: &Block, timing: Timing) -> bool {
        let in_it = |o: &BOp| o.it_before & 0xF != 0 || matches!(o.op, Op::It { .. });
        blk.has_it
            && blk
                .ops
                .iter()
                .any(|o| in_it(o) && classify(o, timing) == Kind::Helper)
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Constant exits of `blk`: its end and both outcomes of each direct branch.
    fn branch_targets(blk: &Block) -> Vec<u32> {
        let mut targets = vec![blk.end];
        for o in &blk.ops {
            let off = match o.op {
                Op::B { off, .. } | Op::Bl { off } => off,
                Op::Cbz { off, .. } => off as i32,
                _ => continue,
            };
            targets.push(o.pc.wrapping_add(4).wrapping_add(off as u32));
            targets.push(o.pc.wrapping_add(o.len as u32));
        }
        targets
    }

    /// What `Gen` compiles against: helper signatures and addresses, timing, chain cells.
    struct GenCfg {
        hsig: cranelift_codegen::ir::SigRef,
        /// Signature and address of `h_mem::<B>`.
        msig: (cranelift_codegen::ir::SigRef, usize),
        tsig: cranelift_codegen::ir::SigRef,
        key: usize,
        timing: Timing,
        cells: std::collections::HashMap<u32, u64>,
        table: u64,
    }

    struct Gen<'a, 'b> {
        b: &'a mut FunctionBuilder<'b>,
        hsig: cranelift_codegen::ir::SigRef,
        /// Signature and address of `h_mem::<B>`.
        msig: (cranelift_codegen::ir::SigRef, usize),
        key: usize,
        m0: bool,
        cpu: Value,
        bus: Value,
        env: Value,
        regs: [Variable; 15],
        flags: [Variable; 4],
        dirty_r: u16,
        dirty_f: u8,
        loaded_r: u16,
        loaded_f: u8,
        /// Static cycles and instructions not yet added to the state.
        acc: u64,
        cnt: u64,
        /// Timing state after the last op: pipe value, prev16.
        pipe: u8,
        prev16: Option<bool>,
        /// ITSTATE after the op being compiled (blocks with IT only).
        it: Option<u8>,
        timing: Timing,
        /// A native memory access has been compiled on the current path.
        mem_seen: bool,
        /// The fast region (base, len, ptr) cached in variables.
        fd: [Variable; 3],
        fd_loaded: bool,
        /// Checked host pointers by (base register, its version, offset, size): repeated
        /// accesses to the same address skip the alignment and region checks.
        hp_memo: std::collections::HashMap<(u8, u32, i32, u32), Value>,
        reg_ver: [u32; 16],
        /// Loop head block and the block start address; static cycles of the whole block.
        head: Option<(cranelift_codegen::ir::Block, u32)>,
        static_total: u64,
        /// Tail-call signature and the chain cells of this block's constant exits.
        tsig: cranelift_codegen::ir::SigRef,
        cells: std::collections::HashMap<u32, u64>,
        /// ITSTATE before the op being compiled (for exits that leave it unexecuted).
        it_in: Option<u8>,
        /// Address of the JIT's target table (computed branch targets -> chain cell).
        table: u64,
    }

    // TRLC-LINKS: REQ-SIM-001
    /// The offset register of a register-offset address.
    fn reg_offset(am: Am) -> Option<u8> {
        match am {
            Am::Reg(rm, _) => Some(rm),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
    /// A load/store after pipe state `prev_pipe` (a load into register `prev_pipe - 1`, 0:
    /// none) pipelines unless its base `rn` or offset register `rm` is that register.
    fn ls_pipelined(prev_pipe: u8, rn: u8, rm: Option<u8>) -> bool {
        let Some(loaded) = prev_pipe.checked_sub(1) else {
            return false;
        };
        loaded != rn && rm != Some(loaded)
    }

    /// Per-op compilation plan of a block (see `Gen::plan`).
    struct Plan {
        kinds: Vec<Kind>,
        /// Static cycles of each native op (for the run-time limit check).
        costs: Vec<u64>,
        /// Pipe state after each native op.
        pipes: Vec<u8>,
        /// Ops charged at run time (maximum in `costs`).
        dynamic: Vec<bool>,
        total: u64,
    }

    impl<'a, 'b> Gen<'a, 'b> {
        // TRLC-LINKS: REQ-SIM-001
        fn new(b: &'a mut FunctionBuilder<'b>, cfg: GenCfg) -> Self {
            let regs = std::array::from_fn(|_| b.declare_var(T32));
            let flags = std::array::from_fn(|_| b.declare_var(T8));
            let fd = [b.declare_var(T32), b.declare_var(T32), b.declare_var(T64)];
            let z = Value::from_u32(0);
            Gen {
                b,
                hsig: cfg.hsig,
                msig: cfg.msig,
                key: cfg.key,
                m0: cfg.timing == Timing::M0,
                cpu: z,
                bus: z,
                env: z,
                regs,
                flags,
                dirty_r: 0,
                dirty_f: 0,
                loaded_r: 0,
                loaded_f: 0,
                acc: 0,
                cnt: 0,
                pipe: 0,
                prev16: None,
                it: None,
                timing: cfg.timing,
                mem_seen: false,
                fd,
                fd_loaded: false,
                hp_memo: Default::default(),
                reg_ver: [0; 16],
                head: None,
                static_total: 0,
                tsig: cfg.tsig,
                cells: cfg.cells,
                it_in: None,
                table: cfg.table,
            }
        }
        // TRLC-LINKS: REQ-SIM-001
        fn c32(&mut self, v: u32) -> Value {
            self.b.ins().iconst(T32, v as i64)
        }
        // TRLC-LINKS: REQ-SIM-001
        fn c64(&mut self, v: u64) -> Value {
            self.b.ins().iconst(T64, v as i64)
        }
        // TRLC-LINKS: REQ-SIM-001
        fn c8(&mut self, v: u8) -> Value {
            self.b.ins().iconst(T8, v as i64)
        }
        // TRLC-LINKS: REQ-SIM-001
        /// Forget cached guest state (it is loaded lazily on first use).
        fn load_state(&mut self) {
            self.fd_loaded = false;
            self.hp_memo.clear();
            self.loaded_r = 0;
            self.loaded_f = 0;
            self.dirty_r = 0;
            self.dirty_f = 0;
        }
        const FOFF: [i32; 4] = [OFF_N, OFF_Z, OFF_C, OFF_V];
        // TRLC-LINKS: REQ-SIM-001
        fn r(&mut self, n: u8, pc: u32) -> Value {
            if n == 15 {
                return self.c32(pc.wrapping_add(4));
            }
            if self.loaded_r & (1 << n) == 0 {
                let v = self.b.ins().load(T32, fl(), self.cpu, off_r(n));
                self.b.def_var(self.regs[n as usize], v);
                self.loaded_r |= 1 << n;
            }
            self.b.use_var(self.regs[n as usize])
        }
        // TRLC-LINKS: REQ-SIM-001
        fn set_r(&mut self, n: u8, v: Value) {
            self.reg_ver[n as usize] += 1;
            self.b.def_var(self.regs[n as usize], v);
            self.dirty_r |= 1 << n;
            self.loaded_r |= 1 << n;
        }
        // TRLC-LINKS: REQ-SIM-001
        fn flag(&mut self, k: usize) -> Value {
            if self.loaded_f & (1 << k) == 0 {
                let v = self.b.ins().load(T8, fl(), self.cpu, Self::FOFF[k]);
                self.b.def_var(self.flags[k], v);
                self.loaded_f |= 1 << k;
            }
            self.b.use_var(self.flags[k])
        }
        // TRLC-LINKS: REQ-SIM-001
        fn set_flag(&mut self, k: usize, v: Value) {
            self.b.def_var(self.flags[k], v);
            self.dirty_f |= 1 << k;
            self.loaded_f |= 1 << k;
        }
        // TRLC-LINKS: REQ-SIM-001
        /// Write back registers, flags and the accumulated counters.
        fn spill(&mut self) {
            self.spill_regs();
            self.spill_count(self.acc, OFF_CYC);
            self.spill_count(self.cnt, OFF_INSTRET);
            self.spill_timing();
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Store the dirty registers and flags.
        fn spill_regs(&mut self) {
            let (dr, df) = (self.dirty_r, self.dirty_f);
            for i in (0..15u8).filter(|i| dr & (1 << i) != 0) {
                let v = self.b.use_var(self.regs[i as usize]);
                self.b.ins().store(fl(), v, self.cpu, off_r(i));
            }
            for k in (0..4).filter(|k| df & (1 << k) != 0) {
                let v = self.b.use_var(self.flags[k]);
                self.b.ins().store(fl(), v, self.cpu, Self::FOFF[k]);
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Add `n` (if any) to the 64-bit counter at `off` of the core.
        fn spill_count(&mut self, n: u64, off: i32) {
            if n != 0 {
                let c = self.b.ins().load(T64, fl(), self.cpu, off);
                let c = self.b.ins().iadd_imm_s(c, n as i64);
                self.b.ins().store(fl(), c, self.cpu, off);
            }
        }

        // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
        /// Store ITSTATE, the polling-detection touch and the timing state (prev16, pipe).
        fn spill_timing(&mut self) {
            if let Some(it) = self.it {
                let v = self.c8(it);
                self.b.ins().store(fl(), v, self.cpu, OFF_IT);
            }
            if self.mem_seen {
                let v = self.c8(1);
                self.b.ins().store(fl(), v, self.cpu, OFF_TOUCH);
            }
            if let Some(p16) = self.prev16 {
                let v = self.c8(p16 as u8);
                self.b.ins().store(fl(), v, self.cpu, OFF_PREV16);
                let p = self.c8(self.pipe);
                self.b.ins().store(fl(), p, self.cpu, OFF_PIPE);
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Spill (with `extra` more cycles), set PC and return `code`.
        fn exit(&mut self, code: u32, pc: u32, extra: u64) {
            self.acc += extra;
            let it = self.it;
            if code == EXIT_INTERP {
                self.it = self.it_in;
            }
            self.spill();
            self.it = it;
            let p = self.c32(pc);
            self.b.ins().store(fl(), p, self.cpu, off_r(15));
            let c = self.c32(code);
            self.b.ins().return_(&[c]);
            self.acc -= extra;
        }
        // TRLC-LINKS: REQ-SIM-001
        /// A taken branch to `target` after `extra` more cycles: to the block start, run the
        /// block again here when the dispatcher would (whole block before the cycle limit, no
        /// attention, no polling detection), else leave with the target as PC.
        fn branch_to(&mut self, target: u32, extra: u64) {
            match self.head {
                Some((head, start)) if start == target => {
                    self.acc += extra;
                    self.spill();
                    self.acc -= extra;
                    let cy = self.b.ins().load(T64, fl(), self.cpu, OFF_CYC);
                    let need = self.b.ins().iadd_imm_s(cy, self.static_total as i64);
                    let lim = self.b.ins().load(T64, fl(), self.env, E_LIM);
                    let fits = self.b.ins().icmp(IntCC::UnsignedLessThan, need, lim);
                    let attn = self.b.ins().load(T8, fl(), self.cpu, OFF_ATTN);
                    let poll = self.b.ins().load(T8, fl(), self.cpu, OFF_POLL_ON);
                    let busy = self.b.ins().bor(attn, poll);
                    let quiet = self.b.ins().icmp_imm_s(IntCC::Equal, busy, 0);
                    let again = self.b.ins().band(fits, quiet);
                    let out = self.b.create_block();
                    self.b.ins().brif(again, head, &[], out, &[]);
                    self.b.switch_to_block(out);
                    let p = self.c32(target);
                    self.b.ins().store(fl(), p, self.cpu, off_r(15));
                    let c = self.c32(EXIT_DONE);
                    self.b.ins().return_(&[c]);
                }
                _ => self.exit_chain(target, extra),
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Leave for `target` after `extra` more cycles, continuing directly in its compiled
        /// block when the dispatcher would run it now (same checks as `Cpu::jit_run`).
        fn exit_chain(&mut self, target: u32, extra: u64) {
            let Some(&cell) = self.cells.get(&target) else {
                self.exit(EXIT_DONE, target, extra);
                return;
            };
            self.acc += extra;
            self.spill();
            self.acc -= extra;
            let p = self.c32(target);
            self.b.ins().store(fl(), p, self.cpu, off_r(15));
            let c = self.c64(cell);
            self.chain_tail(c);
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Continue in the compiled block of chain cell `c` if the dispatcher would run it now,
        /// else return EXIT_DONE (state spilled, PC set).
        fn chain_tail(&mut self, c: Value) {
            let tsig = self.tsig;
            let f = self.b.ins().load(T64, fl(), c, 0);
            let key = self.b.ins().load(T64, fl(), c, 8);
            let st = self.b.ins().load(T64, fl(), c, 16);
            let fnz = self.b.ins().icmp_imm_s(IntCC::NotEqual, f, 0);
            let kok = self.b.ins().icmp_imm_s(IntCC::Equal, key, self.key as i64);
            let cy = self.b.ins().load(T64, fl(), self.cpu, OFF_CYC);
            let need = self.b.ins().iadd(cy, st);
            let lim = self.b.ins().load(T64, fl(), self.env, E_LIM);
            let fits = self.b.ins().icmp(IntCC::UnsignedLessThan, need, lim);
            let attn = self.b.ins().load(T8, fl(), self.cpu, OFF_ATTN);
            let poll = self.b.ins().load(T8, fl(), self.cpu, OFF_POLL_ON);
            let slow = self.b.ins().load(T8, fl(), self.cpu, OFF_SLOW);
            let en = self.b.ins().load(T8, fl(), self.cpu, OFF_JIT_EN);
            let busy = self.b.ins().bor(attn, poll);
            let busy = self.b.ins().bor(busy, slow);
            let quiet = self.b.ins().icmp_imm_s(IntCC::Equal, busy, 0);
            let enok = self.b.ins().icmp_imm_s(IntCC::NotEqual, en, 0);
            let ok = self.b.ins().band(fnz, kok);
            let ok = self.b.ins().band(ok, fits);
            let ok = self.b.ins().band(ok, quiet);
            let ok = self.b.ins().band(ok, enok);
            let go = self.b.create_block();
            let ret = self.b.create_block();
            self.b.ins().brif(ok, go, &[], ret, &[]);
            self.b.switch_to_block(go);
            self.b
                .ins()
                .return_call_indirect(tsig, f, &[self.cpu, self.bus, self.env]);
            self.b.switch_to_block(ret);
            let c = self.c32(EXIT_DONE);
            self.b.ins().return_(&[c]);
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Leave for a computed `tgt` after `extra` more cycles, continuing directly in its
        /// compiled block when the target table knows it.
        fn exit_chain_dyn(&mut self, tgt: Value, extra: Value) {
            self.spill();
            let cy = self.b.ins().load(T64, fl(), self.cpu, OFF_CYC);
            let cy = self.b.ins().iadd(cy, extra);
            self.b.ins().store(fl(), cy, self.cpu, OFF_CYC);
            self.b.ins().store(fl(), tgt, self.cpu, off_r(15));
            let ix = self.b.ins().ushr_imm_s(tgt, 1);
            let ix = self.b.ins().band_imm_s(ix, (TABLE - 1) as i64);
            let ix = self.b.ins().uextend(T64, ix);
            let off = self.b.ins().ishl_imm_s(ix, 4);
            let tab = self.c64(self.table);
            let ent = self.b.ins().iadd(tab, off);
            let epc = self.b.ins().load(T64, fl(), ent, 0);
            let t64 = self.b.ins().uextend(T64, tgt);
            let t64 = self.b.ins().iadd_imm_s(t64, 1);
            let hit = self.b.ins().icmp(IntCC::Equal, epc, t64);
            let look = self.b.create_block();
            let ret = self.b.create_block();
            self.b.ins().brif(hit, look, &[], ret, &[]);
            self.b.switch_to_block(look);
            let c = self.b.ins().load(T64, fl(), ent, 8);
            self.chain_tail(c);
            self.b.switch_to_block(ret);
            let c = self.c32(EXIT_DONE);
            self.b.ins().return_(&[c]);
        }

        // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
        /// Branch cycles (TRM refill) to a computed target: `branch_penalty`.
        fn dyn_penalty(&mut self, target: Value) -> Value {
            if self.m0 {
                self.c64(2)
            } else {
                let b = self.b.ins().ushr_imm_s(target, 1);
                let b = self.b.ins().band_imm_s(b, 1);
                let b = self.b.ins().iadd_imm_s(b, 1);
                self.b.ins().uextend(T64, b)
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// BXWritePC to `v`: an exception return or a switch to ARM state goes to the
        /// interpreter (before anything of the instruction is done).
        fn bx_check(&mut self, o: &BOp, v: Value) {
            let top = self.b.ins().ushr_imm_s(v, 28);
            let excret = self.b.ins().icmp_imm_s(IntCC::Equal, top, 0xF);
            let ipsr = self.b.ins().load(types::I16, fl(), self.cpu, OFF_IPSR);
            let handler = self.b.ins().icmp_imm_s(IntCC::NotEqual, ipsr, 0);
            let er = self.b.ins().band(excret, handler);
            let t = self.b.ins().band_imm_s(v, 1);
            let arm = self.b.ins().icmp_imm_s(IntCC::Equal, t, 0);
            let bad = self.b.ins().bor(er, arm);
            self.exit_if(bad, EXIT_INTERP, o.pc);
        }

        // TRLC-LINKS: REQ-SIM-001
        /// End the block with a branch to `v` (bit 0 cleared) after `base` cycles + refill.
        fn branch_exit(&mut self, o: &BOp, v: Value, base: u64) {
            self.cnt += 1;
            self.prev16 = Some(o.len == 2);
            self.pipe = 0;
            let tgt = self.b.ins().band_imm_s(v, !1i64 & 0xFFFF_FFFF);
            let p = self.dyn_penalty(v);
            let p = self.b.ins().iadd_imm_s(p, base as i64);
            self.exit_chain_dyn(tgt, p);
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Host pointer of [addr, addr+n) in a direct region (fast region or looked up); leaves
        /// to the interpreter when there is none. Marks the access for polling detection.
        fn host_ptr(&mut self, o: &BOp, addr: Value, n: u32) -> Value {
            let (rb, rl, rp) = self.fast_region();
            // inside: (addr - base) + n <= len, in 64 bits (a wrapped offset is huge)
            let off = self.b.ins().isub(addr, rb);
            let off64 = self.b.ins().uextend(T64, off);
            let endv = self.b.ins().iadd_imm_s(off64, n as i64);
            let len64 = self.b.ins().uextend(T64, rl);
            let ok = self
                .b
                .ins()
                .icmp(IntCC::UnsignedLessThanOrEqual, endv, len64);
            let fast = self.b.create_block();
            let slow = self.b.create_block();
            let join = self.b.create_block();
            self.b.append_block_param(join, T64);
            self.b.set_cold_block(slow);
            self.b.ins().brif(ok, fast, &[], slow, &[]);
            self.b.switch_to_block(fast);
            let hp = self.b.ins().iadd(rp, off64);
            self.b.ins().jump(join, &[hp.into()]);
            self.b.switch_to_block(slow);
            let (msig, mf) = self.msig;
            let f = self.c64(mf as u64);
            let a64 = self.b.ins().uextend(T64, addr);
            let n_hi = self.c64((n as u64) << 32);
            let addr_and_n = self.b.ins().bor(a64, n_hi);
            let call = self
                .b
                .ins()
                .call_indirect(msig, f, &[self.cpu, self.bus, addr_and_n]);
            let p = self.b.inst_results(call)[0];
            let null = self.b.ins().icmp_imm_s(IntCC::Equal, p, 0);
            self.bus_exit_if(null, o);
            // the lookup made another region the fast one
            self.reload_fast_region();
            self.b.ins().jump(join, &[p.into()]);
            self.b.switch_to_block(join);
            let hp = self.b.block_params(join)[0];
            // reported at the exits (`spill`), not per access
            self.mem_seen = true;
            hp
        }

        // TRLC-LINKS: REQ-SIM-001
        /// The fast direct region (base, len, host pointer), loaded once per stretch of
        /// native code.
        fn fast_region(&mut self) -> (Value, Value, Value) {
            if !self.fd_loaded {
                self.reload_fast_region();
            }
            (
                self.b.use_var(self.fd[0]),
                self.b.use_var(self.fd[1]),
                self.b.use_var(self.fd[2]),
            )
        }

        // TRLC-LINKS: REQ-SIM-001
        fn reload_fast_region(&mut self) {
            let rb = self.b.ins().load(T32, fl(), self.cpu, E_BASE);
            let rl = self.b.ins().load(T32, fl(), self.cpu, E_LEN);
            let rp = self.b.ins().load(T64, fl(), self.cpu, E_PTR);
            self.b.def_var(self.fd[0], rb);
            self.b.def_var(self.fd[1], rl);
            self.b.def_var(self.fd[2], rp);
            self.fd_loaded = true;
        }

        // TRLC-LINKS: REQ-SIM-001
        /// No direct region for the access (peripheral, wait states, bus error): the
        /// interpreter performs the whole instruction through the bus and compiled code
        /// leaves after it (the next block continues natively; interrupts are recognised at
        /// the same points either way, see `Cpu::step`).
        fn bus_exit_if(&mut self, cond: Value, o: &BOp) {
            if o.it_before & 0xF != 0 {
                self.exit_if(cond, EXIT_INTERP, o.pc);
                return;
            }
            let out = self.b.create_block();
            self.b.set_cold_block(out);
            let cont = self.b.create_block();
            self.b.ins().brif(cond, out, &[], cont, &[]);
            self.b.switch_to_block(out);
            self.spill();
            let f = self.c64(self.key as u64);
            let op = self.c64(o as *const BOp as u64);
            let rem = self.c64(0);
            self.b
                .ins()
                .call_indirect(self.hsig, f, &[self.env, op, rem]);
            let c = self.c32(EXIT_STOP);
            self.b.ins().return_(&[c]);
            self.b.switch_to_block(cont);
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Leave to the interpreter if [addr, addr+n) touches a line holding cached code.
        fn code_line_check(&mut self, o: &BOp, addr: Value, n: u32) {
            let lines = self.b.ins().load(T64, fl(), self.env, E_LINES);
            // an aligned access of up to 4 bytes stays inside one line
            let mut ends = vec![addr];
            if n > 4 {
                ends.push(self.b.ins().iadd_imm_s(addr, n as i64 - 1));
            }
            for a in ends {
                let l = self.b.ins().ushr_imm_s(a, crate::block::LINE_SHIFT as i64);
                let wi = self.b.ins().ushr_imm_s(l, 6);
                let wi = self.b.ins().uextend(T64, wi);
                let wa = self.b.ins().ishl_imm_s(wi, 3);
                let wp = self.b.ins().iadd(lines, wa);
                let word = self.b.ins().load(T64, fl(), wp, 0);
                let bi = self.b.ins().band_imm_s(l, 63);
                let bi = self.b.ins().uextend(T64, bi);
                let bitv = self.b.ins().ushr(word, bi);
                let bitv = self.b.ins().band_imm_s(bitv, 1);
                self.exit_if(bitv, EXIT_INTERP, o.pc);
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Leave with `code` at `pc` when `cond` is true; continue in a new block otherwise.
        fn exit_if(&mut self, cond: Value, code: u32, pc: u32) {
            let out = self.b.create_block();
            self.b.set_cold_block(out);
            let cont = self.b.create_block();
            self.b.ins().brif(cond, out, &[], cont, &[]);
            self.b.switch_to_block(out);
            self.exit(code, pc, 0);
            self.b.switch_to_block(cont);
        }

        // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
        fn penalty(&self, target: u32) -> u64 {
            if self.m0 {
                2
            } else {
                1 + (target & 2 != 0) as u64
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Returns the static cycles of the native code.
        fn body(&mut self, blk: &Block) -> u64 {
            self.entry(blk.start);
            let plan = self.plan(blk);
            self.static_total = plan.total;
            let mut rem = plan.total;
            for (i, o) in blk.ops.iter().enumerate() {
                rem -= plan.costs[i];
                if blk.has_it {
                    self.it = Some(o.it_after);
                    self.it_in = Some(o.it_before);
                }
                let last = i + 1 == blk.ops.len();
                if self.emit_op(o, (&plan, i), (rem, last)) {
                    return plan.total;
                }
            }
            self.exit_chain(blk.end, 0);
            plan.total
        }

        // TRLC-LINKS: REQ-SIM-001
        /// The entry block (cpu, bus, env) and the loop head a branch back to `start`
        /// continues at.
        fn entry(&mut self, start: u32) {
            let entry = self.b.create_block();
            self.b.append_block_params_for_function_params(entry);
            self.b.switch_to_block(entry);
            let p = self.b.block_params(entry).to_vec();
            self.cpu = p[0];
            self.bus = p[1];
            self.env = p[2];
            let head = self.b.create_block();
            self.b.ins().jump(head, &[]);
            self.b.switch_to_block(head);
            self.head = Some((head, start));
            self.load_state();
        }

        // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
        /// How each op is compiled and its static cycles and pipe state.
        fn plan(&self, blk: &Block) -> Plan {
            let kinds: Vec<Kind> = {
                let mut v = Vec::with_capacity(blk.ops.len());
                for o in &blk.ops {
                    v.push(classify(o, self.timing));
                }
                v
            };
            let mut plan = Plan {
                kinds,
                costs: vec![0u64; blk.ops.len()],
                pipes: vec![0u8; blk.ops.len()],
                dynamic: vec![false; blk.ops.len()],
                total: 0,
            };
            // (pipe state, whether it is known at compile time)
            let mut pipe = (0u8, false);
            for (i, o) in blk.ops.iter().enumerate() {
                if plan.kinds[i] == Kind::Helper {
                    pipe = (0, false);
                    continue;
                }
                let (c, np, dynamic) = self.native_cost(o, pipe);
                plan.costs[i] = c;
                plan.pipes[i] = np;
                plan.dynamic[i] = dynamic;
                plan.total += c;
                pipe = (np, true);
            }
            plan
        }

        // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
        /// Static cycles of a native op after pipe state `(pipe, known)`, the pipe state
        /// after it and whether it is charged at run time instead: IT folding depends on
        /// prev16, and loads/stores after a helper or at the block start on a pipe state not
        /// known at compile time (their maximum, the unpipelined cost, is the static cost).
        fn native_cost(&self, o: &BOp, (pipe, known): (u8, bool)) -> (u64, u8, bool) {
            if matches!(o.op, Op::It { .. }) {
                return (o.wait as u64 + 1, 0, true);
            }
            let unknown = !known && !self.m0;
            if unknown && matches!(o.op, Op::Ls { .. }) {
                let (c1, np) = self.cost(o, 0);
                return (c1, np, true);
            }
            let (c, np) = self.cost(o, pipe);
            (c, np, false)
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Compile op `i` of the plan with `rem` static cycles after it; true when it ended
        /// the function.
        fn emit_op(
            &mut self,
            o: &BOp,
            (plan, i): (&Plan, usize),
            (rem, last): (u64, bool),
        ) -> bool {
            if plan.kinds[i] == Kind::Helper {
                self.helper(o, rem);
                if last {
                    // the helper ran the last op: the interpreter has set PC
                    self.spill();
                    let c = self.c32(EXIT_DONE);
                    self.b.ins().return_(&[c]);
                }
                return last;
            }
            let seq = o.pc.wrapping_add(o.len as u32);
            if o.cond != 14 {
                self.conditional(o, seq);
            } else if self.native(o, seq) {
                // block-ending branch emitted its own exits
                return true;
            }
            self.charge(o, (plan, i));
            false
        }

        // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
        /// Account a native op that did not end the block: its cycles (static or at run time),
        /// one instruction and the timing state after it.
        fn charge(&mut self, o: &BOp, (plan, i): (&Plan, usize)) {
            if matches!(o.op, Op::It { .. }) {
                self.it_cost(o);
            } else if plan.dynamic[i] {
                self.dynamic_ls_cost(o);
            } else {
                self.acc += plan.costs[i];
            }
            self.cnt += 1;
            self.prev16 = Some(o.len == 2);
            self.pipe = plan.pipes[i];
        }

        // TRLC-LINKS: REQ-SIM-001
        /// An op under an IT condition: executed natively when the condition passes, else
        /// skipped (both cost the same cycle; see `cond_ok`). A BX that passes ends the
        /// block; compilation continues on the skip path.
        fn conditional(&mut self, o: &BOp, seq: u32) {
            for r in cond_regs(&o.op) {
                if r < 15 {
                    self.r(r, o.pc);
                }
            }
            let t = self.cond(o.cond);
            let ex = self.b.create_block();
            let sk = self.b.create_block();
            self.b.ins().brif(t, ex, &[], sk, &[]);
            self.b.switch_to_block(ex);
            let saved = (
                self.acc,
                self.cnt,
                self.pipe,
                self.prev16,
                self.dirty_r,
                self.dirty_f,
                self.loaded_r,
                self.loaded_f,
            );
            if self.native(o, seq) {
                (
                    self.acc,
                    self.cnt,
                    self.pipe,
                    self.prev16,
                    self.dirty_r,
                    self.dirty_f,
                    self.loaded_r,
                    self.loaded_f,
                ) = saved;
                self.b.switch_to_block(sk);
            } else {
                let join = self.b.create_block();
                self.b.ins().jump(join, &[]);
                self.b.switch_to_block(sk);
                self.b.ins().jump(join, &[]);
                self.b.switch_to_block(join);
            }
        }

        // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
        /// IT: 1 cycle, 0 when it folds onto a preceding 16-bit instruction (exec.rs).
        fn it_cost(&mut self, o: &BOp) {
            let p16 = match self.prev16 {
                Some(false) => None,
                Some(true) => Some(self.c32(1)),
                None => {
                    let v = self.b.ins().load(T8, fl(), self.cpu, OFF_PREV16);
                    Some(self.b.ins().uextend(T32, v))
                }
            };
            let w = o.wait as i64;
            match p16 {
                None => self.acc += 1 + o.wait as u64,
                Some(p) => {
                    let a = self.b.ins().load(T32, fl(), self.cpu, OFF_ACTLR);
                    let d = self.b.ins().ushr_imm_s(a, 2);
                    let d = self.b.ins().band_imm_s(d, 1);
                    let nd = self.b.ins().bxor_imm_s(d, 1);
                    let f = self.b.ins().band(p, nd);
                    let f64v = self.b.ins().uextend(T64, f);
                    let cy = self.b.ins().load(T64, fl(), self.cpu, OFF_CYC);
                    let cy = self.b.ins().iadd_imm_s(cy, w + 1);
                    let cy = self.b.ins().isub(cy, f64v);
                    self.b.ins().store(fl(), cy, self.cpu, OFF_CYC);
                    let fc = self.b.ins().load(T32, fl(), self.cpu, OFF_FOLDCNT);
                    let fc = self.b.ins().iadd(fc, f);
                    let fc = self.b.ins().band_imm_s(fc, 0xFF);
                    self.b.ins().store(fl(), fc, self.cpu, OFF_FOLDCNT);
                }
            }
        }

        // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
        /// Static cycles and the pipe state after a native op (same rules as `exec.rs`).
        fn cost(&self, o: &BOp, prev_pipe: u8) -> (u64, u8) {
            let w = o.wait as u64;
            match o.op {
                Op::Ls { .. } => self.ls_cost(o, prev_pipe),
                Op::Bl { .. } => (w + 1 + self.m0 as u64, 0),
                Op::Mla { .. } => (w + 2, 0),
                Op::Ld2 { .. } => (w + 3, 0),
                // PC loads and their branch cycles are added at the exit
                Op::Lsm { list, .. } => (w + 1 + (list & 0x7FFF).count_ones() as u64, 0),
                // branch cycles (B, CBZ, BX, BLX) are added at the exits (they depend on the
                // outcome)
                _ => (w + 1, 0),
            }
        }

        // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
        /// Static cycles and pipe state after a load/store following pipe state `prev_pipe`
        /// (TRM 3.3.2, the rule of `exec.rs ls_cost`).
        fn ls_cost(&self, o: &BOp, prev_pipe: u8) -> (u64, u8) {
            let Op::Ls { k, rt, rn, am, .. } = o.op else {
                unreachable!()
            };
            let w = o.wait as u64;
            if self.m0 {
                return (w + 2, 0);
            }
            let rm = reg_offset(am);
            let fast = ls_pipelined(prev_pipe, rn, rm);
            if k.is_load() {
                (w + 2 - fast as u64, rt + 1)
            } else {
                (w + 2 - (fast || rm.is_none()) as u64, 0)
            }
        }

        // TRLC-LINKS: REQ-SIM-001, REQ-SIM-010
        /// Charge a load/store whose pipelining depends on the run-time pipe state (TRM 3.3.2,
        /// the rule of `exec.rs ls_cost`).
        fn dynamic_ls_cost(&mut self, o: &BOp) {
            let Op::Ls { k, rn, am, .. } = o.op else {
                unreachable!()
            };
            let rm = reg_offset(am);
            let p = self.b.ins().load(T8, fl(), self.cpu, OFF_PIPE);
            let p = self.b.ins().uextend(T32, p);
            let some = self.b.ins().icmp_imm_s(IntCC::NotEqual, p, 0);
            let pm1 = self.b.ins().iadd_imm_s(p, -1);
            let d1 = self.b.ins().icmp_imm_s(IntCC::Equal, pm1, rn as i64);
            let dep = match rm {
                Some(rm) => {
                    let d2 = self.b.ins().icmp_imm_s(IntCC::Equal, pm1, rm as i64);
                    self.b.ins().bor(d1, d2)
                }
                None => d1,
            };
            let nodep = self.b.ins().bxor_imm_s(dep, 1);
            let pipelined = self.b.ins().band(some, nodep);
            let w = o.wait as i64;
            let slow = w + 1 + (k.is_load() || rm.is_some()) as i64;
            let fv = self.b.ins().iconst(T64, w + 1);
            let sv = self.b.ins().iconst(T64, slow);
            let c = self.b.ins().select(pipelined, fv, sv);
            let cy = self.b.ins().load(T64, fl(), self.cpu, OFF_CYC);
            let cy = self.b.ins().iadd(cy, c);
            self.b.ins().store(fl(), cy, self.cpu, OFF_CYC);
        }

        // TRLC-LINKS: REQ-SIM-001
        fn helper(&mut self, o: &BOp, rem: u64) {
            self.spill();
            self.acc = 0;
            self.cnt = 0;
            self.prev16 = None;
            let f = self.c64(self.key as u64);
            let op = self.c64(o as *const BOp as u64);
            let rem = self.c64(rem);
            let call = self
                .b
                .ins()
                .call_indirect(self.hsig, f, &[self.env, op, rem]);
            let ret = self.b.inst_results(call)[0];
            let out = self.b.create_block();
            let cont = self.b.create_block();
            self.b.ins().brif(ret, out, &[], cont, &[]);
            self.b.switch_to_block(out);
            let c = self.c32(EXIT_STOP);
            self.b.ins().return_(&[c]);
            self.b.switch_to_block(cont);
            self.load_state();
            self.pipe = 0;
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Operand 2 and its carry for data processing.
        fn operand2(&mut self, o: &BOp) -> (Value, Option<Value>) {
            match o.op {
                Op::DpI { imm, c, .. } => {
                    let v = self.c32(imm);
                    let carry = match c {
                        0 => None,
                        1 => Some(self.c8(0)),
                        _ => Some(self.c8(1)),
                    };
                    (v, carry)
                }
                Op::DpR { rm, sh, amt, .. } => {
                    let m = self.r(rm, o.pc);
                    self.shifted(m, sh, amt as i64)
                }
                _ => unreachable!(),
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// `m` shifted by the constant `amt` and the shifter carry (None: unchanged).
        fn shifted(&mut self, m: Value, sh: Shift, amt: i64) -> (Value, Option<Value>) {
            match (sh, amt) {
                (Shift::Lsl, 0) => (m, None),
                (Shift::Lsl, n) => {
                    let c = self.bit8(m, 32 - n);
                    (self.b.ins().ishl_imm_s(m, n), Some(c))
                }
                (Shift::Lsr, 32) => {
                    let c = self.bit8(m, 31);
                    (self.c32(0), Some(c))
                }
                (Shift::Lsr, n) => {
                    let c = self.bit8(m, n - 1);
                    (self.b.ins().ushr_imm_s(m, n), Some(c))
                }
                (Shift::Asr, n) => {
                    let n = n.min(32);
                    let c = self.bit8(m, n - 1);
                    (self.b.ins().sshr_imm_s(m, n.min(31)), Some(c))
                }
                (Shift::Ror, n) => {
                    let v = self.b.ins().rotr_imm_s(m, n);
                    let c = self.bit8(v, 31);
                    (v, Some(c))
                }
                (Shift::Rrx, _) => self.rrx(m),
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Bit `n` of `x` as an 8-bit value.
        fn bit8(&mut self, x: Value, n: i64) -> Value {
            let s = self.b.ins().ushr_imm_s(x, n);
            let s = self.b.ins().band_imm_s(s, 1);
            self.b.ins().ireduce(T8, s)
        }

        // TRLC-LINKS: REQ-SIM-001
        /// RRX: `m` rotated right through the carry flag, and the carry out.
        fn rrx(&mut self, m: Value) -> (Value, Option<Value>) {
            let c = self.bit8(m, 0);
            let cin = self.flag(2);
            let cin = self.b.ins().uextend(T32, cin);
            let hi = self.b.ins().ishl_imm_s(cin, 31);
            let lo = self.b.ins().ushr_imm_s(m, 1);
            (self.b.ins().bor(hi, lo), Some(c))
        }

        // TRLC-LINKS: REQ-SIM-001
        fn set_nz(&mut self, res: Value) {
            let n = self.b.ins().ushr_imm_s(res, 31);
            let n = self.b.ins().ireduce(T8, n);
            self.set_flag(0, n);
            let z = self.b.ins().icmp_imm_s(IntCC::Equal, res, 0);
            self.set_flag(1, z);
        }

        // TRLC-LINKS: REQ-SIM-001
        /// AddWithCarry(a, b, cin): result, carry, overflow.
        fn awc(&mut self, a: Value, b: Value, cin: Value) -> (Value, Value, Value) {
            let a64 = self.b.ins().uextend(T64, a);
            let b64 = self.b.ins().uextend(T64, b);
            let c64 = self.b.ins().uextend(T64, cin);
            let s = self.b.ins().iadd(a64, b64);
            let s = self.b.ins().iadd(s, c64);
            let res = self.b.ins().ireduce(T32, s);
            let c = self.b.ins().ushr_imm_s(s, 32);
            let c = self.b.ins().ireduce(T8, c);
            let x1 = self.b.ins().bxor(a, res);
            let x2 = self.b.ins().bxor(b, res);
            let v = self.b.ins().band(x1, x2);
            let v = self.b.ins().ushr_imm_s(v, 31);
            let v = self.b.ins().ireduce(T8, v);
            (res, c, v)
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Whether condition `cond` (A7.3) passes, from the flags.
        fn cond(&mut self, cond: u8) -> Value {
            let f = [self.flag(0), self.flag(1), self.flag(2), self.flag(3)];
            let one = self.c8(1);
            match cond {
                // EQ/NE, CS/CC, MI/PL, VS/VC: Z, C, N, V or its inverse
                0..=7 => {
                    let x = f[[1, 2, 0, 3][cond as usize >> 1]];
                    if cond & 1 == 0 {
                        x
                    } else {
                        self.b.ins().bxor(x, one)
                    }
                }
                8..=13 => self.cond_compound(cond, f, one),
                _ => one,
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// HI, LS, GE, LT, GT, LE from the flags `[n, z, c, v]` (`one`: the constant 1).
        fn cond_compound(&mut self, cond: u8, [n, z, c, v]: [Value; 4], one: Value) -> Value {
            let not = |g: &mut Self, x: Value| g.b.ins().bxor(x, one);
            match cond {
                8 => {
                    let nz = not(self, z);
                    self.b.ins().band(c, nz)
                }
                9 => {
                    let nc = not(self, c);
                    self.b.ins().bor(nc, z)
                }
                10 => self.b.ins().icmp(IntCC::Equal, n, v),
                11 => self.b.ins().icmp(IntCC::NotEqual, n, v),
                12 => {
                    let e = self.b.ins().icmp(IntCC::Equal, n, v);
                    let nz = not(self, z);
                    self.b.ins().band(e, nz)
                }
                _ => {
                    let ne = self.b.ins().icmp(IntCC::NotEqual, n, v);
                    self.b.ins().bor(z, ne)
                }
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Emit a native op. Returns true if it ended the function (branches).
        fn native(&mut self, o: &BOp, seq: u32) -> bool {
            match o.op {
                Op::DpI { .. } | Op::DpR { .. } => self.dp(o),
                Op::Movw { .. } | Op::Movt { .. } | Op::Adr { .. } => self.mov(o),
                Op::Nop | Op::Hint(_) | Op::It { .. } => {}
                Op::Bfx { .. }
                | Op::Bfi { .. }
                | Op::Ext { .. }
                | Op::Clz { .. }
                | Op::Rev { .. } => self.bits(o),
                Op::Mul { .. }
                | Op::Mla { .. }
                | Op::MulL { .. }
                | Op::Sat { .. }
                | Op::ShR { .. } => self.arith(o),
                Op::Ls { .. } | Op::Ld2 { .. } | Op::Lsm { .. } => return self.mem(o),
                _ => return self.branch(o, seq),
            }
            false
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Data processing with an immediate or immediate-shifted register operand.
        fn dp(&mut self, o: &BOp) {
            let (Op::DpI { op, s, rd, rn, .. } | Op::DpR { op, s, rd, rn, .. }) = o.op else {
                unreachable!()
            };
            let setf = setflags(s, o);
            let (b, sc) = self.operand2(o);
            let a = self.r(rn, o.pc);
            let (res, c, v) = match self.logical(op, a, b) {
                Some(r) => (r, sc, None),
                None => {
                    let (r, c, v) = self.add_sub(op, a, b);
                    (r, Some(c), Some(v))
                }
            };
            if !matches!(op, Dp::Tst | Dp::Teq | Dp::Cmp | Dp::Cmn) {
                self.set_r(rd, res);
            }
            if setf {
                self.set_nzcv(res, c, v);
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// N and Z from `res`, C and V when given.
        fn set_nzcv(&mut self, res: Value, c: Option<Value>, v: Option<Value>) {
            self.set_nz(res);
            if let Some(c) = c {
                self.set_flag(2, c);
            }
            if let Some(v) = v {
                self.set_flag(3, v);
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Result of a logical (or move) op; None for the arithmetic ones.
        fn logical(&mut self, op: Dp, a: Value, b: Value) -> Option<Value> {
            match op {
                Dp::Mov => Some(b),
                Dp::Mvn => Some(self.b.ins().bnot(b)),
                _ => self.bitwise(op, a, b),
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// AND/TST, BIC, ORR, ORN, EOR/TEQ; None for the other ops.
        fn bitwise(&mut self, op: Dp, a: Value, b: Value) -> Option<Value> {
            let v = match op {
                Dp::And | Dp::Tst => self.b.ins().band(a, b),
                Dp::Bic => self.b.ins().band_not(a, b),
                Dp::Orr => self.b.ins().bor(a, b),
                Dp::Orn => self.b.ins().bor_not(a, b),
                Dp::Eor | Dp::Teq => self.b.ins().bxor(a, b),
                _ => return None,
            };
            Some(v)
        }

        // TRLC-LINKS: REQ-SIM-001
        /// ADD/CMN, ADC, SUB/CMP, SBC, RSB through AddWithCarry: result, carry, overflow.
        fn add_sub(&mut self, op: Dp, a: Value, b: Value) -> (Value, Value, Value) {
            let (x, y, cin) = match op {
                Dp::Add | Dp::Cmn => (a, b, self.c8(0)),
                Dp::Adc => (a, b, self.flag(2)),
                Dp::Sub | Dp::Cmp => {
                    let nb = self.b.ins().bnot(b);
                    (a, nb, self.c8(1))
                }
                Dp::Sbc => {
                    let nb = self.b.ins().bnot(b);
                    (a, nb, self.flag(2))
                }
                _ => {
                    let na = self.b.ins().bnot(a);
                    (na, b, self.c8(1))
                }
            };
            self.awc(x, y, cin)
        }

        // TRLC-LINKS: REQ-SIM-001
        /// MOVW, MOVT, ADR.
        fn mov(&mut self, o: &BOp) {
            let (rd, v) = match o.op {
                Op::Movw { rd, imm } => (rd, self.c32(imm as u32)),
                Op::Movt { rd, imm } => {
                    let r = self.r(rd, o.pc);
                    let lo = self.b.ins().band_imm_s(r, 0xFFFF);
                    (rd, self.b.ins().bor_imm_s(lo, ((imm as u32) << 16) as i64))
                }
                Op::Adr { rd, imm } => {
                    let a = ((o.pc.wrapping_add(4)) & !3).wrapping_add(imm as u32);
                    (rd, self.c32(a))
                }
                _ => unreachable!(),
            };
            self.set_r(rd, v);
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Bit field, extend, count leading zeros and byte reversal ops.
        fn bits(&mut self, o: &BOp) {
            let (rd, v) = match o.op {
                Op::Bfx { rd, .. } => (rd, self.bfx(o)),
                Op::Bfi { rd, .. } => (rd, self.bfi(o)),
                Op::Ext { rd, .. } => (rd, self.ext(o)),
                Op::Clz { rd, rm } => {
                    let m = self.r(rm, o.pc);
                    (rd, self.b.ins().clz(m))
                }
                Op::Rev { k, rd, rm } => {
                    let m = self.r(rm, o.pc);
                    (rd, self.rev(k, m))
                }
                _ => unreachable!(),
            };
            self.set_r(rd, v);
        }

        // TRLC-LINKS: REQ-SIM-001
        /// SBFX/UBFX result.
        fn bfx(&mut self, o: &BOp) -> Value {
            let Op::Bfx {
                signed,
                rn,
                lsb,
                width,
                ..
            } = o.op
            else {
                unreachable!()
            };
            let n = self.r(rn, o.pc);
            let sh = (32 - lsb as u32 - width as u32) as i64;
            let t = self.b.ins().ishl_imm_s(n, sh);
            if signed {
                self.b.ins().sshr_imm_s(t, 32 - width as i64)
            } else {
                self.b.ins().ushr_imm_s(t, 32 - width as i64)
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// BFI/BFC result.
        fn bfi(&mut self, o: &BOp) -> Value {
            let Op::Bfi { rd, rn, lsb, msb } = o.op else {
                unreachable!()
            };
            let width = (msb - lsb + 1) as u32;
            let mask = u32::MAX.checked_shr(32 - width).unwrap_or(0) << lsb;
            let d = self.r(rd, o.pc);
            let keep = self.b.ins().band_imm_s(d, (!mask) as i64);
            if rn == 15 {
                return keep;
            }
            let n = self.r(rn, o.pc);
            let n = self.b.ins().ishl_imm_s(n, lsb as i64);
            let n = self.b.ins().band_imm_s(n, mask as i64);
            self.b.ins().bor(keep, n)
        }

        // TRLC-LINKS: REQ-SIM-001
        /// SXTB/UXTB/SXTH/UXTH (with ROR) and their accumulating forms.
        fn ext(&mut self, o: &BOp) -> Value {
            let Op::Ext { k, rn, rm, rot, .. } = o.op else {
                unreachable!()
            };
            let m = self.r(rm, o.pc);
            let x = if rot != 0 {
                self.b.ins().rotr_imm_s(m, rot as i64)
            } else {
                m
            };
            let v = self.extend(k, x);
            if rn == 15 {
                return v;
            }
            let n = self.r(rn, o.pc);
            self.b.ins().iadd(n, v)
        }

        // TRLC-LINKS: REQ-SIM-001
        /// `x` sign- or zero-extended from a byte or halfword.
        fn extend(&mut self, k: crate::decode::ExtK, x: Value) -> Value {
            use crate::decode::ExtK;
            match k {
                ExtK::Sxtb => {
                    let t = self.b.ins().ireduce(T8, x);
                    self.b.ins().sextend(T32, t)
                }
                ExtK::Uxtb => self.b.ins().band_imm_s(x, 0xFF),
                ExtK::Sxth => {
                    let t = self.b.ins().ireduce(types::I16, x);
                    self.b.ins().sextend(T32, t)
                }
                _ => self.b.ins().band_imm_s(x, 0xFFFF),
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// REV, RBIT, REV16, REVSH of `m`.
        fn rev(&mut self, k: crate::decode::RevK, m: Value) -> Value {
            use crate::decode::RevK;
            match k {
                RevK::Rev => self.b.ins().bswap(m),
                RevK::Rbit => self.b.ins().bitrev(m),
                RevK::Rev16 => {
                    let r = self.b.ins().bswap(m);
                    self.b.ins().rotr_imm_s(r, 16)
                }
                RevK::Revsh => {
                    let t = self.b.ins().ireduce(types::I16, m);
                    let t = self.b.ins().bswap(t);
                    self.b.ins().sextend(T32, t)
                }
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Multiplies, saturation and register-controlled shifts.
        fn arith(&mut self, o: &BOp) {
            match o.op {
                Op::Mul { s, rd, rn, rm } => {
                    let a = self.r(rn, o.pc);
                    let b = self.r(rm, o.pc);
                    let v = self.b.ins().imul(a, b);
                    self.set_r(rd, v);
                    if setflags(s, o) {
                        self.set_nz(v);
                    }
                }
                Op::Mla { .. } => self.mla(o),
                Op::MulL { .. } => self.mull(o),
                Op::Sat { .. } => self.sat(o),
                Op::ShR { .. } => self.shr(o),
                _ => unreachable!(),
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// MLA/MLS.
        fn mla(&mut self, o: &BOp) {
            let Op::Mla {
                rd,
                rn,
                rm,
                ra,
                sub,
            } = o.op
            else {
                unreachable!()
            };
            let a = self.r(rn, o.pc);
            let b = self.r(rm, o.pc);
            let p = self.b.ins().imul(a, b);
            let acc = self.r(ra, o.pc);
            let v = if sub {
                self.b.ins().isub(acc, p)
            } else {
                self.b.ins().iadd(acc, p)
            };
            self.set_r(rd, v);
        }

        // TRLC-LINKS: REQ-SIM-001
        /// SSAT/USAT with the optional shift; sets Q when saturating.
        fn sat(&mut self, o: &BOp) {
            let Op::Sat {
                unsigned,
                rd,
                rn,
                sat,
                asr,
                amt,
            } = o.op
            else {
                unreachable!()
            };
            let v = self.r(rn, o.pc);
            let x = match (asr, amt) {
                (_, 0) => v,
                (false, a) => self.b.ins().ishl_imm_s(v, a as i64),
                (true, a) => self.b.ins().sshr_imm_s(v, (a as i64).min(31)),
            };
            let n = sat as u32;
            let (lo, hi): (i64, i64) = if unsigned {
                (0, (1i64 << n) - 1)
            } else {
                (-(1i64 << (n - 1)), (1i64 << (n - 1)) - 1)
            };
            let x64 = self.b.ins().sextend(T64, x);
            let lov = self.c64(lo as u64);
            let hiv = self.c64(hi as u64);
            let c = self.b.ins().smax(x64, lov);
            let c = self.b.ins().smin(c, hiv);
            let sat_hit = self.b.ins().icmp(IntCC::NotEqual, c, x64);
            let q = self.b.ins().load(T8, fl(), self.cpu, OFF_Q);
            let q = self.b.ins().bor(q, sat_hit);
            self.b.ins().store(fl(), q, self.cpu, OFF_Q);
            let r = self.b.ins().ireduce(T32, c);
            self.set_r(rd, r);
        }

        // TRLC-LINKS: REQ-SIM-001
        /// SMULL/UMULL/SMLAL/UMLAL/UMAAL.
        fn mull(&mut self, o: &BOp) {
            use crate::decode::MulL as L;
            let Op::MulL { op, lo, hi, rn, rm } = o.op else {
                unreachable!()
            };
            let n = self.r(rn, o.pc);
            let m = self.r(rm, o.pc);
            let (n64, m64) = if matches!(op, L::Smull | L::Smlal) {
                (self.b.ins().sextend(T64, n), self.b.ins().sextend(T64, m))
            } else {
                (self.b.ins().uextend(T64, n), self.b.ins().uextend(T64, m))
            };
            let p = self.b.ins().imul(n64, m64);
            let res = self.mull_acc(o, p);
            let rl = self.b.ins().ireduce(T32, res);
            let rh = self.b.ins().ushr_imm_s(res, 32);
            let rh = self.b.ins().ireduce(T32, rh);
            self.set_r(lo, rl);
            self.set_r(hi, rh);
        }

        // TRLC-LINKS: REQ-SIM-001
        /// The 64-bit product `p` of a long multiply plus its accumulation (RdHi:RdLo, or
        /// both halves for UMAAL).
        fn mull_acc(&mut self, o: &BOp, p: Value) -> Value {
            use crate::decode::MulL as L;
            let Op::MulL { op, lo, hi, .. } = o.op else {
                unreachable!()
            };
            if matches!(op, L::Smull | L::Umull) {
                return p;
            }
            let l = self.r(lo, o.pc);
            let h = self.r(hi, o.pc);
            let l64 = self.b.ins().uextend(T64, l);
            let h64 = self.b.ins().uextend(T64, h);
            if op == L::Umaal {
                let s1 = self.b.ins().iadd(p, l64);
                return self.b.ins().iadd(s1, h64);
            }
            let h64 = self.b.ins().ishl_imm_s(h64, 32);
            let acc = self.b.ins().bor(h64, l64);
            self.b.ins().iadd(p, acc)
        }

        // TRLC-LINKS: REQ-SIM-001
        /// LSL/LSR/ASR/ROR by a register.
        fn shr(&mut self, o: &BOp) {
            let Op::ShR { s, rd, rn, rm, sh } = o.op else {
                unreachable!()
            };
            let v = self.r(rn, o.pc);
            let m = self.r(rm, o.pc);
            let amt = self.b.ins().band_imm_s(m, 0xFF);
            let a64 = self.b.ins().uextend(T64, amt);
            let c33 = self.c64(33);
            let a33 = self.b.ins().umin(a64, c33);
            let (res, c) = self.shift_by(sh, v, (amt, a33));
            self.set_r(rd, res);
            if setflags(s, o) {
                self.set_nz(res);
                let cin = self.flag(2);
                let zero = self.b.ins().icmp_imm_s(IntCC::Equal, amt, 0);
                let c = self.b.ins().select(zero, cin, c);
                self.set_flag(2, c);
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// (result, carry) of shifting `v` by `amt` (`a33`: 64-bit, clamped to 33) per
        /// `alu::shift_c`.
        fn shift_by(&mut self, sh: Shift, v: Value, (amt, a33): (Value, Value)) -> (Value, Value) {
            match sh {
                Shift::Lsl => {
                    let v64 = self.b.ins().uextend(T64, v);
                    let x = self.b.ins().ishl(v64, a33);
                    let r = self.b.ins().ireduce(T32, x);
                    let c = self.b.ins().ushr_imm_s(x, 32);
                    let c = self.b.ins().band_imm_s(c, 1);
                    (r, self.b.ins().ireduce(T8, c))
                }
                Shift::Lsr | Shift::Asr => self.shift_right(sh, v, a33),
                _ => {
                    let r = self.b.ins().rotr(v, amt);
                    let c = self.b.ins().ushr_imm_s(r, 31);
                    (r, self.b.ins().ireduce(T8, c))
                }
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// LSR/ASR of `v` by `a33` (64-bit, at most 33): the carry is the last bit out.
        fn shift_right(&mut self, sh: Shift, v: Value, a33: Value) -> (Value, Value) {
            let lsr = sh == Shift::Lsr;
            let v64 = if lsr {
                self.b.ins().uextend(T64, v)
            } else {
                self.b.ins().sextend(T64, v)
            };
            let v2 = self.b.ins().ishl_imm_s(v64, 1);
            let x = if lsr {
                self.b.ins().ushr(v2, a33)
            } else {
                self.b.ins().sshr(v2, a33)
            };
            let c = self.b.ins().band_imm_s(x, 1);
            let r = self.b.ins().ushr_imm_s(x, 1);
            (self.b.ins().ireduce(T32, r), self.b.ins().ireduce(T8, c))
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Loads and stores; true when an LDM loading PC ended the function.
        fn mem(&mut self, o: &BOp) -> bool {
            match o.op {
                Op::Ls { .. } => self.ls(o),
                Op::Ld2 { .. } => self.ld2(o),
                _ => return self.lsm(o),
            }
            false
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Address of a load/store with base `rn` and the write-back value, if any.
        fn address(&mut self, o: &BOp, rn: u8, am: Am) -> (Value, Option<Value>) {
            let base = self.r(rn, o.pc);
            match am {
                Am::Off(i) => (self.b.ins().iadd_imm_s(base, i as i64), None),
                Am::Pre(i) => {
                    let a = self.b.ins().iadd_imm_s(base, i as i64);
                    (a, Some(a))
                }
                Am::Post(i) => {
                    let n = self.b.ins().iadd_imm_s(base, i as i64);
                    (base, Some(n))
                }
                Am::Reg(rm, sh) => {
                    let m = self.r(rm, o.pc);
                    let m = self.b.ins().ishl_imm_s(m, sh as i64);
                    (self.b.ins().iadd(base, m), None)
                }
                Am::Lit(i) => {
                    let a = ((o.pc.wrapping_add(4)) & !3).wrapping_add(i as u32);
                    (self.c32(a), None)
                }
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Write the base register back (`(rn, value)`), if the addressing mode does.
        fn write_back(&mut self, wb: Option<(u8, Value)>) {
            if let Some((rn, w)) = wb {
                self.set_r(rn, w);
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// LDRD/STRD through a direct region.
        fn ld2(&mut self, o: &BOp) {
            let Op::Ld2 { load, rn, am, .. } = o.op else {
                unreachable!()
            };
            let (addr, wb) = self.address(o, rn, am);
            let mis = self.b.ins().band_imm_s(addr, 3);
            self.exit_if(mis, EXIT_INTERP, o.pc);
            let hp = self.host_ptr(o, addr, 8);
            let wb = wb.map(|w| (rn, w));
            if load {
                self.ld2_load(o, hp, wb);
            } else {
                self.ld2_store(o, (addr, hp), wb);
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// LDRD from host pointer `hp`.
        fn ld2_load(&mut self, o: &BOp, hp: Value, wb: Option<(u8, Value)>) {
            let Op::Ld2 { rt, rt2, .. } = o.op else {
                unreachable!()
            };
            let a = self.b.ins().load(T32, fl(), hp, 0);
            let b = self.b.ins().load(T32, fl(), hp, 4);
            self.write_back(wb);
            self.set_r(rt, a);
            self.set_r(rt2, b);
        }

        // TRLC-LINKS: REQ-SIM-001
        /// STRD to guest `addr` at host pointer `hp` (code lines go to the interpreter).
        fn ld2_store(&mut self, o: &BOp, (addr, hp): (Value, Value), wb: Option<(u8, Value)>) {
            let Op::Ld2 { rt, rt2, .. } = o.op else {
                unreachable!()
            };
            self.code_line_check(o, addr, 8);
            let a = self.r(rt, o.pc);
            let b = self.r(rt2, o.pc);
            self.b.ins().store(fl(), a, hp, 0);
            self.b.ins().store(fl(), b, hp, 4);
            self.write_back(wb);
        }

        // TRLC-LINKS: REQ-SIM-001
        /// LDM/STM (IA/DB) through a direct region; true when loading PC ended the function.
        fn lsm(&mut self, o: &BOp) -> bool {
            let Op::Lsm {
                load,
                db,
                rn,
                list,
                wback,
            } = o.op
            else {
                unreachable!()
            };
            let n = list.count_ones();
            let base = self.r(rn, o.pc);
            let (start, end) = if db {
                let s = self.b.ins().iadd_imm_s(base, -(4 * n as i64));
                (s, s)
            } else {
                (base, self.b.ins().iadd_imm_s(base, 4 * n as i64))
            };
            let mis = self.b.ins().band_imm_s(start, 3);
            self.exit_if(mis, EXIT_INTERP, o.pc);
            let hp = self.host_ptr(o, start, 4 * n);
            let wb = wback.then_some((rn, end));
            if load {
                return self.lsm_load(o, hp, wb);
            }
            self.lsm_store(o, (start, hp), wb);
            false
        }

        // TRLC-LINKS: REQ-SIM-001
        /// LDM from host pointer `hp`; with PC in the list, ends the block with a branch.
        fn lsm_load(&mut self, o: &BOp, hp: Value, wb: Option<(u8, Value)>) -> bool {
            let Op::Lsm { list, .. } = o.op else {
                unreachable!()
            };
            let vals = self.load_list(hp, list);
            let pc = (list & 0x8000 != 0).then(|| vals.last().unwrap().1);
            if let Some(v) = pc {
                // check the new PC before any register changes
                self.bx_check(o, v);
            }
            self.write_back(wb);
            for &(i, v) in vals.iter().filter(|(i, _)| *i < 15) {
                self.set_r(i, v);
            }
            let Some(v) = pc else {
                return false;
            };
            // 1 + n (the PC word included), M0: one more, plus the refill
            let n = list.count_ones() as u64;
            let base = o.wait as u64 + 1 + n + self.m0 as u64;
            self.branch_exit(o, v, base);
            true
        }

        // TRLC-LINKS: REQ-SIM-001
        /// The words at `hp` for the registers of `list`, in ascending register order.
        fn load_list(&mut self, hp: Value, list: u16) -> Vec<(u8, Value)> {
            let mut vals = Vec::new();
            for i in (0..16u8).filter(|i| list >> i & 1 != 0) {
                let k = vals.len() as i32;
                vals.push((i, self.b.ins().load(T32, fl(), hp, 4 * k)));
            }
            vals
        }

        // TRLC-LINKS: REQ-SIM-001
        /// STM to guest `start` at host pointer `hp` (code lines go to the interpreter).
        fn lsm_store(&mut self, o: &BOp, (start, hp): (Value, Value), wb: Option<(u8, Value)>) {
            let Op::Lsm { list, .. } = o.op else {
                unreachable!()
            };
            self.code_line_check(o, start, 4 * list.count_ones());
            for (k, i) in (0..15u8).filter(|i| list >> i & 1 != 0).enumerate() {
                let v = self.r(i, o.pc);
                self.b.ins().store(fl(), v, hp, 4 * k as i32);
            }
            self.write_back(wb);
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Native load/store through the first direct region; anything else leaves to the
        /// interpreter before the access.
        fn ls(&mut self, o: &BOp) {
            let Op::Ls { k, rt, rn, am, .. } = o.op else {
                unreachable!()
            };
            let (addr, wb) = self.address(o, rn, am);
            let n = ls_size(k);
            let key = self.memo_key(o, n);
            let hp = self.checked_ptr(o, addr, (key, n));
            let wb = wb.map(|w| (rn, w));
            if k.is_load() {
                let v = self.load_value(k, hp);
                self.write_back(wb);
                self.set_r(rt, v);
            } else {
                self.ls_store(o, (addr, hp), wb);
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Key of the checked host pointer of an `n`-byte access at a constant offset from a
        /// base register version (or a literal address).
        fn memo_key(&self, o: &BOp, n: u32) -> Option<(u8, u32, i32, u32)> {
            let Op::Ls { rn, am, .. } = o.op else {
                unreachable!()
            };
            match am {
                Am::Off(i) => Some((rn, self.reg_ver[rn as usize], i, n)),
                Am::Lit(i) => Some((
                    15,
                    0,
                    (((o.pc.wrapping_add(4)) & !3) as i32).wrapping_add(i),
                    n,
                )),
                _ => None,
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Host pointer of an aligned `n`-byte access at `addr` (memoised by `key`); leaves to
        /// the interpreter when misaligned or outside the direct regions.
        fn checked_ptr(
            &mut self,
            o: &BOp,
            addr: Value,
            (key, n): (Option<(u8, u32, i32, u32)>, u32),
        ) -> Value {
            if let Some(hp) = key.and_then(|k| self.hp_memo.get(&k).copied()) {
                return hp;
            }
            if n > 1 {
                let mis = self.b.ins().band_imm_s(addr, (n - 1) as i64);
                self.exit_if(mis, EXIT_INTERP, o.pc);
            }
            let hp = self.host_ptr(o, addr, n);
            if let Some(k) = key {
                self.hp_memo.insert(k, hp);
            }
            hp
        }

        // TRLC-LINKS: REQ-SIM-001
        /// The value a load of kind `k` reads at host pointer `hp`.
        fn load_value(&mut self, k: Lk, hp: Value) -> Value {
            match k {
                Lk::Ldr => self.b.ins().load(T32, fl(), hp, 0),
                Lk::Ldrh => self.b.ins().uload16(T32, fl(), hp, 0),
                Lk::Ldrsh => self.b.ins().sload16(T32, fl(), hp, 0),
                Lk::Ldrb => self.b.ins().uload8(T32, fl(), hp, 0),
                _ => self.b.ins().sload8(T32, fl(), hp, 0),
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// STR/STRH/STRB to guest `addr` at host pointer `hp`; a store into a line holding
        /// cached code goes through the interpreter.
        fn ls_store(&mut self, o: &BOp, (addr, hp): (Value, Value), wb: Option<(u8, Value)>) {
            let Op::Ls { k, rt, .. } = o.op else {
                unreachable!()
            };
            self.code_line_check(o, addr, ls_size(k));
            let v = self.r(rt, o.pc);
            match k {
                Lk::Str => self.b.ins().store(fl(), v, hp, 0),
                Lk::Strh => self.b.ins().istore16(fl(), v, hp, 0),
                _ => self.b.ins().istore8(fl(), v, hp, 0),
            };
            self.write_back(wb);
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Block-ending branches: BX/BLX, B, BL, CBZ/CBNZ.
        fn branch(&mut self, o: &BOp, seq: u32) -> bool {
            match o.op {
                Op::Bx { rm } | Op::Blx { rm } => self.bx(o, rm, seq),
                Op::B { cond, off } => self.b_cond(o, (cond, off), seq),
                Op::Bl { off } => self.bl(o, off, seq),
                Op::Cbz { .. } => self.cbz(o, seq),
                _ => unreachable!("not native: {:?}", o.op),
            }
            true
        }

        // TRLC-LINKS: REQ-SIM-001
        /// BX/BLX to the value of `rm`.
        fn bx(&mut self, o: &BOp, rm: u8, seq: u32) {
            let v = self.r(rm, o.pc);
            if matches!(o.op, Op::Blx { .. }) {
                // BLXWritePC: no exception return; ARM state faults (interpreter)
                let t = self.b.ins().band_imm_s(v, 1);
                let arm = self.b.ins().icmp_imm_s(IntCC::Equal, t, 0);
                self.exit_if(arm, EXIT_INTERP, o.pc);
                let lr = self.c32(seq | 1);
                self.set_r(14, lr);
            } else {
                self.bx_check(o, v);
            }
            self.branch_exit(o, v, 1 + o.wait as u64);
        }

        // TRLC-LINKS: REQ-SIM-001
        /// Timing state after a block-ending branch: one more instruction, pipe 0.
        fn branch_done(&mut self, o: &BOp) {
            self.cnt += 1;
            self.prev16 = Some(o.len == 2);
            self.pipe = 0;
        }

        // TRLC-LINKS: REQ-SIM-001
        /// B (conditional outside IT when `cond` < 14) by `off`.
        fn b_cond(&mut self, o: &BOp, (cond, off): (u8, i32), seq: u32) {
            let target = o.pc.wrapping_add(4).wrapping_add(off as u32);
            self.branch_done(o);
            let base = 1 + o.wait as u64;
            if cond >= 14 {
                let p = self.penalty(target);
                self.branch_to(target, base + p);
            } else {
                let t = self.cond(cond);
                self.two_way(t, target, (seq, base));
            }
        }

        // TRLC-LINKS: REQ-SIM-001
        /// BL by `off`.
        fn bl(&mut self, o: &BOp, off: i32, seq: u32) {
            let target = o.pc.wrapping_add(4).wrapping_add(off as u32);
            let lr = self.c32(seq | 1);
            self.set_r(14, lr);
            self.branch_done(o);
            let base = o.wait as u64 + if self.m0 { 2 } else { 1 };
            let p = self.penalty(target);
            self.branch_to(target, base + p);
        }

        // TRLC-LINKS: REQ-SIM-001
        /// CBZ/CBNZ.
        fn cbz(&mut self, o: &BOp, seq: u32) {
            let Op::Cbz { nz, rn, off } = o.op else {
                unreachable!()
            };
            let target = o.pc.wrapping_add(4).wrapping_add(off as u32);
            self.branch_done(o);
            let base = 1 + o.wait as u64;
            let r = self.r(rn, o.pc);
            let cc = if nz { IntCC::NotEqual } else { IntCC::Equal };
            let t = self.b.ins().icmp_imm_s(cc, r, 0);
            self.two_way(t, target, (seq, base));
        }

        // TRLC-LINKS: REQ-SIM-001
        /// End with a branch to `target` when `t`, else fall through to `seq`; `base`: the
        /// cycles of the branch instruction without the refill.
        fn two_way(&mut self, t: Value, target: u32, (seq, base): (u32, u64)) {
            let tb = self.b.create_block();
            let nb = self.b.create_block();
            self.b.ins().brif(t, tb, &[], nb, &[]);
            self.b.switch_to_block(tb);
            let p = self.penalty(target);
            self.branch_to(target, base + p);
            self.b.switch_to_block(nb);
            self.exit_chain(seq, base);
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Bytes accessed by a load/store of kind `k`.
    fn ls_size(k: Lk) -> u32 {
        match k {
            Lk::Ldr | Lk::Str => 4,
            Lk::Ldrh | Lk::Ldrsh | Lk::Strh => 2,
            _ => 1,
        }
    }
}
