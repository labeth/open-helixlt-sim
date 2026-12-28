// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! The core: architectural state, the run loop, instruction fetch with a predecode cache, and
//! data memory access (alignment, PPB routing, bit-banding, MPU, bus faults).

use std::collections::{BTreeMap, HashSet};

use crate::bus::{Attr, Bus, Kind, ResetRequest, Size};
use crate::config::{Config, Timing, UnimplPolicy};
use crate::decode::{self, Decoded, Isa, Op};
use crate::exc::*;

/// Why `step` returned before using its whole budget (or `Budget` if it did).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum StopReason {
    Budget,
    /// Execution reached an address registered with `add_pc_hook`; the instruction there has
    /// not executed.
    PcHook(u32),
    /// A debugger breakpoint (or a BKPT instruction while `debug_halt_on_bkpt` is set).
    Breakpoint(u32),
    /// A debugger watchpoint hit (address of the access).
    Watchpoint(u32),
    /// One instruction executed in `step_instruction`.
    Stepped,
    /// Unmodelled behaviour with `UnimplPolicy::Stop`.
    Unimplemented,
    /// AIRCR.SYSRESETREQ written: the system should reset (the core keeps running until then).
    ResetRequested,
    Lockup,
    /// The bus asked to end the slice (`Bus::yield_requested`).
    Yield,
    /// A polling loop was detected (`Cpu::set_poll_detect`, `Cpu::poll_loop`).
    Polling,
    /// Halting debug: Debug state entered after the instruction at this address matched a
    /// DWT PC comparator (DFSR tells the event).
    Halted(u32),
}

/// Sleep state after WFI/WFE or sleep-on-exit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Sleep {
    Awake,
    Wfi,
    Wfe,
    OnExit,
}

/// A diagnostic: unmodelled or UNPREDICTABLE behaviour (REQ-SIM-009).
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Diag {
    pub core: String,
    pub cycles: u64,
    pub pc: u32,
    pub addr: Option<u32>,
    pub what: String,
}

/// One trace record (REQ-SIM-040).
#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct TraceRec {
    pub cycles: u64,
    pub pc: u32,
    pub opcode: u32,
    pub len: u8,
    pub disasm: String,
    /// (register number, new value); 16 = xPSR, 17.. = S0.. (17 + n)
    pub changed: Vec<(u8, u32)>,
}

#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Nvic {
    /// Pending, by exception number.
    pub pending: Vec<u32>,
    /// Active, by exception number.
    pub active: Vec<u32>,
    /// Enabled, by IRQ number.
    pub enabled: Vec<u32>,
    /// Input level, by IRQ number.
    pub level: Vec<u32>,
    /// Priority register byte by exception number (only implemented bits kept).
    pub prio: Vec<u8>,
}

// TRLC-LINKS: REQ-SIM-001
#[inline]
pub(crate) fn bit(v: &[u32], n: u32) -> bool {
    v[(n >> 5) as usize] >> (n & 31) & 1 != 0
}
// TRLC-LINKS: REQ-SIM-001
#[inline]
pub(crate) fn setbit(v: &mut [u32], n: u32, b: bool) {
    let w = &mut v[(n >> 5) as usize];
    if b {
        *w |= 1 << (n & 31);
    } else {
        *w &= !(1 << (n & 31));
    }
}

/// System Control Block and friends (B3.2).
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Scb {
    pub vtor: u32,
    pub prigroup: u8,
    pub scr: u32,
    pub ccr: u32,
    /// SHCSR enable bits (16 MEMFAULTENA, 17 BUSFAULTENA, 18 USGFAULTENA).
    pub shcsr_ena: u32,
    pub cfsr: u32,
    pub hfsr: u32,
    pub dfsr: u32,
    pub mmfar: u32,
    pub bfar: u32,
    pub afsr: u32,
    pub cpacr: u32,
    pub actlr: u32,
    pub fpccr: u32,
    pub fpcar: u32,
    pub fpdscr: u32,
    pub demcr: u32,
    pub dhcsr: u32,
    pub dcrdr: u32,
    pub nmi_level: bool,
}

#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Systick {
    /// CSR bits 0..2 (ENABLE, TICKINT, CLKSOURCE).
    pub csr: u32,
    pub countflag: bool,
    pub rvr: u32,
    pub cvr: u32,
    /// Core cycle at which `cvr` was last brought up to date.
    pub last: u64,
}

#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Mpu {
    pub ctrl: u32,
    pub rnr: u32,
    pub rbar: [u32; 16],
    pub rasr: [u32; 16],
}

#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Dwt {
    pub ctrl: u32,
    pub cyccnt: u32,
    pub cyc_last: u64,
    pub cpicnt: u32,
    pub exccnt: u32,
    pub sleepcnt: u32,
    pub lsucnt: u32,
    pub foldcnt: u32,
    /// COMP, MASK, FUNCTION for 4 comparators.
    pub cmp: [[u32; 3]; 4],
}

#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Itm {
    pub ter: u32,
    pub tpr: u32,
    pub tcr: u32,
    pub lar_unlocked: bool,
}

/// The complete architectural and system state of a core: `Cpu::snapshot` returns a clone
/// of it, `Cpu::restore` puts one back.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct State {
    /// R0-R15. R13 is the active stack pointer; R15 is the address of the next instruction.
    pub r: [u32; 16],
    /// The inactive stack pointer (PSP when MSP is active and vice versa).
    pub sp_other: u32,
    /// True when R13 holds PSP.
    pub on_psp: bool,
    pub n: bool,
    pub z: bool,
    pub c: bool,
    pub v: bool,
    pub q: bool,
    pub ge: u8,
    pub ipsr: u16,
    pub t: bool,
    pub it: u8,
    pub primask: bool,
    pub faultmask: bool,
    pub basepri: u8,
    pub npriv: bool,
    pub spsel: bool,
    pub fpca: bool,
    pub s: [u32; 32],
    pub fpscr: u32,
    pub cycles: u64,
    pub event: bool,
    pub sleep: Sleep,
    pub lockup: bool,
    pub monitor: Option<(u32, u8)>,
    pub nvic: Nvic,
    pub scb: Scb,
    pub systick: Systick,
    pub mpu: Mpu,
    pub dwt: Dwt,
    pub itm: Itm,
    /// FP_CTRL, FP_REMAP, FP_COMP0..7.
    pub fpb: [u32; 10],
    /// Timing: destination register + 1 of a preceding pipelinable load (0: none), and
    /// whether the previous instruction was 16-bit (IT folding).
    pub pipe: u8,
    pub prev16: bool,
    pub instret: u64,
}

pub(crate) const HOOK: u8 = 1;

/// Direct region view for compiled code.
#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct FastRegion {
    pub ptr: *mut u8,
    pub base: u32,
    pub len: u32,
}

// SAFETY: as for `DirectRegion`: only dereferenced during the step call that installed it.
unsafe impl Send for FastRegion {}

impl FastRegion {
    /// No fast region (compiled code goes through the interpreter).
    pub(crate) const NONE: FastRegion = FastRegion {
        ptr: std::ptr::null_mut(),
        base: 0,
        len: 0,
    };
}

// TRLC-LINKS: REQ-SIM-001
/// The instruction set a configuration implements.
fn isa_of(cfg: &Config) -> Isa {
    Isa {
        v7: cfg.v7(),
        dsp: cfg.dsp(),
        fpu: cfg.fpu,
    }
}

// TRLC-LINKS: REQ-SIM-001
fn empty_code_cache() -> Box<[Entry; CACHE_SIZE]> {
    vec![EMPTY; CACHE_SIZE]
        .into_boxed_slice()
        .try_into()
        .ok()
        .expect("cache size")
}

/// Special register reads for `Cpu::reg` 16..=22: xPSR, MSP, PSP, PRIMASK, BASEPRI,
/// FAULTMASK, CONTROL.
const SPECIAL_GET: [fn(&Cpu) -> u32; 7] = [
    Cpu::xpsr,
    Cpu::msp,
    Cpu::psp,
    |c| c.st.primask as u32,
    |c| c.st.basepri as u32,
    |c| c.st.faultmask as u32,
    Cpu::control,
];

/// Special register writes for `Cpu::set_reg` 16..=22.
const SPECIAL_SET: [fn(&mut Cpu, u32); 7] = [
    Cpu::set_xpsr_raw,
    Cpu::set_msp_raw,
    Cpu::set_psp_raw,
    |c, v| c.st.primask = v & 1 != 0,
    |c, v| c.st.basepri = (v as u8) & c.prio_mask,
    |c, v| c.st.faultmask = v & 1 != 0,
    Cpu::set_control_raw,
];

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
/// `k` ticks after SysTick reached 0 with reload value `rvr`: the further wraps and the
/// final count.
fn systick_reload_count(k: u64, rvr: u64) -> (u64, u64) {
    if k == 0 || rvr == 0 {
        return (0, 0);
    }
    let p = rvr + 1;
    let rem = k % p;
    (k / p, if rem == 0 { 0 } else { rvr - (rem - 1) })
}

// TRLC-LINKS: REQ-SIM-001
/// The next piece of an unaligned access at `a` with `left` bytes to go: a halfword when
/// aligned and at least two bytes remain, else a byte.
fn unaligned_part(a: u32, left: u32) -> (Size, u32) {
    if a & 1 == 0 && left >= 2 {
        (Size::B16, 2)
    } else {
        (Size::B8, 1)
    }
}

// TRLC-LINKS: REQ-SIM-001
/// A direct region holding [addr, addr+n), writable if `write`.
#[inline(always)]
fn region_fits(r: &crate::bus::DirectRegion, (addr, n): (u32, u32), write: bool) -> bool {
    let off = addr.wrapping_sub(r.base);
    let inside = off < r.len && r.len - off >= n;
    inside && (r.writable || !write)
}

// TRLC-LINKS: REQ-SIM-007
/// The Private Peripheral Bus (SCS, ITM, DWT, FPB).
#[inline(always)]
fn is_ppb(addr: u32) -> bool {
    (0xE000_0000..0xE004_0000).contains(&addr)
}

// TRLC-LINKS: REQ-SIM-001
/// ITAdvance (A7.3.2).
#[inline(always)]
fn it_advance(it: u8) -> u8 {
    if it & 7 == 0 {
        0
    } else {
        (it & 0xE0) | ((it << 1) & 0x1F)
    }
}

/// An unused direct region slot.
const NO_REGION: crate::bus::DirectRegion = crate::bus::DirectRegion {
    base: 0,
    len: 0,
    ptr: std::ptr::null_mut(),
    writable: false,
    wait: 0,
};

impl State {
    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// The register state at power-on (the system registers are then reset by
    /// `Cpu::reset_regs`).
    fn power_on(cfg: &Config) -> State {
        State {
            r: [0; 16],
            sp_other: 0,
            on_psp: false,
            n: false,
            z: false,
            c: false,
            v: false,
            q: false,
            ge: 0,
            ipsr: 0,
            t: true,
            it: 0,
            primask: false,
            faultmask: false,
            basepri: 0,
            npriv: false,
            spsel: false,
            fpca: false,
            s: [0; 32],
            fpscr: 0,
            cycles: 0,
            event: false,
            sleep: Sleep::Awake,
            lockup: false,
            monitor: None,
            nvic: Nvic::new(cfg.nirq),
            scb: Scb::default(),
            systick: Systick::default(),
            mpu: Mpu::default(),
            dwt: Dwt::default(),
            itm: Itm::default(),
            fpb: [0; 10],
            pipe: 0,
            prev16: false,
            instret: 0,
        }
    }
}

impl Nvic {
    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// An NVIC with `nirq` external interrupts, nothing pending or enabled.
    fn new(nirq: u32) -> Nvic {
        let nexc = 16 + nirq;
        let words = nexc.div_ceil(32) as usize;
        let iw = nirq.div_ceil(32).max(1) as usize;
        Nvic {
            pending: vec![0; words],
            active: vec![0; words],
            enabled: vec![0; iw],
            level: vec![0; iw],
            prio: vec![0; nexc as usize],
        }
    }
}

#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Entry {
    pub tag: u32,
    pub op: Op,
    pub len: u8,
    pub flags: u8,
    pub wait: u16,
}

const CACHE_BITS: u32 = 18;
const CACHE_SIZE: usize = 1 << CACHE_BITS;
const EMPTY: Entry = Entry {
    tag: 1,
    op: Op::Undef,
    len: 2,
    flags: 0,
    wait: 0,
};

/// Kinds of fault an instruction can raise (they turn into exceptions in `exc.rs`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) enum Fault {
    Undef,
    Nocp,
    InvState,
    Unaligned,
    DivByZero,
    /// MPU data access violation at an address.
    MemData(u32),
    /// MPU / XN instruction access violation.
    MemInstr,
    /// Precise data bus error at an address.
    BusData(u32),
    /// Instruction fetch bus error.
    BusInstr,
    Bkpt,
    /// Lazy FP state preservation failed (MemManage MLSPERR / BusFault LSPERR).
    LazyFp {
        bus: bool,
    },
    /// The instruction must stop the run loop without completing (debugger / unimpl stop);
    /// PC stays at the instruction.
    Stop,
}

pub type TraceFn = Box<dyn FnMut(&TraceRec) + Send>;

/// A Cortex-M core.
// ENGMODEL-LINKS: IF-ARMV7M-CORE
pub struct Cpu {
    pub st: State,
    pub cfg: Config,
    pub(crate) isa: Isa,
    pub(crate) prio_mask: u8,
    pub(crate) cache: Box<[Entry; CACHE_SIZE]>,
    /// 256-byte lines that hold cached code (for store invalidation).
    pub(crate) code_lines: Vec<u64>,
    pub(crate) blocks: Vec<Option<Box<crate::block::Block>>>,
    pub(crate) line_blocks: std::collections::HashMap<u32, Vec<u32>>,
    pub(crate) code_gen: u32,
    /// Stop/debug points by address: bit set of `debug::H_*`.
    pub(crate) hooks: BTreeMap<u32, u8>,
    /// Executions of counted addresses not yet taken: (address, cycle count before it).
    pub(crate) pc_counted: Vec<(u32, u64)>,
    pub(crate) watch: Vec<(u32, u32, u8)>,
    /// A DWT data comparator is enabled (`debug.rs`).
    pub(crate) dwt_watch: bool,
    pub(crate) skip_hook: Option<u32>,
    pub(crate) attn: bool,
    pub(crate) stop: Option<StopReason>,
    pub(crate) cur: u32,
    pub(crate) next: u32,
    pub(crate) exc_return_req: Option<u32>,
    pub(crate) timer_deadline: u64,
    /// MPU fetch-check memo: (lo, hi, privileged) window known to be executable.
    pub(crate) fetch_ok: (u32, u32, bool),
    /// The same for data: a window known to be readable, and one known to be writable.
    pub(crate) data_ok: [(u32, u32, bool); 2],
    pub diags: Vec<Diag>,
    pub diag_count: u64,
    /// The most recent fault raised by an instruction: (pc, description). For debugging.
    pub last_fault: Option<(u32, String)>,
    /// Predecode cache misses (instruction decodes).
    pub decodes: u64,
    pub(crate) poll: crate::poll::PollState,
    /// Direct memory regions obtained from the bus in this `step` (see `Bus::direct_region`).
    pub(crate) dr: [crate::bus::DirectRegion; 4],
    pub(crate) dr_n: usize,
    /// 4 KiB page for which the bus returned no region (not asked again until reset of `dr`).
    pub(crate) dr_neg: u32,
    /// Direct memory fast path disabled: MPU on, watchpoints or polling detection.
    pub(crate) slow_mem: bool,
    /// The first direct region if it is writable with no wait states (used by compiled code;
    /// `len` 0: none).
    pub(crate) fast_dr: FastRegion,
    /// Set by compiled code on every native memory access (polling detection).
    #[cfg(feature = "jit")]
    pub(crate) jit_touch: u8,
    #[cfg(feature = "jit")]
    pub(crate) jit: Option<Box<crate::jit::Jit>>,
    /// Compile hot blocks to native code (feature `jit`).
    pub jit_enabled: bool,
    /// Drop the JIT module at the end of the step (`flush_code_cache`).
    #[cfg(feature = "jit")]
    pub(crate) jit_retire: bool,
    /// Executions of a block before it is compiled.
    pub jit_threshold: u32,
    /// Execution profile by tier and instruction kind (`set_profile`).
    pub(crate) prof: Option<std::collections::HashMap<String, [u64; 2]>>,
    pub(crate) diag_seen: HashSet<(u32, u32)>,
    pub(crate) trace: Option<TraceFn>,
    /// When set, BKPT halts with `StopReason::Breakpoint` (a debugger is attached).
    pub debug_halt_on_bkpt: bool,
}

impl Cpu {
    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    pub fn new(cfg: Config) -> Self {
        let mut c = Cpu {
            st: State::power_on(&cfg),
            isa: isa_of(&cfg),
            prio_mask: (0xFFu32 << (8 - cfg.prio_bits.min(8))) as u8,
            cfg,
            cache: empty_code_cache(),
            code_lines: vec![0; 1 << (32 - crate::block::LINE_SHIFT - 6)],
            blocks: (0..crate::block::BLOCK_SLOTS).map(|_| None).collect(),
            line_blocks: Default::default(),
            code_gen: 0,
            hooks: BTreeMap::new(),
            pc_counted: Vec::new(),
            watch: Vec::new(),
            dwt_watch: false,
            skip_hook: None,
            attn: true,
            stop: None,
            cur: 0,
            next: 0,
            exc_return_req: None,
            timer_deadline: u64::MAX,
            fetch_ok: (1, 0, false),
            data_ok: [(1, 0, false); 2],
            diags: Vec::new(),
            diag_count: 0,
            last_fault: None,
            decodes: 0,
            poll: Default::default(),
            dr: [NO_REGION; 4],
            dr_n: 0,
            dr_neg: u32::MAX,
            slow_mem: false,
            #[cfg(feature = "jit")]
            jit_touch: 0,
            fast_dr: FastRegion::NONE,
            #[cfg(feature = "jit")]
            jit: None,
            jit_enabled: cfg!(feature = "jit"),
            #[cfg(feature = "jit")]
            jit_retire: false,
            jit_threshold: 16,
            prof: None,
            diag_seen: HashSet::new(),
            trace: None,
            debug_halt_on_bkpt: false,
        };
        c.reset_regs();
        c
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// Reset values of the system registers (B1.5.5 TakeReset, B3.2 tables).
    fn reset_regs(&mut self) {
        let cycles = self.st.cycles;
        self.reset_core_state();
        let nmi = self.st.scb.nmi_level;
        self.reset_system_regs(cycles);
        let s = &mut self.st;
        s.pipe = 0;
        s.prev16 = false;
        if nmi {
            setbit(&mut s.nvic.pending, NMI, true);
        }
        // interrupt lines still asserted pend again
        let lv = s.nvic.level.clone();
        for (i, w) in lv.iter().enumerate() {
            for b in (0..32).filter(|b| w >> b & 1 != 0) {
                setbit(&mut s.nvic.pending, 16 + i as u32 * 32 + b, true);
            }
        }
        self.flush_code_cache();
        self.debug_units_changed();
        self.attn = true;
        self.timer_deadline = u64::MAX;
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// Special registers, sleep and monitor state, and the NVIC pending, active, enable and
    /// priority state.
    fn reset_core_state(&mut self) {
        let s = &mut self.st;
        s.ipsr = 0;
        s.it = 0;
        s.primask = false;
        s.faultmask = false;
        s.basepri = 0;
        s.npriv = false;
        s.spsel = false;
        s.fpca = false;
        s.on_psp = false;
        s.event = false;
        s.sleep = Sleep::Awake;
        s.lockup = false;
        s.monitor = None;
        let nvic = &mut s.nvic;
        for w in nvic
            .pending
            .iter_mut()
            .chain(nvic.active.iter_mut())
            .chain(nvic.enabled.iter_mut())
        {
            *w = 0;
        }
        nvic.prio.fill(0);
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// SCB, SysTick, MPU, DWT, ITM and FPB. DHCSR, DEMCR, the FPB and the DWT comparators are
    /// reset only by a power-on reset (C1.6, C1.8.6, C1.11.2), which `Cpu::new` is.
    fn reset_system_regs(&mut self, cycles: u64) {
        let s = &mut self.st;
        s.scb = Scb {
            vtor: self.cfg.reset_vtor,
            ccr: if self.cfg.v7() { 0x200 } else { 0x208 },
            fpccr: if self.cfg.fpu { 0xC000_0000 } else { 0 },
            nmi_level: s.scb.nmi_level,
            dhcsr: s.scb.dhcsr & !2,
            demcr: s.scb.demcr,
            ..Default::default()
        };
        s.systick = Systick {
            last: cycles,
            ..Default::default()
        };
        s.mpu = Mpu::default();
        s.dwt = Dwt {
            ctrl: (self.cfg.dwt_comps as u32) << 28,
            cyc_last: cycles,
            cmp: s.dwt.cmp,
            ..Default::default()
        };
        s.itm = Itm::default();
        s.fpb[0] =
            (s.fpb[0] & 1) | (self.cfg.fpb_lit as u32) << 8 | (self.cfg.fpb_code as u32) << 4;
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// Power-on / system reset of the core (TakeReset, B1.5.5): reads SP_main and the reset
    /// vector from the vector table at the reset VTOR. Pending IRQ levels are kept.
    pub fn reset<B: Bus>(&mut self, bus: &mut B) {
        self.reset_regs();
        let vt = self.st.scb.vtor & !0x7F;
        let mut a = Attr::new(Kind::Vector, true);
        a.cycle = self.st.cycles;
        let sp = bus.read(vt, Size::B32, a);
        let pc = bus.read(vt + 4, Size::B32, a);
        self.st.r = [0; 16];
        self.st.r[14] = 0xFFFF_FFFF;
        match (sp, pc) {
            (Ok((sp, _)), Ok((pc, _))) => {
                self.st.r[13] = sp & !3;
                self.st.t = pc & 1 != 0;
                self.st.r[15] = pc & !1;
            }
            _ => {
                // Vector read error at reset: Lockup at priority -1 (B1.5.15).
                self.st.r[15] = 0xFFFF_FFFE;
                self.enter_lockup(bus);
            }
        }
        self.st.instret = 0;
    }

    // ------------------------------------------------------------------ public API

    // TRLC-LINKS: REQ-SIM-043
    pub fn name(&self) -> &str {
        &self.cfg.name
    }
    // TRLC-LINKS: REQ-SIM-010
    pub fn cycles(&self) -> u64 {
        self.st.cycles
    }
    // TRLC-LINKS: REQ-SIM-010
    /// Charge extra cycles (e.g. for a high-level-emulated ROM call).
    pub fn add_cycles(&mut self, n: u64) {
        self.st.cycles += n;
    }
    // TRLC-LINKS: REQ-SIM-043
    pub fn pc(&self) -> u32 {
        self.st.r[15]
    }
    // TRLC-LINKS: REQ-SIM-043
    pub fn set_pc(&mut self, v: u32) {
        self.st.r[15] = v & !1;
        self.st.t = v & 1 != 0 || self.st.t;
        self.attn = true;
    }
    // TRLC-LINKS: REQ-SIM-043
    /// Read a core register: 0-15, 16 xPSR, 17 MSP, 18 PSP, 19 PRIMASK, 20 BASEPRI,
    /// 21 FAULTMASK, 22 CONTROL.
    pub fn reg(&self, n: usize) -> u32 {
        match n {
            0..=15 => self.st.r[n],
            16..=22 => SPECIAL_GET[n - 16](self),
            _ => 0,
        }
    }
    // TRLC-LINKS: REQ-SIM-043
    pub fn set_reg(&mut self, n: usize, v: u32) {
        match n {
            0..=12 | 14 => self.st.r[n] = v,
            13 => self.st.r[13] = v & !3,
            15 => self.st.r[15] = v & !1,
            16..=22 => SPECIAL_SET[n - 16](self, v),
            _ => {}
        }
        self.attn = true;
    }

    // TRLC-LINKS: REQ-SIM-043
    /// MSP write (the banked or the current SP).
    fn set_msp_raw(&mut self, v: u32) {
        if self.st.on_psp {
            self.st.sp_other = v & !3
        } else {
            self.st.r[13] = v & !3
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// PSP write (the banked or the current SP).
    fn set_psp_raw(&mut self, v: u32) {
        if self.st.on_psp {
            self.st.r[13] = v & !3
        } else {
            self.st.sp_other = v & !3
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// CONTROL write: nPRIV (Armv7-M), SPSEL, FPCA (with an FPU).
    fn set_control_raw(&mut self, v: u32) {
        self.st.npriv = v & 1 != 0 && self.cfg.v7();
        self.st.spsel = v & 2 != 0;
        self.st.fpca = v & 4 != 0 && self.cfg.fpu;
        self.update_sp_sel();
    }
    // TRLC-LINKS: REQ-SIM-043
    pub fn sreg(&self, n: usize) -> u32 {
        self.st.s[n]
    }
    // TRLC-LINKS: REQ-SIM-043
    pub fn set_sreg(&mut self, n: usize, v: u32) {
        self.st.s[n] = v;
    }
    // TRLC-LINKS: REQ-SIM-043
    pub fn fpscr(&self) -> u32 {
        self.st.fpscr
    }
    // TRLC-LINKS: REQ-SIM-043
    pub fn set_fpscr(&mut self, v: u32) {
        self.st.fpscr = v & 0xF7C0_009F;
    }

    // TRLC-LINKS: REQ-SIM-043
    pub fn msp(&self) -> u32 {
        if self.st.on_psp {
            self.st.sp_other
        } else {
            self.st.r[13]
        }
    }
    // TRLC-LINKS: REQ-SIM-043
    pub fn psp(&self) -> u32 {
        if self.st.on_psp {
            self.st.r[13]
        } else {
            self.st.sp_other
        }
    }
    // TRLC-LINKS: REQ-SIM-043
    pub fn control(&self) -> u32 {
        (self.st.npriv as u32) | ((self.st.spsel as u32) << 1) | ((self.st.fpca as u32) << 2)
    }
    // TRLC-LINKS: REQ-SIM-043
    pub fn apsr(&self) -> u32 {
        let s = &self.st;
        ((s.n as u32) << 31)
            | ((s.z as u32) << 30)
            | ((s.c as u32) << 29)
            | ((s.v as u32) << 28)
            | ((s.q as u32) << 27)
            | ((s.ge as u32) << 16)
    }
    // TRLC-LINKS: REQ-SIM-043
    /// xPSR with EPSR (T, IT/ICI) as stacked on exception entry.
    pub fn xpsr(&self) -> u32 {
        let s = &self.st;
        self.apsr()
            | s.ipsr as u32
            | ((s.t as u32) << 24)
            | (((s.it as u32) & 3) << 25)
            | (((s.it as u32) >> 2) << 10)
    }
    // TRLC-LINKS: REQ-SIM-043
    pub(crate) fn set_apsr_bits(&mut self, v: u32, nzcvq: bool, ge: bool) {
        if nzcvq {
            self.st.n = v >> 31 & 1 != 0;
            self.st.z = v >> 30 & 1 != 0;
            self.st.c = v >> 29 & 1 != 0;
            self.st.v = v >> 28 & 1 != 0;
            self.st.q = v >> 27 & 1 != 0;
        }
        if ge && self.cfg.dsp() {
            self.st.ge = ((v >> 16) & 0xF) as u8;
        }
    }
    // TRLC-LINKS: REQ-SIM-043
    fn set_xpsr_raw(&mut self, v: u32) {
        self.set_apsr_bits(v, true, true);
        self.st.ipsr = (v & 0x1FF) as u16;
        self.st.t = v >> 24 & 1 != 0;
        self.st.it = ((((v >> 10) & 0x3F) << 2) | ((v >> 25) & 3)) as u8;
        self.update_sp_sel();
    }

    /// Set an external interrupt input level (NVIC, B3.4: an interrupt becomes pending while
    /// its input is asserted and it is not active).
    // TRLC-LINKS: REQ-SIM-005
    pub fn set_irq_level(&mut self, irq: u32, high: bool) {
        if irq >= self.cfg.nirq {
            return;
        }
        setbit(&mut self.st.nvic.level, irq, high);
        if high && !bit(&self.st.nvic.active, 16 + irq) {
            self.set_pending(16 + irq);
        }
    }
    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// A pulse on an interrupt input: sets it pending once (also while active).
    pub fn pulse_irq(&mut self, irq: u32) {
        if irq < self.cfg.nirq {
            self.set_pending(16 + irq);
        }
    }
    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// NMI input level (NMI is pended while high).
    pub fn set_nmi_level(&mut self, high: bool) {
        self.st.scb.nmi_level = high;
        if high {
            self.set_pending(NMI);
        }
    }
    /// RXEV: an external event (another core's SEV through CREG). Sets the Event Register.
    // TRLC-LINKS: REQ-SIM-006
    pub fn event_in(&mut self) {
        self.st.event = true;
        self.attn = true;
    }
    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-006
    pub fn sleeping(&self) -> Sleep {
        self.st.sleep
    }
    // TRLC-LINKS: REQ-SIM-001
    pub fn locked_up(&self) -> bool {
        self.st.lockup
    }
    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-006
    /// The core will not execute until an event wakes it: cycles until its next internal
    /// timer event (SysTick), for a board that wants to skip idle time.
    pub fn idle(&self) -> bool {
        self.st.sleep != Sleep::Awake || self.st.lockup
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-006
    /// True when the core sleeps (or is locked up) and nothing already pending would wake it.
    pub fn is_sleeping_idle(&self) -> bool {
        if self.st.lockup {
            return !self.nmi_preempts_lockup();
        }
        match self.st.sleep {
            Sleep::Awake => false,
            Sleep::Wfe => !self.st.event && !self.wfe_wake() && self.deliverable().is_none(),
            Sleep::Wfi | Sleep::OnExit => self.wfi_idle(),
        }
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-006
    /// A WFI (or sleep-on-exit) sleep that nothing pending ends.
    fn wfi_idle(&self) -> bool {
        !self.wfi_wake() && self.deliverable().is_none()
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// NMI can preempt lockup in the HardFault handler (B1.5.15).
    fn nmi_preempts_lockup(&self) -> bool {
        bit(&self.st.nvic.pending, NMI) && self.exec_prio() > -2
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-006
    /// For a sleeping core: the absolute cycle count at which it wakes on its own (`Some(now)`
    /// if a wake-up condition already holds, the next SysTick interrupt otherwise), or None if
    /// only an external interrupt or event can wake it. For a running core: Some(now).
    /// `step` on an idle core returns at this deadline (or the budget) without per-cycle work.
    pub fn wake_deadline(&self) -> Option<u64> {
        if !self.is_sleeping_idle() {
            return Some(self.st.cycles);
        }
        if self.st.lockup {
            return None;
        }
        if self.cfg.has_systick && self.st.systick.csr & 3 == 3 && self.timer_deadline != u64::MAX {
            Some(self.timer_deadline.max(self.st.cycles))
        } else {
            None
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Stop before executing the instruction at `addr`.
    pub fn add_pc_hook(&mut self, addr: u32) {
        self.hook_bits(addr, crate::debug::H_HOOK, true);
    }
    // TRLC-LINKS: REQ-SIM-043
    pub fn remove_pc_hook(&mut self, addr: u32) {
        self.hook_bits(addr, crate::debug::H_HOOK, false);
    }
    // TRLC-LINKS: REQ-SIM-043
    /// Note every execution of the instruction at `addr` (address and cycle count before it,
    /// see `take_pc_counts`) without stopping: an observer that leaves the run unchanged.
    pub fn add_pc_count(&mut self, addr: u32) {
        self.hook_bits(addr, crate::debug::H_COUNT, true);
    }
    // TRLC-LINKS: REQ-SIM-043
    /// The executions of counted addresses since the last call, in order.
    pub fn take_pc_counts(&mut self) -> Vec<(u32, u64)> {
        std::mem::take(&mut self.pc_counted)
    }
    // TRLC-LINKS: REQ-SIM-043
    /// A debugger (software) breakpoint: stops `step` with `StopReason::Breakpoint`.
    pub fn add_breakpoint(&mut self, addr: u32) {
        self.hook_bits(addr, crate::debug::H_SWBP, true);
    }
    // TRLC-LINKS: REQ-SIM-043
    pub fn remove_breakpoint(&mut self, addr: u32) {
        self.hook_bits(addr, crate::debug::H_SWBP, false);
    }
    // TRLC-LINKS: REQ-SIM-043
    pub(crate) fn hook_bits(&mut self, addr: u32, bits: u8, on: bool) {
        let a = addr & !1;
        let old = self.hooks.get(&a).copied().unwrap_or(0);
        let new = if on { old | bits } else { old & !bits };
        if new == old {
            return;
        }
        if new == 0 {
            self.hooks.remove(&a);
        } else {
            self.hooks.insert(a, new);
        }
        self.flush_code_cache();
    }
    // TRLC-LINKS: REQ-SIM-043
    /// Watchpoint on [addr, addr+len): kind 1 write, 2 read, 3 access.
    pub fn add_watchpoint(&mut self, addr: u32, len: u32, kind: u8) {
        self.watch.push((addr, len.max(1), kind));
        self.update_slow_mem();
    }
    // TRLC-LINKS: REQ-SIM-043
    pub fn remove_watchpoint(&mut self, addr: u32, len: u32, kind: u8) {
        self.watch.retain(|w| *w != (addr, len.max(1), kind));
        self.update_slow_mem();
    }
    // TRLC-LINKS: REQ-SIM-040
    pub fn set_trace(&mut self, f: Option<TraceFn>) {
        self.trace = f;
    }
    // TRLC-LINKS: REQ-SIM-001
    /// The board changed memory that may hold cached code (DMA, remap).
    pub fn invalidate_code(&mut self, addr: u32, len: u32) {
        if len > 4096 {
            self.flush_code_cache();
            return;
        }
        self.invalidate_blocks(addr.saturating_sub(2), len.saturating_add(2));
        let start = addr.saturating_sub(2) & !1;
        let end = addr.saturating_add(len);
        let mut a = start;
        while a < end {
            let i = ((a >> 1) as usize) & (CACHE_SIZE - 1);
            if self.cache[i].tag == a {
                self.cache[i] = EMPTY;
            }
            a += 2;
        }
    }
    // TRLC-LINKS: REQ-SIM-001
    pub fn flush_code_cache(&mut self) {
        for e in self.cache.iter_mut() {
            *e = EMPTY;
        }
        for p in self.code_lines.iter_mut() {
            *p = 0;
        }
        for b in self.blocks.iter_mut() {
            *b = None;
        }
        self.line_blocks.clear();
        // Code memory of the JIT is freed only with the whole module: drop it when much of it
        // is unreachable (no block refers to compiled code any more at this point).
        #[cfg(feature = "jit")]
        if let Some(j) = self.jit.as_mut() {
            j.clear_cells();
            // compiled code may be running (a helper flushed): the module goes at the end of
            // the step, nothing is compiled into it meanwhile
            if j.functions() > 20_000 {
                self.jit_retire = true;
            }
        }
        self.code_gen = self.code_gen.wrapping_add(1);
        self.attn = true;
        self.forget_mpu_windows();
    }
    // TRLC-LINKS: REQ-SIM-020
    /// Snapshot of the complete state (the predecode cache is not part of it).
    pub fn snapshot(&self) -> State {
        let mut s = self.st.clone();
        self.sync_counters_into(&mut s);
        s
    }
    // TRLC-LINKS: REQ-SIM-020
    pub fn restore(&mut self, s: &State) {
        self.st = s.clone();
        self.update_slow_mem();
        self.flush_code_cache();
        self.attn = true;
        self.exc_return_req = None;
        self.recompute_timer_deadline();
    }

    // ------------------------------------------------------------------ diagnostics

    // TRLC-LINKS: REQ-SIM-043
    /// Report behaviour that is architecturally UNPREDICTABLE but whose hardware result is
    /// known and modelled (for example the ignored bit 0 of a stacked return address): recorded,
    /// never stops the run.
    pub(crate) fn info(&mut self, pc: u32, addr: Option<u32>, what: String) {
        let key = (pc, addr.unwrap_or(0));
        if self.diag_seen.insert(key) && self.diags.len() < 4096 {
            self.diags.push(Diag {
                core: self.cfg.name.clone(),
                cycles: self.st.cycles,
                pc,
                addr,
                what: format!("info: {what}"),
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-009
    pub(crate) fn diag(&mut self, pc: u32, addr: Option<u32>, what: String) {
        self.diag_count += 1;
        let key = (pc, addr.unwrap_or(0));
        if self.diag_seen.insert(key) && self.diags.len() < 4096 {
            self.diags.push(Diag {
                core: self.cfg.name.clone(),
                cycles: self.st.cycles,
                pc,
                addr,
                what,
            });
        }
        if self.cfg.unimpl_policy == UnimplPolicy::Stop {
            self.stop = Some(StopReason::Unimplemented);
            self.attn = true;
        }
    }

    // ------------------------------------------------------------------ mode helpers

    // TRLC-LINKS: REQ-SIM-001
    #[inline]
    pub(crate) fn handler_mode(&self) -> bool {
        self.st.ipsr != 0
    }
    // TRLC-LINKS: REQ-SIM-001
    #[inline]
    pub(crate) fn privileged(&self) -> bool {
        self.st.ipsr != 0 || !self.st.npriv
    }
    // TRLC-LINKS: REQ-SIM-001
    /// Make R13 hold the stack pointer selected by mode and CONTROL.SPSEL.
    #[inline]
    pub(crate) fn update_sp_sel(&mut self) {
        let want = self.st.ipsr == 0 && self.st.spsel;
        if want != self.st.on_psp {
            std::mem::swap(&mut self.st.r[13], &mut self.st.sp_other);
            self.st.on_psp = want;
        }
    }
    // TRLC-LINKS: REQ-SIM-001
    #[inline]
    pub(crate) fn in_it(&self) -> bool {
        self.st.it & 0xF != 0
    }

    // TRLC-LINKS: REQ-SIM-001
    #[inline]
    pub(crate) fn cond_pass(&self, cond: u8) -> bool {
        // ConditionPassed (A7.3.1): cond<3:1> selects the test, cond<0> inverts it; AL and
        // 1111 always pass
        if cond >= 14 {
            return true;
        }
        let s = &self.st;
        let hi = s.c && !s.z;
        let ge = s.n == s.v;
        let gt = !s.z && ge;
        let tests = [s.z, s.c, s.n, s.v, hi, ge, gt];
        tests[(cond >> 1) as usize] != (cond & 1 != 0)
    }

    // ------------------------------------------------------------------ run loop

    /// Run for up to `budget` cycles. Returns the cycles used (possibly more than `budget` by
    /// the cost of the last instruction or exception entry, or less if stopped; see
    /// `stop_reason`). While sleeping, time still passes.
    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-010
    pub fn step<B: Bus>(&mut self, bus: &mut B, budget: u64) -> u64 {
        let start = self.st.cycles;
        let end = start.saturating_add(budget);
        self.begin_run();
        while self.st.cycles < end {
            if !self.run_round(bus, end) {
                break;
            }
        }
        // regions are valid only within this call
        self.drop_regions();
        #[cfg(feature = "jit")]
        if std::mem::take(&mut self.jit_retire) {
            self.jit = None;
        }
        self.st.cycles - start
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-021
    /// A run starts: leaving Debug state (the debugger resumes the core), no direct regions.
    fn begin_run(&mut self) {
        self.stop = None;
        self.st.scb.dhcsr &= !2;
        self.drop_regions();
        self.dr_neg = u32::MAX;
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-021
    /// One round of the run loop: timers, service, then a stretch of instructions. False to
    /// stop.
    #[inline(always)]
    fn run_round<B: Bus>(&mut self, bus: &mut B, end: u64) -> bool {
        if self.st.cycles >= self.timer_deadline {
            self.update_timers();
        }
        if self.attn && !self.service(bus, end) {
            return false;
        }
        if self.stop.is_some() {
            return false;
        }
        if !self.can_execute(end) {
            return true;
        }
        if self.trace.is_some() {
            self.exec_one(bus, true);
        } else {
            self.run_hot(bus, end);
        }
        self.stop.is_none()
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-021
    /// Awake, not locked up and within the budget; and nothing to service: exception entry
    /// (in `service`) takes cycles, so a timer that fell due meanwhile is brought up to date
    /// and prioritised before the next instruction (B1.5.4).
    #[inline(always)]
    fn can_execute(&self, end: u64) -> bool {
        let running = self.st.sleep == Sleep::Awake && !self.st.lockup;
        let due = self.st.cycles >= end || self.st.cycles >= self.timer_deadline;
        running && !due && !self.attn
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-021
    /// Hot loop: nothing to service until a timer is due or state changes. MPU fetch checks
    /// are per instruction: then the instruction path.
    #[inline(always)]
    fn run_hot<B: Bus>(&mut self, bus: &mut B, end: u64) {
        let lim = end.min(self.timer_deadline);
        if self.st.mpu.ctrl & 1 != 0 {
            self.run_instructions(bus, lim);
        } else {
            self.run_blocks(bus, lim);
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-021
    #[inline(always)]
    fn run_instructions<B: Bus>(&mut self, bus: &mut B, lim: u64) {
        loop {
            self.exec_one(bus, false);
            if self.hot_done(lim) {
                break;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-021
    #[inline(always)]
    fn run_blocks<B: Bus>(&mut self, bus: &mut B, lim: u64) {
        loop {
            self.exec_block(bus, lim);
            if self.hot_done(lim) {
                break;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    #[inline(always)]
    fn hot_done(&self, lim: u64) -> bool {
        self.attn || self.stop.is_some() || self.st.cycles >= lim
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-021
    /// Execute exactly one instruction (or take one pending exception). For debuggers.
    pub fn step_instruction<B: Bus>(&mut self, bus: &mut B) -> StopReason {
        self.begin_run();
        if self.st.cycles >= self.timer_deadline {
            self.update_timers();
        }
        let ipsr0 = self.st.ipsr;
        let pc0 = self.st.r[15];
        if self.attn && !self.service(bus, self.st.cycles + 1) {
            self.drop_regions();
            return self.stop.unwrap_or(StopReason::Stepped);
        }
        // Taking an exception counts as the step (the debugger then sees the handler).
        let took = self.st.ipsr != ipsr0 || self.st.r[15] != pc0;
        if !took && self.can_step() {
            self.skip_hook = Some(self.st.r[15]);
            let tr = self.trace.is_some();
            self.exec_one(bus, tr);
        }
        self.drop_regions();
        self.stop.take().unwrap_or(StopReason::Stepped)
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-021
    /// Not stopped, awake and not locked up.
    fn can_step(&self) -> bool {
        self.stop.is_none() && self.st.sleep == Sleep::Awake && !self.st.lockup
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-021
    pub fn stop_reason(&self) -> StopReason {
        self.stop.unwrap_or(StopReason::Budget)
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// Handle everything that is not plain instruction execution: pending exceptions,
    /// sleep and wake-up, lockup, invalid state. Returns false to stop the run loop.
    fn service<B: Bus>(&mut self, bus: &mut B, end: u64) -> bool {
        self.attn = false;
        if self.st.lockup && !self.service_lockup(bus, end) {
            return true;
        }
        if !self.st.t && self.st.sleep == Sleep::Awake {
            // Executing with EPSR.T == 0: INVSTATE UsageFault (B1.5.14).
            self.raise_fault(bus, Fault::InvState);
        }
        if !self.take_exception(bus) && self.st.sleep != Sleep::Awake {
            self.service_sleep(bus, end);
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// Takes the highest priority deliverable exception (waking the core); false if none.
    fn take_exception<B: Bus>(&mut self, bus: &mut B) -> bool {
        let Some(exc) = self.deliverable() else {
            return false;
        };
        if self.st.sleep != Sleep::Awake {
            self.wake(bus);
        }
        self.exception_entry(bus, exc);
        self.attn = true;
        true
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// Locked up: NMI can preempt lockup in the HardFault handler (B1.5.15), otherwise time
    /// passes. False when the core stays locked up.
    fn service_lockup<B: Bus>(&mut self, bus: &mut B, end: u64) -> bool {
        if self.nmi_preempts_lockup() {
            self.st.lockup = false;
            {
                self.drop_regions();
                &mut *bus
            }
            .lockup(false);
            return true;
        }
        self.idle_until(end);
        self.attn = true;
        false
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-006
    /// Asleep without a deliverable exception: wake on an event (WFE) or a wake-up condition,
    /// or let time pass.
    fn service_sleep<B: Bus>(&mut self, bus: &mut B, end: u64) {
        let wake = match self.st.sleep {
            Sleep::Wfe => self.st.event || self.wfe_wake(),
            _ => self.wfi_wake(),
        };
        if !wake {
            self.idle_until(end);
        } else {
            if self.st.sleep == Sleep::Wfe {
                self.st.event = false;
            }
            self.wake(bus);
        }
        self.attn = true;
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-006
    /// The core wakes up; the bus is told.
    fn wake<B: Bus>(&mut self, bus: &mut B) {
        self.st.sleep = Sleep::Awake;
        {
            self.drop_regions();
            &mut *bus
        }
        .sleep(None);
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-006
    fn idle_until(&mut self, end: u64) {
        let target = end.min(self.timer_deadline).max(self.st.cycles);
        if self.st.sleep != Sleep::Awake {
            self.st.dwt.sleepcnt = self
                .st
                .dwt
                .sleepcnt
                .wrapping_add((target - self.st.cycles) as u32)
                & 0xFF;
        }
        self.st.cycles = if target == self.st.cycles {
            end
        } else {
            target
        };
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    pub(crate) fn enter_lockup<B: Bus>(&mut self, bus: &mut B) {
        if !self.st.lockup {
            self.st.lockup = true;
            {
                self.drop_regions();
                &mut *bus
            }
            .lockup(true);
        }
        self.stop = Some(StopReason::Lockup);
        self.attn = true;
        self.attn = true;
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Fetch and decode the instruction at `pc` (cached when the bus says the code is stable).
    #[inline(always)]
    fn fetch_decode<B: Bus>(&mut self, bus: &mut B, pc: u32) -> Result<Entry, Fault> {
        let i = ((pc >> 1) as usize) & (CACHE_SIZE - 1);
        let e = self.cache[i];
        if e.tag == pc {
            return Ok(e);
        }
        self.fetch_slow(bus, pc, i)
    }

    // TRLC-LINKS: REQ-SIM-001
    #[inline(never)]
    fn fetch_slow<B: Bus>(&mut self, bus: &mut B, pc: u32, i: usize) -> Result<Entry, Fault> {
        self.decodes += 1;
        let (h1, h2, wait) = self.fetch_halfwords(bus, pc)?;
        let len32 = decode::is_32bit(h1);
        let d: Decoded = decode::decode(self.isa, h1, h2);
        if d.unpredictable {
            self.report_unpredictable(pc, (h1, h2), &d);
        }
        let hook = !self.hooks.is_empty() && self.hooks.contains_key(&pc);
        let e = Entry {
            tag: pc,
            op: d.op,
            len: d.len,
            flags: if hook { HOOK } else { 0 },
            wait: wait.min(0xFFFF) as u16,
        };
        let stable = bus.code_stable(pc) && (!len32 || bus.code_stable(pc.wrapping_add(2)));
        if stable {
            self.cache_entry(i, e);
        }
        Ok(e)
    }

    // TRLC-LINKS: REQ-SIM-009
    fn report_unpredictable(&mut self, pc: u32, (h1, h2): (u16, u16), d: &Decoded) {
        let enc = if decode::is_32bit(h1) {
            ((h1 as u32) << 16) | h2 as u32
        } else {
            h1 as u32
        };
        self.diag(
            pc,
            None,
            format!("UNPREDICTABLE encoding {enc:#x}: executed as {:?}", d.op),
        );
    }

    // TRLC-LINKS: REQ-SIM-001
    /// The instruction's halfwords (the second 0 for a 16-bit instruction) and the fetch wait
    /// states. Execute-never regions of the default memory map fault (B3.1, Table B3-1).
    fn fetch_halfwords<B: Bus>(&mut self, bus: &mut B, pc: u32) -> Result<(u16, u16, u32), Fault> {
        if default_xn(pc) {
            return Err(Fault::MemInstr);
        }
        let priv_ = self.privileged();
        let (h1, w1) = {
            self.drop_regions();
            &mut *bus
        }
        .fetch16(pc, priv_)
        .map_err(|_| Fault::BusInstr)?;
        if !decode::is_32bit(h1) {
            return Ok((h1, 0, w1));
        }
        if default_xn(pc.wrapping_add(2)) {
            return Err(Fault::MemInstr);
        }
        let (h2, w2) = bus
            .fetch16(pc.wrapping_add(2), priv_)
            .map_err(|_| Fault::BusInstr)?;
        Ok((h1, h2, w1 + w2))
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Caches the decoded instruction and marks its code lines.
    fn cache_entry(&mut self, i: usize, e: Entry) {
        self.cache[i] = e;
        for a in [e.tag, e.tag.wrapping_add(e.len as u32 - 1)] {
            let l = (a >> crate::block::LINE_SHIFT) as usize;
            self.code_lines[l >> 6] |= 1 << (l & 63);
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    #[inline(always)]
    fn exec_one<B: Bus>(&mut self, bus: &mut B, tracing: bool) {
        let pc = self.st.r[15];
        let Some(e) = self.fetch_checked(bus, pc) else {
            return;
        };
        if e.flags & HOOK != 0 && self.hook_at(bus, pc) {
            return;
        }
        if self.skip_hook.is_some() {
            self.skip_hook = None;
        }
        let it = self.st.it;
        self.cur = pc;
        self.next = pc.wrapping_add(e.len as u32);
        self.st.r[15] = pc.wrapping_add(4);
        self.st.cycles += e.wait as u64;
        let before = tracing.then(|| self.snapshot_regs());
        let ok = if it & 0xF == 0 || self.cond_pass(it >> 4) {
            self.execute(bus, e.op)
        } else {
            self.st.cycles += 1;
            self.st.pipe = 0;
            Ok(())
        };
        self.retire(bus, (pc, &e, it), ok);
        if let Some(b) = before {
            self.emit_trace(pc, &e, b);
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Fetch with the MPU check; a fault is raised (None).
    #[inline(always)]
    fn fetch_checked<B: Bus>(&mut self, bus: &mut B, pc: u32) -> Option<Entry> {
        if self.st.mpu.ctrl & 1 != 0 && !self.mpu_fetch_ok(pc) {
            self.raise_fault(bus, Fault::MemInstr);
            return None;
        }
        match self.fetch_decode(bus, pc) {
            Ok(e) => Some(e),
            Err(f) => {
                self.raise_fault(bus, f);
                None
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-010
    /// The instruction at `pc` completed (`ok`): IT state advance (A7.3.2), next PC, an
    /// exception return it requested; or it faulted.
    #[inline(always)]
    fn retire<B: Bus>(
        &mut self,
        bus: &mut B,
        (pc, e, it): (u32, &Entry, u8),
        ok: Result<(), Fault>,
    ) {
        match ok {
            Ok(()) => {
                if it & 0xF != 0 {
                    self.st.it = it_advance(it);
                }
                self.st.r[15] = self.next;
                self.st.prev16 = e.len == 2;
                self.st.instret += 1;
                if let Some(v) = self.exc_return_req.take() {
                    self.exception_return(bus, v);
                }
            }
            Err(Fault::Stop) => {
                self.st.r[15] = pc;
            }
            Err(f) => {
                self.st.r[15] = pc;
                self.raise_fault(bus, f);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-040
    fn snapshot_regs(&self) -> Vec<u32> {
        let mut v: Vec<u32> = self.st.r.to_vec();
        v.push(self.xpsr());
        v.extend_from_slice(&self.st.s);
        v
    }

    // TRLC-LINKS: REQ-SIM-040
    fn emit_trace(&mut self, pc: u32, e: &Entry, before: Vec<u32>) {
        let after = self.snapshot_regs();
        let mut changed = vec![];
        for (i, (a, b)) in before.iter().zip(after.iter()).enumerate() {
            if a != b && i != 15 {
                changed.push((i as u8, *b));
            }
        }
        let rec = TraceRec {
            cycles: self.st.cycles,
            pc,
            opcode: 0,
            len: e.len,
            disasm: crate::disasm::disasm(&e.op, pc),
            changed,
        };
        if let Some(t) = self.trace.as_mut() {
            t(&rec);
        }
    }

    // ------------------------------------------------------------------ timers

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Bring SysTick and DWT up to date with the cycle counter, pend SysTick if it wrapped.
    pub(crate) fn update_timers(&mut self) {
        self.systick_advance();
        self.recompute_timer_deadline();
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub(crate) fn systick_ticks_between(&self, from: u64, to: u64) -> u64 {
        if self.st.systick.csr & 4 != 0 {
            to - from
        } else if self.cfg.systick_ext_div != 0 {
            let d = self.cfg.systick_ext_div as u64;
            to / d - from / d
        } else {
            0
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// SysTick: SYST_CVR counts down each tick; on the tick that reaches 0 COUNTFLAG is set
    /// and SysTick is pended (TICKINT); the tick after 0 reloads SYST_RVR (B3.3).
    pub(crate) fn systick_advance(&mut self) {
        let now = self.st.cycles;
        let last = self.st.systick.last;
        self.st.systick.last = now;
        let counting = self.cfg.has_systick && self.st.systick.csr & 1 != 0;
        if !counting || now <= last {
            return;
        }
        let k = self.systick_ticks_between(last, now);
        if k == 0 {
            return;
        }
        let events = self.systick_count(k);
        if events > 0 {
            self.st.systick.countflag = true;
            if self.st.systick.csr & 2 != 0 {
                self.set_pending(SYSTICK);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Counts `k` ticks down from SYST_CVR (reloading from SYST_RVR); the number of times it
    /// reached 0.
    fn systick_count(&mut self, mut k: u64) -> u64 {
        let rvr = self.st.systick.rvr as u64;
        let cvr = self.st.systick.cvr as u64;
        let mut events = 0u64;
        if cvr > 0 {
            if k < cvr {
                self.st.systick.cvr = (cvr - k) as u32;
                return 0;
            }
            k -= cvr;
            events += 1;
        }
        let (wraps, cvr) = systick_reload_count(k, rvr);
        self.st.systick.cvr = cvr as u32;
        events + wraps
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub(crate) fn recompute_timer_deadline(&mut self) {
        // Only an interrupting wrap needs a deadline: CVR/COUNTFLAG are brought up to date
        // lazily when read.
        let interrupting = self.cfg.has_systick && self.st.systick.csr & 3 == 3;
        self.timer_deadline = if interrupting {
            self.systick_deadline()
        } else {
            u64::MAX
        };
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// The cycle at which SysTick next wraps.
    fn systick_deadline(&self) -> u64 {
        let st = &self.st.systick;
        let ticks = if st.cvr > 0 {
            st.cvr as u64
        } else if st.rvr > 0 {
            st.rvr as u64 + 1
        } else {
            return u64::MAX;
        };
        if st.csr & 4 != 0 {
            st.last + ticks
        } else if self.cfg.systick_ext_div != 0 {
            let d = self.cfg.systick_ext_div as u64;
            (st.last / d + ticks) * d
        } else {
            u64::MAX
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub(crate) fn dwt_cyccnt(&self) -> u32 {
        let d = &self.st.dwt;
        if d.ctrl & 1 != 0 && self.st.scb.demcr & (1 << 24) != 0 {
            d.cyccnt.wrapping_add((self.st.cycles - d.cyc_last) as u32)
        } else {
            d.cyccnt
        }
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub(crate) fn dwt_sync(&mut self) {
        let v = self.dwt_cyccnt();
        self.st.dwt.cyccnt = v;
        self.st.dwt.cyc_last = self.st.cycles;
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn sync_counters_into(&self, s: &mut State) {
        s.dwt.cyccnt = self.dwt_cyccnt();
        s.dwt.cyc_last = self.st.cycles;
    }

    // ------------------------------------------------------------------ memory

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-005
    /// MPU memo for instruction fetches.
    fn mpu_fetch_ok(&mut self, pc: u32) -> bool {
        let p = self.privileged();
        let (lo, hi, mp) = self.fetch_ok;
        if pc >= lo && pc.wrapping_add(3) <= hi && mp == p {
            return true;
        }
        match self.mpu_lookup(pc, (false, true), p) {
            Ok(Some((lo, hi))) => {
                self.fetch_ok = (lo, hi, p);
                true
            }
            Ok(None) => true,
            Err(()) => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Core of every data read (MemU/MemA after the caller's alignment check).
    #[inline(always)]
    pub(crate) fn read<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size): (u32, Size),
        privileged: bool,
    ) -> Result<u32, Fault> {
        if !self.slow_mem {
            if let Some(v) = self.dr_read((addr, size)) {
                return Ok(v);
            }
        }
        self.read_k(bus, (addr, size), (privileged, Kind::Data, false))
    }

    // TRLC-LINKS: REQ-SIM-001
    /// A read through a known direct region (no bus call).
    #[inline(always)]
    fn dr_read(&mut self, (addr, size): (u32, Size)) -> Option<u32> {
        let n = size.bytes();
        let r = self.dr[..self.dr_n].iter().find(|r| {
            let off = addr.wrapping_sub(r.base);
            off < r.len && r.len - off >= n
        })?;
        self.st.cycles += r.wait as u64;
        // SAFETY: off + n <= len: inside the region.
        let p = unsafe { r.ptr.add(addr.wrapping_sub(r.base) as usize) };
        // SAFETY: [addr, addr+n) lies in a region valid under the `DirectRegion` contract
        // (obtained in this step, no other bus call since).
        Some(unsafe { host_read(p, size) })
    }

    // TRLC-LINKS: REQ-SIM-001
    #[inline(never)]
    pub(crate) fn read_k<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size): (u32, Size),
        (privileged, kind, exclusive): (bool, Kind, bool),
    ) -> Result<u32, Fault> {
        let r = self.read_k_inner(bus, (addr, size), (privileged, kind, exclusive));
        if let (true, Ok(v)) = (self.dwt_watch, r) {
            self.dwt_access((addr, size, v), false, kind);
        }
        r
    }

    // TRLC-LINKS: REQ-SIM-001
    #[inline(always)]
    fn read_k_inner<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size): (u32, Size),
        (privileged, kind, exclusive): (bool, Kind, bool),
    ) -> Result<u32, Fault> {
        if self.mem_fast(kind, exclusive) {
            if let Some(v) = self.dr_access_read(bus, (addr, size)) {
                return Ok(v);
            }
        }
        if !self.watch.is_empty() {
            self.check_watch(addr, size, false);
        }
        if let Some(r) = self.read_special(bus, (addr, size), (privileged, kind)) {
            return r;
        }
        let attr = Attr {
            kind,
            privileged,
            exclusive,
            bitband: false,
            cycle: self.st.cycles,
            pc: self.cur,
        };
        self.bus_read(bus, (addr, size), attr)
    }

    // TRLC-LINKS: REQ-SIM-001
    /// A read of a direct region (asking the bus for it on a miss).
    #[inline(always)]
    fn dr_access_read<B: Bus>(&mut self, bus: &mut B, (addr, size): (u32, Size)) -> Option<u32> {
        let p = self.dr_ptr(bus, (addr, size.bytes()), false)?;
        if self.poll.on {
            self.poll_spoil();
        }
        // SAFETY: `dr_ptr` checked that [addr, addr+n) lies in a region valid under the
        // `DirectRegion` contract (obtained in this step, no bus call since).
        Some(unsafe { host_read(p, size) })
    }

    // TRLC-LINKS: REQ-SIM-001
    /// The PPB, an MPU fault, or a bit-band alias read; None for a plain bus read. Vector
    /// fetches bypass the PPB and the MPU.
    fn read_special<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size): (u32, Size),
        (privileged, kind): (bool, Kind),
    ) -> Option<Result<u32, Fault>> {
        let vector = kind == Kind::Vector;
        if is_ppb(addr) && !vector {
            return Some(self.ppb_read_spoiling(bus, (addr, size), privileged));
        }
        let mpu = self.st.mpu.ctrl & 1 != 0 && !vector;
        if mpu && self.mpu_denies(addr, false, privileged) {
            return Some(Err(Fault::MemData(addr)));
        }
        if self.is_bitband_alias(addr) {
            return Some(self.bitband_read(bus, (addr, size), privileged));
        }
        None
    }

    // TRLC-LINKS: REQ-SIM-007
    /// A PPB read; a polling loop reading the PPB is not a plain memory poll.
    fn ppb_read_spoiling<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size): (u32, Size),
        privileged: bool,
    ) -> Result<u32, Fault> {
        if self.poll.on {
            self.poll_spoil();
        }
        self.ppb_read(bus, (addr, size), privileged)
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-005
    /// With the MPU on: a write it forbids faults; else whether the region is strongly
    /// ordered.
    fn mpu_write_check(&mut self, addr: u32, privileged: bool) -> Result<bool, Fault> {
        if self.st.mpu.ctrl & 1 == 0 {
            return Ok(false);
        }
        if self.mpu_denies(addr, true, privileged) {
            return Err(Fault::MemData(addr));
        }
        Ok(self.mpu_region_so(addr))
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-005
    /// The MPU forbids a data access.
    fn mpu_denies(&mut self, addr: u32, write: bool, privileged: bool) -> bool {
        let (lo, hi, p) = self.data_ok[usize::from(write)];
        if addr >= lo && addr <= hi && p == privileged {
            return false;
        }
        match self.mpu_lookup(addr, (write, false), privileged) {
            Ok(Some((lo, hi))) => {
                self.data_ok[usize::from(write)] = (lo, hi, privileged);
                false
            }
            Ok(None) => false,
            Err(()) => true,
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// A bit-band alias address (with bit-banding configured).
    fn is_bitband_alias(&self, addr: u32) -> bool {
        self.cfg.bitband && matches!(addr >> 25, 0x11 | 0x21)
    }

    // TRLC-LINKS: REQ-SIM-001
    /// A read through the bus: polling observation, wait states, a yield request; a bus
    /// error faults unless ignored.
    fn bus_read<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size): (u32, Size),
        attr: Attr,
    ) -> Result<u32, Fault> {
        self.drop_regions();
        let Ok((v, w)) = bus.read(addr, size, attr) else {
            return self.precise_bus_fault(addr).map(|()| 0);
        };
        if self.poll.on {
            self.poll_read((addr, size, v), attr.cycle);
        }
        self.st.cycles += w as u64;
        self.bus_yield(bus);
        Ok(v)
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-021
    /// The bus asked the core to stop at the next instruction boundary.
    fn bus_yield<B: Bus>(&mut self, bus: &mut B) {
        if bus.yield_requested() {
            self.stop.get_or_insert(StopReason::Yield);
            self.attn = true;
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    #[inline(always)]
    pub(crate) fn write<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size, v): (u32, Size, u32),
        privileged: bool,
    ) -> Result<(), Fault> {
        if !self.slow_mem && self.dr_write((addr, size, v)) {
            return Ok(());
        }
        self.write_k(bus, (addr, size, v), (privileged, Kind::Data, false))
    }

    // TRLC-LINKS: REQ-SIM-001
    /// A write through a known writable direct region (no bus call); false on a miss.
    #[inline(always)]
    fn dr_write(&mut self, (addr, size, v): (u32, Size, u32)) -> bool {
        let n = size.bytes();
        let Some(r) = self.dr[..self.dr_n].iter().find(|r| {
            let off = addr.wrapping_sub(r.base);
            off < r.len && r.len - off >= n && r.writable
        }) else {
            return false;
        };
        let (wait, ptr, base) = (r.wait, r.ptr, r.base);
        self.st.cycles += wait as u64;
        // SAFETY: off + n <= len: inside the region.
        let p = unsafe { ptr.add(addr.wrapping_sub(base) as usize) };
        self.check_code_write(addr, n);
        // SAFETY: as in `read`; the region is writable.
        unsafe { host_write(p, size, v) };
        true
    }

    // TRLC-LINKS: REQ-SIM-001
    #[inline(never)]
    pub(crate) fn write_k<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size, v): (u32, Size, u32),
        (privileged, kind, exclusive): (bool, Kind, bool),
    ) -> Result<(), Fault> {
        let r = self.write_k_inner(bus, (addr, size, v), (privileged, kind, exclusive));
        if self.dwt_watch && r.is_ok() {
            self.dwt_access((addr, size, v), true, kind);
        }
        r
    }

    // TRLC-LINKS: REQ-SIM-001
    #[inline(always)]
    fn write_k_inner<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size, v): (u32, Size, u32),
        (privileged, kind, exclusive): (bool, Kind, bool),
    ) -> Result<(), Fault> {
        if self.mem_fast(kind, exclusive) && self.dr_access_write(bus, (addr, size, v)) {
            return Ok(());
        }
        if !self.watch.is_empty() {
            self.check_watch(addr, size, true);
        }
        if self.poll.on {
            self.poll_spoil();
        }
        if is_ppb(addr) {
            return self.ppb_write(bus, (addr, size, v), privileged);
        }
        let strongly_ordered = self.mpu_write_check(addr, privileged)?;
        if self.is_bitband_alias(addr) {
            return self.bitband_write(bus, (addr, size, v), privileged);
        }
        self.check_code_write(addr, size.bytes());
        let attr = Attr {
            kind,
            privileged,
            exclusive,
            bitband: false,
            cycle: self.st.cycles,
            pc: self.cur,
        };
        self.bus_write(bus, (addr, size, v), (attr, strongly_ordered))
    }

    // TRLC-LINKS: REQ-SIM-001
    /// A write of a direct region (asking the bus for it on a miss); false if none.
    #[inline(always)]
    fn dr_access_write<B: Bus>(&mut self, bus: &mut B, (addr, size, v): (u32, Size, u32)) -> bool {
        let Some(p) = self.dr_ptr(bus, (addr, size.bytes()), true) else {
            return false;
        };
        if self.poll.on {
            self.poll_spoil();
        }
        self.check_code_write(addr, size.bytes());
        // SAFETY: as in `read_k`; the region is writable.
        unsafe { host_write(p, size, v) };
        true
    }

    // TRLC-LINKS: REQ-SIM-001
    /// A write through the bus: wait states, a yield request. Stores go through the write
    /// buffer (Cortex-M4 TRM 4.3.1 DISDEFWBUF): a bus error on a buffered store is imprecise;
    /// Armv6-M has no imprecise faults.
    fn bus_write<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size, v): (u32, Size, u32),
        (attr, strongly_ordered): (Attr, bool),
    ) -> Result<(), Fault> {
        self.drop_regions();
        if let Ok(w) = bus.write((addr, size, v), attr) {
            self.st.cycles += w as u64;
            self.bus_yield(bus);
            return Ok(());
        }
        let buffered = self.cfg.v7() && self.st.scb.actlr & 2 == 0;
        if buffered && !strongly_ordered && attr.kind == Kind::Data {
            self.imprecise_bus_fault();
            Ok(())
        } else {
            self.precise_bus_fault(addr)
        }
    }

    // TRLC-LINKS: REQ-SIM-080
    /// Count executed instructions by kind and tier (slow; for finding what the fast tiers
    /// do not cover).
    pub fn set_profile(&mut self, on: bool) {
        self.prof = on.then(Default::default);
    }

    // TRLC-LINKS: REQ-SIM-080
    /// The profile: (kind, instructions run by the block interpreter, instructions the
    /// compiled code ran through the interpreter helper), most frequent first. Instructions
    /// not counted here ran as native code (or in `step_instruction`/tracing).
    pub fn profile(&self) -> Vec<(String, u64, u64)> {
        let mut v: Vec<_> = self
            .prof
            .iter()
            .flat_map(|p| p.iter().map(|(k, c)| (k.clone(), c[0], c[1])))
            .collect();
        v.sort_by_key(|e| std::cmp::Reverse(e.1 + e.2));
        v
    }

    // TRLC-LINKS: REQ-SIM-080
    #[cold]
    pub(crate) fn prof_count(&mut self, o: &crate::block::BOp, tier: usize, it: bool) {
        let d = format!("{:?}", o.op);
        let name: String = d.chars().take_while(|c| c.is_alphanumeric()).collect();
        let mut key = name;
        if let Some(i) = d.find("k: ") {
            let k: String = d[i + 3..]
                .chars()
                .take_while(|c| c.is_alphanumeric())
                .collect();
            key = format!("{key}.{k}");
        }
        if o.cond != 14 {
            key.push_str(if it { " [IT]" } else { " [cond]" });
        }
        if let Some(p) = self.prof.as_mut() {
            p.entry(key).or_default()[tier] += 1;
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Number of code invalidations so far (statistics).
    pub fn code_generation(&self) -> u32 {
        self.code_gen
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Number of blocks compiled to native code so far (0 without feature `jit`).
    pub fn jit_functions(&self) -> u32 {
        #[cfg(feature = "jit")]
        {
            self.jit.as_ref().map_or(0, |j| j.functions())
        }
        #[cfg(not(feature = "jit"))]
        0
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Forget the direct regions (any other bus call may invalidate them).
    #[inline(always)]
    pub(crate) fn drop_regions(&mut self) {
        self.dr_n = 0;
        self.fast_dr.len = 0;
    }

    // TRLC-LINKS: REQ-SIM-001
    pub(crate) fn update_slow_mem(&mut self) {
        self.slow_mem = self.st.mpu.ctrl & 1 != 0 || !self.watch.is_empty() || self.dwt_watch;
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Direct memory access is possible: no watchpoints, MPU off, not an exclusive access.
    #[inline(always)]
    fn mem_fast(&self, kind: Kind, exclusive: bool) -> bool {
        !exclusive && !self.slow_mem && matches!(kind, Kind::Data | Kind::Stack)
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Pointer to guest bytes [addr, addr+n) in a direct region, asking the bus on a miss.
    #[inline(always)]
    fn dr_ptr<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, n): (u32, u32),
        write: bool,
    ) -> Option<*mut u8> {
        for r in &self.dr[..self.dr_n] {
            if region_fits(r, (addr, n), write) {
                self.st.cycles += r.wait as u64;
                let off = addr.wrapping_sub(r.base);
                // SAFETY: off + n <= len, inside the region.
                return Some(unsafe { r.ptr.add(off as usize) });
            }
        }
        self.dr_miss(bus, (addr, n), write)
    }

    // TRLC-LINKS: REQ-SIM-001
    #[inline(never)]
    fn dr_miss<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, n): (u32, u32),
        write: bool,
    ) -> Option<*mut u8> {
        let i = self.dr_insert(bus, addr, n)?;
        let r = self.dr[i];
        if write && !r.writable {
            return None;
        }
        self.st.cycles += r.wait as u64;
        // SAFETY: addr..addr+n lies inside the region (checked by `dr_insert`).
        Some(unsafe { r.ptr.add((addr - r.base) as usize) })
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Ask the bus for the direct region holding [addr, addr+n) and add it to the list.
    fn dr_insert<B: Bus>(&mut self, bus: &mut B, addr: u32, n: u32) -> Option<usize> {
        if addr >= 0xE000_0000 || addr >> 12 == self.dr_neg || self.is_bitband_alias(addr) {
            return None;
        }
        let r = bus
            .direct_region(addr)
            .filter(|r| self.region_usable(r, (addr, n)));
        let Some(r) = r else {
            self.dr_neg = addr >> 12;
            return None;
        };
        Some(self.dr_install(r))
    }

    // TRLC-LINKS: REQ-SIM-001
    /// The bus's region holds [addr, addr+n), lies below the PPB, and covers no bit-band
    /// region.
    fn region_usable(&self, r: &crate::bus::DirectRegion, (addr, n): (u32, u32)) -> bool {
        let end = r.base as u64 + r.len as u64;
        let holds = (addr as u64) >= r.base as u64 && addr as u64 + n as u64 <= end;
        holds && end <= 0xE000_0000 && !self.covers_bitband(r.base as u64, end)
    }

    // TRLC-LINKS: REQ-SIM-001
    /// [a, end) overlaps a bit-band region (with bit-banding configured).
    fn covers_bitband(&self, a: u64, end: u64) -> bool {
        let sram = a < 0x2400_0000 && end > 0x2200_0000;
        let periph = a < 0x4400_0000 && end > 0x4200_0000;
        self.cfg.bitband && (sram || periph)
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Adds a region to the list (replacing the first when full); the first region is the
    /// fast region of compiled code if writable without wait states.
    fn dr_install(&mut self, r: crate::bus::DirectRegion) -> usize {
        let i = if self.dr_n < self.dr.len() {
            self.dr_n
        } else {
            0
        };
        self.dr[i] = r;
        self.dr_n = self.dr_n.max(i + 1);
        if i == 0 {
            self.fast_dr = if r.writable && r.wait == 0 {
                FastRegion {
                    ptr: r.ptr,
                    base: r.base,
                    len: r.len,
                }
            } else {
                FastRegion::NONE
            };
        }
        i
    }

    // TRLC-LINKS: REQ-SIM-001
    /// For compiled code, after a miss in `fast_dr`: make the direct region holding
    /// [addr, addr+n) the fast region if it is writable without wait states, and return the
    /// host address of `addr`; null otherwise (the access then goes through the interpreter).
    #[cfg(feature = "jit")]
    pub(crate) fn jit_region<B: Bus>(&mut self, bus: &mut B, addr: u32, n: u32) -> *mut u8 {
        let find = |s: &Self| {
            s.dr[..s.dr_n].iter().position(|r| {
                let off = addr.wrapping_sub(r.base);
                off < r.len && r.len - off >= n
            })
        };
        let i = match find(self) {
            Some(i) => i,
            None => match self.dr_insert(bus, addr, n) {
                Some(i) => i,
                None => return std::ptr::null_mut(),
            },
        };
        let r = self.dr[i];
        if !r.writable || r.wait != 0 {
            return std::ptr::null_mut();
        }
        self.fast_dr = FastRegion {
            ptr: r.ptr,
            base: r.base,
            len: r.len,
        };
        // SAFETY: addr..addr+n lies inside the region.
        unsafe { r.ptr.add((addr - r.base) as usize) }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// A store to a line that holds cached code invalidates the decoded instructions there.
    #[inline(always)]
    pub(crate) fn check_code_write(&mut self, addr: u32, n: u32) {
        let l0 = (addr >> crate::block::LINE_SHIFT) as usize;
        let l1 = (addr.wrapping_add(n - 1) >> crate::block::LINE_SHIFT) as usize;
        if (self.code_lines[l0 >> 6] >> (l0 & 63)) & 1 != 0
            || (self.code_lines[l1 >> 6] >> (l1 & 63)) & 1 != 0
        {
            self.invalidate_code(addr, n);
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    fn check_watch(&mut self, addr: u32, size: Size, write: bool) {
        let end = addr.wrapping_add(size.bytes());
        for &(a, l, k) in &self.watch {
            let hit_kind = if write { k & 1 != 0 } else { k & 2 != 0 };
            if hit_kind && addr < a.wrapping_add(l) && end > a {
                self.stop.get_or_insert(StopReason::Watchpoint(addr));
                self.attn = true;
                return;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// A precise data bus fault. With CCR.BFHFNMIGN at priority -1 or -2 "the processor sets the
    /// BFSR bits, ... but otherwise ignores the bus fault" (B1.5.15, B3.2.8): Ok. One of a
    /// buffered store is imprecise and stays pending there.
    fn precise_bus_fault(&mut self, addr: u32) -> Result<(), Fault> {
        let f = Fault::BusData(addr);
        let ignored = self.cfg.v7() && self.st.scb.ccr & (1 << 8) != 0 && self.exec_prio() < 0;
        if !ignored {
            return Err(f);
        }
        self.record_fault(f);
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001
    fn bitband_target(addr: u32) -> (u32, u32) {
        let base = addr & 0xF000_0000;
        let off = addr & 0x01FF_FFFF;
        let byte = base | (off >> 5);
        let bitn = (off >> 2) & 7;
        (byte, bitn)
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Bit-band alias read (Cortex-M4 TRM 3.7): reads the target at the alias access size and
    /// returns the addressed bit.
    fn bitband_read<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size): (u32, Size),
        privileged: bool,
    ) -> Result<u32, Fault> {
        let (byte, bitn) = Self::bitband_target(addr);
        let ta = byte & !(size.bytes() - 1);
        let sh = (byte - ta) * 8 + bitn;
        let attr = Attr {
            kind: Kind::Data,
            privileged,
            exclusive: false,
            bitband: true,
            cycle: self.st.cycles,
            pc: self.cur,
        };
        match bus.read(ta, size, attr) {
            Ok((v, w)) => {
                if self.poll.on {
                    self.poll_read((addr, size, (v >> sh) & 1), attr.cycle);
                }
                self.st.cycles += w as u64;
                Ok((v >> sh) & 1)
            }
            Err(_) => self.precise_bus_fault(addr).map(|()| 0),
        }
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Bit-band alias write: an atomic read-modify-write of the target.
    fn bitband_write<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size, v): (u32, Size, u32),
        privileged: bool,
    ) -> Result<(), Fault> {
        let (byte, bitn) = Self::bitband_target(addr);
        let ta = byte & !(size.bytes() - 1);
        let sh = (byte - ta) * 8 + bitn;
        let attr = Attr {
            kind: Kind::Data,
            privileged,
            exclusive: false,
            bitband: true,
            cycle: self.st.cycles,
            pc: self.cur,
        };
        let Ok((old, w1)) = bus.read(ta, size, attr) else {
            return self.precise_bus_fault(addr);
        };
        let new = if v & 1 != 0 {
            old | (1 << sh)
        } else {
            old & !(1 << sh)
        };
        self.check_code_write(ta, size.bytes());
        let Ok(w2) = bus.write((ta, size, new), attr) else {
            return self.precise_bus_fault(addr);
        };
        self.st.cycles += (w1 + w2) as u64;
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001
    /// MemU read: unaligned allowed (split like the Cortex-M4: TRM 3.3.2) unless
    /// CCR.UNALIGN_TRP or Armv6-M.
    #[inline(always)]
    pub(crate) fn read_u<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size): (u32, Size),
        privileged: bool,
    ) -> Result<u32, Fault> {
        if addr & (size.bytes() - 1) == 0 {
            return self.read(bus, (addr, size), privileged);
        }
        self.read_unaligned(bus, (addr, size), privileged)
    }

    // TRLC-LINKS: REQ-SIM-001
    #[inline(never)]
    fn read_unaligned<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size): (u32, Size),
        privileged: bool,
    ) -> Result<u32, Fault> {
        let n = size.bytes();
        self.unaligned_start(addr, n)?;
        let mut v = 0u32;
        let mut a = addr;
        let mut got = 0;
        while got < n {
            let (sz, k) = unaligned_part(a, n - got);
            let part = self.read(bus, (a, sz), privileged)?;
            v |= part << (8 * got);
            got += k;
            a = a.wrapping_add(k);
        }
        Ok(v)
    }

    // TRLC-LINKS: REQ-SIM-001
    #[inline(always)]
    pub(crate) fn write_u<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size, v): (u32, Size, u32),
        privileged: bool,
    ) -> Result<(), Fault> {
        if addr & (size.bytes() - 1) == 0 {
            return self.write(bus, (addr, size, v), privileged);
        }
        self.write_unaligned(bus, (addr, size, v), privileged)
    }

    // TRLC-LINKS: REQ-SIM-001
    #[inline(never)]
    fn write_unaligned<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size, v): (u32, Size, u32),
        privileged: bool,
    ) -> Result<(), Fault> {
        let n = size.bytes();
        self.unaligned_start(addr, n)?;
        let mut a = addr;
        let mut put = 0;
        while put < n {
            let (sz, k) = unaligned_part(a, n - put);
            self.write(bus, (a, sz, v >> (8 * put)), privileged)?;
            put += k;
            a = a.wrapping_add(k);
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001
    /// An unaligned access traps on Armv6-M and with CCR.UNALIGN_TRP; else it costs extra
    /// cycles.
    fn unaligned_start(&mut self, addr: u32, n: u32) -> Result<(), Fault> {
        if !self.cfg.v7() || self.st.scb.ccr & 8 != 0 {
            return Err(Fault::Unaligned);
        }
        self.st.cycles += if n == 4 && addr & 1 != 0 { 2 } else { 1 };
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-001
    /// MemA read: must be aligned.
    #[inline]
    pub(crate) fn read_a<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size): (u32, Size),
        privileged: bool,
    ) -> Result<u32, Fault> {
        if addr & (size.bytes() - 1) != 0 {
            return Err(Fault::Unaligned);
        }
        self.read(bus, (addr, size), privileged)
    }
    // TRLC-LINKS: REQ-SIM-001
    #[inline]
    pub(crate) fn write_a<B: Bus>(
        &mut self,
        bus: &mut B,
        (addr, size, v): (u32, Size, u32),
        privileged: bool,
    ) -> Result<(), Fault> {
        if addr & (size.bytes() - 1) != 0 {
            return Err(Fault::Unaligned);
        }
        self.write(bus, (addr, size, v), privileged)
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Debugger memory read (through the PPB and bus, no faults raised, no MPU).
    pub fn debug_read<B: Bus>(&mut self, bus: &mut B, addr: u32, size: Size) -> Option<u32> {
        if (0xE000_0000..0xE004_0000).contains(&addr) {
            return self.ppb_read(bus, (addr, size), true).ok();
        }
        bus.read(
            addr,
            size,
            Attr {
                cycle: self.st.cycles,
                ..Attr::new(Kind::Debug, true)
            },
        )
        .ok()
        .map(|(v, _)| v)
    }
    // TRLC-LINKS: REQ-SIM-043
    pub fn debug_write<B: Bus>(&mut self, bus: &mut B, (addr, size): (u32, Size), v: u32) -> bool {
        if (0xE000_0000..0xE004_0000).contains(&addr) {
            return self.ppb_write(bus, (addr, size, v), true).is_ok();
        }
        self.invalidate_code(addr, size.bytes());
        bus.write(
            (addr, size, v),
            Attr {
                cycle: self.st.cycles,
                ..Attr::new(Kind::Debug, true)
            },
        )
        .is_ok()
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    pub(crate) fn request_reset<B: Bus>(&mut self, bus: &mut B) {
        {
            self.drop_regions();
            &mut *bus
        }
        .reset_request(ResetRequest::System);
        self.stop = Some(StopReason::ResetRequested);
        self.attn = true;
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Branch-taken penalty P of the TRM tables (cycles beyond the base cycle).
    #[inline]
    pub(crate) fn branch_penalty(&self, target: u32) -> u64 {
        match self.cfg.timing {
            // Cortex-M0: B 3, BX 3, BL 4 (DDI 0432C table 3-1): 2 refill cycles.
            Timing::M0 => 2,
            // Cortex-M3/M4: P = 1..3 (DDI 0439B table 3-1). Approximation: 1 for a word-aligned
            // target, 2 otherwise (the 32-bit fetch must be repeated).
            _ => 1 + (target & 2 != 0) as u64,
        }
    }
}

// TRLC-LINKS: REQ-SIM-001
/// XN regions of the default memory map (Armv7-M ARM B3.1 Table B3-1): Peripheral, External
/// Device and System.
#[inline]
pub(crate) fn default_xn(a: u32) -> bool {
    (0x4000_0000..0x6000_0000).contains(&a) || a >= 0xA000_0000
}

// TRLC-LINKS: REQ-SIM-001
/// A little-endian guest value at host address `p`.
///
/// # Safety
/// `p` must be valid for reads of `size.bytes()` bytes (any alignment).
#[inline(always)]
unsafe fn host_read(p: *const u8, size: Size) -> u32 {
    match size {
        // SAFETY: the caller guarantees `p` is readable for 1 byte.
        Size::B8 => u32::from(unsafe { p.read() }),
        // SAFETY: the caller guarantees 2 readable bytes; read_unaligned has no alignment need.
        Size::B16 => u32::from(u16::from_le(unsafe { p.cast::<u16>().read_unaligned() })),
        // SAFETY: the caller guarantees 4 readable bytes; read_unaligned has no alignment need.
        Size::B32 => u32::from_le(unsafe { p.cast::<u32>().read_unaligned() }),
    }
}

// TRLC-LINKS: REQ-SIM-001
/// Store a guest value little-endian at host address `p`.
///
/// # Safety
/// `p` must be valid for writes of `size.bytes()` bytes (any alignment).
#[inline(always)]
unsafe fn host_write(p: *mut u8, size: Size, v: u32) {
    match size {
        // SAFETY: the caller guarantees `p` is writable for 1 byte.
        Size::B8 => unsafe { p.write(v as u8) },
        // SAFETY: the caller guarantees 2 writable bytes; no alignment need.
        Size::B16 => unsafe { p.cast::<u16>().write_unaligned((v as u16).to_le()) },
        // SAFETY: the caller guarantees 4 writable bytes; no alignment need.
        Size::B32 => unsafe { p.cast::<u32>().write_unaligned(v.to_le()) },
    }
}
