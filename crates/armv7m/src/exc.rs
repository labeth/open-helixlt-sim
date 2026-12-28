// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Exception model: priorities, escalation, entry (PushStack/ExceptionTaken), return
//! (ExceptionReturn/PopStack), tail-chaining, late arrival, derived exceptions, lazy FP
//! state preservation, lockup. Armv7-M ARM B1.5 and B1.6.3; Armv6-M ARM B1.5.

use crate::bus::{Bus, Kind, Size};
use crate::config::Timing;
use crate::cpu::{bit, setbit, Cpu, Fault, Sleep};

pub const RESET: u32 = 1;
pub const NMI: u32 = 2;
pub const HARDFAULT: u32 = 3;
pub const MEMMANAGE: u32 = 4;
pub const BUSFAULT: u32 = 5;
pub const USAGEFAULT: u32 = 6;
pub const SVCALL: u32 = 11;
pub const DEBUGMON: u32 = 12;
pub const PENDSV: u32 = 14;
pub const SYSTICK: u32 = 15;

// CFSR bits (B3.2.15)
pub const IACCVIOL: u32 = 1 << 0;
pub const DACCVIOL: u32 = 1 << 1;
pub const MUNSTKERR: u32 = 1 << 3;
pub const MSTKERR: u32 = 1 << 4;
pub const MLSPERR: u32 = 1 << 5;
pub const MMARVALID: u32 = 1 << 7;
pub const IBUSERR: u32 = 1 << 8;
pub const PRECISERR: u32 = 1 << 9;
pub const IMPRECISERR: u32 = 1 << 10;
pub const UNSTKERR: u32 = 1 << 11;
pub const STKERR: u32 = 1 << 12;
pub const LSPERR: u32 = 1 << 13;
pub const BFARVALID: u32 = 1 << 15;
pub const UNDEFINSTR: u32 = 1 << 16;
pub const INVSTATE: u32 = 1 << 17;
pub const INVPC: u32 = 1 << 18;
pub const NOCP: u32 = 1 << 19;
pub const UNALIGNED: u32 = 1 << 24;
pub const DIVBYZERO: u32 = 1 << 25;
// HFSR
pub const VECTTBL: u32 = 1 << 1;
pub const FORCED: u32 = 1 << 30;
pub const DEBUGEVT: u32 = 1 << 31;
// FPCCR
pub const LSPACT: u32 = 1 << 0;
pub const FPCCR_USER: u32 = 1 << 1;
pub const FPCCR_THREAD: u32 = 1 << 3;
pub const HFRDY: u32 = 1 << 4;
pub const MMRDY: u32 = 1 << 5;
pub const BFRDY: u32 = 1 << 6;
pub const MONRDY: u32 = 1 << 8;
pub const LSPEN: u32 = 1 << 30;
pub const ASPEN: u32 = 1 << 31;

// TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
/// The UsageFault CFSR bit of a fault (0 for the other faults).
fn usage_cfsr(f: Fault) -> u32 {
    match f {
        Fault::Undef => UNDEFINSTR,
        Fault::Nocp => NOCP,
        Fault::InvState => INVSTATE,
        Fault::Unaligned => UNALIGNED,
        Fault::DivByZero => DIVBYZERO,
        _ => 0,
    }
}

// TRLC-LINKS: REQ-SIM-005
/// The exception a stacking or unstacking fault derives (B1.5.6, B1.5.8).
fn stack_fault_exc(f: Fault) -> u32 {
    match f {
        Fault::MemData(_) => MEMMANAGE,
        _ => BUSFAULT,
    }
}

/// Stack accesses of one exception entry or return: their privilege and the first fault's
/// derived exception.
struct StackAcc {
    privileged: bool,
    err: Option<u32>,
}

// TRLC-LINKS: REQ-SIM-004
/// The numbers of the set bits of `words` (bit `b` of word `i` is `32 * i + b`), ascending.
fn set_bits(words: &[u32]) -> impl Iterator<Item = u32> + '_ {
    words.iter().enumerate().flat_map(|(wi, &w)| {
        let mut w = w;
        std::iter::from_fn(move || {
            (w != 0).then(|| {
                let b = w.trailing_zeros();
                w &= w - 1;
                wi as u32 * 32 + b
            })
        })
    })
}

impl Cpu {
    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// Priority of an exception (lower is higher priority).
    #[inline]
    pub(crate) fn exc_prio(&self, n: u32) -> i32 {
        match n {
            RESET => -3,
            NMI => -2,
            HARDFAULT => -1,
            _ => self.st.nvic.prio[n as usize] as i32,
        }
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// Group priority under AIRCR.PRIGROUP (B1.5.4).
    #[inline]
    pub(crate) fn group(&self, p: i32) -> i32 {
        if p < 0 {
            return p;
        }
        let gv = 2i32 << self.st.scb.prigroup;
        p - p % gv
    }

    // TRLC-LINKS: REQ-SIM-004
    /// The highest (numerically lowest) group priority of the active exceptions, 256 if none.
    fn active_prio(&self) -> i32 {
        set_bits(&self.st.nvic.active)
            .map(|n| self.group(self.exc_prio(n)))
            .fold(256, i32::min)
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    fn boosted(&self, with_primask: bool) -> i32 {
        let mut b = 256;
        if self.st.basepri != 0 {
            b = self.group(self.st.basepri as i32);
        }
        if with_primask && self.st.primask {
            b = 0;
        }
        if self.st.faultmask {
            b = -1;
        }
        b
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// ExecutionPriority() (B1.5.4).
    pub(crate) fn exec_prio(&self) -> i32 {
        self.active_prio().min(self.boosted(true))
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    pub(crate) fn exc_enabled(&self, n: u32) -> bool {
        match n {
            MEMMANAGE => self.st.scb.shcsr_ena & (1 << 16) != 0,
            BUSFAULT => self.st.scb.shcsr_ena & (1 << 17) != 0,
            USAGEFAULT => self.st.scb.shcsr_ena & (1 << 18) != 0,
            DEBUGMON => self.st.scb.demcr & (1 << 16) != 0,
            n if n >= 16 => bit(&self.st.nvic.enabled, n - 16),
            _ => true,
        }
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// Highest-priority pending exception that is enabled: (number, priority). Ties go to
    /// the lower exception number (B1.5.4).
    pub(crate) fn best_pending(&self) -> Option<(u32, i32)> {
        let enabled = |&n: &u32| n < 16 || bit(&self.st.nvic.enabled, n - 16);
        let mut best: Option<(u32, i32)> = None;
        for n in set_bits(&self.st.nvic.pending).filter(enabled) {
            let p = self.exc_prio(n);
            if best.is_none_or(|(_, bp)| p < bp) {
                best = Some((n, p));
            }
        }
        best
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// The pending exception that preempts now, if any.
    #[inline]
    pub(crate) fn deliverable(&self) -> Option<u32> {
        let (n, p) = self.best_pending()?;
        if self.group(p) < self.exec_prio() {
            Some(n)
        } else {
            None
        }
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-006
    /// WFI wake-up: a pending exception that would preempt if PRIMASK were 0 (B1.5.19).
    pub(crate) fn wfi_wake(&self) -> bool {
        match self.best_pending() {
            Some((_, p)) => self.group(p) < self.active_prio().min(self.boosted(false)),
            None => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-006
    /// WFE wake-up by an exception: one at a priority that preempts the active exceptions
    /// (B1.5.18 "WFE wakeup events").
    pub(crate) fn wfe_wake(&self) -> bool {
        match self.best_pending() {
            Some((_, p)) => self.group(p) < self.active_prio(),
            None => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-006
    pub(crate) fn set_pending(&mut self, n: u32) {
        if !bit(&self.st.nvic.pending, n) {
            setbit(&mut self.st.nvic.pending, n, true);
            // SCR.SEVONPEND: a transition to pending is a WFE wake-up event (B1.5.18).
            if self.st.scb.scr & (1 << 4) != 0 {
                self.st.event = true;
            }
        }
        self.attn = true;
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    pub(crate) fn clear_pending(&mut self, n: u32) {
        setbit(&mut self.st.nvic.pending, n, false);
        // A level-sensitive input that is still asserted keeps the interrupt pending.
        if n >= 16 && bit(&self.st.nvic.level, n - 16) && !bit(&self.st.nvic.active, n) {
            setbit(&mut self.st.nvic.pending, n, true);
        }
        if n == NMI && self.st.scb.nmi_level {
            setbit(&mut self.st.nvic.pending, n, true);
        }
        self.attn = true;
    }

    // TRLC-LINKS: REQ-SIM-005
    fn active_count(&self) -> u32 {
        self.st.nvic.active.iter().map(|w| w.count_ones()).sum()
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// A synchronous fault (or SVC/BKPT) is raised: record status and pend the exception it
    /// maps to, with priority escalation (B1.5.4 "Priority escalation") and lockup at
    /// priority < 0 (B1.5.15).
    pub(crate) fn raise_fault<B: Bus>(&mut self, bus: &mut B, f: Fault) {
        self.last_fault = Some((self.st.r[15], format!("{f:?}")));
        let (mut exc, hf_bit) = match f {
            Fault::LazyFp { .. } | Fault::Stop => return,
            Fault::MemData(_)
            | Fault::MemInstr
            | Fault::BusData(_)
            | Fault::BusInstr
            | Fault::Bkpt => self.record_fault(f),
            _ => {
                self.st.scb.cfsr |= usage_cfsr(f);
                (USAGEFAULT, FORCED)
            }
        };
        if !self.cfg.v7() {
            // Armv6-M: every fault is a HardFault, no status registers (DDI 0419 B1.5.6).
            self.st.scb.cfsr = 0;
            exc = HARDFAULT;
        }
        self.pend_sync(bus, exc, hf_bit);
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// Record the status of a MemManage, BusFault or BKPT fault: (exception, HFSR bit on
    /// escalation).
    pub(crate) fn record_fault(&mut self, f: Fault) -> (u32, u32) {
        let scb = &mut self.st.scb;
        match f {
            Fault::MemData(a) => {
                scb.cfsr |= DACCVIOL | MMARVALID;
                scb.mmfar = a;
                (MEMMANAGE, FORCED)
            }
            Fault::MemInstr => {
                scb.cfsr |= IACCVIOL;
                (MEMMANAGE, FORCED)
            }
            Fault::BusData(a) => {
                scb.cfsr |= PRECISERR | BFARVALID;
                scb.bfar = a;
                (BUSFAULT, FORCED)
            }
            Fault::BusInstr => {
                scb.cfsr |= IBUSERR;
                (BUSFAULT, FORCED)
            }
            _ => {
                scb.dfsr |= 1 << 1;
                (DEBUGMON, DEBUGEVT)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// Pend a synchronous exception, escalating to HardFault or lockup.
    pub(crate) fn pend_sync<B: Bus>(&mut self, bus: &mut B, exc: u32, hf_bit: u32) {
        let ep = self.exec_prio();
        if self.preempts_as(exc, ep) {
            self.set_pending(exc);
            return;
        }
        if ep < 0 {
            self.enter_lockup(bus);
            return;
        }
        if exc != HARDFAULT && self.cfg.v7() {
            self.st.scb.hfsr |= hf_bit;
        }
        self.set_pending(HARDFAULT);
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// Fault injection from outside: a HardFault that no instruction caused becomes pending. At
    /// HardFault or NMI priority, or with FAULTMASK set, the core locks up instead, as for a
    /// synchronous fault there (B1.5.15). True for a lockup.
    pub fn inject_hardfault(&mut self) -> bool {
        self.attn = true;
        if self.exec_prio() < 0 {
            self.st.lockup = true;
            return true;
        }
        self.set_pending(HARDFAULT);
        false
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// Asynchronous (imprecise) BusFault from a buffered store (B1.5.14).
    pub(crate) fn imprecise_bus_fault(&mut self) {
        self.st.scb.cfsr |= IMPRECISERR;
        if self.exc_enabled(BUSFAULT) {
            self.set_pending(BUSFAULT);
        } else {
            self.st.scb.hfsr |= FORCED;
            self.set_pending(HARDFAULT);
        }
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-010
    fn entry_cycles(&self) -> u64 {
        match self.cfg.timing {
            Timing::M0 => 16,
            _ => 12,
        }
    }

    /// ExceptionEntry: PushStack then ExceptionTaken, with derived exceptions and late
    /// arrival (B1.5.6, B1.5.11).
    // TRLC-LINKS: REQ-SIM-005
    pub(crate) fn exception_entry<B: Bus>(&mut self, bus: &mut B, exc: u32) {
        let pe_prio = self.exec_prio();
        self.st.cycles += self.entry_cycles();
        let ret = self.st.r[15];
        if let Some(de) = self.push_stack(bus, ret) {
            if !self.pend_derived(bus, de, pe_prio) {
                return;
            }
        }
        // Late arrival (B1.5.11): the highest-priority exception pending when stacking ends
        // uses this entry sequence, including a timer that became due during stacking (so the
        // choice does not depend on where `step` calls end).
        if self.st.cycles >= self.timer_deadline {
            self.update_timers();
        }
        let take = match self.best_pending() {
            Some((n, p)) if self.group(p) < pe_prio => n,
            _ => exc,
        };
        self.exception_taken(bus, take);
    }

    // TRLC-LINKS: REQ-SIM-005
    /// Pend the exception `de` derived from a stacking fault, escalated to HardFault when it
    /// cannot preempt; false when that locks the processor up.
    fn pend_derived<B: Bus>(&mut self, bus: &mut B, de: u32, pe_prio: i32) -> bool {
        let dep = self.group(self.exc_prio(de));
        if dep < pe_prio && self.exc_enabled(de) {
            self.set_pending(de);
            return true;
        }
        if pe_prio < 0 {
            // Stacking fault taking NMI at priority -1: lockup at 0xFFFFFFFE.
            self.lockup_unknown_pc(bus);
            return false;
        }
        self.st.scb.hfsr |= FORCED;
        self.set_pending(HARDFAULT);
        true
    }

    // TRLC-LINKS: REQ-SIM-005
    /// Lockup with the PC at 0xFFFFFFFE (B1.5.15).
    fn lockup_unknown_pc<B: Bus>(&mut self, bus: &mut B) {
        self.st.r[15] = 0xFFFF_FFFE;
        self.enter_lockup(bus);
    }

    // TRLC-LINKS: REQ-SIM-005
    /// Write one stack word `(address, value)`; the first fault sets MSTKERR/STKERR.
    fn stack_write<B: Bus>(&mut self, bus: &mut B, (a, v): (u32, u32), acc: &mut StackAcc) {
        let attr = (acc.privileged, Kind::Stack, false);
        let Err(f) = self.write_k(bus, (a, Size::B32, v), attr) else {
            return;
        };
        if acc.err.is_some() {
            return;
        }
        let exc = stack_fault_exc(f);
        self.st.scb.cfsr |= if exc == MEMMANAGE { MSTKERR } else { STKERR };
        acc.err = Some(exc);
    }

    // TRLC-LINKS: REQ-SIM-005
    /// PushStack (B1.5.6). Returns the derived exception on a stacking fault.
    fn push_stack<B: Bus>(&mut self, bus: &mut B, ret: u32) -> Option<u32> {
        let fpca = self.cfg.fpu && self.st.fpca;
        let framesize = if fpca { 0x68 } else { 0x20 };
        let forcealign = fpca || self.st.scb.ccr & (1 << 9) != 0;
        let sp = self.st.r[13];
        let realign = forcealign && sp & 4 != 0;
        let frame = sp.wrapping_sub(framesize) & !((forcealign as u32) << 2);
        self.st.r[13] = frame;
        let mut acc = StackAcc {
            privileged: self.privileged(),
            err: None,
        };
        let xpsr = (self.xpsr() & !(1 << 9)) | ((realign as u32) << 9);
        let words = [
            self.st.r[0],
            self.st.r[1],
            self.st.r[2],
            self.st.r[3],
            self.st.r[12],
            self.st.r[14],
            ret,
            xpsr,
        ];
        for (i, w) in words.iter().enumerate() {
            self.stack_write(bus, (frame + 4 * i as u32, *w), &mut acc);
        }
        let handler = self.handler_mode();
        if fpca {
            self.push_fp(bus, frame, &mut acc);
        }
        self.st.r[14] = self.entry_exc_return(fpca, handler);
        acc.err
    }

    // TRLC-LINKS: REQ-SIM-003, REQ-SIM-005
    /// The FP part of PushStack: S0-S15 and FPSCR, or lazy preservation (B1.5.6).
    fn push_fp<B: Bus>(&mut self, bus: &mut B, frame: u32, acc: &mut StackAcc) {
        if self.st.scb.fpccr & LSPEN != 0 {
            self.update_fpccr(frame);
            return;
        }
        for i in 0..16 {
            let v = self.st.s[i];
            self.stack_write(bus, (frame + 0x20 + 4 * i as u32, v), acc);
        }
        let v = self.st.fpscr;
        self.stack_write(bus, (frame + 0x60, v), acc);
        self.st.cycles += 17;
    }

    // TRLC-LINKS: REQ-SIM-005
    /// The EXC_RETURN value LR gets on exception entry (B1.5.6).
    fn entry_exc_return(&self, fpca: bool, handler: bool) -> u32 {
        let thread = |base: u32| base | ((self.st.spsel as u32) << 2);
        match (self.cfg.fpu, handler) {
            (true, true) => 0xFFFF_FFE1 | ((!fpca as u32) << 4),
            (true, false) => thread(0xFFFF_FFE1 | ((!fpca as u32) << 4) | 8),
            (false, true) => 0xFFFF_FFF1,
            (false, false) => thread(0xFFFF_FFF9),
        }
    }

    // TRLC-LINKS: REQ-SIM-003, REQ-SIM-005
    /// UpdateFPCCR (B1.5.6).
    fn update_fpccr(&mut self, frame: u32) {
        let ep = self.exec_prio();
        let f = self.st.scb.fpccr
            & !(LSPACT | FPCCR_USER | FPCCR_THREAD | HFRDY | MMRDY | BFRDY | MONRDY);
        self.st.scb.fpcar = (frame + 0x20) & !7;
        let ready = |n: u32| self.exc_enabled(n) && ep > self.exc_prio(n);
        let bits = [
            (LSPACT, true),
            (FPCCR_USER, !self.privileged()),
            (FPCCR_THREAD, !self.handler_mode()),
            (HFRDY, ep > -1),
            (BFRDY, ready(BUSFAULT)),
            (MMRDY, ready(MEMMANAGE)),
            (MONRDY, ready(DEBUGMON)),
        ];
        self.st.scb.fpccr = bits.iter().filter(|b| b.1).fold(f, |f, b| f | b.0);
    }

    // TRLC-LINKS: REQ-SIM-005
    /// ExceptionTaken (B1.5.6): vector fetch and the switch to Handler mode.
    pub(crate) fn exception_taken<B: Bus>(&mut self, bus: &mut B, exc: u32) {
        let vt = self.st.scb.vtor & !0x7F;
        let vec = match self.read_k(
            bus,
            (vt.wrapping_add(4 * exc), Size::B32),
            (true, Kind::Vector, false),
        ) {
            Ok(v) => v,
            Err(_) => {
                // HardFault on vector read error (B1.5.14 HFSR.VECTTBL); at NMI/HardFault: lockup.
                self.st.scb.hfsr |= VECTTBL;
                if exc == HARDFAULT || exc == NMI {
                    self.st.r[15] = 0xFFFF_FFFE;
                    self.enter_lockup(bus);
                    return;
                }
                self.set_pending(exc);
                return self.exception_taken(bus, HARDFAULT);
            }
        };
        if self.poll.on {
            self.poll_spoil();
        }
        self.st.r[15] = vec & !1;
        self.st.t = vec & 1 != 0;
        self.st.ipsr = exc as u16;
        self.st.it = 0;
        self.st.fpca = false;
        self.st.spsel = false;
        self.update_sp_sel();
        setbit(&mut self.st.nvic.active, exc, true);
        setbit(&mut self.st.nvic.pending, exc, false);
        self.st.monitor = None;
        self.st.event = true;
        self.st.dwt.exccnt = self.st.dwt.exccnt.wrapping_add(1) & 0xFF;
        self.st.pipe = 0;
        self.attn = true;
    }

    // TRLC-LINKS: REQ-SIM-005
    /// DeActivate (B1.5.8), plus re-pending of asserted level inputs.
    fn deactivate(&mut self, n: u32) {
        setbit(&mut self.st.nvic.active, n, false);
        if self.st.ipsr as u32 != NMI {
            self.st.faultmask = false;
        }
        if n >= 16 && bit(&self.st.nvic.level, n - 16) {
            setbit(&mut self.st.nvic.pending, n, true);
        }
        if n == NMI && self.st.scb.nmi_level {
            setbit(&mut self.st.nvic.pending, n, true);
        }
        self.attn = true;
    }

    // TRLC-LINKS: REQ-SIM-005
    /// Take `exc` without stacking (tail-chain style) after an exception-return problem, with
    /// escalation against the current (target) priority.
    fn fault_tailchain<B: Bus>(&mut self, bus: &mut B, mut exc: u32, er: u32) {
        let ep = self.exec_prio();
        if !self.cfg.v7() {
            exc = HARDFAULT;
        }
        if !self.preempts_as(exc, ep) {
            if ep < 0 {
                self.lockup_unknown_pc(bus);
                return;
            }
            if exc != HARDFAULT {
                self.st.scb.hfsr |= FORCED;
                exc = HARDFAULT;
            }
        }
        self.st.r[14] = er;
        self.st.cycles += 6;
        self.exception_taken(bus, exc);
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-005
    /// Whether the synchronous exception `exc` is taken as itself at execution priority `ep`
    /// (not escalated to HardFault, B1.5.4).
    fn preempts_as(&self, exc: u32, ep: i32) -> bool {
        exc != HARDFAULT && self.exc_enabled(exc) && self.group(self.exc_prio(exc)) < ep
    }
    // TRLC-LINKS: REQ-SIM-005
    /// An EXC_RETURN problem (B1.5.8): INVPC UsageFault, tail-chained.
    fn invpc<B: Bus>(&mut self, bus: &mut B, er: u32) {
        self.st.scb.cfsr |= INVPC;
        self.fault_tailchain(bus, USAGEFAULT, er);
    }

    // TRLC-LINKS: REQ-SIM-005
    /// Check EXC_RETURN against the returning exception (B1.5.8): (to Thread mode, to PSP),
    /// or None for an INVPC fault.
    fn exc_return_target(&mut self, er: u32, ret_exc: u32) -> Option<(bool, bool)> {
        let reserved = if self.cfg.fpu {
            0x0FFF_FFE0
        } else {
            0x0FFF_FFF0
        };
        if er & reserved != reserved {
            self.diag(
                self.cur,
                None,
                format!("EXC_RETURN {er:#010x} with reserved bits clear (UNPREDICTABLE)"),
            );
        }
        if !bit(&self.st.nvic.active, ret_exc) {
            return None;
        }
        let target = exc_return_mode(er)?;
        // Return to Thread mode with other exceptions active needs CCR.NONBASETHRDENA.
        let thread_ok = self.active_count() == 1 || self.st.scb.ccr & 1 != 0;
        (!target.0 || thread_ok).then_some(target)
    }
    // TRLC-LINKS: REQ-SIM-005
    /// Read `N` stack words from `base` (PopStack, B1.5.8); a fault leaves its word 0 and
    /// records the first derived exception.
    fn pop_words<B: Bus, const N: usize>(
        &mut self,
        bus: &mut B,
        base: u32,
        acc: &mut StackAcc,
    ) -> [u32; N] {
        let mut w = [0u32; N];
        let attr = (acc.privileged, Kind::Stack, false);
        for (i, slot) in w.iter_mut().enumerate() {
            match self.read_k(bus, (base.wrapping_add(4 * i as u32), Size::B32), attr) {
                Ok(v) => *slot = v,
                Err(f) => {
                    acc.err.get_or_insert(stack_fault_exc(f));
                }
            }
        }
        w
    }

    /// ExceptionReturn (B1.5.8) with tail-chaining (B1.5.12) and sleep-on-exit.
    // TRLC-LINKS: REQ-SIM-005
    pub(crate) fn exception_return<B: Bus>(&mut self, bus: &mut B, er: u32) {
        let ret_exc = self.st.ipsr as u32;
        let target = self.exc_return_target(er, ret_exc);
        self.deactivate(ret_exc);
        let Some((to_thread, to_psp)) = target else {
            return self.invpc(bus, er);
        };
        // Tail-chain to a pending exception that preempts the target priority.
        if let Some(n) = self.deliverable() {
            self.st.r[14] = er;
            self.st.cycles += 6;
            self.exception_taken(bus, n);
            return;
        }
        self.st.cycles += self.entry_cycles();
        let ret = Return {
            to_psp,
            frame: if to_psp { self.psp() } else { self.msp() },
            basic: !self.cfg.fpu || er & 0x10 != 0,
        };
        let (w, fp) = match self.pop_stack(bus, to_thread, &ret) {
            Ok(words) => words,
            Err(de) => {
                // Derived exception on return: tail-chained, frame left on the stack (B1.5.12).
                self.st.scb.cfsr |= if de == MEMMANAGE { MUNSTKERR } else { UNSTKERR };
                return self.fault_tailchain(bus, de, er);
            }
        };
        if to_thread == (w[7] & 0x1FF == 0) {
            self.pop_fp(ret.basic, &fp);
            self.pop_core(&w, ret);
            self.sleep_on_exit(bus, to_thread);
        } else {
            // IPSR inconsistent with EXC_RETURN: INVPC; PushStack negates the PopStack, so the
            // frame stays where it is.
            self.invpc(bus, er);
        }
    }

    // TRLC-LINKS: REQ-SIM-005
    /// The reads of PopStack (B1.5.8): the 8 core words and, for an extended frame without
    /// lazy state active, the 17 FP words; Err(derived exception) on a fault.
    fn pop_stack<B: Bus>(
        &mut self,
        bus: &mut B,
        to_thread: bool,
        ret: &Return,
    ) -> Result<Popped, u32> {
        let mut acc = StackAcc {
            privileged: !to_thread || !self.st.npriv,
            err: None,
        };
        let w: [u32; 8] = self.pop_words(bus, ret.frame, &mut acc);
        let lazy_active = self.st.scb.fpccr & LSPACT != 0;
        let fp: [u32; 17] = if !ret.basic && !lazy_active {
            self.pop_words(bus, ret.frame.wrapping_add(0x20), &mut acc)
        } else {
            [0; 17]
        };
        acc.err.map_or(Ok((w, fp)), Err)
    }

    // TRLC-LINKS: REQ-SIM-003, REQ-SIM-005
    /// The FP part of PopStack: S0-S15 and FPSCR, or the end of lazy preservation (B1.5.8).
    fn pop_fp(&mut self, basic: bool, fp: &[u32; 17]) {
        if basic {
            return;
        }
        if self.st.scb.fpccr & LSPACT != 0 {
            self.st.scb.fpccr &= !LSPACT;
        } else {
            self.st.s[..16].copy_from_slice(&fp[..16]);
            self.st.fpscr = fp[16] & 0xF7C0_009F;
        }
    }

    // TRLC-LINKS: REQ-SIM-005
    /// The core part of PopStack and the switch of mode and stack (B1.5.8).
    fn pop_core(&mut self, w: &[u32; 8], ret: Return) {
        self.st.r[0] = w[0];
        self.st.r[1] = w[1];
        self.st.r[2] = w[2];
        self.st.r[3] = w[3];
        self.st.r[12] = w[4];
        self.st.r[14] = w[5];
        if w[6] & 1 != 0 {
            self.info(
                self.cur,
                Some(w[6]),
                "exception return to an odd address (UNPREDICTABLE; bit 0 ignored as on Cortex-M3/M4)".into(),
            );
        }
        self.st.r[15] = w[6] & !1;
        if self.cfg.fpu {
            self.st.fpca = !ret.basic;
        }
        let psr = w[7];
        let framesize = if ret.basic { 0x20 } else { 0x68 };
        let forcealign = !ret.basic || self.st.scb.ccr & (1 << 9) != 0;
        let newsp = ret.frame.wrapping_add(framesize) | (((psr >> 9) & 1 & forcealign as u32) << 2);
        // mode and stack selection
        self.st.ipsr = (psr & 0x1FF) as u16;
        self.st.spsel = ret.to_psp;
        self.update_sp_sel();
        self.st.r[13] = newsp;
        self.set_apsr_bits(psr, true, true);
        self.st.t = psr >> 24 & 1 != 0;
        self.st.it = ((((psr >> 10) & 0x3F) << 2) | ((psr >> 25) & 3)) as u8;
        self.st.monitor = None;
        self.st.event = true;
        self.st.pipe = 0;
        self.attn = true;
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-006
    /// SCR.SLEEPONEXIT: sleep on the return to Thread mode with no active exception (B1.5.19).
    fn sleep_on_exit<B: Bus>(&mut self, bus: &mut B, to_thread: bool) {
        if to_thread && self.active_count() == 0 && self.st.scb.scr & 2 != 0 {
            self.st.sleep = Sleep::OnExit;
            self.drop_regions();
            bus.sleep(Some(self.st.scb.scr & 4 != 0));
        }
    }

    // TRLC-LINKS: REQ-SIM-003, REQ-SIM-005
    /// ExecuteFPCheck (B1.6.3): CPACR check, lazy state preservation, FP context creation.
    pub(crate) fn fp_check<B: Bus>(&mut self, bus: &mut B) -> Result<(), Fault> {
        self.cpacr_check()?;
        if self.st.scb.fpccr & LSPACT != 0 {
            self.preserve_fp_state(bus)?;
        }
        if self.st.scb.fpccr & ASPEN != 0 && !self.st.fpca {
            self.st.fpscr = (self.st.fpscr & !(0x1F << 22)) | (self.st.scb.fpdscr & (0x1F << 22));
            self.st.fpca = true;
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-003, REQ-SIM-005
    /// The CPACR part of ExecuteFPCheck (B1.6.3): NOCP unless CP10/CP11 grant this access.
    fn cpacr_check(&mut self) -> Result<(), Fault> {
        let cp10 = (self.st.scb.cpacr >> 20) & 3;
        let cp11 = (self.st.scb.cpacr >> 22) & 3;
        if cp10 != cp11 || cp10 == 2 {
            self.diag(
                self.cur,
                None,
                format!("CPACR cp10/cp11 = {cp10}/{cp11} (UNPREDICTABLE): treated as no access"),
            );
            return Err(Fault::Nocp);
        }
        if cp10 == 0 || (cp10 == 1 && !self.privileged()) {
            return Err(Fault::Nocp);
        }
        Ok(())
    }

    /// PreserveFPState with TakePreserveFPException (B1.6.3).
    // TRLC-LINKS: REQ-SIM-005
    fn preserve_fp_state<B: Bus>(&mut self, bus: &mut B) -> Result<(), Fault> {
        let fpccr = self.st.scb.fpccr;
        let err = self.write_fp_frame(bus, fpccr);
        self.st.cycles += 17;
        let Some(is_bus) = err else {
            self.st.scb.fpccr &= !LSPACT;
            return Ok(());
        };
        self.lazy_fp_fault(bus, fpccr, is_bus)
    }

    // TRLC-LINKS: REQ-SIM-003, REQ-SIM-005
    /// Write S0-S15 and FPSCR to the lazy frame at FPCAR; on a fault, stop and say whether it
    /// was a bus error (true) or an MPU violation (false).
    fn write_fp_frame<B: Bus>(&mut self, bus: &mut B, fpccr: u32) -> Option<bool> {
        let attr = (fpccr & FPCCR_USER == 0, Kind::Stack, false);
        let base = self.st.scb.fpcar & !7;
        for i in 0..17u32 {
            let v = if i < 16 {
                self.st.s[i as usize]
            } else {
                self.st.fpscr
            };
            if let Err(f) = self.write_k(bus, (base + 4 * i, Size::B32, v), attr) {
                return Some(!matches!(f, Fault::MemData(_)));
            }
        }
        None
    }

    // TRLC-LINKS: REQ-SIM-005
    /// TakePreserveFPException (B1.6.3): pend MemManage/BusFault, or HardFault when not ready,
    /// or lock up.
    fn lazy_fp_fault<B: Bus>(
        &mut self,
        bus: &mut B,
        fpccr: u32,
        is_bus: bool,
    ) -> Result<(), Fault> {
        let (cfsr, mut exc, rdy) = if is_bus {
            (LSPERR, BUSFAULT, BFRDY)
        } else {
            (MLSPERR, MEMMANAGE, MMRDY)
        };
        self.st.scb.cfsr |= cfsr;
        if fpccr & rdy == 0 {
            self.st.scb.hfsr |= FORCED;
            exc = HARDFAULT;
        }
        if self.exec_prio() < 0 && fpccr & HFRDY == 0 {
            self.lockup_unknown_pc(bus);
            return Err(Fault::Stop);
        }
        self.set_pending(exc);
        Err(Fault::LazyFp { bus: is_bus })
    }
}

/// The core and FP words PopStack reads.
type Popped = ([u32; 8], [u32; 17]);

/// Where an exception return goes: the stack it pops and the frame's layout.
struct Return {
    to_psp: bool,
    frame: u32,
    basic: bool,
}

// TRLC-LINKS: REQ-SIM-005
/// The target an EXC_RETURN value encodes (B1.5.8): (to Thread mode, to PSP), None if reserved.
fn exc_return_mode(er: u32) -> Option<(bool, bool)> {
    match er & 0xF {
        0b0001 => Some((false, false)),
        0b1001 => Some((true, false)),
        0b1101 => Some((true, true)),
        _ => None,
    }
}
