// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Debug events from the FPB/BPU and DWT comparators (Armv7-M ARM C1.5, C1.8.1, C1.11;
//! Armv6-M ARM C1.5, C1.7, C1.8), and the debugger-side hardware breakpoint/watchpoint
//! allocation a probe performs (gdb `Z1`..`Z4`).
//!
//! Instruction address comparators (FPB/BPU breakpoints, DWT PC match) are turned into entries
//! of the core's hook map whenever their registers change, so matching costs nothing while
//! no comparator is enabled; blocks never span a hooked address. Data address and data value
//! comparators route every data access through the slow path while one is enabled.
//!
//! Routing of a debug event (C1.5): with DHCSR.C_DEBUGEN set the core halts (`step` returns
//! `StopReason::Breakpoint` before the instruction for a breakpoint, `StopReason::Watchpoint`
//! after the instruction for a data watchpoint, `StopReason::Halted` after it for a PC
//! match); otherwise a breakpoint is taken as BKPT is (DebugMonitor, else HardFault/lockup),
//! and a watchpoint pends DebugMonitor when that is enabled and of sufficient priority, or is
//! ignored.

use crate::bus::{Bus, Kind, Size};
use crate::cpu::{Cpu, Fault, StopReason};
use crate::exc::DEBUGMON;

/// Hook map bits.
pub(crate) const H_HOOK: u8 = 1;
pub(crate) const H_SWBP: u8 = 2;
pub(crate) const H_FPB: u8 = 4;
pub(crate) const H_DWTPC: u8 = 8;
/// Count executions (`Cpu::add_pc_count`): noted, never stops the core.
pub(crate) const H_COUNT: u8 = 16;
/// The hook bits the debug units (FPB, DWT PC comparators) own.
pub(crate) const H_DEBUG: u8 = H_FPB | H_DWTPC;

const DFSR_BKPT: u32 = 1 << 1;
const DFSR_DWTTRAP: u32 = 1 << 2;
const C_DEBUGEN: u32 = 1;
const C_HALT: u32 = 1 << 1;
const TRCENA: u32 = 1 << 24;
const MON_EN: u32 = 1 << 16;
const MON_PEND: u32 = 1 << 17;
const MATCHED: u32 = 1 << 24;

/// Largest range a DWT PC-match comparator is modelled for (bytes): each halfword becomes a
/// hook entry.
const PC_MATCH_MAX: u32 = 1 << 12;
/// Largest DWT_MASK value the debugger-side allocation uses (32 KiB ranges).
const WATCH_MASK_MAX: u32 = 15;

impl Cpu {
    // TRLC-LINKS: REQ-SIM-043
    /// Halting debug enabled (DHCSR.C_DEBUGEN), as a debugger sets it on connect.
    pub fn halting_debug(&self) -> bool {
        self.st.scb.dhcsr & C_DEBUGEN != 0
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Set or clear DHCSR.C_DEBUGEN (a debugger connecting or disconnecting).
    pub fn set_halting_debug(&mut self, on: bool) {
        if on {
            self.st.scb.dhcsr |= C_DEBUGEN;
        } else {
            self.st.scb.dhcsr &= !(C_DEBUGEN | C_HALT);
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    fn fpb_code(&self) -> usize {
        self.cfg.fpb_code as usize
    }

    // TRLC-LINKS: REQ-SIM-043
    fn dwt_n(&self) -> usize {
        self.cfg.dwt_comps as usize
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Instruction addresses an FPB/BPU comparator breaks on.
    fn fpb_addrs(&self, n: usize) -> [Option<u32>; 2] {
        let c = self.st.fpb[2 + n];
        if self.st.fpb[0] & 1 == 0 || c & 1 == 0 {
            return [None, None];
        }
        let base = c & 0x1FFF_FFFC;
        let r = c >> 30;
        [
            (r & 1 != 0).then_some(base),
            (r & 2 != 0).then_some(base | 2),
        ]
    }

    // TRLC-LINKS: REQ-SIM-043
    /// DWT comparator `n` is an instruction address (PC match) watchpoint: its range.
    fn dwt_pc_range(&self, n: usize) -> Option<(u32, u32)> {
        let [comp, mask, func] = self.st.dwt.cmp[n];
        if self.st.scb.demcr & TRCENA == 0 || func & 0xF != 4 || func & 0x180 != 0 {
            return None;
        }
        let m = mask & 0x1F;
        let lo = comp & !((1u64 << m) as u32).wrapping_sub(1);
        Some((lo, 1u32 << m))
    }

    // TRLC-LINKS: REQ-SIM-043
    /// DWT comparator `n` watches data accesses (address or value comparison).
    fn dwt_data(&self, n: usize) -> bool {
        let f = self.st.dwt.cmp[n][2];
        self.st.scb.demcr & TRCENA != 0 && matches!(f & 0xF, 5..=7) && f & 0x80 == 0
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Recompute the hook entries of the instruction comparators and the data-watch flag after
    /// a write to FP_CTRL, FP_COMPn, DWT_COMPn/MASKn/FUNCTIONn or DEMCR.
    pub(crate) fn debug_units_changed(&mut self) {
        let mut want: Vec<(u32, u8)> = Vec::new();
        self.fpb_hooks(&mut want);
        let data = self.dwt_hooks(&mut want);
        if self.apply_debug_hooks(want) {
            self.flush_code_cache();
        }
        self.dwt_watch = data;
        self.update_slow_mem();
    }

    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-009
    /// The hook entries the FPB instruction comparators want; reports an enabled remap.
    fn fpb_hooks(&mut self, want: &mut Vec<(u32, u8)>) {
        let enabled = self.st.fpb[0] & 1 != 0;
        let mut remap = false;
        for n in 0..self.fpb_code().min(8) {
            want.extend(self.fpb_addrs(n).into_iter().flatten().map(|a| (a, H_FPB)));
            let c = self.st.fpb[2 + n];
            remap |= enabled && c & 1 != 0 && c >> 30 == 0;
        }
        let lit = self.fpb_code()..(self.fpb_code() + self.cfg.fpb_lit as usize).min(8);
        remap |= lit
            .into_iter()
            .any(|n| enabled && self.st.fpb[2 + n] & 1 != 0);
        if remap {
            self.diag(
                self.cur,
                Some(0xE000_2000),
                "FPB flash patch remap enabled: remapping not modelled (comparator ignored)".into(),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The hook entries the DWT PC comparators want; returns whether a data comparator is on.
    fn dwt_hooks(&mut self, want: &mut Vec<(u32, u8)>) -> bool {
        let mut data = false;
        for n in 0..self.dwt_n() {
            self.dwt_pc_hooks(n, want);
            data |= self.dwt_data(n);
            self.check_dwt_function(n);
        }
        data
    }

    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-009
    /// The hook entries of DWT comparator `n` if it matches PCs (larger ranges are reported).
    fn dwt_pc_hooks(&mut self, n: usize, want: &mut Vec<(u32, u8)>) {
        let Some((lo, len)) = self.dwt_pc_range(n) else {
            return;
        };
        if len > PC_MATCH_MAX {
            self.diag(
                self.cur,
                Some(0xE000_1028 + 16 * n as u32),
                format!("DWT PC match over {len} bytes: not modelled"),
            );
            return;
        }
        want.extend((0..len.div_ceil(2)).map(|k| (lo.wrapping_add(2 * k), H_DWTPC)));
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Report a DWT comparator function that is not modelled.
    fn check_dwt_function(&mut self, n: usize) {
        let f = self.st.dwt.cmp[n][2];
        let unmodelled = f & 0x80 != 0 || f & 0xF > 7;
        if self.st.scb.demcr & TRCENA != 0 && f & 0xF != 0 && unmodelled {
            self.diag(
                self.cur,
                Some(0xE000_1028 + 16 * n as u32),
                "DWT comparator function (trace, CMPMATCH or cycle match) not modelled".into(),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Make the FPB/DWT bits of the hook map those of `want`; true if any entry changed.
    fn apply_debug_hooks(&mut self, want: Vec<(u32, u8)>) -> bool {
        let old: Vec<(u32, u8)> = self
            .hooks
            .iter()
            .filter(|(_, &b)| b & H_DEBUG != 0)
            .map(|(&a, &b)| (a, b & H_DEBUG))
            .collect();
        let mut new: std::collections::BTreeMap<u32, u8> = std::collections::BTreeMap::new();
        for (a, b) in want {
            *new.entry(a).or_default() |= b;
        }
        let mut changed = false;
        for (a, b) in &old {
            if new.get(a) != Some(b) {
                changed = true;
                self.clear_debug_hook(*a);
            }
        }
        for (a, b) in new {
            changed |= self.set_debug_hook(a, b);
        }
        changed
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Clear the FPB/DWT bits of the hook entry at `a` (removing an empty entry).
    fn clear_debug_hook(&mut self, a: u32) {
        let e = self.hooks.get_mut(&a).unwrap();
        *e &= !H_DEBUG;
        if *e == 0 {
            self.hooks.remove(&a);
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Set the FPB/DWT bits of the hook entry at `a` to `b`; true if they changed.
    fn set_debug_hook(&mut self, a: u32, b: u8) -> bool {
        let e = self.hooks.entry(a).or_default();
        if *e & H_DEBUG == b {
            return false;
        }
        *e = (*e & !H_DEBUG) | b;
        true
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The instruction at `pc` has an entry in the hook map: handle it before the
    /// instruction. Returns true when the instruction must not execute now.
    pub(crate) fn hook_at<B: Bus>(&mut self, bus: &mut B, pc: u32) -> bool {
        let bits = self.hooks.get(&pc).copied().unwrap_or(0);
        if bits & H_DWTPC != 0 {
            self.dwt_pc_match(pc);
        }
        if self.skip_hook == Some(pc) {
            // resuming from a stop here: execute the instruction once
            self.count_pc(bits, pc);
            return false;
        }
        if bits & (H_HOOK | H_SWBP) != 0 {
            let reason = if bits & H_SWBP != 0 {
                StopReason::Breakpoint(pc)
            } else {
                StopReason::PcHook(pc)
            };
            self.stop_before(pc, reason);
            return true;
        }
        if bits & H_FPB != 0 && (0..self.fpb_code()).any(|n| self.fpb_addrs(n).contains(&Some(pc)))
        {
            self.fpb_break(bus, pc);
            return true;
        }
        self.count_pc(bits, pc);
        false
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The instruction at `pc` executes now: note it if its executions are counted.
    fn count_pc(&mut self, bits: u8, pc: u32) {
        if bits & H_COUNT != 0 {
            self.pc_counted.push((pc, self.st.cycles));
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// DWT PC comparators matching `pc` set MATCHED and raise a watchpoint event
    /// (asynchronous: taken after this instruction).
    fn dwt_pc_match(&mut self, pc: u32) {
        for n in 0..self.dwt_n() {
            let hit = self
                .dwt_pc_range(n)
                .is_some_and(|(lo, len)| pc.wrapping_sub(lo) < len);
            if hit {
                self.st.dwt.cmp[n][2] |= MATCHED;
                self.watch_event(StopReason::Halted(pc));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Stop before the instruction at `pc`, executing it once on resume.
    fn stop_before(&mut self, pc: u32, reason: StopReason) {
        self.stop = Some(reason);
        self.attn = true;
        self.skip_hook = Some(pc);
    }

    // TRLC-LINKS: REQ-SIM-043
    /// An FPB breakpoint at `pc`: halt under halting debug, else as BKPT (DebugMonitor, else
    /// HardFault or lockup, C1.5).
    fn fpb_break<B: Bus>(&mut self, bus: &mut B, pc: u32) {
        if self.halting_debug() {
            self.st.scb.dfsr |= DFSR_BKPT;
            self.st.scb.dhcsr |= C_HALT;
            self.stop_before(pc, StopReason::Breakpoint(pc));
        } else {
            self.raise_fault(bus, Fault::Bkpt);
        }
    }
    // TRLC-LINKS: REQ-SIM-043
    /// A watchpoint debug event (asynchronous: the current instruction completes).
    fn watch_event(&mut self, halt: StopReason) {
        if self.halting_debug() {
            self.st.scb.dfsr |= DFSR_DWTTRAP;
            self.st.scb.dhcsr |= C_HALT;
            self.stop.get_or_insert(halt);
            self.attn = true;
        } else if self.cfg.v7()
            && self.st.scb.demcr & MON_EN != 0
            && self.group(self.exc_prio(DEBUGMON)) < self.exec_prio()
        {
            self.st.scb.dfsr |= DFSR_DWTTRAP;
            self.st.scb.demcr |= MON_PEND;
            self.set_pending(DEBUGMON);
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// A completed data access (slow path, while a DWT data comparator is enabled).
    #[cold]
    pub(crate) fn dwt_access(
        &mut self,
        (addr, size, value): (u32, Size, u32),
        write: bool,
        kind: Kind,
    ) {
        if matches!(kind, Kind::Vector | Kind::Debug | Kind::Fetch) {
            return;
        }
        let n = size.bytes();
        // ARM permits terminating the comparison at the word boundary; this one does not.
        let acc = DataAccess {
            a0: addr as u64,
            a1: addr as u64 + n as u64 - 1,
            n,
            value,
            write,
        };
        let mut hit = false;
        for c in 0..self.dwt_n() {
            if self.dwt_matches(c, &acc) {
                self.st.dwt.cmp[c][2] |= MATCHED;
                hit = true;
            }
        }
        if hit {
            self.watch_event(StopReason::Watchpoint(addr));
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Whether data comparator `c` matches the access (C1.8.1 DataAddressMatch,
    /// DataValueMatch optionally linked to an address comparator).
    fn dwt_matches(&self, c: usize, acc: &DataAccess) -> bool {
        let func = self.st.dwt.cmp[c][2];
        if !self.dwt_data(c) || !dir_matches(func, acc.write) {
            return false;
        }
        if func & 0x100 == 0 {
            return self.dwt_addr_match(c, acc.a0, acc.a1);
        }
        let link = ((func >> 12) & 0xF) as usize;
        let linked = link != c && link < self.dwt_n();
        value_matches(func, self.st.dwt.cmp[c][0], acc)
            && (!linked || self.dwt_addr_match(link, acc.a0, acc.a1))
    }
    // TRLC-LINKS: REQ-SIM-043
    fn dwt_addr_match(&self, c: usize, a0: u64, a1: u64) -> bool {
        let [comp, mask, _] = self.st.dwt.cmp[c];
        let lo = (comp & !((1u64 << (mask & 0x1F)) as u32).wrapping_sub(1)) as u64;
        let hi = lo + ((1u64 << (mask & 0x1F)) - 1);
        a0 <= hi && a1 >= lo
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Insert or remove a hardware breakpoint the way a debug probe does: program a free
    /// FPB/BPU comparator (and enable the unit and halting debug). False when the address is
    /// outside the Code region or no comparator is free, as on silicon.
    pub fn hw_breakpoint(&mut self, addr: u32, insert: bool) -> bool {
        let a = addr & !1;
        if a >= 0x2000_0000 || self.fpb_code() == 0 {
            return false;
        }
        let half = if a & 2 != 0 { 2u32 } else { 1 };
        let val = (half << 30) | (a & 0x1FFF_FFFC) | 1;
        let free = (0..self.fpb_code()).find(|&n| self.st.fpb[2 + n] & 1 == 0);
        let same = (0..self.fpb_code()).find(|&n| self.st.fpb[2 + n] == val);
        if insert {
            if same.is_some() {
                return true;
            }
            let Some(n) = free else { return false };
            self.st.fpb[2 + n] = val;
            self.st.fpb[0] |= 1;
            self.set_halting_debug(true);
        } else {
            let Some(n) = same else { return false };
            self.st.fpb[2 + n] = 0;
        }
        self.debug_units_changed();
        true
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Insert or remove a hardware watchpoint on `range` = (addr, len), i.e. [addr, addr+len),
    /// the way a debug probe does: one DWT comparator with an address mask, so `len` must be a
    /// power of two and `addr` aligned to it. kind: 1 write, 2 read, 3 access. False when that
    /// is not possible.
    pub fn hw_watchpoint(&mut self, range: (u32, u32), kind: u8, insert: bool) -> bool {
        let (addr, len) = range;
        let Some((mask, func)) = watch_encoding(addr, len, kind) else {
            return false;
        };
        let n = self.dwt_n();
        let same = (0..n).find(|&c| {
            let [comp, m, f] = self.st.dwt.cmp[c];
            comp == addr && m == mask && f & 0x1FF == func
        });
        let done = match (insert, same) {
            (true, Some(_)) => return true,
            (true, None) => self.watch_insert([addr, mask, func]),
            (false, Some(c)) => {
                self.st.dwt.cmp[c] = [0, 0, 0];
                true
            }
            (false, None) => false,
        };
        if done {
            self.debug_units_changed();
        }
        done
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Program a free DWT comparator with `cmp` (and enable trace and halting debug); false
    /// when none is free.
    fn watch_insert(&mut self, cmp: [u32; 3]) -> bool {
        let n = self.dwt_n();
        let Some(c) = (0..n).find(|&c| self.st.dwt.cmp[c][2] & 0xF == 0) else {
            return false;
        };
        self.st.dwt.cmp[c] = cmp;
        self.st.scb.demcr |= TRCENA;
        self.set_halting_debug(true);
        true
    }

    // TRLC-LINKS: REQ-SIM-043
    /// DWT_FUNCTIONn read: MATCHED clears on read (C1.8.17).
    pub(crate) fn dwt_function_read(&mut self, n: usize) -> u32 {
        let v = self.st.dwt.cmp[n][2];
        self.st.dwt.cmp[n][2] &= !MATCHED;
        v
    }
}

/// A completed data access as the DWT data comparators see it.
struct DataAccess {
    /// First and last byte address.
    a0: u64,
    a1: u64,
    /// Size in bytes.
    n: u32,
    value: u32,
    write: bool,
}

// TRLC-LINKS: REQ-SIM-043
/// Whether DWT function `func` watches accesses in this direction (5 reads, 6 writes, 7 both).
fn dir_matches(func: u32, write: bool) -> bool {
    match func & 0xF {
        5 => !write,
        6 => write,
        _ => true,
    }
}

// TRLC-LINKS: REQ-SIM-043
/// DataValueMatch (C1.8.1) of the access against `comp` at the DATAVSIZE of `func`.
fn value_matches(func: u32, comp: u32, acc: &DataAccess) -> bool {
    let (n, value) = (acc.n, acc.value);
    match ((func >> 10) & 3, n) {
        (0, _) => (0..n).any(|k| (value >> (8 * k)) as u8 == comp as u8),
        (1, 2) | (1, 4) => (0..n - 1).any(|k| (value >> (8 * k)) as u16 == comp as u16),
        (2, 4) => value == comp,
        _ => false,
    }
}

// TRLC-LINKS: REQ-SIM-043
/// DWT MASK and FUNCTION of a watchpoint on [addr, addr+len) of kind 1 write, 2 read,
/// 3 access; None when one comparator cannot do it (`len` a power of two, `addr` aligned).
fn watch_encoding(addr: u32, len: u32, kind: u8) -> Option<(u32, u32)> {
    let len = len.max(1);
    if !len.is_power_of_two() || addr & (len - 1) != 0 || !(1..=3).contains(&kind) {
        return None;
    }
    let mask = len.trailing_zeros();
    if mask > WATCH_MASK_MAX {
        return None;
    }
    let func = match kind {
        1 => 6,
        2 => 5,
        _ => 7,
    };
    Some((mask, func))
}
