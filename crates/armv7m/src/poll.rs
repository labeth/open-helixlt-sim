// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Polling-loop detection: lets the board skip time while firmware spins on a peripheral
//! status register.
//!
//! A loop qualifies when, between two arrivals at the same backward-branch target (the loop
//! head), the core made exactly one bus data read (same address, size and value as in the
//! previous iteration), no other data access at all (no store, no RAM or PPB access, no
//! exception), and all core registers, flags and ITSTATE at the head are identical to the
//! previous iteration. Then every further iteration is identical until the polled value
//! changes or an interrupt arrives, so the board, which knows when the peripheral can next
//! change, may skip whole iterations with [`Cpu::skip_poll`] and get exactly the state that
//! executing them would give (cycle counter, instruction count, timers).

use crate::bus::Size;
use crate::cpu::{Cpu, StopReason};

/// A detected polling loop.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct PollLoop {
    pub head_pc: u32,
    /// The polled address, access size and the value every iteration has read.
    pub addr: u32,
    pub size: Size,
    pub value: u32,
    /// Cycles per iteration.
    pub period: u64,
    /// Cycles from the loop head to the start of the read in each iteration.
    pub read_offset: u64,
    /// Instructions per iteration.
    pub instructions: u64,
}

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct PollState {
    pub on: bool,
    head: Option<u32>,
    head_cycles: u64,
    head_instret: u64,
    snap: [u32; 17],
    reads: u32,
    bad: bool,
    cur: Option<(u32, Size, u32, u64)>,
    prev: Option<(u32, Size, u32, u64, u64)>,
    confirms: u32,
    suppress: Option<u32>,
    pub found: Option<PollLoop>,
}

impl PollState {
    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-007
    /// The loop head `target` is reached again at cycle `now` (`instret` instructions): an
    /// iteration with a single read, no other access and unchanged registers that repeats the
    /// previous one (same read, same period) confirms the loop; the second confirmation reports
    /// it (once per head).
    fn iteration_end(
        &mut self,
        target: u32,
        (now, instret): (u64, u64),
        regs: &[u32; 17],
    ) -> Option<PollLoop> {
        let ok = !self.bad && self.reads == 1 && *regs == self.snap;
        let (Some((a, s, v, off)), true) = (self.cur, ok) else {
            self.confirms = 0;
            self.prev = None;
            return None;
        };
        let period = now - self.head_cycles;
        if self.prev == Some((a, s, v, off, period)) {
            self.confirms += 1;
        } else {
            self.confirms = 1;
            self.prev = Some((a, s, v, off, period));
        }
        if self.confirms < 2 || self.suppress == Some(target) {
            return None;
        }
        self.suppress = Some(target);
        Some(PollLoop {
            head_pc: target,
            addr: a,
            size: s,
            value: v,
            period,
            read_offset: off,
            instructions: instret - self.head_instret,
        })
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-007
    /// A backward branch to another head than the current one: no confirmation carries over,
    /// and a suppressed report of another head may be reported again.
    fn new_head(&mut self, target: u32) {
        self.confirms = 0;
        self.prev = None;
        if self.suppress.is_some() && self.suppress != Some(target) {
            self.suppress = None;
        }
    }
}

impl Cpu {
    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-007
    /// Enable or disable polling-loop detection (`StopReason::Polling`).
    pub fn set_poll_detect(&mut self, on: bool) {
        self.poll = PollState {
            on,
            ..Default::default()
        };
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-007
    /// The loop that made `step` stop with `StopReason::Polling` (PC is at its head).
    pub fn poll_loop(&self) -> Option<PollLoop> {
        self.poll.found
    }

    /// Skip whole iterations of the detected polling loop that end at or before the absolute
    /// core cycle `until` (also capped by the core's own next timer interrupt): the core stops
    /// at the loop head no later than `until`, and the next read happens, executed, at its
    /// real time. Returns the cycles skipped. Valid only right after `StopReason::Polling`
    /// with no state change since; the caller guarantees that the polled value cannot change
    /// and that no interrupt or event reaches this core before `until`.
    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-007
    pub fn skip_poll(&mut self, until: u64) -> u64 {
        let Some(pl) = self.poll.found else { return 0 };
        if self.st.r[15] != pl.head_pc || pl.period == 0 {
            return 0;
        }
        let lim = until.min(self.timer_deadline);
        let t0 = self.st.cycles;
        if t0 >= lim {
            return 0;
        }
        let n = (lim - t0) / pl.period;
        let skipped = n * pl.period;
        self.st.cycles += skipped;
        self.st.instret += n * pl.instructions;
        // the core is at the head again, at the time the executed iterations would leave it
        self.poll.head_cycles = self.st.cycles;
        self.poll.head_instret = self.st.instret;
        skipped
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-007
    fn poll_regs(&self) -> [u32; 17] {
        let mut v = [0u32; 17];
        v[..15].copy_from_slice(&self.st.r[..15]);
        v[15] = self.apsr();
        v[16] = self.st.it as u32 | ((self.st.t as u32) << 8) | ((self.st.ipsr as u32) << 16);
        v
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-007
    /// A taken backward branch to `target` (called from the branch helpers when enabled).
    #[cold]
    pub(crate) fn poll_branch(&mut self, target: u32) {
        let regs = self.poll_regs();
        let now = self.st.cycles;
        // the branch itself completes this iteration: count it
        let instret = self.st.instret + 1;
        let p = &mut self.poll;
        let report = if p.head == Some(target) {
            p.iteration_end(target, (now, instret), &regs)
        } else {
            p.new_head(target);
            None
        };
        p.head = Some(target);
        p.head_cycles = now;
        p.head_instret = instret;
        p.snap = regs;
        p.reads = 0;
        p.bad = false;
        p.cur = None;
        if let Some(r) = report {
            p.found = Some(r);
            self.stop = Some(StopReason::Polling);
            self.attn = true;
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-007
    /// A taken backward branch to `target` that compiled code has already completed
    /// (instruction counted).
    #[cfg(feature = "jit")]
    #[cold]
    pub(crate) fn poll_branch_done(&mut self, target: u32) {
        self.st.instret -= 1;
        self.poll_branch(target);
        self.st.instret += 1;
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-007
    /// A bus data read (called when detection is enabled).
    #[cold]
    pub(crate) fn poll_read(&mut self, (addr, size, v): (u32, Size, u32), at: u64) {
        let p = &mut self.poll;
        p.reads += 1;
        if p.reads == 1 {
            p.cur = Some((addr, size, v, at.saturating_sub(p.head_cycles)));
        }
    }

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-007
    /// Any other data access or an exception spoils the current iteration.
    #[cold]
    pub(crate) fn poll_spoil(&mut self) {
        self.poll.bad = true;
    }
}
