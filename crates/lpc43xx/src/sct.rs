// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! State Configurable Timer (UM10503 ch. 29): the register file and the unified 32-bit counter
//! with match-driven events.
//!
//! Modelled: the unified 32-bit counter or the two 16-bit L/H counters (UNIFY = 0; events
//! belong to a half by HEVENT, matches/captures/states use the half's 16 bits), the bus clock
//! (CLKMODE 0), prescaler, unidirectional and
//! bidirectional counting, LIMIT/HALT/STOP/START event sets, AUTOLIMIT (match 0), match reload
//! at the limit, events from match conditions in the current state (EVSTATEMSK), state changes
//! (STATELD/STATEV), outputs set/clear with conflict resolution (RES), captures, event flags and
//! interrupt, DMA request flags, input-conditioned events (CTIN from the GIMA). Reported as not
//! modelled: input-clocked modes, output-conditioned events.

use crate::bus::{lane_merge, lane_read, Access, Peripheral};
use crate::diag::Diag;
use sim_core::clock::Clock;
use sim_core::Ps;

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Sct {
    config: u32,
    ctrl: u32,
    limit: u32,
    halt: u32,
    stop: u32,
    start: u32,
    count: u32,
    state: u32,
    regmode: u32,
    output: u32,
    outputdirctrl: u32,
    res: u32,
    dmareq: [u32; 2],
    even: u32,
    evflag: u32,
    conen: u32,
    conflag: u32,
    mat: [u32; 16],
    matrel: [u32; 16],
    evstatemsk: [u32; 16],
    evctrl: [u32; 16],
    outset: [u32; 16],
    outclr: [u32; 16],
    clock: Option<Clock>,
    /// Per half (L or unified = 0, H = 1).
    at_cycle: [u64; 2],
    pc: [u32; 2],
    /// The next count clears (unidirectional limit).
    reset_pending: [bool; 2],
    dma_flag: [bool; 2],
    warned: bool,
    /// SCT inputs CTIN_0..7 (from the GIMA).
    inputs: u32,
    diag: Diag,
}

impl Sct {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(diag: Diag) -> Self {
        Sct {
            config: 0x0000_7E00,
            ctrl: 0x0004_0004,
            limit: 0,
            halt: 0,
            stop: 0,
            start: 0,
            count: 0,
            state: 0,
            regmode: 0,
            output: 0,
            outputdirctrl: 0,
            res: 0,
            dmareq: [0; 2],
            even: 0,
            evflag: 0,
            conen: 0,
            conflag: 0,
            mat: [0; 16],
            matrel: [0; 16],
            evstatemsk: [0; 16],
            evctrl: [0; 16],
            outset: [0; 16],
            outclr: [0; 16],
            clock: None,
            at_cycle: [0; 2],
            pc: [0; 2],
            reset_pending: [false; 2],
            dma_flag: [false; 2],
            warned: false,
            inputs: 0,
            diag,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self, now: Ps) {
        let (c, d) = (self.clock, self.diag.clone());
        *self = Sct::new(d);
        self.clock = c;
        let cyc = c.map_or(0, |c| c.edges_by(now));
        self.at_cycle = [cyc; 2];
    }
    // TRLC-LINKS: REQ-SIM-012
    /// CLK_M4_SCT.
    pub fn set_clock(&mut self, now: Ps, hz: Option<u64>) {
        if self.clock.map(|c| c.hz) == hz {
            return;
        }
        self.advance(now);
        self.clock = hz.map(Clock::new);
        let cyc = self.clock.map_or(0, |c| c.edges_by(now));
        self.at_cycle = [cyc; 2];
    }

    // TRLC-LINKS: REQ-SIM-008
    fn unified(&self) -> bool {
        self.config & 1 != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Halves in use: the unified counter (0) or L (0) and H (1).
    fn halves(&self) -> usize {
        if self.unified() {
            1
        } else {
            2
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    fn sh(h: usize) -> u32 {
        16 * h as u32
    }
    // TRLC-LINKS: REQ-SIM-008
    fn ctl(&self, h: usize) -> u32 {
        (self.ctrl >> Self::sh(h)) & 0xFFFF
    }
    // TRLC-LINKS: REQ-SIM-008
    fn set_ctl_bits(&mut self, h: usize, bits: u32, on: bool) {
        let b = bits << Self::sh(h);
        if on {
            self.ctrl |= b;
        } else {
            self.ctrl &= !b;
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    fn wmask(&self) -> u32 {
        if self.unified() {
            u32::MAX
        } else {
            0xFFFF
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Event mask field of LIMIT/HALT/STOP/START for half h (L = bits 15:0, H = 31:16).
    fn evmask(&self, reg: u32, h: usize) -> u32 {
        if self.unified() {
            reg & 0xFFFF
        } else {
            (reg >> Self::sh(h)) & 0xFFFF
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    fn get_count(&self, h: usize) -> u32 {
        if self.unified() {
            self.count
        } else {
            (self.count >> Self::sh(h)) & 0xFFFF
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    fn set_count(&mut self, h: usize, v: u32) {
        if self.unified() {
            self.count = v;
        } else {
            let s = Self::sh(h);
            self.count = (self.count & !(0xFFFF << s)) | ((v & 0xFFFF) << s);
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    fn get_state(&self, h: usize) -> u32 {
        (self.state >> Self::sh(h)) & 0x1F
    }
    // TRLC-LINKS: REQ-SIM-008
    fn set_state(&mut self, h: usize, v: u32) {
        let s = Self::sh(h);
        self.state = (self.state & !(0x1F << s)) | ((v & 0x1F) << s);
    }
    // TRLC-LINKS: REQ-SIM-008
    fn matchv(&self, m: usize, h: usize) -> u32 {
        if self.unified() {
            self.mat[m]
        } else {
            (self.mat[m] >> Self::sh(h)) & 0xFFFF
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Events belonging to half h (HEVENT, Table 736; all events when unified).
    fn event_half(&self, e: usize) -> usize {
        if self.unified() {
            0
        } else {
            ((self.evctrl[e] >> 4) & 1) as usize
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    fn running(&self, h: usize) -> bool {
        self.config & 6 == 0 && self.ctl(h) & 6 == 0
    }
    // TRLC-LINKS: REQ-SIM-008
    fn bidir(&self, h: usize) -> bool {
        self.ctl(h) & (1 << 4) != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    fn down(&self, h: usize) -> bool {
        self.ctl(h) & 1 != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    fn pre(&self, h: usize) -> u32 {
        (self.ctl(h) >> 5) & 0xFF
    }
    // TRLC-LINKS: REQ-SIM-008
    fn autolimit(&self, h: usize) -> bool {
        self.config & (1 << (17 + h)) != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        self.evflag & self.even != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn dma_req(&self, n: usize) -> bool {
        self.dma_flag[n]
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn dma_done(&mut self, n: usize) {
        self.dma_flag[n] = false;
    }
    // TRLC-LINKS: REQ-SIM-008
    /// SCT outputs CTOUT_0..15.
    pub fn outputs(&self) -> u32 {
        self.output
    }

    // TRLC-LINKS: REQ-SIM-008
    fn enabled_in_state(&self, e: usize) -> bool {
        let h = self.event_half(e);
        self.evstatemsk[e] >> self.get_state(h) & 1 != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Events of half h whose match condition holds at counter value v.
    fn events_at(&self, h: usize, v: u32) -> u32 {
        (0..16)
            .filter(|&e| self.event_live(e, h) && self.match_fires(e, h, v))
            .fold(0, |f, e| f | 1 << e)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Event e belongs to half h and is enabled in its current state.
    fn event_live(&self, e: usize, h: usize) -> bool {
        self.event_half(e) == h && self.enabled_in_state(e)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Event e's match register (in match mode) equals v.
    fn match_hit(&self, e: usize, h: usize, v: u32) -> bool {
        let m = (self.evctrl[e] & 0xF) as usize;
        self.regmode >> m & 1 == 0 && self.matchv(m, h) == v
    }

    // TRLC-LINKS: REQ-SIM-008
    /// COMBMODE (Table 736): MATCH or OR fire on the match; AND also needs the I/O level.
    fn match_fires(&self, e: usize, h: usize, v: u32) -> bool {
        let c = self.evctrl[e];
        match (c >> 12) & 3 {
            0 | 1 => self.match_hit(e, h, v),
            // AND: the match together with an I/O level condition.
            3 => self.match_hit(e, h, v) && self.io_level(c),
            _ => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// I/O level condition of an event control word (IOCOND LOW/HIGH), Table 736.
    fn io_level(&self, c: u32) -> bool {
        let sel = (c >> 6) & 0xF;
        let lvl = if c & (1 << 5) != 0 {
            self.output >> sel & 1 != 0
        } else {
            self.inputs >> sel & 1 != 0
        };
        match (c >> 10) & 3 {
            0 => !lvl,
            3 => lvl,
            _ => false,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Events configured with an I/O condition (the chip routes inputs only when needed).
    pub fn io_used(&self) -> bool {
        self.evctrl.iter().any(|c| (c >> 12) & 3 != 1) && self.evstatemsk.iter().any(|m| *m != 0)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The SCT inputs changed (GIMA CTIN outputs). Events whose I/O condition becomes true fire
    /// now: RISE/FALL on the edge, LOW/HIGH on entering the level (a held level is not re-fired
    /// every clock in this model).
    pub fn set_inputs(&mut self, now: Ps, v: u32) {
        self.advance(now);
        let old = self.inputs;
        self.inputs = v & 0xFF;
        if old == self.inputs {
            return;
        }
        for h in 0..self.halves() {
            if self.ctl(h) & 4 != 0 {
                continue;
            }
            let f = (0..16)
                .filter(|&e| self.event_live(e, h) && self.input_fires(e, h, old))
                .fold(0u32, |f, e| f | 1 << e);
            if f != 0 {
                self.apply_events(h, f, false);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Event e fires on the input change from `old` (input-conditioned, IOSEL changed level).
    fn input_fires(&self, e: usize, h: usize, old: u32) -> bool {
        let c = self.evctrl[e];
        let sel = (c >> 6) & 0xF;
        let (was, is) = (old >> sel & 1 != 0, self.inputs >> sel & 1 != 0);
        if c & (1 << 5) != 0 || was == is {
            return false;
        }
        let cond = io_cond_entered(c, is);
        match (c >> 12) & 3 {
            0 | 2 => cond,
            3 => cond && self.match_hit(e, h, self.get_count(h)),
            _ => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Match values that could fire an event of half h in its current state (plus match 0 for
    /// AUTOLIMIT).
    fn interesting(&self, h: usize) -> ([u32; 17], usize) {
        let mut v = [0u32; 17];
        let mut n = 0;
        for e in 0..16 {
            if self.event_half(e) == h
                && self.enabled_in_state(e)
                && (self.evctrl[e] >> 12) & 3 != 2
            {
                v[n] = self.matchv((self.evctrl[e] & 0xF) as usize, h);
                n += 1;
            }
        }
        if self.autolimit(h) {
            v[n] = self.matchv(0, h);
            n += 1;
        }
        (v, n)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Counts until half h's counter reaches one of the interesting values (1 ..).
    fn counts_to_event(&self, h: usize) -> u64 {
        let span = self.wmask() as u64 + 1;
        let cnt = self.get_count(h);
        let mut best = u64::MAX;
        let (vals, n) = self.interesting(h);
        for &t in &vals[..n] {
            let d = if self.reset_pending[h] {
                1 + t as u64
            } else if self.down(h) {
                (cnt.wrapping_sub(t) & self.wmask()) as u64
            } else {
                (t.wrapping_sub(cnt) & self.wmask()) as u64
            };
            best = best.min(if d == 0 && !self.reset_pending[h] {
                span
            } else {
                d
            });
        }
        best
    }

    // TRLC-LINKS: REQ-SIM-008
    fn step_plain(&mut self, h: usize, k: u64) {
        if k == 0 {
            return;
        }
        let w = self.wmask();
        let c = self.get_count(h);
        let v = if self.reset_pending[h] {
            self.reset_pending[h] = false;
            (k - 1) as u32
        } else if self.down(h) {
            c.wrapping_sub(k as u32)
        } else {
            c.wrapping_add(k as u32)
        };
        self.set_count(h, v & w);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// One count of half h with event processing.
    fn count_once(&mut self, h: usize) {
        self.step_plain(h, 1);
        let c = self.get_count(h);
        let fired = self.events_at(h, c);
        let auto = self.autolimit(h) && c == self.matchv(0, h);
        if fired != 0 || auto {
            self.apply_events(h, fired, auto);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn apply_events(&mut self, h: usize, fired: u32, auto_limit: bool) {
        self.evflag |= fired;
        self.apply_outputs(fired);
        self.apply_captures(h, fired);
        self.apply_state(h, fired);
        for n in 0..2 {
            self.dma_flag[n] |= self.dmareq[n] & fired != 0;
        }
        self.apply_control(h, fired, auto_limit);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Outputs (OUTPUTSET/OUTPUTCLR with RES conflict resolution, Tables 724, 737).
    fn apply_outputs(&mut self, fired: u32) {
        for j in 0..16 {
            let sc = (self.outset[j] & fired != 0, self.outclr[j] & fired != 0);
            if sc == (true, true) {
                self.conflag |= 1 << j;
            }
            self.output = self.output_after(j, sc);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Output j after a set and/or clear request (a conflict resolved by RES).
    fn output_after(&self, j: usize, sc: (bool, bool)) -> u32 {
        let bit = 1u32 << j;
        let act = match sc {
            (true, false) => 1,
            (false, true) => 2,
            (true, true) => (self.res >> (2 * j)) & 3,
            _ => 0,
        };
        match act {
            1 => self.output | bit,
            2 => self.output & !bit,
            3 => self.output ^ bit,
            _ => self.output,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Captures (REGMODE bit = 1, CAPCTRL = MATCHREL slot), into this half.
    fn apply_captures(&mut self, h: usize, fired: u32) {
        for r in 0..16 {
            if self.regmode >> r & 1 != 0 && self.matrel[r] & fired != 0 {
                self.mat[r] = self.merge_half(self.mat[r], self.count, h);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// State change: the highest numbered firing event decides (STATELD/STATEV).
    fn apply_state(&mut self, h: usize, fired: u32) {
        let Some(e) = (0..16).rev().find(|e| fired >> e & 1 != 0) else {
            return;
        };
        let c = self.evctrl[e];
        let v = (c >> 15) & 0x1F;
        let st = if c & (1 << 14) != 0 {
            v
        } else {
            (self.get_state(h) + v) & 0x1F
        };
        self.set_state(h, st);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// LIMIT (or AUTOLIMIT), HALT, STOP and START event sets of half h.
    fn apply_control(&mut self, h: usize, fired: u32, auto_limit: bool) {
        if self.evmask(self.limit, h) & fired != 0 || auto_limit {
            self.at_limit(h);
        }
        if self.evmask(self.halt, h) & fired != 0 {
            self.set_ctl_bits(h, 4, true);
        }
        if self.evmask(self.stop, h) & fired != 0 {
            self.set_ctl_bits(h, 2, true);
        }
        if self.evmask(self.start, h) & fired != 0 {
            self.set_ctl_bits(h, 2, false);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// `new` in place of `old` for half h (the whole word when unified).
    fn merge_half(&self, old: u32, new: u32, h: usize) -> u32 {
        if self.unified() {
            return new;
        }
        let m = 0xFFFF << Self::sh(h);
        (old & !m) | (new & m)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn at_limit(&mut self, h: usize) {
        // Match reload at the limit unless NORELOAD_L/H (Table 712 bits 7, 8).
        if self.config & (1 << (7 + h)) == 0 {
            self.reload_matches(h);
        }
        if self.bidir(h) {
            self.set_ctl_bits(h, 1, true); // start counting down
        } else {
            self.reset_pending[h] = true;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// MATCHn from MATCHRELn for the registers in match mode (half h).
    fn reload_matches(&mut self, h: usize) {
        for r in 0..16 {
            if self.regmode >> r & 1 == 0 {
                self.mat[r] = self.merge_half(self.mat[r], self.matrel[r], h);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn advance(&mut self, now: Ps) {
        for h in 0..self.halves() {
            self.advance_half(h, now);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn advance_half(&mut self, h: usize, now: Ps) {
        let Some(clk) = self.clock else { return };
        let target = clk.edges_by(now);
        if self.config & 6 != 0 && !self.warned {
            self.warned = true;
            self.diag.unimpl(
                clk.cycles_to_ps(self.at_cycle[h]),
                "SCT",
                "input-clocked modes (CLKMODE != 0) not modelled",
            );
        }
        for _ in 0..1_000_000 {
            if !self.step_half(h, target) {
                return;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// (prescale period, cycles from the current prescaler count to the next count) of half h.
    fn count_period(&self, h: usize) -> (u64, u64) {
        let per = self.pre(h) as u64 + 1;
        (per, per - self.pc[h].min(self.pre(h)) as u64)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// One evaluation step of half h towards `target`; false once it is reached.
    fn step_half(&mut self, h: usize, target: u64) -> bool {
        if self.at_cycle[h] >= target {
            return false;
        }
        if !self.running(h) {
            self.at_cycle[h] = target;
            return false;
        }
        let (per, first) = self.count_period(h);
        let avail = target - self.at_cycle[h];
        if avail < first {
            self.pc[h] += avail as u32;
            self.at_cycle[h] = target;
            return false;
        }
        let Some(k) = self.counts_to_boundary(h) else {
            return true;
        };
        let k_avail = 1 + (avail - first) / per;
        if k_avail < k {
            self.step_plain(h, k_avail);
            self.at_cycle[h] += first + (k_avail - 1) * per;
            self.pc[h] = (target - self.at_cycle[h]) as u32;
            self.at_cycle[h] = target;
            return false;
        }
        self.step_plain(h, k - 1);
        self.at_cycle[h] += first + (k - 1) * per;
        self.pc[h] = 0;
        self.count_once(h);
        self.turn_at_zero(h);
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Bidirectional counting down turns at 0.
    fn turn_at_zero(&mut self, h: usize) {
        if self.bidir(h) && self.down(h) && self.get_count(h) == 0 {
            self.set_ctl_bits(h, 1, false);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Counts to the next event; bidirectional counting down reaches 0 and turns (an implicit
    /// boundary): at 0 the direction flips and None asks for another step.
    fn counts_to_boundary(&mut self, h: usize) -> Option<u64> {
        let k = self.counts_to_event(h);
        if !(self.bidir(h) && self.down(h) && !self.reset_pending[h]) {
            return Some(k);
        }
        let k = k.min(self.get_count(h) as u64);
        if k == 0 {
            self.set_ctl_bits(h, 1, false);
            return None;
        }
        Some(k)
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn next_event(&self) -> Option<Ps> {
        let clk = self.clock?;
        (0..self.halves())
            .filter_map(|h| self.next_count_cycle(h))
            .map(|c| clk.time_of_edge(c))
            .min()
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Clock cycle of half h's next interesting count, None if it is not running.
    fn next_count_cycle(&self, h: usize) -> Option<u64> {
        if !self.running(h) {
            return None;
        }
        let mut k = self.counts_to_event(h);
        if self.bidir(h) && self.down(h) {
            k = k.min(self.get_count(h).max(1) as u64);
        }
        if k == u64::MAX {
            return None;
        }
        let (per, first) = self.count_period(h);
        Some(self.at_cycle[h] + first + (k - 1) * per)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The register at aligned offset `o` (reserved and alias offsets: None).
    fn slot(&mut self, o: u32) -> Option<&mut u32> {
        match o {
            0x000..=0x0FC => self.scalar_slot(o),
            0x100..=0x13C => Some(&mut self.mat[((o - 0x100) / 4) as usize]),
            0x200..=0x23C => Some(&mut self.matrel[((o - 0x200) / 4) as usize]),
            _ => self.event_slot(o),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// CONFIG..START, COUNT..DMAREQ1, EVEN..CONFLAG (Table 711).
    fn scalar_slot(&mut self, o: u32) -> Option<&mut u32> {
        let [d0, d1] = &mut self.dmareq;
        match o {
            0x000..=0x014 => [
                &mut self.config,
                &mut self.ctrl,
                &mut self.limit,
                &mut self.halt,
                &mut self.stop,
                &mut self.start,
            ]
            .into_iter()
            .nth((o / 4) as usize),
            0x040..=0x060 => [
                &mut self.count,
                &mut self.state,
                &mut self.inputs,
                &mut self.regmode,
                &mut self.output,
                &mut self.outputdirctrl,
                &mut self.res,
                d0,
                d1,
            ]
            .into_iter()
            .nth(((o - 0x40) / 4) as usize),
            0x0F0..=0x0FC => [
                &mut self.even,
                &mut self.evflag,
                &mut self.conen,
                &mut self.conflag,
            ]
            .into_iter()
            .nth(((o - 0xF0) / 4) as usize),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// EVn_STATE/EVn_CTRL pairs at 0x300 and OUTn_SET/OUTn_CLR pairs at 0x500.
    fn event_slot(&mut self, o: u32) -> Option<&mut u32> {
        let (base, first, second) = match o {
            0x300..=0x37C => (0x300, &mut self.evstatemsk, &mut self.evctrl),
            0x500..=0x57C => (0x500, &mut self.outset, &mut self.outclr),
            _ => return None,
        };
        let i = ((o - base) / 8) as usize;
        Some(if o & 4 == 0 {
            &mut first[i]
        } else {
            &mut second[i]
        })
    }

    // TRLC-LINKS: REQ-SIM-008
    /// CTRL write: CLRCTR_L (the whole counter when unified) and CLRCTR_H clear and read 0.
    fn write_ctrl(&mut self, v: u32) {
        if v & (1 << 3) != 0 {
            self.set_count(0, 0);
            self.reset_pending[0] = false;
        }
        if v & (1 << 19) != 0 && !self.unified() {
            self.set_count(1, 0);
            self.reset_pending[1] = false;
        }
        self.ctrl = v & !((1 << 3) | (1 << 19));
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write_count(&mut self, now: Ps, os: (u32, u8), value: u32) {
        if self.ctrl & 4 == 0 {
            self.diag
                .misuse(now, "SCT", "COUNT written while not halted");
        }
        self.count = lane_merge(self.count, os, value);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// EVn_CTRL write; output-conditioned events are reported.
    fn write_evctrl(&mut self, now: Ps, os: (u32, u8), value: u32) {
        let i = (((os.0 & !3) - 0x300) / 8) as usize;
        self.evctrl[i] = lane_merge(self.evctrl[i], os, value);
        let c = self.evctrl[i];
        if (c >> 12) & 3 != 1 && c & (1 << 5) != 0 {
            self.diag.unimpl(
                now,
                "SCT",
                format!("event {i}: output-conditioned events not modelled"),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A plain register write (STATE keeps its 5-bit fields).
    fn write_slot(&mut self, now: Ps, (off, size): (u32, u8), value: u32) {
        let o = off & !3;
        let mask = if o == 0x044 { 0x001F_001F } else { u32::MAX };
        match self.slot(o) {
            Some(r) => *r = lane_merge(*r, (off, size), value) & mask,
            None => self.diag.misuse(
                now,
                "SCT",
                format!("write to reserved/alias offset {off:#x}"),
            ),
        }
    }
}

// TRLC-LINKS: REQ-SIM-008
/// IOCOND (Table 736) after the selected input changed to `is`: LOW (0) and FALL (2) hold
/// on a low level, RISE (1) and HIGH (3) on a high level.
fn io_cond_entered(c: u32, is: bool) -> bool {
    match (c >> 10) & 3 {
        0 | 2 => !is,
        _ => is,
    }
}

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
impl Peripheral for Sct {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        self.advance(a.now);
        let v = match self.slot(off & !3) {
            Some(r) => *r,
            None => {
                self.diag.misuse(
                    a.now,
                    "SCT",
                    format!("read of reserved/alias offset {off:#x}"),
                );
                0
            }
        };
        lane_read(v, off & 3, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, size): (u32, u8), value: u32) {
        self.advance(a.now);
        let o = off & !3;
        let os = (off, size);
        match o {
            0x004 => self.write_ctrl(lane_merge(self.ctrl, os, value)),
            0x040 => self.write_count(a.now, os, value),
            // INPUT is read-only.
            0x048 => self.diag.misuse(
                a.now,
                "SCT",
                format!("write to reserved/alias offset {off:#x}"),
            ),
            // EVFLAG and CONFLAG: write 1 to clear.
            0x0F4 => self.evflag &= !lane_merge(0, os, value),
            0x0FC => self.conflag &= !lane_merge(0, os, value),
            0x304..=0x37C if o & 4 != 0 => self.write_evctrl(a.now, os, value),
            _ => self.write_slot(a.now, os, value),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::PS_PER_US;

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    #[test]
    fn pwm_with_autolimit() {
        let d = Diag::new();
        d.set_strict(true);
        let mut s = Sct::new(d);
        s.set_clock(0, Some(1_000_000));
        let a = Access::m4(0);
        s.write(&a, (0x000, 4), 1 | (1 << 17)); // UNIFY, AUTOLIMIT
        s.write(&a, (0x100, 4), 9); // period 10
        s.write(&a, (0x104, 4), 3); // duty
        s.write(&a, (0x200, 4), 9);
        s.write(&a, (0x204, 4), 3);
        // Event 0: match 0 -> set out 0; event 1: match 1 -> clear out 0, interrupt.
        s.write(&a, (0x300, 4), 1);
        s.write(&a, (0x304, 4), 1 << 12);
        s.write(&a, (0x308, 4), 1);
        s.write(&a, (0x30C, 4), 1 | (1 << 12));
        s.write(&a, (0x500, 4), 1);
        s.write(&a, (0x504, 4), 2);
        s.write(&a, (0x0F0, 4), 2);
        s.write(&a, (0x004, 4), 0); // run
        s.advance(3 * PS_PER_US);
        assert!(s.irq());
        assert_eq!(s.outputs() & 1, 0);
        s.advance(9 * PS_PER_US);
        assert_eq!(s.outputs() & 1, 1, "set at the limit");
        assert_eq!(
            s.read(&Access::m4(10 * PS_PER_US), 0x040, 4),
            0,
            "wraps to 0 after MATCH0"
        );
        assert_eq!(
            s.read(&Access::m4(1_000_013 * PS_PER_US), 0x040, 4),
            ((1_000_013 - 10) % 10) as u32
        );
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn input_edge_event_captures_and_sets_output() {
        let d = Diag::new();
        d.set_strict(true);
        let mut s = Sct::new(d);
        s.set_clock(0, Some(1_000_000));
        let a = Access::m4(0);
        s.write(&a, (0x000, 4), 1);
        s.write(&a, (0x04C, 4), 1 << 2); // register 2 is a capture
        s.write(&a, (0x208, 4), 1); // CAPCTRL2: event 0 captures
                                    // Event 0: IO only, CTIN_1 rising.
        s.write(&a, (0x300, 4), 1);
        s.write(&a, (0x304, 4), (2 << 12) | (1 << 10) | (1 << 6));
        s.write(&a, (0x500 + 8 * 4, 4), 1); // output 4 set by event 0
        s.write(&a, (0x004, 4), 0);
        s.set_inputs(7 * PS_PER_US, 0b10);
        assert_eq!(s.read(&Access::m4(7 * PS_PER_US), 0x108, 4), 7);
        assert_eq!(s.outputs() >> 4 & 1, 1);
        assert_eq!(s.read(&a, 0x0F4, 4) & 1, 1);
        s.set_inputs(8 * PS_PER_US, 0);
        assert_eq!(
            s.read(&Access::m4(8 * PS_PER_US), 0x108, 4),
            7,
            "falling edge: no event"
        );
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn split_counters_run_independently() {
        let d = Diag::new();
        d.set_strict(true);
        let mut s = Sct::new(d);
        s.set_clock(0, Some(1_000_000));
        let a = Access::m4(0);
        s.advance(5 * PS_PER_US);
        assert_eq!(s.read(&a, 0x040, 4), 0, "HALT_L/HALT_H = 1 at reset");
        // Split mode: L auto-limits at MATCH0_L = 4, H at MATCH0_H = 9 with prescaler 2 (/3).
        s.write(&a, (0x000, 4), (1 << 17) | (1 << 18));
        s.write(&a, (0x100, 4), (9 << 16) | 4);
        s.write(&a, (0x200, 4), (9 << 16) | 4);
        // Event 1 on the H counter (HEVENT), match 0, sets output 2.
        s.write(&a, (0x308, 4), 1);
        s.write(&a, (0x30C, 4), (1 << 12) | (1 << 4));
        s.write(&a, (0x500 + 8 * 2, 4), 2);
        s.write(&a, (0x004, 4), 2 << 21); // run both, PRE_H = 2
        let t = 13 * PS_PER_US;
        let c = s.read(&Access::m4(t), 0x040, 4);
        // Both halves count from 5 us (the time evaluated while halted): L period 5 counts,
        // 8 counts -> 3; H one count per 3 us -> 2.
        assert_eq!((c & 0xFFFF, c >> 16), (3, 2));
        assert_eq!(s.outputs() & 4, 0);
        s.advance(31 * PS_PER_US);
        assert_eq!(s.outputs() & 4, 0);
        s.advance(32 * PS_PER_US);
        assert_eq!(
            s.outputs() & 4,
            4,
            "H reaches MATCH0_H = 9 after 27 us of counting"
        );
    }
}
