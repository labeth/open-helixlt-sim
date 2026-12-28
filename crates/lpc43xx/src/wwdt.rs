// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Windowed watchdog timer (UM10503 ch. 37).
//!
//! WDCLK is the 12 MHz IRC (BASE_SAFE_CLK, Table 900), divided by a fixed 4; the 24-bit counter
//! counts down from TC (minimum 0xFF, §37.7.2). A valid feed (0xAA then 0x55, §37.7.3) reloads
//! TC and starts the timer once WDEN is set. Counter = WARNINT (lower 10 bits, upper bits 0)
//! sets WDINT; counter = 0 sets WDTOF and, with WDRESET, requests a chip reset
//! ([`Wwdt::take_reset`]). Feed errors, feeds above WINDOW and protected TC writes are
//! watchdog events (Table 903 remark). MOD changes, the clearing of WDTOF too, take effect at the
//! next feed (§37.7.1; [`Write0`] chooses for the flag).
//! A new MOD or TC reaches the counter's side three WDCLK cycles after the write (§37.6), and a feed
//! before that uses the old one; the registers read as written, but for
//! WDTOF, which the counter's side holds. [`WdtSync`] chooses. The age of TV (§37.7.4) is not modelled.

use crate::bus::{lane_read, Access, Peripheral};
use crate::diag::Diag;
use crate::reset::{ResetOptions, WdtCause, Write0};
use crate::timing::WdtSync;
use sim_core::clock::Clock;
use sim_core::Ps;

/// WDCLK / 4: the counter rate (12 MHz IRC, fixed divide-by-4; UM10503 §37.5).
pub const WDT_COUNT_HZ: u64 = 3_000_000;

/// Three cycles of the 12 MHz WDCLK (§37.6).
const SYNC_PS: Ps = 250_000;

/// A register and what the counter's side has of it.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Synced {
    written: u32,
    seen: u32,
    /// When `written` gets there.
    at: Option<Ps>,
}

impl Synced {
    // TRLC-LINKS: REQ-SIM-008
    fn new(v: u32) -> Self {
        Synced {
            written: v,
            seen: v,
            at: None,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, v: u32, at: Ps) {
        self.written = v;
        self.at = Some(at);
    }
    // TRLC-LINKS: REQ-SIM-008
    fn settle(&mut self, now: Ps) {
        if self.at.is_some_and(|t| t <= now) {
            self.seen = self.written;
            self.at = None;
        }
    }
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Wwdt {
    /// MOD as written (set-only bits accumulate); `mod_active` holds the bits in effect.
    mode: Synced,
    mod_active: u32,
    /// When a write that clears WDTOF is there; it acts then or at the next feed ([`Write0`]).
    clears_at: Option<Ps>,
    wdtof: bool,
    wdint: bool,
    tc: Synced,
    warnint: u32,
    window: Synced,
    /// Counter value at count index `at_count`.
    tv: u32,
    at_count: u64,
    running: bool,
    /// 0xAA seen, waiting for 0x55.
    feed_armed: bool,
    reset_req: Option<WdtCause>,
    clock: Clock,
    diag: Diag,
    #[cfg_attr(feature = "snapshot", serde(default))]
    pub opts: ResetOptions,
    pub sync: WdtSync,
}

impl Wwdt {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(diag: Diag) -> Self {
        Wwdt {
            mode: Synced::new(0),
            mod_active: 0,
            clears_at: None,
            wdtof: false,
            wdint: false,
            tc: Synced::new(0xFF),
            warnint: 0,
            window: Synced::new(0xFF_FFFF),
            tv: 0xFF,
            at_count: 0,
            running: false,
            feed_armed: false,
            reset_req: None,
            clock: Clock::new(WDT_COUNT_HZ),
            diag,
            opts: ResetOptions::default(),
            sync: WdtSync::default(),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Reset by an external or watchdog reset. WDTOF survives a watchdog reset (Table 902
    /// "0 (only after external reset)"); pass `keep_wdtof` for that case.
    pub fn reset(&mut self, keep_wdtof: bool) {
        let (t, d) = (self.wdtof, self.diag.clone());
        let (o, s) = (self.opts, self.sync);
        *self = Wwdt::new(d);
        (self.opts, self.sync) = (o, s);
        if keep_wdtof {
            self.wdtof = t;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn count_at(&self, now: Ps) -> u64 {
        self.clock.edges_by(now)
    }

    /// Bring the counter up to `now` (WDINT / time-out processing).
    // TRLC-LINKS: REQ-SIM-008
    pub fn advance(&mut self, now: Ps) {
        self.settle(now);
        let c = self.count_at(now);
        if !self.running || c <= self.at_count {
            self.at_count = self.at_count.max(c);
            return;
        }
        let n = c - self.at_count;
        let old = self.tv as u64;
        let new = old.saturating_sub(n);
        self.count_events(now, old, new);
        self.tv = new as u32;
        self.at_count = c;
        if self.tv == 0 {
            // The counter has expired; it stays at 0 until fed (interrupt mode) or the chip
            // resets (reset mode).
            self.running = self.mod_active & 2 == 0 && self.running;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// What was written long enough ago is on the counter's side.
    fn settle(&mut self, now: Ps) {
        for r in [&mut self.mode, &mut self.tc, &mut self.window] {
            r.settle(now);
        }
        if self.opts.wdtof_write0 == Write0::Clear {
            self.clear_flag(now);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// WDTOF goes to 0 if a write that clears it has arrived.
    fn clear_flag(&mut self, now: Ps) {
        if self.clears_at.is_some_and(|t| t <= now) {
            (self.clears_at, self.wdtof) = (None, false);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// As after a wait that lets every write take effect: for what wrote with care.
    pub fn finish_sync(&mut self) {
        self.settle(Ps::MAX);
        self.clears_at = self.clears_at.map(|_| 0);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// When a write at `now` takes effect.
    fn acts_at(&self, now: Ps, delayed: bool) -> Ps {
        now + if delayed { SYNC_PS } else { 0 }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The warning interrupt and the time-out of the counter going from `old` down to `new`.
    fn count_events(&mut self, now: Ps, old: u64, new: u64) {
        // Warning compare: counter == WARNINT (only reachable when WARNINT <= 0x3FF).
        let w = (self.warnint & 0x3FF) as u64;
        if w > 0 && old > w && new <= w {
            self.wdint = true;
        }
        if new == 0 && old > 0 {
            self.timeout(now, WdtCause::Timeout);
            if w == 0 {
                self.wdint = true; // WARNINT = 0: interrupt at the watchdog event (§37.7.5)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn timeout(&mut self, now: Ps, why: WdtCause) {
        (self.wdtof, self.clears_at) = (true, None);
        if self.mod_active & 2 != 0 {
            self.reset_req = Some(why);
            self.diag
                .info(now, "WWDT", format!("watchdog reset ({})", why.name()));
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Next time the counter does something visible (warning or time-out).
    pub fn next_event(&self) -> Option<Ps> {
        let alone = self.opts.wdtof_write0 == Write0::Clear;
        let clears = self.clears_at.filter(|_| alone);
        clears.into_iter().chain(self.next_count()).min()
    }

    // TRLC-LINKS: REQ-SIM-008
    fn next_count(&self) -> Option<Ps> {
        if !self.running || self.tv == 0 {
            return None;
        }
        let w = self.warnint & 0x3FF;
        let target = if w > 0 && self.tv > w {
            self.tv - w
        } else {
            self.tv
        };
        Some(self.clock.time_of_edge(self.at_count + target as u64))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Level of the WWDT interrupt (M4 IRQ 49): WDINT.
    pub fn irq(&self) -> bool {
        self.wdint
    }
    // TRLC-LINKS: REQ-SIM-008
    /// A watchdog reset was requested since the last call, and why (the chip pulses the RGU).
    pub fn take_reset(&mut self) -> Option<WdtCause> {
        self.reset_req.take()
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The time-out flag (MOD bit 2, Table 902).
    pub fn wdtof(&self) -> bool {
        self.wdtof
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Injected: a time-out with WDRESET in effect, whatever the registers say.
    pub(crate) fn force_timeout(&mut self) {
        self.wdtof = true;
        self.reset_req = Some(WdtCause::Timeout);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Set or clear WDTOF, as a loader that ran before the firmware may leave it.
    pub fn force_wdtof(&mut self, on: bool) {
        self.wdtof = on;
    }

    // TRLC-LINKS: REQ-SIM-008
    fn feed(&mut self, now: Ps) {
        // MOD takes effect at a feed (§37.7.1).
        self.mod_active = self.mode.seen;
        self.clear_flag(now);
        if self.mod_active & 1 == 0 {
            return;
        }
        if self.opts.armed_wdtof_resets && self.wdtof && self.mod_active & 2 != 0 {
            self.timeout(now, WdtCause::ArmedFlag);
        }
        if self.running && self.tv > self.window.seen {
            self.diag.misuse(
                now,
                "WWDT",
                "feed before the counter passed WINDOW: watchdog event",
            );
            self.timeout(now, WdtCause::EarlyFeed);
        }
        self.tv = self.tc.seen;
        self.at_count = self.count_at(now);
        self.running = true;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Any register access other than writing 0x55 to FEED after 0xAA breaks the sequence.
    fn break_feed(&mut self, now: Ps) {
        if self.feed_armed {
            self.feed_armed = false;
            if self.running {
                self.diag
                    .misuse(now, "WWDT", "feed sequence interrupted: watchdog event");
                self.timeout(now, WdtCause::FeedError);
            }
        }
    }
}

impl Peripheral for Wwdt {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        self.advance(a.now);
        self.break_feed(a.now);
        let v = match off & !3 {
            0x00 => {
                (self.mode.written & 0x13) | (self.wdtof as u32) << 2 | (self.wdint as u32) << 3
            }
            0x04 => self.tc.written,
            0x0C => self.tv,
            0x14 => self.warnint,
            0x18 => self.window.written,
            0x08 => 0,
            _ => {
                self.diag
                    .misuse(a.now, "WWDT", format!("read of reserved offset {off:#x}"));
                0
            }
        };
        lane_read(v, off & 3, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, _size): (u32, u8), value: u32) {
        self.advance(a.now);
        let o = off & !3;
        if o == 0x08 {
            self.feed_write(a.now, value);
            return;
        }
        self.break_feed(a.now);
        match o {
            0x00 => self.write_mod(a.now, value),
            0x04 => self.write_tc(a.now, value),
            0x14 => self.warnint = value & 0x3FF,
            0x18 => {
                let at = self.acts_at(a.now, self.sync == WdtSync::All);
                self.window.write(value & 0xFF_FFFF, at);
                self.settle(a.now);
            }
            _ => self.diag.misuse(
                a.now,
                "WWDT",
                format!("write to reserved/read-only offset {off:#x}"),
            ),
        }
    }
}

impl Wwdt {
    // TRLC-LINKS: REQ-SIM-008
    /// FEED write: 0xAA then 0x55 feeds; anything else breaks the sequence.
    fn feed_write(&mut self, now: Ps, value: u32) {
        match value & 0xFF {
            0xAA => {
                if self.opts.full {
                    self.break_feed(now); // 0x55 was due (§37.7.3)
                }
                self.feed_armed = true;
            }
            0x55 if self.feed_armed => {
                self.feed_armed = false;
                self.feed(now);
            }
            _ => {
                self.feed_armed = true; // treat as an access breaking the sequence
                self.break_feed(now);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// MOD write: WDEN, WDRESET, WDPROTECT are set-only; WDTOF cleared by writing 0, WDINT by 1.
    fn write_mod(&mut self, now: Ps, value: u32) {
        let at = self.acts_at(now, self.sync != WdtSync::None);
        self.mode.write(self.mode.written | value & 0x13, at);
        if value & 4 == 0 {
            if self.wdtof && self.opts.wdtof_write0 != Write0::Ignore {
                self.clears_at = Some(at);
            }
        } else if self.opts.write_sets_wdtof {
            self.wdtof = true;
        }
        if value & 8 != 0 {
            self.wdint = false;
        }
        self.settle(now);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// TC write; under WDPROTECT before the counter is below WARNINT and WINDOW it is a
    /// watchdog event.
    fn write_tc(&mut self, now: Ps, value: u32) {
        let early = self.tv > (self.warnint & 0x3FF) || self.tv > self.window.seen;
        if self.mod_active & 0x10 != 0 && self.running && early {
            self.diag.misuse(
                now,
                "WWDT",
                "TC written under WDPROTECT before WARNINT/WINDOW: watchdog event",
            );
            self.timeout(now, WdtCause::ProtectedTc);
            return;
        }
        let at = self.acts_at(now, self.sync != WdtSync::None);
        self.tc.write((value & 0xFF_FFFF).max(0xFF), at);
        self.settle(now);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::PS_PER_US;

    /// A write by a program that waits until it has taken effect.
    fn w(t: &mut Wwdt, now: Ps, (off, v): (u32, u32)) {
        t.write(&Access::m4(now), (off, 4), v);
        t.finish_sync();
    }

    // TRLC-LINKS: REQ-SIM-008
    /// §37.6: TC and MOD reach the counter after three cycles of WDCLK, 250 ns. A feed before
    /// that takes the old values, and does not start a watchdog that is not enabled there yet.
    #[test]
    fn writes_take_three_cycles_of_the_watchdog_clock() {
        let at = |t: &mut Wwdt, now: Ps, off: u32, v: u32| {
            t.write(&Access::m4(now), (off, 4), v);
        };
        let feed = |t: &mut Wwdt, now: Ps| {
            at(t, now, 0x08, 0xAA);
            at(t, now, 0x08, 0x55);
        };
        let tv = |t: &mut Wwdt, now: Ps| t.read(&Access::m4(now), 0x0C, 4);
        for (sync, early) in [(WdtSync::Manual, 0xFF), (WdtSync::None, 3000)] {
            let mut t = Wwdt::new(Diag::new());
            t.sync = sync;
            at(&mut t, 0, 0x04, 3000);
            at(&mut t, 0, 0x00, 3);
            assert_eq!(t.read(&Access::m4(0), 0x04, 4), 3000, "reads as written");
            assert_eq!(t.read(&Access::m4(0), 0x00, 4), 3);
            feed(&mut t, SYNC_PS - 1);
            assert_eq!(t.next_event().is_some(), sync == WdtSync::None);
            assert_eq!(tv(&mut t, SYNC_PS - 1), early);
            feed(&mut t, SYNC_PS);
            assert_eq!(tv(&mut t, SYNC_PS), 3000);
            assert!(t.next_event().is_some());
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// WDTOF, a bit of MOD, is cleared after the three cycles: a reset before that finds it set.
    #[test]
    fn wdtof_clears_after_three_cycles() {
        let flag = |t: &mut Wwdt, now: Ps| t.read(&Access::m4(now), 0, 4) & 4 != 0;
        for (sync, set) in [(WdtSync::Manual, true), (WdtSync::None, false)] {
            let mut t = Wwdt::new(Diag::new());
            t.sync = sync;
            t.opts.wdtof_write0 = Write0::Clear;
            t.force_wdtof(true);
            t.write(&Access::m4(0), (0, 4), 0);
            assert_eq!(flag(&mut t, SYNC_PS - 1), set);
            assert_eq!(t.next_event(), set.then_some(SYNC_PS));
            let mut early = t.clone();
            early.reset(true);
            assert_eq!(flag(&mut early, 2 * SYNC_PS), set);
            assert!(!flag(&mut t, SYNC_PS));
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// §37.7.1: a write of 0 clears WDTOF at a feed, also of a watchdog that is not enabled, and only
    /// at one that comes after the three cycles; without a feed the flag outlasts the next reset.
    #[test]
    fn wdtof_clears_at_a_feed() {
        let feed = |t: &mut Wwdt, now: Ps| {
            for v in [0xAA, 0x55] {
                t.write(&Access::m4(now), (0x08, 4), v);
            }
        };
        let mut t = Wwdt::new(Diag::new());
        t.force_wdtof(true);
        t.write(&Access::m4(0), (0, 4), 0);
        feed(&mut t, SYNC_PS - 1);
        t.advance(PS_PER_US);
        assert!(t.wdtof(), "the feed came before the new MOD");
        let mut unfed = t.clone();
        unfed.reset(true);
        feed(&mut unfed, 2 * PS_PER_US);
        assert!(unfed.wdtof(), "the reset forgets the write");
        feed(&mut t, PS_PER_US);
        assert!(!t.wdtof());
    }

    // TRLC-LINKS: REQ-SIM-008
    /// WINDOW, which §37.6 does not name, waits only by option.
    #[test]
    fn the_window_waits_by_option() {
        for (sync, early) in [
            (WdtSync::Manual, Some(WdtCause::EarlyFeed)),
            (WdtSync::All, None),
        ] {
            let mut t = running(ResetOptions::default());
            t.sync = sync;
            t.write(&Access::m4(0), (0x18, 4), 0x100);
            for v in [0xAA, 0x55] {
                t.write(&Access::m4(SYNC_PS - 1), (0x08, 4), v);
            }
            assert_eq!(t.take_reset(), early);
            for v in [0xAA, 0x55] {
                t.write(&Access::m4(SYNC_PS), (0x08, 4), v);
            }
            assert_eq!(t.take_reset(), Some(WdtCause::EarlyFeed));
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn timeout_reset_and_warning() {
        let mut t = Wwdt::new(Diag::new());
        w(&mut t, 0, (0x04, 3000)); // 1 ms at 3 MHz
        w(&mut t, 0, (0x14, 300));
        w(&mut t, 0, (0x00, 3)); // WDEN | WDRESET
        assert_eq!(t.next_event(), None, "not running before the first feed");
        w(&mut t, 0, (0x08, 0xAA));
        w(&mut t, 0, (0x08, 0x55));
        assert_eq!(t.next_event(), Some(2700 * PS_PER_US / 3));
        t.advance(900 * PS_PER_US);
        assert!(t.irq());
        t.advance(1000 * PS_PER_US);
        assert_eq!(t.take_reset(), Some(WdtCause::Timeout));
        assert_eq!(t.read(&Access::m4(1000 * PS_PER_US), 0x00, 4) & 4, 4);
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn feed_error_and_window() {
        let d = Diag::new();
        let mut t = Wwdt::new(d);
        w(&mut t, 0, (0x04, 30_000));
        w(&mut t, 0, (0x18, 20_000));
        w(&mut t, 0, (0x00, 3));
        w(&mut t, 0, (0x08, 0xAA));
        w(&mut t, 0, (0x08, 0x55));
        // Feed too early (counter above WINDOW): watchdog event.
        w(&mut t, PS_PER_US, (0x08, 0xAA));
        w(&mut t, PS_PER_US, (0x08, 0x55));
        assert_eq!(t.take_reset(), Some(WdtCause::EarlyFeed));
        // Interrupted feed sequence.
        w(&mut t, 5000 * PS_PER_US, (0x08, 0xAA));
        t.read(&Access::m4(5000 * PS_PER_US), 0x0C, 4);
        assert_eq!(t.take_reset(), Some(WdtCause::FeedError));
        // TC below 0xFF loads 0xFF.
        w(&mut t, 5000 * PS_PER_US, (0x04, 5));
        assert_eq!(t.read(&Access::m4(5000 * PS_PER_US), 0x04, 4), 0xFF);
    }

    /// A watchdog of 1 ms with WDEN and WDRESET, fed once at time 0.
    fn running(opts: ResetOptions) -> Wwdt {
        let mut t = Wwdt::new(Diag::new());
        t.opts = opts;
        for r in [(0x04, 3000), (0x00, 3), (0x08, 0xAA), (0x08, 0x55)] {
            w(&mut t, 0, r);
        }
        t
    }

    // TRLC-LINKS: REQ-SIM-008
    /// WDEN and WDRESET are set-only (Table 902): writing 0 to MOD and a new feed do not stop
    /// a running watchdog, and it still resets the chip at its time.
    #[test]
    fn a_running_watchdog_cannot_be_stopped() {
        let mut t = running(ResetOptions::default());
        for r in [(0x00, 0), (0x08, 0xAA), (0x08, 0x55), (0x00, 0)] {
            w(&mut t, 0, r);
        }
        assert_eq!(t.read(&Access::m4(0), 0x00, 4) & 3, 3);
        t.advance(999 * PS_PER_US);
        assert_eq!(t.take_reset(), None);
        t.advance(1000 * PS_PER_US);
        assert_eq!(t.take_reset(), Some(WdtCause::Timeout));
    }

    // TRLC-LINKS: REQ-SIM-008
    /// 0xAA twice is a feed error (§37.7.3) with `full`; without it the sequence only re-arms.
    #[test]
    fn repeated_aa_is_a_feed_error_when_full() {
        for full in [false, true] {
            let mut t = running(ResetOptions {
                full,
                ..Default::default()
            });
            w(&mut t, PS_PER_US, (0x08, 0xAA));
            assert_eq!(t.take_reset(), None);
            w(&mut t, PS_PER_US, (0x08, 0xAA));
            assert_eq!(t.take_reset(), full.then_some(WdtCause::FeedError));
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// WDTOF left set when the next image arms the watchdog: harmless, or a reset at the feed
    /// that puts WDRESET into effect, by option.
    #[test]
    fn wdtof_still_set_when_armed() {
        for armed_wdtof_resets in [false, true] {
            let mut t = running(ResetOptions {
                armed_wdtof_resets,
                ..Default::default()
            });
            t.advance(1000 * PS_PER_US);
            assert!(t.take_reset().is_some());
            t.reset(true);
            let at = 1001 * PS_PER_US;
            for r in [(0x04, 3000), (0x00, 3 | 4), (0x08, 0xAA), (0x08, 0x55)] {
                w(&mut t, at, r);
            }
            let want = armed_wdtof_resets.then_some(WdtCause::ArmedFlag);
            assert_eq!(t.take_reset(), want);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A flag that writing 0 clears without a feed, or never, by option; the reset pin always does.
    #[test]
    fn wdtof_that_stays() {
        for (how, unfed, fed) in [
            (Write0::Feed, true, false),
            (Write0::Clear, false, false),
            (Write0::Ignore, true, true),
        ] {
            let mut t = Wwdt::new(Diag::new());
            t.opts.wdtof_write0 = how;
            t.force_wdtof(true);
            w(&mut t, 0, (0x00, 0));
            assert_eq!(t.wdtof(), unfed);
            w(&mut t, 0, (0x08, 0xAA));
            w(&mut t, 0, (0x08, 0x55));
            assert_eq!(t.wdtof(), fed);
            t.reset(false);
            assert!(!t.wdtof());
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Writing 1 to a WDTOF that is 0: no effect, or it sets the flag, by option.
    #[test]
    fn wdtof_written_as_one() {
        for write_sets_wdtof in [false, true] {
            let mut t = Wwdt::new(Diag::new());
            t.opts.write_sets_wdtof = write_sets_wdtof;
            w(&mut t, 0, (0x00, 4));
            let flag = t.read(&Access::m4(0), 0x00, 4) & 4 != 0;
            assert_eq!(flag, write_sets_wdtof);
        }
    }
}
