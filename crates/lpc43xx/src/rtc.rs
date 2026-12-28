// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Real-time clock (UM10503 ch. 36) and alarm timer (ch. 35), both clocked from the 32.768 kHz
//! oscillator (enabled through CREG0, Table 94).
//!
//! RTC: the 1 Hz tick comes from a divider of the 32 kHz clock (reset by CCR.CTCRST); each tick
//! increments SEC with the carry chain of Table 880 (leap year = year divisible by 4, §36.6.5),
//! optional calibration (CCR.CCALEN = 0 enables, CALIBRATION: every CALVAL seconds skip or add
//! a second, §36.7.2), counter-increment interrupts (CIIR) and the alarm compare (AMR mask).
//! ILR holds RTCCIF/RTCALF (write 1 to clear). The 1.5-tick write synchronisation of §36.7.1 is
//! not modelled (writes take effect at once).
//! Alarm timer: a 16-bit down-counter at 1024 Hz; at 0 it sets STATUS (when enabled) and
//! reloads PRESET, period PRESET + 1 (§35.3).

use crate::bus::{lane_read, Access, Peripheral};
use crate::diag::Diag;
use sim_core::clock::Clock;
use sim_core::Ps;

/// RTC time counters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct RtcTime {
    pub sec: u32,
    pub min: u32,
    pub hour: u32,
    pub dom: u32,
    pub dow: u32,
    pub doy: u32,
    pub month: u32,
    pub year: u32,
}

impl Default for RtcTime {
    // TRLC-LINKS: REQ-SIM-008
    fn default() -> Self {
        RtcTime {
            sec: 0,
            min: 0,
            hour: 0,
            dom: 1,
            dow: 0,
            doy: 1,
            month: 1,
            year: 2000,
        }
    }
}

impl RtcTime {
    // TRLC-LINKS: REQ-SIM-008
    /// The counters in register order (SEC, MIN, HOUR, DOM, DOW, DOY, MONTH, YEAR).
    fn fields(&self) -> [u32; 8] {
        [
            self.sec, self.min, self.hour, self.dom, self.dow, self.doy, self.month, self.year,
        ]
    }

    // TRLC-LINKS: REQ-SIM-008
    fn from_fields(f: [u32; 8]) -> Self {
        RtcTime {
            sec: f[0],
            min: f[1],
            hour: f[2],
            dom: f[3],
            dow: f[4],
            doy: f[5],
            month: f[6],
            year: f[7],
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Counter `i` (register order) set to `v` under its field mask.
    fn with_field(self, i: usize, v: u32) -> Self {
        let mut f = self.fields();
        f[i] = v & FIELD_MASKS[i];
        RtcTime::from_fields(f)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// One second with the carry chain of Table 880; returns the CIIR bits of the counters
    /// that incremented.
    fn step_second(&mut self) -> u32 {
        self.sec += 1;
        if self.sec < 60 {
            return 1;
        }
        self.sec = 0;
        self.min += 1;
        if self.min < 60 {
            return 1 | 2;
        }
        self.min = 0;
        self.hour += 1;
        if self.hour < 24 {
            return 1 | 2 | 4;
        }
        self.hour = 0;
        1 | 2 | 4 | 8 | 16 | 32 | self.step_day()
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Day carry: DOW, DOY, DOM, then month and year (CIIR bits of month/year).
    fn step_day(&mut self) -> u32 {
        self.dow = (self.dow + 1) % 7;
        self.doy += 1;
        self.dom += 1;
        if self.dom <= days_in_month(self.month, self.year) {
            return 0;
        }
        self.dom = 1;
        self.month += 1;
        if self.month <= 12 {
            return 64;
        }
        self.month = 1;
        self.year = (self.year + 1) & 0xFFF;
        self.doy = 1;
        64 | 128
    }
}

/// Writable bits of the time and alarm counters (Tables 887-894).
const FIELD_MASKS: [u32; 8] = [0x3F, 0x3F, 0x1F, 0x1F, 0x7, 0x1FF, 0xF, 0xFFF];

// TRLC-LINKS: REQ-SIM-008
fn days_in_month(m: u32, y: u32) -> u32 {
    match m {
        2 => {
            if y.is_multiple_of(4) {
                29
            } else {
                28
            }
        }
        4 | 6 | 9 | 11 => 30,
        _ => 31,
    }
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Rtc {
    pub time: RtcTime,
    alarm: RtcTime,
    ilr: u32,
    ccr: u32,
    ciir: u32,
    amr: u32,
    calibration: u32,
    cal_counter: u32,
    /// 32 kHz cycle at which the next 1 Hz tick happens (None: oscillator off or divider held).
    next_tick: Option<u64>,
    clock: Option<Clock>,
    diag: Diag,
}

impl Rtc {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(diag: Diag) -> Self {
        Rtc {
            time: RtcTime::default(),
            alarm: RtcTime {
                sec: 0,
                min: 0,
                hour: 0,
                dom: 0,
                dow: 0,
                doy: 0,
                month: 0,
                year: 0,
            },
            ilr: 0,
            ccr: 0,
            ciir: 0,
            amr: 0,
            calibration: 0,
            cal_counter: 0,
            next_tick: None,
            clock: None,
            diag,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Power-on: the reset state with the oscillator as it is (UM10503 Table 166).
    pub fn power_on(&mut self, now: Ps) {
        let (c, d) = (self.clock, self.diag.clone());
        *self = Rtc::new(d);
        self.set_clock(now, c.map(|c| c.hz));
    }

    // TRLC-LINKS: REQ-SIM-012
    /// The 32.768 kHz oscillator started (Some) or stopped (None) at `now`.
    pub fn set_clock(&mut self, now: Ps, hz: Option<u64>) {
        if self.clock.map(|c| c.hz) == hz {
            return;
        }
        self.advance(now);
        self.clock = hz.map(Clock::new);
        self.restart_divider(now);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn restart_divider(&mut self, now: Ps) {
        self.next_tick = match self.clock {
            Some(c) if self.ccr & 2 == 0 => Some(c.edges_by(now) + c.hz),
            _ => None,
        };
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        self.ilr & 3 != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn next_event(&self) -> Option<Ps> {
        // Only ticks that can raise an interrupt need waking up for; reads catch up anyway.
        if self.ccr & 1 == 0 || (self.ciir == 0 && self.amr & 0xFF == 0xFF) {
            return None;
        }
        Some(self.clock?.time_of_edge(self.next_tick?))
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn advance(&mut self, now: Ps) {
        let Some(c) = self.clock else { return };
        let target = c.edges_by(now);
        // Bounded catch-up: about 11 days of seconds per call.
        for _ in 0..1_000_000 {
            let Some(t) = self.next_tick else { return };
            if t > target {
                return;
            }
            self.next_tick = Some(t + c.hz);
            if self.ccr & 1 != 0 {
                self.tick();
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn tick(&mut self) {
        for _ in 0..self.calibration_steps() {
            self.increment();
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Seconds this tick counts: 1, or 0/2 when the calibration period ends (§36.7.2).
    fn calibration_steps(&mut self) -> u32 {
        let calval = self.calibration & 0x1_FFFF;
        if self.ccr & 0x10 != 0 || calval == 0 {
            return 1;
        }
        self.cal_counter += 1;
        if self.cal_counter < calval {
            return 1;
        }
        self.cal_counter = 0;
        if self.calibration & (1 << 17) != 0 {
            0
        } else {
            2
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn increment(&mut self) {
        let changed = self.time.step_second();
        if changed & self.ciir != 0 {
            self.ilr |= 1;
        }
        if self.alarm_matches() {
            self.ilr |= 2;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// All unmasked counters equal their alarm values (AMR, at least one unmasked).
    fn alarm_matches(&self) -> bool {
        let (now, al) = (self.time.fields(), self.alarm.fields());
        self.amr & 0xFF != 0xFF && (0..8).all(|i| self.amr >> i & 1 != 0 || now[i] == al[i])
    }

    // TRLC-LINKS: REQ-SIM-008
    /// CCR write: CTCRST held stops the divider; released, the next second is 1 s away.
    fn write_ccr(&mut self, now: Ps, value: u32) {
        let old = self.ccr;
        self.ccr = value & 0x13;
        if value & 0xC != 0 {
            self.diag.misuse(now, "RTC", "CCR test bits 3:2 must be 0");
        }
        if (old ^ self.ccr) & 2 != 0 {
            self.restart_divider(now);
        }
    }
}

type RtcRead = (u32, fn(&Rtc) -> u32);
type RtcWrite = (u32, fn(&mut Rtc, Ps, u32));

/// Scalar RTC registers (the time and alarm counter arrays are decoded separately).
const RTC_READ: [RtcRead; 8] = [
    (0x000, |r| r.ilr),
    (0x008, |r| r.ccr),
    (0x00C, |r| r.ciir),
    (0x010, |r| r.amr),
    (0x014, |r| {
        let t = r.time;
        t.sec | (t.min << 8) | (t.hour << 16) | (t.dow << 24)
    }),
    (0x018, |r| {
        let t = r.time;
        t.dom | (t.month << 8) | (t.year << 16)
    }),
    (0x01C, |r| r.time.doy),
    (0x040, |r| r.calibration),
];

/// Writable scalar RTC registers; ILR is write-1-to-clear.
const RTC_WRITE: [RtcWrite; 5] = [
    (0x000, |r, _, v| r.ilr &= !(v & 3)),
    (0x008, Rtc::write_ccr),
    (0x00C, |r, _, v| r.ciir = v & 0xFF),
    (0x010, |r, _, v| r.amr = v & 0xFF),
    (0x040, |r, _, v| r.calibration = v & 0x3_FFFF),
];

impl Peripheral for Rtc {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        self.advance(a.now);
        let o = off & !3;
        let v = match o {
            0x020..=0x03C => Some(self.time.fields()[(o - 0x20) as usize / 4]),
            0x060..=0x07C => Some(self.alarm.fields()[(o - 0x60) as usize / 4]),
            _ => RTC_READ.iter().find(|e| e.0 == o).map(|e| (e.1)(self)),
        };
        let v = v.unwrap_or_else(|| {
            self.diag
                .misuse(a.now, "RTC", format!("read of reserved offset {off:#x}"));
            0
        });
        lane_read(v, off & 3, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, _size): (u32, u8), value: u32) {
        self.advance(a.now);
        let o = off & !3;
        match o {
            0x020..=0x03C => self.time = self.time.with_field((o - 0x20) as usize / 4, value),
            0x060..=0x07C => self.alarm = self.alarm.with_field((o - 0x60) as usize / 4, value),
            _ => match RTC_WRITE.iter().find(|e| e.0 == o) {
                Some(e) => (e.1)(self, a.now, value),
                None => self.diag.misuse(
                    a.now,
                    "RTC",
                    format!("write to reserved/read-only offset {off:#x}"),
                ),
            },
        }
    }
}

/// Alarm timer (UM10503 ch. 35).
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct AlarmTimer {
    count: u32,
    preset: u32,
    enable: bool,
    status: bool,
    /// 1024 Hz cycle at which `count` holds.
    at: u64,
    clock: Option<Clock>,
    diag: Diag,
}

/// Alarm timer clock: 32.768 kHz / 32 (Table 859).
pub const ATIMER_HZ: u64 = 1024;

impl AlarmTimer {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(diag: Diag) -> Self {
        AlarmTimer {
            count: 0,
            preset: 0,
            enable: false,
            status: false,
            at: 0,
            clock: None,
            diag,
        }
    }
    // TRLC-LINKS: REQ-SIM-012
    /// The 32 kHz oscillator running (`Some(32768)`) or stopped.
    pub fn set_clock(&mut self, now: Ps, hz32k: Option<u64>) {
        let hz = hz32k.map(|f| f / 32);
        if self.clock.map(|c| c.hz) == hz {
            return;
        }
        self.advance(now);
        self.clock = hz.map(Clock::new);
        self.at = self.clock.map_or(0, |c| c.edges_by(now));
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        self.status && self.enable
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn next_event(&self) -> Option<Ps> {
        if !self.enable || self.status {
            return None;
        }
        Some(self.clock?.time_of_edge(
            self.at
                + self.count as u64
                + if self.count == 0 {
                    self.preset as u64 + 1
                } else {
                    0
                },
        ))
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn advance(&mut self, now: Ps) {
        let Some(c) = self.clock else { return };
        let t = c.edges_by(now);
        if t <= self.at {
            return;
        }
        let n = t - self.at;
        self.at = t;
        let period = self.preset as u64 + 1;
        // Ticks to the next zero: `count`, or from 0 a whole period (the next tick loads
        // PRESET); after that every PRESET + 1 ticks.
        let first = if self.count == 0 {
            period
        } else {
            self.count as u64
        };
        if n < first {
            self.count = (first - n) as u32;
            return;
        }
        self.status |= self.enable;
        let rem = (n - first) % period;
        self.count = if rem == 0 { 0 } else { (period - rem) as u32 };
    }
}

impl AlarmTimer {
    // TRLC-LINKS: REQ-SIM-008
    /// CLR_EN / SET_EN / CLR_STAT / SET_STAT (Table 860): writing 1 clears or sets.
    fn write_flag(&mut self, o: u32, one: bool) {
        if !one {
            return;
        }
        let set = o & 4 != 0;
        if o < 0xFE0 {
            self.enable = set;
        } else {
            self.status = set;
        }
    }
}

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
impl Peripheral for AlarmTimer {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        self.advance(a.now);
        let v = match off & !3 {
            0x000 => self.count,
            0x004 => self.preset,
            0xFE0 => self.status as u32,
            0xFE4 => self.enable as u32,
            0xFD8 | 0xFDC | 0xFE8 | 0xFEC => 0,
            _ => {
                self.diag
                    .misuse(a.now, "ATIMER", format!("read of reserved offset {off:#x}"));
                0
            }
        };
        lane_read(v, off & 3, size)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, _size): (u32, u8), value: u32) {
        self.advance(a.now);
        match off & !3 {
            0x000 => self.count = value & 0xFFFF,
            0x004 => self.preset = value & 0xFFFF,
            o @ (0xFD8 | 0xFDC | 0xFE8 | 0xFEC) => self.write_flag(o, value & 1 != 0),
            _ => self.diag.misuse(
                a.now,
                "ATIMER",
                format!("write to reserved/read-only offset {off:#x}"),
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::PS_PER_S;

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn rtc_counts_carries_and_alarms() {
        let mut r = Rtc::new(Diag::new());
        let a = Access::m4(0);
        r.set_clock(0, Some(32_768));
        // 2024-02-28 23:59:58, leap year.
        for (o, v) in [
            (0x20, 58),
            (0x24, 59),
            (0x28, 23),
            (0x2C, 28),
            (0x30, 3),
            (0x34, 59),
            (0x38, 2),
            (0x3C, 2024),
        ] {
            r.write(&a, (o, 4), v);
        }
        r.write(&a, (0x0C, 4), 8); // interrupt on day-of-month increment
        r.write(&a, (0x10, 4), !1 & 0xFF); // alarm on seconds only
        r.write(&a, (0x60, 4), 1);
        r.write(&a, (0x08, 4), 1);
        assert_eq!(r.next_event(), Some(PS_PER_S));
        r.advance(2 * PS_PER_S);
        assert_eq!(r.read(&a, 0x18, 4), 29 | (2 << 8) | (2024 << 16));
        assert_eq!(r.read(&a, 0x000, 4), 1, "day increment, alarm not yet");
        r.advance(3 * PS_PER_S);
        assert_eq!(r.read(&a, 0x000, 4), 3);
        r.write(&a, (0x000, 4), 3);
        assert!(!r.irq());
        // Fast-forward a whole day.
        let t = Access::m4(3 * PS_PER_S + 86_400 * PS_PER_S);
        assert_eq!(r.read(&t, 0x18, 4) & 0xFFF, 1 | (3 << 8), "March 1st");
        assert_eq!(r.read(&t, 0x1C, 4), 61);
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn rtc_calibration_forward() {
        let mut r = Rtc::new(Diag::new());
        let a = Access::m4(0);
        r.set_clock(0, Some(32_768));
        r.write(&a, (0x40, 4), 10); // forward: every 10 s add one
        r.write(&a, (0x08, 4), 1); // CLKEN, CCALEN = 0 (enabled)
        r.advance(10 * PS_PER_S);
        assert_eq!(r.read(&a, 0x20, 4), 11);
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn alarm_timer_period() {
        let mut t = AlarmTimer::new(Diag::new());
        let a = Access::m4(0);
        t.set_clock(0, Some(32_768));
        t.write(&a, (0x004, 4), 9); // period 10 / 1024 s
        t.write(&a, (0x000, 4), 9);
        t.write(&a, (0xFDC, 4), 1);
        let e = t.next_event().unwrap();
        assert_eq!(e, Clock::new(1024).time_of_edge(9));
        t.advance(e);
        assert!(t.irq());
        assert_eq!(t.read(&Access::m4(e), 0x000, 4), 0);
        t.write(&Access::m4(e), (0xFE8, 4), 1);
        let later = Clock::new(1024).time_of_edge(9 + 3);
        assert_eq!(
            t.read(&Access::m4(later), 0x000, 4),
            7,
            "reloaded from PRESET"
        );
        assert!(!t.irq());
    }
}
