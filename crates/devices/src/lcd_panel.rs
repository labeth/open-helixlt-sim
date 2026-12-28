// ENGMODEL-OWNER-UNIT: FU-DEVICES
//! A TFT LCD panel that receives whole frames from an LCD controller.
//!
//! The controller (e.g. the LPC43xx LCD block) converts its frame buffer to RGB888 and hands
//! the panel one frame per vertical period together with the timing it drove. The panel
//! checks that timing against its own limits (as listed in a panel data sheet's AC timing
//! table: pixel clock range, sync widths, porches, polarities) and records violations, so a
//! firmware that programs wrong timing is seen even though the picture is still produced.
//! The last frame is kept and can be exported as PNG.

use crate::png;
use sim_core::Ps;

/// Timing the controller drives with a frame (counts in pixel clocks / lines).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct PanelTiming {
    pub pixel_clock_hz: u64,
    pub hsync_width: u32,
    pub h_back_porch: u32,
    pub h_front_porch: u32,
    pub vsync_width: u32,
    pub v_back_porch: u32,
    pub v_front_porch: u32,
    /// true = sync pulses active low.
    pub hsync_active_low: bool,
    pub vsync_active_low: bool,
    /// true = data sampled on the falling edge of the pixel clock.
    pub data_on_falling_edge: bool,
    /// true = the data-enable signal is active high.
    pub de_active_high: bool,
}

impl PanelTiming {
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-018
    /// Pixel clocks per line including blanking.
    pub fn h_total(&self, width: u32) -> u32 {
        width + self.hsync_width + self.h_back_porch + self.h_front_porch
    }
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-018
    pub fn v_total(&self, height: u32) -> u32 {
        height + self.vsync_width + self.v_back_porch + self.v_front_porch
    }
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-018
    /// Frame period in picoseconds (0 if the pixel clock is 0).
    pub fn frame_ps(&self, width: u32, height: u32) -> Ps {
        if self.pixel_clock_hz == 0 {
            return 0;
        }
        let clocks = self.h_total(width) as u128 * self.v_total(height) as u128;
        (clocks * sim_core::PS_PER_S as u128 / self.pixel_clock_hz as u128) as Ps
    }
}

/// An inclusive range a timing parameter must lie in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Range {
    pub min: u64,
    pub max: u64,
}

impl Range {
    // TRLC-LINKS: REQ-SIM-018
    pub const fn new(min: u64, max: u64) -> Self {
        Range { min, max }
    }
    pub const ANY: Range = Range {
        min: 0,
        max: u64::MAX,
    };
    // TRLC-LINKS: REQ-SIM-018
    fn contains(&self, v: u64) -> bool {
        self.min <= v && v <= self.max
    }
}

/// What a panel accepts. `None` for a polarity means "either".
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct PanelSpec {
    pub width: u32,
    pub height: u32,
    pub pixel_clock_hz: Range,
    pub hsync_width: Range,
    pub h_back_porch: Range,
    pub h_front_porch: Range,
    pub vsync_width: Range,
    pub v_back_porch: Range,
    pub v_front_porch: Range,
    pub hsync_active_low: Option<bool>,
    pub vsync_active_low: Option<bool>,
    pub data_on_falling_edge: Option<bool>,
    /// Frame rate the panel needs (in millihertz), e.g. 50_000..=75_000.
    pub frame_rate_mhz: Range,
}

impl PanelSpec {
    // TRLC-LINKS: REQ-SIM-018
    /// A panel of the given size that accepts any timing.
    pub fn permissive(width: u32, height: u32) -> Self {
        PanelSpec {
            width,
            height,
            pixel_clock_hz: Range::ANY,
            hsync_width: Range::ANY,
            h_back_porch: Range::ANY,
            h_front_porch: Range::ANY,
            vsync_width: Range::ANY,
            v_back_porch: Range::ANY,
            v_front_porch: Range::ANY,
            hsync_active_low: None,
            vsync_active_low: None,
            data_on_falling_edge: None,
            frame_rate_mhz: Range::ANY,
        }
    }
}

/// One timing check that failed for a frame.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Violation {
    pub at: Ps,
    pub frame: u64,
    pub what: String,
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct LcdPanel {
    pub spec: PanelSpec,
    frames: u64,
    last: Vec<u32>,
    last_at: Option<Ps>,
    last_timing: Option<PanelTiming>,
    violations: Vec<Violation>,
    /// Keep at most this many violations (the first ones matter most).
    pub max_violations: usize,
}

impl LcdPanel {
    // TRLC-LINKS: REQ-SIM-018
    pub fn new(spec: PanelSpec) -> Self {
        let n = (spec.width * spec.height) as usize;
        LcdPanel {
            spec,
            frames: 0,
            last: vec![0; n],
            last_at: None,
            last_timing: None,
            violations: vec![],
            max_violations: 1000,
        }
    }

    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-018
    fn violate(&mut self, at: Ps, what: String) {
        if self.violations.len() < self.max_violations {
            self.violations.push(Violation {
                at,
                frame: self.frames,
                what,
            });
        }
    }

    /// Receive one frame at `at` driven with timing `t`. `pixels` are 0x00RRGGBB, row-major,
    /// `width * height` of them. A size other than the panel's is recorded as a violation; the
    /// overlapping part is kept.
    // TRLC-LINKS: REQ-SIM-018
    pub fn accept_frame(
        &mut self,
        (at, t): (Ps, PanelTiming),
        (width, height): (u32, u32),
        pixels: &[u32],
    ) {
        self.frames += 1;
        if (width, height) != (self.spec.width, self.spec.height) {
            self.violate(
                at,
                format!(
                    "size {width}x{height}, panel is {}x{}",
                    self.spec.width, self.spec.height
                ),
            );
        }
        self.check_ranges(at, &t);
        self.check_polarities(at, &t);
        self.check_frame_rate(at, t.frame_ps(width, height));
        self.keep_pixels(at, (width, height), pixels);
        self.last_at = Some(at);
        self.last_timing = Some(t);
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Pixel clock, sync widths and porches against the panel's ranges.
    fn check_ranges(&mut self, at: Ps, t: &PanelTiming) {
        let s = &self.spec;
        let checks: [(&str, u64, Range); 7] = [
            ("pixel clock Hz", t.pixel_clock_hz, s.pixel_clock_hz),
            ("hsync width", t.hsync_width as u64, s.hsync_width),
            ("h back porch", t.h_back_porch as u64, s.h_back_porch),
            ("h front porch", t.h_front_porch as u64, s.h_front_porch),
            ("vsync width", t.vsync_width as u64, s.vsync_width),
            ("v back porch", t.v_back_porch as u64, s.v_back_porch),
            ("v front porch", t.v_front_porch as u64, s.v_front_porch),
        ];
        for (name, v, r) in checks.into_iter().filter(|(_, v, r)| !r.contains(*v)) {
            self.violate(at, format!("{name} {v} outside {}..={}", r.min, r.max));
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Sync and clock-edge polarities the panel needs (None = either).
    fn check_polarities(&mut self, at: Ps, t: &PanelTiming) {
        let s = &self.spec;
        let pol: [(&str, bool, Option<bool>); 3] = [
            ("hsync active low", t.hsync_active_low, s.hsync_active_low),
            ("vsync active low", t.vsync_active_low, s.vsync_active_low),
            (
                "data on falling edge",
                t.data_on_falling_edge,
                s.data_on_falling_edge,
            ),
        ];
        for (name, v, w) in pol.into_iter().filter_map(|(n, v, w)| Some((n, v, w?))) {
            if v != w {
                self.violate(at, format!("{name} = {v}, panel needs {w}"));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Frame rate from the frame period `fp` (not checked when the pixel clock is 0).
    fn check_frame_rate(&mut self, at: Ps, fp: Ps) {
        if fp == 0 {
            return;
        }
        let mhz = (sim_core::PS_PER_S as u128 * 1000 / fp as u128) as u64;
        let r = self.spec.frame_rate_mhz;
        if !r.contains(mhz) {
            self.violate(
                at,
                format!("frame rate {mhz} mHz outside {}..={}", r.min, r.max),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Keep the part of a `width` x `height` frame that overlaps the panel.
    fn keep_pixels(&mut self, at: Ps, (width, height): (u32, u32), pixels: &[u32]) {
        let (pw, ph) = (self.spec.width as usize, self.spec.height as usize);
        let (w, h) = (width as usize, height as usize);
        if pixels.len() < w * h {
            self.violate(at, format!("{} pixels for {width}x{height}", pixels.len()));
        }
        for y in 0..ph.min(h) {
            let row = pixels.iter().skip(y * w).take(pw.min(w));
            for (x, &p) in row.enumerate() {
                self.last[y * pw + x] = p & 0xFF_FFFF;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    pub fn frame_count(&self) -> u64 {
        self.frames
    }
    // TRLC-LINKS: REQ-SIM-018
    /// The last frame received (panel size, 0x00RRGGBB); black before the first frame.
    pub fn frame(&self) -> &[u32] {
        &self.last
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn pixel(&self, x: u32, y: u32) -> u32 {
        self.last[(y * self.spec.width + x) as usize]
    }
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-018
    pub fn last_frame_time(&self) -> Option<Ps> {
        self.last_at
    }
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-018
    pub fn last_timing(&self) -> Option<PanelTiming> {
        self.last_timing
    }
    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-018
    pub fn violations(&self) -> &[Violation] {
        &self.violations
    }
    // TRLC-LINKS: REQ-SIM-045
    pub fn png(&self) -> Vec<u8> {
        png::encode_rgb(self.spec.width, self.spec.height, &self.last)
    }
    // TRLC-LINKS: REQ-SIM-045
    pub fn save_png(&self, path: &std::path::Path) -> std::io::Result<()> {
        std::fs::write(path, self.png())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn timing() -> PanelTiming {
        PanelTiming {
            pixel_clock_hz: 9_000_000,
            hsync_width: 41,
            h_back_porch: 2,
            h_front_porch: 2,
            vsync_width: 10,
            v_back_porch: 2,
            v_front_porch: 2,
            hsync_active_low: true,
            vsync_active_low: true,
            ..Default::default()
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn frame_period() {
        // 480x272 with the blanking above: 525 x 286 clocks at 9 MHz = 16.683 ms
        let t = timing();
        assert_eq!(t.h_total(480), 525);
        assert_eq!(t.v_total(272), 286);
        assert_eq!(
            t.frame_ps(480, 272),
            525 * 286 * 1_000_000_000_000 / 9_000_000
        );
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn keeps_frame_and_checks_timing() {
        let mut spec = PanelSpec::permissive(4, 2);
        spec.hsync_active_low = Some(true);
        spec.pixel_clock_hz = Range::new(1, 10_000_000);
        let mut p = LcdPanel::new(spec);
        let px: Vec<u32> = (0..8).collect();
        p.accept_frame((100, timing()), (4, 2), &px);
        assert_eq!(p.frame_count(), 1);
        assert_eq!(p.pixel(3, 1), 7);
        assert!(p.violations().is_empty(), "{:?}", p.violations());
        let mut t = timing();
        t.hsync_active_low = false;
        t.pixel_clock_hz = 20_000_000;
        p.accept_frame((200, t), (4, 2), &px);
        assert_eq!(p.violations().len(), 2);
        assert_eq!(p.violations()[0].frame, 2);
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn wrong_size_is_recorded_and_cropped() {
        let mut p = LcdPanel::new(PanelSpec::permissive(2, 2));
        p.accept_frame((0, timing()), (3, 1), &[1, 2, 3]);
        assert_eq!(p.violations().len(), 1);
        assert_eq!(p.frame(), &[1, 2, 0, 0]);
        let png = p.png();
        assert_eq!(&png[1..4], b"PNG");
    }
}
