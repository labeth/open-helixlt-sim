// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! LCD controller (UM10503 ch. 28; ARM PL111-based), TFT modes.
//!
//! Each frame is VSW+1 sync lines, VBP back-porch lines, LPP+1 active lines and VFP front-porch
//! lines; a line is HSW+1 + HBP+1 + 16 x (PPL+1) + HFP+1 panel clocks (Tables 668, 669). The
//! panel clock is CCLK (BASE_LCD_CLK) or LCDCLKIN (CLKSEL), divided by PCD + 2 unless BCD
//! (Table 670). At frame start UPBASE is latched into UPCURR (LNBU interrupt); the vertical
//! compare interrupt fires at the phase LCDVCOMP selects (Table 674). At the start of the front
//! porch the frame buffer is read through the AHB master and converted into the values on the
//! LCDVD[23:0] pins per Table 696/697/708, all pixel formats (1/2/4/8 bpp palette, 16 bpp
//! 1:5:5:5, 5:6:5, 12 bpp 4:4:4, 24 bpp), byte/pixel orders (Tables 693-695) and BGR.
//! Not modelled (reported): STN panels, dual panel, the hardware cursor, FIFO underflow.

use crate::bus::{lane_merge, lane_read, Access, DmaBus, Peripheral};
use crate::diag::Diag;
use sim_core::{Ps, PS_PER_S};

/// Panel timing as programmed (pixel clocks / lines; the "value + 1" fields are resolved).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct LcdTiming {
    pub pclk_hz: u64,
    pub width: u32,
    pub height: u32,
    pub hsw: u32,
    pub hbp: u32,
    pub hfp: u32,
    pub vsw: u32,
    pub vbp: u32,
    pub vfp: u32,
    pub invert_vsync: bool,
    pub invert_hsync: bool,
    pub invert_pclk: bool,
    pub invert_oe: bool,
}

impl LcdTiming {
    // TRLC-LINKS: REQ-SIM-011
    pub fn line_clocks(&self) -> u64 {
        (self.hsw + self.hbp + self.width + self.hfp) as u64
    }
    // TRLC-LINKS: REQ-SIM-011
    pub fn frame_lines(&self) -> u64 {
        (self.vsw + self.vbp + self.height + self.vfp) as u64
    }
    // TRLC-LINKS: REQ-SIM-011
    pub fn line_ps(&self) -> Ps {
        self.line_clocks() * PS_PER_S / self.pclk_hz
    }
    // TRLC-LINKS: REQ-SIM-011
    pub fn frame_ps(&self) -> Ps {
        self.frame_lines() * self.line_ps()
    }
}

/// One frame as driven on the LCDVD[23:0] pins (bit n = LCDVDn) for each pixel, row-major.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct LcdFrame {
    /// Start of the frame's vertical sync.
    pub at: Ps,
    pub timing: LcdTiming,
    pub vd: Vec<u32>,
}

impl LcdFrame {
    // TRLC-LINKS: REQ-SIM-045
    /// The frame as 0x00RRGGBB for a 24-bit TFT wired LCDVD7:0 = R, 15:8 = G, 23:16 = B
    /// (Table 708, 24-bit column). Lines the controller does not drive read 0.
    pub fn to_rgb888(&self) -> Vec<u32> {
        self.vd
            .iter()
            .map(|&v| ((v & 0xFF) << 16) | (v & 0xFF00) | ((v >> 16) & 0xFF))
            .collect()
    }
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Lcd {
    timh: u32,
    timv: u32,
    pol: u32,
    le: u32,
    upbase: u32,
    lpbase: u32,
    ctrl: u32,
    intmsk: u32,
    intraw: u32,
    upcurr: u32,
    lpcurr: u32,
    #[cfg_attr(feature = "snapshot", serde(with = "sim_core::snap::arr"))]
    pal: [u32; 128],
    crsr_img: Vec<u32>,
    crsr: [u32; 12],
    cclk_hz: Option<u64>,
    lcdclkin_hz: Option<u64>,
    /// Start of the current frame.
    frame_t0: Option<Ps>,
    /// Phases of the current frame already processed: bit0 VS, 1 BP, 2 active, 3 FP.
    phases: u8,
    timing: Option<LcdTiming>,
    frames: Vec<LcdFrame>,
    pub frame_count: u64,
    diag: Diag,
}

impl Lcd {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(diag: Diag) -> Self {
        Lcd {
            timh: 0,
            timv: 0,
            pol: 0,
            le: 0,
            upbase: 0,
            lpbase: 0,
            ctrl: 0,
            intmsk: 0,
            intraw: 0,
            upcurr: 0,
            lpcurr: 0,
            pal: [0; 128],
            crsr_img: vec![0; 256],
            crsr: [0; 12],
            cclk_hz: None,
            lcdclkin_hz: None,
            frame_t0: None,
            phases: 0,
            timing: None,
            frames: vec![],
            frame_count: 0,
            diag,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self) {
        let (c, l, d) = (self.cclk_hz, self.lcdclkin_hz, self.diag.clone());
        *self = Lcd::new(d);
        self.cclk_hz = c;
        self.lcdclkin_hz = l;
    }
    // TRLC-LINKS: REQ-SIM-012
    /// CCLK of the LCD (BASE_LCD_CLK) and the LCDCLKIN pin clock (GP_CLKIN).
    pub fn set_clocks(&mut self, cclk: Option<u64>, lcdclkin: Option<u64>) {
        self.cclk_hz = cclk;
        self.lcdclkin_hz = lcdclkin;
    }

    // TRLC-LINKS: REQ-SIM-008
    fn enabled(&self) -> bool {
        self.ctrl & 1 != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Current timing from the registers, None if the panel clock is not running.
    pub fn timing(&self) -> Option<LcdTiming> {
        let src = if self.pol & (1 << 5) != 0 {
            self.lcdclkin_hz
        } else {
            self.cclk_hz
        }?;
        let pcd = ((self.pol >> 27) << 5) | (self.pol & 0x1F);
        let pclk = if self.pol & (1 << 26) != 0 {
            src
        } else {
            src / (pcd as u64 + 2)
        };
        if pclk == 0 {
            return None;
        }
        Some(LcdTiming {
            pclk_hz: pclk,
            width: 16 * (((self.timh >> 2) & 0x3F) + 1),
            height: (self.timv & 0x3FF) + 1,
            hsw: ((self.timh >> 8) & 0xFF) + 1,
            hfp: ((self.timh >> 16) & 0xFF) + 1,
            hbp: ((self.timh >> 24) & 0xFF) + 1,
            vsw: ((self.timv >> 10) & 0x3F) + 1,
            vfp: (self.timv >> 16) & 0xFF,
            vbp: (self.timv >> 24) & 0xFF,
            invert_vsync: self.pol & (1 << 11) != 0,
            invert_hsync: self.pol & (1 << 12) != 0,
            invert_pclk: self.pol & (1 << 13) != 0,
            invert_oe: self.pol & (1 << 14) != 0,
        })
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        self.intraw & self.intmsk & 0x1E != 0
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Completed frames since the last call.
    pub fn take_frames(&mut self) -> Vec<LcdFrame> {
        std::mem::take(&mut self.frames)
    }

    // TRLC-LINKS: REQ-SIM-011
    fn phase_times(&self, t0: Ps, t: &LcdTiming) -> [Ps; 5] {
        let l = t.line_ps();
        [
            t0,
            t0 + t.vsw as u64 * l,
            t0 + (t.vsw + t.vbp) as u64 * l,
            t0 + (t.vsw + t.vbp + t.height) as u64 * l,
            t0 + t.frame_lines() * l,
        ]
    }

    // TRLC-LINKS: REQ-SIM-011
    pub fn next_event(&self) -> Option<Ps> {
        let t0 = self.frame_t0?;
        let t = self.timing?;
        let ph = self.phase_times(t0, &t);
        (0..5).find(|&i| self.phases >> i & 1 == 0).map(|i| ph[i])
    }

    // TRLC-LINKS: REQ-SIM-011
    pub fn advance(&mut self, now: Ps, mem: &mut dyn DmaBus) {
        for _ in 0..1000 {
            let Some(at) = self.next_event() else { return };
            if at > now {
                return;
            }
            let i = self.phases.trailing_ones();
            self.phases |= 1 << i;
            self.run_phase(i, at, mem);
        }
    }

    // TRLC-LINKS: REQ-SIM-011
    /// Phase i of the frame starts at `at`: VS (0), BP (1), active (2), FP (3), next frame (4).
    /// The vertical compare interrupt fires at the phase LCDVCOMP selects (Table 674).
    fn run_phase(&mut self, i: u32, at: Ps, mem: &mut dyn DmaBus) {
        if i < 4 && (self.ctrl >> 12) & 3 == i {
            self.intraw |= 1 << 3;
        }
        match i {
            0 => {
                // Frame start: base addresses latched (LNBU, Table 676).
                self.upcurr = self.upbase;
                self.lpcurr = self.lpbase;
                self.intraw |= 1 << 2;
            }
            1 | 2 => {}
            3 => self.emit_frame(at, mem),
            _ => {
                // Next frame. Timing changes take effect here.
                self.timing = self.timing();
                self.frame_t0 = self.timing.map(|_| at);
                self.phases = 0;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn bpp_code(&self) -> u32 {
        (self.ctrl >> 1) & 7
    }

    // TRLC-LINKS: REQ-SIM-018
    fn emit_frame(&mut self, at: Ps, mem: &mut dyn DmaBus) {
        let Some(t) = self.timing else { return };
        let t0 = self.frame_t0.unwrap_or(at);
        if !self.panel_driven(at) {
            return;
        }
        let bits = [1u32, 2, 4, 8, 16, 32, 16, 16][self.bpp_code() as usize];
        let npix = (t.width * t.height) as usize;
        let nwords = (npix as u64 * bits as u64).div_ceil(32) as usize;
        let mut raw = vec![0u8; nwords * 4];
        if mem.dma_read(self.upcurr & !7, &mut raw).is_err() {
            // AHB master error (BER, Table 676).
            self.intraw |= 1 << 4;
            self.diag.misuse(
                at,
                "LCD",
                format!("frame buffer at {:#010x} not readable (BER)", self.upcurr),
            );
            return;
        }
        let mut vd = self.unpack_pixels(&raw, bits, npix);
        if self.crsr[0] & 1 != 0 {
            self.overlay_cursor(&mut vd, t.width, t.height);
        }
        self.frame_count += 1;
        if self.frames.len() >= 4 {
            self.frames.remove(0);
        }
        self.frames.push(LcdFrame {
            at: t0,
            timing: t,
            vd,
        });
    }

    // TRLC-LINKS: REQ-SIM-018
    /// A TFT panel with LCDPWR on receives the frame; STN and dual panels are reported.
    fn panel_driven(&self, at: Ps) -> bool {
        if self.ctrl & (1 << 5) == 0 {
            self.diag
                .unimpl(at, "LCD", "STN panels not modelled (CTRL.LCDTFT = 0)");
            return false;
        }
        if self.ctrl & (1 << 7) != 0 {
            self.diag.unimpl(at, "LCD", "dual panel not modelled");
        }
        // LCDPWR off: the panel signals are held low; nothing reaches the panel.
        self.ctrl & (1 << 11) != 0
    }

    // TRLC-LINKS: REQ-SIM-018
    /// The first `npix` pixels of the frame buffer words as LCDVD values.
    fn unpack_pixels(&self, raw: &[u8], bits: u32, npix: usize) -> Vec<u32> {
        let bebo = self.ctrl & (1 << 9) != 0;
        let per = 32 / bits;
        raw.chunks_exact(4)
            .flat_map(|c| {
                let w = u32::from_le_bytes(c.try_into().unwrap());
                let w = if bebo { w.swap_bytes() } else { w };
                (0..per).map(move |i| (w, i))
            })
            .take(npix)
            .map(|(w, i)| self.pixel(self.pixel_bits(w, i, bits)))
            .collect()
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Pixel i of a frame buffer word under the byte/pixel order (Tables 693-695).
    fn pixel_bits(&self, w: u32, i: u32, bits: u32) -> u32 {
        if bits >= 32 {
            return w;
        }
        let bebo = self.ctrl & (1 << 9) != 0;
        let bepo = self.ctrl & (1 << 10) != 0;
        let sh = if bebo {
            // Big-endian byte and pixel: pixel 0 in the MSBs (Table 694).
            32 - bits * (i + 1)
        } else if bepo && bits < 8 {
            // Little-endian byte, big-endian pixel: MSBs of byte 0 first (Table 695).
            let b = (i * bits) / 8;
            8 * b + 8 - bits - (i * bits) % 8
        } else {
            bits * i
        };
        (w >> sh) & ((1 << bits) - 1)
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Hardware cursor overlay (§28.7.6, Tables 701-704): 32x32 (four images) or 64x64, two
    /// bits per pixel: 00 CRSR_PAL0, 01 CRSR_PAL1, 10 transparent, 11 inverted. A byte holds
    /// four pixels, the first in its two most significant bits; the low byte of a word holds the
    /// first four pixels of its 16. CRSR_CLIP skips image pixels at the left/top edge.
    fn overlay_cursor(&self, vd: &mut [u32], w: u32, h: u32) {
        let (size, base) = self.cursor_image();
        let (cx, cy) = (self.crsr[4] & 0x3FF, (self.crsr[4] >> 16) & 0x3FF);
        let (clx, cly) = (self.crsr[5] & 0x3F, (self.crsr[5] >> 8) & 0x3F);
        let driven = self.cursor_lines();
        let image = (cly..size).flat_map(|iy| (clx..size).map(move |ix| (ix, iy)));
        for (ix, iy) in image {
            let (sx, sy) = (cx + ix - clx, cy + iy - cly);
            if sx >= w || sy >= h {
                continue;
            }
            let word = self.crsr_img[base + (iy * (size / 16) + ix / 16) as usize];
            let xi = ix % 16;
            let code = (word >> (8 * (xi / 4) + 6 - 2 * (xi % 4))) & 3;
            let px = &mut vd[(sy * w + sx) as usize];
            *px = self.cursor_pixel(code, *px, driven);
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Cursor size and the first word of the selected image (CRSR_CFG, CRSR_CTRL).
    fn cursor_image(&self) -> (u32, usize) {
        if self.crsr[1] & 1 != 0 {
            (64, 0)
        } else {
            (32, 64 * ((self.crsr[0] >> 4) & 3) as usize)
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Only the panel lines the current format drives carry the cursor colours.
    fn cursor_lines(&self) -> u32 {
        match self.bpp_code() {
            5 => 0xFF_FFFF,
            6 => 0xF8_FCF8,
            7 => 0xF0_F0F0,
            _ => 0xFC_FCFC,
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// A pixel under cursor code 00 (PAL0), 01 (PAL1), 10 (transparent) or 11 (inverted).
    fn cursor_pixel(&self, code: u32, px: u32, driven: u32) -> u32 {
        match code {
            0 => self.crsr[2] & driven,
            1 => self.crsr[3] & driven,
            3 => px ^ driven,
            _ => px,
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// LCDVD[23:0] for one pixel value (Tables 696-697, 708).
    fn pixel(&self, p: u32) -> u32 {
        let ((r, g, b, i), layout) = self.pixel_fields(p);
        let (r, b) = if self.ctrl & (1 << 8) != 0 {
            (b, r)
        } else {
            (r, b)
        };
        match layout {
            888 => r | (g << 8) | (b << 16),
            565 => (r << 3) | (g << 10) | (b << 19),
            444 => (r << 4) | (g << 12) | (b << 20),
            _ => (r << 3) | (i << 2) | (g << 11) | (i << 10) | (b << 19) | (i << 18),
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// ((R, G, B, intensity), layout) of a pixel value for the current BPP.
    fn pixel_fields(&self, p: u32) -> ((u32, u32, u32, u32), u32) {
        match self.bpp_code() {
            // Palette: 256 x 16 bit, two entries per word; 1:5:5:5 format.
            0..=3 => (
                split_1555(self.pal[(p as usize >> 1) & 127] >> (16 * (p & 1))),
                1555,
            ),
            4 => (split_1555(p), 1555),
            5 => ((p & 0xFF, (p >> 8) & 0xFF, (p >> 16) & 0xFF, 0), 888),
            6 => ((p & 0x1F, (p >> 5) & 0x3F, (p >> 11) & 0x1F, 0), 565),
            _ => ((p & 0xF, (p >> 4) & 0xF, (p >> 8) & 0xF, 0), 444),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// CTRL write: LCDEN starts (timing latched) or stops the frame sequence.
    fn write_ctrl(&mut self, now: Ps, os: (u32, u8), value: u32) {
        let old = self.ctrl;
        self.ctrl = lane_merge(self.ctrl, os, value) & 0x1_3FFF;
        let (was, is) = (old & 1 != 0, self.enabled());
        if !was && is {
            self.start_frames(now);
        }
        if was && !is {
            self.frame_t0 = None;
        }
        self.note_power_order(now, old);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn start_frames(&mut self, now: Ps) {
        self.timing = self.timing();
        if self.timing.is_none() {
            self.diag
                .misuse(now, "LCD", "LCD enabled without a panel clock");
        } else {
            self.diag
                .info(now, "LCD", format!("enabled: {:?}", self.timing));
        }
        self.frame_t0 = self.timing.map(|_| now);
        self.phases = 0;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// PL111 power sequencing recommends LCDEN before LCDPWR; the hardware tolerates either
    /// order, so this is only logged.
    fn note_power_order(&self, now: Ps, old: u32) {
        let pwr_on = self.ctrl & (1 << 11) != 0 && old & (1 << 11) == 0;
        if pwr_on && !self.enabled() {
            self.diag.info(now, "LCD", "LCDPWR set while LCDEN = 0");
        }
    }
}

// TRLC-LINKS: REQ-SIM-018
/// (R, G, B, I) of a 1:5:5:5 value.
fn split_1555(e: u32) -> (u32, u32, u32, u32) {
    (e & 0x1F, (e >> 5) & 0x1F, (e >> 10) & 0x1F, (e >> 15) & 1)
}

type ReadReg = (u32, fn(&Lcd) -> u32);
type WriteReg = (u32, fn(&mut Lcd, Ps, (u32, u8), u32));

/// Scalar registers (Table 667); the palette and cursor arrays are decoded separately.
const READ_REGS: [ReadReg; 12] = [
    (0x000, |l| l.timh),
    (0x004, |l| l.timv),
    (0x008, |l| l.pol),
    (0x00C, |l| l.le),
    (0x010, |l| l.upbase),
    (0x014, |l| l.lpbase),
    (0x018, |l| l.ctrl),
    (0x01C, |l| l.intmsk),
    (0x020, |l| l.intraw),
    (0x024, |l| l.intraw & l.intmsk),
    (0x02C, |l| l.upcurr),
    (0x030, |l| l.lpcurr),
];

/// Writable scalar registers with their masks; INTCLR is write-1-to-clear.
const WRITE_REGS: [WriteReg; 9] = [
    (0x000, |l, _, os, v| l.timh = lane_merge(l.timh, os, v) & !3),
    (0x004, |l, _, os, v| l.timv = lane_merge(l.timv, os, v)),
    (0x008, |l, _, os, v| l.pol = lane_merge(l.pol, os, v)),
    (0x00C, |l, _, os, v| {
        l.le = lane_merge(l.le, os, v) & 0x1_007F
    }),
    (0x010, |l, _, os, v| {
        l.upbase = lane_merge(l.upbase, os, v) & !7
    }),
    (0x014, |l, _, os, v| {
        l.lpbase = lane_merge(l.lpbase, os, v) & !7
    }),
    (0x018, Lcd::write_ctrl),
    (0x01C, |l, _, os, v| {
        l.intmsk = lane_merge(l.intmsk, os, v) & 0x1E
    }),
    (0x028, |l, _, os, v| {
        l.intraw &= !(lane_merge(0, os, v) & 0x1E)
    }),
];

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
impl Peripheral for Lcd {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        let o = off & !3;
        let v = match o {
            0x200..=0x3FC => Some(self.pal[((o - 0x200) / 4) as usize]),
            0x800..=0xBFC => Some(self.crsr_img[((o - 0x800) / 4) as usize]),
            0xC00..=0xC2C => Some(self.crsr[((o - 0xC00) / 4) as usize]),
            _ => READ_REGS.iter().find(|e| e.0 == o).map(|e| (e.1)(self)),
        };
        let v = v.unwrap_or_else(|| {
            self.diag
                .misuse(a.now, "LCD", format!("read of reserved offset {off:#x}"));
            0
        });
        lane_read(v, off & 3, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, size): (u32, u8), value: u32) {
        let o = off & !3;
        let os = (off, size);
        match o {
            0x200..=0x3FC => {
                let i = ((o - 0x200) / 4) as usize;
                self.pal[i] = lane_merge(self.pal[i], os, value);
            }
            0x800..=0xBFC => self.crsr_img[((o - 0x800) / 4) as usize] = lane_merge(0, os, value),
            // CRSR_INTCLR clears CRSR_INTRAW.
            0xC24 => self.crsr[10] &= !(lane_merge(0, os, value) & 1),
            0xC00..=0xC2C => {
                let i = ((o - 0xC00) / 4) as usize;
                self.crsr[i] = lane_merge(self.crsr[i], os, value);
            }
            _ => match WRITE_REGS.iter().find(|e| e.0 == o) {
                Some(e) => (e.1)(self, a.now, os, value),
                None => self.diag.misuse(
                    a.now,
                    "LCD",
                    format!("write to reserved/read-only offset {off:#x}"),
                ),
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::FlatMem;

    fn lcd(ctrl_bpp: u32) -> (Lcd, FlatMem) {
        let d = Diag::new();
        d.set_strict(true);
        let mut l = Lcd::new(d);
        l.set_clocks(Some(12_000_000), None);
        let a = Access::m4(0);
        // 32 x 2 panel, HSW 2, HBP 3, HFP 4 clocks; VSW 1, VBP 1, VFP 1 lines; BCD.
        l.write(&a, (0x000, 4), (1 << 2) | (1 << 8) | (3 << 16) | (2 << 24));
        l.write(&a, (0x004, 4), 1 | (1 << 16) | (1 << 24));
        l.write(&a, (0x008, 4), 1 << 26);
        l.write(&a, (0x010, 4), 0x2000_0000);
        l.write(&a, (0x01C, 4), 0x8); // VCOMP only
        l.write(&a, (0x018, 4), (ctrl_bpp << 1) | (1 << 5) | (2 << 12) | 1);
        l.write(
            &a,
            (0x018, 4),
            (ctrl_bpp << 1) | (1 << 5) | (2 << 12) | 1 | (1 << 11),
        );
        (l, FlatMem::new(0x2000_0000, 0x1000))
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn timing_and_interrupts() {
        let (mut l, mut m) = lcd(6);
        let t = l.timing().unwrap();
        assert_eq!(
            (t.width, t.height, t.line_clocks(), t.frame_lines()),
            (32, 2, 2 + 3 + 32 + 4, 5)
        );
        let line = t.line_ps();
        l.advance(0, &mut m);
        assert_eq!(
            l.read(&Access::m4(0), 0x020, 4) & 4,
            4,
            "LNBU at frame start"
        );
        assert!(!l.irq(), "LNBU is masked");
        l.write(&Access::m4(0), (0x028, 4), 4);
        l.advance(2 * line - 1, &mut m);
        assert!(!l.irq());
        l.advance(2 * line, &mut m);
        assert!(l.irq(), "vertical compare at the start of active video");
        l.advance(4 * line, &mut m);
        assert_eq!(l.take_frames().len(), 1);
        assert_eq!(l.next_event(), Some(5 * line));
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn rgb565_bgr_and_24bpp() {
        let (mut l, mut m) = lcd(6);
        // Pixel 0 = pure red 5:6:5 (0x001F in RGB order), pixel 1 = full green.
        m.data[0..4].copy_from_slice(&(0x001Fu32 | (0x07E0 << 16)).to_le_bytes());
        l.advance(1 << 40, &mut m);
        let f = l.take_frames().pop().unwrap();
        assert_eq!(f.vd[0], 0x1F << 3);
        assert_eq!(f.vd[1], 0x3F << 10);
        assert_eq!(f.to_rgb888()[0], 0xF8_0000);
        // 24 bpp, BGR swaps red and blue.
        let (mut l, mut m) = lcd(5);
        let c = l.ctrl | (1 << 8);
        l.write(&Access::m4(0), (0x018, 4), c);
        m.data[0..4].copy_from_slice(&0x0012_3456u32.to_le_bytes());
        l.advance(1 << 40, &mut m);
        let f = l.take_frames().pop().unwrap();
        assert_eq!(f.vd[0], 0x56_3412);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn hardware_cursor_overlay() {
        let (mut l, mut m) = lcd(5); // 24 bpp, frame black
        let a = Access::m4(0);
        // Cursor 1 (32x32): row 0 = pixels 0..3 codes 00, 01, 10, 11 -> byte 0b00_01_10_11.
        l.write(&a, (0x800 + 0x100, 4), 0b0001_1011);
        l.write(&a, (0xC08, 4), 0x0000FF); // PAL0 red
        l.write(&a, (0xC0C, 4), 0x00FF00); // PAL1 green
        l.write(&a, (0xC10, 4), 3 | (1 << 16)); // at (3, 1)
        l.write(&a, (0xC00, 4), 1 | (1 << 4));
        l.advance(1 << 40, &mut m);
        let f = l.take_frames().pop().unwrap();
        let row = &f.vd[32..32 + 8];
        assert_eq!(&row[3..7], &[0xFF, 0xFF00, 0, 0xFF_FFFF]);
        assert_eq!(f.vd[3], 0, "row 0 untouched");
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn palette_and_pixel_orders() {
        let (mut l, mut m) = lcd(1); // 2 bpp
        let a = Access::m4(0);
        // Palette entries 0..3: 1:5:5:5 values.
        l.write(&a, (0x200, 4), 0x001F << 16); // 0 black, 1 red
        l.write(&a, (0x204, 4), 0x03E0 | (0x7C00 << 16)); // 2 green, 3 blue
                                                          // Little-endian pixel order: byte 0 = p3 p2 p1 p0 = 3,2,1,0 -> 0b11_10_01_00.
        m.data[0] = 0b1110_0100;
        l.advance(1 << 40, &mut m);
        let f = l.take_frames().pop().unwrap();
        assert_eq!(&f.vd[0..4], &[0, 0x1F << 3, 0x1F << 11, 0x1F << 19]);
        // Big-endian pixel order within the byte (LBBP): p0 in bits 7:6.
        let c = l.ctrl | (1 << 10);
        l.write(&a, (0x018, 4), c);
        l.advance(1 << 41, &mut m);
        let f = l.take_frames().pop().unwrap();
        assert_eq!(&f.vd[0..4], &[0x1F << 19, 0x1F << 11, 0x1F << 3, 0]);
    }
}
