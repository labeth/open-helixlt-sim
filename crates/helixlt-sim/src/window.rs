// ENGMODEL-OWNER-UNIT: FU-CLI
//! Live window (feature `window`): the LCD (spec 07, 800 x 480) above a panel strip with the
//! twelve footswitch LED rings (spec 06 §6). Inputs are applied at the current simulated time
//! (REQ-SIM-023):
//!
//! - footswitches FS1-FS12 (host-read contacts, spec 10 §3.4): keys 1-9, 0, -, = or a mouse
//!   press on the ring; Shift + key = the touch sensor of that footswitch (spec 06 §5.2);
//! - panel switches 0-11 (spec 06 §5.1): F1-F12;
//! - encoders 0-5 (spec 06 §5.3): A/Z, S/X, D/C, F/V, G/B, H/N turn one detent left/right;
//! - Escape or closing the window stops the run.

use board::helix::HelixBoard;
use board::script::Action;
use minifb::{Key, KeyRepeat, MouseButton, MouseMode, Window, WindowOptions};

const W: usize = 800;
const LCD_H: usize = 480;
const STRIP: usize = 90;
const H: usize = LCD_H + STRIP;

const FS_KEYS: [Key; 12] = [
    Key::Key1,
    Key::Key2,
    Key::Key3,
    Key::Key4,
    Key::Key5,
    Key::Key6,
    Key::Key7,
    Key::Key8,
    Key::Key9,
    Key::Key0,
    Key::Minus,
    Key::Equal,
];
const SW_KEYS: [Key; 12] = [
    Key::F1,
    Key::F2,
    Key::F3,
    Key::F4,
    Key::F5,
    Key::F6,
    Key::F7,
    Key::F8,
    Key::F9,
    Key::F10,
    Key::F11,
    Key::F12,
];
const ENC_KEYS: [(Key, Key); 6] = [
    (Key::A, Key::Z),
    (Key::S, Key::X),
    (Key::D, Key::C),
    (Key::F, Key::V),
    (Key::G, Key::B),
    (Key::H, Key::N),
];

pub struct Live {
    win: Window,
    buf: Vec<u32>,
    fs_down: [bool; 12],
    touch_down: [bool; 12],
    sw_down: [bool; 12],
    leds: Vec<Vec<f64>>,
    last: std::time::Instant,
}

impl Live {
    // TRLC-LINKS: REQ-SIM-023
    pub fn open() -> Result<Self, String> {
        let win = Window::new("helixlt-sim", W, H, WindowOptions::default())
            .map_err(|e| format!("window: {e}"))?;
        Ok(Live {
            win,
            buf: vec![0; W * H],
            fs_down: [false; 12],
            touch_down: [false; 12],
            sw_down: [false; 12],
            leds: vec![vec![0.0; 3]; 12],
            last: std::time::Instant::now(),
        })
    }

    /// Ring k's box on the strip: (x0, y0, size).
    fn ring(k: usize) -> (usize, usize, usize) {
        let size = 50;
        let gap = (W - 6 * size) / 7;
        let (col, row) = (k % 6, k / 6);
        (
            gap + col * (size + gap),
            LCD_H + 5 + row * (STRIP / 2),
            size.min(STRIP / 2 - 6),
        )
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Poll inputs and redraw (about 30 times per wall second). Returns false when closed.
    pub fn update(&mut self, hb: &mut HelixBoard, leds: Option<Vec<Vec<f64>>>) -> bool {
        if !self.win.is_open() || self.win.is_key_down(Key::Escape) {
            return false;
        }
        if let Some(l) = leds.filter(|l| !l.is_empty()) {
            self.leds = l;
        }
        if self.last.elapsed() < std::time::Duration::from_millis(33) {
            return true;
        }
        self.last = std::time::Instant::now();
        let shift = self.win.is_key_down(Key::LeftShift) || self.win.is_key_down(Key::RightShift);
        let mouse = self
            .win
            .get_mouse_down(MouseButton::Left)
            .then(|| self.win.get_mouse_pos(MouseMode::Discard))
            .flatten();
        let now = hb.now();
        for k in 0..12 {
            self.ring_inputs(hb, k, (mouse, shift, now));
        }
        self.encoder_inputs(hb);
        self.draw(hb);
        self.win.update_with_buffer(&self.buf, W, H).is_ok()
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Footswitch `k` (its key without Shift, or a click on its ring), its touch (key with
    /// Shift) and panel switch `k`: report the changes to the board.
    fn ring_inputs(
        &mut self,
        hb: &mut HelixBoard,
        k: usize,
        (mouse, shift, now): (Option<(f32, f32)>, bool, sim_core::Ps),
    ) {
        let clicked = mouse.is_some_and(|m| Self::in_ring(k, m));
        let key = self.win.is_key_down(FS_KEYS[k]);
        let fs = (key && !shift) || clicked;
        if fs != self.fs_down[k] {
            self.fs_down[k] = fs;
            hb.host_switch(32 + k as u32, fs, now);
        }
        let touch = key && shift;
        if touch != self.touch_down[k] {
            self.touch_down[k] = touch;
            let _ = hb.apply(&Action::Touch {
                index: k as u32,
                on: touch,
            });
        }
        self.panel_switch_input(hb, k);
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Whether window position `(x, y)` lies on footswitch ring `k`.
    fn in_ring(k: usize, (x, y): (f32, f32)) -> bool {
        let (x0, y0, s) = Self::ring(k);
        let (x, y) = (x as usize, y as usize);
        (x0..x0 + s).contains(&x) && (y0..y0 + s).contains(&y)
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Panel switch `k` (its key): report a change to the board.
    fn panel_switch_input(&mut self, hb: &mut HelixBoard, k: usize) {
        let sw = self.win.is_key_down(SW_KEYS[k]);
        if sw != self.sw_down[k] {
            self.sw_down[k] = sw;
            let _ = hb.apply(&Action::PanelSwitch {
                index: k as u32,
                pressed: sw,
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Encoder keys (left/right pair per encoder, with key repeat): one detent per press.
    fn encoder_inputs(&mut self, hb: &mut HelixBoard) {
        let keys = ENC_KEYS
            .iter()
            .enumerate()
            .flat_map(|(n, (l, r))| [(n, *l, -1), (n, *r, 1)]);
        for (n, key, d) in keys {
            if self.win.is_key_pressed(key, KeyRepeat::Yes) {
                let _ = hb.apply(&Action::Encoder {
                    index: n as u32,
                    detents: d,
                });
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// The host's screen above the strip of footswitch rings (LED colours, pressed state).
    fn draw(&mut self, hb: &HelixBoard) {
        type Host = board::host::HostChip<board::core::Armv7mCore>;
        if let Some((w, h, px)) = hb.board.get::<Host>(hb.ids.host).and_then(|h| h.screen()) {
            let n = (w as usize).min(W);
            for y in 0..(h as usize).min(LCD_H) {
                self.buf[y * W..y * W + n].copy_from_slice(&px[y * w as usize..y * w as usize + n]);
            }
        }
        self.buf[LCD_H * W..].fill(0x0020_2020);
        for k in 0..12 {
            self.draw_ring(k);
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Footswitch ring `k`: its LED colour (brighter while pressed) inside a grey edge.
    fn draw_ring(&mut self, k: usize) {
        let (x0, y0, s) = Self::ring(k);
        // spec 06 §6: c0 = B, c1 = G, c2 = R if the host builds them from 0x00RRGGBB
        let c = self.leds.get(k).cloned().unwrap_or_default();
        let ch = |i: usize| ((c.get(i).copied().unwrap_or(0.0).clamp(0.0, 1.0)) * 255.0) as u32;
        let col = ch(2) << 16 | ch(1) << 8 | ch(0) | if self.fs_down[k] { 0x0040_4040 } else { 0 };
        for (x, y) in (y0..y0 + s).flat_map(|y| (x0..x0 + s).map(move |x| (x, y))) {
            let edge = [x0, x0 + s - 1].contains(&x) || [y0, y0 + s - 1].contains(&y);
            self.buf[y * W + x] = if edge { 0x0080_8080 } else { col };
        }
    }
}
