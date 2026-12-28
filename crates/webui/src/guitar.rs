// ENGMODEL-OWNER-UNIT: FU-CLI
//! The web page's instrument input: a polyphonic plucked-string model (Karplus-Strong: a
//! noise burst circulating in a delay line through an averaging low-pass) that sounds like a
//! guitar DI signal, mixed with an uploaded audio file and the browser microphone. Samples are
//! produced on demand at 48 kHz of simulated time, so the input stays in step with the board
//! however fast the simulation runs.

use std::collections::VecDeque;

pub const RATE: f32 = 48_000.0;
const VOICES: usize = 12;

#[derive(Debug)]
struct Voice {
    note: u8,
    line: Vec<f32>,
    pos: usize,
    /// Loop gain per pass (string decay) while held, and the release envelope.
    decay: f32,
    held: bool,
    env: f32,
    age: u64,
    /// Samples to wait before the pluck sounds (strums).
    delay: u32,
}

#[derive(Debug)]
pub struct Guitar {
    voices: Vec<Voice>,
    sustain: bool,
    seed: u32,
    clock: u64,
    pub gain: f32,
    file: Option<(Vec<f32>, usize)>,
    pub file_loop: bool,
    mic: VecDeque<f32>,
    pub mic_on: bool,
}

impl Voice {
    // TRLC-LINKS: REQ-SIM-051
    /// One Karplus-Strong step of this string: its output sample, or None while the pluck
    /// is still delayed (strum).
    fn step(&mut self, sustain: bool) -> Option<f32> {
        if self.delay > 0 {
            self.delay -= 1;
            return None;
        }
        let n = self.line.len();
        let a = self.line[self.pos];
        let b = self.line[(self.pos + 1) % n];
        self.line[self.pos] = self.decay * 0.5 * (a + b);
        self.pos = (self.pos + 1) % n;
        if !(self.held || sustain) {
            // fingers damp the string: about 60 ms
            self.env *= 0.9985;
        }
        Some(a * self.env)
    }
}

impl Default for Guitar {
    fn default() -> Self {
        Guitar {
            voices: Vec::new(),
            sustain: false,
            seed: 0x1234_5678,
            clock: 0,
            gain: 1.0,
            file: None,
            file_loop: false,
            mic: VecDeque::new(),
            mic_on: false,
        }
    }
}

impl Guitar {
    fn noise(&mut self) -> f32 {
        // xorshift32
        let mut x = self.seed;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.seed = x;
        (x as f32 / u32::MAX as f32) * 2.0 - 1.0
    }

    /// Pluck MIDI note `note` with velocity 1-127, `delay_ms` later (for strummed chords).
    pub fn note_on(&mut self, note: u8, vel: u8, delay_ms: f32) {
        let hz = 440.0 * 2f32.powf((note as f32 - 69.0) / 12.0);
        // the averaging filter adds half a sample of delay
        let n = ((RATE / hz - 0.5).round() as usize).clamp(4, 4096);
        let v = (vel.clamp(1, 127) as f32) / 127.0;
        // softer plucks are darker: a one-pole low-pass over the burst
        let bright = 0.15 + 0.85 * v;
        let mut line = Vec::with_capacity(n);
        let mut lp = 0.0f32;
        for _ in 0..n {
            let x = self.noise();
            lp += bright * (x - lp);
            line.push(lp);
        }
        let mean = line.iter().sum::<f32>() / n as f32;
        // pluck position about 1/5 along the string: a comb on the burst
        let p = (n / 5).max(1);
        let burst: Vec<f32> = (0..n)
            .map(|i| (line[i] - mean) - 0.5 * (line[(i + n - p) % n] - mean))
            .collect();
        let amp = 0.6 * v * v.sqrt();
        let line = burst.into_iter().map(|x| x * amp).collect();
        // low strings ring longer per pass of a longer line: about 4 s to -60 dB at any pitch
        let passes = 4.0 * hz;
        let decay = 10f32.powf(-3.0 / passes);
        let voice = Voice {
            note,
            line,
            pos: 0,
            decay: decay.min(0.9995),
            held: true,
            env: 1.0,
            age: self.clock,
            delay: (delay_ms.max(0.0) * RATE / 1000.0) as u32,
        };
        // the same string plucked again, else a free voice, else the oldest
        let slot = self
            .voices
            .iter()
            .position(|x| x.note == note)
            .or_else(|| (self.voices.len() < VOICES).then_some(self.voices.len()))
            .unwrap_or_else(|| {
                (0..self.voices.len())
                    .min_by_key(|&i| self.voices[i].age)
                    .unwrap_or(0)
            });
        if slot == self.voices.len() {
            self.voices.push(voice);
        } else {
            self.voices[slot] = voice;
        }
    }

    pub fn note_off(&mut self, note: u8) {
        for v in self.voices.iter_mut().filter(|v| v.note == note) {
            v.held = false;
        }
    }

    pub fn set_sustain(&mut self, on: bool) {
        self.sustain = on;
    }

    pub fn all_off(&mut self) {
        self.voices.clear();
    }

    pub fn voices(&self) -> usize {
        self.voices.len()
    }

    // TRLC-LINKS: REQ-SIM-051
    /// A decoded file (mono, 48 kHz) played from now.
    pub fn set_file(&mut self, samples: Vec<f32>) {
        self.file = Some((samples, 0));
    }

    // TRLC-LINKS: REQ-SIM-051
    pub fn stop_file(&mut self) {
        self.file = None;
    }

    // TRLC-LINKS: REQ-SIM-051
    pub fn file_state(&self) -> Option<(usize, usize)> {
        self.file.as_ref().map(|(s, p)| (*p, s.len()))
    }

    // TRLC-LINKS: REQ-SIM-053
    /// Microphone samples (48 kHz mono) as they arrive in wall time; at most 0.5 s are kept.
    pub fn push_mic(&mut self, s: &[f32]) {
        if !self.mic_on {
            return;
        }
        self.mic.extend(s.iter().copied());
        while self.mic.len() > 24_000 {
            self.mic.pop_front();
        }
    }

    // TRLC-LINKS: REQ-SIM-051, REQ-SIM-053
    /// The next 48 kHz output sample: the plucked strings, the file and the microphone.
    pub fn sample(&mut self) -> f32 {
        self.clock += 1;
        let mut out = 0.0f32;
        let sustain = self.sustain;
        for v in self.voices.iter_mut() {
            out = v.step(sustain).map_or(out, |x| out + x);
        }
        // drop voices that have died away (checked every 1024 samples)
        if self.clock.is_multiple_of(1024) {
            self.voices
                .retain(|v| v.delay > 0 || (v.env > 1e-4 && v.line.iter().any(|x| x.abs() > 1e-5)));
        }
        out = self.file_sample().map_or(out, |x| out + x);
        if self.mic_on {
            out += self.mic.pop_front().unwrap_or(0.0);
        }
        (out * self.gain).clamp(-1.0, 1.0)
    }

    // TRLC-LINKS: REQ-SIM-051
    /// The file's next sample (None past its end); at the end the file loops or is dropped.
    fn file_sample(&mut self) -> Option<f32> {
        let (s, p) = self.file.as_mut()?;
        let x = (*p < s.len()).then(|| s[*p]);
        *p += x.is_some() as usize;
        if *p >= s.len() && self.file_loop && !s.is_empty() {
            *p = 0;
        } else if *p >= s.len() {
            self.file = None;
        }
        x
    }
}

// TRLC-LINKS: REQ-SIM-051
/// Interleaved samples (`channels` per frame, at `rate`) as one 48 kHz channel: channels
/// averaged, nearest-sample rate conversion (like the simulator's file sources).
pub fn mono_48k(rate: u32, channels: u16, samples: &[f32]) -> Vec<f32> {
    let ch = channels.max(1) as usize;
    let frames = samples.len() / ch;
    if frames == 0 || rate == 0 {
        return Vec::new();
    }
    let out = (frames as u64 * 48_000 / rate as u64) as usize;
    (0..out)
        .map(|i| {
            let f = ((i as u64 * rate as u64) / 48_000) as usize;
            let f = f.min(frames - 1);
            samples[f * ch..f * ch + ch].iter().sum::<f32>() / ch as f32
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Fundamental by autocorrelation (lag of the strongest peak for 60-500 Hz).
    fn hz(x: &[f32]) -> f32 {
        let ac = |lag: usize| -> f32 { x.iter().zip(&x[lag..]).map(|(a, b)| a * b).sum() };
        let lag = (96..800).max_by(|&a, &b| ac(a).total_cmp(&ac(b))).unwrap();
        RATE / lag as f32
    }

    #[test]
    fn pluck_has_its_pitch_and_dies_after_release() {
        let mut g = Guitar::default();
        g.note_on(45, 100, 0.0); // A2, 110 Hz
        let _: Vec<f32> = (0..4800).map(|_| g.sample()).collect();
        let x: Vec<f32> = (0..48_000).map(|_| g.sample()).collect();
        let f = hz(&x);
        assert!((f - 110.0).abs() < 4.0, "{f} Hz");
        let peak = x.iter().fold(0f32, |m, v| m.max(v.abs()));
        assert!(peak > 0.02 && peak <= 1.0, "peak {peak}");
        g.note_off(45);
        let _: Vec<f32> = (0..48_000).map(|_| g.sample()).collect();
        assert_eq!(g.voices(), 0);
    }

    #[test]
    fn sustain_holds_and_chords_are_polyphonic() {
        let mut g = Guitar::default();
        g.set_sustain(true);
        for (k, n) in [40u8, 47, 52, 56, 59, 64].iter().enumerate() {
            g.note_on(*n, 90, k as f32 * 15.0);
        }
        for n in [40u8, 47, 52, 56, 59, 64] {
            g.note_off(n);
        }
        let _: Vec<f32> = (0..24_000).map(|_| g.sample()).collect();
        assert_eq!(g.voices(), 6);
        g.set_sustain(false);
        let _: Vec<f32> = (0..48_000).map(|_| g.sample()).collect();
        assert_eq!(g.voices(), 0);
    }

    // TRLC-LINKS: REQ-SIM-051
    #[test]
    fn files_are_mixed_mono_at_48k() {
        let m = mono_48k(24_000, 2, &[0.2, 0.4, -0.2, -0.4]);
        assert_eq!(m.len(), 4);
        assert!((m[0] - 0.3).abs() < 1e-6 && (m[2] + 0.3).abs() < 1e-6);
        let mut g = Guitar::default();
        g.set_file(m);
        let x: Vec<f32> = (0..5).map(|_| g.sample()).collect();
        assert!((x[1] - 0.3).abs() < 1e-6 && x[4] == 0.0);
        assert!(g.file_state().is_none());
    }
}
