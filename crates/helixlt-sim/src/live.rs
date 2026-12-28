// ENGMODEL-OWNER-UNIT: FU-CLI
//! Live audio (feature `live-audio`, REQ-SIM-053) through the host's default audio devices
//! (cpal: ALSA, which PipeWire and JACK also serve). Samples are exchanged with the DAI taps of
//! the board: `--live-out` plays two slots of what a DSP transmits on a DAI pin, `--live-in`
//! feeds the default input into two slots of a DAI pin the DSP reads.
//!
//! The simulation runs on its own time: when it is slower than real time the output underruns
//! (silence is inserted) and the input queue is trimmed to keep latency bounded.

use board::audio::{DaiTap, Source};
use board::helix::HelixBoard;
use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

type Ring = Arc<Mutex<VecDeque<f32>>>;

pub struct LiveOut {
    port: u32,
    slots: (usize, usize),
    next: usize,
    ring: Ring,
    _stream: cpal::Stream,
}

pub struct LiveIn {
    port: u32,
    slots: (usize, usize),
    ring: Ring,
    _stream: cpal::Stream,
}

// TRLC-LINKS: REQ-SIM-053
fn config(dev: &cpal::Device, input: bool) -> Result<cpal::StreamConfig, String> {
    let mut cfg: cpal::StreamConfig = if input {
        dev.default_input_config()
            .map_err(|e| e.to_string())?
            .into()
    } else {
        dev.default_output_config()
            .map_err(|e| e.to_string())?
            .into()
    };
    cfg.channels = 2;
    cfg.sample_rate = cpal::SampleRate(48_000);
    Ok(cfg)
}

impl LiveOut {
    // TRLC-LINKS: REQ-SIM-053
    pub fn open(dsp: u8, pin: u8, slots: (usize, usize)) -> Result<Self, String> {
        let dev = cpal::default_host()
            .default_output_device()
            .ok_or("no audio output device")?;
        let ring: Ring = Arc::new(Mutex::new(VecDeque::new()));
        let r = ring.clone();
        let stream = dev
            .build_output_stream(
                &config(&dev, false)?,
                move |data: &mut [f32], _| {
                    let mut q = r.lock().unwrap();
                    for x in data.iter_mut() {
                        *x = q.pop_front().unwrap_or(0.0);
                    }
                },
                |e| eprintln!("live-out: {e}"),
                None,
            )
            .map_err(|e| e.to_string())?;
        stream.play().map_err(|e| e.to_string())?;
        Ok(LiveOut {
            port: DaiTap::port(dsp, pin).index,
            slots,
            next: 0,
            ring,
            _stream: stream,
        })
    }

    // TRLC-LINKS: REQ-SIM-053
    /// Move newly recorded frames of the pin to the output.
    pub fn pump(&mut self, hb: &HelixBoard) {
        let Some(tap) = hb.board.get::<DaiTap>(hb.ids.daitap) else {
            return;
        };
        let Some((_, n, v)) = tap.tx.get(&self.port) else {
            return;
        };
        let n = (*n).max(1);
        let mut q = self.ring.lock().unwrap();
        while self.next + n <= v.len() {
            let f = &v[self.next..self.next + n];
            q.push_back(f.get(self.slots.0).copied().unwrap_or(0.0));
            q.push_back(f.get(self.slots.1).copied().unwrap_or(0.0));
            self.next += n;
        }
        // keep at most ~0.5 s queued
        while q.len() > 48_000 {
            q.pop_front();
        }
    }
}

impl LiveIn {
    // TRLC-LINKS: REQ-SIM-053
    pub fn open(dsp: u8, pin: u8, slots: (usize, usize)) -> Result<Self, String> {
        let dev = cpal::default_host()
            .default_input_device()
            .ok_or("no audio input device")?;
        let ring: Ring = Arc::new(Mutex::new(VecDeque::new()));
        let r = ring.clone();
        let stream = dev
            .build_input_stream(
                &config(&dev, true)?,
                move |data: &[f32], _| {
                    let mut q = r.lock().unwrap();
                    q.extend(data.iter().copied());
                    while q.len() > 96_000 {
                        q.pop_front();
                    }
                },
                |e| eprintln!("live-in: {e}"),
                None,
            )
            .map_err(|e| e.to_string())?;
        stream.play().map_err(|e| e.to_string())?;
        Ok(LiveIn {
            port: DaiTap::port(dsp, pin).index,
            slots,
            ring,
            _stream: stream,
        })
    }

    // TRLC-LINKS: REQ-SIM-053
    /// Hand captured samples to the tap's live sources of the two slots.
    pub fn pump(&mut self, hb: &mut HelixBoard) {
        let id = hb.ids.daitap;
        let Some(tap) = hb.board.get_mut::<DaiTap>(id) else {
            return;
        };
        let mut q = self.ring.lock().unwrap();
        for (k, slot) in [self.slots.0, self.slots.1].into_iter().enumerate() {
            let e = tap
                .sources
                .entry((self.port, slot))
                .or_insert(Source::Live(VecDeque::new()));
            feed_live(e, q.iter().skip(k).step_by(2).copied());
        }
        q.clear();
    }
}

// TRLC-LINKS: REQ-SIM-053
/// Append captured samples to a live source, keeping at most one second (48000 samples).
fn feed_live(src: &mut Source, samples: impl Iterator<Item = f32>) {
    if let Source::Live(lq) = src {
        lq.extend(samples);
        let excess = lq.len().saturating_sub(48_000);
        lq.drain(..excess);
    }
}
