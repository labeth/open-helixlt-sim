// ENGMODEL-OWNER-UNIT: FU-BOARD
//! Audio converters and audio files.
//!
//! The converter parts of the Helix LT are unknown (open-helixlt spec 05 §1: part, control bus
//! and init tables UNVERIFIED). The board therefore uses a generic converter: a TDM/I2S serial
//! audio device with a configurable number of slots, slot width, sample width, per-channel gain
//! and a map from slots to jacks. It exchanges one frame per frame sync with the DSP serial port
//! (sim-core `AudioFrame`, left-aligned slots, REQ-SIM-050). A [`ControlLog`] stands at every
//! address a DSP may use on its TWI or SPI to program a codec and records exactly what is sent.
//!
//! WAV files: RIFF/WAVE PCM 16/24/32-bit and IEEE float 32-bit (Microsoft "Multimedia
//! Programming Interface and Data Specifications 1.0", WAVE chapter).

use crate::cosim::{CallIn, Chip, Io, Port, PortKind, Request, Response, Signal, SignalIn};
use sim_core::signal::{AudioFrame, I2cEvent, SpiMode};
use sim_core::Ps;
use std::io::{self, Read, Write};
use std::path::Path;

/// Samples as f32 in [-1, 1), interleaved by channel.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Pcm {
    pub rate: u32,
    pub channels: u16,
    pub samples: Vec<f32>,
}

impl Pcm {
    // TRLC-LINKS: REQ-SIM-050
    pub fn frames(&self) -> usize {
        self.samples.len() / self.channels.max(1) as usize
    }
    // TRLC-LINKS: REQ-SIM-050
    pub fn get(&self, frame: usize, ch: usize) -> f32 {
        let c = self.channels as usize;
        if ch >= c {
            return 0.0;
        }
        self.samples.get(frame * c + ch).copied().unwrap_or(0.0)
    }
}

// TRLC-LINKS: REQ-SIM-051
pub fn read_wav(path: &Path) -> io::Result<Pcm> {
    let mut b = Vec::new();
    std::fs::File::open(path)?.read_to_end(&mut b)?;
    parse_wav(&b).map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))
}

// TRLC-LINKS: REQ-SIM-051
pub fn parse_wav(b: &[u8]) -> Result<Pcm, String> {
    if b.len() < 12 || &b[0..4] != b"RIFF" || &b[8..12] != b"WAVE" {
        return Err("not a RIFF/WAVE file".into());
    }
    let mut o = 12;
    let mut fmt: Option<WavFormat> = None;
    while o + 8 <= b.len() {
        let id = &b[o..o + 4];
        let len = u32::from_le_bytes(b[o + 4..o + 8].try_into().unwrap()) as usize;
        let body = &b[o + 8..(o + 8 + len).min(b.len())];
        match id {
            // a "fmt " chunk shorter than 16 bytes is skipped
            b"fmt " => fmt = wav_format(body).or(fmt),
            b"data" => return wav_data(fmt, body),
            _ => {}
        }
        o += 8 + len + (len & 1);
    }
    Err("no data chunk".into())
}

/// WAV "fmt " fields: (format tag, channels, rate, bits per sample).
type WavFormat = (u16, u16, u32, u16);

// TRLC-LINKS: REQ-SIM-051
/// The fields of a "fmt " chunk body of at least 16 bytes; for WAVE_FORMAT_EXTENSIBLE the tag is
/// the first word of the sub-format GUID.
fn wav_format(body: &[u8]) -> Option<WavFormat> {
    if body.len() < 16 {
        return None;
    }
    let mut tag = u16::from_le_bytes([body[0], body[1]]);
    let ch = u16::from_le_bytes([body[2], body[3]]);
    let rate = u32::from_le_bytes(body[4..8].try_into().unwrap());
    let bits = u16::from_le_bytes([body[14], body[15]]);
    if tag == 0xFFFE && body.len() >= 26 {
        // WAVE_FORMAT_EXTENSIBLE: the sub-format GUID starts with the format tag
        tag = u16::from_le_bytes([body[24], body[25]]);
    }
    Some((tag, ch, rate, bits))
}

// TRLC-LINKS: REQ-SIM-051
/// The samples of the "data" chunk in the format found before it.
fn wav_data(fmt: Option<WavFormat>, body: &[u8]) -> Result<Pcm, String> {
    let (tag, ch, rate, bits) = fmt.ok_or("data before fmt")?;
    let bytes = (bits as usize).div_ceil(8);
    let samples = body
        .chunks_exact(bytes)
        .map(|s| wav_sample((tag, bits), s))
        .collect();
    if !matches!((tag, bits), (1, 16) | (1, 24) | (1, 32) | (3, 32)) {
        return Err(format!("unsupported WAV format tag {tag} bits {bits}"));
    }
    Ok(Pcm {
        rate,
        channels: ch,
        samples,
    })
}

// TRLC-LINKS: REQ-SIM-051
/// One sample as f32 in [-1, 1): PCM 16/24/32-bit or IEEE float 32-bit; 0 for other formats.
fn wav_sample((tag, bits): (u16, u16), s: &[u8]) -> f32 {
    match (tag, bits) {
        (1, 16) => i16::from_le_bytes([s[0], s[1]]) as f32 / 32768.0,
        (1, 24) => (i32::from_le_bytes([0, s[0], s[1], s[2]]) >> 8) as f32 / 8_388_608.0,
        (1, 32) => i32::from_le_bytes(s.try_into().unwrap()) as f32 / 2_147_483_648.0,
        (3, 32) => f32::from_le_bytes(s.try_into().unwrap()),
        _ => 0.0,
    }
}

// TRLC-LINKS: REQ-SIM-052
/// Write 24-bit PCM (the converter word length the USB side uses, spec 05 §1).
pub fn write_wav(path: &Path, pcm: &Pcm) -> io::Result<()> {
    let mut f = io::BufWriter::new(std::fs::File::create(path)?);
    f.write_all(&wav_bytes(pcm))?;
    f.flush()
}

// TRLC-LINKS: REQ-SIM-052
pub fn wav_bytes(pcm: &Pcm) -> Vec<u8> {
    let data_len = pcm.samples.len() * 3;
    let mut v = Vec::with_capacity(44 + data_len);
    v.extend_from_slice(b"RIFF");
    v.extend_from_slice(&((36 + data_len) as u32).to_le_bytes());
    v.extend_from_slice(b"WAVEfmt ");
    v.extend_from_slice(&16u32.to_le_bytes());
    v.extend_from_slice(&1u16.to_le_bytes());
    v.extend_from_slice(&pcm.channels.to_le_bytes());
    v.extend_from_slice(&pcm.rate.to_le_bytes());
    v.extend_from_slice(&(pcm.rate * pcm.channels as u32 * 3).to_le_bytes());
    v.extend_from_slice(&(pcm.channels * 3).to_le_bytes());
    v.extend_from_slice(&24u16.to_le_bytes());
    v.extend_from_slice(b"data");
    v.extend_from_slice(&(data_len as u32).to_le_bytes());
    for &s in &pcm.samples {
        let i = (s.clamp(-1.0, 1.0) * 8_388_607.0).round() as i32;
        v.extend_from_slice(&i.to_le_bytes()[..3]);
    }
    v
}

/// The sample at `rate` nearest to time `t`. Frame starts are rounded down to whole picoseconds, so
/// the sample before `t` would often be the one of the previous frame.
// TRLC-LINKS: REQ-SIM-051
fn nearest_sample(t: Ps, rate: u32) -> u128 {
    let second = sim_core::PS_PER_S as u128;
    (t as u128 * rate as u128 + second / 2) / second
}

/// What feeds one ADC channel.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Source {
    Silence,
    /// A channel of a file, resampled by nearest sample to the converter rate.
    File {
        pcm: std::sync::Arc<Pcm>,
        channel: usize,
    },
    /// A sine of the given frequency and amplitude (test tone).
    Sine {
        hz: f32,
        amp: f32,
    },
    /// Samples pushed from outside (live audio), consumed one per frame; underrun = 0.
    Live(std::collections::VecDeque<f32>),
}

impl Source {
    // TRLC-LINKS: REQ-SIM-051
    fn sample(&mut self, t: Ps, rate: u32) -> f32 {
        match self {
            Source::Silence => 0.0,
            Source::File { pcm, channel } => {
                pcm.get(nearest_sample(t, pcm.rate) as usize, *channel)
            }
            Source::Sine { hz, amp } => {
                let n = nearest_sample(t, rate) as f64;
                (*amp as f64 * (2.0 * std::f64::consts::PI * *hz as f64 * n / rate as f64).sin())
                    as f32
            }
            Source::Live(q) => q.pop_front().unwrap_or(0.0),
        }
    }
}

/// Configuration of a generic converter (all fields are board choices, spec 05 UNVERIFIED).
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ConverterConfig {
    pub name: String,
    /// Slots per frame (2 = I2S stereo, 8 = TDM8 ...).
    pub slots: usize,
    pub slot_bits: u8,
    /// Significant bits per sample, left-aligned in the slot (24 typical).
    pub sample_bits: u8,
    /// Sample rate (spec 05 §1: 48 kHz, UNVERIFIED).
    pub rate: u32,
    /// Gain per channel in dB (analog gain before an ADC, after a DAC).
    pub gain_db: Vec<f32>,
    /// Names of the jacks on each slot (for WAV file names), e.g. "guitar".
    pub jacks: Vec<String>,
}

impl ConverterConfig {
    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-050
    pub fn tdm(name: &str, slots: usize) -> Self {
        ConverterConfig {
            name: name.into(),
            slots,
            slot_bits: 32,
            sample_bits: 24,
            rate: 48_000,
            gain_db: vec![0.0; slots],
            jacks: (0..slots).map(|i| format!("{name}{i}")).collect(),
        }
    }
    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-050
    fn gain(&self, ch: usize) -> f32 {
        10f32.powf(self.gain_db.get(ch).copied().unwrap_or(0.0) / 20.0)
    }
}

// TRLC-LINKS: REQ-SIM-050
/// Quantise to a left-aligned two's-complement slot word.
pub fn to_slot(x: f32, sample_bits: u8, slot_bits: u8) -> u32 {
    let full = ((1i64 << (sample_bits - 1)) - 1) as f32;
    let v = (x.clamp(-1.0, 1.0) * full).round() as i64;
    let w = (v as u64) & ((1u64 << sample_bits) - 1);
    let s = w << (slot_bits - sample_bits);
    (s & ((1u64 << slot_bits) - 1).min(u32::MAX as u64)) as u32
}

// TRLC-LINKS: REQ-SIM-050
/// Slot word back to a sample in [-1, 1); bits below `sample_bits` are ignored.
pub fn from_slot(w: u32, sample_bits: u8, slot_bits: u8) -> f32 {
    let v = ((w as u64) << (64 - slot_bits as u32)) as i64 >> (64 - sample_bits as u32);
    v as f32 / (1i64 << (sample_bits - 1)) as f32
}

/// A generic ADC + DAC on one serial audio link. As a [`Chip`] it answers
/// [`Request::AudioFrame`] (the DSP sends its transmit slots = DAC input and receives the ADC
/// slots) and also accepts [`Signal::Audio`] frames (DAC only).
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Converter {
    pub cfg: ConverterConfig,
    now: Ps,
    pub inputs: Vec<Source>,
    /// DAC output per channel (f32 samples, one per frame received).
    pub outputs: Vec<Vec<f32>>,
    pub frames: u64,
    /// Frames whose slot count or width differs from the configuration.
    pub format_errors: u64,
    pub record_outputs: bool,
}

impl Converter {
    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-050
    pub fn new(cfg: ConverterConfig) -> Self {
        let n = cfg.slots;
        Converter {
            cfg,
            now: 0,
            inputs: vec![Source::Silence; n],
            outputs: vec![Vec::new(); n],
            frames: 0,
            format_errors: 0,
            record_outputs: true,
        }
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-050
    fn adc_frame(&mut self, at: Ps) -> AudioFrame {
        let (sb, wb) = (self.cfg.sample_bits, self.cfg.slot_bits);
        let mut slots = Vec::with_capacity(self.cfg.slots);
        for ch in 0..self.cfg.slots {
            let g = self.cfg.gain(ch);
            let x = self.inputs[ch].sample(at, self.cfg.rate) * g;
            slots.push(to_slot(x, sb, wb));
        }
        AudioFrame {
            at,
            slots,
            slot_bits: wb,
        }
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-050
    fn dac_frame(&mut self, f: &AudioFrame) {
        self.frames += 1;
        if f.slots.len() != self.cfg.slots || f.slot_bits != self.cfg.slot_bits {
            self.format_errors += 1;
        }
        if !self.record_outputs {
            return;
        }
        for ch in 0..self.cfg.slots {
            let w = f.slots.get(ch).copied().unwrap_or(0);
            let x = from_slot(
                w,
                self.cfg.sample_bits,
                f.slot_bits.max(self.cfg.sample_bits),
            ) * self.cfg.gain(ch);
            self.outputs[ch].push(x);
        }
    }

    // TRLC-LINKS: REQ-SIM-052
    /// The DAC output of channel `ch` so far.
    pub fn output_pcm(&self, chans: &[usize]) -> Pcm {
        let n = chans
            .iter()
            .map(|&c| self.outputs[c].len())
            .max()
            .unwrap_or(0);
        let mut samples = Vec::with_capacity(n * chans.len());
        for i in 0..n {
            for &c in chans {
                samples.push(self.outputs[c].get(i).copied().unwrap_or(0.0));
            }
        }
        Pcm {
            rate: self.cfg.rate,
            channels: chans.len() as u16,
            samples,
        }
    }
}

impl Chip for Converter {
    // TRLC-LINKS: REQ-SIM-021
    fn name(&self) -> &str {
        &self.cfg.name
    }
    // TRLC-LINKS: REQ-SIM-021
    fn now(&self) -> Ps {
        self.now
    }
    // TRLC-LINKS: REQ-SIM-021
    fn run(&mut self, until: Ps, _io: &mut Io<'_>) {
        // The converter is a slave of the DSP's clocks: it only acts per frame.
        self.now = until;
    }
    // TRLC-LINKS: REQ-SIM-021
    fn next_event(&self) -> Option<Ps> {
        None
    }
    // TRLC-LINKS: REQ-SIM-021
    fn time_only(&self) -> bool {
        true
    }
    // TRLC-LINKS: REQ-SIM-013, REQ-SIM-050
    fn input(&mut self, SignalIn { sig, .. }: SignalIn<'_>, _io: &mut Io<'_>) {
        if let Signal::Audio(f) = sig {
            self.dac_frame(f);
        }
    }
    // TRLC-LINKS: REQ-SIM-021
    fn port_by_name(&self, name: &str) -> Option<Port> {
        (name == "TDM").then_some(Port::new(PortKind::Audio, 0))
    }
    // TRLC-LINKS: REQ-SIM-013, REQ-SIM-050
    fn call(&mut self, CallIn { at, port, req }: CallIn<'_>, _io: &mut Io<'_>) -> Response {
        match (port.kind, req) {
            (PortKind::Audio, Request::AudioFrame(tx)) => {
                self.dac_frame(tx);
                Response::Audio(self.adc_frame(at))
            }
            _ => Response::None,
        }
    }
    crate::impl_chip_any!();
    crate::impl_chip_save!();
}

/// One transaction a DSP sent to a codec control port.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum ControlEvent {
    I2c {
        at: Ps,
        ev: I2cEvent,
    },
    SpiSelect {
        at: Ps,
        selected: bool,
    },
    Spi {
        at: Ps,
        mosi: u32,
        bits: u8,
        mode: SpiMode,
    },
}

/// Records every codec control access (spec 05 §1: whatever the DSP code programs is logged,
/// since the parts are unknown). On I2C it acknowledges its address and every byte, and reads
/// return 0; on SPI it returns 0.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ControlLog {
    pub events: Vec<ControlEvent>,
    /// 7-bit addresses to acknowledge; empty = acknowledge every address.
    pub i2c_addrs: Vec<u8>,
    selected: bool,
}

impl ControlLog {
    // TRLC-LINKS: REQ-SIM-018
    /// I2C writes as (address, bytes) per START..STOP, the form a human reads.
    pub fn i2c_writes(&self) -> Vec<(u8, Vec<u8>)> {
        let mut out = Vec::new();
        let mut cur: Option<(u8, Vec<u8>)> = None;
        for e in &self.events {
            if let ControlEvent::I2c { ev, .. } = e {
                i2c_write_event(&mut out, &mut cur, *ev);
            }
        }
        out.extend(cur);
        out
    }
}

// TRLC-LINKS: REQ-SIM-018
/// One I2C event for [`ControlLog::i2c_writes`]: a START or STOP ends the write in progress, a
/// START for a write begins one, written bytes are added to it.
fn i2c_write_event(out: &mut Vec<(u8, Vec<u8>)>, cur: &mut Option<(u8, Vec<u8>)>, ev: I2cEvent) {
    match ev {
        I2cEvent::Start { addr7, read } => {
            out.extend(cur.take());
            *cur = (!read).then(|| (addr7, vec![]));
        }
        I2cEvent::Write(b) => {
            if let Some(c) = cur.as_mut() {
                c.1.push(b);
            }
        }
        I2cEvent::Stop => out.extend(cur.take()),
        I2cEvent::Read { .. } => {}
    }
}

impl sim_core::signal::I2cTarget for ControlLog {
    // TRLC-LINKS: REQ-SIM-018
    fn event(&mut self, at: Ps, ev: I2cEvent, out: &mut u8) -> bool {
        self.events.push(ControlEvent::I2c { at, ev });
        match ev {
            I2cEvent::Start { addr7, .. } => {
                self.selected = self.i2c_addrs.is_empty() || self.i2c_addrs.contains(&addr7);
                self.selected
            }
            I2cEvent::Write(_) => self.selected,
            I2cEvent::Read { .. } => {
                *out = 0;
                self.selected
            }
            I2cEvent::Stop => {
                self.selected = false;
                true
            }
        }
    }
}

impl sim_core::signal::SpiPeer for ControlLog {
    // TRLC-LINKS: REQ-SIM-018
    fn select(&mut self, at: Ps, selected: bool) {
        self.events.push(ControlEvent::SpiSelect { at, selected });
    }
    // TRLC-LINKS: REQ-SIM-018
    fn exchange(&mut self, w: sim_core::signal::SpiWord) -> u32 {
        let sim_core::signal::SpiWord {
            at,
            mosi,
            bits,
            mode,
        } = w;
        self.events.push(ControlEvent::Spi {
            at,
            mosi,
            bits,
            mode,
        });
        0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::signal::I2cTarget;

    // TRLC-LINKS: REQ-SIM-050
    #[test]
    fn slot_round_trip() {
        for x in [0.0f32, 0.5, -0.5, 0.999, -1.0] {
            let w = to_slot(x, 24, 32);
            assert_eq!(w & 0xFF, 0);
            assert!((from_slot(w, 24, 32) - x).abs() < 1e-6, "{x}");
        }
        assert_eq!(to_slot(-1.0, 24, 32), 0x8000_0100);
        assert_eq!(to_slot(0.0, 16, 16), 0);
    }

    // TRLC-LINKS: REQ-SIM-051, REQ-SIM-052
    #[test]
    fn wav_round_trip() {
        let pcm = Pcm {
            rate: 48_000,
            channels: 2,
            samples: vec![0.0, 0.5, -0.25, 0.125],
        };
        let b = wav_bytes(&pcm);
        let p = parse_wav(&b).unwrap();
        assert_eq!(p.rate, 48_000);
        assert_eq!(p.channels, 2);
        for (a, b) in p.samples.iter().zip(&pcm.samples) {
            assert!((a - b).abs() < 1e-6);
        }
    }

    /// Start of frame `n` at 48 kHz, rounded down to whole picoseconds as the clocks do.
    fn frame_start(n: usize) -> Ps {
        (n as u128 * sim_core::PS_PER_S as u128 / 48_000) as Ps
    }

    // TRLC-LINKS: REQ-SIM-051
    #[test]
    fn a_file_gives_each_sample_once() {
        let samples: Vec<f32> = (0..4800).map(|n| n as f32 / 4800.0).collect();
        let pcm = Pcm {
            rate: 48_000,
            channels: 1,
            samples: samples.clone(),
        };
        let mut source = Source::File {
            pcm: std::sync::Arc::new(pcm),
            channel: 0,
        };
        let heard: Vec<f32> = (0..4800)
            .map(|n| source.sample(frame_start(n), 48_000))
            .collect();
        assert_eq!(heard, samples);
    }

    // TRLC-LINKS: REQ-SIM-051
    #[test]
    fn a_test_tone_advances_by_one_frame() {
        let mut source = Source::Sine {
            hz: 1000.0,
            amp: 0.5,
        };
        for n in 0..4800 {
            let phase = 2.0 * std::f64::consts::PI * 1000.0 * n as f64 / 48_000.0;
            let want = (0.5 * phase.sin()) as f32;
            let got = source.sample(frame_start(n), 48_000);
            assert!((got - want).abs() < 1e-6, "frame {n}: {got} for {want}");
        }
    }

    // TRLC-LINKS: REQ-SIM-050
    #[test]
    fn converter_exchange_with_gain() {
        let mut cfg = ConverterConfig::tdm("adc", 2);
        cfg.gain_db = vec![0.0, -6.0206];
        let mut c = Converter::new(cfg);
        c.inputs[0] = Source::Sine {
            hz: 1000.0,
            amp: 0.5,
        };
        c.inputs[1] = Source::Sine {
            hz: 1000.0,
            amp: 0.5,
        };
        // at sample 12 of a 1 kHz sine at 48 kHz the phase is 90 degrees
        let t = 12 * sim_core::PS_PER_S / 48_000;
        let f = c.adc_frame(t);
        assert!((from_slot(f.slots[0], 24, 32) - 0.5).abs() < 1e-4);
        assert!((from_slot(f.slots[1], 24, 32) - 0.25).abs() < 1e-4);
        c.dac_frame(&AudioFrame {
            at: t,
            slots: vec![to_slot(0.5, 24, 32), 0],
            slot_bits: 32,
        });
        assert!((c.outputs[0][0] - 0.5).abs() < 1e-6);
        assert_eq!(c.format_errors, 0);
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-050
    #[test]
    fn control_log_groups_writes() {
        let mut l = ControlLog::default();
        let mut o = 0;
        assert!(l.event(
            1,
            I2cEvent::Start {
                addr7: 0x48,
                read: false
            },
            &mut o
        ));
        l.event(2, I2cEvent::Write(0x01), &mut o);
        l.event(3, I2cEvent::Write(0x80), &mut o);
        l.event(4, I2cEvent::Stop, &mut o);
        assert_eq!(l.i2c_writes(), vec![(0x48, vec![0x01, 0x80])]);
    }
}

/// A tap on every DAI data pin of the DSPs: since which converter sits on which pin is not in
/// the specs (spec 05 §1), frames a DSP transmits on a pin are recorded per pin, and a pin the
/// DSP reads is fed from a per-pin source (silence by default). Port index = DSP number × 32 +
/// DAI pin.
#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct DaiTap {
    now: Ps,
    /// Recorded transmit frames per port: (slot bits, samples per slot interleaved).
    pub tx: std::collections::BTreeMap<u32, (u8, usize, Vec<f32>)>,
    /// When the frames of `tx` were transmitted, per port (see [`DaiTap::pieces`]).
    pub(crate) times: std::collections::BTreeMap<u32, Vec<Piece>>,
    /// Sources per (port, slot).
    pub sources: std::collections::BTreeMap<(u32, usize), Source>,
    pub rx_frames: std::collections::BTreeMap<u32, u64>,
    /// Sample bits used to interpret slots (24 left-aligned by default).
    pub sample_bits: u8,
    /// The host I2S0 link on DSP DAI pins (spec 05 §3).
    pub i2s0: I2s0Link,
    /// S/PDIF connections between DSP DAI pins (board option, UNVERIFIED wiring).
    pub spdif: Vec<SpdifLink>,
}

/// Recorded frames that followed each other without a pause: the start of the first and of the last one, and
/// how many they are. A DSP in reset transmits nothing, so its recording can end early or have pauses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Piece {
    pub first: Ps,
    pub last: Ps,
    pub frames: usize,
}

/// The longest time between two frames of one piece: two frame periods at 48 kHz.
const NO_PAUSE: Ps = 2 * sim_core::PS_PER_S / 48_000;

// TRLC-LINKS: REQ-SIM-052
/// Enter a frame that started at `at`: into the last piece, or a new one after a pause.
fn enter(pieces: &mut Vec<Piece>, at: Ps) {
    match pieces.last_mut() {
        Some(p) if at.saturating_sub(p.last) <= NO_PAUSE => {
            p.last = at;
            p.frames += 1;
        }
        _ => pieces.push(Piece {
            first: at,
            last: at,
            frames: 1,
        }),
    }
}

/// A DIT output pin of one DSP wired to a DIR input pin of the other: the frames the source
/// transmits (two 32-bit slots with the adsp2146x S/PDIF frame layout) are what the receiver
/// reads, the frame nearest at or before the time it asks.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct SpdifLink {
    /// Tap port index (DSP number x 32 + DAI pin) of the source and the destination.
    pub src: u32,
    pub dst: u32,
    pub recent: std::collections::VecDeque<AudioFrame>,
    pub sent: u64,
    pub read: u64,
}

/// Port of the tap's end of the host I2S0 net.
pub const I2S0_PORT: Port = Port::new(PortKind::Audio, 1000);

/// Host I2S0 <-> DSP serial port (spec 05 §3): the DSP is the clock master. Every frame it
/// transmits on `tx_pin` (8 x 32-bit slots per 48 kHz period, spec 05 §3.3) goes to the host as
/// word pairs (one per word-select period), each at its own time; the host answers every pair
/// with its transmit pair (lock step), and the collected answer frame is what the DSP reads next
/// on `rx_pin`. The pairs reach the host one frame period after the frame ends (a fixed pipeline
/// latency of the bridge, so the host is never past a word when it arrives). Which DAI pins carry
/// the lines is not in the specs: the bridge is active only when both pins are given
/// (`BoardOptions::i2s0_pins`).
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct I2s0Link {
    pub dsp: u8,
    pub tx_pin: Option<u8>,
    pub rx_pin: Option<u8>,
    /// Host transmit frames waiting for the DSP.
    pub to_dsp: std::collections::VecDeque<AudioFrame>,
    pub frames: u64,
    /// Frames the DSP read on `rx_pin`, and how many of them found no host frame waiting.
    pub rx_reads: u64,
    pub rx_empty: u64,
    /// Words both ways when enabled: (time, true = DSP -> host, slots).
    pub trace: Option<Vec<(Ps, bool, Vec<u32>)>>,
    /// Start of the last DSP frame (for the frame period) and its slot count.
    pub(crate) last_start: Option<Ps>,
    pub(crate) slots: usize,
    /// Host answer words collected for the next DSP frame.
    pub(crate) answer: Vec<u32>,
}

impl SpdifLink {
    // TRLC-LINKS: REQ-SIM-050
    /// Keep a frame the source transmitted (the last 512).
    fn transmit(&mut self, f: &AudioFrame) {
        self.sent += 1;
        if self.recent.len() == 512 {
            self.recent.pop_front();
        }
        self.recent.push_back(f.clone());
    }
    // TRLC-LINKS: REQ-SIM-050
    /// The frame the receiver reads for request `f`: the newest one at or before its time (else
    /// the newest), sized to the request's slots.
    fn receive(&mut self, f: &AudioFrame) -> AudioFrame {
        self.read += 1;
        let fr = self
            .recent
            .iter()
            .rev()
            .find(|x| x.at <= f.at)
            .or(self.recent.back())
            .cloned();
        let mut slots = fr.map(|x| x.slots).unwrap_or_default();
        slots.resize(f.slots.len(), 0);
        AudioFrame {
            at: f.at,
            slots,
            slot_bits: f.slot_bits,
        }
    }
}

impl I2s0Link {
    // TRLC-LINKS: REQ-SIM-013, REQ-SIM-050
    /// True if tap port `index` is DAI pin `pin` of the bridge's DSP.
    fn carries(&self, index: u32, pin: Option<u8>) -> bool {
        let (d, p) = ((index / 32) as u8, (index % 32) as u8);
        d == self.dsp && pin == Some(p)
    }
    // TRLC-LINKS: REQ-SIM-013, REQ-SIM-050
    /// Record words in the trace when it is enabled (up to 4 Mi entries).
    fn trace_words(&mut self, (at, to_host): (Ps, bool), slots: &[u32]) {
        if let Some(t) = self.trace.as_mut().filter(|t| t.len() < 1 << 22) {
            t.push((at, to_host, slots.to_vec()));
        }
    }
    // TRLC-LINKS: REQ-SIM-013, REQ-SIM-050
    /// The host's answer pair for one word-select period: once a DSP frame's worth of words
    /// is collected it waits for the DSP (at most 64 frames).
    fn host_answer(&mut self, at: Ps, f: &AudioFrame) {
        self.answer.extend(&f.slots);
        let n = self.slots.max(2);
        if self.answer.len() < n {
            return;
        }
        let slots: Vec<u32> = self.answer.drain(..n).collect();
        self.trace_words((at, false), &slots);
        if self.to_dsp.len() < 64 {
            self.to_dsp.push_back(AudioFrame {
                at,
                slots,
                slot_bits: f.slot_bits,
            });
        }
    }
    // TRLC-LINKS: REQ-SIM-013, REQ-SIM-050
    /// Frame period from consecutive DSP frames (48 kHz until two have been seen).
    fn frame_period(&self, at: Ps) -> Ps {
        match self.last_start {
            Some(p) if at > p && at - p < sim_core::PS_PER_MS => at - p,
            _ => sim_core::PS_PER_S / 48_000,
        }
    }
    // TRLC-LINKS: REQ-SIM-013, REQ-SIM-050
    /// A DSP transmit frame: to the host as word pairs spread over one frame period, two
    /// periods after the frame starts.
    fn dsp_frame(&mut self, f: &AudioFrame, io: &mut Io<'_>) {
        self.frames += 1;
        let period = self.frame_period(f.at);
        self.last_start = Some(f.at);
        self.slots = f.slots.len();
        let pairs = f.slots.len().div_ceil(2).max(1);
        let deliver = f.at + 2 * period;
        self.trace_words((deliver, true), &f.slots);
        for (k, pair) in f.slots.chunks(2).enumerate() {
            let t = deliver + k as Ps * period / pairs as Ps;
            let fr = AudioFrame {
                at: t,
                slots: pair.to_vec(),
                slot_bits: f.slot_bits,
            };
            io.send(I2S0_PORT, t, Signal::Audio(fr));
        }
    }
    // TRLC-LINKS: REQ-SIM-013, REQ-SIM-050
    /// The DSP reads a frame on the receive pin: the oldest host frame waiting (zeros if none),
    /// at the request's time and slot count.
    fn dsp_read(&mut self, at: Ps, f: &AudioFrame) -> AudioFrame {
        self.rx_reads += 1;
        if self.to_dsp.is_empty() {
            self.rx_empty += 1;
        }
        let mut h = self.to_dsp.pop_front().unwrap_or(AudioFrame {
            at,
            slots: vec![0; f.slots.len()],
            slot_bits: f.slot_bits,
        });
        h.at = f.at;
        h.slots.resize(f.slots.len(), 0);
        h
    }
}

impl DaiTap {
    // TRLC-LINKS: REQ-SIM-050
    /// Sample bits used to interpret slots (24 when not set).
    fn slot_sample_bits(&self) -> u8 {
        if self.sample_bits == 0 {
            24
        } else {
            self.sample_bits
        }
    }
    // TRLC-LINKS: REQ-SIM-050
    /// A frame on tap port `index` feeds every S/PDIF link it is the source of.
    fn spdif_capture(&mut self, index: u32, f: &AudioFrame) {
        for s in self.spdif.iter_mut().filter(|s| s.src == index) {
            s.transmit(f);
        }
    }
    // TRLC-LINKS: REQ-SIM-052
    /// Record a transmitted frame of port `index` (up to 10 minutes of 8 channels at 48 kHz).
    fn record(&mut self, index: u32, f: &AudioFrame) {
        let sb = self.slot_sample_bits();
        let e = self
            .tx
            .entry(index)
            .or_insert((f.slot_bits, f.slots.len(), Vec::new()));
        if e.2.len() < 48_000 * 600 * 8 {
            for &w in &f.slots {
                e.2.push(from_slot(w, sb.min(f.slot_bits), f.slot_bits));
            }
            enter(self.times.entry(index).or_default(), f.at);
        }
    }
    // TRLC-LINKS: REQ-SIM-051
    /// A receive frame of port `index` from its sources, sampled at the frame's own start (the
    /// call may come later); slots without a source are 0.
    fn source_frame(&mut self, index: u32, f: &AudioFrame) -> AudioFrame {
        let sb = self.slot_sample_bits();
        let slots = (0..f.slots.len())
            .map(|k| match self.sources.get_mut(&(index, k)) {
                Some(src) => to_slot(src.sample(f.at, 48_000), sb.min(f.slot_bits), f.slot_bits),
                None => 0,
            })
            .collect();
        AudioFrame {
            at: f.at,
            slots,
            slot_bits: f.slot_bits,
        }
    }
    // TRLC-LINKS: REQ-SIM-050
    pub fn port(dsp: u8, pin: u8) -> Port {
        Port::new(PortKind::Audio, dsp as u32 * 32 + pin as u32)
    }
    // TRLC-LINKS: REQ-SIM-052
    /// When the recorded frames of a pin were transmitted: its pieces, in the order of time.
    pub fn pieces(&self, dsp: u8, pin: u8) -> &[Piece] {
        let port = Self::port(dsp, pin).index;
        self.times.get(&port).map_or(&[], Vec::as_slice)
    }
    // TRLC-LINKS: REQ-SIM-050
    /// Recorded output of a pin as PCM (all slots interleaved), at `rate`.
    pub fn pcm(&self, dsp: u8, pin: u8, rate: u32) -> Option<Pcm> {
        let (_, n, s) = self.tx.get(&(dsp as u32 * 32 + pin as u32))?;
        Some(Pcm {
            rate,
            channels: *n as u16,
            samples: s.clone(),
        })
    }
}

impl Chip for DaiTap {
    // TRLC-LINKS: REQ-SIM-021
    fn name(&self) -> &str {
        "daitap"
    }
    // TRLC-LINKS: REQ-SIM-021
    fn now(&self) -> Ps {
        self.now
    }
    // TRLC-LINKS: REQ-SIM-021
    fn run(&mut self, until: Ps, _io: &mut Io<'_>) {
        self.now = until;
    }
    // TRLC-LINKS: REQ-SIM-021
    fn next_event(&self) -> Option<Ps> {
        None
    }
    // TRLC-LINKS: REQ-SIM-021
    fn time_only(&self) -> bool {
        true
    }
    // TRLC-LINKS: REQ-SIM-013, REQ-SIM-050
    fn input(&mut self, SignalIn { at, port, sig }: SignalIn<'_>, io: &mut Io<'_>) {
        let Signal::Audio(f) = sig else {
            return;
        };
        self.spdif_capture(port.index, f);
        if port == I2S0_PORT {
            self.i2s0.host_answer(at, f);
        } else if self.i2s0.carries(port.index, self.i2s0.tx_pin) {
            self.i2s0.dsp_frame(f, io);
        } else {
            self.record(port.index, f);
        }
    }
    // TRLC-LINKS: REQ-SIM-013, REQ-SIM-050
    fn call(&mut self, CallIn { at, port, req }: CallIn<'_>, _io: &mut Io<'_>) -> Response {
        let Request::AudioFrame(f) = req else {
            return Response::None;
        };
        *self.rx_frames.entry(port.index).or_default() += 1;
        if let Some(s) = self.spdif.iter_mut().find(|s| s.dst == port.index) {
            return Response::Audio(s.receive(f));
        }
        if self.i2s0.carries(port.index, self.i2s0.rx_pin) {
            return Response::Audio(self.i2s0.dsp_read(at, f));
        }
        Response::Audio(self.source_frame(port.index, f))
    }
    // TRLC-LINKS: REQ-SIM-021
    fn order_free_calls(&self) -> bool {
        // per-pin state; receive frames are sampled at the frame's own start (in the request)
        true
    }
    // TRLC-LINKS: REQ-SIM-021
    fn port_by_name(&self, name: &str) -> Option<Port> {
        if name == "I2S0" {
            return Some(I2S0_PORT);
        }
        // "DSP<n>.DAI<k>"
        let (d, k) = name.strip_prefix("DSP")?.split_once(".DAI")?;
        Some(Self::port(d.parse().ok()?, k.parse().ok()?))
    }
    crate::impl_chip_any!();
    crate::impl_chip_save!();
}

#[cfg(test)]
mod piece_tests {
    use super::*;

    /// Frames of a pin at 48 kHz: 100 from 1 s on, then after a reset 50 from 2 s on.
    #[test]
    // TRLC-LINKS: REQ-SIM-052
    fn a_pause_of_the_dsp_begins_a_new_piece() {
        let start = |s: Ps, k: Ps| s * sim_core::PS_PER_S + k * sim_core::PS_PER_S / 48_000;
        let mut tap = DaiTap::default();
        for at in (0..100)
            .map(|k| start(1, k))
            .chain((0..50).map(|k| start(2, k)))
        {
            let f = AudioFrame {
                at,
                slots: vec![0; 8],
                slot_bits: 32,
            };
            tap.record(DaiTap::port(2, 18).index, &f);
        }
        let piece = |s, n: usize| Piece {
            first: start(s, 0),
            last: start(s, n as Ps - 1),
            frames: n,
        };
        assert_eq!(tap.pieces(2, 18), [piece(1, 100), piece(2, 50)]);
        assert_eq!(tap.pcm(2, 18, 48_000).unwrap().frames(), 150);
        assert_eq!(tap.pieces(2, 20), []);
    }
}

#[cfg(test)]
mod i2s0_tests {
    use super::*;
    use crate::cosim::{Board, NetKind};
    use crate::helix::Absent;

    /// Stand-in for the host I2S0 end: answers each word pair with the words + 0x100, at the
    /// pair's time (as the host glue does).
    #[derive(Clone, Default)]
    struct Echo {
        now: Ps,
        words: Vec<u32>,
    }
    impl Chip for Echo {
        fn name(&self) -> &str {
            "echo"
        }
        fn now(&self) -> Ps {
            self.now
        }
        fn run(&mut self, until: Ps, _io: &mut Io<'_>) {
            self.now = until;
        }
        fn next_event(&self) -> Option<Ps> {
            None
        }
        fn input(
            &mut self,
            SignalIn {
                at,
                port: p,
                sig: s,
            }: SignalIn<'_>,
            io: &mut Io<'_>,
        ) {
            if let Signal::Audio(f) = s {
                self.words.extend(&f.slots);
                let a = AudioFrame {
                    at,
                    slots: f.slots.iter().map(|w| w + 0x100).collect(),
                    slot_bits: 32,
                };
                io.send(p, at, Signal::Audio(a));
            }
        }
        fn port_by_name(&self, _n: &str) -> Option<Port> {
            Some(Port::new(PortKind::Audio, 0))
        }
        crate::impl_chip_any!();
    }

    /// The bridge on DSP 1 (transmit DAI5, receive DAI6, an unrelated stream on DAI7) with the
    /// echo host on I2S0, run for 2000 frames of a sine at 48 kHz.
    struct Bridge {
        b: Board,
        h: crate::cosim::ChipId,
        t: crate::cosim::ChipId,
        /// What the DSP read on DAI6 per frame.
        got: Vec<Vec<u32>>,
    }

    const FRAMES: u32 = 2000;
    const PERIOD: Ps = sim_core::PS_PER_S / 48_000;

    /// Word `s` of test frame `k`: a 440 Hz sine with the slot number in the low bits.
    fn sine(k: u32) -> u32 {
        ((k as f64 * 440.0 / 48_000.0 * std::f64::consts::TAU).sin() * 1e6) as i32 as u32 & !0xFFF
    }

    impl Bridge {
        /// Build and run it; `tx_first`: the DSP sends its frame before it reads one.
        fn run(tx_first: bool) -> Self {
            let mut b = Board::new();
            let h = b.add(Box::new(Echo::default()));
            let d = b.add(Box::new(Absent::new("dsp1")));
            let tap = DaiTap {
                i2s0: I2s0Link {
                    dsp: 1,
                    tx_pin: Some(5),
                    rx_pin: Some(6),
                    trace: Some(Vec::new()),
                    ..Default::default()
                },
                ..Default::default()
            };
            let t = b.add(Box::new(tap));
            let ports = {
                let a = b.get_mut::<Absent>(d).unwrap();
                [a.declare("DAI5"), a.declare("DAI6"), a.declare("DAI7")]
            };
            let pa = |k| Port::new(PortKind::Audio, k);
            b.connect("i2s0", NetKind::Channel, &[(h, pa(0)), (t, I2S0_PORT)]);
            for (n, (p, k)) in ports.into_iter().zip([5u8, 6, 7]).enumerate() {
                b.connect(
                    &format!("dai{n}"),
                    NetKind::Channel,
                    &[(d, p), (t, DaiTap::port(1, k))],
                );
            }
            b.power_on();
            let mut got = Vec::new();
            for k in 0..FRAMES {
                got.extend(Self::frame(&mut b, (d, ports), (k, tx_first)));
            }
            b.run_until(10 * sim_core::PS_PER_US + (FRAMES as Ps + 4) * PERIOD);
            Bridge { b, h, t, got }
        }

        /// Frame `k`: run to its end, then the DSP sends it on DAI5, sends a constant frame on
        /// DAI7 and reads DAI6 (in the order `tx_first` gives); the slots it read.
        fn frame(
            b: &mut Board,
            (d, [p5, p6, p7]): (crate::cosim::ChipId, [Port; 3]),
            (k, tx_first): (u32, bool),
        ) -> Option<Vec<u32>> {
            let start = 10 * sim_core::PS_PER_US + k as Ps * PERIOD;
            let end = start + PERIOD;
            b.run_until(end);
            let frame = |slots: Vec<u32>| {
                Signal::Audio(AudioFrame {
                    at: start,
                    slots,
                    slot_bits: 32,
                })
            };
            let q = Request::AudioFrame(AudioFrame {
                at: end,
                slots: vec![0; 8],
                slot_bits: 32,
            });
            let r = b.with_chip(d, |_, io| {
                io.send(p7, end, frame(vec![0x55; 8]));
                if tx_first {
                    io.send(p5, end, frame((0..8).map(|s| sine(k) | s).collect()));
                }
                let r = io.call(p6, end, &q);
                if !tx_first {
                    io.send(p5, end, frame((0..8).map(|s| sine(k) | s).collect()));
                }
                r
            });
            match r {
                Response::Audio(f) => Some(f.slots),
                _ => None,
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-013
    /// A sine at 48 kHz through the bridge: every DSP frame reaches the host as four word pairs
    /// and every host answer frame reaches the DSP exactly once, in order, after a fixed latency
    /// of whole frames. The host is first in the quantum order, as on the board.
    #[test]
    fn i2s0_bridge_keeps_rate_and_order() {
        for tx_first in [true, false] {
            let r = Bridge::run(tx_first);
            let tap: &DaiTap = r.b.get(r.t).unwrap();
            assert_eq!(tap.i2s0.frames, FRAMES as u64);
            let e: &Echo = r.b.get(r.h).unwrap();
            assert_eq!(
                e.words.len(),
                8 * FRAMES as usize,
                "host saw every word once"
            );
            let lag = r
                .got
                .iter()
                .position(|f| f[0] != 0)
                .expect("some host frame");
            assert!(lag <= 4, "lag {lag} frames (tx_first {tx_first})");
            let want = |i: usize| (0..8).map(move |s| (sine((i - lag) as u32) | s) + 0x100);
            let bad = (lag..r.got.len()).find(|&i| !r.got[i].iter().copied().eq(want(i)));
            assert_eq!(bad, None, "first wrong read (tx_first {tx_first})");
            assert_eq!(tap.i2s0.rx_empty as usize, lag, "tx_first {tx_first}");
        }
    }

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-013
    /// Nothing is late on either side of the bridge, and other 8 x 32-bit streams are not
    /// touched (they are recorded as usual).
    #[test]
    fn i2s0_bridge_is_never_late_and_leaves_other_streams() {
        for tx_first in [true, false] {
            let r = Bridge::run(tx_first);
            let tap: &DaiTap = r.b.get(r.t).unwrap();
            assert!(
                tap.tx.contains_key(&DaiTap::port(1, 7).index),
                "other stream recorded"
            );
            let stats = &r.b.fabric.stats;
            assert!(stats.late_calls.is_empty(), "{:?}", stats.late_calls);
            assert_eq!(stats.late_signals, 0, "late signals (tx_first {tx_first})");
        }
    }
}
