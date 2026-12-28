// ENGMODEL-OWNER-UNIT: FU-BOARD
//! A DSP as a board chip: the SHARC core (crate `sharc`) with its on-chip peripherals (crate
//! `adsp2146x`), external memory, and the pins the board connects (open-helixlt spec 03 §2):
//! the SPI slave port to the host, its slave select, RESET and the ready line.
//!
//! - Reset: RESET low holds the DSP; the rising edge is a power-on reset that boots in the
//!   strapped mode (spec 03 §1: SPI slave, BOOT_CFG = 000, ADSP-21469 DS table 8).
//! - Ready: the pin is a board option (spec 03 §2 leaves it open, "a FLAG pin is likely").
//! - Audio: which DAI pins the converters and the host I2S0 use is not in the specs. Frames a
//!   SPORT sends on DAI pin n go to board port `Audio n` (`"DAI<n>"`); reads of a DAI pin call
//!   the same port. [`DspChip::dai_use`] records every pin the firmware uses, so a run shows the
//!   routing the DSP code chose.

use crate::audio::ControlLog;
use crate::cosim::{
    CallIn, Chip, ChipCounters, Io, Port, PortKind, Request, Response, Signal, SignalIn,
};
use crate::wiring::DspPin;
use adsp2146x::LinkPeer;
use adsp2146x::{Adsp2146x, AudioPeer, CoreLink, DmaWidth, Output, ResetKind};
use sharc::{CoreSide, Sharc, SharcBus, Stop, Width};
use sim_core::signal::I2cTarget;
use sim_core::signal::{AudioFrame, SpiMode};
use sim_core::Ps;
use std::collections::BTreeMap;

pub const P_SPI: Port = Port::new(PortKind::Spi, 0);
pub const P_SPIDS: Port = Port::pin(100);
pub const P_RESET: Port = Port::pin(101);
pub const P_READY: Port = Port::pin(102);
// TRLC-LINKS: REQ-SIM-017
pub fn link_port(lp: usize) -> Port {
    Port::new(PortKind::Link, lp as u32)
}
// TRLC-LINKS: REQ-SIM-017
pub fn dai_port(pin: u8) -> Port {
    Port::new(PortKind::Audio, pin as u32)
}

/// External DDR2 behind the external port: `sharc::ddr2::Ddr2X16` (x16 packing, HWR
/// 4-45..4-48).
pub use sharc::ddr2::Ddr2X16 as Ddr2;

// TRLC-LINKS: REQ-SIM-017
fn width(w: DmaWidth) -> Width {
    match w {
        DmaWidth::W16 => Width::W16,
        DmaWidth::W32 => Width::W32,
        DmaWidth::W48 => Width::W48,
        DmaWidth::W64 => Width::W64,
    }
}

/// What the peripherals need from the core and the board during one call.
struct Link<'a, 'b> {
    side: &'a mut CoreSide,
    io: Option<&'a mut Io<'b>>,
    used: &'a mut BTreeMap<u8, DaiUse>,
    twi: &'a mut ControlLog,
    lp: usize,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct DaiUse {
    pub tx_frames: u64,
    pub rx_frames: u64,
    pub slots: usize,
    pub slot_bits: u8,
}

impl CoreLink for Link<'_, '_> {
    // TRLC-LINKS: REQ-SIM-021
    fn now(&self) -> Ps {
        self.side.now()
    }
    // TRLC-LINKS: REQ-SIM-017
    fn dma_read(&mut self, addr: u32, w: DmaWidth) -> Option<u64> {
        // Internal memory, or the external memory installed in the core side.
        self.side.dma_read(addr, width(w))
    }
    // TRLC-LINKS: REQ-SIM-017
    fn dma_write(&mut self, addr: u32, w: DmaWidth, v: u64) -> bool {
        self.side.dma_write(addr, width(w), v)
    }
    // TRLC-LINKS: REQ-SIM-017
    fn irq_line(&mut self, p: u8, level: bool) {
        self.side.irq_line(p, level)
    }
    // TRLC-LINKS: REQ-SIM-017
    fn irq_latch(&mut self, p: u8) {
        self.side.irq_latch(p)
    }
    // TRLC-LINKS: REQ-SIM-017
    fn irq_pin(&mut self, irq: u8, level: bool) {
        self.side.irq_pin(irq, level)
    }
    // TRLC-LINKS: REQ-SIM-017
    fn sysctl(&self) -> u32 {
        self.side.sysctl
    }
    // TRLC-LINKS: REQ-SIM-012
    fn clock_changed(&mut self, cclk_hz: u64) {
        self.side.clock_changed(cclk_hz)
    }
    // TRLC-LINKS: REQ-SIM-015, REQ-SIM-017
    fn boot_idle(&mut self) {
        self.side.boot_idle()
    }
    // TRLC-LINKS: REQ-SIM-015, REQ-SIM-017
    fn sperri(&mut self, level: bool) {
        self.side.sperri(level)
    }
    // TRLC-LINKS: REQ-SIM-017
    fn flag_pins(&mut self, levels: u16) {
        self.side.flag_pins(levels)
    }
    // TRLC-LINKS: REQ-SIM-017
    fn link_peer(&mut self, lp: usize) -> Option<&mut dyn LinkPeer> {
        self.lp = lp;
        if self.io.is_some() {
            Some(self)
        } else {
            None
        }
    }
    // TRLC-LINKS: REQ-SIM-017
    fn twi_target(&mut self, _addr7: u8) -> Option<&mut dyn I2cTarget> {
        Some(&mut *self.twi)
    }
    // TRLC-LINKS: REQ-SIM-017
    fn audio_peer(&mut self, _pin: u8) -> Option<&mut dyn AudioPeer> {
        if self.io.is_some() {
            Some(self)
        } else {
            None
        }
    }
}

impl AudioPeer for Link<'_, '_> {
    // TRLC-LINKS: REQ-SIM-017
    fn tx(&mut self, pin: u8, frame: &AudioFrame) {
        let u = self.used.entry(pin).or_default();
        u.tx_frames += 1;
        u.slots = frame.slots.len();
        u.slot_bits = frame.slot_bits;
        if let Some(io) = self.io.as_deref_mut() {
            io.send(dai_port(pin), frame.at, Signal::Audio(frame.clone()));
        }
    }
    // TRLC-LINKS: REQ-SIM-017
    fn rx(&mut self, pin: u8, r: adsp2146x::FrameReq) -> AudioFrame {
        let adsp2146x::FrameReq {
            at,
            slots,
            slot_bits,
        } = r;
        let u = self.used.entry(pin).or_default();
        u.rx_frames += 1;
        u.slots = slots;
        u.slot_bits = slot_bits;
        let empty = AudioFrame {
            at,
            slots: vec![0; slots],
            slot_bits,
        };
        // The serial port asks for a frame when it needs its bits, which may be after the
        // frame's start (`at`, kept in the request): the call itself is made at the core's time.
        let now = self.side.now().max(at);
        if let Some(io) = self.io.as_deref_mut() {
            if let Response::Audio(f) =
                io.call(dai_port(pin), now, &Request::AudioFrame(empty.clone()))
            {
                return f;
            }
        }
        empty
    }
}

impl LinkPeer for Link<'_, '_> {
    // TRLC-LINKS: REQ-SIM-017
    fn send(&mut self, at: Ps, w: u32) -> bool {
        match self
            .io
            .as_deref_mut()
            .map(|io| io.call(link_port(self.lp), at, &Request::Words(vec![w])))
        {
            Some(Response::Word(ok)) => ok != 0,
            // No receiver on the other end: the word is never acknowledged.
            _ => false,
        }
    }
    // TRLC-LINKS: REQ-SIM-017
    fn ready(&mut self, at: Ps) {
        if let Some(io) = self.io.as_deref_mut() {
            io.call(link_port(self.lp), at, &Request::Words(vec![]));
        }
    }
}

struct DspBus<'a, 'b> {
    per: &'a mut Adsp2146x,
    io: Option<&'a mut Io<'b>>,
    used: &'a mut BTreeMap<u8, DaiUse>,
    twi: &'a mut ControlLog,
}

/// Split the bus into the peripherals and the link they get (disjoint fields).
macro_rules! split {
    ($bus:expr, $side:expr) => {{
        let DspBus { per, io, used, twi } = $bus;
        (
            &mut **per,
            Link {
                side: $side,
                io: io.as_deref_mut(),
                used: &mut **used,
                twi: &mut **twi,
                lp: 0,
            },
        )
    }};
}

impl SharcBus for DspBus<'_, '_> {
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    fn iop_read(&mut self, addr: u32, side: &mut CoreSide) -> u32 {
        let (per, mut l) = split!(self, side);
        per.iop_read(addr, &mut l)
    }
    // TRLC-LINKS: REQ-SIM-007, REQ-SIM-008
    fn iop_write(&mut self, addr: u32, v: u32, side: &mut CoreSide) {
        let (per, mut l) = split!(self, side);
        per.iop_write(addr, v, &mut l)
    }
    // TRLC-LINKS: REQ-SIM-010
    fn iop_stall(&mut self, addr: u32, write: bool) -> bool {
        self.per.iop_stall(addr, write)
    }
    // TRLC-LINKS: REQ-SIM-020
    /// Lets the core fast-forward poll loops on peripheral registers (sharc, adsp2146x).
    fn read_is_pure(&mut self, addr: u32) -> bool {
        self.per.read_is_pure(addr)
    }
    // TRLC-LINKS: REQ-SIM-010
    /// The peripherals' own stability limit (adsp2146x `iop_stable_until`: an SPI register
    /// holds until its port's next SPI event, which is never before the next event, so the
    /// core's limit is unchanged while it also stops at every event).
    fn iop_stable_until(&mut self, addr: u32) -> Option<Ps> {
        self.per.iop_stable_until(addr)
    }
    // TRLC-LINKS: REQ-SIM-010
    fn ext_wait(&mut self, acc: sharc::ExtTiming, side: &mut CoreSide) -> Ps {
        let sharc::ExtTiming { addr, k, at, .. } = acc;
        use sharc::mem::ExtAccess as A;
        let kind = match k {
            A::Read => adsp2146x::ExtKind::Read,
            A::Write => adsp2146x::ExtKind::Write,
            A::Fetch => adsp2146x::ExtKind::Fetch,
        };
        let (per, mut l) = split!(self, side);
        per.ext_core_time((addr, kind), at, &mut l)
    }
    // TRLC-LINKS: REQ-SIM-010
    fn block_conflict(&mut self, addr: u32, at: Ps) -> bool {
        self.per.core_block_conflict(addr, at)
    }
    // TRLC-LINKS: REQ-SIM-010
    fn internal_dma_from(&mut self, now: Ps) -> Option<Ps> {
        self.per.internal_dma_from(now)
    }
    // TRLC-LINKS: REQ-SIM-017
    fn flag_out(&mut self, n: u8, level: Option<bool>, side: &mut CoreSide) {
        let (per, mut l) = split!(self, side);
        per.flag_out(n, level, &mut l)
    }
    // TRLC-LINKS: REQ-SIM-021
    fn next_event(&mut self) -> Option<Ps> {
        self.per.next_event()
    }
    // TRLC-LINKS: REQ-SIM-021
    fn run_until(&mut self, t: Ps, side: &mut CoreSide) {
        let (per, mut l) = split!(self, side);
        per.run_until(t, &mut l)
    }
}

/// MOSI frames kept after a reset release for the boot-stream check (a 3.80-size stream is
/// about 0.25 M frames).
pub const BOOT_CAPTURE: usize = 1 << 20;

// TRLC-LINKS: REQ-SIM-031
/// The SPI frames a host sends for a boot stream (spec 03 §3.1 block structure, §3.2 word
/// transmission): S = byteswap(record word), each S as rev16(S & 0xFFFF) then rev16(S >> 16),
/// tag 0x3 payload words with their halves exchanged first. Errors on a truncated stream or an
/// invalid tag.
pub fn boot_frames(record: &[u8]) -> Result<Vec<u16>, String> {
    let s: Vec<u32> = record
        .chunks_exact(4)
        .map(|w| u32::from_be_bytes(w.try_into().unwrap()))
        .collect();
    let mut out = Vec::with_capacity(s.len() * 2);
    for i in 0..0x180 {
        send_boot_word(boot_word(&s, i)?, &mut out);
    }
    let mut i = 0x180;
    loop {
        let (next, last) = send_boot_block(&s, i, &mut out)?;
        if last {
            return Ok(out);
        }
        i = next;
    }
}

// TRLC-LINKS: REQ-SIM-031
fn boot_word(s: &[u32], i: usize) -> Result<u32, String> {
    s.get(i).copied().ok_or("boot stream truncated".into())
}

// TRLC-LINKS: REQ-SIM-031
/// Frames of the boot block whose header is at stream word `i`; the index after it and whether
/// it was the final block (tag 0).
fn send_boot_block(s: &[u32], i: usize, out: &mut Vec<u16>) -> Result<(usize, bool), String> {
    let (tag, count) = (boot_word(s, i)? & 0xFF, boot_word(s, i + 1)? as usize);
    for k in 0..3 {
        send_boot_word(boot_word(s, i + k)?, out);
    }
    let n = boot_block_words(tag, count)
        .ok_or_else(|| format!("invalid boot block tag {tag:#x} at stream word {i}"))?;
    for k in 0..n {
        let w = boot_word(s, i + 3 + k)?;
        send_boot_word(if tag == 0x3 { w.rotate_left(16) } else { w }, out);
    }
    Ok((i + 3 + n, tag == 0))
}

// TRLC-LINKS: REQ-SIM-031
/// One boot stream word as two SPI frames (spec 03 §3.2).
fn send_boot_word(w: u32, out: &mut Vec<u16>) {
    out.push((w as u16).reverse_bits());
    out.push(((w >> 16) as u16).reverse_bits());
}

// TRLC-LINKS: REQ-SIM-031
/// Payload words after a boot block header with `tag` and `count` (spec 03 §3.1); None for an
/// invalid tag.
fn boot_block_words(tag: u32, count: usize) -> Option<usize> {
    Some(match tag {
        0x0 => 384,
        0x1 | 0x2 | 0x7 | 0x8 => 0,
        0x3 => count.div_ceil(2),
        0x4 | 0x9 | 0xA => count,
        0x5 => 3 * count.div_ceil(2),
        0x6 => 2 * count,
        _ => return None,
    })
}

// ENGMODEL-LINKS: SM-SIM-DSP, STATE-DSP-RESET, STATE-DSP-BOOTING, STATE-DSP-RUNNING, STATE-DSP-DEBUG-HELD, STATE-DSP-PARKED, STATE-DSP-STRICT-STOP
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
// TRLC-LINKS: REQ-SIM-017
pub struct DspChip {
    name: String,
    /// Saved through `Sharc::snapshot` (see `Chip::save`).
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pub sharc: Sharc,
    pub per: Adsp2146x,
    pub ready: DspPin,
    in_reset: bool,
    held_until: Ps,
    pub stop: Option<Stop>,
    pub dai_use: BTreeMap<u8, DaiUse>,
    ready_level: Option<bool>,
    instructions: u64,
    /// Every FLAG/pin output the chip produced (first 10 000), to identify the ready line.
    pub outputs: Vec<Output>,
    /// Everything the DSP sends on its TWI (codec programming, spec 05 §1: logged as is).
    pub twi: ControlLog,
    pub clocks: crate::wiring::DspClocks,
    /// Held by a debugger (the whole board waits).
    pub debug_hold: bool,
    /// External levels the board holds on DPI pins (pin 1..=14, level), applied at every reset
    /// release.
    pub straps: Vec<(u8, bool)>,
    /// Lockstep lead with the other DSP, in link word times (`BoardOptions::link_lead_words`).
    pub link_lead_words: u32,
    /// MOSI frames received since the last reset release, up to `BOOT_CAPTURE` (to compare
    /// with the boot stream the host should have sent, spec 03 §3.2).
    pub boot_rx: Vec<u16>,
    /// Test injection: (time, half-words) extra 16-bit SPI exchanges with MOSI 0 the slave sees
    /// before the first host frame at or after the time (the host never sees their MISO).
    pub spi_slips: Vec<(Ps, u32)>,
    /// Link-port words received from the other DSP, when enabled: (time, link port, word,
    /// accepted). Polls for readiness (no word) are not recorded.
    pub link_log: Option<Vec<(Ps, u8, u32, bool)>>,
    /// SPI slave exchanges since power-on, and the last 64 (time, MOSI, MISO).
    pub spi_frames: u64,
    /// SPI exchanges that arrived when this DSP was already past their time (processed late),
    /// and the largest lateness.
    pub spi_late: (u64, Ps),
    pub spi_recent: std::collections::VecDeque<(Ps, u32, u32)>,
    /// Every SPI exchange from this time on (at most 4 M entries), for link debugging.
    pub spi_log_from: Option<Ps>,
    pub spi_log: Vec<(Ps, u32, u32)>,
    /// The last 8192 exchanges in which either direction was not zero (link debugging).
    pub spi_nonzero: std::collections::VecDeque<(Ps, u32, u32)>,
}

impl DspChip {
    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-017
    /// A DSP in reset with the default clocks (no MCLK, 48 kHz, no frame clocks); the board
    /// sets `clocks` before power-on.
    pub fn new(name: &str, cfg: adsp2146x::Config, ready: DspPin) -> Self {
        // Before the PLL is programmed CCLK = CLKIN x the CLK_CFG ratio (DS: 00 = 6:1).
        let ratio = match cfg.clk_cfg {
            1 => 32,
            2 => 16,
            _ => 6,
        };
        let mut sharc = Sharc::new(cfg.clkin_hz * ratio);
        sharc.side.ext = Some(Box::new(Ddr2::default()));
        DspChip {
            name: name.into(),
            sharc,
            per: Adsp2146x::new(cfg),
            ready,
            in_reset: true,
            held_until: 0,
            stop: None,
            dai_use: BTreeMap::new(),
            ready_level: None,
            instructions: 0,
            outputs: Vec::new(),
            twi: ControlLog::default(),
            clocks: crate::wiring::DspClocks {
                mclk: None,
                fs_hz: 48_000,
                frames: vec![],
                forms: vec![],
                data_delay: vec![],
            },
            debug_hold: false,
            straps: Vec::new(),
            link_lead_words: 4,
            boot_rx: Vec::new(),
            spi_slips: Vec::new(),
            link_log: None,
            spi_frames: 0,
            spi_late: (0, 0),
            spi_recent: Default::default(),
            spi_nonzero: Default::default(),
            spi_log_from: None,
            spi_log: Vec::new(),
        }
    }

    // ENGMODEL-LINKS: TR-DSP-RELEASE, TR-DSP-RESET-BOOTING, TR-DSP-RESET-RUNNING, TR-DSP-RESET-PARKED
    // ENGMODEL-LINKS: EVT-DSP-RESET-RELEASE, EVT-DSP-RESET-ASSERT
    // TRLC-LINKS: REQ-SIM-035, REQ-SIM-036
    /// The RESET input: a falling level enters reset, a rising one releases it.
    fn reset_pin(&mut self, at: Ps, high: bool, io: &mut Io<'_>) {
        match (high, self.in_reset) {
            (false, false) => self.enter_reset(at, io),
            (true, true) => self.release_reset(at, io),
            _ => {}
        }
    }

    // ENGMODEL-LINKS: TR-DSP-RESET-BOOTING, TR-DSP-RESET-RUNNING, TR-DSP-RESET-PARKED, EVT-DSP-RESET-ASSERT
    // TRLC-LINKS: REQ-SIM-035, REQ-SIM-036
    fn enter_reset(&mut self, at: Ps, io: &mut Io<'_>) {
        self.in_reset = true;
        self.held_until = at;
        if self.ready_level.is_some() {
            self.ready_level = None;
            io.drive(P_READY, at, None);
        }
    }

    // ENGMODEL-LINKS: TR-DSP-RELEASE, EVT-DSP-RESET-RELEASE
    // TRLC-LINKS: REQ-SIM-035, REQ-SIM-036
    /// Reset release: core and peripherals from power-on state, board clocks and straps
    /// applied.
    fn release_reset(&mut self, at: Ps, io: &mut Io<'_>) {
        self.in_reset = false;
        self.boot_rx.clear();
        self.stop = None;
        self.set_time(at.max(self.held_until));
        self.sharc.reset(sharc::ResetKind::Hard);
        self.with_link(Some(io), |p, l| p.reset(ResetKind::PowerOn, l));
        let t = self.sharc.side.now();
        self.apply_clocks(t, io);
        let straps = self.straps.clone();
        self.with_link(Some(io), |p, l| {
            for &(pin, level) in &straps {
                p.set_pin((adsp2146x::Port::Dpi, pin), level, l);
            }
        });
    }

    // TRLC-LINKS: REQ-SIM-013
    /// The ready line is an input while the DSP does not drive it: its pin then reads the net
    /// (a driver, else the board/host pull; floating reads high through the DSP's own pull-up,
    /// DS pin table). Kept across reset like any external level.
    fn ready_pin(&mut self, high: bool, io: &mut Io<'_>) {
        match self.ready {
            DspPin::Flag(n) => self.with_link(Some(io), |p, l| p.set_flag_pin(n, high, l)),
            DspPin::Dpi(n) => self.with_link(Some(io), |p, l| {
                p.set_pin((adsp2146x::Port::Dpi, n), high, l)
            }),
            DspPin::Dai(n) => self.with_link(Some(io), |p, l| {
                p.set_pin((adsp2146x::Port::Dai, n), high, l)
            }),
        }
    }

    // TRLC-LINKS: REQ-SIM-013
    /// SPI chip select; its edges go into the SPI log as MOSI = MISO = 0xFFFF_0000 | level.
    fn spids_pin(&mut self, at: Ps, high: bool, io: &mut Io<'_>) {
        let m = 0xFFFF_0000 | high as u32;
        self.spi_log_push((at, m, m));
        self.with_link(Some(io), |p, l| p.spi_set_ds(0, high, l));
    }

    // TRLC-LINKS: REQ-SIM-013
    /// Into the SPI log once logging has started (at most 4 M entries).
    fn spi_log_push(&mut self, e: (Ps, u32, u32)) {
        if self.spi_log_from.is_some_and(|t| e.0 >= t) && self.spi_log.len() < 4 << 20 {
            self.spi_log.push(e);
        }
    }

    // TRLC-LINKS: REQ-SIM-013, REQ-SIM-031
    /// Book-keeping of one SPI slave exchange (time, MOSI, MISO): counters, boot capture,
    /// recent/log/non-zero records.
    fn record_spi(&mut self, (t, m, r): (Ps, u32, u32)) {
        self.spi_frames += 1;
        if self.boot_rx.len() < BOOT_CAPTURE {
            self.boot_rx.push(m as u16);
        }
        if self.spi_recent.len() == 64 {
            self.spi_recent.pop_front();
        }
        self.spi_recent.push_back((t, m, r));
        self.spi_log_push((t, m, r));
        if m == 0 && r == 0 {
            return;
        }
        if self.spi_nonzero.len() == 8192 {
            self.spi_nonzero.pop_front();
        }
        self.spi_nonzero.push_back((t, m, r));
    }

    // TRLC-LINKS: REQ-SIM-013
    /// A link-port word from the other DSP (or a readiness poll when `w` is empty); the
    /// response is 1 when accepted, 0 in reset.
    fn link_call(&mut self, (at, lp): (Ps, usize), w: &[u32], io: &mut Io<'_>) -> Response {
        if self.in_reset {
            return Response::Word(0);
        }
        let r = match w.first() {
            Some(&word) => {
                let ok = self.with_link(Some(io), |p, l| p.lp_receive_at(lp, (at, word), l));
                self.log_link((at, lp as u8, word, ok));
                ok as u32
            }
            None => {
                self.with_link(Some(io), |p, l| p.lp_ready(lp, l));
                1
            }
        };
        self.emit(io);
        Response::Word(r)
    }

    // TRLC-LINKS: REQ-SIM-013
    fn log_link(&mut self, e: (Ps, u8, u32, bool)) {
        if let Some(log) = self.link_log.as_mut() {
            if log.len() < 1 << 24 {
                log.push(e);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-013
    /// A block of SPI frames at their own times (MISO all ones in reset).
    fn spi_block(&mut self, frames: &[(Ps, u32)], bits: u8, io: &mut Io<'_>) -> Response {
        if self.in_reset || frames.is_empty() {
            return Response::Words(vec![(1u32 << bits) - 1; frames.len()]);
        }
        // adsp2146x spi_slave_xfer_block: every frame is processed at its time as a per-frame
        // exchange would be; run to the last one and collect MISO.
        self.per.spi_slave_xfer_block(0, frames, bits as u32);
        let last = frames.last().unwrap().0;
        self.run(last, io);
        let mut miso = self.per.spi_slave_take_miso(0);
        miso.resize(frames.len(), (1u32 << bits) - 1);
        for (&(t, m), &r) in frames.iter().zip(&miso) {
            self.record_spi((t, m, r));
        }
        self.emit(io);
        Response::Words(miso)
    }

    // TRLC-LINKS: REQ-SIM-013
    /// One SPI frame at `at`.
    fn spi_exchange(&mut self, at: Ps, (m, bits): (u32, u8), io: &mut Io<'_>) -> Response {
        if self.in_reset {
            // A DSP in reset leaves MISO undriven (reads high, see open questions).
            return Response::Word((1u32 << bits) - 1);
        }
        let b = bits as u32;
        self.apply_slips(at, b, io);
        let now = self.sharc.side.now();
        if now > at {
            self.spi_late.0 += 1;
            self.spi_late.1 = self.spi_late.1.max(now - at);
        }
        // at the frame's own time, also when the core is inside a stalled instruction past it
        // (the SPI slave runs independently of the core, HWR ch. 15)
        let r = self.with_link(Some(io), |p, l| p.spi_slave_xfer_at(0, (at, m, b), l));
        self.record_spi((at, m, r));
        self.emit(io);
        Response::Word(r)
    }

    // TRLC-LINKS: REQ-SIM-013
    /// Injected slips: extra frames clocked into the slave just before the frame at `at`.
    fn apply_slips(&mut self, at: Ps, b: u32, io: &mut Io<'_>) {
        while let Some(&(_, n)) = self.spi_slips.first().filter(|s| s.0 <= at) {
            self.spi_slips.remove(0);
            for _ in 0..n {
                self.with_link(Some(io), |p, l| p.spi_slave_xfer_at(0, (at, 0, b), l));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-012
    /// Declare the board's external clocks on the DAI pins (after every reset).
    fn apply_clocks(&mut self, at: Ps, io: &mut Io<'_>) {
        let c = self.clocks.clone();
        self.with_link(Some(io), |p, l| {
            if let Some((pin, hz)) = c.mclk {
                p.set_pin_clock(pin, Some((sim_core::PS_PER_S, hz)), l);
            }
            for &(fs, form) in &c.forms {
                p.set_clock_form(adsp2146x::AudioClockPins { fs, clk: None }, form);
            }
            for &(pin, bits) in &c.data_delay {
                p.set_data_delay(pin, bits);
            }
            for &(fs, clk, bits) in &c.frames {
                p.set_audio_clock(
                    adsp2146x::AudioClockPins { fs, clk },
                    Some(adsp2146x::ExtAudioClock::from_rate(at, c.fs_hz, bits)),
                    l,
                );
            }
        });
    }

    // TRLC-LINKS: REQ-SIM-017
    fn with_link<R>(
        &mut self,
        io: Option<&mut Io<'_>>,
        f: impl FnOnce(&mut Adsp2146x, &mut dyn CoreLink) -> R,
    ) -> R {
        let mut l = Link {
            side: &mut self.sharc.side,
            io,
            used: &mut self.dai_use,
            twi: &mut self.twi,
            lp: 0,
        };
        f(&mut self.per, &mut l)
    }

    // TRLC-LINKS: REQ-SIM-021
    fn set_time(&mut self, t: Ps) {
        let side = &mut self.sharc.side;
        if t > side.now() {
            side.cycles = side.cycles_at(t);
        }
    }

    // ENGMODEL-LINKS: TR-DSP-READY, TR-DSP-READY-BOOTING, EVT-DSP-READY-DRIVE
    // TRLC-LINKS: REQ-SIM-013
    fn emit(&mut self, io: &mut Io<'_>) {
        for o in self.per.take_outputs() {
            if self.outputs.len() < 10_000 {
                self.outputs.push(o.clone());
            }
            let (at, lvl) = match (o, self.ready) {
                (Output::Flag { at, n, level }, DspPin::Flag(r)) if n == r => (at, Some(level)),
                (
                    Output::Pin {
                        at,
                        port: adsp2146x::Port::Dpi,
                        pin,
                        level,
                    },
                    DspPin::Dpi(r),
                ) if pin == r => (at, level),
                (
                    Output::Pin {
                        at,
                        port: adsp2146x::Port::Dai,
                        pin,
                        level,
                    },
                    DspPin::Dai(r),
                ) if pin == r => (at, level),
                _ => continue,
            };
            if self.ready_level != lvl {
                self.ready_level = lvl;
                io.drive(P_READY, at, lvl);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-110
    /// The pins the DSP has driven so far. The board drives the clock pins, the straps and the SPI
    /// select of its options: such a pin, driven by the DSP too, is a fight. The other wires of the
    /// SPI link carry whole words here, so a fight on them is not seen.
    pub fn driven_pins(&self, spids: DspPin) -> Vec<sim_core::driven::DrivenPin> {
        let mut board: Vec<String> = self.straps.iter().map(|s| format!("DPI{}", s.0)).collect();
        let dai = self.clocks.mclk.iter().map(|m| m.0);
        let frames = self.clocks.frames.iter().flat_map(|f| [Some(f.0), f.1]);
        board.extend(dai.chain(frames.flatten()).map(|p| format!("DAI{p}")));
        board.push(match spids {
            DspPin::Flag(n) => format!("FLAG{n}"),
            DspPin::Dai(n) => format!("DAI{n}"),
            DspPin::Dpi(n) => format!("DPI{n}"),
        });
        let mut pins = self.per.driven_pins();
        for p in pins.iter_mut().filter(|p| board.contains(&p.pin)) {
            p.fight = Some(p.at);
        }
        pins
    }

    // ENGMODEL-LINKS: TR-DSP-DEBUG-HALT, EVT-DEBUG-STOP
    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    /// Debugger: hold the core (and with it the board).
    pub fn debug_halt(&mut self) {
        self.debug_hold = true;
    }
    // ENGMODEL-LINKS: TR-DSP-DEBUG-RESUME, EVT-RUN
    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    /// Debugger: let the core run again (also after a breakpoint).
    pub fn debug_resume(&mut self) {
        self.debug_hold = false;
        if matches!(self.stop, Some(Stop::Breakpoint(_))) {
            self.stop = None;
        }
    }
    // TRLC-LINKS: REQ-SIM-009
    /// Stopped for the debugger (held or at a breakpoint).
    /// In strict mode (`sharc.strict`, `--exact`): why the core stopped on code with undefined
    /// hardware behaviour (a PGR loop rule, an undefined opcode, unbacked memory). The board
    /// then stops (the chip reports itself halted).
    pub fn strict_stop(&self) -> Option<&str> {
        match &self.stop {
            Some(Stop::Halt(m)) if self.sharc.strict => Some(m),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Distinct PGR loop-rule violations the core has seen (warnings and errors).
    pub fn loop_violations(&self) -> usize {
        self.sharc.violations.len()
    }

    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    pub fn debug_stopped(&self) -> bool {
        self.debug_hold || matches!(self.stop, Some(Stop::Breakpoint(_)))
    }
    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    /// Execute one instruction with the peripherals and the board attached.
    pub fn debug_step(&mut self, io: &mut Io<'_>) -> Result<u32, Stop> {
        let mut bus = DspBus {
            per: &mut self.per,
            io: Some(io),
            used: &mut self.dai_use,
            twi: &mut self.twi,
        };
        let r = self.sharc.step(&mut bus);
        self.emit(io);
        r
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Diagnostics of both halves (unimplemented features the firmware used).
    pub fn take_log(&mut self) -> Vec<String> {
        let mut v: Vec<String> = self
            .per
            .take_log()
            .into_iter()
            .map(|e| format!("{} ps: {}", e.at, e.msg))
            .collect();
        v.append(&mut self.sharc.side.unimpl);
        v
    }
}

impl Chip for DspChip {
    // TRLC-LINKS: REQ-SIM-021
    fn name(&self) -> &str {
        &self.name
    }
    // TRLC-LINKS: REQ-SIM-021
    fn now(&self) -> Ps {
        if self.in_reset {
            self.held_until.max(self.sharc.side.now())
        } else {
            self.sharc.side.now()
        }
    }
    // ENGMODEL-LINKS: TR-DSP-PARK, TR-DSP-STRICT-STOP, EVT-DSP-HALT, EVT-UNIMPL-ACCESS
    // TRLC-LINKS: REQ-SIM-037
    // TRLC-LINKS: REQ-SIM-021
    fn run(&mut self, until: Ps, io: &mut Io<'_>) {
        if self.debug_hold {
            return;
        }
        if self.in_reset || self.stop.is_some() {
            self.held_until = until;
            if self.stop.is_some() {
                self.set_time(until);
            }
            return;
        }
        let mut bus = DspBus {
            per: &mut self.per,
            io: Some(io),
            used: &mut self.dai_use,
            twi: &mut self.twi,
        };
        let c0 = self.sharc.side.cycles;
        let exit = self.sharc.run(&mut bus, u64::MAX, Some(until));
        self.instructions += self.sharc.side.cycles - c0;
        match exit.reason {
            Stop::Budget => {}
            Stop::Idle => self.set_time(until),
            other => self.stop = Some(other),
        }
        self.emit(io);
    }
    // TRLC-LINKS: REQ-SIM-021
    fn next_event(&self) -> Option<Ps> {
        if self.in_reset || self.stop.is_some() {
            return None;
        }
        // The core runs whenever it is not idle; when idle the peripherals decide.
        Some(self.sharc.side.now())
    }
    // ENGMODEL-LINKS: TR-DSP-RELEASE, TR-DSP-RESET-BOOTING, TR-DSP-RESET-RUNNING, TR-DSP-RESET-PARKED
    // ENGMODEL-LINKS: EVT-DSP-RESET-RELEASE, EVT-DSP-RESET-ASSERT
    // TRLC-LINKS: REQ-SIM-035, REQ-SIM-036
    // TRLC-LINKS: REQ-SIM-013
    fn input(&mut self, SignalIn { at, port, sig }: SignalIn<'_>, io: &mut Io<'_>) {
        // Logic inputs: a pull gives the level; a floating input reads high (the ADSP-21469
        // RESET and SPIDS inputs are treated as pulled up, see open questions).
        let high = match sig {
            Signal::Level(l) => l.unwrap_or(true),
            Signal::Weak(v) => *v,
            _ => return,
        };
        match port {
            P_RESET => self.reset_pin(at, high, io),
            P_READY => self.ready_pin(high, io),
            P_SPIDS if !self.in_reset => self.spids_pin(at, high, io),
            _ => {}
        }
        self.emit(io);
    }
    // TRLC-LINKS: REQ-SIM-013
    fn call(&mut self, CallIn { at, port, req }: CallIn<'_>, io: &mut Io<'_>) -> Response {
        match req {
            Request::Words(w) if port.kind == PortKind::Link => {
                self.link_call((at, port.index as usize), w, io)
            }
            Request::SpiBlock { frames, bits, .. } if port == P_SPI => {
                self.spi_block(frames, *bits, io)
            }
            Request::SpiExchange { mosi, bits, mode } if port == P_SPI => {
                let _: &SpiMode = mode;
                self.spi_exchange(at, (*mosi, *bits), io)
            }
            _ => Response::None,
        }
    }
    // TRLC-LINKS: REQ-SIM-021
    fn halted(&self) -> bool {
        self.debug_hold
            || matches!(self.stop, Some(Stop::Breakpoint(_)))
            || self.strict_stop().is_some()
    }
    // TRLC-LINKS: REQ-SIM-013
    /// While a link-port transmitter holds a word that can cross to the other DSP (spec 03 §5),
    /// the two run interleaved at most one link word apart: adsp2146x `lp_tx_pending` gives the
    /// time of one 32-bit word on the 8-bit port (4 LCLK periods at the programmed LCKR, HWR
    /// ch. 5), so a word never reaches the other DSP after it has run past the word by more
    /// than one word time (times `link_lead_words`: 4 by default, 1 with `--exact`). Armed but
    /// empty DMA chains do not count, so idle links cost nothing. In exact mode
    /// (`link_lead_words` = 1) the bound holds whenever both DSPs run: a word can be written
    /// at any instruction, so the partner must already be within one word time when it is.
    fn lockstep_bound(&self) -> Option<Ps> {
        if self.in_reset {
            return None;
        }
        // shortest word time: 4 LCLK at LCLK = CCLK / 2 (the fastest LCKR)
        let shortest = (8 * sim_core::PS_PER_S).div_ceil(self.sharc.side.clock.hz.max(1));
        match self.per.lp_tx_pending() {
            Some(w) => Some(w * self.link_lead_words.max(1) as Ps),
            // exact mode: always, since a transmitter may start at any instruction
            None if self.link_lead_words <= 1 => Some(shortest),
            None => None,
        }
    }
    // TRLC-LINKS: REQ-SIM-021
    fn lockstep_ready(&self) -> bool {
        !self.in_reset
    }
    // TRLC-LINKS: REQ-SIM-013
    /// SPI-slave frames and link-port words are handled at their own time by the peripheral
    /// (adsp2146x `spi_slave_xfer_at` / `lp_receive_at`; the SPI and link ports run
    /// independently of the core, HWR ch. 5 and 15), even when the core is already inside one
    /// stalled instruction past them. The core is past such a call by at most the longest
    /// single instruction, an external-memory access with its waits: 400 ns covers it.
    fn late_tolerance(&self, kind: PortKind) -> Ps {
        match kind {
            PortKind::Spi | PortKind::Link => 400_000,
            _ => crate::cosim::LATE_CALL_PS,
        }
    }
    // TRLC-LINKS: REQ-SIM-021
    /// The overrun allowance for the statistics (`Stats::overrun`); lateness uses the exact
    /// `last_step_start`, except in reset. One SHARC instruction can stall on external
    /// memory, so the core can end past the asked time by that stall. In the external-port model (adsp2146x `ddr2_cost`, `arb_ext`) one
    /// access costs, in DDR2 clocks, a refresh wait (tRFC) + a row activate (tRP + tRCD) + CAS
    /// (CL + AL + 8 half-units), and waits behind every reservation of equal or higher rank
    /// (EPBR); with the register values the bound is set at run time and not visible from
    /// here, so until adsp2146x reports it this is a fixed 250 ns, and every run prints the
    /// largest overrun seen against it (the `overrun:` line), so a longer stall shows up.
    fn max_overrun(&self) -> Ps {
        250_000
    }
    // TRLC-LINKS: REQ-SIM-021
    /// The core's last step start (`sharc::mem::CoreSide::last_step_start`, exact in every
    /// tier): an overrun counts while that step started at or before the asked time, however
    /// long it stalled; none in reset.
    fn last_step_start(&self) -> Option<Ps> {
        (!self.in_reset).then(|| self.sharc.side.last_step_start())
    }
    // TRLC-LINKS: REQ-SIM-021
    fn port_by_name(&self, name: &str) -> Option<Port> {
        match name {
            "SPI" => Some(P_SPI),
            "SPIDS" => Some(P_SPIDS),
            "RESET" => Some(P_RESET),
            "READY" => Some(P_READY),
            "LINK0" => Some(link_port(0)),
            "LINK1" => Some(link_port(1)),
            n => n
                .strip_prefix("DAI")
                .and_then(|p| p.parse().ok())
                .map(dai_port),
        }
    }
    fn counters(&self) -> ChipCounters {
        ChipCounters {
            instructions: self.instructions,
            cycles: self.sharc.side.cycles,
        }
    }
    // TRLC-LINKS: REQ-SIM-020
    #[cfg(feature = "snapshot")]
    fn save(&self) -> Result<Vec<u8>, String> {
        crate::cosim::save_state(&(self.sharc.snapshot(), &self.sharc.breakpoints, self))
    }
    // TRLC-LINKS: REQ-SIM-020
    #[cfg(feature = "snapshot")]
    fn save_text(&self) -> Result<String, String> {
        let name = Chip::name(self);
        let core = crate::cosim::state_text(&format!("{name}.sharc"), &self.sharc.snapshot())?;
        Ok(core + &crate::cosim::state_text(name, self)?)
    }
    // TRLC-LINKS: REQ-SIM-020
    #[cfg(feature = "snapshot")]
    fn load(&mut self, data: &[u8]) -> Result<(), String> {
        type Saved = (
            sharc::exec::Snapshot,
            std::collections::BTreeSet<u32>,
            DspChip,
        );
        let (snap, bps, mut n): Saved = crate::cosim::load_state(data)?;
        std::mem::swap(&mut n.sharc, &mut self.sharc);
        n.sharc.restore(&snap);
        n.sharc.breakpoints = bps;
        *self = n;
        Ok(())
    }
    // TRLC-LINKS: REQ-SIM-020
    fn snapshot(&self) -> Option<Box<dyn Chip>> {
        let mut sharc = Sharc::new(self.sharc.side.clock.hz);
        sharc.restore(&self.sharc.snapshot());
        sharc.breakpoints = self.sharc.breakpoints.clone();
        sharc.strict = self.sharc.strict;
        Some(Box::new(DspChip {
            name: self.name.clone(),
            sharc,
            per: self.per.clone(),
            ready: self.ready,
            in_reset: self.in_reset,
            held_until: self.held_until,
            stop: self.stop.clone(),
            dai_use: self.dai_use.clone(),
            ready_level: self.ready_level,
            instructions: self.instructions,
            outputs: self.outputs.clone(),
            twi: self.twi.clone(),
            clocks: self.clocks.clone(),
            debug_hold: self.debug_hold,
            straps: self.straps.clone(),
            link_lead_words: self.link_lead_words,
            boot_rx: self.boot_rx.clone(),
            spi_slips: self.spi_slips.clone(),
            link_log: self.link_log.clone(),
            spi_frames: self.spi_frames,
            spi_late: self.spi_late,
            spi_recent: self.spi_recent.clone(),
            spi_nonzero: self.spi_nonzero.clone(),
            spi_log_from: self.spi_log_from,
            spi_log: self.spi_log.clone(),
        }))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
    // TRLC-LINKS: REQ-SIM-020
    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

#[cfg(test)]
mod readings;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cosim::{Board, NetKind, Pull};
    use crate::helix::Absent;
    use sharc_isa::{Addr, Cond, FormId, Insn, Kind, Move, MoveReg, Op, Target};

    fn enc(form: FormId, mv: Option<Move>, kind: Kind) -> u64 {
        let i = Insn {
            form,
            cond: Cond::TRUE,
            op: Op::None,
            mv: [mv, None],
            kind,
            reserved: 0,
        };
        i.encode().unwrap()
    }
    /// `Rn = DM(addr)` (type 14)
    fn load(r: u8, addr: u32) -> u64 {
        let mv = Move {
            pm: false,
            write: false,
            addr: Addr::Abs(addr),
            reg: MoveReg::Reg(sharc::Ureg::r(r)),
            lw: false,
        };
        enc(FormId::T14a, Some(mv), Kind::Plain)
    }
    fn jump(target: u32) -> u64 {
        let k = Kind::Branch {
            call: false,
            la: false,
            db: false,
            ci: false,
            els: false,
            target: Target::Abs(target),
        };
        enc(FormId::T8a, None, k)
    }

    fn li(r: u8, data: u32) -> u64 {
        enc(
            FormId::T17a,
            None,
            Kind::LoadImm {
                dst: sharc::Ureg::r(r),
                data,
            },
        )
    }
    /// The board's default ready line.
    fn ready_pin() -> DspPin {
        crate::wiring::BoardOptions::default().dsp_ready
    }
    fn store(r: u8, addr: u32) -> u64 {
        let mv = Move {
            pm: false,
            write: true,
            addr: Addr::Abs(addr),
            reg: MoveReg::Reg(sharc::Ureg::r(r)),
            lw: false,
        };
        enc(FormId::T14a, Some(mv), Kind::Plain)
    }

    /// A DSP on a board with its reset released at 10 us, running `prog` from 0x90000.
    pub(super) fn dsp_board(prog: &[u64]) -> (Board, crate::cosim::ChipId) {
        let mut b = Board::new();
        let d = b.add(Box::new(DspChip::new(
            "dsp",
            adsp2146x::Config::default(),
            ready_pin(),
        )));
        let ctl = b.add(Box::new(Absent::new("ctl")));
        let rst = b.get_mut::<Absent>(ctl).unwrap().declare("RESET");
        b.connect(
            "reset",
            NetKind::Wire(Pull::None),
            &[(ctl, rst), (d, P_RESET)],
        );
        b.power_on();
        b.with_chip(ctl, |_, io| io.drive(rst, 0, Some(false)));
        b.run_until(10 * sim_core::PS_PER_US);
        b.with_chip(ctl, |_, io| {
            io.drive(rst, 10 * sim_core::PS_PER_US, Some(true))
        });
        b.run_until(20 * sim_core::PS_PER_US);
        let c = b.get_mut::<DspChip>(d).unwrap();
        c.sharc.load_pm48(0x9_0000, prog).unwrap();
        c.sharc.core.sysctl |= sharc::regs::sysctl::IIVT;
        c.sharc.core.pc = 0x9_0000;
        c.sharc.core.idle = false;
        (b, d)
    }

    // TRLC-LINKS: REQ-SIM-031
    /// Spec 03 §3.1/§3.2: block lengths by tag, LSB-first word transmission, tag 0x3 rotation.
    #[test]
    fn boot_stream_frames() {
        let mut w: Vec<u32> = (0..0x180).map(|k| k as u32).collect();
        w.extend([0x4, 2, 0x8C100, 0xAAAA_5555, 2]); // init 32-bit, 2 words
        w.extend([0x3, 3, 0x2000, 0x1234_5678, 9]); // init 16-bit, 3 halfwords -> 2 words
        w.extend([0x1, 100, 0x9_0000]); // zero fill, no payload
        w.extend([0x0, 0, 0]);
        w.extend(0..384u32);
        let bytes: Vec<u8> = w.iter().flat_map(|x| x.to_be_bytes()).collect();
        let f = boot_frames(&bytes).unwrap();
        assert_eq!(f.len(), w.len() * 2);
        // word 1 = 1: frame 1 = rev16(1) = 0x8000, frame 2 = 0
        assert_eq!((f[2], f[3]), (0x8000, 0));
        // first tag 0x3 payload word, halves exchanged before sending
        let k = 2 * (0x180 + 5 + 3);
        assert_eq!(
            (f[k], f[k + 1]),
            ((0x1234u16).reverse_bits(), (0x5678u16).reverse_bits())
        );
        assert!(boot_frames(&bytes[..bytes.len() - 4]).is_err());
    }

    /// A master that reports each 16-bit frame at its last clock edge, as the host glue does.
    #[derive(Clone)]
    struct SpiMaster {
        now: Ps,
        next_end: Ps,
        period: Ps,
        /// Stamp frames with their start instead (the old, late delivery).
        stamp_start: bool,
    }
    impl Chip for SpiMaster {
        fn name(&self) -> &str {
            "master"
        }
        fn now(&self) -> Ps {
            self.now
        }
        fn run(&mut self, until: Ps, io: &mut Io<'_>) {
            let mode = SpiMode {
                cpol: true,
                cpha: true,
                lsb_first: false,
                hz: 20_400_000,
            };
            while self.next_end <= until {
                let req = Request::SpiExchange {
                    mosi: 0x1234,
                    bits: 16,
                    mode,
                };
                let at = self.next_end - if self.stamp_start { self.period } else { 0 };
                let _ = io.call(Port::new(PortKind::Spi, 0), at, &req);
                self.next_end += self.period;
            }
            self.now = until;
        }
        fn next_event(&self) -> Option<Ps> {
            Some(self.next_end)
        }
        fn input(&mut self, _: SignalIn<'_>, _io: &mut Io<'_>) {}
        crate::impl_chip_any!();
    }

    // TRLC-LINKS: REQ-SIM-013, REQ-SIM-021
    /// SPI frames at the spec 03 §2.1 run-time rate (16 bits at 20.4 MHz, 784 ns, shorter than a
    /// quantum) reach a running DSP at their own times: no synchronous call finds it ahead.
    #[test]
    fn spi_frames_at_20mhz_are_never_late() {
        // frames stamped at their end: never late; stamped at their start: the DSP has often
        // run past them (the defect this guards against), which the board reports
        assert!(spi_late_calls(false).is_empty());
        assert!(!spi_late_calls(true).is_empty());
    }

    fn spi_late_calls(stamp_start: bool) -> BTreeMap<(String, String), (u64, Ps)> {
        let mut b = Board::new();
        let m = b.add(Box::new(SpiMaster {
            now: 0,
            next_end: 30 * sim_core::PS_PER_US,
            period: 16 * sim_core::PS_PER_S / 20_400_000,
            stamp_start,
        }));
        let d = b.add(Box::new(DspChip::new(
            "dsp",
            adsp2146x::Config::default(),
            ready_pin(),
        )));
        let ctl = b.add(Box::new(Absent::new("ctl")));
        let rst = b.get_mut::<Absent>(ctl).unwrap().declare("RESET");
        b.connect(
            "reset",
            NetKind::Wire(Pull::None),
            &[(ctl, rst), (d, P_RESET)],
        );
        b.connect(
            "spi",
            NetKind::Channel,
            &[(m, Port::new(PortKind::Spi, 0)), (d, P_SPI)],
        );
        b.power_on();
        b.with_chip(ctl, |_, io| io.drive(rst, 0, Some(false)));
        b.run_until(10 * sim_core::PS_PER_US);
        b.with_chip(ctl, |_, io| {
            io.drive(rst, 10 * sim_core::PS_PER_US, Some(true))
        });
        b.run_until(20 * sim_core::PS_PER_US);
        {
            let c = b.get_mut::<DspChip>(d).unwrap();
            c.sharc.load_pm48(0x9_0000, &[jump(0x9_0000)]).unwrap();
            c.sharc.core.sysctl |= sharc::regs::sysctl::IIVT;
            c.sharc.core.pc = 0x9_0000;
            c.sharc.core.idle = false;
        }
        b.run_until(500 * sim_core::PS_PER_US);
        let c = b.get::<DspChip>(d).unwrap();
        assert!(c.spi_frames > 500, "frames {}", c.spi_frames);
        b.fabric.stats.late_calls.clone()
    }

    // TRLC-LINKS: REQ-SIM-110
    /// DAI1 carries a board clock, DAI2 nothing: only the first is a fight when the DSP drives both
    /// (SRU_PBEN0 fields 1 and 2 = HIGH).
    #[test]
    fn a_dsp_that_drives_a_board_clock_pin_fights() {
        let mut c = DspChip::new("dsp", adsp2146x::Config::default(), ready_pin());
        c.clocks = crate::wiring::DspClocks::default();
        assert!(c.clocks.frames.iter().any(|f| f.0 == 1));
        c.with_link(None, |p, l| p.iop_write(0x2478, 1 | 1 << 6, l));
        let spids = crate::wiring::BoardOptions::default().dsp_spids;
        let pins = c.driven_pins(spids).into_iter();
        let got: Vec<_> = pins.map(|p| (p.pin, p.fight.is_some())).collect();
        assert_eq!(
            got,
            [("DAI1".to_string(), true), ("DAI2".to_string(), false)]
        );
    }

    // TRLC-LINKS: REQ-SIM-017
    /// The ready FLAG pin as an input (FLGnO = 0) reads its net: the level another end drives,
    /// else the board pull (DS pin table: FLAG3-0 input after reset; PGR table A-5).
    #[test]
    fn ready_flag_input_reads_the_net() {
        for (pull, idle) in [(Pull::Up, 1), (Pull::Down, 0), (Pull::None, 1)] {
            let mut b = Board::new();
            let d = b.add(Box::new(DspChip::new(
                "dsp",
                adsp2146x::Config::default(),
                ready_pin(),
            )));
            let ctl = b.add(Box::new(Absent::new("ctl")));
            let rst = b.get_mut::<Absent>(ctl).unwrap().declare("RESET");
            let rdy = b.get_mut::<Absent>(ctl).unwrap().declare("READY");
            b.connect(
                "reset",
                NetKind::Wire(Pull::None),
                &[(ctl, rst), (d, P_RESET)],
            );
            b.connect("ready", NetKind::Wire(pull), &[(ctl, rdy), (d, P_READY)]);
            b.power_on();
            let us = sim_core::PS_PER_US;
            b.with_chip(ctl, |_, io| io.drive(rst, 0, Some(false)));
            b.run_until(10 * us);
            b.with_chip(ctl, |_, io| io.drive(rst, 10 * us, Some(true)));
            b.run_until(20 * us);
            let flag3 = |b: &Board| {
                let c = b.get::<DspChip>(d).unwrap();
                c.sharc.core.flags_read(&c.sharc.side) >> 6 & 1
            };
            assert_eq!(flag3(&b), idle, "{pull:?}: undriven");
            b.with_chip(ctl, |_, io| io.drive(rdy, 20 * us, Some(false)));
            b.run_until(30 * us);
            assert_eq!(flag3(&b), 0, "{pull:?}: driven low");
            b.with_chip(ctl, |_, io| io.drive(rdy, 30 * us, Some(true)));
            b.run_until(40 * us);
            assert_eq!(flag3(&b), 1, "{pull:?}: driven high");
            b.with_chip(ctl, |_, io| io.drive(rdy, 40 * us, None));
            b.run_until(50 * us);
            assert_eq!(flag3(&b), idle, "{pull:?}: released");
        }
    }

    // TRLC-LINKS: REQ-SIM-015, REQ-SIM-017
    /// Board straps hold DPI pins at their level across reset release.
    #[test]
    fn dpi_strap_after_reset() {
        let mut b = Board::new();
        let mut c = DspChip::new("dsp", adsp2146x::Config::default(), ready_pin());
        c.straps = vec![(14, false)];
        let d = b.add(Box::new(c));
        let ctl = b.add(Box::new(Absent::new("ctl")));
        let rst = b.get_mut::<Absent>(ctl).unwrap().declare("RESET");
        b.connect(
            "reset",
            NetKind::Wire(Pull::None),
            &[(ctl, rst), (d, P_RESET)],
        );
        b.power_on();
        b.with_chip(ctl, |_, io| io.drive(rst, 0, Some(false)));
        b.run_until(10 * sim_core::PS_PER_US);
        b.with_chip(ctl, |_, io| {
            io.drive(rst, 10 * sim_core::PS_PER_US, Some(true))
        });
        b.run_until(20 * sim_core::PS_PER_US);
        let c = b.get::<DspChip>(d).unwrap();
        assert!(!c.per.pin(adsp2146x::Port::Dpi, 14));
        assert!(c.per.pin(adsp2146x::Port::Dpi, 13));
    }

    // TRLC-LINKS: REQ-SIM-020
    /// A loop polling a plain peripheral register is fast-forwarded by the core on the board
    /// (the bus reports the read as pure).
    #[test]
    fn dsp_poll_loop_fast_forward() {
        let (mut b, d) = dsp_board(&[load(0, 0x2000), jump(0x9_0000)]);
        b.run_until(200 * sim_core::PS_PER_US);
        let c = b.get::<DspChip>(d).unwrap();
        assert!(c.sharc.stats.polled > 0, "nothing skipped");
        assert_eq!(c.sharc.core.pc & !1, 0x9_0000 & !1);
    }

    // TRLC-LINKS: REQ-SIM-012
    /// A PLL programmed by the core (HWR Listing 23-2 order: PLLM/PLLD with DIVEN, bypass,
    /// bypass exit) changes the core clock on the board.
    #[test]
    fn core_pmctl_writes_change_cclk() {
        let prog = [
            li(2, 0x212),
            store(2, 0x2000),
            li(2, 0x8012),
            store(2, 0x2000),
            li(2, 0x0012),
            store(2, 0x2000),
            jump(0x9_0006),
        ];
        let (mut b, d) = dsp_board(&prog);
        b.run_until(40 * sim_core::PS_PER_US);
        let c = b.get::<DspChip>(d).unwrap();
        assert_eq!(c.per.cclk_hz(), 450_000_000, "{}", c.per.clock_report());
        assert_eq!(c.sharc.side.clock.hz, 450_000_000);
    }

    // TRLC-LINKS: REQ-SIM-003, REQ-SIM-009
    /// The board charges DDR2 waits from the external port model (adsp2146x `ext_core_time`)
    /// to the core: a loop of external reads shows memory stalls in the profiler.
    #[test]
    fn ddr2_reads_stall_the_core() {
        const CODE: u32 = 0x9_0000;
        const EXT: u32 = 0x20_0000;
        let prog = [
            load(0, EXT),
            load(1, EXT + 0x2000),
            load(2, EXT + 0x4001),
            jump(CODE),
        ];
        let mut b = Board::new();
        let d = b.add(Box::new(DspChip::new(
            "dsp",
            adsp2146x::Config::default(),
            ready_pin(),
        )));
        let ctl = b.add(Box::new(Absent::new("ctl")));
        let rst = b.get_mut::<Absent>(ctl).unwrap().declare("RESET");
        b.connect(
            "reset",
            NetKind::Wire(Pull::None),
            &[(ctl, rst), (d, P_RESET)],
        );
        b.power_on();
        b.with_chip(ctl, |_, io| io.drive(rst, 0, Some(false)));
        b.run_until(10 * sim_core::PS_PER_US);
        b.with_chip(ctl, |_, io| {
            io.drive(rst, 10 * sim_core::PS_PER_US, Some(true))
        });
        b.run_until(20 * sim_core::PS_PER_US);
        let prof = {
            let c = b.get_mut::<DspChip>(d).unwrap();
            assert!(!c.in_reset);
            c.sharc.load_pm48(CODE, &prog).unwrap();
            c.sharc.core.sysctl |= sharc::regs::sysctl::IIVT;
            c.sharc.core.pc = CODE;
            c.sharc.core.idle = false; // out of the boot kernel's wait
            sharc::profile::Profiler::attach(&mut c.sharc, None, None)
        };
        b.run_until(60 * sim_core::PS_PER_US);
        let p = prof.lock().unwrap();
        let mem: u64 = p.per_pc.values().map(|c| c.mem).sum();
        let total: u64 = p.per_pc.values().map(|c| c.total).sum();
        eprintln!("memory stalls {mem} of {total} cycles");
        assert!(total > 1000, "core ran ({total} cycles)");
        assert!(mem > total / 10, "memory stalls {mem} of {total} cycles");
    }

    /// A DSP board whose DDR2 bank 0 was powered up by the core with the HWR listings' timings
    /// (CL 4, AL 0, tRCD 4, tRP 4, 8 banks, 512 columns; refresh every 7.8 us at 225 MHz,
    /// tRFC 128 ns); DDR2CTL0 without its power-up bit.
    fn ddr2_board() -> (Board, crate::cosim::ChipId, u32) {
        let regs = Adsp2146x::new(adsp2146x::Config::default());
        let c0 = (2 << 2) | (1 << 5) | (1 << 16);
        let mut setup = vec![];
        for (n, v) in [
            ("EPCTL", 0xF0 | 1),
            ("DDR2CTL1", (4 << 12) | (4 << 5) | 9),
            ("DDR2CTL2", (4 << 4) | 2),
            ("DDR2RRC", (29 << 21) | 1755),
            ("DDR2CTL0", c0 | (1 << 15)),
        ] {
            setup.push(li(0, v));
            setup.push(store(0, regs.reg_addr(n).unwrap()));
        }
        setup.push(jump(0x9_0000 + setup.len() as u32));
        let (mut b, d) = dsp_board(&setup);
        b.run_until(300 * sim_core::PS_PER_US);
        assert!(
            b.get::<DspChip>(d).unwrap().per.ddr2_ready(),
            "DDR2 powered up"
        );
        (b, d, c0)
    }

    /// The listings' code from `I8`/`M8` set-up on: DDR2CTL0 = `ctl0`, a NOP (HWR 4-171 item
    /// 7), `I0 = 0x200000, M0 = step, I8 = 0xB8000, M8 = 1`, then `LCNTR = 1024, DO (PC, 1 +
    /// nops) UNTIL LCE; R0 = DM(I0,M0), PM(I8,M8) = R0;` and `nops` NOPs. Returns the program
    /// and the index of the loop body.
    fn ddr2_listing_prog(ctl0: u32, step: u32, nops: usize) -> (Vec<u64>, u32) {
        let regs = Adsp2146x::new(adsp2146x::Config::default());
        let li_u =
            |u: sharc::Ureg, data: u32| enc(FormId::T17a, None, Kind::LoadImm { dst: u, data });
        // DM(I0, M0) read or PM(I8, M8) write of R0
        let mv = |pm: bool, i: u8| Move {
            pm,
            write: pm,
            addr: Addr::Post { i, m: i },
            reg: MoveReg::Reg(sharc::Ureg::r(0)),
            lw: false,
        };
        let dual = Insn {
            form: FormId::T1a,
            cond: Cond::TRUE,
            op: Op::None,
            mv: [Some(mv(false, 0)), Some(mv(true, 8))],
            kind: Kind::Plain,
            reserved: 0,
        };
        let count = Some(sharc_isa::insn::LoopCount::Imm(1024));
        let rel = 1 + nops as i32;
        let mut prog = vec![
            li(0, ctl0),
            store(0, regs.reg_addr("DDR2CTL0").unwrap()),
            enc(FormId::T21a, None, Kind::Nop),
            li_u(sharc::Ureg::i(0), 0x20_0000),
            li_u(sharc::Ureg::m(0), step),
            li_u(sharc::Ureg::i(8), 0xB_8000),
            li_u(sharc::Ureg::m(8), 1),
            enc(
                FormId::T12a,
                None,
                Kind::Do {
                    count,
                    term: Cond::LCE,
                    rel,
                },
            ),
            dual.encode().unwrap(),
        ];
        let body = prog.len() as u32 - 1;
        prog.extend(std::iter::repeat_n(
            enc(FormId::T21a, None, Kind::Nop),
            nops,
        ));
        (prog, body)
    }

    /// Core cycles of HWR Listings 4-8..4-13 (4-149..4-152) run on the board: 1024
    /// `R0 = DM(I0,M0), PM(I8,M8) = R0;` from DDR2 to internal memory, each followed by
    /// `nops` NOPs, in a `LCNTR = 1024, DO (PC, 1 + nops) UNTIL LCE` loop as in the listings (a
    /// loop, not unrolled code: the instruction cache holds the body, so the PM data write
    /// costs no fetch cycle), with DDR2OPT and DDR2MODIFY = 1 when `opt`.
    fn ddr2_listing_cycles(opt: bool, step: u32, nops: usize) -> u64 {
        const CODE: u32 = 0x9_1000;
        let (mut b, d, c0) = ddr2_board();
        let ctl0 = c0 | if opt { (1 << 27) | (1 << 28) } else { 0 };
        let (mut prog, body) = ddr2_listing_prog(ctl0, step, nops);
        let (first, last) = (CODE + body, CODE + prog.len() as u32);
        prog.push(jump(last));
        let prof = {
            let c = b.get_mut::<DspChip>(d).unwrap();
            c.sharc.load_pm48(CODE, &prog).unwrap();
            c.sharc.core.pc = CODE;
            sharc::profile::Profiler::attach(&mut c.sharc, None, None)
        };
        b.run_until(600 * sim_core::PS_PER_US);
        let c = b.get::<DspChip>(d).unwrap();
        assert_eq!(c.sharc.core.pc, last, "the reads ran to their end");
        assert_eq!(c.per.cclk_hz(), 2 * c.per.ep_clk_hz());
        let p = prof.lock().unwrap();
        (first..last)
            .filter_map(|a| p.per_pc.get(&a))
            .map(|c| c.total)
            .sum()
    }

    // TRLC-LINKS: REQ-SIM-010
    /// The core's DDR2 reads on the board reproduce the HWR read-optimisation listings to
    /// within 5 %: DDR2OPT gains only on back-to-back reads (HWR 4-101). (The same body
    /// unrolled is not back to back: an instruction with a PM data access that misses the
    /// instruction cache takes a cycle more, PGR 4-80..4-84, so DDR2OPT gains nothing there.)
    #[test]
    fn ddr2_read_optimisation_listings_on_the_core() {
        for (name, opt, step, nops, hwr) in [
            ("4-8", true, 1, 0, 1070.0),
            ("4-9", true, 1, 1, 11794.0),
            ("4-10", true, 2, 0, 11269.0),
            ("4-11", false, 1, 0, 5655.0),
            ("4-12", false, 1, 1, 11272.0),
            ("4-13", false, 2, 0, 10249.0),
        ] {
            // core to DDR2 clock ratio 2:1
            let got = ddr2_listing_cycles(opt, step, nops) as f64 / 2.0;
            let err = (got - hwr) / hwr;
            eprintln!(
                "Listing {name}: {got:.0} DDR2 clocks (HWR {hwr}, {:+.1} %)",
                100.0 * err
            );
            assert!(err.abs() < 0.05, "Listing {name}: {got} vs {hwr}");
        }
    }

    // TRLC-LINKS: REQ-SIM-013
    #[test]
    fn a_stalled_ddr2_instruction_is_not_a_late_input() {
        // DDR2 loads at row misses stall single instructions past the asked time; an edge on a
        // DAI pin during such a stall arrives while that instruction runs (it started at or
        // before the asked time, `Chip::last_step_start`): not late, with no allowance
        #[derive(Clone)]
        struct Edges {
            now: Ps,
            level: bool,
        }
        impl Chip for Edges {
            fn name(&self) -> &str {
                "edges"
            }
            fn now(&self) -> Ps {
                self.now
            }
            fn run(&mut self, until: Ps, io: &mut Io<'_>) {
                // an edge 1 ps after the start of every 100 ns step
                let t = self.now / 100_000 * 100_000 + 1;
                if t > self.now && t <= until {
                    self.level = !self.level;
                    io.drive(Port::pin(0), t, Some(self.level));
                }
                self.now = until;
            }
            fn next_event(&self) -> Option<Ps> {
                Some(self.now)
            }
            fn input(&mut self, _: SignalIn<'_>, _: &mut Io<'_>) {}
            crate::impl_chip_any!();
        }
        const EXT: u32 = 0x20_0000;
        let prog = [
            load(0, EXT),
            load(1, EXT + 0x2000),
            load(2, EXT + 0x4001),
            load(3, EXT + 0x6003),
            jump(0x9_0000),
        ];
        let (mut b, d) = dsp_board(&prog);
        // the edges start at the board's time (the DSP ran out of reset already)
        let e = b.add(Box::new(Edges {
            now: 20 * sim_core::PS_PER_US,
            level: false,
        }));
        b.connect(
            "dai",
            NetKind::Wire(Pull::None),
            &[(d, dai_port(1)), (e, Port::pin(0))],
        );
        b.quantum = crate::cosim::LATE_CALL_PS;
        b.run_until(60 * sim_core::PS_PER_US);
        let ov = b.fabric.stats.overrun[d].0;
        assert!(
            ov > crate::cosim::LATE_CALL_PS,
            "a stall longer than the 100 ns default allowance ({ov} ps)"
        );
        assert_eq!(b.fabric.stats.late_signals, 0, "largest overrun {ov} ps");
    }

    // TRLC-LINKS: REQ-SIM-009
    /// `--exact` sets the core strict: a PGR loop rule with undefined hardware behaviour (here a
    /// JUMP among the last three instructions of a counter loop, PGR 4-55) stops the board; a
    /// non-strict core only reports it and runs on.
    #[test]
    fn strict_core_stops_the_board_on_a_loop_rule() {
        let nop = enc(FormId::T21a, None, Kind::Nop);
        let do_lce = enc(
            FormId::T12a,
            None,
            Kind::Do {
                count: Some(sharc_isa::insn::LoopCount::Imm(3)),
                term: Cond::LCE,
                rel: 4,
            },
        );
        // 0: LCNTR = 3, DO 4 UNTIL LCE; 1, 2: NOP; 3: JUMP 4 (in the last three); 4: NOP; 5: park
        let prog = [do_lce, nop, nop, jump(0x9_0004), nop, jump(0x9_0005)];
        let t = 200 * sim_core::PS_PER_US;
        for strict in [false, true] {
            let (mut b, d) = dsp_board(&prog);
            b.get_mut::<DspChip>(d).unwrap().sharc.strict = strict;
            let r = b.run_until(t);
            let c = b.get::<DspChip>(d).unwrap();
            assert_eq!(c.loop_violations(), 1, "strict {strict}");
            if strict {
                assert_eq!(r, crate::cosim::StopReason::Halted(d));
                assert!(c.strict_stop().is_some_and(|m| m.contains("PGR 4-55")));
                assert!(b.now() < t);
                // and a board snapshot keeps the core strict
                let s = b.snapshot().unwrap();
                assert!(s.get::<DspChip>(d).unwrap().sharc.strict);
            } else {
                assert_eq!(r, crate::cosim::StopReason::Time);
                assert!(c.strict_stop().is_none());
            }
        }
    }
}
