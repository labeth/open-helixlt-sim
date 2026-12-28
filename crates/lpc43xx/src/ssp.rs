// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! SSP0/SSP1 synchronous serial ports (UM10503 ch. 41; ARM PL022-compatible).
//!
//! Master mode: each TX FIFO entry is shifted out in (DSS + 1) bit times at
//! PCLK / (CPSDVSR x (SCR + 1)) (§41.6.1, §41.6.5); at the end of the frame the peer's word is
//! pushed into the RX FIFO. The peer exchange is called with `at` = the frame's first clock
//! edge. Slave mode: the board's master calls [`Ssp::slave_exchange`].
//! Hardware SSEL: asserted at the start of a burst and released when the TX FIFO runs empty;
//! in SPI format with CPHA = 0 it is pulsed between frames (§41.7.1.2).
//!
//! Interrupts (Table 977): RX FIFO half full, TX FIFO half empty, RX time-out (RX FIFO not
//! empty, not read for 32 bit periods), RX overrun. DMA (PL022 TRM 2.4.6): RX SREQ while not
//! empty, BREQ at >= 4 entries; TX SREQ while not full, BREQ at <= 4 entries.
//! Microwire format: reported as not modelled.
//!
//! Pads (UM10503 §16.2, Table 188): the port reaches the bus only through pins muxed to its
//! signals. The chip glue sets [`SspPins`] from the SCU: without SCK and MOSI on a pin the peer
//! sees no frame; without MISO on a pin with the input buffer enabled (EZI = 1) the port
//! receives 0 (the same choice as the GPIO input, docs/open-questions.md). Loopback (LBM) is
//! internal and needs no pins.

use crate::bus::{flag_bits, lane_read, Access, Peripheral};
use crate::diag::Diag;
use sim_core::signal::{SpiMode, SpiPeer};
use sim_core::{Ps, PS_PER_S};
use std::collections::VecDeque;

const FIFO: usize = 8;

/// A predicted stretch of back-to-back frames (see `Lpc4350::ssp_burst_preview`).
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct SspBurst {
    /// Start of the first frame (the frame being shifted, if any, is the first).
    pub first_at: Ps,
    /// Frame period if the frames run back to back.
    pub frame_ps: Ps,
    pub bits: u8,
    pub mode: SpiMode,
    /// SSEL pulses between frames (SPI format, CPHA = 0).
    pub ssel_per_frame: bool,
    /// MOSI words in wire order.
    pub tx: Vec<u16>,
    /// Indexes into `tx` where a new GPDMA linked-list item starts (the firmware may rewrite
    /// later buffers; a cautious caller stops at the first boundary).
    pub descriptor_starts: Vec<usize>,
}

/// Which of the port's signals reach a pad (set by the chip glue from the SCU).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct SspPins {
    /// SCK and MOSI are muxed to a pin (outputs: EZI not needed).
    pub out: bool,
    /// MISO is muxed to a pin whose input buffer is enabled (EZI = 1).
    pub miso: bool,
    /// SSEL is muxed to a pin (hardware chip select reaches the bus).
    pub ssel: bool,
}

impl SspPins {
    /// Everything routed (a stand-alone port with no SCU).
    pub const ALL: SspPins = SspPins {
        out: true,
        miso: true,
        ssel: true,
    };
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Replay {
    tx: VecDeque<u16>,
    rx: VecDeque<u16>,
    used: usize,
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Ssp {
    pub n: u8,
    #[cfg_attr(
        feature = "snapshot",
        serde(deserialize_with = "sim_core::snap::leak_str")
    )]
    name: sim_core::StaticStr,
    pclk: Option<u64>,
    cr0: u32,
    cr1: u32,
    cpsr: u32,
    imsc: u32,
    ror: bool,
    rt: bool,
    dmacr: u32,
    tx: VecDeque<u16>,
    rx: VecDeque<u16>,
    /// Frame in progress: (word, start, end).
    shifting: Option<(u16, Ps, Ps)>,
    selected: bool,
    last_rx_activity: Ps,
    /// Earliest start of the next frame when idle (time of the DR write or of enabling).
    ready_at: Ps,
    /// Frames exchanged (statistics).
    pub frames: u64,
    /// Burst replay: predicted MOSI words and the peer's MISO answers (see `burst_commit`).
    replay: Option<Replay>,
    breaks: Vec<(Ps, usize)>,
    #[cfg_attr(feature = "snapshot", serde(default = "all_pins"))]
    pins: SspPins,
    /// The unrouted-pin diagnostic was given for the current `pins`.
    #[cfg_attr(feature = "snapshot", serde(default))]
    pins_warned: bool,
    diag: Diag,
}

// TRLC-LINKS: REQ-SIM-017
#[cfg(feature = "snapshot")]
fn all_pins() -> SspPins {
    SspPins::ALL
}

impl Ssp {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(n: u8, diag: Diag) -> Self {
        Ssp {
            n,
            name: if n == 0 { "SSP0" } else { "SSP1" },
            pclk: None,
            cr0: 0,
            cr1: 0,
            cpsr: 0,
            imsc: 0,
            ror: false,
            rt: false,
            dmacr: 0,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            shifting: None,
            selected: false,
            last_rx_activity: 0,
            ready_at: 0,
            frames: 0,
            replay: None,
            breaks: vec![],
            pins: SspPins::ALL,
            pins_warned: false,
            diag,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self) {
        let (pclk, n, d, pins) = (self.pclk, self.n, self.diag.clone(), self.pins);
        *self = Ssp::new(n, d);
        self.pclk = pclk;
        self.pins = pins;
    }
    // TRLC-LINKS: REQ-SIM-017
    /// Pad routing of the port's signals (the SCU is outside this block).
    pub fn set_pins(&mut self, p: SspPins) {
        if p != self.pins {
            self.pins = p;
            self.pins_warned = false;
        }
    }
    // TRLC-LINKS: REQ-SIM-017
    pub fn pins(&self) -> SspPins {
        self.pins
    }
    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-009
    fn warn_pins(&mut self, at: Ps) {
        if self.pins_warned {
            return;
        }
        self.pins_warned = true;
        let n = self.n;
        let msg = if !self.pins.out {
            format!("frame shifted but no pin carries SSP{n}_SCK and SSP{n}_MOSI: the bus sees nothing, MISO reads 0")
        } else {
            format!("frame shifted but no pin with EZI = 1 carries SSP{n}_MISO: MISO reads 0")
        };
        self.diag.misuse(at, self.name, msg);
    }
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-012
    pub fn set_pclk(&mut self, hz: Option<u64>) {
        self.pclk = hz;
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn bits(&self) -> u8 {
        ((self.cr0 & 0xF) + 1) as u8
    }
    // TRLC-LINKS: REQ-SIM-008
    fn enabled(&self) -> bool {
        self.cr1 & 2 != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn master(&self) -> bool {
        self.cr1 & 4 == 0
    }
    // TRLC-LINKS: REQ-SIM-008
    fn mask(&self) -> u16 {
        ((1u32 << self.bits()) - 1) as u16
    }
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-012
    /// Serial clock in Hz (master).
    pub fn bit_hz(&self) -> Option<u64> {
        let cps = (self.cpsr & 0xFE) as u64;
        if cps == 0 {
            return None;
        }
        Some(self.pclk? / (cps * (((self.cr0 >> 8) & 0xFF) as u64 + 1)))
    }
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-012
    fn bit_ps(&self) -> Option<Ps> {
        self.bit_hz().map(|f| PS_PER_S / f)
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn mode(&self) -> SpiMode {
        SpiMode {
            cpol: self.cr0 & 0x40 != 0,
            cpha: self.cr0 & 0x80 != 0,
            lsb_first: false,
            hz: self.bit_hz().unwrap_or(0),
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    fn frame_format(&self) -> u32 {
        (self.cr0 >> 4) & 3
    }

    // ---------------------------------------------------------------- status and requests

    // TRLC-LINKS: REQ-SIM-008
    fn sr(&self) -> u32 {
        let busy = self.shifting.is_some() || !self.tx.is_empty() && self.enabled();
        flag_bits(&[
            self.tx.is_empty(),
            self.tx.len() < FIFO,
            !self.rx.is_empty(),
            self.rx.len() >= FIFO,
            busy,
        ])
    }
    // TRLC-LINKS: REQ-SIM-008
    fn ris(&self) -> u32 {
        flag_bits(&[
            self.ror,
            self.rt,
            self.rx.len() >= FIFO / 2,
            self.tx.len() <= FIFO / 2,
        ])
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        self.ris() & self.imsc != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn dma_rx_sreq(&self) -> bool {
        self.dmacr & 1 != 0 && !self.rx.is_empty()
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn dma_rx_breq(&self) -> bool {
        self.dmacr & 1 != 0 && self.rx.len() >= FIFO / 2
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn dma_tx_sreq(&self) -> bool {
        self.dmacr & 2 != 0 && self.tx.len() < FIFO
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn dma_tx_breq(&self) -> bool {
        self.dmacr & 2 != 0 && self.tx.len() <= FIFO / 2
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Hardware SSEL state (true = asserted).
    pub fn ssel(&self) -> bool {
        self.selected
    }

    // ---------------------------------------------------------------- time

    // TRLC-LINKS: REQ-SIM-011
    pub fn next_event(&self) -> Option<Ps> {
        let mut t = self.shifting.map(|s| s.2);
        if !self.rx.is_empty() && !self.rt {
            if let Some(b) = self.bit_ps() {
                let rt = self.last_rx_activity + 32 * b;
                t = Some(t.map_or(rt, |t| t.min(rt)));
            }
        }
        if t.is_none() && self.can_start() {
            t = Some(self.ready_at);
        }
        t
    }

    // TRLC-LINKS: REQ-SIM-011
    fn can_start(&self) -> bool {
        self.running_master() && self.frame_waiting() && self.bit_ps().is_some()
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Enabled (CR1.SSE) as a master (CR1.MS = 0).
    fn running_master(&self) -> bool {
        self.enabled() && self.master()
    }

    // TRLC-LINKS: REQ-SIM-017
    /// The SSP's MOSI/SCK and MISO pins are routed to it.
    fn pins_routed(&self) -> bool {
        self.pins.out && self.pins.miso
    }

    // TRLC-LINKS: REQ-SIM-011
    /// No frame is being shifted and the TX FIFO holds one.
    fn frame_waiting(&self) -> bool {
        self.shifting.is_none() && !self.tx.is_empty()
    }

    // TRLC-LINKS: REQ-SIM-011
    /// Run frames due by `now`; `peer` is the device on the bus (None = nothing connected,
    /// MISO reads all ones).
    pub fn advance<'p>(&mut self, now: Ps, mut peer: Option<&mut (dyn SpiPeer + 'p)>) {
        loop {
            let more = match self.shifting {
                Some((_, _, end)) if end > now => false,
                Some(f) => {
                    self.finish_frame(f, peer.as_deref_mut());
                    self.start_frame(f.2, peer.as_deref_mut());
                    true
                }
                None => self.start_due(now, peer.as_deref_mut()),
            };
            if !more {
                break;
            }
        }
        self.check_rx_timeout(now);
    }

    // TRLC-LINKS: REQ-SIM-011
    /// Start a waiting frame due by `now`: as soon as the FIFO has data (time of the write or
    /// later). True if a frame is now being shifted.
    fn start_due<'p>(&mut self, now: Ps, peer: Option<&mut (dyn SpiPeer + 'p)>) -> bool {
        if !(self.can_start() && self.ready_at <= now) {
            return false;
        }
        self.start_frame(self.ready_at, peer);
        self.shifting.is_some()
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The frame `(w, start, end)` has been shifted: exchange it with the peer (or the replay,
    /// or loop it back), receive MISO, and end the selection after the last frame or after
    /// every frame when SSEL is pulsed.
    fn finish_frame<'p>(
        &mut self,
        (w, start, end): (u16, Ps, Ps),
        mut peer: Option<&mut (dyn SpiPeer + 'p)>,
    ) {
        self.shifting = None;
        let lbm = self.cr1 & 1 != 0;
        if !lbm && !self.pins_routed() {
            self.warn_pins(start);
        }
        let replayed = (self.replay.is_some() && !lbm)
            .then(|| self.replay_frame(start, w))
            .flatten();
        let miso = self.frame_miso((w, start), (lbm, replayed), peer.as_deref_mut());
        self.frames += 1;
        self.push_rx(end, miso);
        self.end_selection(end, lbm || replayed.is_some(), peer);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// After a frame ending at `end`: the selection ends after the last frame, or after every
    /// frame when SSEL is pulsed. The peer sees it unless the frame was `quiet` (loopback or
    /// replayed) or SSEL is not routed.
    fn end_selection<'p>(&mut self, end: Ps, quiet: bool, peer: Option<&mut (dyn SpiPeer + 'p)>) {
        if !(self.tx.is_empty() || self.ssel_per_frame()) {
            return;
        }
        if !quiet && self.pins.ssel {
            if let Some(p) = peer {
                p.select(end, false);
            }
        }
        self.selected = false;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Assert SSEL at `at` for the first frame of a selection (the peer sees it unless in
    /// loopback, replaying, or SSEL is not routed).
    fn begin_selection<'p>(&mut self, at: Ps, peer: Option<&mut (dyn SpiPeer + 'p)>) {
        if self.selected {
            return;
        }
        self.selected = true;
        if self.cr1 & 1 != 0 || self.replay.is_some() || !self.pins.ssel {
            return;
        }
        if let Some(p) = peer {
            p.select(at, true);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// MISO of frame `(w, start)`: MOSI in loopback, 0 without a routed MISO pin, else the
    /// replayed word, the peer's answer, or all ones with nothing connected.
    fn frame_miso<'p>(
        &mut self,
        (w, start): (u16, Ps),
        (lbm, replayed): (bool, Option<u16>),
        peer: Option<&mut (dyn SpiPeer + 'p)>,
    ) -> u16 {
        if lbm {
            return w;
        }
        if !self.pins.out {
            return 0;
        }
        let m = match (replayed, peer) {
            (Some(m), _) => m,
            (None, Some(p)) => {
                (p.exchange(sim_core::signal::SpiWord {
                    at: start,
                    mosi: w as u32,
                    bits: self.bits(),
                    mode: self.mode(),
                }) & self.mask() as u32) as u16
            }
            (None, None) => self.mask(),
        };
        if self.pins.miso {
            m
        } else {
            0
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// RX timeout: data in the RX FIFO untouched for 32 bit times sets RTRIS.
    fn check_rx_timeout(&mut self, now: Ps) {
        if self.rx.is_empty() || self.rt {
            return;
        }
        if let Some(b) = self.bit_ps() {
            if now >= self.last_rx_activity + 32 * b {
                self.rt = true;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-011
    fn start_frame<'p>(&mut self, at: Ps, peer: Option<&mut (dyn SpiPeer + 'p)>) {
        if !self.can_start() {
            return;
        }
        if self.frame_format() == 2 {
            self.diag
                .unimpl(at, self.name, "Microwire frame format not modelled");
        }
        let w = self.tx.pop_front().unwrap();
        let b = self.bit_ps().unwrap();
        self.begin_selection(at, peer);
        self.shifting = Some((w, at, at + b * self.bits() as u64));
    }

    // TRLC-LINKS: REQ-SIM-011
    /// MISO for a frame from the installed replay, or None (replay over or broken).
    fn replay_frame(&mut self, start: Ps, w: u16) -> Option<u16> {
        let mask = self.mask();
        let r = self.replay.as_mut()?;
        match r.tx.pop_front() {
            Some(e) if e == w => {
                r.used += 1;
                let m = r.rx.pop_front().unwrap_or(mask);
                if r.tx.is_empty() {
                    self.replay = None;
                }
                Some(m & mask)
            }
            _ => {
                // The firmware changed the stream: the rest goes to the real peer.
                self.breaks.push((start, r.used));
                self.diag.info(
                    start,
                    self.name,
                    format!("burst replay broken after {} words", r.used),
                );
                self.replay = None;
                None
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-011
    /// Words still to come on the wire: the frame being shifted, then the TX FIFO.
    /// (The chip appends what the GPDMA will feed.) Returns (first frame start, words).
    pub fn burst_head(&self, now: Ps) -> Option<(Ps, Vec<u16>)> {
        let running = self.running_master() && self.cr1 & 1 == 0;
        if !running || self.bit_ps().is_none() || !self.pins_routed() {
            return None;
        }
        let mut v = vec![];
        let first = match self.shifting {
            Some((w, start, _)) => {
                v.push(w);
                start
            }
            None => self.ready_at.max(now),
        };
        v.extend(self.tx.iter().copied());
        Some((first, v))
    }
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-012
    pub fn frame_ps(&self) -> Option<Ps> {
        self.bit_ps().map(|b| b * self.bits() as u64)
    }
    // TRLC-LINKS: REQ-SIM-008
    /// SSEL is pulsed between frames (SPI, CPHA = 0).
    pub fn ssel_per_frame(&self) -> bool {
        self.frame_format() == 0 && self.cr0 & 0x80 == 0
    }
    // TRLC-LINKS: REQ-SIM-011
    /// Install a replay: the next frames take MISO from `rx` while their MOSI equals `tx`.
    pub fn burst_commit(&mut self, tx: Vec<u16>, rx: Vec<u16>) {
        self.replay = (!tx.is_empty()).then(|| Replay {
            tx: tx.into(),
            rx: rx.into(),
            used: 0,
        });
    }
    // TRLC-LINKS: REQ-SIM-011
    pub fn burst_active(&self) -> bool {
        self.replay.is_some()
    }
    // TRLC-LINKS: REQ-SIM-011
    /// (frame start, replay words consumed) for each broken replay since the last call.
    pub fn take_burst_breaks(&mut self) -> Vec<(Ps, usize)> {
        std::mem::take(&mut self.breaks)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn push_rx(&mut self, at: Ps, w: u16) {
        if self.rx.len() >= FIFO {
            self.ror = true; // RX overrun: the new frame is lost (PL022)
        } else {
            self.rx.push_back(w);
        }
        self.last_rx_activity = at;
        self.rt = false;
    }

    // TRLC-LINKS: REQ-SIM-011
    /// Slave mode: the external master clocks one frame. Returns MISO (the TX FIFO head, or 0
    /// on underrun) and pushes MOSI into the RX FIFO.
    pub fn slave_exchange(&mut self, at: Ps, mosi: u16) -> u16 {
        if !self.enabled() || self.master() {
            return 0xFFFF;
        }
        let out = if self.cr1 & 8 != 0 {
            0xFFFF
        } else {
            self.tx.pop_front().unwrap_or(0)
        };
        self.push_rx(at, mosi & self.mask());
        out
    }
}

/// A register read handler: (the block, the access time) -> value.
type ReadFn = fn(&mut Ssp, Ps) -> u32;
/// A register write handler: (the block, the access time, value).
type WriteFn = fn(&mut Ssp, Ps, u32);

/// Readable registers by word offset (UM10503 §41.6). ICR (0x20) reads as 0.
const READS: [(u32, ReadFn); 10] = [
    (0x00, |s, _| s.cr0),
    (0x04, |s, _| s.cr1),
    (0x08, Ssp::read_dr),
    (0x0C, |s, _| s.sr()),
    (0x10, |s, _| s.cpsr),
    (0x14, |s, _| s.imsc),
    (0x18, |s, _| s.ris()),
    (0x1C, |s, _| s.ris() & s.imsc),
    (0x20, |_, _| 0),
    (0x24, |s, _| s.dmacr),
];

/// Writable registers by word offset (UM10503 §41.6).
const WRITES: [(u32, WriteFn); 7] = [
    (0x00, Ssp::write_cr0),
    (0x04, Ssp::write_cr1),
    (0x08, Ssp::write_dr),
    (0x10, Ssp::write_cpsr),
    (0x14, |s, _, v| s.imsc = v & 0xF),
    (0x20, Ssp::write_icr),
    (0x24, |s, _, v| s.dmacr = v & 3),
];

impl Ssp {
    // TRLC-LINKS: REQ-SIM-008
    /// DR read: pops the RX FIFO (0 when empty) and restarts the RX timeout.
    fn read_dr(&mut self, now: Ps) -> u32 {
        let v = self.rx.pop_front().unwrap_or(0) as u32;
        self.last_rx_activity = now;
        self.rt = false;
        v
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    fn write_cr0(&mut self, now: Ps, value: u32) {
        self.cr0 = value & 0xFFFF;
        if self.cr0 & 0xF < 3 {
            self.diag.misuse(
                now,
                self.name,
                "CR0.DSS < 3 (fewer than 4 bits) is reserved",
            );
        }
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// CR1: disabling ends the selection; enabling starts the frame timing at `now`.
    fn write_cr1(&mut self, now: Ps, value: u32) {
        let old = self.cr1;
        self.cr1 = value & 0xF;
        if old & 2 != 0 && self.cr1 & 2 == 0 {
            self.selected = false;
        }
        if old & 2 == 0 && self.cr1 & 2 != 0 {
            self.ready_at = now;
            self.diag.info(
                now,
                self.name,
                format!(
                    "enabled: {:?} Hz, {} bits, CR0 {:#x}",
                    self.bit_hz(),
                    self.bits(),
                    self.cr0
                ),
            );
        }
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// DR write: queues a frame (lost when the TX FIFO is full).
    fn write_dr(&mut self, now: Ps, value: u32) {
        if self.tx.len() >= FIFO {
            self.diag.misuse(
                now,
                self.name,
                "DR written with the TX FIFO full: frame lost",
            );
            return;
        }
        if self.tx.is_empty() && self.shifting.is_none() {
            self.ready_at = now;
        }
        self.tx.push_back((value as u16) & self.mask());
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// CPSDVSR 7:0, even; "bit 0 always reads as 0" (UM10503 §41.6.5).
    fn write_cpsr(&mut self, now: Ps, value: u32) {
        self.cpsr = value & 0xFE;
        if value & 1 != 0 || (value & 0xFF) < 2 {
            self.diag
                .misuse(now, self.name, "CPSR must be even and >= 2");
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    /// ICR: write-one-to-clear of the overrun and timeout interrupts.
    fn write_icr(&mut self, _: Ps, value: u32) {
        if value & 1 != 0 {
            self.ror = false;
        }
        if value & 2 != 0 {
            self.rt = false;
        }
    }
}

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
impl Peripheral for Ssp {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        let v = match READS.iter().find(|r| r.0 == off & !3) {
            Some(r) => r.1(self, a.now),
            None => {
                self.diag.misuse(
                    a.now,
                    self.name,
                    format!("read of reserved offset {off:#x}"),
                );
                0
            }
        };
        lane_read(v, off & 3, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, _size): (u32, u8), value: u32) {
        match WRITES.iter().find(|w| w.0 == off & !3) {
            Some(w) => w.1(self, a.now, value),
            None => self.diag.misuse(
                a.now,
                self.name,
                format!("write to reserved/read-only offset {off:#x}"),
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Echo {
        log: Vec<(Ps, u32)>,
        sel: Vec<(Ps, bool)>,
    }
    impl SpiPeer for Echo {
        fn select(&mut self, at: Ps, s: bool) {
            self.sel.push((at, s));
        }
        fn exchange(&mut self, w: sim_core::signal::SpiWord) -> u32 {
            let sim_core::signal::SpiWord { at, mosi, .. } = w;
            self.log.push((at, mosi));
            !mosi
        }
    }

    fn ssp() -> Ssp {
        let d = Diag::new();
        d.set_strict(true);
        let mut s = Ssp::new(0, d);
        s.set_pclk(Some(204_000_000));
        let a = Access::m4(0);
        s.write(&a, (0x00, 4), 0x07 | (16 << 8)); // 8 bits, SCR 16
        s.write(&a, (0x10, 4), 2); // 204e6 / (2*17) = 6 MHz
        s.write(&a, (0x04, 4), 2);
        s
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn frames_take_bit_time() {
        let mut s = ssp();
        assert_eq!(s.bit_hz(), Some(6_000_000));
        let mut p = Echo {
            log: vec![],
            sel: vec![],
        };
        let a = Access::m4(0);
        s.write(&a, (0x08, 4), 0x12);
        s.write(&a, (0x08, 4), 0x34);
        s.advance(0, Some(&mut p));
        let bit = PS_PER_S / 6_000_000;
        assert_eq!(s.next_event(), Some(8 * bit));
        assert_eq!(s.read(&a, 0x0C, 4) & 0x14, 0x10, "busy, RX empty");
        s.advance(8 * bit, Some(&mut p));
        assert_eq!(p.log, vec![(0, 0x12)]);
        s.advance(16 * bit, Some(&mut p));
        assert_eq!(p.log[1], (8 * bit, 0x34));
        assert_eq!(
            [s.read(&a, 0x08, 4), s.read(&a, 0x08, 4)],
            [0xED, 0xCB],
            "MISO = !MOSI, in order"
        );
        assert_eq!(s.read(&a, 0x0C, 4), 0x03, "idle: TFE, TNF");
        // SPI, CPHA = 0: SSEL pulsed between frames.
        assert_eq!(
            p.sel,
            vec![
                (0, true),
                (8 * bit, false),
                (8 * bit, true),
                (16 * bit, false)
            ]
        );
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn overrun_timeout_and_dma() {
        let mut s = ssp();
        let a = Access::m4(0);
        s.write(&a, (0x14, 4), 0x3);
        for i in 0..8 {
            s.write(&a, (0x08, 4), i);
        }
        s.advance(1 << 40, None);
        for i in 0..2 {
            s.write(&a, (0x08, 4), i);
        }
        s.advance(1 << 41, None);
        assert!(s.irq());
        assert_eq!(s.read(&a, 0x18, 4) & 3, 3, "ROR and RT");
        s.write(&a, (0x20, 4), 3);
        assert!(!s.irq());
        s.write(&a, (0x24, 4), 3);
        assert!(s.dma_rx_breq() && s.dma_tx_breq());
        // MISO with no peer reads all ones.
        assert_eq!(s.read(&a, 0x08, 4), 0xFF);
    }

    /// CPSR bit 0 always reads as 0 (UM10503 §41.6.5).
    // TRLC-LINKS: REQ-SIM-011
    #[test]
    fn cpsr_bit0_reads_zero() {
        let d = Diag::new();
        let mut s = Ssp::new(0, d);
        let a = Access::m4(0);
        s.write(&a, (0x10, 4), 0x1FF);
        assert_eq!(s.read(&a, 0x10, 4), 0xFE);
    }

    /// Without SCK/MOSI on pins the peer sees nothing; without MISO (EZI) the port reads 0.
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn unrouted_pins() {
        let mut s = ssp();
        s.diag.set_strict(false);
        let mut p = Echo {
            log: vec![],
            sel: vec![],
        };
        let a = Access::m4(0);
        s.set_pins(SspPins {
            out: true,
            miso: false,
            ssel: false,
        });
        assert!(s.burst_head(0).is_none());
        s.write(&a, (0x08, 4), 0x12);
        s.advance(1 << 40, Some(&mut p));
        assert_eq!(p.log.len(), 1);
        assert!(p.sel.is_empty(), "SSEL not on a pin");
        assert_eq!(s.read(&a, 0x08, 4), 0);
        s.set_pins(SspPins {
            out: false,
            miso: true,
            ssel: true,
        });
        s.write(&a, (0x08, 4), 0x34);
        s.advance(1 << 41, Some(&mut p));
        assert_eq!(p.log.len(), 1, "no clock on the bus");
        assert_eq!(s.read(&a, 0x08, 4), 0);
        assert_eq!(s.diag.count(crate::diag::Severity::Misuse), 2);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn slave_mode() {
        let d = Diag::new();
        let mut s = Ssp::new(1, d);
        let a = Access::m4(0);
        s.write(&a, (0x00, 4), 0x0F);
        s.write(&a, (0x04, 4), 0x6);
        s.write(&a, (0x08, 4), 0xBEEF);
        assert_eq!(s.slave_exchange(10, 0x1234), 0xBEEF);
        assert_eq!(s.slave_exchange(20, 0x5678), 0);
        assert_eq!(s.read(&a, 0x08, 4), 0x1234);
    }
}
