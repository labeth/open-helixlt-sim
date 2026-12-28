// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! I2S0/I2S1 digital audio interfaces (UM10503 ch. 43) at frame level: one
//! `sim_core::signal::AudioFrame` (two slots, left then right) per word-select period.
//!
//! Clocks (master, WS_SEL = 0): MCLK = PCLK x X / Y / 2 (TXRATE/RXRATE, §43.6.9), bit clock =
//! MCLK / (BITRATE + 1), frame = 2 x (WS_HALFPERIOD + 1) bit clocks. TXCLKSEL/RXCLKSEL 2 use the
//! other direction's MCLK; RXCLKSEL 1 uses BASE_AUDIO_CLK. Slave (WS_SEL = 1): the board clocks
//! the frames: [`I2s::tx_frame_slave`] pulls a transmit frame, [`I2s::receive`] pushes one.
//!
//! FIFO packing (§43.7.2): 32-bit data: one word per channel; 16-bit stereo: one word per frame
//! (left in bits 15:0); 8-bit stereo: two frames per word; mono repeats each sample on both
//! channels, so 16-bit mono packs two frames and 8-bit mono four frames per word. Samples are
//! placed in the frame slots left-aligned. FIFOs are 8 words; IRQ and DMA requests compare the
//! FIFO levels with the programmed depths (RX level >= depth, TX level <= depth).
//! Not modelled (reported): 4-pin mode sharing details beyond clock reuse, MCLK pin outputs.

use crate::bus::{lane_read, Access, Peripheral};
use crate::diag::Diag;
use sim_core::signal::AudioFrame;
use sim_core::{Ps, PS_PER_S};
use std::collections::VecDeque;

const FIFO: usize = 8;

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct I2s {
    pub n: u8,
    #[cfg_attr(
        feature = "snapshot",
        serde(deserialize_with = "sim_core::snap::leak_str")
    )]
    name: sim_core::StaticStr,
    dao: u32,
    dai: u32,
    dma1: u32,
    dma2: u32,
    irq_reg: u32,
    txrate: u32,
    rxrate: u32,
    txbitrate: u32,
    rxbitrate: u32,
    txmode: u32,
    rxmode: u32,
    tx: VecDeque<u32>,
    rx: VecDeque<u32>,
    /// Samples (left, right) already unpacked from a TX FIFO word, waiting for frames.
    tx_pending: VecDeque<(u32, u32)>,
    /// Received samples waiting to be packed into an RX FIFO word.
    rx_partial: Vec<(u32, u32)>,
    pclk: Option<u64>,
    audio_hz: Option<u64>,
    next_tx: Option<Ps>,
    out: Vec<AudioFrame>,
    pub underruns: u64,
    pub overruns: u64,
    diag: Diag,
}

impl I2s {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(n: u8, diag: Diag) -> Self {
        I2s {
            n,
            name: if n == 0 { "I2S0" } else { "I2S1" },
            dao: 0x87E1,
            dai: 0x07E1,
            dma1: 0,
            dma2: 0,
            irq_reg: 0,
            txrate: 0,
            rxrate: 0,
            txbitrate: 0,
            rxbitrate: 0,
            txmode: 0,
            rxmode: 0,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            tx_pending: VecDeque::new(),
            rx_partial: vec![],
            pclk: None,
            audio_hz: None,
            next_tx: None,
            out: vec![],
            underruns: 0,
            overruns: 0,
            diag,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self) {
        let (p, a, n, d) = (self.pclk, self.audio_hz, self.n, self.diag.clone());
        *self = I2s::new(n, d);
        self.pclk = p;
        self.audio_hz = a;
    }
    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-012
    /// PCLK = CLK_APB1_I2S; BASE_AUDIO_CLK for RXCLKSEL = 1.
    pub fn set_clocks(&mut self, pclk: Option<u64>, audio: Option<u64>) {
        self.pclk = pclk;
        self.audio_hz = audio;
    }

    // TRLC-LINKS: REQ-SIM-011
    fn frac_mclk(&self, rate: u32) -> Option<f64> {
        let x = ((rate >> 8) & 0xFF) as f64;
        let y = (rate & 0xFF) as f64;
        if x == 0.0 || y == 0.0 {
            return None;
        }
        Some(self.pclk? as f64 * x / y / 2.0)
    }
    // TRLC-LINKS: REQ-SIM-011
    fn tx_mclk(&self, depth: u8) -> Option<f64> {
        match self.txmode & 3 {
            0 => self.frac_mclk(self.txrate),
            2 if depth == 0 => self.rx_mclk(1),
            _ => None,
        }
    }
    // TRLC-LINKS: REQ-SIM-011
    fn rx_mclk(&self, depth: u8) -> Option<f64> {
        match self.rxmode & 3 {
            0 => self.frac_mclk(self.rxrate),
            1 => self.audio_hz.map(|f| f as f64),
            2 if depth == 0 => self.tx_mclk(1),
            _ => None,
        }
    }
    // TRLC-LINKS: REQ-SIM-011
    /// Transmit frame period (master mode), None if no clock.
    pub fn tx_frame_ps(&self) -> Option<Ps> {
        let bclk = self.tx_mclk(0)? / ((self.txbitrate & 0x3F) as f64 + 1.0);
        let bits = 2.0 * (((self.dao >> 6) & 0x1FF) as f64 + 1.0);
        Some((bits * PS_PER_S as f64 / bclk).round() as Ps)
    }
    // TRLC-LINKS: REQ-SIM-011
    /// Receive frame period (master mode).
    pub fn rx_frame_ps(&self) -> Option<Ps> {
        let bclk = self.rx_mclk(0)? / ((self.rxbitrate & 0x3F) as f64 + 1.0);
        let bits = 2.0 * (((self.dai >> 6) & 0x1FF) as f64 + 1.0);
        Some((bits * PS_PER_S as f64 / bclk).round() as Ps)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn width(reg: u32) -> u32 {
        [8, 16, 16, 32][(reg & 3) as usize]
    }
    // TRLC-LINKS: REQ-SIM-008
    fn tx_running(&self) -> bool {
        self.dao & ((1 << 3) | (1 << 4)) == 0
    }
    // TRLC-LINKS: REQ-SIM-008
    fn master_tx(&self) -> bool {
        self.dao & (1 << 5) == 0
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DAI.WS_SEL = 1: the receive clock and word select come from outside.
    pub fn rx_slave(&self) -> bool {
        self.dai & (1 << 5) != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    /// DAO.WS_SEL = 1: the transmit clock and word select come from outside.
    pub fn tx_slave(&self) -> bool {
        self.dao & (1 << 5) != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    /// RXMODE.RX4PIN: the receiver uses the transmit clock and WS pins (§43.6.13).
    pub fn rx_4pin(&self) -> bool {
        self.rxmode & 4 != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    /// TXMODE.TX4PIN: the transmitter uses the receive clock and WS pins (§43.6.12).
    pub fn tx_4pin(&self) -> bool {
        self.txmode & 4 != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        let rx = self.irq_reg & 1 != 0 && self.rx.len() as u32 >= (self.irq_reg >> 8) & 0xF;
        let tx = self.irq_reg & 2 != 0 && self.tx.len() as u32 <= (self.irq_reg >> 16) & 0xF;
        rx || tx
    }
    // TRLC-LINKS: REQ-SIM-008
    fn dma_req(&self, reg: u32) -> bool {
        let rx = reg & 1 != 0 && self.rx.len() as u32 >= (reg >> 8) & 0xF && !self.rx.is_empty();
        let tx = reg & 2 != 0 && self.tx.len() as u32 <= (reg >> 16) & 0xF;
        rx || tx
    }
    // TRLC-LINKS: REQ-SIM-008
    /// GPDMA request "I2Sn DMA request 1" / "2" (Table 327).
    pub fn dma_req1(&self) -> bool {
        self.dma_req(self.dma1)
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn dma_req2(&self) -> bool {
        self.dma_req(self.dma2)
    }

    // TRLC-LINKS: REQ-SIM-050
    /// Next sample pair for transmission (unpacking FIFO words as needed).
    fn next_tx_sample(&mut self) -> (u32, u32) {
        if self.tx_pending.is_empty() {
            match self.tx.pop_front() {
                Some(w) => self.unpack(w),
                None => {
                    self.underruns += 1;
                    return (0, 0);
                }
            }
        }
        self.tx_pending.pop_front().unwrap_or((0, 0))
    }

    // TRLC-LINKS: REQ-SIM-050
    fn unpack(&mut self, w: u32) {
        let mono = self.dao & 4 != 0;
        match (Self::width(self.dao), mono) {
            (8, false) => {
                self.tx_pending.push_back((w & 0xFF, (w >> 8) & 0xFF));
                self.tx_pending.push_back(((w >> 16) & 0xFF, w >> 24));
            }
            (8, true) => {
                for i in 0..4 {
                    let s = (w >> (8 * i)) & 0xFF;
                    self.tx_pending.push_back((s, s));
                }
            }
            (16, false) => self.tx_pending.push_back((w & 0xFFFF, w >> 16)),
            (16, true) => {
                self.tx_pending.push_back((w & 0xFFFF, w & 0xFFFF));
                self.tx_pending.push_back((w >> 16, w >> 16));
            }
            (_, true) => self.tx_pending.push_back((w, w)),
            _ => {
                // 32-bit stereo: the right channel is the next FIFO word.
                let r = self.tx.pop_front().unwrap_or_else(|| {
                    self.underruns += 1;
                    0
                });
                self.tx_pending.push_back((w, r));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-050
    fn make_frame(&mut self, at: Ps) -> AudioFrame {
        let wbits = Self::width(self.dao);
        let (l, r) = if self.tx_running() {
            self.next_tx_sample()
        } else {
            (0, 0)
        };
        let mute = self.dao & (1 << 15) != 0;
        let sh = 32 - wbits;
        let (l, r) = if mute { (0, 0) } else { (l << sh, r << sh) };
        let slot_bits = (((self.dao >> 6) & 0x1FF) + 1).min(32) as u8;
        AudioFrame {
            at,
            slots: vec![l, r],
            slot_bits,
        }
    }

    // TRLC-LINKS: REQ-SIM-050
    /// Slave transmit: the external master starts a frame at `at`.
    pub fn tx_frame_slave(&mut self, at: Ps) -> AudioFrame {
        self.make_frame(at)
    }

    // TRLC-LINKS: REQ-SIM-050
    /// A frame received on the RX pins (master or slave).
    pub fn receive(&mut self, f: &AudioFrame) {
        if self.dai & ((1 << 3) | (1 << 4)) != 0 {
            return;
        }
        let w = Self::width(self.dai);
        let mono = self.dai & 4 != 0;
        let sh = 32 - w;
        let l = f.slots.first().copied().unwrap_or(0) >> sh;
        let r = f.slots.get(1).copied().unwrap_or(0) >> sh;
        let words = match (w, mono) {
            (32, false) => vec![l, r],
            (32, true) => vec![l],
            (16, false) => vec![l | (r << 16)],
            _ => self.pack_partial((l, r), (w, mono)).into_iter().collect(),
        };
        for x in words {
            self.push_rx(x);
        }
    }

    // TRLC-LINKS: REQ-SIM-050
    /// 16-bit mono and 8-bit formats: collect samples until a FIFO word is full (§43.7.2).
    fn pack_partial(&mut self, lr: (u32, u32), (w, mono): (u32, bool)) -> Option<u32> {
        self.rx_partial.push(lr);
        let need = if w == 8 && mono { 4 } else { 2 };
        if self.rx_partial.len() != need {
            return None;
        }
        let p = std::mem::take(&mut self.rx_partial);
        Some(match (w, mono) {
            (16, true) => p[0].0 | (p[1].0 << 16),
            (8, false) => p[0].0 | (p[0].1 << 8) | (p[1].0 << 16) | (p[1].1 << 24),
            _ => p[0].0 | (p[1].0 << 8) | (p[2].0 << 16) | (p[3].0 << 24),
        })
    }

    // TRLC-LINKS: REQ-SIM-050
    /// One word into the RX FIFO; a full FIFO loses it (overrun).
    fn push_rx(&mut self, x: u32) {
        if self.rx.len() >= FIFO {
            self.overruns += 1;
        } else {
            self.rx.push_back(x);
        }
    }

    // TRLC-LINKS: REQ-SIM-050
    /// Frames sent in master mode since the last call.
    pub fn take_frames(&mut self) -> Vec<AudioFrame> {
        std::mem::take(&mut self.out)
    }

    // TRLC-LINKS: REQ-SIM-011
    pub fn next_event(&self) -> Option<Ps> {
        self.next_tx
    }

    // TRLC-LINKS: REQ-SIM-011
    pub fn advance(&mut self, now: Ps) {
        for _ in 0..100_000 {
            let Some(t) = self.next_tx else { return };
            if t > now {
                return;
            }
            let f = self.make_frame(t);
            if self.out.len() < 4096 {
                self.out.push(f);
            }
            self.next_tx = self.tx_frame_ps().map(|p| t + p.max(1));
        }
    }

    // TRLC-LINKS: REQ-SIM-011
    fn restart_tx(&mut self, now: Ps) {
        self.next_tx = if self.master_tx() && self.tx_running() {
            self.tx_frame_ps().map(|p| now + p)
        } else {
            None
        };
    }

    // TRLC-LINKS: REQ-SIM-008
    /// STATE register (§43.6.5): IRQ, DMA requests and the FIFO levels.
    fn state_reg(&mut self) -> u32 {
        (self.irq() as u32)
            | ((self.dma_req1() as u32) << 1)
            | ((self.dma_req2() as u32) << 2)
            | ((self.rx.len() as u32) << 8)
            | ((self.tx.len() as u32) << 16)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DAO write: TX_RESET flushes the transmit FIFO; WORDWIDTH 2 is reserved.
    fn write_dao(&mut self, now: Ps, value: u32) {
        self.dao = value & 0xFFFF;
        if value & (1 << 4) != 0 {
            self.tx.clear();
            self.tx_pending.clear();
        }
        if value & 3 == 2 {
            self.diag
                .misuse(now, self.name, "DAO.WORDWIDTH = 2 is reserved");
        }
        self.restart_tx(now);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DAI write: RX_RESET flushes the receive FIFO.
    fn write_dai(&mut self, value: u32) {
        self.dai = value & 0x7FFF;
        if value & (1 << 4) != 0 {
            self.rx.clear();
            self.rx_partial.clear();
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// TXFIFO write; a full FIFO loses the word.
    fn write_txfifo(&mut self, now: Ps, value: u32) {
        if self.tx.len() >= FIFO {
            self.overruns += 1;
            self.diag
                .misuse(now, self.name, "TXFIFO written while full: word lost");
        } else {
            self.tx.push_back(value);
        }
    }
}

type ReadReg = (u32, fn(&mut I2s) -> u32);
type WriteReg = (u32, fn(&mut I2s, Ps, u32));

/// Readable registers by offset (§43.6); TXFIFO reads as 0, RXFIFO pops a word.
const READ_REGS: [ReadReg; 14] = [
    (0x00, |s| s.dao),
    (0x04, |s| s.dai),
    (0x08, |_| 0),
    (0x0C, |s| s.rx.pop_front().unwrap_or(0)),
    (0x10, I2s::state_reg),
    (0x14, |s| s.dma1),
    (0x18, |s| s.dma2),
    (0x1C, |s| s.irq_reg),
    (0x20, |s| s.txrate),
    (0x24, |s| s.rxrate),
    (0x28, |s| s.txbitrate),
    (0x2C, |s| s.rxbitrate),
    (0x30, |s| s.txmode),
    (0x34, |s| s.rxmode),
];

/// Writable registers by offset with their masks; transmit clock changes restart the frame
/// clock.
const WRITE_REGS: [WriteReg; 12] = [
    (0x00, I2s::write_dao),
    (0x04, |s, _, v| s.write_dai(v)),
    (0x08, I2s::write_txfifo),
    (0x14, |s, _, v| s.dma1 = v & 0xF_0F03),
    (0x18, |s, _, v| s.dma2 = v & 0xF_0F03),
    (0x1C, |s, _, v| s.irq_reg = v & 0xF_0F03),
    (0x20, |s, now, v| {
        s.txrate = v & 0xFFFF;
        s.restart_tx(now);
    }),
    (0x24, |s, _, v| s.rxrate = v & 0xFFFF),
    (0x28, |s, now, v| {
        s.txbitrate = v & 0x3F;
        s.restart_tx(now);
    }),
    (0x2C, |s, _, v| s.rxbitrate = v & 0x3F),
    (0x30, |s, now, v| {
        s.txmode = v & 0xF;
        s.restart_tx(now);
    }),
    (0x34, |s, _, v| s.rxmode = v & 0xF),
];

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
impl Peripheral for I2s {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        self.advance(a.now);
        let r = off & !3;
        let v = match READ_REGS.iter().find(|e| e.0 == r) {
            Some(e) => (e.1)(self),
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
        self.advance(a.now);
        let r = off & !3;
        match WRITE_REGS.iter().find(|e| e.0 == r) {
            Some(e) => (e.1)(self, a.now, value),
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

    fn i2s() -> I2s {
        let d = Diag::new();
        d.set_strict(true);
        let mut s = I2s::new(0, d);
        s.set_clocks(Some(204_000_000), None);
        s
    }

    /// Master 16-bit stereo at 48 kHz with two FIFO words, run for three frames:
    /// (frame period, frames sent, underruns).
    fn master_tx_three_frames() -> (Ps, Vec<AudioFrame>, u64) {
        let mut s = i2s();
        let a = Access::m4(0);
        // MCLK = 204 MHz * 6 / 125 / 2 = 4.896 MHz; bit clock /3 = 1.632 MHz; 34 bits/frame = 48 kHz.
        s.write(&a, (0x20, 4), (6 << 8) | 125);
        s.write(&a, (0x28, 4), 2);
        s.write(&a, (0x08, 4), 0x2222_1111);
        s.write(&a, (0x08, 4), 0x4444_3333);
        // 16-bit stereo, master, half period 17 bits, unmuted, running.
        s.write(&a, (0x00, 4), 1 | (16 << 6));
        let p = s.tx_frame_ps().unwrap();
        s.advance(3 * p);
        (p, s.take_frames(), s.underruns)
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn master_tx_48k_16bit_stereo() {
        let (p, f, _) = master_tx_three_frames();
        assert_eq!(p, (34.0f64 * 1e12 / 1_632_000.0).round() as Ps);
        assert_eq!(f.len(), 3);
        assert_eq!(f[0].slots, vec![0x1111_0000, 0x2222_0000]);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn master_tx_underrun_sends_zeros() {
        let (_, f, underruns) = master_tx_three_frames();
        assert_eq!(f[1].slots, vec![0x3333_0000, 0x4444_0000]);
        assert_eq!(f[2].slots, vec![0, 0], "underrun sends zeros");
        assert_eq!(underruns, 1);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn rx_packing_irq_and_dma() {
        let mut s = i2s();
        let a = Access::m4(0);
        s.write(&a, (0x04, 4), 1 | (1 << 5) | (15 << 6)); // 16-bit stereo, slave
        s.write(&a, (0x1C, 4), 1 | (2 << 8));
        s.write(&a, (0x14, 4), 1 | (1 << 8));
        let f = AudioFrame {
            at: 0,
            slots: vec![0xAAAA_0000, 0x5555_0000],
            slot_bits: 16,
        };
        s.receive(&f);
        assert!(!s.irq() && s.dma_req1());
        s.receive(&f);
        assert!(s.irq());
        assert_eq!(s.read(&a, 0x10, 4) >> 8 & 0xF, 2);
        assert_eq!(s.read(&a, 0x0C, 4), 0x5555_AAAA);
        // 8-bit mono: four frames per word.
        s.write(&a, (0x04, 4), (1 << 4) | (1 << 5));
        s.write(&a, (0x04, 4), 4 | (1 << 5) | (7 << 6));
        for v in [1u32, 2, 3, 4] {
            s.receive(&AudioFrame {
                at: 0,
                slots: vec![v << 24, 0],
                slot_bits: 8,
            });
        }
        assert_eq!(s.read(&a, 0x0C, 4), 0x0403_0201);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn mute_and_slave_tx() {
        let mut s = i2s();
        let a = Access::m4(0);
        s.write(&a, (0x00, 4), 3 | (1 << 5) | (31 << 6) | (1 << 15)); // 32-bit, slave, muted
        s.write(&a, (0x08, 4), 7);
        s.write(&a, (0x08, 4), 8);
        assert_eq!(s.tx_frame_slave(5).slots, vec![0, 0]);
        s.write(&a, (0x00, 4), 3 | (1 << 5) | (31 << 6));
        s.write(&a, (0x08, 4), 9);
        s.write(&a, (0x08, 4), 10);
        assert_eq!(s.tx_frame_slave(6).slots, vec![9, 10]);
        assert_eq!(s.next_event(), None, "slave: no own frame clock");
    }
}
