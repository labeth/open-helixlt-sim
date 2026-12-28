// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! UART0-4 (UM10562 chapters 17, 18, 19; UM10470 same numbering): 16550-style UARTs with
//! 16-byte FIFOs, fractional baud rate generator, auto-baud, RS-485 registers; UART1 adds the
//! modem registers, UART4 the oversampling register (OSR) and IrDA/smart card/synchronous
//! controls.
//!
//! The line is modelled per character as a [`WireFrame`]: the time of the start bit's falling
//! edge, the bit time, and the line levels after the start bit. The receiver samples that
//! waveform with its own bit timing (start edge + (k + ½) bit times, §18.6 16× oversampling),
//! so baud mismatches, format mismatches and breaks give the errors a real receiver would see.
//!
//! Timing: bit time = 16 · DL · (1 + DIVADDVAL/MULVAL) PCLK cycles (§18.6.11 equation 4), or
//! for UART4 OSR · DL · (1 + DIVADDVAL/MULVAL) with OSR = OSINT + 1 + OSFRAC/8 (§19.6.13).
//! A character occupies 1 + data + parity + stop bits; 1.5 stop bits for 5-bit words with
//! SBS = 1 (Table 396). A transmitted character starts when the shift register loads it and the
//! next one starts after the last stop bit.

use crate::bus::{lane_merge, lane_read};
use crate::diag::Diag;
use sim_core::signal::UartChar;
use sim_core::Ps;
use std::collections::VecDeque;

/// One character on a serial line, as a waveform.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct WireFrame {
    /// Falling edge of the start bit.
    pub start: Ps,
    /// Duration of one bit, in ps, as a rational `bit_num / bit_den` (exact for fractional
    /// dividers).
    pub bit_num: u128,
    pub bit_den: u128,
    /// Line levels after the start bit, LSB first (data, parity, stop bits).
    pub levels: u32,
    /// Number of valid bits in `levels`.
    pub nbits: u8,
    /// Sender's format: data bits and whether a parity bit follows them.
    pub data_bits: u8,
    pub has_parity: bool,
}

impl WireFrame {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Ideal 8N1 (or other) frame from a data byte, for test peers and the board; the format
    /// is (data bits, parity: Some(odd), stop bits).
    pub fn from_byte(
        (start, baud): (Ps, u64),
        data: u8,
        (bits, parity, stop): (u8, Option<bool>, u8),
    ) -> Self {
        let (mut levels, mut n) = (data as u32 & ((1 << bits) - 1), bits);
        if let Some(odd) = parity {
            let ones = (data as u32 & ((1 << bits) - 1)).count_ones();
            levels |= ((ones.is_multiple_of(2) == odd) as u32) << n;
            n += 1;
        }
        for _ in 0..stop {
            levels |= 1 << n;
            n += 1;
        }
        WireFrame {
            start,
            bit_num: sim_core::PS_PER_S as u128,
            bit_den: baud as u128,
            levels,
            nbits: n,
            data_bits: bits,
            has_parity: parity.is_some(),
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Frame from a sim-core character (the sender's bit period, format and break flag).
    pub fn from_uart_char(c: &UartChar) -> Self {
        let bits = c.bits.min(9);
        let mut levels = c.data as u32 & ((1 << bits) - 1);
        let mut n = bits;
        if let Some(p) = c.parity {
            levels |= (p as u32) << n;
            n += 1;
        }
        for _ in 0..c.stop_bits.max(1) {
            if !c.framing_error {
                levels |= 1 << n;
            }
            n += 1;
        }
        WireFrame {
            start: c.at,
            bit_num: c.bit_ps.max(1) as u128,
            bit_den: 1,
            levels,
            nbits: n,
            data_bits: bits,
            has_parity: c.parity.is_some(),
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The sim-core character this frame carries (bit period rounded to whole ps).
    pub fn to_uart_char(&self) -> UartChar {
        let db = self.data_bits;
        let stop_bits = self.nbits - db - self.has_parity as u8;
        let stop_mask = ((1u32 << stop_bits) - 1) << (db + self.has_parity as u8);
        UartChar {
            at: self.start,
            data: (self.levels & ((1 << db) - 1)) as u16,
            bits: db,
            framing_error: self.levels & stop_mask != stop_mask,
            bit_ps: (self.bit_num / self.bit_den) as Ps,
            parity: self.has_parity.then(|| self.levels >> db & 1 != 0),
            stop_bits,
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Line level at time t (true = mark/idle). Idle after the frame.
    pub fn level_at(&self, t: Ps) -> bool {
        if t < self.start {
            return true;
        }
        let k = ((t - self.start) as u128 * self.bit_den) / self.bit_num;
        if k == 0 {
            return false;
        }
        let k = k - 1;
        if k >= self.nbits as u128 {
            return true;
        }
        (self.levels >> k) & 1 != 0
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// End of the last bit.
    pub fn end(&self) -> Ps {
        self.start + ((1 + self.nbits as u128) * self.bit_num / self.bit_den) as Ps
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub fn bit_ps(&self) -> f64 {
        self.bit_num as f64 / self.bit_den as f64
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Data bits (first `bits` levels).
    pub fn data(&self, bits: u8) -> u8 {
        (self.levels & ((1 << bits) - 1)) as u8
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum UartKind {
    /// UART0, 2, 3 (chapter 18).
    Plain,
    /// UART1 with modem control (chapter 17).
    Modem,
    /// UART4 (chapter 19).
    Uart4,
}

#[derive(Clone, Copy, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct RxChar {
    data: u8,
    pe: bool,
    fe: bool,
    bi: bool,
}

const FIFO: usize = 16;

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Uart {
    pub index: usize,
    kind: UartKind,
    pclk: u64,
    rbr: VecDeque<RxChar>,
    thr: VecDeque<u8>,
    /// Character in the transmit shift register: (start, end of last stop bit).
    tsr: Option<(Ps, Ps)>,
    /// Earliest time the next character may start (end of the previous frame).
    tx_free_at: Ps,
    ier: u32,
    lcr: u32,
    dll: u32,
    dlm: u32,
    fdr: u32,
    fifo_en: bool,
    dma: bool,
    rx_trig: usize,
    scr: u32,
    acr: u32,
    abeo: bool,
    abto: bool,
    ter: u32,
    oe: bool,
    rs485ctrl: u32,
    rs485adr: u32,
    rs485dly: u32,
    osr: u32,
    icr: u32,
    scictrl: u32,
    syncctrl: u32,
    mcr: u32,
    msr: u32,
    /// THRE interrupt state (§18.6.5): pending flag, and a deferred set time.
    thre_pending: bool,
    thre_at: Option<Ps>,
    /// THR FIFO has held two or more characters since the last THRE event.
    held_two: bool,
    /// Last RX FIFO activity (character in, RBR read), for the CTI timeout.
    rx_activity: Ps,
    cti: bool,
    /// Frames arriving on RXD, processed at their stop-bit sample time.
    rx_in: VecDeque<WireFrame>,
    /// Frames sent on TXD, taken by the chip.
    pub tx_out: Vec<WireFrame>,
    /// Transmitter output forced low by LCR break control.
    pub break_on: bool,
}

/// Register table key for DLL/DLM (offsets 0x00/0x04 while LCR DLAB = 1).
const DLAB: u32 = 0x1000;
/// Availability masks: which UART kinds have a register.
const K_PLAIN: u8 = 1;
const K_MODEM: u8 = 2;
const K_UART4: u8 = 4;
const K_ALL: u8 = K_PLAIN | K_MODEM | K_UART4;
const K_NOT4: u8 = K_PLAIN | K_MODEM;

/// Readable registers: key, kinds, value at a time.
type UartRead = (u32, u8, fn(&mut Uart, Ps) -> u32);
const UART_READS: [UartRead; 20] = [
    (DLAB, K_ALL, |u, _| u.dll),
    (0x00, K_ALL, Uart::read_rbr),
    (DLAB | 0x04, K_ALL, |u, _| u.dlm),
    (0x04, K_ALL, |u, _| u.ier),
    (0x08, K_ALL, Uart::read_iir),
    (0x0C, K_ALL, |u, _| u.lcr),
    (0x10, K_MODEM, |u, _| u.mcr),
    (0x14, K_ALL, Uart::read_lsr),
    (0x18, K_MODEM, Uart::read_msr),
    (0x1C, K_ALL, |u, _| u.scr),
    (0x20, K_ALL, |u, _| u.acr & 7),
    (0x24, K_UART4, |u, _| u.icr),
    (0x28, K_ALL, |u, _| u.fdr),
    (0x2C, K_UART4, |u, _| u.osr),
    (0x30, K_NOT4, |u, _| u.ter),
    (0x48, K_UART4, |u, _| u.scictrl),
    (0x4C, K_ALL, |u, _| u.rs485ctrl),
    (0x50, K_ALL, |u, _| u.rs485adr),
    (0x54, K_ALL, |u, _| u.rs485dly),
    (0x58, K_UART4, |u, _| u.syncctrl),
];

/// Writable registers: key, kinds, handler.
type UartWrite = (u32, u8, fn(&mut Uart, (Ps, &mut Diag), u32));
const UART_WRITES: [UartWrite; 18] = [
    (DLAB, K_ALL, |u, _, v| u.dll = v & 0xFF),
    (0x00, K_ALL, Uart::write_thr),
    (DLAB | 0x04, K_ALL, |u, _, v| u.dlm = v & 0xFF),
    (0x04, K_ALL, Uart::write_ier),
    (0x08, K_ALL, Uart::write_fcr),
    (0x0C, K_ALL, |u, _, v| {
        u.lcr = v & 0xFF;
        u.break_on = v & 0x40 != 0;
    }),
    (0x10, K_MODEM, Uart::write_mcr),
    (0x1C, K_ALL, |u, _, v| u.scr = v & 0xFF),
    (0x20, K_ALL, Uart::write_acr),
    (0x24, K_UART4, Uart::write_icr),
    (0x28, K_ALL, Uart::write_fdr),
    (0x2C, K_UART4, |u, _, v| u.osr = v & 0x7FFE),
    (0x30, K_NOT4, |u, _, v| u.ter = v & 0x80),
    (0x48, K_UART4, Uart::write_scictrl),
    (0x4C, K_ALL, |u, _, v| u.rs485ctrl = v & 0x3F),
    (0x50, K_ALL, |u, _, v| u.rs485adr = v & 0xFF),
    (0x54, K_ALL, |u, _, v| u.rs485dly = v & 0xFF),
    (0x58, K_UART4, Uart::write_syncctrl),
];

impl Uart {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(index: usize, kind: UartKind) -> Self {
        Uart {
            index,
            kind,
            pclk: 0,
            rbr: VecDeque::new(),
            thr: VecDeque::new(),
            tsr: None,
            tx_free_at: 0,
            ier: 0,
            lcr: 0,
            dll: 1,
            dlm: 0,
            fdr: 0x10,
            fifo_en: false,
            dma: false,
            rx_trig: 1,
            scr: 0,
            acr: 0,
            abeo: false,
            abto: false,
            ter: 0x80,
            oe: false,
            rs485ctrl: 0,
            rs485adr: 0,
            rs485dly: 0,
            osr: 0xF0,
            icr: 0,
            scictrl: 0,
            syncctrl: 0,
            mcr: 0,
            msr: 0,
            thre_pending: false,
            thre_at: None,
            held_two: false,
            rx_activity: 0,
            cti: false,
            rx_in: VecDeque::new(),
            tx_out: Vec::new(),
            break_on: false,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Register reset values (Tables 387, 364, 407). The PCLK setting is kept.
    pub fn reset(&mut self, now: Ps) {
        let pclk = self.pclk;
        *self = Uart::new(self.index, self.kind);
        self.pclk = pclk;
        self.tx_free_at = now;
        self.rx_activity = now;
    }

    // TRLC-LINKS: REQ-SIM-012
    pub fn set_pclk(&mut self, hz: u64) {
        self.pclk = hz;
    }

    // ------------------------------------------------------------ format and timing

    // TRLC-LINKS: REQ-SIM-008
    fn divisor(&self) -> u128 {
        let dl = (self.dlm << 8 | self.dll) as u128;
        dl.max(1)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn mulval(&self) -> u128 {
        ((self.fdr >> 4) & 0xF).max(1) as u128
    }

    // TRLC-LINKS: REQ-SIM-008
    fn divaddval(&self) -> u128 {
        (self.fdr & 0xF) as u128
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Oversampling ratio × 8 (16 × 8 = 128 for UART0-3; OSR for UART4).
    fn os8(&self) -> u128 {
        match self.kind {
            UartKind::Uart4 => {
                let osint = ((self.osr >> 4) & 0xF) as u128 + 1;
                let osfrac = ((self.osr >> 1) & 7) as u128;
                osint * 8 + osfrac
            }
            _ => 128,
        }
    }

    /// Bit time as a rational number of ps: (num, den).
    // TRLC-LINKS: REQ-SIM-011
    pub fn bit_time(&self) -> (u128, u128) {
        // PCLK cycles per bit = os8/8 · DL · (MUL + DIVADD) / MUL
        let mul = self.mulval();
        let cyc_num = self.os8() * self.divisor() * (mul + self.divaddval());
        let cyc_den = 8 * mul;
        let hz = self.pclk.max(1) as u128;
        (cyc_num * sim_core::PS_PER_S as u128, cyc_den * hz)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Baud rate (bits per second) for diagnostics and the board's rate checks.
    pub fn baud(&self) -> f64 {
        let (n, d) = self.bit_time();
        sim_core::PS_PER_S as f64 * d as f64 / n as f64
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn data_bits(&self) -> u8 {
        5 + (self.lcr & 3) as u8
    }

    // TRLC-LINKS: REQ-SIM-008
    fn parity_bits(&self) -> u8 {
        ((self.lcr >> 3) & 1) as u8
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Stop bits ×2 (1.5 stop bits = 3).
    fn stop2(&self) -> u8 {
        if self.lcr & 4 == 0 {
            2
        } else if self.lcr & 3 == 0 {
            3
        } else {
            4
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Frame length in half bits: start + data + parity + stop.
    fn frame_half_bits(&self) -> u128 {
        (2 * (1 + self.data_bits() + self.parity_bits()) + self.stop2()) as u128
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn half_bits_ps(&self, half_bits: u128) -> Ps {
        let (n, d) = self.bit_time();
        (half_bits * n / (2 * d)) as Ps
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub fn frame_ps(&self) -> Ps {
        self.half_bits_ps(self.frame_half_bits())
    }

    // TRLC-LINKS: REQ-SIM-008
    fn parity_of(&self, data: u8) -> bool {
        let ones = (data as u32 & ((1 << self.data_bits()) - 1)).count_ones() % 2 == 1;
        match (self.lcr >> 4) & 3 {
            0 => !ones, // odd: total number of 1s odd
            1 => ones,  // even
            2 => true,  // forced 1
            _ => false, // forced 0
        }
    }

    // ------------------------------------------------------------ interrupts

    // TRLC-LINKS: REQ-SIM-008
    fn rx_level_irq(&self) -> bool {
        let trig = if self.fifo_en { self.rx_trig } else { 1 };
        self.rbr.len() >= trig
    }

    // TRLC-LINKS: REQ-SIM-008
    fn rls(&self) -> bool {
        self.oe || self.rbr.front().is_some_and(|c| c.pe || c.fe || c.bi)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// IIR value (Table 393/394) without side effects.
    fn iir_value(&self) -> u32 {
        let fifo = if self.fifo_en { 0xC0 } else { 0 };
        fifo | (self.abeo as u32) << 8 | (self.abto as u32) << 9 | self.int_id()
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Interrupt identification of the highest-priority pending source (1 = none).
    fn int_id(&self) -> u32 {
        let on = |b: u32| self.ier & b != 0;
        let sources = [
            (on(4) && self.rls(), 0x6),
            (on(1) && self.rx_level_irq(), 0x4),
            (on(1) && self.cti, 0xC),
            (on(2) && self.thre_pending, 0x2),
            (self.modem_irq(), 0x0),
        ];
        sources.iter().find(|s| s.0).map_or(0x1, |s| s.1)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// UART1 modem status interrupt pending and enabled.
    fn modem_irq(&self) -> bool {
        self.kind == UartKind::Modem && self.ier & 8 != 0 && self.msr & 0xF != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        self.iir_value() & 1 == 0 || self.abeo || self.abto
    }

    // ------------------------------------------------------------ time

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Next time this UART changes state by itself.
    pub fn next_event(&self) -> Option<Ps> {
        let rx = self.rx_in.front().map(|f| self.rx_sample_time(f));
        let cti = (!self.rbr.is_empty() && !self.cti).then(|| self.rx_activity + self.cti_ps());
        [self.tx_event(), self.thre_at, rx, cti]
            .into_iter()
            .flatten()
            .min()
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// End of the frame in the shift register, or when the next character may start.
    fn tx_event(&self) -> Option<Ps> {
        match self.tsr {
            Some((_, end)) => Some(end),
            None => self.tx_pending().then_some(self.tx_free_at),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Characters wait in THR and the transmitter is enabled (TER TXEN).
    fn tx_pending(&self) -> bool {
        !self.thr.is_empty() && self.ter & 0x80 != 0
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// CTI timeout (Table 394): [(word length) × 7 − 2] × 8 + [(trigger − n) × 8 + 1] RCLKs,
    /// RCLK = 1/16 bit. Word length is taken as the frame length in bits.
    fn cti_ps(&self) -> Ps {
        let wl = self.frame_half_bits().div_ceil(2);
        let trig = if self.fifo_en { self.rx_trig } else { 1 } as i128;
        let n = self.rbr.len() as i128;
        let rclk = (wl as i128 * 7 - 2) * 8 + ((trig - n).max(0) * 8 + 1);
        let (bn, bd) = self.bit_time();
        (rclk as u128 * bn / (16 * bd)) as Ps
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Time at which a frame's character is complete in the receiver: middle of the first
    /// stop bit, with the receiver's own bit timing.
    fn rx_sample_time(&self, f: &WireFrame) -> Ps {
        let bits = 1 + self.data_bits() + self.parity_bits();
        f.start + self.half_bits_ps(2 * bits as u128 + 1)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub fn advance(&mut self, now: Ps, diag: &mut Diag) {
        while let Some(t) = self.next_event() {
            if t > now {
                break;
            }
            self.step(t, diag);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn step(&mut self, t: Ps, diag: &mut Diag) {
        self.step_tx(t);
        self.step_thre(t);
        self.step_rx(t, diag);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Transmitter: finish the frame on the wire and start the next character.
    fn step_tx(&mut self, t: Ps) {
        if self.tsr.is_some_and(|(_, end)| end <= t) {
            self.tsr = None;
        }
        if self.tsr.is_none() && self.tx_pending() && self.tx_free_at <= t {
            self.start_tx(t);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Move the next THR character into the shift register.
    fn start_tx(&mut self, t: Ps) {
        let data = self.thr.pop_front().unwrap();
        let start = self.tx_free_at.max(t);
        let frame = self.make_frame(start, data);
        let end = start + self.frame_ps();
        self.tsr = Some((start, end));
        self.tx_free_at = end;
        self.tx_out.push(frame);
        if self.thr.is_empty() {
            self.thr_emptied(start);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// THRE event (§18.6.5): at once if THR held two characters, else one character time
    /// (minus the stop bit) after the start.
    fn thr_emptied(&mut self, start: Ps) {
        if self.held_two {
            self.thre_pending = true;
        } else {
            let d = self.half_bits_ps(self.frame_half_bits() - self.stop2() as u128);
            self.thre_at = Some(start + d);
        }
        self.held_two = false;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// A delayed THRE event falls due.
    fn step_thre(&mut self, t: Ps) {
        if self.thre_at.is_some_and(|a| a <= t) {
            self.thre_at = None;
            if self.thr.is_empty() {
                self.thre_pending = true;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Receiver: take in the frames sampled by `t` and raise the character timeout.
    fn step_rx(&mut self, t: Ps, diag: &mut Diag) {
        while let Some(f) = self.rx_in.front().copied() {
            if self.rx_sample_time(&f) > t {
                break;
            }
            self.rx_in.pop_front();
            self.receive_frame(t, &f, diag);
        }
        if !self.rbr.is_empty() && !self.cti && self.rx_activity + self.cti_ps() <= t {
            self.cti = true;
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn make_frame(&self, start: Ps, data: u8) -> WireFrame {
        let (num, den) = self.bit_time();
        let db = self.data_bits();
        let mut levels = data as u32 & ((1 << db) - 1);
        let mut n = db;
        if self.parity_bits() == 1 {
            levels |= (self.parity_of(data) as u32) << n;
            n += 1;
        }
        let stops = self.stop2().div_ceil(2);
        for _ in 0..stops {
            levels |= 1 << n;
            n += 1;
        }
        if self.break_on {
            levels = 0;
        }
        WireFrame {
            start,
            bit_num: num,
            bit_den: den,
            levels,
            nbits: n,
            data_bits: db,
            has_parity: self.parity_bits() == 1,
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Sample a frame with this receiver's timing (§18.6.8 error definitions).
    fn receive_frame(&mut self, t: Ps, f: &WireFrame, diag: &mut Diag) {
        self.warn_rx_modes(t, diag);
        let s = self.sample_frame(f);
        self.rx_activity = t;
        self.cti = false;
        let c = RxChar {
            data: s.data,
            pe: s.pe && !s.bi,
            fe: s.fe && !s.bi,
            bi: s.bi,
        };
        self.push_rx(t, c, diag);
        if s.fe || s.pe || s.bi {
            diag.info(t, &format!("uart{}.rxerr", self.index), format!(
                "UART{} received {:#04x} with FE {} PE {} BI {} (line at {:.0} Bd, receiver at {:.0} Bd)",
                self.index, s.data, s.fe, s.pe, s.bi, 1e12 / f.bit_ps(), self.baud()));
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// Receive modes that are not modelled are reported.
    fn warn_rx_modes(&self, t: Ps, diag: &mut Diag) {
        if self.kind == UartKind::Uart4 && self.scictrl & 1 != 0 {
            diag.unimpl(
                t,
                "uart4.sci",
                "UART4 smart card mode: receive not modelled",
            );
        }
        if self.rs485ctrl & 7 != 0 {
            diag.unimpl(t, &format!("uart{}.rs485", self.index),
                "RS-485 receive modes (NMM/AAD/RXDIS) not modelled; characters are received normally");
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Sample each bit in its middle with this receiver's timing: the character with the raw
    /// parity, framing and break conditions.
    fn sample_frame(&self, f: &WireFrame) -> RxChar {
        let (bn, bd) = self.bit_time();
        // middle of bit k after the start edge (k = 0 is the start bit)
        let sample = |k: u128| f.level_at(f.start + ((2 * k + 1) * bn / (2 * bd)) as Ps);
        let db = self.data_bits() as u128;
        let mut data = 0u8;
        let mut all_zero = !sample(0);
        for k in 0..db {
            let b = sample(1 + k);
            all_zero &= !b;
            data |= (b as u8) << k;
        }
        let mut pe = false;
        let mut idx = 1 + db;
        if self.parity_bits() == 1 {
            let p = sample(idx);
            all_zero &= !p;
            pe = p != self.parity_of(data);
            idx += 1;
        }
        let stop = sample(idx);
        RxChar {
            data,
            pe,
            fe: !stop,
            bi: all_zero && !stop,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Store a received character, or flag an overrun when the FIFO is full.
    fn push_rx(&mut self, t: Ps, c: RxChar, diag: &mut Diag) {
        let cap = if self.fifo_en { FIFO } else { 1 };
        if self.rbr.len() >= cap {
            self.oe = true;
            diag.warn(
                t,
                &format!("uart{}.overrun", self.index),
                format!("UART{} receive overrun (FIFO full)", self.index),
            );
        } else {
            self.rbr.push_back(c);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// A frame arrives on RXD (routing to a pin is checked by the chip).
    pub fn receive(&mut self, f: WireFrame) {
        // keep arrival order by start time
        let pos = self
            .rx_in
            .iter()
            .position(|x| x.start > f.start)
            .unwrap_or(self.rx_in.len());
        self.rx_in.insert(pos, f);
        if self.acr & 1 != 0 {
            self.autobaud(f);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Auto-baud (§18.6.10): measure the start bit (mode 1) or start bit + LSB (mode 0) of the
    /// received frame and load DLM/DLL so that 16 · DL PCLK cycles equal one bit time.
    fn autobaud(&mut self, f: WireFrame) {
        let mode1 = self.acr & 2 != 0;
        // mode 0 needs bit 0 = 1 and bit 1 = 0 ("A"/"a"): falling edges 2 bit times apart
        let bits = if mode1 {
            1
        } else if f.levels & 3 == 1 {
            2
        } else {
            return;
        };
        let cycles =
            bits as u128 * f.bit_num * self.pclk as u128 / (f.bit_den * sim_core::PS_PER_S as u128);
        let dl = (cycles / (16 * bits as u128)).max(1);
        if dl > 0xFFFF {
            self.abto = self.ier & (1 << 9) != 0;
            if self.acr & 4 == 0 {
                self.acr &= !1;
            }
            return;
        }
        self.dll = (dl & 0xFF) as u32;
        self.dlm = (dl >> 8) as u32;
        self.acr &= !1;
        self.abeo = self.ier & (1 << 8) != 0;
    }

    // ------------------------------------------------------------ registers

    // TRLC-LINKS: REQ-SIM-008
    pub fn read(&mut self, (now, diag): (Ps, &mut Diag), (off, size): (u32, u8)) -> Option<u32> {
        let w = off & !3;
        let v = match self.lookup(&UART_READS, w) {
            Some(get) => get(self, now),
            None => {
                diag.warn(
                    now,
                    &format!("uart{}.rd.{w:x}", self.index),
                    format!("UART{} read of reserved offset {w:#x}", self.index),
                );
                0
            }
        };
        Some(lane_read(v, off, size))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The entry of `table` for word offset `w` on this UART (DLAB selects DLL/DLM).
    fn lookup<T: Copy>(&self, table: &[(u32, u8, T)], w: u32) -> Option<T> {
        let key = if self.lcr & 0x80 != 0 && w < 8 {
            w | DLAB
        } else {
            w
        };
        let k = self.kind_bit();
        table
            .iter()
            .find(|e| e.0 == key && e.1 & k != 0)
            .map(|e| e.2)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// This UART's bit in the register tables' availability masks.
    fn kind_bit(&self) -> u8 {
        match self.kind {
            UartKind::Plain => K_PLAIN,
            UartKind::Modem => K_MODEM,
            UartKind::Uart4 => K_UART4,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// RBR read: the oldest received character; restarts the character timeout.
    fn read_rbr(&mut self, now: Ps) -> u32 {
        let c = self.rbr.pop_front();
        self.rx_activity = now;
        self.cti = false;
        c.map(|c| c.data as u32).unwrap_or(0)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// IIR read: identifying a THRE interrupt clears it.
    fn read_iir(&mut self, _now: Ps) -> u32 {
        let v = self.iir_value();
        if v & 0xF == 0x2 {
            self.thre_pending = false;
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    /// LSR read clears OE and the top character's error flags (Table 397).
    fn read_lsr(&mut self, _now: Ps) -> u32 {
        let v = self.lsr();
        self.oe = false;
        if let Some(c) = self.rbr.front_mut() {
            c.pe = false;
            c.fe = false;
            c.bi = false;
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    /// LSR value (Table 397): RDR, OE, PE, FE, BI, THRE, TEMT, RXFE.
    fn lsr(&self) -> u32 {
        let top = self.rbr.front().map_or(0, |c| {
            1 | (c.pe as u32) << 2 | (c.fe as u32) << 3 | (c.bi as u32) << 4
        });
        let thre = self.thr.is_empty();
        let temt = thre && self.tsr.is_none();
        let rxfe = self.fifo_en && self.rbr.iter().any(|c| c.pe || c.fe || c.bi);
        top | (self.oe as u32) << 1 | (thre as u32) << 5 | (temt as u32) << 6 | (rxfe as u32) << 7
    }

    // TRLC-LINKS: REQ-SIM-008
    /// MSR read clears the change flags.
    fn read_msr(&mut self, _now: Ps) -> u32 {
        let v = self.msr;
        self.msr &= !0xF;
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn write(
        &mut self,
        (now, diag): (Ps, &mut Diag),
        (off, size): (u32, u8),
        value: u32,
    ) -> bool {
        let w = off & !3;
        let v = lane_merge(0, (off, size), value);
        match self.lookup(&UART_WRITES, w) {
            Some(set) => set(self, (now, diag), v),
            None => diag.warn(
                now,
                &format!("uart{}.wr.{w:x}", self.index),
                format!(
                    "UART{} write to read-only or reserved offset {w:#x}",
                    self.index
                ),
            ),
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// THR: queue a character for transmission.
    fn write_thr(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        let cap = if self.fifo_en { FIFO } else { 1 };
        if self.thr.len() >= cap {
            diag.warn(
                now,
                &format!("uart{}.txovf", self.index),
                format!(
                    "UART{} THR write with the TX FIFO full: character lost",
                    self.index
                ),
            );
        } else {
            self.thr.push_back(v as u8);
            self.held_two |= self.thr.len() >= 2;
        }
        self.thre_pending = false;
        self.thre_at = None;
        if self.tsr.is_none() && self.tx_free_at < now {
            self.tx_free_at = now;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// IER: interrupt enables (UART1 has the modem status enables).
    fn write_ier(&mut self, _ctx: (Ps, &mut Diag), v: u32) {
        let m = match self.kind {
            UartKind::Modem => 0x38F,
            _ => 0x307,
        };
        self.ier = v & m;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// FCR: FIFO enable, resets, DMA mode and receive trigger level.
    fn write_fcr(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        let en = v & 1 != 0;
        if en != self.fifo_en {
            // any transition clears the FIFOs (Table 395)
            self.rbr.clear();
            self.thr.clear();
        }
        self.fifo_en = en;
        if en {
            self.fifo_resets(v);
        } else {
            diag.warn(
                now,
                &format!("uart{}.nofifo", self.index),
                format!(
                    "UART{} FCR FIFOEN = 0: \"must not be used in the application\" (Table 395)",
                    self.index
                ),
            );
        }
        self.dma = en && v & 8 != 0;
        if self.dma {
            diag.unimpl(
                now,
                &format!("uart{}.dma", self.index),
                format!("UART{} DMA mode: GPDMA requests not modelled", self.index),
            );
        }
        self.rx_trig = [1, 4, 8, 14][((v >> 6) & 3) as usize];
    }

    // TRLC-LINKS: REQ-SIM-008
    /// FCR RX/TX FIFO reset bits.
    fn fifo_resets(&mut self, v: u32) {
        if v & 2 != 0 {
            self.rbr.clear();
            self.cti = false;
        }
        if v & 4 != 0 {
            self.thr.clear();
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// MCR (UART1): loopback and auto flow control are not modelled.
    fn write_mcr(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        self.mcr = v & 0xD3;
        if v & 0xD0 != 0 {
            diag.unimpl(
                now,
                "uart1.mcr",
                "UART1 loopback / auto-RTS / auto-CTS not modelled",
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// ACR: auto-baud control; bits 8/9 clear the auto-baud interrupts.
    fn write_acr(&mut self, _ctx: (Ps, &mut Diag), v: u32) {
        if v & (1 << 8) != 0 {
            self.abeo = false;
        }
        if v & (1 << 9) != 0 {
            self.abto = false;
        }
        self.acr = v & 7;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// FDR: fractional divider; invalid pairs and too small DLL are reported (§18.6.11).
    fn write_fdr(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        let (div, mul) = (v & 0xF, (v >> 4) & 0xF);
        if mul == 0 || div >= mul {
            diag.warn(now, &format!("uart{}.fdr", self.index), format!(
                "UART{} FDR {v:#x}: MULVAL >= 1 and DIVADDVAL < MULVAL required (§18.6.11); output undefined",
                self.index));
        }
        if div > 0 && self.dlm == 0 && self.dll <= 2 {
            diag.warn(
                now,
                &format!("uart{}.fdr.dll", self.index),
                format!(
                    "UART{}: DIVADDVAL > 0 with DLM = 0 needs DLL > 2 (§18.6.11)",
                    self.index
                ),
            );
        }
        self.fdr = v & 0xFF;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// UART4 ICR: IrDA mode is not modelled.
    fn write_icr(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        self.icr = v & 0x3FF;
        if v & 1 != 0 {
            diag.unimpl(now, "uart4.irda", "UART4 IrDA mode not modelled");
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// UART4 SCICTRL: smart card mode is not modelled.
    fn write_scictrl(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        self.scictrl = v;
        if v & 1 != 0 {
            diag.unimpl(now, "uart4.sci", "UART4 smart card mode not modelled");
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// UART4 SYNCCTRL: synchronous mode is not modelled.
    fn write_syncctrl(&mut self, (now, diag): (Ps, &mut Diag), v: u32) {
        self.syncctrl = v;
        if v & 1 != 0 {
            diag.unimpl(now, "uart4.sync", "UART4 synchronous mode not modelled");
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Characters waiting in the receive FIFO (for tests and traces).
    /// A read at `off` has no side effect now (for poll-loop fast-forward).
    pub fn read_is_pure(&self, off: u32) -> bool {
        let dlab = self.lcr & 0x80 != 0;
        match off & !3 {
            0x00 => dlab,
            0x08 => self.iir_value() & 0xF != 0x2,
            0x14 => !self.rls(),
            0x18 => self.kind != UartKind::Modem || self.msr & 0xF == 0,
            _ => true,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn rx_fifo_len(&self) -> usize {
        self.rbr.len()
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Free places in the transmit FIFO.
    pub fn tx_room(&self) -> usize {
        let cap = if self.fifo_en { FIFO } else { 1 };
        cap.saturating_sub(self.thr.len())
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn tx_idle(&self) -> bool {
        self.thr.is_empty() && self.tsr.is_none()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn d() -> Diag {
        let mut d = Diag::new();
        d.echo = false;
        d
    }

    fn setup(u: &mut Uart, dg: &mut Diag) {
        // spec 06 §3.1: 250 000 Bd at 96 MHz, DLL 24, FDR 0x10, 8N1, FIFOs on
        u.set_pclk(96_000_000);
        u.write((0, dg), (0x0C, 4), 0x83);
        u.write((0, dg), (0x00, 4), 24);
        u.write((0, dg), (0x04, 4), 0);
        u.write((0, dg), (0x0C, 4), 0x03);
        u.write((0, dg), (0x28, 4), 0x10);
        u.write((0, dg), (0x08, 4), 0x07);
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn reset_values() {
        let mut u = Uart::new(0, UartKind::Plain);
        let mut dg = d();
        assert_eq!(u.read((0, &mut dg), (0x08, 4)), Some(0x01)); // IIR
        assert_eq!(u.read((0, &mut dg), (0x14, 4)), Some(0x60)); // LSR
        assert_eq!(u.read((0, &mut dg), (0x28, 4)), Some(0x10)); // FDR
        assert_eq!(u.read((0, &mut dg), (0x30, 4)), Some(0x80)); // TER
        u.write((0, &mut dg), (0x0C, 4), 0x80);
        assert_eq!(u.read((0, &mut dg), (0x00, 4)), Some(0x01)); // DLL
    }

    // TRLC-LINKS: REQ-SIM-011
    #[test]
    fn baud_formula_examples() {
        // §18.6.11.1.2: PCLK 12 MHz, DLL 4, DIVADDVAL 5, MULVAL 8 -> 115384 Bd
        let mut u = Uart::new(0, UartKind::Plain);
        let mut dg = d();
        u.set_pclk(12_000_000);
        u.write((0, &mut dg), (0x0C, 4), 0x83);
        u.write((0, &mut dg), (0x00, 4), 4);
        u.write((0, &mut dg), (0x0C, 4), 0x03);
        u.write((0, &mut dg), (0x28, 4), 0x85);
        assert!((u.baud() - 115_384.6).abs() < 0.1, "{}", u.baud());
        let mut u = Uart::new(0, UartKind::Plain);
        setup(&mut u, &mut dg);
        assert!((u.baud() - 250_000.0).abs() < 1e-6);
        // UART4 OSR example §19.6.13: 24 MHz, OSINT 6, OSFRAC 3 -> 7.375 clocks per bit
        let mut u4 = Uart::new(4, UartKind::Uart4);
        u4.set_pclk(24_000_000);
        u4.write((0, &mut dg), (0x2C, 4), (6 << 4) | (3 << 1));
        assert!((u4.baud() - 24e6 / 7.375).abs() < 1.0);
    }

    const T0: Ps = 1_000_000;

    /// UART0 at 250 kBd with the THRE interrupt on, "RE" written at T0.
    fn two_chars_queued() -> (Uart, Diag) {
        let mut u = Uart::new(0, UartKind::Plain);
        let mut dg = d();
        setup(&mut u, &mut dg);
        u.write((T0, &mut dg), (0x04, 4), 2); // THRE interrupt enable
        u.write((T0, &mut dg), (0x00, 4), b'R' as u32);
        u.write((T0, &mut dg), (0x00, 4), b'E' as u32);
        (u, dg)
    }

    // TRLC-LINKS: REQ-SIM-011
    #[test]
    fn tx_timing() {
        let (mut u, mut dg) = two_chars_queued();
        u.advance(T0, &mut dg);
        assert_eq!(u.tx_out.len(), 1);
        assert_eq!(u.tx_out[0].start, T0);
        assert_eq!(u.tx_out[0].data(8), b'R');
        // 10 bits at 4 µs
        assert_eq!(u.frame_ps(), 40_000_000);
        u.advance(T0 + 40_000_000, &mut dg);
        assert_eq!(u.tx_out.len(), 2);
        assert_eq!(u.tx_out[1].start, T0 + 40_000_000);
    }

    // TRLC-LINKS: REQ-SIM-011
    #[test]
    fn thre_after_two_chars() {
        let (mut u, mut dg) = two_chars_queued();
        let t1 = T0 + 40_000_000;
        u.advance(t1, &mut dg);
        // FIFO held two characters: THRE pending as soon as the THR empties
        assert!(u.irq());
        assert_eq!(u.read((t1, &mut dg), (0x08, 4)).unwrap() & 0xF, 0x2);
        assert!(!u.irq()); // cleared by the IIR read
        let lsr = u.read((t1, &mut dg), (0x14, 4)).unwrap();
        assert_eq!(lsr & 0x60, 0x20); // THRE, not TEMT
        u.advance(T0 + 80_000_000, &mut dg);
        let lsr = u.read((T0 + 80_000_000, &mut dg), (0x14, 4)).unwrap();
        assert_eq!(lsr & 0x60, 0x60);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    #[test]
    fn thre_single_char_delay() {
        let mut u = Uart::new(0, UartKind::Plain);
        let mut dg = d();
        setup(&mut u, &mut dg);
        u.write((0, &mut dg), (0x04, 4), 2);
        u.write((0, &mut dg), (0x00, 4), 0x55);
        u.advance(0, &mut dg);
        assert!(!u.irq());
        // one character time minus the stop bit: 9 bits = 36 µs
        u.advance(35_999_999, &mut dg);
        assert!(!u.irq());
        u.advance(36_000_000, &mut dg);
        assert!(u.irq());
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn rx_fifo_trigger_cti_and_errors() {
        let mut u = Uart::new(0, UartKind::Plain);
        let mut dg = d();
        setup(&mut u, &mut dg);
        u.write((0, &mut dg), (0x08, 4), 0x47); // trigger 4
        u.write((0, &mut dg), (0x04, 4), 5); // RDA + RLS
        for i in 0..3u8 {
            u.receive(WireFrame::from_byte(
                (i as u64 * 40_000_000, 250_000),
                0x30 + i,
                (8, None, 1),
            ));
        }
        u.advance(120_000_000, &mut dg);
        assert_eq!(u.rx_fifo_len(), 3);
        assert!(!u.irq());
        // CTI after ~3.5-4.5 character times of silence
        u.advance(120_000_000 + 4 * 40_000_000 + 40_000_000, &mut dg);
        assert_eq!(u.read((0, &mut dg), (0x08, 4)).unwrap() & 0xF, 0xC);
        assert_eq!(u.read((0, &mut dg), (0x00, 4)), Some(0x30));
        // a frame at the wrong rate gives a framing error (RLS) once it is at the top of the FIFO
        let t = 400_000_000;
        u.read((t, &mut dg), (0x00, 4));
        u.read((t, &mut dg), (0x00, 4));
        u.receive(WireFrame::from_byte((t, 125_000), 0x00, (8, None, 1)));
        u.advance(t + 100_000_000, &mut dg);
        assert_eq!(u.read((t, &mut dg), (0x08, 4)).unwrap() & 0xF, 0x6);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    #[test]
    fn baud_tolerance() {
        // 3 % slow sender still decodes, 8 % does not
        let mut u = Uart::new(0, UartKind::Plain);
        let mut dg = d();
        setup(&mut u, &mut dg);
        u.receive(WireFrame::from_byte((0, 242_500), 0xA5, (8, None, 1)));
        u.advance(100_000_000, &mut dg);
        assert_eq!(u.read((0, &mut dg), (0x14, 4)).unwrap() & 0x9F, 0x01);
        assert_eq!(u.read((0, &mut dg), (0x00, 4)), Some(0xA5));
        u.receive(WireFrame::from_byte(
            (200_000_000, 230_000),
            0x55,
            (8, None, 1),
        ));
        u.advance(300_000_000, &mut dg);
        let lsr = u.read((0, &mut dg), (0x14, 4)).unwrap();
        let rbr = u.read((0, &mut dg), (0x00, 4)).unwrap();
        assert!(lsr & 0x08 != 0 || rbr != 0x55, "lsr {lsr:#x} rbr {rbr:#x}");
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    #[test]
    fn uart_char_round_trip() {
        let f = WireFrame::from_byte((100, 250_000), 0x52, (8, None, 1));
        let c = f.to_uart_char();
        assert_eq!(
            (c.at, c.data, c.bits, c.bit_ps, c.parity, c.stop_bits),
            (100, 0x52, 8, 4_000_000, None, 1)
        );
        assert!(!c.framing_error);
        let g = WireFrame::from_uart_char(&c);
        assert_eq!(
            (g.levels, g.nbits, g.bit_ps()),
            (f.levels, f.nbits, f.bit_ps())
        );
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn overrun() {
        let mut u = Uart::new(0, UartKind::Plain);
        let mut dg = d();
        setup(&mut u, &mut dg);
        for i in 0..17u64 {
            u.receive(WireFrame::from_byte(
                (i * 40_000_000, 250_000),
                i as u8,
                (8, None, 1),
            ));
        }
        u.advance(17 * 40_000_000, &mut dg);
        assert_eq!(u.rx_fifo_len(), 16);
        assert_eq!(u.read((0, &mut dg), (0x14, 4)).unwrap() & 2, 2);
        assert_eq!(u.read((0, &mut dg), (0x14, 4)).unwrap() & 2, 0);
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn autobaud_mode0() {
        let mut u = Uart::new(0, UartKind::Plain);
        let mut dg = d();
        u.set_pclk(12_000_000);
        u.write((0, &mut dg), (0x0C, 4), 3);
        u.write((0, &mut dg), (0x08, 4), 1);
        u.write((0, &mut dg), (0x04, 4), 1 << 8);
        u.write((0, &mut dg), (0x20, 4), 1);
        u.receive(WireFrame::from_byte((0, 9600), b'A', (8, None, 1)));
        assert!(u.irq());
        u.write((0, &mut dg), (0x0C, 4), 0x83);
        let dl = u.read((0, &mut dg), (0, 4)).unwrap() | u.read((0, &mut dg), (4, 4)).unwrap() << 8;
        assert_eq!(dl, 78); // 12e6 / (16 · 9600) = 78.1
    }
}
