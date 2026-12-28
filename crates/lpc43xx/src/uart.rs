// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! USART0/2/3 (UM10503 ch. 39) and UART1 with modem control (ch. 40): 16550-style UARTs with
//! 16-byte FIFOs, fractional baud generator, character-level timing.
//!
//! Timing: a character occupies (start + data + parity + stop) bit times, bit time =
//! oversampling x DL x (1 + DIVADDVAL/MULVAL) / PCLK (§39.6.13, OSR Table 935; UART1 always
//! oversamples 16x). Transmit: THR -> TX FIFO -> shift register; each character is handed to
//! the board when its stop bit has been sent ([`Uart::take_tx`], stamped with the start time).
//! Receive: the board delivers complete characters with [`Uart::receive`].
//!
//! Interrupts per Table 926 (RLS > RDA/CTI > THRE > modem status). DMA requests per §39.6.6.1:
//! RX when the FIFO level reaches the trigger level or on a character time-out; TX while the
//! TX FIFO is not full. Only BREQ lines exist for the UARTs (Table 327).
//! Not modelled (reported): auto-baud, IrDA, smart card, synchronous mode, RS-485 address
//! detection, half-duplex turnaround.

use crate::bus::{lane_read, Access, Peripheral};
use crate::diag::Diag;
use sim_core::signal::UartChar;
use sim_core::{Ps, PS_PER_S};
use std::collections::VecDeque;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum UartKind {
    /// USART0, USART2 or USART3.
    Usart(u8),
    Uart1,
}

const FIFO: usize = 16;

#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct RxEntry {
    data: u8,
    /// LSR error bits 4:2 (BI, FE, PE) belonging to this character.
    err: u8,
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Uart {
    pub kind: UartKind,
    #[cfg_attr(
        feature = "snapshot",
        serde(deserialize_with = "sim_core::snap::leak_str")
    )]
    name: sim_core::StaticStr,
    pclk: Option<u64>,
    dll: u8,
    dlm: u8,
    ier: u32,
    lcr: u8,
    fcr: u8,
    mcr: u8,
    msr: u8,
    scr: u8,
    acr: u32,
    icr: u32,
    fdr: u8,
    osr: u32,
    hden: u32,
    scictrl: u32,
    rs485ctrl: u32,
    rs485adrmatch: u32,
    rs485dly: u32,
    syncctrl: u32,
    ter: u32,
    rx: VecDeque<RxEntry>,
    /// Characters on the RXD line not yet complete (they enter the FIFO at their end).
    rx_line: VecDeque<UartChar>,
    last_rbr: u8,
    /// Overrun (sticky until LSR read).
    oe: bool,
    tx: VecDeque<u8>,
    /// Character in the shift register: (data, start time, end time).
    tsr: Option<(u8, Ps, Ps)>,
    thre_int: bool,
    thre_int_at: Option<Ps>,
    /// Time of the last RX FIFO activity, for the character time-out.
    rx_activity: Ps,
    cti: bool,
    out: Vec<UartChar>,
    /// Modem inputs (true = asserted, i.e. pin low).
    modem_in: [bool; 4],
    diag: Diag,
}

impl Uart {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(kind: UartKind, diag: Diag) -> Self {
        Self::new_raw(kind, diag)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Register reset values (Table 919 / Table 946).
    pub fn reset(&mut self) {
        let pclk = self.pclk;
        let kind = self.kind;
        let modem = self.modem_in;
        *self = Uart {
            pclk,
            kind,
            modem_in: modem,
            ..Uart::new_raw(kind, self.diag.clone())
        };
    }

    // TRLC-LINKS: REQ-SIM-008
    fn new_raw(kind: UartKind, diag: Diag) -> Self {
        Uart {
            kind,
            name: match kind {
                UartKind::Usart(0) => "USART0",
                UartKind::Usart(2) => "USART2",
                UartKind::Usart(3) => "USART3",
                UartKind::Usart(_) => "USART?",
                UartKind::Uart1 => "UART1",
            },
            pclk: None,
            dll: 1,
            dlm: 0,
            ier: 0,
            lcr: 0,
            fcr: 0,
            mcr: 0,
            msr: 0,
            scr: 0,
            acr: 0,
            icr: 0,
            fdr: 0x10,
            osr: 0xF0,
            hden: 0,
            scictrl: 0,
            rs485ctrl: 0,
            rs485adrmatch: 0,
            rs485dly: 0,
            syncctrl: 0,
            ter: if kind == UartKind::Uart1 { 0x80 } else { 0x01 },
            rx: VecDeque::new(),
            rx_line: VecDeque::new(),
            last_rbr: 0,
            oe: false,
            tx: VecDeque::new(),
            tsr: None,
            thre_int: false,
            thre_int_at: None,
            rx_activity: 0,
            cti: false,
            out: vec![],
            modem_in: [false; 4],
            diag,
        }
    }

    // TRLC-LINKS: REQ-SIM-012
    /// Function clock (BASE_UARTn_CLK through its CCU2 branch). None = stopped.
    pub fn set_pclk(&mut self, hz: Option<u64>) {
        self.pclk = hz;
    }

    // TRLC-LINKS: REQ-SIM-008
    fn dlab(&self) -> bool {
        self.lcr & 0x80 != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    fn fifo_on(&self) -> bool {
        self.fcr & 1 != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    fn rx_depth(&self) -> usize {
        if self.fifo_on() {
            FIFO
        } else {
            1
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    fn trigger(&self) -> usize {
        if !self.fifo_on() {
            return 1;
        }
        [1, 4, 8, 14][(self.fcr >> 6) as usize & 3]
    }
    // TRLC-LINKS: REQ-SIM-008
    fn tx_enabled(&self) -> bool {
        match self.kind {
            UartKind::Uart1 => self.ter & 0x80 != 0,
            _ => self.ter & 1 != 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Data bits per character from LCR.
    pub fn data_bits(&self) -> u8 {
        5 + (self.lcr & 3)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Oversampling ratio x 8 (OSR on the USARTs, fixed 16 on UART1).
    fn os_x8(&self) -> u64 {
        match self.kind {
            UartKind::Uart1 => 128,
            _ => (((self.osr >> 4) & 0xF) as u64 + 1) * 8 + ((self.osr >> 1) & 7) as u64,
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Bit time in ps, None if the clock is off or the divisor is 0.
    pub fn bit_ps(&self) -> Option<Ps> {
        let pclk = self.pclk? as u128;
        let dl = ((self.dlm as u128) << 8) | self.dll as u128;
        if dl == 0 {
            return None;
        }
        let mul = (self.fdr >> 4) as u128;
        let add = (self.fdr & 0xF) as u128;
        // FDR: MULVAL >= 1, DIVADDVAL < MULVAL; otherwise the divider is bypassed (§39.6.13).
        let (mul, add) = if mul == 0 || add >= mul {
            (1, 0)
        } else {
            (mul, add)
        };
        // bit = os/8 * dl * (mul + add)/mul / pclk  [s]
        let num = self.os_x8() as u128 * dl * (mul + add) * PS_PER_S as u128;
        let den = 8 * mul * pclk;
        Some((num / den) as Ps)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Baud rate in Hz (for wiring checks against the peer).
    pub fn baud(&self) -> Option<f64> {
        self.bit_ps().map(|b| PS_PER_S as f64 / b as f64)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn char_bits_x2(&self) -> u64 {
        let wl = self.data_bits() as u64;
        let parity = (self.lcr >> 3) & 1;
        // Stop bits: 1, or 2 (1.5 for 5-bit characters) when SBS = 1 (Table 928).
        let stop_x2 = if self.lcr & 4 == 0 {
            2
        } else if wl == 5 {
            3
        } else {
            4
        };
        2 * (1 + wl + parity as u64) + stop_x2
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Time of one character in ps.
    pub fn char_ps(&self) -> Option<Ps> {
        self.bit_ps().map(|b| b * self.char_bits_x2() / 2)
    }

    // ---------------------------------------------------------------- board side

    // TRLC-LINKS: REQ-SIM-008
    /// A character on RXD (`at` = its start-bit edge). It enters the FIFO when its stop bit
    /// has been sampled; the board may deliver it early.
    pub fn receive(&mut self, c: UartChar) {
        self.catch_up(c.at);
        self.rx_line.push_back(c);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Sample a character at its end against this UART's line settings.
    fn sample(&mut self, c: UartChar) {
        let end = c.end();
        if self.pclk.is_none() {
            self.diag.misuse(
                end,
                self.name,
                "character received while the UART clock is off: lost",
            );
            return;
        }
        if self.mcr & 0x10 != 0 && self.kind == UartKind::Uart1 {
            return; // loopback: RXD is disconnected (Table 956 LMS)
        }
        let line = line_errors(&c);
        let (data, rate) = self.rate_check(&c);
        let format = self.format_errors(&c);
        self.push_rx(end, data, line | rate | format);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Bit-rate mismatch: the receiver finds the start edge within one oversampling clock
    /// and samples each bit in its middle, so the stop bit is sampled (1 + data + parity +
    /// 0.5) of its bit times after the edge. If the accumulated error exceeds half a bit
    /// minus one oversampling clock, the stop sample misses: framing error, data garbage.
    /// Returns (data, error bits).
    fn rate_check(&self, c: &UartChar) -> (u8, u8) {
        let data = (c.data & 0xFF) as u8;
        let Some(mine) = self.bit_ps() else {
            return (data, 0);
        };
        let diff = mine.abs_diff(c.bit_ps) as f64 / mine as f64;
        let n_mid = 1.5 + c.bits as f64 + c.parity.map_or(0.0, |_| 1.0);
        let os = self.os_x8() as f64 / 8.0;
        let mismatch = diff * n_mid > 0.5 - 1.0 / os;
        if !mismatch {
            return (data, 0);
        }
        self.diag.misuse(
            c.end(),
            self.name,
            format!(
                "received at {} baud, configured {:.0}",
                PS_PER_S / c.bit_ps.max(1),
                PS_PER_S as f64 / mine as f64
            ),
        );
        (0xFF, 1 << 3)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Character length against LCR (framing error) and the parity check.
    fn format_errors(&self, c: &UartChar) -> u8 {
        let mut err = 0;
        if c.bits != self.data_bits() {
            self.diag.misuse(
                c.end(),
                self.name,
                format!(
                    "received {}-bit character, LCR says {}",
                    c.bits,
                    self.data_bits()
                ),
            );
            err |= 1 << 3;
        }
        if self.lcr & 8 != 0 {
            err |= self.parity_error(c);
        }
        err
    }

    // TRLC-LINKS: REQ-SIM-008
    /// PE on a parity mismatch; without a parity bit the receiver samples the stop bit where
    /// it expects parity: framing error.
    fn parity_error(&self, c: &UartChar) -> u8 {
        match c.parity {
            None => 1 << 3,
            Some(p) if p != self.parity_of(c.data) => 1 << 2,
            Some(_) => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Parity bit for a character under LCR.PS (Table 928).
    fn parity_of(&self, data: u16) -> bool {
        let ones = (data & ((1u16 << self.data_bits()) - 1)).count_ones() & 1 == 1;
        match (self.lcr >> 4) & 3 {
            0 => !ones, // odd: total number of ones odd
            1 => ones,  // even
            2 => true,  // forced 1
            _ => false, // forced 0
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn push_rx(&mut self, at: Ps, data: u8, err: u8) {
        if self.rx.len() >= self.rx_depth() {
            // Overrun: the new character is lost, FIFO kept (Table 929 OE).
            self.oe = true;
        } else {
            self.rx.push_back(RxEntry { data, err });
        }
        self.rx_activity = at;
        self.cti = false;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Characters completed on TXD since the last call.
    pub fn take_tx(&mut self) -> Vec<UartChar> {
        std::mem::take(&mut self.out)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// UART1 modem inputs (true = asserted): [CTS, DSR, RI, DCD].
    pub fn set_modem_inputs(&mut self, new: [bool; 4]) {
        for (i, (&n, &o)) in new.iter().zip(&self.modem_in).enumerate() {
            // Delta bits; TERI only on the trailing edge of RI (Table 958).
            if n != o && (i != 2 || !n) {
                self.msr |= 1 << i;
            }
        }
        self.modem_in = new;
    }

    // ---------------------------------------------------------------- time

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub fn next_event(&self) -> Option<Ps> {
        let mut t = self.tsr.map(|(_, _, end)| end);
        let mut m = |x: Option<Ps>| {
            if let Some(x) = x {
                t = Some(t.map_or(x, |t: Ps| t.min(x)));
            }
        };
        m(self.thre_int_at);
        m(self.rx_line.front().map(|c| c.end()));
        if self.cti_pending() {
            m(self.cti_at());
        }
        t
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Characters wait in the RX FIFO without a character time-out yet.
    fn cti_pending(&self) -> bool {
        !self.rx.is_empty() && !self.cti && self.fifo_on()
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn cti_at(&self) -> Option<Ps> {
        // 3.5 to 4.5 character times without FIFO activity (Table 926); 4 is used.
        self.char_ps().map(|c| self.rx_activity + 4 * c)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Process everything due at or before `now`.
    pub fn advance(&mut self, now: Ps) {
        self.catch_up(now);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn catch_up(&mut self, now: Ps) {
        loop {
            let tx = self.finish_tx(now);
            let rx = self.finish_rx(now);
            let thre = self.thre_due(now);
            let cti = self.cti_due(now);
            if ![tx, rx, thre, cti].contains(&true) {
                break;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The character in the shift register has been sent by `now`: hand it to the board
    /// (and, in UART1 loopback, to the receiver) and load the next one.
    fn finish_tx(&mut self, now: Ps) -> bool {
        let Some((d, start, end)) = self.tsr else {
            return false;
        };
        if end > now {
            return false;
        }
        let c = self.tx_char(d, start);
        self.out.push(c);
        if self.kind == UartKind::Uart1 && self.mcr & 0x10 != 0 {
            self.push_rx(end, d, 0);
        }
        self.tsr = None;
        self.start_tx(end);
        true
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// A transmitted character as seen on TXD.
    fn tx_char(&self, d: u8, start: Ps) -> UartChar {
        UartChar {
            at: start,
            data: d as u16,
            bits: self.data_bits(),
            framing_error: false,
            bit_ps: self.bit_ps().unwrap_or(0),
            parity: (self.lcr & 8 != 0).then(|| self.parity_of(d as u16)),
            stop_bits: if self.lcr & 4 != 0 { 2 } else { 1 },
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The next character on RXD has ended by `now`: sample it.
    fn finish_rx(&mut self, now: Ps) -> bool {
        let Some(c) = self.rx_line.front().copied() else {
            return false;
        };
        if c.end() > now {
            return false;
        }
        self.rx_line.pop_front();
        self.sample(c);
        true
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The delayed THRE interrupt of the first character is due.
    fn thre_due(&mut self, now: Ps) -> bool {
        let Some(t) = self.thre_int_at else {
            return false;
        };
        if t > now {
            return false;
        }
        self.thre_int_at = None;
        self.thre_int |= self.tx.is_empty();
        true
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The character time-out is due.
    fn cti_due(&mut self, now: Ps) -> bool {
        if !self.cti_pending() {
            return false;
        }
        let Some(t) = self.cti_at() else {
            return false;
        };
        if t > now {
            return false;
        }
        self.cti = true;
        true
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Move the next FIFO character into the shift register at time `at`.
    fn start_tx(&mut self, at: Ps) {
        if self.tsr.is_some() || !self.tx_enabled() || self.cts_hold() {
            return;
        }
        let Some(c) = self.tx.pop_front() else { return };
        let Some(ct) = self.char_ps() else {
            self.diag.misuse(
                at,
                self.name,
                "transmit with the UART clock off or DL = 0: character stuck",
            );
            self.tx.push_front(c);
            return;
        };
        self.tsr = Some((c, at, at + ct));
        // THR empty again: THRE interrupt (immediately; the one-character delay of §39.6.4
        // applies to the first character only and is modelled in write_thr).
        if self.tx.is_empty() && self.thre_int_at.is_none() {
            self.thre_int = true;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// UART1 auto-CTS: transmission held while CTS is deasserted (MCR bit 7 CTSEN).
    fn cts_hold(&self) -> bool {
        self.kind == UartKind::Uart1 && self.mcr & 0x80 != 0 && !self.modem_in[0]
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write_thr(&mut self, now: Ps, v: u8) {
        let depth = if self.fifo_on() { FIFO } else { 1 };
        if self.tx.len() >= depth {
            self.diag.misuse(
                now,
                self.name,
                "THR written while the TX FIFO is full: character lost",
            );
            return;
        }
        let idle = self.tsr.is_none() && self.tx.is_empty();
        self.thre_int = false;
        self.tx.push_back(v);
        self.start_tx(now);
        if idle && self.tsr.is_some() {
            // First character after an idle period: THRE interrupt after one character time
            // minus the stop bit (UM10503 §39.6.4 initialisation condition).
            self.thre_int = false;
            let stop = self.bit_ps().unwrap_or(0) * if self.lcr & 4 != 0 { 2 } else { 1 };
            self.thre_int_at = self.char_ps().map(|c| now + c.saturating_sub(stop));
        }
    }

    // ---------------------------------------------------------------- status

    // TRLC-LINKS: REQ-SIM-008
    /// A read of `off` has no side effect now (LSR without error bits to clear, IIR without a
    /// THRE interrupt to clear, never RBR/MSR).
    pub fn read_is_pure(&self, off: u32) -> bool {
        match off & !3 {
            0x00 => self.dlab(),
            0x08 => self.intid() != 0x2,
            0x14 => self.lsr() & 0x1E == 0,
            0x18 => self.kind != UartKind::Uart1,
            _ => true,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn lsr(&self) -> u32 {
        let top_err = self.rx.front().map_or(0, |e| e.err as u32);
        let temt = self.tx.is_empty() && self.tsr.is_none();
        let rxfe = self.rx.iter().any(|e| e.err != 0);
        (!self.rx.is_empty() as u32)
            | (self.oe as u32) << 1
            | top_err
            | (self.tx.is_empty() as u32) << 5
            | (temt as u32) << 6
            | (rxfe as u32) << 7
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Interrupt identification (IIR[3:0]); 0x1 = none. Priorities per Table 926.
    fn intid(&self) -> u32 {
        let (rls, rda, cti) = self.rx_int_sources();
        let (thre, ms) = self.tx_int_sources();
        [(rls, 0x6), (rda, 0x4), (cti, 0xC), (thre, 0x2), (ms, 0x0)]
            .iter()
            .find(|s| s.0)
            .map_or(0x1, |s| s.1)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Receive line status, receive data available, character time-out (enabled ones).
    fn rx_int_sources(&self) -> (bool, bool, bool) {
        let rls = self.ier & 4 != 0 && self.lsr() & 0x1E != 0;
        let rda = self.ier & 1 != 0 && self.rx.len() >= self.trigger();
        let cti = self.ier & 1 != 0 && self.cti && !self.rx.is_empty();
        (rls, rda, cti)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// THRE and (UART1) modem status (enabled ones).
    fn tx_int_sources(&self) -> (bool, bool) {
        let thre = self.ier & 2 != 0 && self.thre_int;
        let ms = self.kind == UartKind::Uart1 && self.ier & 8 != 0 && self.msr & 0xF != 0;
        (thre, ms)
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        self.intid() != 0x1
    }

    // TRLC-LINKS: REQ-SIM-008
    /// GPDMA receive request (BREQ): FIFO at trigger level or character time-out.
    pub fn dma_rx_req(&self) -> bool {
        let level = self.rx.len() >= self.trigger() || (self.cti && !self.rx.is_empty());
        self.fifo_on() && self.fcr & 8 != 0 && level
    }
    // TRLC-LINKS: REQ-SIM-008
    /// GPDMA transmit request (BREQ): TX FIFO not full.
    pub fn dma_tx_req(&self) -> bool {
        self.fifo_on() && self.fcr & 8 != 0 && self.tx.len() < FIFO
    }

    // TRLC-LINKS: REQ-SIM-008
    fn read_rbr(&mut self, now: Ps) -> u32 {
        if let Some(e) = self.rx.pop_front() {
            self.last_rbr = e.data;
            self.rx_activity = now;
            self.cti = false;
        }
        self.last_rbr as u32
    }

    // TRLC-LINKS: REQ-SIM-008
    fn msr_value(&self) -> u32 {
        let mut v = self.msr as u32 & 0xF;
        let st = if self.mcr & 0x10 != 0 {
            // Loopback: CTS = RTS, DSR = DTR, RI and DCD read 0 (Table 956).
            [self.mcr & 2 != 0, self.mcr & 1 != 0, false, false]
        } else {
            self.modem_in
        };
        for (i, s) in st.iter().enumerate() {
            if *s {
                v |= 1 << (4 + i);
            }
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The table entry of a plain register present on this UART kind.
    fn reg(&self, o: u32) -> Option<&'static Reg> {
        let usart = self.kind != UartKind::Uart1;
        REGS.iter().find(|r| {
            r.0 == o
                && match r.1 {
                    Avail::All => true,
                    Avail::Usart => usart,
                    Avail::Uart1 => !usart,
                }
        })
    }

    // TRLC-LINKS: REQ-SIM-008
    /// RBR/DLL (0x00) and IER/DLM (0x04) by LCR.DLAB.
    fn read_dlab_pair(&mut self, o: u32, now: Ps) -> u32 {
        match (o, self.dlab()) {
            (0x00, true) => self.dll as u32,
            (0x00, false) => self.read_rbr(now),
            (_, true) => self.dlm as u32,
            _ => self.ier,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// THR/DLL (0x00) and IER/DLM (0x04) by LCR.DLAB.
    fn write_dlab_pair(&mut self, o: u32, now: Ps, value: u32) {
        let v8 = (value & 0xFF) as u8;
        match (o, self.dlab()) {
            (0x00, true) => self.dll = v8,
            (0x00, false) => self.write_thr(now, v8),
            (_, true) => self.dlm = v8,
            _ => self.write_ier(value),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// IIR; the read clears a THRE interrupt it reports.
    fn read_iir(&mut self) -> u32 {
        let id = self.intid();
        if id == 0x2 {
            self.thre_int = false;
        }
        id | if self.fifo_on() { 0xC0 } else { 0 }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// LSR; the read clears OE and the top character's PE/FE/BI (Table 929).
    fn read_lsr(&mut self) -> u32 {
        let v = self.lsr();
        self.oe = false;
        if let Some(top) = self.rx.front_mut() {
            top.err = 0;
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    /// MSR (UART1 only); the read clears the delta bits.
    fn read_msr(&mut self) -> Option<u32> {
        if self.kind != UartKind::Uart1 {
            return None;
        }
        let v = self.msr_value();
        self.msr &= !0xF;
        Some(v)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// IER; enabling THREIE with THR empty raises the THRE interrupt (16550 behaviour).
    fn write_ier(&mut self, value: u32) {
        let mask = if self.kind == UartKind::Uart1 {
            0x38F
        } else {
            0x307
        };
        let old = self.ier;
        self.ier = value & mask;
        if self.ier & 2 != 0 && old & 2 == 0 && self.tx.is_empty() {
            self.thre_int = true;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// FCR; changing FCR[0] resets both FIFOs.
    fn write_fcr(&mut self, v8: u8) {
        let was_on = self.fifo_on();
        self.fcr = v8 & 0xC9;
        let toggled = was_on != self.fifo_on();
        if v8 & 2 != 0 || toggled {
            self.rx.clear();
            self.cti = false;
        }
        if v8 & 4 != 0 || toggled {
            self.tx.clear();
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// LCR; break and the line setting at DLAB release are logged.
    fn write_lcr(&mut self, now: Ps, v8: u8) {
        let old = self.lcr;
        self.lcr = v8;
        if (old ^ v8) & 0x40 != 0 {
            let what = if v8 & 0x40 != 0 {
                "break started"
            } else {
                "break ended"
            };
            self.diag.info(now, self.name, what);
        }
        if old & 0x80 != 0 && v8 & 0x80 == 0 {
            self.diag.info(
                now,
                self.name,
                format!(
                    "line set: {:?} baud, LCR {:#04x}",
                    self.baud().map(|b| b.round()),
                    v8
                ),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write_acr(&mut self, now: Ps, value: u32) {
        self.acr = value & 0x307;
        if value & 1 != 0 {
            self.diag.unimpl(now, self.name, "auto-baud not modelled");
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// TER: transmit enable (bit 0 on the USARTs, bit 7 on UART1).
    fn write_ter(&mut self, now: Ps, value: u32) {
        let mask = if self.kind == UartKind::Uart1 {
            0x80
        } else {
            1
        };
        self.ter = value & mask;
        self.start_tx(now);
    }

    // TRLC-LINKS: REQ-SIM-009
    fn unimpl_cfg(&self, now: Ps, what: &str, v: u32) {
        if v != 0 {
            self.diag
                .unimpl(now, self.name, format!("{what} = {v:#x} not modelled"));
        }
    }
}

// TRLC-LINKS: REQ-SIM-008
/// FE and BI from the line: a break is an all-zero character with a framing error.
fn line_errors(c: &UartChar) -> u8 {
    if !c.framing_error {
        return 0;
    }
    if c.data == 0 {
        (1 << 3) | (1 << 4)
    } else {
        1 << 3
    }
}

/// Which UARTs have a register.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Avail {
    All,
    Usart,
    Uart1,
}

/// (offset, present on, read, write) of the plain registers (Tables 919, 946).
type Reg = (u32, Avail, fn(&Uart) -> u32, fn(&mut Uart, Ps, u32));

const REGS: [Reg; 14] = [
    (
        0x0C,
        Avail::All,
        |u| u.lcr as u32,
        |u, now, v| u.write_lcr(now, v as u8),
    ),
    (
        0x10,
        Avail::Uart1,
        |u| u.mcr as u32,
        |u, _, v| u.mcr = v as u8 & 0xD3,
    ),
    (
        0x1C,
        Avail::All,
        |u| u.scr as u32,
        |u, _, v| u.scr = v as u8,
    ),
    (0x20, Avail::All, |u| u.acr, Uart::write_acr),
    (
        0x24,
        Avail::Usart,
        |u| u.icr,
        |u, now, v| {
            u.icr = v & 0x3F;
            u.unimpl_cfg(now, "ICR (IrDA)", v & 1);
        },
    ),
    (
        0x28,
        Avail::All,
        |u| u.fdr as u32,
        |u, _, v| u.fdr = v as u8,
    ),
    (0x2C, Avail::Usart, |u| u.osr, |u, _, v| u.osr = v & 0x7FFE),
    (
        0x40,
        Avail::Usart,
        |u| u.hden,
        |u, now, v| {
            u.hden = v & 1;
            u.unimpl_cfg(now, "HDEN (half duplex)", u.hden);
        },
    ),
    (
        0x48,
        Avail::Usart,
        |u| u.scictrl,
        |u, now, v| {
            u.scictrl = v;
            u.unimpl_cfg(now, "SCICTRL (smart card)", v & 1);
        },
    ),
    (
        0x4C,
        Avail::All,
        |u| u.rs485ctrl,
        |u, now, v| {
            u.rs485ctrl = v & 0x3F;
            u.unimpl_cfg(now, "RS485CTRL", v & 0x3);
        },
    ),
    (
        0x50,
        Avail::All,
        |u| u.rs485adrmatch,
        |u, _, v| u.rs485adrmatch = v & 0xFF,
    ),
    (
        0x54,
        Avail::All,
        |u| u.rs485dly,
        |u, _, v| u.rs485dly = v & 0xFF,
    ),
    (
        0x58,
        Avail::Usart,
        |u| u.syncctrl,
        |u, now, v| {
            u.syncctrl = v & 0xFF;
            u.unimpl_cfg(now, "SYNCCTRL (synchronous mode)", v & 1);
        },
    ),
    (0x5C, Avail::All, |u| u.ter, Uart::write_ter),
];

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
impl Peripheral for Uart {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        self.catch_up(a.now);
        let o = off & !3;
        let v = match o {
            0x00 | 0x04 => Some(self.read_dlab_pair(o, a.now)),
            0x08 => Some(self.read_iir()),
            0x14 => Some(self.read_lsr()),
            0x18 => self.read_msr(),
            _ => self.reg(o).map(|r| (r.2)(self)),
        };
        let v = v.unwrap_or_else(|| {
            self.diag.misuse(
                a.now,
                self.name,
                format!("read of reserved offset {off:#x}"),
            );
            0
        });
        lane_read(v, off & 3, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, _size): (u32, u8), value: u32) {
        self.catch_up(a.now);
        let o = off & !3;
        match o {
            0x00 | 0x04 => self.write_dlab_pair(o, a.now, value),
            0x08 => self.write_fcr((value & 0xFF) as u8),
            _ => match self.reg(o) {
                Some(r) => (r.3)(self, a.now, value),
                None => self.diag.misuse(
                    a.now,
                    self.name,
                    format!("write to reserved/read-only offset {off:#x}"),
                ),
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::PS_PER_US;

    fn uart() -> Uart {
        let d = Diag::new();
        d.set_strict(true);
        let mut u = Uart::new(UartKind::Usart(0), d);
        u.set_pclk(Some(12_000_000));
        u
    }
    /// An 8N1 character matching the UART's own bit rate, starting at `at`.
    fn ch(u: &Uart, at: Ps, data: u16) -> UartChar {
        UartChar {
            at,
            data,
            bits: 8,
            framing_error: false,
            bit_ps: u.bit_ps().unwrap(),
            parity: None,
            stop_bits: 1,
        }
    }
    fn w(u: &mut Uart, (now, off): (Ps, u32), v: u32) {
        u.write(&Access::m4(now), (off, 4), v);
    }
    fn r(u: &mut Uart, now: Ps, off: u32) -> u32 {
        u.read(&Access::m4(now), off, 4)
    }

    /// 115200-ish from 12 MHz: DL = 4, DIVADD 5, MUL 8 -> 12e6/(16*4*1.625) = 115384.6 baud.
    fn setup(u: &mut Uart) {
        w(u, (0, 0x0C), 0x83);
        w(u, (0, 0x00), 4);
        w(u, (0, 0x04), 0);
        w(u, (0, 0x28), 0x85);
        w(u, (0, 0x0C), 0x03);
        w(u, (0, 0x08), 0x07);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn dlab_and_baud() {
        let mut u = uart();
        assert_eq!(r(&mut u, 0, 0x14), 0x60);
        assert_eq!(r(&mut u, 0, 0x08), 0x01);
        setup(&mut u);
        let b = u.baud().unwrap();
        assert!((b - 115_384.6).abs() < 1.0, "{b}");
        // DLAB = 1 exposes DLL/DLM instead of RBR/IER.
        w(&mut u, (0, 0x0C), 0x83);
        assert_eq!(r(&mut u, 0, 0x00), 4);
        w(&mut u, (0, 0x0C), 0x03);
        assert_eq!(r(&mut u, 0, 0x04), 0);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn transmit_takes_character_time() {
        let mut u = uart();
        setup(&mut u);
        let ct = u.char_ps().unwrap(); // 10 bits
        assert_eq!(ct, u.bit_ps().unwrap() * 10);
        w(&mut u, (0, 0x00), b'A' as u32);
        w(&mut u, (0, 0x00), b'B' as u32);
        assert_eq!(r(&mut u, 0, 0x14) & 0x60, 0x00, "B waits in the FIFO");
        u.advance(ct - 1);
        assert!(u.take_tx().is_empty());
        u.advance(ct);
        let t = u.take_tx();
        assert_eq!(t.len(), 1);
        assert_eq!(t[0].data, b'A' as u16);
        assert_eq!(r(&mut u, ct, 0x14) & 0x60, 0x20, "THRE, not TEMT");
        u.advance(2 * ct);
        assert_eq!(u.take_tx()[0].at, ct);
        assert_eq!(r(&mut u, 2 * ct, 0x14) & 0x60, 0x60);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn thre_interrupt_cleared_by_iir_read() {
        let mut u = uart();
        setup(&mut u);
        w(&mut u, (0, 0x04), 2);
        assert!(u.irq());
        assert_eq!(r(&mut u, 0, 0x08) & 0xF, 0x2);
        assert!(!u.irq());
        w(&mut u, (0, 0x00), 0x55);
        assert!(!u.irq(), "first character: THRE interrupt is delayed");
        let ct = u.char_ps().unwrap();
        u.advance(ct);
        assert!(u.irq());
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn receive_trigger_timeout_overrun() {
        let mut u = uart();
        setup(&mut u);
        w(&mut u, (0, 0x08), 0x47); // trigger 4
        w(&mut u, (0, 0x04), 5);
        let ct = u.char_ps().unwrap();
        for i in 0..3u16 {
            u.receive(ch(&u, i as u64 * ct, 0x30 + i));
        }
        u.advance(3 * ct);
        assert!(!u.irq());
        // Character time-out after ~4 character times of silence.
        let t = u.next_event().unwrap();
        assert_eq!(t, 3 * ct + 4 * ct);
        u.advance(t);
        assert_eq!(r(&mut u, t, 0x08) & 0xF, 0xC);
        assert_eq!(r(&mut u, t, 0x00), 0x30);
        assert!(!u.irq(), "RBR read clears the time-out");
        for i in 0..20u16 {
            u.receive(ch(&u, t + i as u64 * ct, i));
        }
        let t2 = t + 21 * ct;
        assert_eq!(
            r(&mut u, t2, 0x08) & 0xF,
            0x6,
            "overrun is an RLS interrupt"
        );
        assert_eq!(r(&mut u, t2, 0x14) & 3, 3);
        assert_eq!(r(&mut u, t2, 0x14) & 2, 0, "OE cleared by LSR read");
        assert_eq!(r(&mut u, t2, 0x08) & 0xF, 0x4);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn uart1_loopback_and_modem() {
        let d = Diag::new();
        let mut u = Uart::new(UartKind::Uart1, d);
        u.set_pclk(Some(12_000_000));
        setup(&mut u);
        assert_eq!(r(&mut u, 0, 0x5C), 0x80);
        w(&mut u, (0, 0x10), 0x13); // loopback, DTR, RTS
        assert_eq!(r(&mut u, 0, 0x18) & 0x30, 0x30);
        w(&mut u, (0, 0x00), 0x5A);
        let ct = u.char_ps().unwrap();
        u.advance(ct);
        assert_eq!(r(&mut u, ct, 0x00), 0x5A);
        w(&mut u, (ct, 0x10), 0);
        w(&mut u, (ct, 0x04), 8);
        u.set_modem_inputs([true, false, false, false]);
        assert_eq!(r(&mut u, ct, 0x08) & 0xF, 0x0);
        assert_eq!(r(&mut u, ct, 0x18), 0x11);
        assert!(!u.irq());
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn dma_requests() {
        let mut u = uart();
        setup(&mut u);
        assert!(!u.dma_tx_req());
        w(&mut u, (0, 0x08), 0x0F);
        assert!(u.dma_tx_req());
        for _ in 0..17 {
            w(&mut u, (0, 0x00), 0);
        }
        assert!(!u.dma_tx_req(), "FIFO full (16 + shift register)");
        u.receive(ch(&u, PS_PER_US, 1));
        u.advance(PS_PER_US + u.char_ps().unwrap());
        assert!(u.dma_rx_req());
    }
}

#[cfg(test)]
mod line_tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn baud_mismatch_and_parity_errors() {
        let d = Diag::new();
        let mut u = Uart::new(UartKind::Usart(2), d);
        u.set_pclk(Some(12_000_000));
        let a = Access::m4(0);
        u.write(&a, (0x0C, 4), 0x83);
        u.write(&a, (0x00, 4), 78); // 12e6/(16*78) = 9615 baud
        u.write(&a, (0x0C, 4), 0x1B); // 8 bits, even parity
        u.write(&a, (0x08, 4), 1);
        let bit = u.bit_ps().unwrap();
        // Correct even parity for 0x03 (two ones) is 0.
        let c = UartChar {
            at: 0,
            data: 3,
            bits: 8,
            framing_error: false,
            bit_ps: bit,
            parity: Some(false),
            stop_bits: 1,
        };
        u.receive(c);
        u.advance(c.end());
        assert_eq!(u.read(&Access::m4(c.end()), 0x14, 4) & 0x0C, 0);
        u.read(&Access::m4(c.end()), 0x00, 4);
        let c2 = UartChar {
            at: c.end(),
            parity: Some(true),
            ..c
        };
        u.receive(c2);
        assert_eq!(u.read(&Access::m4(c2.end()), 0x14, 4) & 0x04, 0x04, "PE");
        u.read(&Access::m4(c2.end()), 0x00, 4);
        // Sent at 57600 baud: framing error, garbage.
        let c3 = UartChar {
            at: c2.end(),
            bit_ps: PS_PER_S / 57_600,
            parity: Some(false),
            ..c
        };
        u.receive(c3);
        assert_eq!(u.read(&Access::m4(c3.end()), 0x14, 4) & 0x08, 0x08, "FE");
        // Transmit side reports the line settings.
        u.write(&Access::m4(c3.end()), (0x00, 4), 0x01);
        u.advance(1 << 40);
        let t = u.take_tx();
        assert_eq!(
            (t[0].parity, t[0].stop_bits, t[0].bit_ps),
            (Some(true), 1, bit)
        );
    }
}
