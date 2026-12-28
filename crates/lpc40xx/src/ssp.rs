// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! SSP0-2 (UM10562 chapter 21, Table 477): ARM PL022-style synchronous serial port with
//! 8-frame FIFOs. Modelled: SPI frame format in master mode, 4-16 bit frames, loopback, the
//! four interrupt conditions (§21.6.6-21.6.9). Not modelled (reported): slave mode, TI and
//! Microwire formats, DMA.
//!
//! Timing (§21.6.1, §21.6.5): bit rate = PCLK / (CPSDVSR · (SCR + 1)); a frame takes DSS + 1
//! bit times. The SSEL pulse between back-to-back CPHA = 0 frames (§21.5.2.4) is not given a
//! length in the manual and is not added. The peer answers each frame through
//! [`crate::ext::Ext::spi_exchange`] at the frame's end.

use crate::bus::{lane_merge, lane_read};
use crate::diag::Diag;
use crate::ext::Ext;
use sim_core::signal::SpiMode;
use sim_core::Ps;
use std::collections::VecDeque;

const FIFO: usize = 8;

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Ssp {
    pub index: usize,
    pclk: u64,
    cr0: u32,
    cr1: u32,
    cpsr: u32,
    imsc: u32,
    ror: bool,
    rt: bool,
    dmacr: u32,
    tx: VecDeque<u16>,
    rx: VecDeque<u16>,
    /// Frame on the wire: (end time, data).
    busy: Option<(Ps, u16)>,
    /// Last RX FIFO activity, for the receive timeout (32 bit times).
    rx_activity: Ps,
    /// SSEL function routed to a pin (checked by the chip).
    pub ssel_routed: bool,
    selected: bool,
}

/// Readable registers other than DR (Table 477): word offset and value.
type SspRead = (u32, fn(&Ssp) -> u32);
const SSP_READS: [SspRead; 9] = [
    (0x00, |s| s.cr0),
    (0x04, |s| s.cr1),
    (0x0C, Ssp::sr),
    (0x10, |s| s.cpsr),
    (0x14, |s| s.imsc),
    (0x18, Ssp::ris),
    (0x1C, |s| s.ris() & s.imsc),
    (0x20, |_| 0),
    (0x24, |s| s.dmacr),
];

/// What a register write handler may touch: the peer, the time and the diagnostics.
type SspCtx<'a, 'b> = (&'a mut dyn Ext, Ps, &'b mut Diag);

/// Writable registers (Table 477): word offset and handler; SR, RIS and MIS ignore writes.
type SspWrite = (u32, for<'a, 'b> fn(&mut Ssp, SspCtx<'a, 'b>, u32));
const SSP_WRITES: [SspWrite; 10] = [
    (0x00, Ssp::write_cr0),
    (0x04, Ssp::write_cr1),
    (0x08, Ssp::write_dr),
    (0x0C, |_, _, _| {}),
    (0x10, Ssp::write_cpsr),
    (0x14, |s, _, v| s.imsc = v & 0xF),
    (0x18, |_, _, _| {}),
    (0x1C, |_, _, _| {}),
    (0x20, Ssp::write_icr),
    (0x24, Ssp::write_dmacr),
];

impl Ssp {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(index: usize) -> Self {
        Ssp {
            index,
            pclk: 0,
            cr0: 0,
            cr1: 0,
            cpsr: 0,
            imsc: 0,
            ror: false,
            rt: false,
            dmacr: 0,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            busy: None,
            rx_activity: 0,
            ssel_routed: false,
            selected: false,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self) {
        let (i, p, r) = (self.index, self.pclk, self.ssel_routed);
        *self = Ssp::new(i);
        self.pclk = p;
        self.ssel_routed = r;
    }

    // TRLC-LINKS: REQ-SIM-012
    pub fn set_pclk(&mut self, hz: u64) {
        self.pclk = hz;
    }

    // TRLC-LINKS: REQ-SIM-008
    fn bits(&self) -> u8 {
        ((self.cr0 & 0xF) + 1) as u8
    }

    // TRLC-LINKS: REQ-SIM-008
    fn enabled(&self) -> bool {
        self.cr1 & 2 != 0
    }

    /// One bit time in ps.
    // TRLC-LINKS: REQ-SIM-011
    pub fn bit_ps(&self) -> Ps {
        let cps = (self.cpsr & 0xFE).max(2) as u128;
        let scr = ((self.cr0 >> 8) & 0xFF) as u128 + 1;
        (cps * scr * sim_core::PS_PER_S as u128 / self.pclk.max(1) as u128) as Ps
    }

    // TRLC-LINKS: REQ-SIM-008
    fn mode(&self) -> SpiMode {
        SpiMode {
            cpol: self.cr0 & 0x40 != 0,
            cpha: self.cr0 & 0x80 != 0,
            lsb_first: false,
            hz: (sim_core::PS_PER_S / self.bit_ps().max(1)),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn ris(&self) -> u32 {
        (self.ror as u32)
            | ((self.rt as u32) << 1)
            | (((self.rx.len() >= FIFO / 2) as u32) << 2)
            | (((self.tx.len() <= FIFO / 2) as u32) << 3)
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        self.ris() & self.imsc != 0
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub fn next_event(&self) -> Option<Ps> {
        let mut t = self.busy.map(|b| b.0);
        if !self.rx.is_empty() && !self.rt {
            let x = self.rx_activity + 32 * self.bit_ps();
            t = Some(t.map_or(x, |y| y.min(x)));
        }
        t
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn start_next(&mut self, ext: &mut dyn Ext, now: Ps) {
        if self.busy.is_some() || !self.enabled() || self.cr1 & 4 != 0 {
            return;
        }
        match self.tx.pop_front() {
            Some(d) => self.start_frame(ext, (now, d)),
            None => self.deselect(ext, now),
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Put frame `d` on the wire at `now`, asserting SSEL first when it is routed to a pin.
    fn start_frame(&mut self, ext: &mut dyn Ext, (now, d): (Ps, u16)) {
        if self.ssel_routed && !self.selected {
            self.selected = true;
            ext.spi_select(self.index, now, true);
        }
        let end = now + self.bits() as Ps * self.bit_ps();
        self.busy = Some((end, d));
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Release SSEL at `at` if it is asserted.
    fn deselect(&mut self, ext: &mut dyn Ext, at: Ps) {
        if self.selected {
            self.selected = false;
            ext.spi_select(self.index, at, false);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub fn advance(&mut self, ext: &mut dyn Ext, now: Ps) {
        while let Some(t) = self.next_event() {
            if t > now {
                break;
            }
            if let Some(frame) = self.busy.filter(|b| b.0 == t) {
                self.finish_frame(ext, frame);
                continue;
            }
            if !self.rx.is_empty() && !self.rt && self.rx_activity + 32 * self.bit_ps() <= t {
                self.rt = true;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The frame on the wire ends: exchange it with the peer (or loop back) and start the next.
    fn finish_frame(&mut self, ext: &mut dyn Ext, (end, d): (Ps, u16)) {
        self.busy = None;
        let bits = self.bits();
        let miso = if self.cr1 & 1 != 0 {
            d as u32
        } else {
            ext.spi_exchange((self.index, end), d as u32, (bits, self.mode()))
        };
        self.push_rx((miso & ((1u32 << bits) - 1)) as u16, end);
        // CPHA = 1 keeps SSEL low across back-to-back frames; CPHA = 0 pulses it
        if self.cr0 & 0x80 == 0 {
            self.deselect(ext, end);
        }
        self.start_next(ext, end);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A received frame enters the RX FIFO (or sets the overrun flag when it is full).
    fn push_rx(&mut self, v: u16, end: Ps) {
        if self.rx.len() >= FIFO {
            self.ror = true;
        } else {
            self.rx.push_back(v);
        }
        self.rx_activity = end;
        self.rt = false;
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn read(&mut self, (now, _diag): (Ps, &mut Diag), (off, size): (u32, u8)) -> Option<u32> {
        let v = match off & !3 {
            0x08 => self.pop_dr(now),
            w => {
                let &(_, get) = SSP_READS.iter().find(|r| r.0 == w)?;
                get(self)
            }
        };
        Some(lane_read(v, off, size))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DR read: the oldest RX FIFO entry (0 when empty); restarts the receive timeout.
    fn pop_dr(&mut self, now: Ps) -> u32 {
        self.rx_activity = now;
        self.rt = false;
        self.rx.pop_front().unwrap_or(0) as u32
    }

    // TRLC-LINKS: REQ-SIM-008
    /// SR (Table 481): TFE, TNF, RNE, RFF, BSY.
    fn sr(&self) -> u32 {
        (self.tx.is_empty() as u32)
            | (((self.tx.len() < FIFO) as u32) << 1)
            | ((!self.rx.is_empty() as u32) << 2)
            | (((self.rx.len() >= FIFO) as u32) << 3)
            | (((self.busy.is_some() || !self.tx.is_empty()) as u32) << 4)
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn write(
        &mut self,
        (ext, now, diag): (&mut dyn Ext, Ps, &mut Diag),
        (off, size): (u32, u8),
        value: u32,
    ) -> bool {
        let v = lane_merge(0, (off, size), value);
        let Some(&(_, set)) = SSP_WRITES.iter().find(|r| r.0 == off & !3) else {
            return false;
        };
        set(self, (ext, now, diag), v);
        true
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// CR0: frame size, format, clock polarity/phase and rate.
    fn write_cr0(&mut self, (_ext, now, diag): SspCtx, v: u32) {
        self.cr0 = v & 0xFFFF;
        if v & 0xF < 3 {
            diag.warn(
                now,
                &format!("ssp{}.dss", self.index),
                format!(
                    "SSP{}: DSS {} not supported (Table 478)",
                    self.index,
                    v & 0xF
                ),
            );
        }
        if (v >> 4) & 3 != 0 {
            diag.unimpl(
                now,
                &format!("ssp{}.frf", self.index),
                format!("SSP{}: TI/Microwire frame format not modelled", self.index),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// CR1: loopback, enable, master/slave.
    fn write_cr1(&mut self, (ext, now, diag): SspCtx, v: u32) {
        if self.cr1 & 2 != 0 && (v ^ self.cr1) & 4 != 0 {
            diag.warn(
                now,
                &format!("ssp{}.ms", self.index),
                format!(
                    "SSP{}: MS changed while SSE = 1 (Table 479: only writable with SSE = 0)",
                    self.index
                ),
            );
        }
        self.cr1 = v & 0xF;
        if v & 4 != 0 {
            diag.unimpl(
                now,
                &format!("ssp{}.slave", self.index),
                format!("SSP{}: slave mode not modelled", self.index),
            );
        }
        self.start_next(ext, now);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// DR write: queue a frame for transmission.
    fn write_dr(&mut self, (ext, now, diag): SspCtx, v: u32) {
        if self.tx.len() < FIFO {
            self.tx.push_back((v & 0xFFFF) as u16);
        } else {
            diag.warn(
                now,
                &format!("ssp{}.txfull", self.index),
                format!(
                    "SSP{}: DR written with the TX FIFO full: frame lost",
                    self.index
                ),
            );
        }
        self.start_next(ext, now);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// CPSR: clock prescale divisor (even, >= 2).
    fn write_cpsr(&mut self, (_ext, now, diag): SspCtx, v: u32) {
        self.cpsr = v & 0xFE;
        if v & 0xFF < 2 {
            diag.warn(
                now,
                &format!("ssp{}.cpsr", self.index),
                format!(
                    "SSP{}: CPSDVSR must be even and >= 2 (Table 482)",
                    self.index
                ),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// ICR: clear the receive overrun and receive timeout interrupts.
    fn write_icr(&mut self, (_ext, now, _diag): SspCtx, v: u32) {
        if v & 1 != 0 {
            self.ror = false;
        }
        if v & 2 != 0 {
            self.rt = false;
            self.rx_activity = now;
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// DMACR: DMA enables (DMA is not modelled).
    fn write_dmacr(&mut self, (_ext, now, diag): SspCtx, v: u32) {
        self.dmacr = v & 3;
        if v & 3 != 0 {
            diag.unimpl(
                now,
                &format!("ssp{}.dma", self.index),
                format!("SSP{}: DMA not modelled", self.index),
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Echo(Vec<(Ps, u32)>);
    impl Ext for Echo {
        fn spi_exchange(&mut self, (_s, at): (usize, Ps), mosi: u32, _f: (u8, SpiMode)) -> u32 {
            self.0.push((at, mosi));
            !mosi
        }
    }

    // TRLC-LINKS: REQ-SIM-011
    #[test]
    fn frame_timing_and_fifo() {
        let mut s = Ssp::new(0);
        let mut dg = Diag::new();
        dg.echo = false;
        let mut x = Echo(vec![]);
        s.set_pclk(96_000_000);
        // 8-bit, SCR 0, CPSDVSR 4: 24 MHz bit clock
        s.write((&mut x, 0, &mut dg), (0x00, 4), 0x07);
        s.write((&mut x, 0, &mut dg), (0x10, 4), 4);
        s.write((&mut x, 0, &mut dg), (0x04, 4), 2);
        assert_eq!(s.read((0, &mut dg), (0x0C, 4)), Some(0x03));
        s.write((&mut x, 0, &mut dg), (0x08, 4), 0xA5);
        s.write((&mut x, 0, &mut dg), (0x08, 4), 0x5A);
        let bit = 41_666; // 1/24 MHz
        assert_eq!(s.bit_ps(), bit);
        s.advance(&mut x, 8 * bit);
        assert_eq!(x.0, vec![(8 * bit, 0xA5)]);
        s.advance(&mut x, 16 * bit);
        assert_eq!(x.0.len(), 2);
        assert_eq!(s.read((0, &mut dg), (0x08, 4)), Some(0x5A));
        assert_eq!(s.read((0, &mut dg), (0x08, 4)), Some(0xA5));
        assert_eq!(s.read((0, &mut dg), (0x0C, 4)).unwrap() & 0x14, 0);
    }
}
