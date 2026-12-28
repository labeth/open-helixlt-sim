// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! General Purpose DMA controller (UM10503 ch. 20; ARM PL080-compatible): 8 channels, linked
//! lists, 16 peripheral request lines (after the CREG DMAMUX, Table 327).
//!
//! The engine is one bus master: transfers of all channels are serialised, channel 0 has the
//! highest priority. A transfer action is one burst (on BREQ), one single item (on SREQ), or a
//! chunk of a memory-to-memory transfer. Each item costs [`Gpdma::cycles_per_item`] DMA clock
//! cycles (read + write on the AHB). Flow control by the DMA (FLOWCNTRL 0-3) is modelled;
//! peripheral flow control (4-7) is reported as not modelled.
//! AHB master 0 cannot reach the peripherals (§20.3: "master 0 can access memories and the
//! SGPIO only"): such an access is a bus error (error interrupt, channel disabled).

use crate::bus::{lane_merge, lane_read, Access, BusError, DmaBus, Peripheral};
use crate::diag::Diag;
use sim_core::{Ps, PS_PER_S};

/// Memory plus request lines, as seen by the GPDMA (implemented by the chip glue).
pub trait DmaPort: DmaBus {
    /// Request line n (0..15) after DMAMUX: (SREQ, BREQ).
    fn dma_request(&self, line: u8) -> (bool, bool);
    // TRLC-LINKS: REQ-SIM-008
    /// The DMA serviced a request on `line` (the DMACCLR/TC handshake): peripherals with
    /// event-style requests (timer matches) drop them here.
    fn dma_done(&mut self, _line: u8) {}
}

#[derive(Clone, Copy, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Channel {
    pub src: u32,
    pub dst: u32,
    pub lli: u32,
    pub control: u32,
    pub config: u32,
}

const BURST: [u32; 8] = [1, 4, 8, 16, 32, 64, 128, 256];
/// Largest number of items moved in one memory-to-memory action.
const M2M_CHUNK: u32 = 16;

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Gpdma {
    pub ch: [Channel; 8],
    config: u32,
    sync: u32,
    raw_tc: u32,
    raw_err: u32,
    soft_breq: u32,
    soft_sreq: u32,
    soft_lbreq: u32,
    soft_lsreq: u32,
    clk_hz: Option<u64>,
    /// The engine is busy until this time.
    free_at: Ps,
    /// DMA clock cycles per item moved (one read, one write).
    pub cycles_per_item: u64,
    /// Items moved (statistics).
    pub items: u64,
    /// The engine's state was last settled at this time: an action started then, or the
    /// engine found nothing to do once free. `free_at > settled` = a busy period whose end has
    /// not been looked at yet. Only event times are stored here (never the time of a
    /// `service` call that found nothing), so the state does not depend on how often
    /// `service` runs.
    settled: Ps,
    diag: Diag,
}

// TRLC-LINKS: REQ-SIM-008
fn is_peripheral(addr: u32) -> bool {
    (0x4000_0000..0x4010_0000).contains(&addr) || (0x4010_0000..0x4010_1000).contains(&addr)
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
/// Items for a request: a burst on BREQ, a single on SREQ, None without a request.
fn request_items((s, b): (bool, bool), (burst, single): (u32, u32)) -> Option<u32> {
    if b {
        Some(burst)
    } else if s {
        Some(single)
    } else {
        None
    }
}

// TRLC-LINKS: REQ-SIM-008
/// The four words of a linked-list item (SRC, DST, LLI, CONTROL).
fn read_lli<M: DmaBus + ?Sized>(mem: &mut M, addr: u32) -> Result<[u32; 4], BusError> {
    let mut w = [0u8; 16];
    mem.dma_read(addr, &mut w)?;
    Ok(std::array::from_fn(|i| {
        u32::from_le_bytes(w[4 * i..4 * i + 4].try_into().unwrap())
    }))
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
/// Predict the source items of one LLI item (src, lli, control), advancing src; false when
/// the walk ends (reserved width, `max` reached or a read error).
fn predict_items(
    mem: &mut dyn DmaBus,
    item: &mut (u32, u32, u32),
    (out, max): (&mut Vec<u32>, usize),
) -> bool {
    let ctl = item.2;
    let sw = 1u32 << ((ctl >> 18) & 7);
    if sw > 4 {
        return false;
    }
    for _ in 0..(ctl & 0xFFF) {
        let mut b = [0u8; 4];
        if out.len() >= max || mem.dma_read(item.0, &mut b[..sw as usize]).is_err() {
            return false;
        }
        out.push(u32::from_le_bytes(b));
        if ctl & (1 << 26) != 0 {
            item.0 = item.0.wrapping_add(sw);
        }
    }
    true
}

// TRLC-LINKS: REQ-SIM-008
/// AHB master 0 cannot reach the peripherals (§20.3): SRC/DST through master 0 there is a
/// bus error.
fn check_masters(ch: &Channel) -> Result<(), BusError> {
    if ch.control & (1 << 24) == 0 && is_peripheral(ch.src) {
        return Err(BusError { addr: ch.src });
    }
    if ch.control & (1 << 25) == 0 && is_peripheral(ch.dst) {
        return Err(BusError { addr: ch.dst });
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
/// Read the source items into `buf` (SI increments the address); returns the next source.
fn gather(
    port: &mut dyn DmaPort,
    ch: &Channel,
    (buf, sw): (&mut [u8], u32),
) -> Result<u32, BusError> {
    let inc = ch.control & (1 << 26) != 0;
    let mut a = ch.src;
    for item in buf.chunks_mut(sw as usize) {
        port.dma_read(a, item)?;
        if inc {
            a = a.wrapping_add(sw);
        }
    }
    Ok(a)
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
/// Write `buf` in destination-width items (DI increments the address); returns the next
/// destination.
fn scatter(port: &mut dyn DmaPort, ch: &Channel, (buf, dw): (&[u8], u32)) -> Result<u32, BusError> {
    let inc = ch.control & (1 << 27) != 0;
    let mut d = ch.dst;
    for chunk in buf.chunks(dw as usize) {
        port.dma_write(d, chunk)?;
        if inc {
            d = d.wrapping_add(dw);
        }
    }
    Ok(d)
}

type ReadReg = (u32, fn(&Gpdma) -> u32);
type WriteReg = (u32, fn(&mut Gpdma, Ps, u32));

/// Controller registers (Table 330); the interrupt clear registers read 0.
const READ_REGS: [ReadReg; 14] = [
    (0x000, |g| g.int_tc() | g.int_err()),
    (0x004, |g| g.int_tc()),
    (0x00C, |g| g.int_err()),
    (0x014, |g| g.raw_tc),
    (0x018, |g| g.raw_err),
    (0x01C, |g| g.enabled_channels()),
    (0x020, |g| g.soft_breq),
    (0x024, |g| g.soft_sreq),
    (0x028, |g| g.soft_lbreq),
    (0x02C, |g| g.soft_lsreq),
    (0x030, |g| g.config),
    (0x034, |g| g.sync),
    (0x008, |_| 0),
    (0x010, |_| 0),
];

/// Controller register writes (lane-merged value): interrupt clears, software requests.
const WRITE_REGS: [WriteReg; 8] = [
    (0x008, |g, _, v| g.raw_tc &= !(v & 0xFF)),
    (0x010, |g, _, v| g.raw_err &= !(v & 0xFF)),
    (0x020, |g, _, v| g.soft_breq |= v & 0xFFFF),
    (0x024, |g, _, v| g.soft_sreq |= v & 0xFFFF),
    (0x028, |g, _, v| g.soft_lbreq |= v & 0xFFFF),
    (0x02C, |g, _, v| g.soft_lsreq |= v & 0xFFFF),
    (0x030, Gpdma::write_config),
    (0x034, |g, _, v| g.sync = v & 0xFFFF),
];

impl Gpdma {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(diag: Diag) -> Self {
        Gpdma {
            ch: [Channel::default(); 8],
            config: 0,
            sync: 0,
            raw_tc: 0,
            raw_err: 0,
            soft_breq: 0,
            soft_sreq: 0,
            soft_lbreq: 0,
            soft_lsreq: 0,
            clk_hz: None,
            free_at: 0,
            cycles_per_item: 2,
            items: 0,
            settled: 0,
            diag,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self) {
        let (c, d, cpi) = (self.clk_hz, self.diag.clone(), self.cycles_per_item);
        *self = Gpdma::new(d);
        self.clk_hz = c;
        self.cycles_per_item = cpi;
    }
    // TRLC-LINKS: REQ-SIM-012
    /// CLK_M4_DMA frequency.
    pub fn set_clock(&mut self, hz: Option<u64>) {
        self.clk_hz = hz;
    }
    // TRLC-LINKS: REQ-SIM-012
    pub fn clock_hz(&self) -> Option<u64> {
        self.clk_hz
    }
    // TRLC-LINKS: REQ-SIM-012
    pub fn clocked(&self) -> bool {
        self.clk_hz.is_some()
    }

    // TRLC-LINKS: REQ-SIM-008
    fn mask_tc(&self) -> u32 {
        (0..8)
            .filter(|&i| self.ch[i].config & (1 << 15) != 0)
            .fold(0, |m, i| m | 1 << i)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn mask_err(&self) -> u32 {
        (0..8)
            .filter(|&i| self.ch[i].config & (1 << 14) != 0)
            .fold(0, |m, i| m | 1 << i)
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn int_tc(&self) -> u32 {
        self.raw_tc & self.mask_tc()
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn int_err(&self) -> u32 {
        self.raw_err & self.mask_err()
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        self.int_tc() | self.int_err() != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    fn enabled_channels(&self) -> u32 {
        (0..8)
            .filter(|&i| self.ch[i].config & 1 != 0)
            .fold(0, |m, i| m | 1 << i)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Time at which the engine wants to run again (None = idle or waiting for requests).
    pub fn next_event(&self) -> Option<Ps> {
        if self.config & 1 == 0 || self.enabled_channels() == 0 {
            return None;
        }
        // Memory-to-memory channels run without requests; others are woken by `service`
        // calls after peripheral state changes, but a busy engine must be revisited.
        let m2m = (0..8).any(|i| {
            self.ch[i].config & 1 != 0
                && self.ch[i].config & (1 << 18) == 0
                && (self.ch[i].config >> 11) & 7 == 0
        });
        // A busy engine may have requests waiting: revisit it when it is free.
        if m2m || self.free_at > self.settled {
            Some(self.free_at)
        } else {
            None
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Source items the highest-priority enabled memory-to-peripheral channel feeding request
    /// line `line` will still move, in order, walking its linked list through `mem` (a snapshot:
    /// later CPU changes to the list are not seen). At most `max` items. Each item is the
    /// source-width value (zero-extended). Also returns the indexes where a new linked-list item
    /// starts.
    pub fn predict_m2p(
        &self,
        line: u8,
        mem: &mut dyn DmaBus,
        max: usize,
    ) -> (Vec<u32>, Vec<usize>) {
        let mut out = vec![];
        let mut bounds = vec![];
        let Some(c) = self.m2p_channel(line) else {
            return (out, bounds);
        };
        let ch = self.ch[c];
        let mut item = (ch.src, ch.lli, ch.control);
        while predict_items(mem, &mut item, (&mut out, max)) {
            let lli = item.1;
            if lli & !3 == 0 || out.len() >= max {
                break;
            }
            let Ok(w) = read_lli(mem, lli & !3) else {
                break;
            };
            item = (w[0], w[2], w[3]);
            bounds.push(out.len());
        }
        (out, bounds)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The highest-priority enabled memory-to-peripheral channel on request line `line`.
    fn m2p_channel(&self, line: u8) -> Option<usize> {
        if self.config & 1 == 0 {
            return None;
        }
        (0..8).find(|&c| {
            let cfg = self.ch[c].config;
            let active = cfg & 1 != 0 && cfg & (1 << 18) == 0;
            active && (cfg >> 11) & 7 == 1 && ((cfg >> 6) & 0x1F) as u8 == line
        })
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn item_ps(&self) -> Option<Ps> {
        self.clk_hz.map(|f| self.cycles_per_item * PS_PER_S / f)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Run transfers that can happen by `now`. Returns true if anything moved (the caller
    /// re-evaluates interrupts and request lines).
    pub fn service(&mut self, now: Ps, port: &mut dyn DmaPort) -> bool {
        let Some(item_ps) = self.running_item_ps(now) else {
            return false;
        };
        let mut any = false;
        // Bound the work per call so a long memory-to-memory transfer cannot stall a slice.
        for _ in 0..4096 {
            if self.free_at > now {
                break;
            }
            // A busy period that just ended continues back to back; an idle engine starts a
            // new action when the request is seen (now).
            let t = if self.free_at > self.settled {
                self.free_at
            } else {
                self.free_at.max(now)
            };
            // Re-arbitrate from channel 0 after every action.
            let Some(n) = (0..8).find_map(|c| self.step(c, t, port)) else {
                // Nothing to do: the engine idles until the next request.
                self.settled = self.free_at;
                break;
            };
            self.items += n as u64;
            self.free_at = t + n as u64 * item_ps;
            self.settled = t;
            any = true;
        }
        any
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Time per item when the controller is enabled and clocked (enabled channels without the
    /// clock are reported).
    fn running_item_ps(&self, now: Ps) -> Option<Ps> {
        if self.config & 1 == 0 {
            return None;
        }
        let ps = self.item_ps();
        if ps.is_none() && self.enabled_channels() != 0 {
            self.diag
                .misuse(now, "GPDMA", "channels enabled but CLK_M4_DMA is off");
        }
        ps
    }

    // TRLC-LINKS: REQ-SIM-008
    fn line_req(&self, port: &dyn DmaPort, line: u32) -> (bool, bool) {
        let (s, b) = port.dma_request(line as u8);
        (
            s || self.soft_sreq >> line & 1 != 0,
            b || self.soft_breq >> line & 1 != 0,
        )
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// One action on channel c; returns the number of source items moved.
    fn step(&mut self, c: usize, now: Ps, port: &mut dyn DmaPort) -> Option<u32> {
        let ch = self.ch[c];
        if ch.config & 1 == 0 || ch.config & (1 << 18) != 0 {
            return None;
        }
        let widths = (
            1u32 << ((ch.control >> 18) & 7),
            1u32 << ((ch.control >> 21) & 7),
        );
        if !self.channel_supported(c, now, widths) {
            return Some(0);
        }
        let n = self.items_for(&ch, &*port, widths)?;
        if n > 0 && !self.transfer((c, now), (n, widths.0, widths.1), port) {
            return Some(n);
        }
        self.retire((c, now), n, port)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Reserved widths are an error; peripheral flow control (with items left) is reported and
    /// the channel disabled.
    fn channel_supported(&mut self, c: usize, now: Ps, (sw, dw): (u32, u32)) -> bool {
        if sw > 4 || dw > 4 {
            self.error(c, now, "reserved transfer width");
            return false;
        }
        let flow = (self.ch[c].config >> 11) & 7;
        if flow <= 3 || self.ch[c].control & 0xFFF == 0 {
            return true;
        }
        self.diag.unimpl(
            now,
            "GPDMA",
            format!("ch{c}: peripheral flow control (FLOWCNTRL {flow}) not modelled"),
        );
        self.ch[c].config &= !1;
        false
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Items of the next action: a memory-to-memory chunk, a burst on BREQ or a single on
    /// SREQ; None while the peripheral requests nothing.
    fn items_for(&self, ch: &Channel, port: &dyn DmaPort, (sw, dw): (u32, u32)) -> Option<u32> {
        let rem = ch.control & 0xFFF;
        if rem == 0 {
            return Some(0);
        }
        let flow = (ch.config >> 11) & 7;
        if flow == 0 {
            return Some(rem.min(M2M_CHUNK));
        }
        if flow == 1 {
            let req = self.line_req(port, (ch.config >> 6) & 0x1F);
            let burst = BURST[((ch.control >> 15) & 7) as usize] * dw / sw;
            return request_items(req, (burst.max(1).min(rem), (dw / sw).max(1).min(rem)));
        }
        let req = self.line_req(port, (ch.config >> 1) & 0x1F);
        request_items(req, (BURST[((ch.control >> 12) & 7) as usize].min(rem), 1))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Move the items and acknowledge the serviced request line(s) and consumed software
    /// requests; false after a bus error.
    fn transfer(
        &mut self,
        (c, now): (usize, Ps),
        items: (u32, u32, u32),
        port: &mut dyn DmaPort,
    ) -> bool {
        if let Err(e) = self.move_items(c, items, port) {
            self.error(c, now, &format!("bus error at {:#010x}", e.addr));
            return false;
        }
        let cfg = self.ch[c].config;
        let (srcp, dstp) = ((cfg >> 1) & 0x1F, (cfg >> 6) & 0x1F);
        match (cfg >> 11) & 7 {
            1 => port.dma_done(dstp as u8),
            2 => port.dma_done(srcp as u8),
            3 => {
                port.dma_done(srcp as u8);
                port.dma_done(dstp as u8);
            }
            _ => {}
        }
        for line in [srcp, dstp] {
            self.soft_breq &= !(1 << line);
            self.soft_sreq &= !(1 << line);
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Count the items down; at the terminal count raise TC and load the next LLI or disable
    /// the channel (§20.8.2.1 step 6).
    fn retire(&mut self, (c, now): (usize, Ps), n: u32, port: &mut dyn DmaPort) -> Option<u32> {
        let ctl = self.ch[c].control;
        let left = (ctl & 0xFFF) - n;
        self.ch[c].control = (ctl & !0xFFF) | left;
        if left != 0 {
            return Some(n.max(1));
        }
        if ctl & (1 << 31) != 0 {
            self.raw_tc |= 1 << c;
        }
        if !self.next_lli((c, now), port) {
            return Some(n);
        }
        Some(n.max(1))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Load the next linked-list item (or disable the channel at the end of the list); false
    /// after an error.
    fn next_lli(&mut self, (c, now): (usize, Ps), port: &mut dyn DmaPort) -> bool {
        let lli = self.ch[c].lli;
        if lli & !3 == 0 {
            self.ch[c].config &= !1;
            return true;
        }
        if lli & 1 == 0 && is_peripheral(lli) {
            let why = "LLI fetch through AHB master 0 from peripheral space";
            self.error(c, now, why);
            return false;
        }
        match read_lli(port, lli & !3) {
            Err(e) => {
                let why = format!("bus error fetching LLI at {:#010x}", e.addr);
                self.error(c, now, &why);
                false
            }
            Ok(w) => {
                self.ch[c].src = w[0];
                self.ch[c].dst = w[1];
                // CLLI bit 1 is reserved and reads 0 (Table 345), also when loaded from an LLI.
                self.ch[c].lli = w[2] & !2;
                self.ch[c].control = w[3];
                true
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn move_items(
        &mut self,
        c: usize,
        (n, sw, dw): (u32, u32, u32),
        port: &mut dyn DmaPort,
    ) -> Result<(), BusError> {
        let ch = self.ch[c];
        check_masters(&ch)?;
        let mut buf = vec![0u8; (n * sw) as usize];
        self.ch[c].src = gather(port, &ch, (&mut buf, sw))?;
        self.ch[c].dst = scatter(port, &ch, (&buf, dw))?;
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Channel register reads (A, bit 17 active, is never set between actions: bursts are
    /// atomic here).
    fn channel_reg(&self, o: u32) -> Option<u32> {
        let ch = &self.ch[((o - 0x100) / 0x20) as usize];
        match (o - 0x100) % 0x20 {
            0x00 => Some(ch.src),
            0x04 => Some(ch.dst),
            0x08 => Some(ch.lli),
            0x0C => Some(ch.control),
            0x10 => Some(ch.config & !(1 << 17)),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Channel register writes; CLLI bit 1 is reserved.
    fn write_channel(&mut self, now: Ps, (off, size): (u32, u8), value: u32) {
        let o = off & !3;
        let c = ((o - 0x100) / 0x20) as usize;
        let os = (off, size);
        let ch = &mut self.ch[c];
        match (o - 0x100) % 0x20 {
            0x00 => ch.src = lane_merge(ch.src, os, value),
            0x04 => ch.dst = lane_merge(ch.dst, os, value),
            0x08 => ch.lli = lane_merge(ch.lli, os, value) & !2,
            0x0C => ch.control = lane_merge(ch.control, os, value),
            0x10 => self.write_ch_config(now, (c, os), value),
            _ => self
                .diag
                .misuse(now, "GPDMA", format!("write to reserved offset {off:#x}")),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// CONFIG of channel c; enabling it is checked and wakes the engine.
    fn write_ch_config(&mut self, now: Ps, (c, os): (usize, (u32, u8)), value: u32) {
        let old = self.ch[c].config;
        let nv = lane_merge(old, os, value) & 0x7FFFF & !(1 << 17);
        self.ch[c].config = nv;
        if nv & 1 != 0 && old & 1 == 0 {
            self.channel_enabled(now, c);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn channel_enabled(&mut self, now: Ps, c: usize) {
        if self.config & 1 == 0 {
            self.diag.misuse(
                now,
                "GPDMA",
                format!("ch{c} enabled while the controller is disabled"),
            );
        }
        if self.ch[c].control & 0xFFF == 0 {
            self.diag
                .misuse(now, "GPDMA", format!("ch{c} enabled with TRANSFERSIZE 0"));
        }
        self.free_at = self.free_at.max(now);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write_config(&mut self, now: Ps, v: u32) {
        self.config = v & 7;
        if v & 6 != 0 {
            self.diag.unimpl(
                now,
                "GPDMA",
                "big-endian AHB master configuration not modelled",
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn error(&mut self, c: usize, now: Ps, why: &str) {
        self.diag.misuse(
            now,
            "GPDMA",
            format!("ch{c}: {why}: error interrupt, channel disabled"),
        );
        self.raw_err |= 1 << c;
        self.ch[c].config &= !1;
    }
}

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
impl Peripheral for Gpdma {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        let o = off & !3;
        let v = match o {
            0x100..=0x1FF => self.channel_reg(o),
            _ => READ_REGS.iter().find(|e| e.0 == o).map(|e| (e.1)(self)),
        };
        let v = v.unwrap_or_else(|| {
            self.diag
                .misuse(a.now, "GPDMA", format!("read of reserved offset {off:#x}"));
            0
        });
        lane_read(v, off & 3, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, size): (u32, u8), value: u32) {
        let o = off & !3;
        if (0x100..=0x1FF).contains(&o) {
            return self.write_channel(a.now, (off, size), value);
        }
        let v = lane_merge(0, (off, size), value);
        match WRITE_REGS.iter().find(|e| e.0 == o) {
            Some(e) => (e.1)(self, a.now, v),
            None => self.diag.misuse(
                a.now,
                "GPDMA",
                format!("write to reserved/read-only offset {off:#x}"),
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::FlatMem;

    /// RAM at 0x2000_0000 plus a fake 8-bit FIFO peripheral at 0x4008_3008 on line 9/10.
    struct Port {
        mem: FlatMem,
        fifo_in: Vec<u8>,
        fifo_out: Vec<u8>,
        rx_line_on: bool,
    }
    impl DmaBus for Port {
        fn dma_read(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), BusError> {
            if addr == 0x4008_3008 {
                buf[0] = if self.fifo_in.is_empty() {
                    0
                } else {
                    self.fifo_in.remove(0)
                };
                return Ok(());
            }
            self.mem.dma_read(addr, buf)
        }
        fn dma_write(&mut self, addr: u32, data: &[u8]) -> Result<(), BusError> {
            if addr == 0x4008_3008 {
                self.fifo_out.push(data[0]);
                return Ok(());
            }
            self.mem.dma_write(addr, data)
        }
    }
    impl DmaPort for Port {
        fn dma_request(&self, line: u8) -> (bool, bool) {
            match line {
                9 => (
                    self.rx_line_on && !self.fifo_in.is_empty(),
                    self.rx_line_on && self.fifo_in.len() >= 4,
                ),
                10 => (self.fifo_out.len() < 8, self.fifo_out.len() <= 4),
                _ => (false, false),
            }
        }
    }

    fn dma() -> Gpdma {
        let d = Diag::new();
        d.set_strict(true);
        let mut g = Gpdma::new(d);
        g.set_clock(Some(100_000_000));
        g.write(&Access::m4(0), (0x030, 4), 1);
        g
    }
    fn port() -> Port {
        Port {
            mem: FlatMem::new(0x2000_0000, 0x1000),
            fifo_in: vec![],
            fifo_out: vec![],
            rx_line_on: true,
        }
    }
    fn chw(g: &mut Gpdma, (c, r): (u32, u32), v: u32) {
        g.write(&Access::m4(0), (0x100 + 0x20 * c + r, 4), v);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn memory_to_memory_with_lli_and_timing() {
        let mut g = dma();
        let mut p = port();
        for i in 0..32u8 {
            p.mem.data[i as usize] = i;
        }
        // LLI at 0x2000_0800: second item copies 4 more words.
        let lli = [
            0x2000_0040u32,
            0x2000_0300,
            0,
            (1 << 31) | (2 << 18) | (2 << 21) | (1 << 26) | (1 << 27) | 4,
        ];
        for (i, w) in lli.iter().enumerate() {
            p.mem.data[0x800 + 4 * i..0x804 + 4 * i].copy_from_slice(&w.to_le_bytes());
        }
        chw(&mut g, (0, 0x00), 0x2000_0000);
        chw(&mut g, (0, 0x04), 0x2000_0200);
        chw(&mut g, (0, 0x08), 0x2000_0800);
        chw(
            &mut g,
            (0, 0x0C),
            (2 << 18) | (2 << 21) | (1 << 26) | (1 << 27) | 8,
        );
        chw(&mut g, (0, 0x10), 1 | (1 << 15));
        assert_eq!(g.next_event(), Some(0));
        g.service(0, &mut p);
        // 8 words at 2 cycles / 10 ns = 160 ns, then the next item waits for the engine.
        assert_eq!(g.next_event(), Some(160_000));
        g.service(1_000_000, &mut p);
        assert_eq!(&p.mem.data[0x200..0x220], &(0..32).collect::<Vec<u8>>()[..]);
        assert_eq!(g.enabled_channels(), 0);
        assert!(g.irq());
        assert_eq!(g.read(&Access::m4(0), 0x004, 4), 1);
        g.write(&Access::m4(0), (0x008, 4), 1);
        assert!(!g.irq());
    }

    /// CLLI bit 1 is reserved and reads 0 (Table 345), whether written or loaded from an LLI.
    // TRLC-LINKS: REQ-SIM-011
    #[test]
    fn clli_reserved_bit_reads_zero() {
        let mut g = dma();
        let mut p = port();
        chw(&mut g, (0, 0x08), 0x2000_0803);
        assert_eq!(g.read(&Access::m4(0), 0x108, 4), 0x2000_0801);
        // A one-word item whose LLI points to an item with next = 0x2000_0F02.
        let lli = [
            0x2000_0000u32,
            0x2000_0300,
            0x2000_0F02,
            (2 << 18) | (2 << 21) | 1,
        ];
        for (i, w) in lli.iter().enumerate() {
            p.mem.data[0x800 + 4 * i..0x804 + 4 * i].copy_from_slice(&w.to_le_bytes());
        }
        chw(&mut g, (0, 0x00), 0x2000_0000);
        chw(&mut g, (0, 0x04), 0x2000_0200);
        chw(&mut g, (0, 0x08), 0x2000_0800);
        chw(&mut g, (0, 0x0C), (2 << 18) | (2 << 21) | 1);
        chw(&mut g, (0, 0x10), 1);
        g.service(0, &mut p);
        assert_eq!(g.read(&Access::m4(0), 0x108, 4), 0x2000_0F00);
    }

    /// An idle engine starts an action when the request is seen, whatever earlier `service`
    /// calls found nothing to do: the result does not depend on how often it is called.
    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn idle_start_does_not_depend_on_service_calls() {
        let run = |idle_calls: &[Ps]| {
            let mut g = dma();
            let mut p = port();
            p.rx_line_on = false;
            p.fifo_in = vec![7];
            chw(&mut g, (1, 0x00), 0x4008_3008);
            chw(&mut g, (1, 0x04), 0x2000_0100);
            chw(&mut g, (1, 0x0C), (1 << 27) | (1 << 24) | (1 << 31) | 1);
            chw(&mut g, (1, 0x10), 1 | (9 << 1) | (2 << 11) | (1 << 15));
            for &t in idle_calls {
                g.service(t, &mut p);
            }
            p.rx_line_on = true; // request appears at 5 us
            g.service(5_000_000, &mut p);
            (g.next_event(), g.free_at, g.settled, p.mem.data[0x100])
        };
        let none = run(&[]);
        assert_eq!(none, run(&[1_000_000]));
        assert_eq!(none, run(&[0, 1_000_000, 4_999_999]));
        // One byte item at 2 cycles of 100 MHz, starting when the request is seen.
        assert_eq!(none.1, 5_000_000 + 20_000);
        assert_eq!(none.3, 7);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn peripheral_to_memory_bursts_follow_requests() {
        let mut g = dma();
        let mut p = port();
        p.fifo_in = vec![1, 2, 3];
        // P2M from line 9, burst 4, byte width, 6 items, master 1 for the peripheral.
        chw(&mut g, (1, 0x00), 0x4008_3008);
        chw(&mut g, (1, 0x04), 0x2000_0100);
        chw(
            &mut g,
            (1, 0x0C),
            (1 << 12) | (1 << 27) | (1 << 24) | (1 << 31) | 6,
        );
        chw(&mut g, (1, 0x10), 1 | (9 << 1) | (2 << 11) | (1 << 15));
        g.service(0, &mut p);
        assert_eq!(
            &p.mem.data[0x100..0x103],
            &[1, 0, 0],
            "one item per 20 ns engine slot"
        );
        g.service(100_000, &mut p);
        // Only SREQ (3 < 4 entries): single transfers.
        assert_eq!(&p.mem.data[0x100..0x103], &[1, 2, 3]);
        assert_eq!(g.ch[1].control & 0xFFF, 3);
        p.fifo_in = vec![4, 5, 6, 7, 8];
        g.service(1_000_000, &mut p);
        assert_eq!(&p.mem.data[0x100..0x106], &[1, 2, 3, 4, 5, 6]);
        assert_eq!(
            p.fifo_in,
            vec![7, 8],
            "burst limited by the remaining count"
        );
        assert!(g.irq());
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn master0_cannot_reach_peripherals() {
        let d = Diag::new();
        let mut g = Gpdma::new(d.clone());
        g.set_clock(Some(100_000_000));
        g.write(&Access::m4(0), (0x030, 4), 1);
        let mut p = port();
        chw(&mut g, (2, 0x00), 0x2000_0000);
        chw(&mut g, (2, 0x04), 0x4008_3008);
        chw(&mut g, (2, 0x0C), (1 << 26) | 4); // D = 0: master 0
        chw(&mut g, (2, 0x10), 1 | (10 << 6) | (1 << 11) | (1 << 14));
        g.service(0, &mut p);
        assert!(g.irq());
        assert_eq!(g.read(&Access::m4(0), 0x00C, 4), 4);
        assert!(p.fifo_out.is_empty());
        assert_eq!(d.count(crate::diag::Severity::Misuse), 1);
    }
}
