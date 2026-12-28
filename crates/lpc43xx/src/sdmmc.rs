// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! SD/MMC host controller (UM10503 ch. 21; Synopsys DesignWare MMC with internal DMA, IDMAC).
//!
//! Commands and data move on the card bus with card-clock timing: a command takes 48 clocks,
//! the response 48 or 136 more (after 2 clocks of NCR), a response time-out takes
//! TMOUT.RESPONSE_TIMEOUT clocks (Table 359); a data block takes start bit + data bits /
//! bus width + CRC16 + end bit clocks, after the card's access time (NAC). The card
//! clock is CLK_SDIO / (2 x CLKDIV[n]) (n from CLKSRC; divider 0 = bypass), latched only by an
//! "update clock registers only" command (Table 365 bit 21: that command gives no CDONE).
//!
//! Data path: IDMAC (CTRL.USE_INTERNAL_DMAC and BMOD.DE) moves whole blocks through the
//! descriptor list (chained or dual-buffer ring, DSL skip, OWN handshake, DU suspend and
//! PLDMND resume, TI/RI/FBE/DU/CES, §21.7.6); otherwise the 32-word FIFO at 0x100 is filled
//! and drained word by word at the card rate (RXDR/TXDR by FIFOTH watermarks).
//! Auto-stop (CMD bit 12) sends CMD12 after the data and stores its response in RESP1 (ACD).
//! Not modelled (reported): CE-ATA, SDIO interrupts/read-wait, boot mode, voltage switching,
//! stream transfers.

use crate::bus::{lane_read, Access, DmaBus, Peripheral};
use crate::diag::Diag;
use crate::ext::{SdCard, SdCmdResult, SdDataError, SdResponse};
use sim_core::{Ps, PS_PER_S};
use std::collections::VecDeque;

// RINTSTS bits (Table 371).
const RE: u32 = 1 << 1;
const CDONE: u32 = 1 << 2;
const DTO: u32 = 1 << 3;
const TXDR: u32 = 1 << 4;
const RXDR: u32 = 1 << 5;
const RCRC: u32 = 1 << 6;
const DCRC: u32 = 1 << 7;
const RTO: u32 = 1 << 8;
const DRTO: u32 = 1 << 9;
const HLE: u32 = 1 << 12;
const ACD: u32 = 1 << 14;
const EBE: u32 = 1 << 15;
// IDSTS bits (Table 383).
const TI: u32 = 1 << 0;
const RI: u32 = 1 << 1;
const FBE: u32 = 1 << 2;
const DU: u32 = 1 << 4;
const CES: u32 = 1 << 5;

const FIFO_WORDS: usize = 32;

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum CmdPhase {
    /// Held back by WAIT_PRVDATA_COMPLETE (Table 365 bit 13) until the data phase ends; then the
    /// command takes `len` to go out.
    Held { len: Ps },
    /// Command bits on CMD; the card answers at `at` (end of the 48 command bits).
    Send { at: Ps },
    /// Response (or time-out) complete at `at`.
    Resp { at: Ps, res: SdCmdResult },
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct CmdOp {
    index: u8,
    arg: u32,
    cmd: u32,
    phase: CmdPhase,
    /// This is the controller's own auto-stop CMD12.
    auto_stop: bool,
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct DataOp {
    write: bool,
    total: u32,
    blk: u32,
    done: u32,
    /// Next block boundary: for reads the block end (data arrives), for writes the block start.
    next_at: Ps,
    /// Block data waiting to go to memory/FIFO (read) or collected for the card (write).
    buf: Vec<u8>,
    /// PIO: index of the next word of `buf` to stream, and its time.
    word: usize,
    word_at: Ps,
    /// Data phase waits for the IDMAC (descriptor unavailable).
    stalled: bool,
    auto_stop: bool,
    /// The card refused a block: it ignores the rest, which the controller still sends (UM10503
    /// p. 568).
    refused: bool,
    /// The block in `buf` came with a wrong CRC, which shows after its last word.
    bad_crc: bool,
    /// After the last write block, DTO at this time.
    finish_at: Option<Ps>,
    /// Read: since when the controller waits for a start bit, and whether none comes in time.
    waits_from: Ps,
    times_out: bool,
}

#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Idmac {
    cur: u32,
    loaded: Option<[u32; 4]>,
    buf_index: u8,
    off: u32,
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Sdmmc {
    ctrl: u32,
    pwren: u32,
    clkdiv: u32,
    clksrc: u32,
    clkena: u32,
    tmout: u32,
    ctype: u32,
    blksiz: u32,
    bytcnt: u32,
    intmask: u32,
    cmdarg: u32,
    cmd: u32,
    resp: [u32; 4],
    rintsts: u32,
    fifoth: u32,
    debnce: u32,
    rst_n: u32,
    bmod: u32,
    dbaddr: u32,
    idsts: u32,
    idinten: u32,
    tcbcnt: u32,
    tbbcnt: u32,
    /// Card-clock registers as latched by the last update-clock command.
    eff_clk: (u32, u32, u32),
    base_hz: Option<u64>,
    op: Option<CmdOp>,
    data: Option<DataOp>,
    busy_until: Ps,
    last_resp_index: u32,
    fifo: VecDeque<u32>,
    idmac: Idmac,
    pub card_present: bool,
    pub write_protect: bool,
    diag: Diag,
}

impl Sdmmc {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(diag: Diag) -> Self {
        Sdmmc {
            ctrl: 0,
            pwren: 0,
            clkdiv: 0,
            clksrc: 0,
            clkena: 0,
            tmout: 0xFFFF_FF40,
            ctype: 0,
            blksiz: 0x200,
            bytcnt: 0x200,
            intmask: 0,
            cmdarg: 0,
            cmd: 0,
            resp: [0; 4],
            rintsts: 0,
            fifoth: 0x0F80_0000,
            debnce: 0xFF_FFFF,
            rst_n: 1,
            bmod: 0,
            dbaddr: 0,
            idsts: 0,
            idinten: 0,
            tcbcnt: 0,
            tbbcnt: 0,
            eff_clk: (0, 0, 0),
            base_hz: None,
            op: None,
            data: None,
            busy_until: 0,
            last_resp_index: 0,
            fifo: VecDeque::new(),
            idmac: Idmac::default(),
            card_present: true,
            write_protect: false,
            diag,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self) {
        let (b, p, w, d) = (
            self.base_hz,
            self.card_present,
            self.write_protect,
            self.diag.clone(),
        );
        *self = Sdmmc::new(d);
        self.base_hz = b;
        self.card_present = p;
        self.write_protect = w;
    }
    // TRLC-LINKS: REQ-SIM-012
    /// CLK_SDIO (BASE_SDIO_CLK through CCU2).
    pub fn set_clock(&mut self, hz: Option<u64>) {
        self.base_hz = hz;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Card clock in Hz as latched (None = stopped).
    pub fn card_hz(&self) -> Option<u64> {
        let (div, src, ena) = self.eff_clk;
        if ena & 1 == 0 {
            return None;
        }
        let d = (div >> (8 * (src & 3))) & 0xFF;
        let base = self.base_hz?;
        Some(if d == 0 { base } else { base / (2 * d as u64) })
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn clk_ps(&self) -> Option<Ps> {
        self.card_hz().map(|f| PS_PER_S.div_ceil(f))
    }
    // TRLC-LINKS: REQ-SIM-008
    fn width(&self) -> u32 {
        if self.ctype & (1 << 16) != 0 {
            8
        } else if self.ctype & 1 != 0 {
            4
        } else {
            1
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    fn idmac_on(&self) -> bool {
        self.ctrl & (1 << 25) != 0 && self.bmod & (1 << 7) != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn irq(&self) -> bool {
        let biu = self.ctrl & (1 << 4) != 0 && self.rintsts & self.intmask & 0x1_FFFF != 0;
        let e = self.idsts & self.idinten;
        let nis = self.idinten & (1 << 8) != 0 && e & (TI | RI) != 0;
        let ais = self.idinten & (1 << 9) != 0 && e & (FBE | DU | CES) != 0;
        biu || nis || ais
    }

    // TRLC-LINKS: REQ-SIM-008
    /// IDSTS (Table 383). The summaries NIS and AIS follow the bits that IDINTEN unmasks only.
    fn idsts_value(&self) -> u32 {
        let mut v = self.idsts & 0x37;
        let unmasked = v & self.idinten;
        if unmasked & (TI | RI) != 0 {
            v |= 1 << 8;
        }
        if unmasked & (FBE | DU | CES) != 0 {
            v |= 1 << 9;
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    /// STATUS (Table 373): FIFO watermarks/empty/full, command FSM busy, card present (DAT3),
    /// DAT0 busy, data FSM busy, last response index, FIFO count.
    fn status(&self, now: Ps) -> u32 {
        let n = self.fifo.len() as u32;
        let rxw = (self.fifoth >> 16) & 0xFFF;
        let txw = self.fifoth & 0xFFF;
        (n > rxw) as u32
            | ((n <= txw) as u32) << 1
            | ((n == 0) as u32) << 2
            | ((n as usize >= FIFO_WORDS) as u32) << 3
            | (self.op.is_some() as u32) << 4
            | (self.card_present as u32) << 8
            | ((now < self.busy_until) as u32) << 9
            | (self.data.is_some() as u32) << 10
            | (self.last_resp_index & 0x3F) << 11
            | (n & 0x1FFF) << 17
    }

    // TRLC-LINKS: REQ-SIM-008
    fn update_fifo_flags(&mut self) {
        if let Some(w) = self.data.as_ref().map(|d| d.write) {
            self.fifo_flags(w);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// RXDR/TXDR from the FIFO level against the FIFOTH watermarks (PIO only).
    fn fifo_flags(&mut self, write: bool) {
        if self.idmac_on() {
            return;
        }
        let n = self.fifo.len() as u32;
        if !write && n > (self.fifoth >> 16) & 0xFFF {
            self.rintsts |= RXDR;
        }
        if write && n <= self.fifoth & 0xFFF {
            self.rintsts |= TXDR;
        }
    }

    // ---------------------------------------------------------------- command path

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn start_command(&mut self, now: Ps) {
        let c = self.cmd;
        if c & (1 << 21) != 0 {
            // Update clock registers only: no CDONE (Table 365).
            self.eff_clk = (self.clkdiv, self.clksrc, self.clkena);
            self.cmd &= !(1 << 31);
            self.diag
                .info(now, "SDMMC", format!("card clock {:?} Hz", self.card_hz()));
            return;
        }
        self.unmodelled_flags(now);
        let Some(clk) = self.clk_ps() else {
            self.diag
                .misuse(now, "SDMMC", "command started with the card clock stopped");
            self.rintsts |= HLE;
            self.cmd &= !(1 << 31);
            return;
        };
        if self.pwren & 1 == 0 {
            self.diag
                .misuse(now, "SDMMC", "command started with card power off (PWREN)");
        }
        self.op = Some(CmdOp {
            index: (c & 0x3F) as u8,
            arg: self.cmdarg,
            cmd: c,
            phase: self.first_phase(now, clk),
            auto_stop: false,
        });
        // The CIU takes the command: START_CMD clears (Table 365).
        self.cmd &= !(1 << 31);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// How the command in CMD begins: at once, or after the data phase (Table 365 bit 13).
    fn first_phase(&self, now: Ps, clk: Ps) -> CmdPhase {
        let init = if self.cmd & (1 << 15) != 0 { 80 } else { 0 };
        let len = (2 + init + 48) * clk;
        if self.cmd & (1 << 13) != 0 && self.data.is_some() {
            CmdPhase::Held { len }
        } else {
            CmdPhase::Send { at: now + len }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn unmodelled_flags(&self, now: Ps) {
        let c = self.cmd;
        if c & ((1 << 22) | (1 << 23) | (1 << 24) | (1 << 26) | (1 << 28)) != 0 {
            self.diag.unimpl(
                now,
                "SDMMC",
                format!("CMD flags {c:#010x} (CE-ATA/boot/voltage switch) not modelled"),
            );
        }
        if c & (1 << 11) != 0 {
            self.diag
                .unimpl(now, "SDMMC", "stream data transfer not modelled");
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn resp_bits(cmd: u32) -> u64 {
        if cmd & (1 << 6) == 0 {
            0
        } else if cmd & (1 << 7) != 0 {
            136
        } else {
            48
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Next time something happens.
    /// End of DAT0 busy after `now` (STATUS.DATA_BUSY changes then).
    pub fn busy_end(&self, now: Ps) -> Option<Ps> {
        (self.busy_until > now).then_some(self.busy_until)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DAT0 held low by the card for good, or let go (see `busy_end`).
    pub fn hold_busy(&mut self, now: Ps, busy: bool) {
        self.busy_until = if busy {
            now + sim_core::sd::BUSY_FOREVER
        } else {
            self.busy_until.min(now)
        };
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub fn next_event(&self) -> Option<Ps> {
        let cmd = self.op.as_ref().map(CmdOp::at);
        let data = self.data.as_ref().and_then(|d| self.data_event(d));
        [cmd, data].into_iter().flatten().min()
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Next event of the data phase (None while it waits for the IDMAC or the FIFO).
    fn data_event(&self, d: &DataOp) -> Option<Ps> {
        if d.stalled {
            return None;
        }
        if let Some(f) = d.finish_at {
            return Some(f);
        }
        let streaming = !d.write && !self.idmac_on() && d.word < d.buf.len() / 4;
        Some(if streaming { d.word_at } else { d.next_at })
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Run the bus up to `now`. `card` is the device on the SD/MMC bus.
    pub fn advance<'c>(
        &mut self,
        now: Ps,
        mut card: Option<&mut (dyn SdCard + 'c)>,
        mem: &mut dyn DmaBus,
    ) {
        for _ in 0..100_000 {
            let Some(t) = self.next_event() else { break };
            if t > now {
                break;
            }
            if self.op.as_ref().is_some_and(|op| op.at() == t) {
                self.step_cmd(t, card.as_deref_mut());
            } else {
                self.step_data(t, card.as_deref_mut(), mem);
                self.release_command(t);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// A command that waited for the data phase goes out once that is over.
    fn release_command(&mut self, t: Ps) {
        if self.data.is_some() {
            return;
        }
        if let Some(op) = &mut self.op {
            if let CmdPhase::Held { len } = op.phase {
                op.phase = CmdPhase::Send { at: t + len };
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn step_cmd<'c>(&mut self, t: Ps, card: Option<&mut (dyn SdCard + 'c)>) {
        let mut op = self.op.take().unwrap();
        let clk = self.clk_ps().unwrap_or(1);
        match op.phase {
            CmdPhase::Send { .. } => {
                let res = match card {
                    Some(c) if self.card_present && self.rst_n & self.pwren & 1 != 0 => {
                        c.command(t, op.index, op.arg)
                    }
                    _ => SdCmdResult::none(),
                };
                let rb = Self::resp_bits(op.cmd);
                let at = if rb == 0 {
                    t
                } else if res.resp == SdResponse::None {
                    t + (self.tmout & 0xFF) as u64 * clk
                } else {
                    t + (2 + rb) * clk
                };
                op.phase = CmdPhase::Resp { at, res };
                self.op = Some(op);
            }
            CmdPhase::Resp { res, .. } => self.finish_cmd(t, op, res),
            CmdPhase::Held { .. } => self.op = Some(op),
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn finish_cmd(&mut self, t: Ps, op: CmdOp, res: SdCmdResult) {
        let ok = op.cmd & (1 << 6) == 0 || self.check_response(&op, &res);
        if res.busy_ps > 0 {
            self.busy_until = t + res.busy_ps;
        }
        if op.auto_stop {
            self.rintsts |= ACD;
            return;
        }
        self.rintsts |= CDONE;
        if op.cmd & (1 << 9) == 0 {
            return;
        }
        if ok {
            self.start_data(t, &op);
        } else if self.idmac_on() {
            // No data phase after a failed response; DW reports DTO-less end (CES for IDMAC).
            self.idsts |= CES;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Store an expected response; RTO/RE/RCRC on trouble. True if the response is usable.
    fn check_response(&mut self, op: &CmdOp, res: &SdCmdResult) -> bool {
        let ok = self.store_response(op, &res.resp);
        if ok && !res.crc_ok && op.cmd & (1 << 8) != 0 {
            self.rintsts |= RCRC | RE;
        }
        self.last_resp_index = op.index as u32;
        ok
    }

    // TRLC-LINKS: REQ-SIM-008
    /// RESP0-3 from the response; a missing one is RTO, a 48-bit answer where 136 bits were
    /// expected (or the reverse) end-bit/CRC trouble (RE). The auto-stop response goes to
    /// RESP1 (Table 367).
    fn store_response(&mut self, op: &CmdOp, resp: &SdResponse) -> bool {
        let long = op.cmd & (1 << 7) != 0;
        match (resp, long) {
            (SdResponse::None, _) => {
                self.rintsts |= RTO;
                false
            }
            (SdResponse::R48(v), false) => {
                self.resp[if op.auto_stop { 1 } else { 0 }] = *v;
                true
            }
            (SdResponse::R136(w), true) => {
                self.resp = *w;
                true
            }
            _ => {
                self.rintsts |= RE;
                false
            }
        }
    }

    // ---------------------------------------------------------------- data path

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn block_ps(&self, blk: u32) -> Ps {
        let clk = self.clk_ps().unwrap_or(1);
        // start bit + data + CRC16 + end bit, per DAT line.
        (1 + (blk as u64 * 8).div_ceil(self.width() as u64) + 16 + 1) * clk
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn start_data(&mut self, t: Ps, op: &CmdOp) {
        let write = op.cmd & (1 << 10) != 0;
        let blk = self.blksiz & 0xFFFF;
        let total = self.bytcnt;
        if blk == 0 || total == 0 {
            self.diag.unimpl(
                t,
                "SDMMC",
                "open-ended (BYTCNT/BLKSIZ 0) transfers not modelled",
            );
            return;
        }
        if !total.is_multiple_of(blk) {
            self.diag.misuse(
                t,
                "SDMMC",
                format!("BYTCNT {total} not a multiple of BLKSIZ {blk}"),
            );
        }
        self.tcbcnt = 0;
        self.tbbcnt = 0;
        let clk = self.clk_ps().unwrap_or(1);
        // Write data starts after the response plus NWR (2 clocks); read data after NAC.
        let first = if write { t + 2 * clk } else { t };
        let mut d = DataOp {
            write,
            total,
            blk,
            done: 0,
            next_at: first,
            buf: vec![],
            word: 0,
            word_at: first,
            stalled: false,
            auto_stop: op.cmd & (1 << 12) != 0,
            refused: false,
            bad_crc: false,
            finish_at: None,
            waits_from: t,
            times_out: false,
        };
        if !write {
            d.next_at = Ps::MAX; // set when the first block is requested
        }
        self.data = Some(d);
        if !write {
            self.schedule_read_block(t);
        } else {
            self.update_fifo_flags();
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn schedule_read_block(&mut self, from: Ps) {
        let blk = self.data.as_ref().unwrap().blk;
        let bp = self.block_ps(blk);
        let d = self.data.as_mut().unwrap();
        // The card's NAC is applied when the block is fetched (see step_data).
        d.next_at = from + bp;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn step_data<'c>(&mut self, t: Ps, card: Option<&mut (dyn SdCard + 'c)>, mem: &mut dyn DmaBus) {
        let d = self.data.take().unwrap();
        if d.finish_at.is_some_and(|f| f <= t) {
            self.end_data(t, d, card);
            return;
        }
        self.data = if d.write {
            self.step_write(t, d, (card, mem))
        } else {
            self.step_read(t, d, (card, mem))
        };
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Read: stream the block into the FIFO (PIO) or to memory (IDMAC), fetching the next
    /// block from the card at its end. Returns the data phase if it continues.
    fn step_read<'c>(
        &mut self,
        t: Ps,
        d: DataOp,
        (mut card, mem): (Option<&mut (dyn SdCard + 'c)>, &mut dyn DmaBus),
    ) -> Option<DataOp> {
        let pio = !self.idmac_on();
        if pio && d.word < d.buf.len() / 4 && d.word_at <= t {
            return self.stream_word(t, d, card);
        }
        if d.next_at > t {
            return Some(d);
        }
        let mut d = match self.read_ready(t, d, card.as_deref_mut()) {
            Ok(d) => d,
            Err(next) => return next,
        };
        if pio {
            d.word = 0;
            d.word_at = t;
            return Some(d);
        }
        self.read_block_to_mem(t, d, (card, mem))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// PIO read: one word into the FIFO, or stall while it is full (resumed by a DATA read).
    fn stream_word<'c>(
        &mut self,
        t: Ps,
        mut d: DataOp,
        card: Option<&mut (dyn SdCard + 'c)>,
    ) -> Option<DataOp> {
        if self.fifo.len() < FIFO_WORDS {
            let w = u32::from_le_bytes(d.buf[4 * d.word..4 * d.word + 4].try_into().unwrap());
            self.fifo.push_back(w);
            self.tbbcnt += 4;
            d.word += 1;
            d.word_at = t + self.block_ps(d.blk) / (d.blk as u64 / 4).max(1);
            self.fifo_flags(d.write);
        } else {
            d.word_at = Ps::MAX;
        }
        if d.word != d.buf.len() / 4 {
            return Some(d);
        }
        d.buf.clear();
        d.word = 0;
        self.block_crc(&mut d);
        if d.done >= d.total {
            self.end_data(t, d, card);
            return None;
        }
        d.waits_from = t;
        d.next_at = t + self.block_ps(d.blk);
        Some(d)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// A block has been clocked in from the card (Ok with the data in `buf`); Err carries
    /// what to do instead: wait for the card's access time, or the phase ended (DRTO).
    fn read_ready<'c>(
        &mut self,
        t: Ps,
        mut d: DataOp,
        mut card: Option<&mut (dyn SdCard + 'c)>,
    ) -> Result<DataOp, Option<DataOp>> {
        if !d.buf.is_empty() {
            return Ok(d);
        }
        if d.times_out {
            self.rintsts |= DRTO;
            self.end_data(t, d, None);
            return Err(None);
        }
        let lines_fit = self.lines_fit(t, card.as_deref());
        let Some((mut buf, r)) = card_read(t, &mut d, card.as_deref_mut()) else {
            let starts = d.next_at.saturating_sub(self.block_ps(d.blk));
            if starts > self.read_deadline(&d) {
                d = self.give_up_read(t, d);
            }
            return Err(Some(d));
        };
        match r {
            Err(SdDataError::Timeout) => return Err(Some(self.give_up_read(t, d))),
            r => d.bad_crc = r.is_err() || !lines_fit,
        }
        if !lines_fit {
            if let Some(c) = card.filter(|_| r.is_ok()) {
                c.block_lost(t, None);
            }
            buf.iter_mut().for_each(|b| *b = !*b);
        }
        if self.idmac_on() {
            self.block_crc(&mut d);
        }
        self.tcbcnt += d.blk;
        d.done += d.blk;
        d.buf = buf;
        Ok(d)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// CTYPE has the number of data lines the card uses. If not, the CRC of every block is
    /// wrong, in both directions.
    fn lines_fit<'c>(&self, t: Ps, card: Option<&(dyn SdCard + 'c)>) -> bool {
        let (own, card) = (self.width(), card.and_then(SdCard::data_lines));
        let fit = card.is_none_or(|n| n == own);
        if !fit {
            let what = "data with another bus width in CTYPE than the card's";
            self.diag.misuse(t, "SDMMC", what);
        }
        fit
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// TMOUT.DATA_TIMEOUT cycles of the card clock without a start bit (UM10503 Table 359).
    fn read_deadline(&self, d: &DataOp) -> Ps {
        let clk = self.clk_ps().unwrap_or(1);
        d.waits_from
            .saturating_add(u64::from(self.tmout >> 8) * clk)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// No start bit comes in time: the phase goes on until the time-out.
    fn give_up_read(&self, t: Ps, mut d: DataOp) -> DataOp {
        d.times_out = true;
        d.next_at = self.read_deadline(&d).max(t);
        d
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-118
    /// The CRC follows the data of a block: a wrong one shows when the words are in the FIFO.
    fn block_crc(&mut self, d: &mut DataOp) {
        if std::mem::take(&mut d.bad_crc) {
            self.rintsts |= DCRC;
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// IDMAC read: the block to memory; a missing descriptor stalls until PLDMND.
    fn read_block_to_mem<'c>(
        &mut self,
        t: Ps,
        mut d: DataOp,
        (card, mem): (Option<&mut (dyn SdCard + 'c)>, &mut dyn DmaBus),
    ) -> Option<DataOp> {
        let buf = std::mem::take(&mut d.buf);
        match self.idmac_move((t, mem), IdmacData::ToMem(&buf), &d) {
            Ok(true) => {
                self.tbbcnt += d.blk;
                if d.done >= d.total {
                    self.end_data(t, d, card);
                    return None;
                }
                d.waits_from = t;
                d.next_at = t + self.block_ps(d.blk);
            }
            Ok(false) => {
                d.buf = buf; // descriptor unavailable: wait for PLDMND
                d.stalled = true;
            }
            Err(()) => return None,
        }
        Some(d)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Write: collect one block (from memory or the FIFO), then clock it out.
    fn step_write<'c>(
        &mut self,
        t: Ps,
        d: DataOp,
        (card, mem): (Option<&mut (dyn SdCard + 'c)>, &mut dyn DmaBus),
    ) -> Option<DataOp> {
        if d.next_at > t {
            return Some(d);
        }
        if d.buf.len() < d.blk as usize {
            return self.collect_block(t, d, mem);
        }
        self.send_block(t, d, card)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Collect the next write block; once complete it goes over the bus.
    fn collect_block(&mut self, t: Ps, mut d: DataOp, mem: &mut dyn DmaBus) -> Option<DataOp> {
        let got = if self.idmac_on() {
            self.collect_idmac(t, &mut d, mem)
        } else {
            Ok(self.collect_pio(&mut d))
        };
        match got {
            Ok(true) => d.next_at = t + self.block_ps(d.blk),
            // Waits for DATA writes (PIO) or PLDMND (IDMAC).
            Ok(false) => d.stalled = true,
            Err(()) => return None,
        }
        Some(d)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Take words from the FIFO into the block; true when it is complete.
    fn collect_pio(&mut self, d: &mut DataOp) -> bool {
        while d.buf.len() < d.blk as usize {
            let Some(w) = self.fifo.pop_front() else {
                break;
            };
            d.buf.extend_from_slice(&w.to_le_bytes());
            self.tbbcnt += 4;
        }
        self.fifo_flags(d.write);
        d.buf.len() >= d.blk as usize
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Fetch the block from memory through the descriptors; false when suspended (DU).
    fn collect_idmac(&mut self, t: Ps, d: &mut DataOp, mem: &mut dyn DmaBus) -> Result<bool, ()> {
        let mut buf = vec![0u8; d.blk as usize];
        let done = self.idmac_move((t, mem), IdmacData::FromMem(&mut buf), d)?;
        if done {
            self.tbbcnt += d.blk;
            d.buf = buf;
        }
        Ok(done)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The block goes to the card. The CRC status token takes ~8 clocks, then busy while the
    /// card programs (NWR..); after the last block DTO follows, also when a block was refused.
    fn send_block<'c>(
        &mut self,
        t: Ps,
        mut d: DataOp,
        card: Option<&mut (dyn SdCard + 'c)>,
    ) -> Option<DataOp> {
        let block = std::mem::take(&mut d.buf);
        let clk = self.clk_ps().unwrap_or(1);
        let lines_fit = self.lines_fit(t, card.as_deref());
        let res = match card {
            Some(c) if !d.refused && !lines_fit => {
                c.block_lost(t, Some(&block));
                Err(SdDataError::Crc)
            }
            Some(c) if !d.refused => c.write_data(t, &block),
            _ => Err(SdDataError::Crc),
        };
        self.tcbcnt += d.blk;
        d.done += d.blk;
        if res.is_err() {
            self.rintsts |= DCRC;
            d.refused = true;
        }
        let busy = res.unwrap_or(0);
        let end = t + 8 * clk;
        self.busy_until = end + busy;
        if d.done >= d.total {
            d.finish_at = Some(end);
        } else {
            d.next_at = end + busy + 2 * clk;
        }
        Some(d)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn end_data<'c>(&mut self, t: Ps, d: DataOp, card: Option<&mut (dyn SdCard + 'c)>) {
        self.rintsts |= DTO;
        self.fifo_flags(d.write);
        if d.auto_stop {
            // The controller sends CMD12 itself (Table 387), response in RESP1, ACD.
            let clk = self.clk_ps().unwrap_or(1);
            let res = match card {
                Some(c) => c.command(t, 12, 0),
                None => SdCmdResult::none(),
            };
            let at = t + (2 + 48 + 2 + 48) * clk;
            self.op = Some(CmdOp {
                index: 12,
                arg: 0,
                cmd: (1 << 6) | 12,
                phase: CmdPhase::Resp { at, res },
                auto_stop: true,
            });
        }
        if self.rintsts & (DRTO | DCRC | EBE) != 0 && self.idmac_on() {
            self.idsts |= CES;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Move one block between the card side and memory through the descriptor list.
    /// Ok(true) = done, Ok(false) = suspended (DU), Err = fatal bus error.
    fn idmac_move(
        &mut self,
        (t, mem): (Ps, &mut dyn DmaBus),
        mut data: IdmacData,
        d: &DataOp,
    ) -> Result<bool, ()> {
        let len = data.len();
        let mut pos = 0u32;
        while pos < len {
            let Some(desc) = self.idmac_desc(t, &mut *mem)? else {
                return Ok(false);
            };
            pos += self.idmac_copy((t, &mut *mem), &mut data, (&desc, pos, len))?;
            let (bs, _) = self.idmac_buffer(&desc);
            let data_end = at_data_end(d, pos, len);
            let used_up = self.idmac.off >= bs || (data_end && desc[0] & (1 << 2) != 0);
            if !used_up {
                continue;
            }
            // This buffer is used up: next buffer or close the descriptor.
            if self.second_buffer(&desc, (data_end, bs)) {
                self.idmac.buf_index = 1;
                self.idmac.off = 0;
                continue;
            }
            self.close_desc((t, &mut *mem), &desc, d.write)?;
        }
        Ok(true)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The current descriptor, fetched if needed; None when the host does not own it (suspend,
    /// §21.7.6.6 step 5).
    fn idmac_desc(&mut self, t: Ps, mem: &mut dyn DmaBus) -> Result<Option<[u32; 4]>, ()> {
        if let Some(x) = self.idmac.loaded {
            return Ok(Some(x));
        }
        let mut b = [0u8; 16];
        if mem.dma_read(self.idmac.cur, &mut b).is_err() {
            return self.fbe(t, self.idmac.cur).map(|_| None);
        }
        let w: [u32; 4] =
            std::array::from_fn(|i| u32::from_le_bytes(b[4 * i..4 * i + 4].try_into().unwrap()));
        if w[0] & (1 << 31) == 0 {
            self.idsts |= DU;
            return Ok(None);
        }
        self.idmac.loaded = Some(w);
        self.idmac.buf_index = 0;
        self.idmac.off = 0;
        Ok(Some(w))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// (size, address) of the descriptor's current buffer (a chained descriptor has one).
    fn idmac_buffer(&self, desc: &[u32; 4]) -> (u32, u32) {
        let chained = desc[0] & (1 << 4) != 0;
        match (self.idmac.buf_index, chained) {
            (0, _) => (desc[1] & 0x1FFF, desc[2]),
            (_, true) => (0, desc[3]),
            _ => ((desc[1] >> 13) & 0x1FFF, desc[3]),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Copy what fits of the block at `pos` into/out of the current buffer; the bytes moved.
    fn idmac_copy(
        &mut self,
        (t, mem): (Ps, &mut dyn DmaBus),
        data: &mut IdmacData,
        (desc, pos, len): (&[u32; 4], u32, u32),
    ) -> Result<u32, ()> {
        let (bs, base) = self.idmac_buffer(desc);
        let n = (bs - self.idmac.off.min(bs)).min(len - pos);
        if n == 0 {
            return Ok(0);
        }
        let addr = (base & !3).wrapping_add(self.idmac.off);
        if data
            .transfer(mem, addr, pos as usize..(pos + n) as usize)
            .is_err()
        {
            return self.fbe(t, addr).map(|_| 0);
        }
        self.idmac.off += n;
        Ok(n)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Dual-buffer descriptor: continue with its second buffer (unless the data ends inside
    /// the first).
    fn second_buffer(&self, desc: &[u32; 4], (data_end, bs): (bool, u32)) -> bool {
        let first = self.idmac.buf_index == 0 && desc[0] & (1 << 4) == 0;
        let has_second = (desc[1] >> 13) & 0x1FFF != 0;
        let ends_here = data_end && self.idmac.off < bs;
        first && has_second && !ends_here
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Close the descriptor: clear OWN (§21.7.6.6 step 10), TI/RI unless DIC, go to the next
    /// one (ring end, chain or the next in the list with DSL skip).
    fn close_desc(
        &mut self,
        (t, mem): (Ps, &mut dyn DmaBus),
        desc: &[u32; 4],
        write: bool,
    ) -> Result<(), ()> {
        if mem.write_u32(self.idmac.cur, desc[0] & !(1 << 31)).is_err() {
            return self.fbe(t, self.idmac.cur).map(|_| ());
        }
        if desc[0] & 2 == 0 {
            self.idsts |= if write { TI } else { RI };
        }
        self.idmac.loaded = None;
        let skip = ((self.bmod >> 2) & 0x1F) * 4;
        self.idmac.cur = if desc[0] & (1 << 5) != 0 {
            self.dbaddr
        } else if desc[0] & (1 << 4) != 0 {
            desc[3]
        } else {
            self.idmac.cur.wrapping_add(16 + skip)
        };
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DATA read: one word from the FIFO; FIFO space again restarts a stopped card clock.
    fn read_data_fifo(&mut self, now: Ps) -> u32 {
        let w = self.fifo.pop_front();
        if w.is_none() {
            self.diag
                .misuse(now, "SDMMC", "DATA read with the FIFO empty");
        }
        if let Some(d) = &mut self.data {
            if !d.write && d.word_at == Ps::MAX {
                d.word_at = now;
            }
        }
        w.unwrap_or(0)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Address the IDMAC is at in the current buffer (DSCADDR's companion BUFADDR).
    fn cur_buf_addr(&self) -> u32 {
        let Some(d) = self.idmac.loaded else {
            return 0;
        };
        let base = if self.idmac.buf_index == 0 {
            d[2]
        } else {
            d[3]
        };
        base.wrapping_add(self.idmac.off)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// CTRL; the reset bits self-clear (Table 354).
    fn write_ctrl(&mut self, now: Ps, value: u32) {
        if value & 1 != 0 {
            self.op = None;
            self.data = None;
            self.fifo.clear();
            self.cmd &= !(1 << 31);
        }
        if value & 2 != 0 {
            self.fifo.clear();
        }
        self.ctrl = value & !7 & 0x0307_0FF0;
        if value & (1 << 6 | 1 << 7 | 1 << 8 | 1 << 9 | 1 << 10) != 0 {
            self.diag
                .unimpl(now, "SDMMC", "CTRL SDIO/CE-ATA controls not modelled");
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// CMD; a command written while the previous one is still being processed is HLE.
    fn write_cmd(&mut self, now: Ps, value: u32) {
        let in_progress = self.op.is_some() && value & ((1 << 21) | (1 << 14)) == 0;
        if self.cmd & (1 << 31) != 0 || in_progress {
            self.rintsts |= HLE;
            self.diag.misuse(
                now,
                "SDMMC",
                "CMD written while a command is in progress (HLE)",
            );
            return;
        }
        self.cmd = value;
        if value & (1 << 31) == 0 {
            return;
        }
        if value & (1 << 14) != 0 {
            // STOP_ABORT: an explicit stop ends the data phase now.
            self.data = None;
        }
        self.start_command(now);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write_rst_n(&mut self, now: Ps, value: u32) {
        if (self.rst_n ^ value) & 1 != 0 {
            let what = if value & 1 == 0 {
                "card RST_n asserted"
            } else {
                "card RST_n released"
            };
            self.diag.info(now, "SDMMC", what);
        }
        self.rst_n = value & 1;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// BMOD; SWR resets the IDMAC (Table 380).
    fn write_bmod(&mut self, value: u32) {
        if value & 1 != 0 {
            self.idmac = Idmac {
                cur: self.dbaddr,
                ..Default::default()
            };
            self.idsts = 0;
        }
        self.bmod = value & 0xFE;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// PLDMND: resume a suspended IDMAC.
    fn poll_demand(&mut self, now: Ps) {
        self.idmac.loaded = None;
        if let Some(d) = &mut self.data {
            if d.stalled {
                d.stalled = false;
                d.next_at = d.next_at.min(now).max(now);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write_dbaddr(&mut self, value: u32) {
        self.dbaddr = value & !3;
        self.idmac = Idmac {
            cur: self.dbaddr,
            ..Default::default()
        };
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DATA write: into the FIFO (FRUN when full); a PIO write waiting for data resumes.
    fn write_data_fifo(&mut self, now: Ps, value: u32) {
        if self.fifo.len() >= FIFO_WORDS {
            self.rintsts |= 1 << 11;
            self.diag
                .misuse(now, "SDMMC", "DATA written with the FIFO full (FRUN)");
            return;
        }
        self.fifo.push_back(value);
        let pio = !self.idmac_on();
        if let Some(d) = &mut self.data {
            if d.write && d.stalled && pio {
                d.stalled = false;
                d.next_at = d.next_at.max(now);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn fbe(&mut self, t: Ps, addr: u32) -> Result<bool, ()> {
        self.diag
            .misuse(t, "SDMMC", format!("IDMAC bus error at {addr:#010x} (FBE)"));
        self.idsts |= FBE;
        Err(())
    }
}

enum IdmacData<'a> {
    ToMem(&'a [u8]),
    FromMem(&'a mut [u8]),
}

impl IdmacData<'_> {
    // TRLC-LINKS: REQ-SIM-008
    fn len(&self) -> u32 {
        match self {
            IdmacData::ToMem(b) => b.len() as u32,
            IdmacData::FromMem(b) => b.len() as u32,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Move `range` of the block to or from memory at `addr`.
    fn transfer(
        &mut self,
        mem: &mut dyn DmaBus,
        addr: u32,
        range: std::ops::Range<usize>,
    ) -> Result<(), crate::bus::BusError> {
        match self {
            IdmacData::ToMem(b) => mem.dma_write(addr, &b[range]),
            IdmacData::FromMem(b) => mem.dma_read(addr, &mut b[range]),
        }
    }
}

impl CmdOp {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Time the current phase ends.
    fn at(&self) -> Ps {
        match &self.phase {
            CmdPhase::Held { .. } => Ps::MAX,
            CmdPhase::Send { at } | CmdPhase::Resp { at, .. } => *at,
        }
    }
}

// TRLC-LINKS: REQ-SIM-008
/// The data ends with this block move (`pos` of `len` bytes moved): the IDMAC closes the
/// descriptor with LD set there.
fn at_data_end(d: &DataOp, pos: u32, len: u32) -> bool {
    let moved = d.done + if d.write { pos } else { 0 };
    let last = d.write || d.done >= d.total;
    moved >= d.total && pos == len && last
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
/// Clock the next read block in from the card: (data, result), or None while the card's
/// access time (NAC) is applied before the first block.
fn card_read<'c>(
    t: Ps,
    d: &mut DataOp,
    card: Option<&mut (dyn SdCard + 'c)>,
) -> Option<(Vec<u8>, Result<(), SdDataError>)> {
    let mut buf = vec![0u8; d.blk as usize];
    let Some(c) = card else {
        return Some((buf, Err(SdDataError::Timeout)));
    };
    let nac = c.read_access_ps();
    if nac > 0 && d.done == 0 && d.word_at != Ps::MAX - 1 {
        // First block: apply the card's access time once.
        d.word_at = Ps::MAX - 1;
        d.next_at = t + nac;
        return None;
    }
    let r = c.read_data(t, &mut buf);
    Some((buf, r))
}

type ReadReg = (u32, fn(&Sdmmc) -> u32);
type WriteReg = (u32, fn(&mut Sdmmc, Ps, u32));

/// Registers read without side effects (Table 352); RESP, STATUS and DATA are separate.
const READ_REGS: [ReadReg; 28] = [
    (0x000, |s| s.ctrl),
    (0x004, |s| s.pwren),
    (0x008, |s| s.clkdiv),
    (0x00C, |s| s.clksrc),
    (0x010, |s| s.clkena),
    (0x014, |s| s.tmout),
    (0x018, |s| s.ctype),
    (0x01C, |s| s.blksiz),
    (0x020, |s| s.bytcnt),
    (0x024, |s| s.intmask),
    (0x028, |s| s.cmdarg),
    (0x02C, |s| s.cmd),
    (0x040, |s| s.rintsts & s.intmask),
    (0x044, |s| s.rintsts),
    (0x04C, |s| s.fifoth),
    (0x050, |s| !s.card_present as u32),
    (0x054, |s| s.write_protect as u32),
    (0x05C, |s| s.tcbcnt),
    (0x060, |s| s.tbbcnt),
    (0x064, |s| s.debnce),
    (0x078, |s| s.rst_n),
    (0x080, |s| s.bmod | (((s.fifoth >> 28) & 7) << 8)),
    (0x084, |_| 0),
    (0x088, |s| s.dbaddr),
    (0x08C, Sdmmc::idsts_value),
    (0x090, |s| s.idinten),
    (0x094, |s| s.idmac.cur),
    (0x098, Sdmmc::cur_buf_addr),
];

/// Register writes with their masks (Table 352); RINTSTS and IDSTS are write-1-to-clear.
const WRITE_REGS: [WriteReg; 21] = [
    (0x000, Sdmmc::write_ctrl),
    (0x004, |s, _, v| s.pwren = v & 1),
    (0x008, |s, _, v| s.clkdiv = v),
    (0x00C, |s, _, v| s.clksrc = v & 3),
    (0x010, |s, _, v| s.clkena = v & 0x1_0001),
    (0x014, |s, _, v| s.tmout = v),
    (0x018, |s, _, v| s.ctype = v & 0x1_0001),
    (0x01C, |s, _, v| s.blksiz = v & 0xFFFF),
    (0x020, |s, _, v| s.bytcnt = v),
    (0x024, |s, _, v| s.intmask = v & 0x1_FFFF),
    (0x028, |s, _, v| s.cmdarg = v),
    (0x02C, Sdmmc::write_cmd),
    (0x044, |s, _, v| s.rintsts &= !v),
    (0x04C, |s, _, v| s.fifoth = v & 0x7FFF_0FFF),
    (0x064, |s, _, v| s.debnce = v & 0xFF_FFFF),
    (0x078, Sdmmc::write_rst_n),
    (0x080, |s, _, v| s.write_bmod(v)),
    (0x084, |s, now, _| s.poll_demand(now)),
    (0x088, |s, _, v| s.write_dbaddr(v)),
    (0x08C, |s, _, v| s.idsts &= !(v & 0x337)),
    (0x090, |s, _, v| s.idinten = v & 0x337),
];

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
impl Peripheral for Sdmmc {
    // TRLC-LINKS: REQ-SIM-008
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        let o = off & !3;
        let v = match o {
            0x030..=0x03C => Some(self.resp[((o - 0x30) / 4) as usize]),
            0x048 => Some(self.status(a.now)),
            0x100..=0x1FF => Some(self.read_data_fifo(a.now)),
            _ => READ_REGS.iter().find(|e| e.0 == o).map(|e| (e.1)(self)),
        };
        let v = v.unwrap_or_else(|| {
            self.diag
                .misuse(a.now, "SDMMC", format!("read of reserved offset {off:#x}"));
            0
        });
        lane_read(v, off & 3, size)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn write(&mut self, a: &Access, (off, _size): (u32, u8), value: u32) {
        let o = off & !3;
        if (0x100..=0x1FF).contains(&o) {
            return self.write_data_fifo(a.now, value);
        }
        match WRITE_REGS.iter().find(|e| e.0 == o) {
            Some(e) => (e.1)(self, a.now, value),
            None => self.diag.misuse(
                a.now,
                "SDMMC",
                format!("write to reserved/read-only offset {off:#x}"),
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::FlatMem;

    /// A tiny card: answers CMD0 (none), CMD2 (R2), CMD17/24 data, CMD12 R1; SD-only CMD55 none.
    struct Card {
        data: Vec<u8>,
        writes: Vec<Vec<u8>>,
        rd: u32,
        /// The number of the block whose CRC is wrong, counted from 0 over reads and writes.
        bad: Option<usize>,
        /// What a bad block shows.
        shows: SdDataError,
        nac: Ps,
        blocks: usize,
        commands: Vec<(u8, Ps)>,
        lines: Option<u32>,
        /// Blocks lost on the bus: sent by the controller (true) or by the card.
        lost: Vec<bool>,
    }
    impl Card {
        fn block(&mut self) -> Result<(), SdDataError> {
            self.blocks += 1;
            match self.bad {
                Some(b) if b + 1 == self.blocks => Err(self.shows),
                _ => Ok(()),
            }
        }
    }
    impl SdCard for Card {
        fn command(&mut self, at: Ps, index: u8, arg: u32) -> SdCmdResult {
            self.commands.push((index, at));
            match index {
                0 | 55 => SdCmdResult::none(),
                2 => SdCmdResult::r136([0x11, 0x22, 0x33, 0x44]),
                12 => SdCmdResult::r48(0x900),
                17 | 18 => {
                    self.rd = arg;
                    SdCmdResult::r48(0x900)
                }
                24 | 25 => SdCmdResult::r48(0x900),
                _ => SdCmdResult::r48(0),
            }
        }
        fn read_access_ps(&self) -> Ps {
            self.nac
        }
        fn data_lines(&self) -> Option<u32> {
            self.lines
        }
        fn block_lost(&mut self, _at: Ps, data: Option<&[u8]>) {
            self.lost.push(data.is_some());
        }
        fn read_data(&mut self, _at: Ps, buf: &mut [u8]) -> Result<(), SdDataError> {
            let o = self.rd as usize;
            buf.copy_from_slice(&self.data[o..o + buf.len()]);
            self.rd += buf.len() as u32;
            self.block()
        }
        fn write_data(&mut self, _at: Ps, data: &[u8]) -> Result<Ps, SdDataError> {
            self.writes.push(data.to_vec());
            self.block().map(|()| 1_000_000)
        }
    }

    fn host() -> (Sdmmc, Card, FlatMem) {
        let d = Diag::new();
        d.set_strict(true);
        let mut h = Sdmmc::new(d);
        h.set_clock(Some(100_000_000));
        let a = Access::m4(0);
        h.write(&a, (0x004, 4), 1);
        h.write(&a, (0x008, 4), 0); // bypass: 100 MHz card clock... keep it simple
        h.write(&a, (0x010, 4), 1);
        h.write(&a, (0x02C, 4), (1 << 31) | (1 << 21));
        h.write(&a, (0x024, 4), 0xFFFF);
        h.write(&a, (0x000, 4), 1 << 4);
        let card = Card {
            data: (0..2048).map(|i| (i % 251) as u8).collect(),
            writes: vec![],
            rd: 0,
            bad: None,
            shows: SdDataError::Crc,
            nac: 0,
            blocks: 0,
            commands: vec![],
            lines: None,
            lost: vec![],
        };
        (h, card, FlatMem::new(0x2000_0000, 0x4000))
    }

    fn run(h: &mut Sdmmc, (c, m): (&mut Card, &mut FlatMem), until: Ps) {
        h.advance(until, Some(c), m);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn clock_update_no_cdone_and_response_timing() {
        let (mut h, mut c, mut m) = host();
        assert_eq!(h.card_hz(), Some(100_000_000));
        assert_eq!(
            h.read(&Access::m4(0), 0x044, 4),
            0,
            "no CDONE for clock update"
        );
        h.write(
            &Access::m4(0),
            (0x02C, 4),
            (1 << 31) | (1 << 6) | (1 << 7) | 2,
        );
        let clk = 10_000;
        run(
            &mut h,
            (&mut c, &mut m),
            (2 + 48) * clk + (2 + 136) * clk - 1,
        );
        assert_eq!(h.read(&Access::m4(0), 0x044, 4) & CDONE, 0);
        run(&mut h, (&mut c, &mut m), (2 + 48 + 2 + 136) * clk);
        assert_eq!(h.read(&Access::m4(0), 0x044, 4) & CDONE, CDONE);
        assert_eq!(h.read(&Access::m4(0), 0x030, 4), 0x11);
        assert_eq!(h.read(&Access::m4(0), 0x03C, 4), 0x44);
        assert!(h.irq());
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn sd_only_command_times_out() {
        let (mut h, mut c, mut m) = host();
        h.write(&Access::m4(0), (0x02C, 4), (1 << 31) | (1 << 6) | 55);
        run(&mut h, (&mut c, &mut m), 1 << 40);
        let r = h.read(&Access::m4(0), 0x044, 4);
        assert_eq!(r & (RTO | CDONE), RTO | CDONE);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn idmac_chained_read_with_auto_stop() {
        let (mut h, mut c, mut m) = host();
        let a = Access::m4(0);
        // Two chained descriptors of 512 bytes each at 0x2000_0000 / 0x2000_0010.
        let d0 = [
            (1u32 << 31) | (1 << 4) | (1 << 3) | 2,
            512,
            0x2000_0100,
            0x2000_0010,
        ];
        let d1 = [(1u32 << 31) | (1 << 4) | (1 << 2), 512, 0x2000_0300, 0];
        for (i, w) in d0.iter().chain(d1.iter()).enumerate() {
            m.data[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
        }
        h.write(&a, (0x000, 4), (1 << 4) | (1 << 25));
        h.write(&a, (0x080, 4), 1 << 7);
        h.write(&a, (0x088, 4), 0x2000_0000);
        h.write(&a, (0x090, 4), 0x103);
        h.write(&a, (0x018, 4), 1); // 4-bit
        h.write(&a, (0x020, 4), 1024);
        h.write(&a, (0x028, 4), 512);
        h.write(
            &a,
            (0x02C, 4),
            (1 << 31) | (1 << 6) | (1 << 9) | (1 << 12) | 18,
        );
        run(&mut h, (&mut c, &mut m), 1 << 40);
        assert_eq!(&m.data[0x100..0x500], &c.data[512..1536]);
        let r = h.read(&a, 0x044, 4);
        assert_eq!(r & (CDONE | DTO | ACD), CDONE | DTO | ACD);
        assert_eq!(h.read(&a, 0x034, 4), 0x900, "auto-stop response in RESP1");
        // OWN cleared on both, RI only from the second (the first has DIC); TCBCNT.
        assert_eq!((m.data[3] & 0x80, m.data[19] & 0x80), (0, 0));
        let ids = (h.read(&a, 0x08C, 4) & 0x103, h.read(&a, 0x05C, 4));
        assert_eq!(ids, (0x102, 1024));
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn idmac_descriptor_unavailable_then_poll_demand() {
        let (mut h, mut c, mut m) = host();
        let a = Access::m4(0);
        h.write(&a, (0x000, 4), (1 << 4) | (1 << 25));
        h.write(&a, (0x080, 4), 1 << 7);
        h.write(&a, (0x088, 4), 0x2000_0000);
        h.write(&a, (0x090, 4), 0x310);
        h.write(&a, (0x020, 4), 512);
        h.write(&a, (0x02C, 4), (1 << 31) | (1 << 6) | (1 << 9) | 17);
        run(&mut h, (&mut c, &mut m), 1 << 40);
        assert_eq!(h.read(&a, 0x08C, 4) & DU, DU);
        assert_eq!(h.read(&a, 0x044, 4) & DTO, 0);
        let d0 = [
            (1u32 << 31) | (1 << 5) | (1 << 3) | (1 << 2),
            512,
            0x2000_0200,
            0,
        ];
        for (i, w) in d0.iter().enumerate() {
            m.data[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
        }
        h.write(&Access::m4(1 << 40), (0x084, 4), 1);
        run(&mut h, (&mut c, &mut m), 1 << 41);
        assert_eq!(h.read(&a, 0x044, 4) & DTO, DTO);
        assert_eq!(&m.data[0x200..0x400], &c.data[0..512]);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn pio_write_through_fifo() {
        let (mut h, mut c, mut m) = host();
        let a = Access::m4(0);
        h.write(&a, (0x01C, 4), 64);
        h.write(&a, (0x020, 4), 64);
        h.write(
            &a,
            (0x02C, 4),
            (1 << 31) | (1 << 6) | (1 << 9) | (1 << 10) | 24,
        );
        run(&mut h, (&mut c, &mut m), 1 << 30);
        assert_eq!(h.read(&a, 0x044, 4) & TXDR, TXDR);
        for i in 0..16u32 {
            h.write(&Access::m4(1 << 30), (0x100, 4), i);
        }
        run(&mut h, (&mut c, &mut m), 1 << 41);
        assert_eq!(c.writes.len(), 1);
        assert_eq!(&c.writes[0][4..8], &1u32.to_le_bytes());
        assert_eq!(h.read(&a, 0x044, 4) & DTO, DTO);
    }

    // TRLC-LINKS: REQ-SIM-011, REQ-SIM-008
    #[test]
    fn pio_read_streams_and_stalls_on_full_fifo() {
        let (mut h, mut c, mut m) = host();
        let a = Access::m4(0);
        h.write(&a, (0x04C, 4), (7 << 16) | 8);
        h.write(&a, (0x020, 4), 512);
        h.write(&a, (0x02C, 4), (1 << 31) | (1 << 6) | (1 << 9) | 17);
        run(&mut h, (&mut c, &mut m), 1 << 40);
        // FIFO full (32 words), card clock stopped until the CPU reads.
        assert_eq!((h.read(&a, 0x048, 4) >> 17) & 0x1FFF, 32);
        assert_eq!(h.read(&a, 0x044, 4) & (RXDR | DTO), RXDR);
        let mut got = vec![];
        let mut t = 1 << 40;
        while got.len() < 512 {
            let n = (h.read(&Access::m4(t), 0x048, 4) >> 17) & 0x1FFF;
            for _ in 0..n {
                got.extend_from_slice(&h.read(&Access::m4(t), 0x100, 4).to_le_bytes());
            }
            t += 1 << 30;
            run(&mut h, (&mut c, &mut m), t);
        }
        assert_eq!(&got[..], &c.data[0..512]);
        assert_eq!(h.read(&a, 0x044, 4) & DTO, DTO);
    }

    /// A write of `blocks` blocks of 64 bytes with CMD25, all words given; the time it ended.
    fn pio_write(h: &mut Sdmmc, (c, m): (&mut Card, &mut FlatMem), blocks: u32) -> Ps {
        let a = Access::m4(0);
        h.write(&a, (0x01C, 4), 64);
        h.write(&a, (0x020, 4), 64 * blocks);
        let bits = (1 << 31) | (1 << 6) | (1 << 9) | (1 << 10);
        h.write(&a, (0x02C, 4), bits | 25);
        let mut t = 1 << 30;
        for _ in 0..blocks {
            run(h, (&mut *c, &mut *m), t);
            for i in 0..16u32 {
                h.write(&Access::m4(t), (0x100, 4), i);
            }
            t += 1 << 36;
        }
        run(h, (c, m), t);
        t
    }

    /// UM10503 p. 568: after a negative CRC status the controller sends the rest all the same, and
    /// the data transfer is over only then.
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-118
    #[test]
    fn a_refused_block_does_not_end_the_write() {
        let (mut h, mut c, mut m) = host();
        c.bad = Some(1);
        pio_write(&mut h, (&mut c, &mut m), 4);
        assert_eq!(c.writes.len(), 2, "the card ignores what follows");
        let st = h.read(&Access::m4(0), 0x044, 4);
        assert_eq!(st & (DTO | DCRC), DTO | DCRC);
        assert_eq!(h.read(&Access::m4(0), 0x05C, 4), 4 * 64, "TCBCNT");
    }

    /// UM10503 Table 359: a block that does not come is a data time-out after TMOUT[31:8] cycles of
    /// the card clock without a start bit, counted from the command's answer or the block before;
    /// so is one that comes later than that.
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    #[test]
    fn a_missing_block_times_out_after_tmout() {
        const CLK: Ps = 10_000;
        const WAIT: Ps = 5_000 * CLK;
        const STEP: Ps = 100 * CLK;
        // the command with its answer, a block of 512 bytes on one line
        let (cmd, block) = ((2 + 48 + 2 + 48) * CLK, (1 + 4096 + 16 + 1) * CLK);
        let after = |t: Ps, slack: Ps| Some(t..=t + slack);
        for (bad, nac, at) in [
            (Some(0), 0, after(cmd + WAIT, STEP)),
            // the first block goes through the FIFO before the second begins
            (Some(1), 0, after(cmd + block + WAIT, block + STEP)),
            (None, WAIT + 1, after(cmd + WAIT, STEP)),
            (None, WAIT, None),
        ] {
            let (mut h, mut c, mut m) = host();
            (c.bad, c.shows, c.nac) = (bad, SdDataError::Timeout, nac);
            let a = Access::m4(0);
            h.write(&a, (0x014, 4), 5_000 << 8 | 0x40);
            h.write(&a, (0x020, 4), 1024);
            h.write(&a, (0x02C, 4), (1 << 31) | (1 << 6) | (1 << 9) | 18);
            let mut st = |t: Ps, h: &mut Sdmmc| {
                run(h, (&mut c, &mut m), t);
                // empty the FIFO, so that the second block can come
                while h.read(&Access::m4(t), 0x048, 4) >> 17 & 0x1FFF != 0 {
                    h.read(&Access::m4(t), 0x100, 4);
                }
                h.read(&Access::m4(t), 0x044, 4) & DRTO
            };
            let first = (1..2_000).map(|n| n * STEP).find(|t| st(*t, &mut h) != 0);
            let fits = match (&at, first) {
                (Some(r), Some(t)) => r.contains(&t),
                (at, t) => at.is_none() && t.is_none(),
            };
            assert!(fits, "{bad:?} {nac}: {first:?}, not {at:?}");
        }
    }

    /// A single read over the IDMAC whose block does not come (UM10503 Tables 359, 371, 373 and 383,
    /// §21.7.4.5): what every status register shows. The host does not starve the controller, so HTO
    /// is not among it. The summary bit of IDSTS and the IDMAC's interrupt need IDINTEN.
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    #[test]
    fn what_the_registers_show_after_a_read_time_out() {
        for (idinten, idsts) in [(0, CES), (1 << 5, CES | 1 << 9), (1 << 9, CES)] {
            let (mut h, mut c, mut m) = host();
            (c.bad, c.shows) = (Some(0), SdDataError::Timeout);
            let desc = [1 << 31 | 1 << 4 | 1 << 3 | 1 << 2, 512, 0x2000_1000, 0];
            for (n, w) in (0..).zip(desc) {
                m.write_u32(0x2000_0000 + 4 * n, w).unwrap();
            }
            let a = Access::m4(0);
            h.write(&a, (0x024, 4), 0);
            h.write(&a, (0x000, 4), 1 << 25 | 1 << 4);
            h.write(&a, (0x080, 4), 1 << 7);
            h.write(&a, (0x088, 4), 0x2000_0000);
            h.write(&a, (0x090, 4), idinten);
            h.write(&a, (0x014, 4), 5_000 << 8 | 0x40);
            h.write(&a, (0x020, 4), 512);
            h.write(&a, (0x02C, 4), 1 << 31 | 1 << 13 | 1 << 9 | 1 << 6 | 17);
            let mut at = |t: Ps| {
                run(&mut h, (&mut c, &mut m), t);
                let mut r = |off| h.read(&Access::m4(t), off, 4);
                // RINTSTS, IDSTS, STATUS (FIFO count, data FSM), TCBCNT, TBBCNT
                let s = r(0x048);
                (
                    (r(0x044), r(0x08C)),
                    (s >> 17, s >> 10 & 1),
                    (r(0x05C), r(0x060)),
                )
            };
            assert_eq!(at(49_000_000), ((CDONE, 0), (0, 1), (0, 0)));
            assert_eq!(
                at(52_000_000),
                ((CDONE | DTO | DRTO, idsts), (0, 0), (0, 0))
            );
            assert!(!h.irq(), "neither summary with its cause is enabled");
            h.write(&a, (0x090, 4), 1 << 9 | 1 << 5);
            assert!(h.irq(), "the IDMAC's own interrupt");
            // the descriptor stays with the IDMAC
            assert_eq!(m.read_u32(0x2000_0000).unwrap() >> 31, 1);
        }
    }

    /// The CRC of a block follows its data: no error shows while words are still to be read.
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-118
    #[test]
    fn a_bad_crc_shows_after_the_last_word() {
        let (mut h, mut c, mut m) = host();
        c.bad = Some(0);
        let a = Access::m4(0);
        h.write(&a, (0x04C, 4), (7 << 16) | 8);
        h.write(&a, (0x020, 4), 512);
        h.write(&a, (0x02C, 4), (1 << 31) | (1 << 6) | (1 << 9) | 17);
        run(&mut h, (&mut c, &mut m), 1 << 40);
        assert_eq!(h.read(&a, 0x044, 4) & (RXDR | DCRC | DTO), RXDR);
        let mut t = 1 << 40;
        for _ in 0..128 {
            h.read(&Access::m4(t), 0x100, 4);
            t += 1 << 30;
            run(&mut h, (&mut c, &mut m), t);
        }
        assert_eq!(h.read(&a, 0x044, 4) & (DCRC | DTO), DCRC | DTO);
    }

    /// PWREN (UM10503 Table 355) is the switch of the card's power: without it no command is
    /// answered. Data on another number of lines than the card's fails in both directions.
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    #[test]
    fn the_card_needs_power_and_the_same_width() {
        let start = (1 << 31) | (1 << 6);
        let a = Access::m4(0);
        for (pwren, seen) in [(0, RTO), (1, 0)] {
            let (mut h, mut c, mut m) = host();
            h.diag.set_strict(false);
            h.write(&a, (0x004, 4), pwren);
            h.write(&a, (0x02C, 4), start | 13);
            run(&mut h, (&mut c, &mut m), 1 << 40);
            assert_eq!(h.read(&a, 0x044, 4) & RTO, seen);
            assert_eq!(c.commands.len(), pwren as usize);
        }
        for (lines, ctype) in [(1, 0), (4, 1), (8, 1 << 16)] {
            for card in [1, 4, 8] {
                let (mut h, mut c, mut m) = host();
                h.diag.set_strict(false);
                c.lines = Some(card);
                h.write(&a, (0x018, 4), ctype);
                h.write(&a, (0x020, 4), 64);
                h.write(&a, (0x01C, 4), 64);
                h.write(&a, (0x02C, 4), start | (1 << 9) | 17);
                run(&mut h, (&mut c, &mut m), 1 << 40);
                let word = h.read(&a, 0x100, 4).to_le_bytes();
                for _ in 1..16 {
                    h.read(&a, 0x100, 4);
                }
                run(&mut h, (&mut c, &mut m), 1 << 41);
                let bad = h.read(&a, 0x044, 4) & DCRC != 0;
                assert_eq!((bad, word == c.data[..4]), (card != lines, card == lines));
                h.write(&a, (0x044, 4), u32::MAX);
                pio_write(&mut h, (&mut c, &mut m), 2);
                let bad = h.read(&a, 0x044, 4) & DCRC != 0;
                let stored = if card == lines { 2 } else { 0 };
                assert_eq!((bad, c.writes.len()), (card != lines, stored));
                let lost: &[bool] = if bad { &[false, true] } else { &[] };
                assert_eq!(c.lost, lost);
            }
        }
    }

    /// Table 365 bit 13: the command waits for the data; without the bit it goes out at once, as a
    /// stop must.
    // TRLC-LINKS: REQ-SIM-011
    #[test]
    fn a_command_can_wait_for_the_data() {
        for (wait, sent) in [(1 << 13, false), (0, true)] {
            let (mut h, mut c, mut m) = host();
            let a = Access::m4(0);
            h.write(&a, (0x01C, 4), 64);
            h.write(&a, (0x020, 4), 64);
            let bits = (1 << 31) | (1 << 6) | (1 << 9) | (1 << 10);
            h.write(&a, (0x02C, 4), bits | 25);
            run(&mut h, (&mut c, &mut m), 1 << 30);
            h.write(
                &Access::m4(1 << 30),
                (0x02C, 4),
                (1 << 31) | (1 << 6) | wait | 12,
            );
            run(&mut h, (&mut c, &mut m), 1 << 40);
            let is_stopped = |c: &Card| c.commands.iter().any(|(i, _)| *i == 12);
            assert_eq!(is_stopped(&c), sent, "{wait:#x}");
            for i in 0..16u32 {
                h.write(&Access::m4(1 << 40), (0x100, 4), i);
            }
            run(&mut h, (&mut c, &mut m), 1 << 41);
            assert!(is_stopped(&c));
        }
    }
}
