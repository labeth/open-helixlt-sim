// ENGMODEL-OWNER-UNIT: FU-BOARD
//! HX Stomp Stage (a) host stand-in (`StompHostStandIn`), SPI slave boot pacing (ADSP-214xx
//! loader manual), and Stage (b)/(c) host boot modes (`StompHostBoot`, `docs/stomp-sim.md`).

use crate::assemble::sp_for;
use crate::core::{ArmCore, Armv7mCore};
use crate::cosim::{Chip, Io, Port, PortKind, Request, Response, Signal, SignalIn};
use crate::host::HostChip;
use crate::image::{LoadImage, Segment};
use crate::stomp::StompOptions;
use sim_core::signal::SpiMode;
use sim_core::{Ps, PS_PER_S, PS_PER_US};
use std::collections::VecDeque;

/// One paced frame in an SPI slave boot sequence: 16-bit MOSI frame plus any pause after it
/// (ADSP-214xx loader manual: boot-kernel PLL/DDR2 setup, block header decode, or zero-fill).
#[derive(Clone, Copy, Debug)]
pub(crate) struct PacedFrame {
    mosi: u16,
    pause_after_ps: Ps,
}

// TRLC-LINKS: REQ-SIM-120
fn push_boot_word(w: u32, out: &mut Vec<PacedFrame>) {
    out.push(PacedFrame {
        mosi: (w as u16).reverse_bits(),
        pause_after_ps: 0,
    });
    out.push(PacedFrame {
        mosi: ((w >> 16) as u16).reverse_bits(),
        pause_after_ps: 0,
    });
}

// TRLC-LINKS: REQ-SIM-120
fn set_last_pause(out: &mut [PacedFrame], pause: Ps) {
    if let Some(last) = out.last_mut() {
        last.pause_after_ps = pause;
    }
}

// TRLC-LINKS: REQ-SIM-120
fn ldr_payload_words(tag: u32, count: usize) -> Option<usize> {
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

struct LdrBlockHdr {
    tag: u32,
    count: usize,
    addr: u32,
}

// TRLC-LINKS: REQ-SIM-120
fn push_ldr_block(s: &[u32], i: usize, out: &mut Vec<PacedFrame>) -> Result<(usize, bool), String> {
    if i + 3 > s.len() {
        return Err("boot stream truncated in block header".into());
    }
    let hdr = LdrBlockHdr {
        tag: s[i] & 0xFF,
        count: s[i + 1] as usize,
        addr: s[i + 2],
    };
    for &w in &s[i..i + 3] {
        push_boot_word(w, out);
    }
    let n = ldr_payload_words(hdr.tag, hdr.count)
        .ok_or_else(|| format!("invalid boot block tag {:#x} at stream word {i}", hdr.tag))?;
    if i + 3 + n > s.len() {
        return Err(format!("boot stream truncated in block at word {i}"));
    }
    push_ldr_payload(&s[i + 3..i + 3 + n], &hdr, out);
    Ok((i + 3 + n, hdr.tag == 0))
}

// TRLC-LINKS: REQ-SIM-120
fn zero_fill_pause(addr: u32, count: usize) -> Ps {
    let per_word_ns: u64 = if addr >= 0x20_0000 { 120 } else { 20 };
    ((count as u64).saturating_mul(per_word_ns) * 1_000).max(30 * PS_PER_US)
}

// TRLC-LINKS: REQ-SIM-120
fn push_ldr_payload(words: &[u32], hdr: &LdrBlockHdr, out: &mut Vec<PacedFrame>) {
    if words.is_empty() {
        set_last_pause(out, zero_fill_pause(hdr.addr, hdr.count));
        return;
    }
    set_last_pause(out, 15 * PS_PER_US);
    for &w in words {
        let word = if hdr.tag == 0x3 { w.rotate_left(16) } else { w };
        push_boot_word(word, out);
    }
    set_last_pause(out, if hdr.tag == 0 { 500 } else { 20 } * PS_PER_US);
}

// TRLC-LINKS: REQ-SIM-120
/// Convert an Entry 2 LDR stream (`Record::image`, big-endian 32-bit words) into paced 16-bit
/// SPI slave boot frames so the SHARC boot kernel never misses frames during setup or zero-fill.
pub(crate) fn paced_boot_frames(
    record: &[u8],
    kernel_pause_ps: Ps,
) -> Result<Vec<PacedFrame>, String> {
    let s: Vec<u32> = record
        .chunks_exact(4)
        .map(|w| u32::from_be_bytes(w.try_into().unwrap()))
        .collect();
    if s.len() < 0x180 {
        return Err("boot stream truncated in kernel".into());
    }
    let mut out = Vec::with_capacity(s.len() * 2);
    for &w in &s[..0x180] {
        push_boot_word(w, &mut out);
    }
    set_last_pause(&mut out, kernel_pause_ps);
    let mut i = 0x180usize;
    loop {
        let (next, done) = push_ldr_block(&s, i, &mut out)?;
        if done {
            return Ok(out);
        }
        i = next;
    }
}

/// Stand-in for the LPC4350 host MCU in Stage (a) (DSP-only simulation).
///
/// Drives DSP `RESET` and `SPIDS`, streams an optional Entry 2 LDR boot stream over `SPI`,
/// records `READY` transitions, and optionally exchanges 256-word framed SPI messages
/// (`0xFACEF00D` .. `0xD00FECAF`, protocol framing documented in `hxtra/docs/research/m4/dsp-link.md`,
/// not verified on a unit by this project).
#[derive(Clone, Debug)]
pub struct StompHostStandIn {
    now: Ps,
    boot_frames: Vec<PacedFrame>,
    boot_idx: usize,
    spi_hz: u64,
    frame_ps: Ps,
    reset_released: bool,
    cs_low: bool,
    pub boot_done_at: Option<Ps>,
    pub ready_level: Option<bool>,
    pub ready_low_at: Option<Ps>,
    pub ready_transitions: Vec<(Ps, Option<bool>)>,
    /// Post-boot periodic 256-word framed SPI poll.
    pub spi_poll: bool,
    pub spi_poll_period_ps: Ps,
    next_action: Option<Ps>,
    /// Queued 256-word (little-endian 32-bit) frames to send over SPI after boot.
    pub tx_queue: VecDeque<[u32; 256]>,
    active_xfer: Option<(Vec<u16>, usize, Vec<u16>)>,
    /// Completed post-boot MISO frames received from the DSP (256 u32 words each).
    pub rx_frames: Vec<(Ps, Vec<u32>)>,
    pub spi_frames_sent: u64,
}

const H_SPI: Port = Port::new(PortKind::Spi, 0);
const H_CS: Port = Port::pin(0);
const H_RESET: Port = Port::pin(1);
const H_READY: Port = Port::pin(2);

const RESET_RELEASE_PS: Ps = 10 * PS_PER_US;
const BOOT_START_PS: Ps = 50 * PS_PER_US;

impl StompHostStandIn {
    // TRLC-LINKS: REQ-SIM-120
    pub(crate) fn new(frames: Vec<PacedFrame>, opts: &StompOptions) -> Self {
        let spi_hz = opts.boot_spi_hz.max(100_000);
        let frame_ps = (16 * PS_PER_S / spi_hz) + opts.boot_frame_gap_ns * 1_000;
        StompHostStandIn {
            now: 0,
            boot_frames: frames,
            boot_idx: 0,
            spi_hz,
            frame_ps,
            reset_released: false,
            cs_low: false,
            boot_done_at: None,
            ready_level: None,
            ready_low_at: None,
            ready_transitions: Vec::new(),
            spi_poll: opts.spi_poll,
            spi_poll_period_ps: opts.spi_poll_period_us.max(100) * PS_PER_US,
            next_action: Some(0),
            tx_queue: VecDeque::new(),
            active_xfer: None,
            rx_frames: Vec::new(),
            spi_frames_sent: 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-120
    /// Build an empty 256-word host->DSP control frame (`0xFACEF00D` .. `0xD00FECAF`).
    pub fn empty_control_frame() -> [u32; 256] {
        let mut f = [0u32; 256];
        f[0] = 0xFACE_F00D;
        f[255] = 0xD00F_ECAF;
        f
    }

    // TRLC-LINKS: REQ-SIM-120
    /// Queue a 256-word control frame to send after boot.
    pub fn queue_control_frame(&mut self, frame: [u32; 256]) {
        self.tx_queue.push_back(frame);
    }

    // TRLC-LINKS: REQ-SIM-120
    fn spi_mode(&self) -> SpiMode {
        SpiMode {
            cpol: true,
            cpha: true,
            lsb_first: false,
            hz: self.spi_hz,
        }
    }

    // TRLC-LINKS: REQ-SIM-120
    fn next_poll_at(&self, t: Ps) -> Option<Ps> {
        (self.spi_poll || !self.tx_queue.is_empty()).then_some(t + self.spi_poll_period_ps)
    }

    // TRLC-LINKS: REQ-SIM-120
    fn step_reset(&mut self, t: Ps, io: &mut Io<'_>) {
        if t == 0 {
            io.drive(H_RESET, 0, Some(false));
            io.drive(H_CS, 0, Some(true));
            self.next_action = Some(RESET_RELEASE_PS);
            return;
        }
        self.reset_released = true;
        io.drive(H_RESET, t, Some(true));
        if self.boot_frames.is_empty() {
            self.boot_done_at = Some(t);
            self.next_action = self.next_poll_at(t);
        } else {
            self.next_action = Some(BOOT_START_PS);
        }
    }

    // TRLC-LINKS: REQ-SIM-120
    fn step_boot(&mut self, t: Ps, io: &mut Io<'_>) {
        if !self.cs_low {
            self.cs_low = true;
            io.drive(H_CS, t, Some(false));
            self.next_action = Some(t + self.frame_ps);
            return;
        }
        if let Some(&pf) = self.boot_frames.get(self.boot_idx) {
            let req = Request::SpiExchange {
                mosi: pf.mosi as u32,
                bits: 16,
                mode: self.spi_mode(),
            };
            let _ = io.call(H_SPI, t, &req);
            self.boot_idx += 1;
            self.spi_frames_sent += 1;
            self.next_action = Some(t + self.frame_ps + pf.pause_after_ps);
            return;
        }
        self.cs_low = false;
        io.drive(H_CS, t, Some(true));
        self.boot_done_at = Some(t);
        self.next_action = self.next_poll_at(t);
    }

    // TRLC-LINKS: REQ-SIM-120
    fn start_post_boot_frame(&mut self, at: Ps, io: &mut Io<'_>) {
        let words = self
            .tx_queue
            .pop_front()
            .unwrap_or_else(Self::empty_control_frame);
        let mut halves = Vec::with_capacity(512);
        for w in words {
            halves.push((w >> 16) as u16);
            halves.push((w & 0xFFFF) as u16);
        }
        self.cs_low = true;
        io.drive(H_CS, at, Some(false));
        self.active_xfer = Some((halves, 0, Vec::with_capacity(512)));
    }

    // TRLC-LINKS: REQ-SIM-120
    fn finish_post_boot_frame(&mut self, t: Ps, io: &mut Io<'_>, rx: Vec<u16>) {
        self.cs_low = false;
        io.drive(H_CS, t, Some(true));
        let words: Vec<u32> = rx
            .chunks_exact(2)
            .map(|c| ((c[0] as u32) << 16) | (c[1] as u32))
            .collect();
        if self.rx_frames.len() < 4096 {
            self.rx_frames.push((t, words));
        }
        self.next_action = self.next_poll_at(t);
    }

    // TRLC-LINKS: REQ-SIM-120
    fn send_post_boot_word(&mut self, t: Ps, mosi: u16, io: &mut Io<'_>) {
        let req = Request::SpiExchange {
            mosi: mosi as u32,
            bits: 16,
            mode: self.spi_mode(),
        };
        let miso = match io.call(H_SPI, t, &req) {
            Response::Word(w) => w as u16,
            _ => 0xFFFF,
        };
        let (_, idx, rx) = self.active_xfer.as_mut().unwrap();
        rx.push(miso);
        *idx += 1;
        self.spi_frames_sent += 1;
        self.next_action = Some(t + self.frame_ps);
    }

    // TRLC-LINKS: REQ-SIM-120
    fn step_post_boot(&mut self, t: Ps, io: &mut Io<'_>) {
        if self.active_xfer.is_none() {
            let active = self.spi_poll || !self.tx_queue.is_empty();
            if active {
                self.start_post_boot_frame(t, io);
            }
            self.next_action = active.then_some(t + self.frame_ps);
            return;
        }
        let next_mosi = self
            .active_xfer
            .as_ref()
            .and_then(|(halves, idx, _)| halves.get(*idx).copied());
        match next_mosi {
            Some(mosi) => self.send_post_boot_word(t, mosi, io),
            None => {
                let (_, _, rx) = self.active_xfer.take().unwrap();
                self.finish_post_boot_frame(t, io, rx);
            }
        }
    }
}

impl Chip for StompHostStandIn {
    // TRLC-LINKS: REQ-SIM-120
    fn name(&self) -> &str {
        "stomp-host-standin"
    }

    // TRLC-LINKS: REQ-SIM-120
    fn now(&self) -> Ps {
        self.now
    }

    // TRLC-LINKS: REQ-SIM-120
    fn run(&mut self, until: Ps, io: &mut Io<'_>) {
        while let Some(t) = self.next_action {
            if t > until {
                break;
            }
            self.now = t;
            if !self.reset_released {
                self.step_reset(t, io);
            } else if self.boot_done_at.is_none() {
                self.step_boot(t, io);
            } else {
                self.step_post_boot(t, io);
            }
        }
        self.now = until;
    }

    // TRLC-LINKS: REQ-SIM-120
    fn next_event(&self) -> Option<Ps> {
        self.next_action
    }

    // TRLC-LINKS: REQ-SIM-120
    fn input(&mut self, SignalIn { at, port, sig }: SignalIn<'_>, _io: &mut Io<'_>) {
        if port != H_READY {
            return;
        }
        let lvl = match sig {
            Signal::Level(l) => *l,
            Signal::Weak(v) => Some(*v),
            _ => return,
        };
        if self.ready_level != lvl {
            self.ready_level = lvl;
            self.ready_transitions.push((at, lvl));
            if lvl == Some(false) && self.ready_low_at.is_none() {
                self.ready_low_at = Some(at);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-120
    fn port_by_name(&self, name: &str) -> Option<Port> {
        match name {
            "SSP0" => Some(H_SPI),
            "P9_0" => Some(H_CS),
            "PE_1" => Some(H_RESET),
            "PE_0" => Some(H_READY),
            _ => None,
        }
    }

    crate::impl_chip_any!();
}

/// How the real LPC4350 host starts on a Stage (b)/(c) HX Stomp board (`docs/stomp-sim.md`).
pub enum StompHostBoot {
    /// Resident loader HLE: sets clocks to 204 MHz, loads `img` into SRAM/SDRAM, optionally
    /// writes the HX Stomp bootloader parameter block (`hxtra/src/ramboot/ramboot.c`), sets `r0`,
    /// and starts M4.
    Resident {
        img: LoadImage,
        param_block: Option<u32>,
        r0: Option<u32>,
        mask_irqs: bool,
    },
    /// Full `hxtra` RAM-run plan (Stage c): loads every `(addr, bytes)` region into SDRAM and
    /// executes the `RB_DESC` staged copies and jump handoff, leaving the stock eMMC untouched.
    RamPlan {
        regions: Vec<(u32, Vec<u8>)>,
        desc_addr: u32,
    },
    /// Boot through the LPC4350 boot ROM HLE from a SPIFI NOR flash image (UM10503 ch. 5).
    Spifi { flash: Vec<u8> },
}

impl std::fmt::Debug for StompHostBoot {
    // TRLC-LINKS: REQ-SIM-120
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            StompHostBoot::Resident {
                param_block, r0, ..
            } => f
                .debug_struct("Resident")
                .field("param_block", param_block)
                .field("r0", r0)
                .finish(),
            StompHostBoot::RamPlan { regions, desc_addr } => f
                .debug_struct("RamPlan")
                .field("regions", &regions.len())
                .field("desc_addr", desc_addr)
                .finish(),
            StompHostBoot::Spifi { flash } => f
                .debug_struct("Spifi")
                .field("flash_bytes", &flash.len())
                .finish(),
        }
    }
}

// TRLC-LINKS: REQ-SIM-120
fn write_param_block(h: &mut HostChip<Armv7mCore>, param: u32) {
    if param != 0 {
        let next = param.wrapping_add(16);
        h.mem.write_bytes(param + 4, &next.to_le_bytes());
        h.mem.write_bytes(param + 16, &0u32.to_le_bytes());
    }
}

// TRLC-LINKS: REQ-SIM-120
fn parse_ram_desc(
    regions: &[(u32, Vec<u8>)],
    desc_addr: u32,
) -> Result<(Vec<u8>, u32, usize, u32), String> {
    let desc = regions
        .iter()
        .find(|(a, _)| *a == desc_addr)
        .map(|(_, d)| d.clone())
        .ok_or_else(|| format!("RamPlan missing boot descriptor at {desc_addr:#x}"))?;
    if desc.len() < 16 {
        return Err("RamPlan boot descriptor truncated".into());
    }
    let rd = |o: usize| u32::from_le_bytes(desc[o..o + 4].try_into().unwrap());
    let magic = rd(0);
    if magic != 0x4742_5852 {
        return Err(format!("RamPlan bad descriptor magic {magic:#x}"));
    }
    let (entry, ncopies, param) = (rd(4), rd(8) as usize, rd(12));
    if desc.len() < 16 + ncopies * 12 {
        return Err("RamPlan boot descriptor copy table truncated".into());
    }
    Ok((desc, entry, ncopies, param))
}

// TRLC-LINKS: REQ-SIM-120
fn run_staged_copies(
    h: &mut HostChip<Armv7mCore>,
    desc: &[u8],
    ncopies: usize,
) -> Result<(), String> {
    let rd = |o: usize| u32::from_le_bytes(desc[o..o + 4].try_into().unwrap());
    for i in 0..ncopies {
        let (dst, src, len) = (
            rd(16 + i * 12),
            rd(16 + i * 12 + 4),
            rd(16 + i * 12 + 8) as usize,
        );
        let mut buf = vec![0u8; len];
        if !h.mem.read_bytes(src, &mut buf) {
            return Err(format!("RamPlan staged read {src:#x}+{len:#x} failed"));
        }
        if !h.mem.write_bytes(dst, &buf) {
            return Err(format!("RamPlan staged write {dst:#x}+{len:#x} failed"));
        }
        h.m4.invalidate_code(dst, len as u32);
        h.m0.invalidate_code(dst, len as u32);
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-120
fn load_ram_plan(
    h: &mut HostChip<Armv7mCore>,
    regions: Vec<(u32, Vec<u8>)>,
    desc_addr: u32,
) -> Result<(), String> {
    let (desc, entry, ncopies, param) = parse_ram_desc(&regions, desc_addr)?;
    let dummy = LoadImage {
        segments: regions
            .into_iter()
            .map(|(addr, data)| Segment { addr, data })
            .collect(),
        entry,
        sp: None,
    };
    let sp = sp_for(&dummy);
    h.load_resident(&dummy, sp)?;
    run_staged_copies(h, &desc, ncopies)?;
    write_param_block(h, param);
    h.m4.start(entry | 1, sp);
    h.m4.set_reg(0, 3);
    h.m4.mask_interrupts();
    Ok(())
}

// TRLC-LINKS: REQ-SIM-120
pub(crate) fn apply_host_boot(
    h: &mut HostChip<Armv7mCore>,
    boot: StompHostBoot,
    stand_ins: &mut Vec<&'static str>,
) -> Result<(), String> {
    match boot {
        StompHostBoot::Resident {
            img,
            param_block,
            r0,
            mask_irqs,
        } => {
            stand_ins.push(
                "Resident loader HLE (replaces Stage 1 SPIFI bootloader; matches ramboot.c clock/param handoff)",
            );
            let sp = img.sp.unwrap_or_else(|| sp_for(&img));
            h.load_resident(&img, sp)?;
            if let Some(p) = param_block {
                write_param_block(h, p);
            }
            if let Some(v) = r0 {
                h.m4.set_reg(0, v);
            }
            if mask_irqs {
                h.m4.mask_interrupts();
            }
        }
        StompHostBoot::RamPlan { regions, desc_addr } => {
            stand_ins.push(
                "RamPlan loader HLE (replaces USB DFU transfer of ramboot.c; runs compiled ramboot_hook.c overlay in SDRAM against stock eMMC)",
            );
            load_ram_plan(h, regions, desc_addr)?;
        }
        StompHostBoot::Spifi { flash } => {
            let mut nor = devices::spi_nor::SpiNor::new(devices::spi_nor::SpiNorConfig::default());
            nor.store().write(0, &flash);
            h.spifi = Some(nor);
            h.rom_boot_pending = true;
        }
    }
    Ok(())
}
