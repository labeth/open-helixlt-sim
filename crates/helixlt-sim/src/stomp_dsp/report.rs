// ENGMODEL-OWNER-UNIT: FU-CLI
//! Summary, memory peek, and verbose register reporting for `helixlt-sim stomp-dsp`.

use super::{parse_u32_auto, StompDspArgs};
use board::stomp::StompBoard;
use sharc::elf::DebugInfo;
use sim_core::PS_PER_MS;

const VERBOSE_REGS: &[&str] = &[
    "SPCTL0",
    "SPCTL1",
    "SPCTL2",
    "SPCTL4",
    "SPCTL5",
    "SPCTL6",
    "SRU_CLK0",
    "SRU_CLK4",
    "SRU_CLK5",
    "SRU_FS0",
    "SRU_FS4",
    "SRU_DAT0",
    "SRU_DAT1",
    "SRU_PIN0",
    "SRU_PIN1",
    "SRU_PIN2",
    "SRU_PIN3",
    "SRU_PIN4",
    "SRU_PBEN0",
    "SRU_PBEN1",
    "SRU_PBEN2",
    "SRU_PBEN3",
    "PCG_CTLA0",
    "PCG_CTLA1",
    "PCG_CTLB0",
    "PCG_CTLB1",
    "PCG_CTLC0",
    "PCG_CTLC1",
    "PCG_CTLD0",
    "PCG_CTLD1",
    "SPICTL",
    "SPIDMAC",
    "SPISTAT",
];

// TRLC-LINKS: REQ-SIM-121
fn format_dm_words(sb: &StompBoard, base: u32, cnt: u32) -> String {
    let vals: Vec<String> = (0..cnt)
        .map(|k| match sb.dsp().sharc.read_dm32(base + k) {
            Some(v) => format!("{v:#010x}"),
            None => "unmapped".into(),
        })
        .collect();
    vals.join(", ")
}

// TRLC-LINKS: REQ-SIM-121
fn print_peek_dm(sb: &StompBoard, peek_dm: &[String]) -> Result<(), String> {
    for spec in peek_dm {
        let (addr_s, cnt_s) = spec.split_once('+').unwrap_or((spec, "1"));
        let (addr, cnt) = (parse_u32_auto(addr_s)?, parse_u32_auto(cnt_s)?);
        eprintln!(
            "stomp-dsp: DM[{addr:#x}+{cnt}] = [{}]",
            format_dm_words(sb, addr, cnt)
        );
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
fn print_peek_sym(
    sb: &StompBoard,
    peek_sym: &[String],
    elf_info: Option<&DebugInfo>,
) -> Result<(), String> {
    for spec in peek_sym {
        let (sym, cnt_s) = spec.split_once('+').unwrap_or((spec, "1"));
        let cnt = parse_u32_auto(cnt_s)?;
        let base = elf_info
            .and_then(|i| i.lookup_symbol(sym))
            .ok_or_else(|| format!("symbol '{sym}' not found in --elf"))?;
        eprintln!(
            "stomp-dsp: {sym}[{base:#x}+{cnt}] = [{}]",
            format_dm_words(sb, base, cnt)
        );
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
fn print_dai_activity(sb: &StompBoard) {
    let dsp = sb.dsp();
    if dsp.dai_use.is_empty() {
        eprintln!("stomp-dsp: DAI pin activity: none");
        return;
    }
    eprintln!("stomp-dsp: DAI pin activity:");
    for (pin, u) in &dsp.dai_use {
        let peak = sb
            .dai_output_pcm(*pin)
            .map(|p| p.samples.iter().map(|x| x.abs()).fold(0.0f32, f32::max))
            .unwrap_or(0.0);
        eprintln!(
            "  DAI{pin:02}: tx={} rx={} slots={} bits={} tx_peak={peak:.6}",
            u.tx_frames, u.rx_frames, u.slots, u.slot_bits
        );
    }
}

// TRLC-LINKS: REQ-SIM-121
fn print_halt_regs(sb: &StompBoard) {
    let dsp = sb.dsp();
    let c = &dsp.sharc.core;
    let i6 = c.dag.i[6];
    let stk: Vec<String> = (-2i32..=2)
        .map(|d| {
            format!(
                "{:#x}",
                dsp.sharc.read_dm32(i6.wrapping_add(d as u32)).unwrap_or(0)
            )
        })
        .collect();
    eprintln!(
        "stomp-dsp: halt regs: I6={:#x} I7={:#x} I12={:#x} M7={:#x} M14={:#x} DM[I6-2..+2]={:?}",
        c.dag.i[6], c.dag.i[7], c.dag.i[12], c.dag.m[7], c.dag.m[14], stk
    );
}

// TRLC-LINKS: REQ-SIM-121
fn print_first_miso(sb: &StompBoard) {
    let Some((t, words)) = sb.host_standin().and_then(|h| h.rx_frames.first()) else {
        return;
    };
    let preview: Vec<String> = words.iter().take(8).map(|w| format!("{w:#010x}")).collect();
    eprintln!(
        "stomp-dsp: first post-boot MISO frame at {:.3} ms: [{} ... {:#010x}]",
        *t as f64 / PS_PER_MS as f64,
        preview.join(", "),
        words.last().copied().unwrap_or(0)
    );
}

// TRLC-LINKS: REQ-SIM-121
fn print_verbose_regs(sb: &StompBoard) {
    eprintln!("stomp-dsp: ADSP-21469 peripheral registers:");
    let per = &sb.dsp().per;
    for name in VERBOSE_REGS {
        if let Some(addr) = per.reg_addr(name) {
            eprintln!(
                "  {name:10} ({addr:#06x}) = {:#010x}",
                per.peek(addr).unwrap_or(0)
            );
        }
    }
}

// TRLC-LINKS: REQ-SIM-121
fn print_dsp_log(sb: &mut StompBoard) {
    let log = sb.dsp_mut().take_log();
    if log.is_empty() {
        return;
    }
    eprintln!(
        "stomp-dsp: DSP diagnostics ({} lines, first 25):",
        log.len()
    );
    for line in log.iter().take(25) {
        eprintln!("  {line}");
    }
}

// TRLC-LINKS: REQ-SIM-121
fn print_verbose(sb: &mut StompBoard, rx_frames_count: usize) {
    let dsp = sb.dsp();
    eprintln!("stomp-dsp: clock report: {}", dsp.per.clock_report());
    eprintln!("stomp-dsp: TWI writes: {:?}", dsp.twi.i2c_writes());
    eprintln!(
        "stomp-dsp: outputs ({} total, first 20): {:?}",
        dsp.outputs.len(),
        &dsp.outputs[..dsp.outputs.len().min(20)]
    );
    eprintln!(
        "stomp-dsp: SPI post-boot RX frames: {} (total SPI frames: {})",
        rx_frames_count, dsp.spi_frames
    );
    print_first_miso(sb);
    print_verbose_regs(sb);
    print_dsp_log(sb);
}

// TRLC-LINKS: REQ-SIM-121
pub(super) fn print_summary(
    sb: &mut StompBoard,
    a: &StompDspArgs,
    ctx: (Option<&DebugInfo>, std::time::Instant),
) -> Result<(), String> {
    let (elf_info, t0) = ctx;
    print_peek_dm(sb, &a.peek_dm)?;
    print_peek_sym(sb, &a.peek_sym, elf_info)?;
    let now_ms = sb.now() as f64 / PS_PER_MS as f64;
    let h = sb.host_standin().unwrap();
    let ready_str = match h.ready_low_at {
        Some(t) => format!("low at {:.3} ms", t as f64 / PS_PER_MS as f64),
        None => "never driven low".to_string(),
    };
    let rx_frames_count = h.rx_frames.len();
    let dsp = sb.dsp();
    eprintln!(
        "stomp-dsp: done at {now_ms:.3} ms (wall {:.2} s) | PC={:#x} | cycles={} | CCLK={} MHz | READY={} | stop={:?}",
        t0.elapsed().as_secs_f64(),
        dsp.sharc.core.pc,
        dsp.sharc.side.cycles,
        dsp.per.cclk_hz() / 1_000_000,
        ready_str,
        dsp.stop,
    );
    if dsp.stop.is_some() {
        print_halt_regs(sb);
    }
    print_dai_activity(sb);
    if a.verbose {
        print_verbose(sb, rx_frames_count);
    }
    Ok(())
}
