// ENGMODEL-OWNER-UNIT: FU-CLI
//! Final LCD save, memory peeks, trace dump, and verbose summary for `helixlt-sim stomp`.

use super::loop_run::RunOutcome;
use super::StompRunArgs;
use crate::stomp_dsp::parse_u32_auto;
use board::core::ArmCore;
use board::stomp::{StompBoard, StompPanelStandIn};
use sim_core::PS_PER_S;
use std::path::Path;

// TRLC-LINKS: REQ-SIM-121
fn save_lcd(sb: &StompBoard, png_path: &Path) -> Result<(), String> {
    let Some((w, ht, px)) = sb.host().and_then(|h| h.screen()) else {
        eprintln!(
            "stomp: no LCD frame produced yet ({} not written)",
            png_path.display()
        );
        return Ok(());
    };
    std::fs::write(png_path, devices::png::encode_rgb(w, ht, &px))
        .map_err(|e| format!("{}: {e}", png_path.display()))?;
    eprintln!(
        "stomp: wrote LCD {}x{} -> {} ({} frames)",
        w,
        ht,
        png_path.display(),
        sb.host().map_or(0, |h| h.lcd_frames)
    );
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
fn save_overlay(sb: &mut StompBoard, ovl_out: &Path) -> Result<(), String> {
    let Some(e) = sb.host_mut().and_then(|h| h.emmc.as_mut()) else {
        return Ok(());
    };
    e.save_user_overlay(ovl_out)
        .map_err(|err| format!("{}: {err}", ovl_out.display()))?;
    eprintln!("stomp: saved eMMC user overlay -> {}", ovl_out.display());
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
fn peek_host(sb: &mut StompBoard, specs: &[String]) -> Result<(), String> {
    for spec in specs {
        let (addr_s, cnt_s) = spec.split_once('+').unwrap_or((spec, "1"));
        let (addr, cnt) = (parse_u32_auto(addr_s)?, parse_u32_auto(cnt_s)?);
        let h = sb.host_mut().unwrap();
        let vals: Vec<String> = (0..cnt)
            .map(|k| match h.mem.read32(addr + 4 * k) {
                Some(v) => format!("{v:#010x}"),
                None => "unmapped".into(),
            })
            .collect();
        eprintln!("stomp: HOST[{addr:#010x}+{cnt}] = [{}]", vals.join(", "));
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
fn peek_dsp(sb: &StompBoard, specs: &[String]) -> Result<(), String> {
    for spec in specs {
        let (addr_s, cnt_s) = spec.split_once('+').unwrap_or((spec, "1"));
        let (addr, cnt) = (parse_u32_auto(addr_s)?, parse_u32_auto(cnt_s)?);
        let vals: Vec<String> = (0..cnt)
            .map(|k| match sb.dsp().sharc.read_dm32(addr + k) {
                Some(v) => format!("{v:#010x}"),
                None => "unmapped".into(),
            })
            .collect();
        eprintln!("stomp: DSP_DM[{addr:#x}+{cnt}] = [{}]", vals.join(", "));
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
fn print_dai_activity(sb: &StompBoard) {
    let dsp = sb.dsp();
    if dsp.dai_use.is_empty() {
        return;
    }
    eprintln!("stomp: DSP DAI pin activity:");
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
fn print_trace_summary(out: &RunOutcome) {
    let map = out.trace_counts.lock().unwrap();
    let mut v: Vec<_> = map.iter().collect();
    v.sort_by(|a, b| b.1.cmp(a.1));
    eprintln!("stomp: M4 trace window ({} unique PCs, top 30):", v.len());
    for (pc, cnt) in v.iter().take(30) {
        eprintln!("  pc={pc:#010x} count={cnt}");
    }
    let tail = out.trace_tail.lock().unwrap();
    let sdram_top: Vec<String> = v
        .iter()
        .filter(|(p, _)| **p >= 0x2800_0000)
        .take(30)
        .map(|(p, c)| format!("{p:#010x}({c})"))
        .collect();
    eprintln!("stomp: M4 trace top SDRAM PCs: {}", sdram_top.join(" "));
    let first: Vec<String> = tail.iter().take(60).map(|p| format!("{p:#010x}")).collect();
    eprintln!(
        "stomp: M4 trace SDRAM PCs ({} recorded, first 60): {}",
        tail.len(),
        first.join(" ")
    );
    let last: Vec<String> = tail
        .iter()
        .rev()
        .take(40)
        .rev()
        .map(|p| format!("{p:#010x}"))
        .collect();
    eprintln!("stomp: M4 trace last 40 SDRAM PCs: {}", last.join(" "));
}

// TRLC-LINKS: REQ-SIM-121
fn print_verbose_mmio_and_pins(sb: &StompBoard) {
    let h = sb.host().unwrap();
    if let Some(mmio) = &h.mem.mmio_reads {
        let mut v: Vec<_> = mmio.iter().collect();
        v.sort_by(|a, b| b.1.cmp(a.1));
        eprintln!("stomp: all MMIO reads ({} unique):", v.len());
        for ((core, addr), cnt) in &v {
            eprintln!("  core={core} addr={addr:#010x} count={cnt}");
        }
    }
    let driven = h.chip.p.driven_pins();
    eprintln!("stomp: host driven pins ({}):", driven.len());
    for dp in &driven {
        eprintln!("  {dp:?}");
    }
}

// TRLC-LINKS: REQ-SIM-121
fn print_verbose(sb: &StompBoard) {
    let h = sb.host().unwrap();
    let dsp = sb.dsp();
    if let Some(ident) = sb
        .ids
        .ident
        .and_then(|id| sb.board.get::<board::ident::IdentDevice>(id))
    {
        eprintln!("stomp: ident stats: {:?}", ident.stats);
        eprintln!(
            "stomp: ident txns ({}): {:?}",
            ident.txns.len(),
            &ident.txns
        );
    }
    let regs: Vec<String> = (0..16u32)
        .map(|r| format!("r{r}={:#010x}", h.m4.reg(r)))
        .collect();
    eprintln!("stomp: M4 regs: {}", regs.join(" "));
    eprintln!(
        "stomp: boot ROM use: reads={} writes={} sites={:?}",
        h.mem.rom_use.reads, h.mem.rom_use.writes, h.mem.rom_use.sites
    );
    print_verbose_mmio_and_pins(sb);
    let diag = h.chip.diag().snapshot();
    eprintln!("stomp: host diag (last 20 of {}):", diag.len());
    for d in diag.iter().rev().take(20) {
        eprintln!("  {d:?}");
    }
    eprintln!(
        "stomp: DSP outputs (first 20 of {}): {:?}",
        dsp.outputs.len(),
        &dsp.outputs[..dsp.outputs.len().min(20)]
    );
}

// TRLC-LINKS: REQ-SIM-121
fn print_core_summary(sb: &StompBoard, out: &RunOutcome) {
    let h = sb.host().unwrap();
    let dsp = sb.dsp();
    if let Some(p) = sb
        .ids
        .panel
        .and_then(|id| sb.board.get::<StompPanelStandIn>(id))
    {
        eprintln!(
            "stomp: panel I2C stand-in: packets_sent={} acks={} nacks={}",
            p.packets_sent, p.acks, p.nacks
        );
    }
    eprintln!(
        "stomp: done at {:.3} s (wall {:.2} s) | M4 pc={:#010x} insns={} faults={} | M0 pc={:#010x} insns={} | LCD frames={} | eMMC writes={}",
        sb.now() as f64 / PS_PER_S as f64,
        out.elapsed.as_secs_f64(),
        h.m4.pc(),
        h.m4.instructions(),
        h.faults.len(),
        h.m0.pc(),
        h.m0.instructions(),
        h.lcd_frames,
        h.emmc_blocks_written,
    );
    eprintln!(
        "stomp: DSP pc={:#x} cycles={} CCLK={} MHz spi_frames={} stop={:?}",
        dsp.sharc.core.pc,
        dsp.sharc.side.cycles,
        dsp.per.cclk_hz() / 1_000_000,
        dsp.spi_frames,
        dsp.stop,
    );
    if !h.faults.is_empty() {
        eprintln!(
            "stomp: host faults (first 10 of {}): {:x?}",
            h.faults.len(),
            &h.faults[..h.faults.len().min(10)]
        );
    }
    if !out.console_buf.is_empty() {
        eprintln!(
            "stomp: console ({} bytes):\n{}",
            out.console_buf.len(),
            String::from_utf8_lossy(&out.console_buf)
        );
    }
}

// TRLC-LINKS: REQ-SIM-121
pub(super) fn finish(
    sb: &mut StompBoard,
    a: &StompRunArgs,
    out: &RunOutcome,
) -> Result<(), String> {
    if let Some(p) = &a.lcd_png {
        save_lcd(sb, p)?;
    }
    if let Some(p) = &a.save_emmc_overlay {
        save_overlay(sb, p)?;
    }
    peek_host(sb, &a.peek_host)?;
    peek_dsp(sb, &a.peek_dsp)?;
    print_core_summary(sb, out);
    print_dai_activity(sb);
    if a.trace_from.is_some() {
        print_trace_summary(out);
    }
    if let Some(t) = sb.host_mut().and_then(|h| h.emmc_faults.trace.take()) {
        let _ = t.finish();
    }
    if a.verbose {
        print_verbose(sb);
    }
    Ok(())
}
