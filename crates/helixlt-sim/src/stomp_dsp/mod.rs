// ENGMODEL-OWNER-UNIT: FU-CLI
//! `helixlt-sim stomp-dsp`: Stage (a) HX Stomp DSP-only simulator (`docs/stomp-sim.md`).
//!
//! Boots an HX Stomp Entry 2 SHARC LDR stream onto the single ADSP-21469 using
//! [`board::stomp::StompHostStandIn`], optionally overlays an ELF, feeds audio into DAI pins,
//! captures audio out of DAI pins, and prints every active stand-in and DSP summary.

mod patch;
mod report;

use crate::R;
use board::audio::{read_wav, write_wav, Source};
use board::package::Package;
use board::script;
use board::stomp::{StompBoard, StompOptions};
use clap::Args;
use sim_core::{Ps, PS_PER_MS};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Arc;

#[derive(Args, Debug)]
pub(crate) struct StompDspArgs {
    /// HX Stomp update package (.hxf); record 2 is booted onto the DSP via SPI slave boot.
    #[arg(long)]
    package: Option<PathBuf>,
    /// Raw Entry 2 LDR stream (word-swapped Record::image format), alternative to --package.
    #[arg(long)]
    ldr: Option<PathBuf>,
    /// SHARC ELF to load into DSP memory (after SPI boot if --package/--ldr is given, else as
    /// the sole program starting at its entry point).
    #[arg(long)]
    elf: Option<PathBuf>,
    /// After loading --elf, patch a primitive registry entry (DM 0x200000, 8-word entries):
    /// PRIM_ID:SYMBOL. Repeatable.
    #[arg(long = "patch-prim")]
    patch_prim: Vec<String>,
    /// Wait for the DSP READY line (FLAG3) to go low after SPI boot before applying --elf /
    /// patches / starting the timed --time run.
    #[arg(long = "wait-ready")]
    wait_ready: bool,
    /// After boot/load, patch a 3-parcel VISA CJUMP (0x1804) at internal short-word address
    /// SW_ADDR to jump to SYMBOL from --elf: SW_ADDR:SYMBOL. Repeatable.
    #[arg(long = "patch-visa-cjump")]
    patch_visa_cjump: Vec<String>,
    /// After boot/load, overwrite COUNT 16-bit VISA parcels at SW_ADDR with VISA NOP (0x0001):
    /// SW_ADDR:COUNT. Repeatable.
    #[arg(long = "nop-visa")]
    nop_visa: Vec<String>,
    /// After boot/load, write a 32-bit DM word: ADDR=VALUE (hex or decimal). Repeatable.
    #[arg(long = "set-dm")]
    set_dm: Vec<String>,
    /// After boot/load, write a 32-bit DM word at ELF symbol + offset: SYMBOL[+OFF]=VALUE.
    #[arg(long = "set-sym")]
    set_sym: Vec<String>,
    /// At end of run, print 32-bit DM words: ADDR[+COUNT] (hex or decimal). Repeatable.
    #[arg(long = "peek-dm")]
    peek_dm: Vec<String>,
    /// At end of run, print 32-bit DM word(s) at ELF symbol: SYMBOL[+COUNT]. Repeatable.
    #[arg(long = "peek-sym")]
    peek_sym: Vec<String>,
    /// Simulated time to run after boot completes (default 20ms).
    #[arg(long, default_value = "20ms", value_parser = script::parse_time)]
    time: Ps,
    /// Maximum simulated time allowed for SPI slave boot (default 500ms).
    #[arg(long = "boot-timeout", default_value = "500ms", value_parser = script::parse_time)]
    boot_timeout: Ps,
    /// SPI clock rate for host stand-in boot streaming in MHz (default 20).
    #[arg(long = "boot-spi-mhz", default_value_t = 20)]
    boot_spi_mhz: u64,
    /// Enable periodic post-boot 256-word framed SPI polls.
    #[arg(long = "spi-poll")]
    spi_poll: bool,
    /// Feed a WAV file into a DAI pin: PIN=FILE.wav (slots 0..N-1 from channels 0..N-1).
    #[arg(long = "dai-in")]
    dai_in: Vec<String>,
    /// Feed a test sine into a DAI pin slot: PIN:SLOT=HZ:AMP (e.g. 13:0=1000:0.5).
    #[arg(long = "dai-sine")]
    dai_sine: Vec<String>,
    /// Record audio transmitted by the DSP on a DAI pin to WAV: PIN=FILE.wav.
    #[arg(long = "dai-out")]
    dai_out: Vec<String>,
    /// External DAI frame clock pairs: FS_PIN[:SCLK_PIN][:BITS] (replaces default if given).
    #[arg(long = "dai-clock")]
    dai_clock: Vec<String>,
    /// Print detailed diagnostics (outputs, DAI pin use, clocks, TWI writes, SPI MISO).
    #[arg(long, short)]
    verbose: bool,
}

// TRLC-LINKS: REQ-SIM-121
pub(super) fn parse_u32_auto(s: &str) -> Result<u32, String> {
    let s = s.trim();
    if let Some(h) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        u32::from_str_radix(h, 16).map_err(|e| format!("{s}: {e}"))
    } else {
        s.parse::<u32>().map_err(|e| format!("{s}: {e}"))
    }
}

// TRLC-LINKS: REQ-SIM-121
fn load_ldr_bytes(a: &StompDspArgs) -> Result<Option<Vec<u8>>, String> {
    if let Some(p) = &a.package {
        let raw = std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()))?;
        let pkg = Package::parse_stomp(&raw).map_err(|e| format!("{}: {e}", p.display()))?;
        let r2 = pkg
            .record(2)
            .ok_or_else(|| format!("{}: no record 2 (DSP boot stream)", p.display()))?;
        eprintln!(
            "stomp-dsp: loaded record 2 from {} ({} bytes, {} records in archive)",
            p.display(),
            r2.image.len(),
            pkg.records.len()
        );
        return Ok(Some(r2.image.clone()));
    }
    if let Some(p) = &a.ldr {
        let raw = std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()))?;
        eprintln!(
            "stomp-dsp: loaded LDR {} ({} bytes)",
            p.display(),
            raw.len()
        );
        return Ok(Some(raw));
    }
    Ok(None)
}

// TRLC-LINKS: REQ-SIM-121
fn parse_one_dai_clock(s: &str) -> Result<(u8, Option<u8>, u32), String> {
    let parts: Vec<&str> = s.split(':').collect();
    let fs: u8 = parts[0]
        .parse()
        .map_err(|_| format!("bad dai-clock FS pin in '{s}'"))?;
    let clk = match parts.get(1).copied() {
        Some("") | None => None,
        Some(c) => Some(
            c.parse::<u8>()
                .map_err(|_| format!("bad dai-clock SCLK pin in '{s}'"))?,
        ),
    };
    let bits = match parts.get(2).copied() {
        Some(b) => b
            .parse::<u32>()
            .map_err(|_| format!("bad dai-clock bits in '{s}'"))?,
        None => 64,
    };
    Ok((fs, clk, bits))
}

// TRLC-LINKS: REQ-SIM-121
pub(crate) fn parse_dai_clocks(specs: &[String]) -> Result<Vec<(u8, Option<u8>, u32)>, String> {
    specs.iter().map(|s| parse_one_dai_clock(s)).collect()
}

// TRLC-LINKS: REQ-SIM-121
pub(crate) fn attach_dai_inputs(
    sb: &mut StompBoard,
    dai_in: &[String],
    dai_sine: &[String],
) -> Result<(), String> {
    for spec in dai_in {
        attach_one_wav(sb, spec)?;
    }
    for spec in dai_sine {
        attach_one_sine(sb, spec)?;
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
fn attach_one_wav(sb: &mut StompBoard, spec: &str) -> Result<(), String> {
    let (pin_s, path_s) = spec
        .split_once('=')
        .ok_or_else(|| format!("--dai-in expects PIN=FILE.wav, got '{spec}'"))?;
    let pin: u8 = pin_s
        .parse()
        .map_err(|_| format!("bad DAI pin '{pin_s}'"))?;
    let pcm = Arc::new(read_wav(Path::new(path_s)).map_err(|e| format!("{path_s}: {e}"))?);
    for ch in 0..pcm.channels as usize {
        sb.set_dai_input(
            pin,
            ch,
            Source::File {
                pcm: Arc::clone(&pcm),
                channel: ch,
            },
        );
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
fn attach_one_sine(sb: &mut StompBoard, spec: &str) -> Result<(), String> {
    let (lhs, rhs) = spec
        .split_once('=')
        .ok_or_else(|| format!("--dai-sine expects PIN:SLOT=HZ:AMP, got '{spec}'"))?;
    let (pin_s, slot_s) = lhs
        .split_once(':')
        .ok_or_else(|| format!("--dai-sine expects PIN:SLOT=HZ:AMP, got '{spec}'"))?;
    let (hz_s, amp_s) = rhs
        .split_once(':')
        .ok_or_else(|| format!("--dai-sine expects PIN:SLOT=HZ:AMP, got '{spec}'"))?;
    let pin: u8 = pin_s
        .parse()
        .map_err(|_| format!("bad DAI pin '{pin_s}'"))?;
    let slot: usize = slot_s.parse().map_err(|_| format!("bad slot '{slot_s}'"))?;
    let hz: f32 = hz_s.parse().map_err(|_| format!("bad hz '{hz_s}'"))?;
    let amp: f32 = amp_s.parse().map_err(|_| format!("bad amp '{amp_s}'"))?;
    sb.set_dai_input(pin, slot, Source::Sine { hz, amp });
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
pub(crate) fn save_dai_outputs(
    sb: &StompBoard,
    tag: &str,
    dai_out: &[String],
) -> Result<(), String> {
    for spec in dai_out {
        let (pin_s, path_s) = spec
            .split_once('=')
            .ok_or_else(|| format!("--dai-out expects PIN=FILE.wav, got '{spec}'"))?;
        let pin: u8 = pin_s
            .parse()
            .map_err(|_| format!("bad DAI pin '{pin_s}'"))?;
        if let Some(pcm) = sb.dai_output_pcm(pin) {
            write_wav(Path::new(path_s), &pcm).map_err(|e| format!("{path_s}: {e}"))?;
            let peak = pcm.samples.iter().map(|x| x.abs()).fold(0.0f32, f32::max);
            eprintln!(
                "{tag}: wrote DAI{pin} -> {path_s} ({} frames, {} ch, peak={peak:.6})",
                pcm.frames(),
                pcm.channels
            );
        } else {
            eprintln!("{tag}: DAI{pin} produced 0 frames ({path_s} not written)");
        }
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
fn wait_for_spi_boot(sb: &mut StompBoard, timeout: Ps, t0: std::time::Instant) {
    let step = 5 * PS_PER_MS;
    let mut target = step;
    while target <= timeout {
        sb.run_until(target);
        let done = sb.host_standin().and_then(|h| h.boot_done_at).is_some();
        if done || sb.dsp().stop.is_some() {
            break;
        }
        target += step;
    }
    let h = sb.host_standin().unwrap();
    match h.boot_done_at {
        Some(at) => eprintln!(
            "stomp-dsp: SPI boot stream finished at {:.3} ms ({} 16-bit frames, wall {:.2} s)",
            at as f64 / PS_PER_MS as f64,
            h.spi_frames_sent,
            t0.elapsed().as_secs_f64()
        ),
        None => eprintln!(
            "stomp-dsp: WARNING: SPI boot did not finish within {:.1} ms (sent {} frames, pc={:#x}, stop={:?})",
            timeout as f64 / PS_PER_MS as f64,
            h.spi_frames_sent,
            sb.dsp().sharc.core.pc,
            sb.dsp().stop
        ),
    }
}

// TRLC-LINKS: REQ-SIM-121
fn wait_for_ready(sb: &mut StompBoard, wait_ready: bool, t0: std::time::Instant) {
    if !wait_ready {
        sb.run_until(sb.now() + 2 * PS_PER_MS);
        return;
    }
    let ready_limit = sb.now() + 250 * PS_PER_MS;
    while sb.now() < ready_limit {
        let ready = sb.host_standin().and_then(|h| h.ready_low_at).is_some();
        if ready || sb.dsp().stop.is_some() {
            break;
        }
        let next = (sb.now() + 5 * PS_PER_MS).min(ready_limit);
        sb.run_until(next);
    }
    match sb.host_standin().and_then(|h| h.ready_low_at) {
        Some(at) => eprintln!(
            "stomp-dsp: DSP READY asserted low at {:.3} ms (wall {:.2} s)",
            at as f64 / PS_PER_MS as f64,
            t0.elapsed().as_secs_f64()
        ),
        None => eprintln!(
            "stomp-dsp: WARNING: DSP READY not asserted within 250 ms after boot (pc={:#x})",
            sb.dsp().sharc.core.pc
        ),
    }
}

// TRLC-LINKS: REQ-SIM-121
pub(crate) fn run(a: StompDspArgs) -> R {
    let ldr = load_ldr_bytes(&a)?;
    let mut opts = StompOptions {
        boot_spi_hz: a.boot_spi_mhz * 1_000_000,
        spi_poll: a.spi_poll,
        ..StompOptions::default()
    };
    if !a.dai_clock.is_empty() {
        opts.dsp_clocks.frames = parse_dai_clocks(&a.dai_clock)?;
    }
    let mut sb = StompBoard::new_dsp_only(ldr.as_deref(), opts)?;
    attach_dai_inputs(&mut sb, &a.dai_in, &a.dai_sine)?;
    eprintln!("stomp-dsp: Stage (a) HX Stomp DSP-only board");
    for s in &sb.stand_ins {
        eprintln!("  stand-in: {s}");
    }
    let t0 = std::time::Instant::now();
    if ldr.is_some() {
        wait_for_spi_boot(&mut sb, a.boot_timeout, t0);
        wait_for_ready(&mut sb, a.wait_ready, t0);
    }
    let elf_info = patch::load_optional_elf(&mut sb, a.elf.as_deref(), ldr.is_some())?;
    patch::apply_all(&mut sb, &a, elf_info.as_ref())?;
    sb.run_until(sb.now() + a.time);
    save_dai_outputs(&sb, "stomp-dsp", &a.dai_out)?;
    report::print_summary(&mut sb, &a, (elf_info.as_ref(), t0))?;
    Ok(ExitCode::SUCCESS)
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-121
    #[test]
    fn parse_dai_clocks_accepts_full_and_short_forms() {
        let specs = vec![
            "16:17:64".to_string(),
            "16::32".to_string(),
            "16".to_string(),
        ];
        let parsed = parse_dai_clocks(&specs).unwrap();
        assert_eq!(
            parsed,
            vec![(16, Some(17), 64), (16, None, 32), (16, None, 64)]
        );
    }
}
