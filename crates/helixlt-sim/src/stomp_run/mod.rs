// ENGMODEL-OWNER-UNIT: FU-CLI
//! `helixlt-sim stomp`: Stage (b) and Stage (c) full HX Stomp simulator (`docs/stomp-sim.md`).
//!
//! Runs the real LPC4350 host MCU (32 MiB SDRAM, 15-partition eMMC) wired to a single
//! ADSP-21469 DSP, DAI/I2S0 audio tap, and optional front-panel I2C0 stand-in.

mod config;
mod loop_run;
mod plan;
mod report;

use crate::stomp_dsp::{attach_dai_inputs, save_dai_outputs};
use crate::R;
use board::image;
use board::package::Package;
use board::script;
use board::stomp::{
    build_stomp_emmc, parse_stomp_host_image, StompBoard, StompHostBoot, StompMedia,
};
use clap::Args;
use devices::emmc::Emmc;
use sim_core::Ps;
use std::path::PathBuf;
use std::process::ExitCode;

#[derive(Args, Debug)]
pub(crate) struct StompRunArgs {
    /// Stock (or modified) HX Stomp update package (.hxf) placed on the simulated eMMC.
    #[arg(long)]
    package: Option<PathBuf>,
    /// Directory written by `hxtra/tools/hxf_ram.py plan --out DIR` (Stage c RAM run against
    /// stock eMMC in `--package`).
    #[arg(long = "ram-plan")]
    ram_plan: Option<PathBuf>,
    /// Own host firmware (ELF or host image) to start instead of Entry 0.
    #[arg(long)]
    host: Option<PathBuf>,
    /// Boot through the LPC4350 boot ROM from Entry 1 in SPIFI instead of resident/RAM handoff.
    #[arg(long = "boot-spifi")]
    boot_spifi: bool,
    /// Simulated time to run (default 2s).
    #[arg(long, default_value = "2s", value_parser = script::parse_time)]
    time: Ps,
    /// Host GPIO pin wired to DSP SPIDS/CS (default P9_0; UNVERIFIED on HX Stomp).
    #[arg(long = "dsp-cs-pin", default_value = "P9_0")]
    dsp_cs_pin: String,
    /// Host GPIO pin wired to DSP RESET (default PE_1; UNVERIFIED on HX Stomp).
    #[arg(long = "dsp-reset-pin", default_value = "PE_1")]
    dsp_reset_pin: String,
    /// Host GPIO pin wired to DSP READY (default PE_0; UNVERIFIED on HX Stomp).
    #[arg(long = "dsp-ready-pin", default_value = "PE_0")]
    dsp_ready_pin: String,
    /// SPIFI NOR JEDEC ID as 6 hex digits (default ef4017; physical part UNKNOWN on HX Stomp).
    #[arg(long = "spifi-jedec", default_value = "ef4017")]
    spifi_jedec: String,
    /// Enable SSP DMA burst mode on the host for faster SPI transfers.
    #[arg(long = "ssp-burst")]
    ssp_burst: bool,
    /// Quantum in us (default 1; use 10 for faster bring-up runs).
    #[arg(long, default_value_t = 1)]
    quantum_us: u64,
    /// Feed a WAV file into a DSP DAI pin: PIN=FILE.wav.
    #[arg(long = "dai-in")]
    dai_in: Vec<String>,
    /// Feed a sine into a DSP DAI pin slot: PIN:SLOT=HZ:AMP.
    #[arg(long = "dai-sine")]
    dai_sine: Vec<String>,
    /// Record audio transmitted by the DSP on a DAI pin to WAV: PIN=FILE.wav.
    #[arg(long = "dai-out")]
    dai_out: Vec<String>,
    /// Write the last LCD framebuffer (320x240 RGB565) as PNG at end of run.
    #[arg(long = "lcd-png")]
    lcd_png: Option<PathBuf>,
    /// Capture additional LCD PNG snapshots at specific simulated times: TIME=FILE.png.
    #[arg(long = "lcd-at")]
    lcd_at: Vec<String>,
    /// Record every eMMC command to FILE.
    #[arg(long = "emmc-trace")]
    emmc_trace: Option<PathBuf>,
    /// Load a previously saved user-area eMMC overlay before boot.
    #[arg(long = "emmc-overlay")]
    emmc_overlay: Option<PathBuf>,
    /// Save the user-area eMMC overlay at end of run.
    #[arg(long = "save-emmc-overlay")]
    save_emmc_overlay: Option<PathBuf>,
    /// Inject a timed front-panel event over I2C0 (front-panel stand-in):
    /// TIME:vol=0..100 | TIME:press=NAME | TIME:turn=NAME:DELTA.
    #[arg(long = "panel")]
    panel: Vec<String>,
    /// Peek 32-bit host memory words at end of run: ADDR[+COUNT].
    #[arg(long = "peek-host")]
    peek_host: Vec<String>,
    /// Peek 32-bit DSP DM words at end of run: ADDR[+COUNT].
    #[arg(long = "peek-dsp")]
    peek_dsp: Vec<String>,
    /// Optional M4 PC trace window start time (e.g. 1737ms).
    #[arg(long = "trace-from", value_parser = script::parse_time)]
    trace_from: Option<Ps>,
    /// Optional M4 PC trace window end time (e.g. 1755ms).
    #[arg(long = "trace-to", value_parser = script::parse_time)]
    trace_to: Option<Ps>,
    /// Print detailed diagnostics (driven pins, console, eMMC, SPI, DSP, LCD).
    #[arg(long, short)]
    verbose: bool,
}

// TRLC-LINKS: REQ-SIM-121
fn load_package(a: &StompRunArgs) -> Result<Option<Package>, String> {
    let Some(p) = &a.package else {
        return Ok(None);
    };
    let raw = std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()))?;
    let pkg = Package::parse_stomp(&raw).map_err(|e| format!("{}: {e}", p.display()))?;
    eprintln!(
        "stomp: parsed {} ({} L6IA records)",
        p.display(),
        pkg.records.len()
    );
    Ok(Some(pkg))
}

// TRLC-LINKS: REQ-SIM-121
fn prepare_emmc(
    pkg: Option<&Package>,
    emmc_sectors: u64,
    overlay: Option<&std::path::Path>,
) -> Result<Option<Emmc>, String> {
    let Some(p) = pkg else {
        return Ok(None);
    };
    let mut emmc = build_stomp_emmc(p, emmc_sectors)?;
    if let Some(ovl) = overlay {
        if let Some(store) = emmc.store(devices::emmc::Partition::User) {
            store
                .load_overlay(ovl)
                .map_err(|err| format!("{}: {err}", ovl.display()))?;
            eprintln!("stomp: loaded eMMC user overlay from {}", ovl.display());
        }
    }
    Ok(Some(emmc))
}

// TRLC-LINKS: REQ-SIM-121
fn load_own_host_boot(host_path: &std::path::Path) -> Result<StompHostBoot, String> {
    let raw = std::fs::read(host_path).map_err(|e| format!("{}: {e}", host_path.display()))?;
    let img = if image::is_elf(&raw) {
        image::parse_elf32(&raw)
            .map_err(|e| format!("{}: {e}", host_path.display()))?
            .0
    } else {
        image::parse_host_image(&raw)
            .map_err(|e| format!("{}: {e}", host_path.display()))?
            .load
    };
    eprintln!(
        "stomp: loaded own host image {} (entry={:#x}, {} segments)",
        host_path.display(),
        img.entry,
        img.segments.len()
    );
    Ok(StompHostBoot::Resident {
        img,
        param_block: None,
        r0: None,
        mask_irqs: false,
    })
}

// TRLC-LINKS: REQ-SIM-121
fn load_pkg_resident_boot(pkg: &Package) -> Result<StompHostBoot, String> {
    let r0 = pkg
        .record(0)
        .ok_or("package has no record 0 (host application)")?;
    let hi = parse_stomp_host_image(&r0.image).map_err(|e| format!("record 0: {e}"))?;
    eprintln!(
        "stomp: Stage (b) resident boot of Entry 0 (entry={:#x}, param={:#x}, {} segments)",
        hi.load.entry,
        hi.header_word_18,
        hi.load.segments.len()
    );
    Ok(StompHostBoot::Resident {
        img: hi.load,
        param_block: Some(hi.header_word_18),
        r0: Some(3),
        mask_irqs: true,
    })
}

// TRLC-LINKS: REQ-SIM-121
fn select_boot(
    a: &StompRunArgs,
    pkg: Option<&Package>,
    spifi_entry1: Option<&Vec<u8>>,
) -> Result<StompHostBoot, String> {
    if let Some(plan_dir) = &a.ram_plan {
        let (regions, desc_addr) = plan::load_ram_plan(plan_dir)?;
        let total: usize = regions.iter().map(|(_, d)| d.len()).sum();
        eprintln!(
            "stomp: Stage (c) RamPlan from {} ({} regions, {:.1} KiB, RB_DESC={desc_addr:#x})",
            plan_dir.display(),
            regions.len(),
            total as f64 / 1024.0
        );
        return Ok(StompHostBoot::RamPlan { regions, desc_addr });
    }
    if a.boot_spifi {
        let flash = spifi_entry1
            .cloned()
            .ok_or("--boot-spifi requires --package containing record 1 (SPIFI bootloader)")?;
        eprintln!("stomp: booting from SPIFI Entry 1 ({} bytes)", flash.len());
        return Ok(StompHostBoot::Spifi { flash });
    }
    if let Some(host_path) = &a.host {
        return load_own_host_boot(host_path);
    }
    match pkg {
        Some(p) => load_pkg_resident_boot(p),
        None => Err("provide --package, --ram-plan, or --host".into()),
    }
}

// TRLC-LINKS: REQ-SIM-121
fn attach_emmc_trace(sb: &mut StompBoard, tp: &std::path::Path) -> Result<(), String> {
    if let Some(h) = sb.host_mut() {
        let t = board::host::trace::CardTrace::create(tp, None)
            .map_err(|e| format!("{}: {e}", tp.display()))?;
        h.emmc_faults.trace = Some(t);
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
fn configure_board(sb: &mut StompBoard, a: &StompRunArgs) -> Result<(), String> {
    sb.board.quantum = a.quantum_us.max(1) * sim_core::PS_PER_US;
    if let Some(tp) = &a.emmc_trace {
        attach_emmc_trace(sb, tp)?;
    }
    if a.verbose {
        if let Some(h) = sb.host_mut() {
            h.mem.mmio_reads = Some(std::collections::BTreeMap::new());
        }
    }
    attach_dai_inputs(sb, &a.dai_in, &a.dai_sine)
}

// TRLC-LINKS: REQ-SIM-121
pub(crate) fn run(a: StompRunArgs) -> R {
    let opts = config::build_options(&a)?;
    let pkg = load_package(&a)?;
    let emmc = prepare_emmc(pkg.as_ref(), opts.emmc_sectors, a.emmc_overlay.as_deref())?;
    let spifi_entry1 = pkg
        .as_ref()
        .and_then(|p| p.record(1))
        .map(|r| r.image.clone());
    let boot = select_boot(&a, pkg.as_ref(), spifi_entry1.as_ref())?;
    let media = StompMedia {
        emmc,
        spifi_flash: spifi_entry1,
    };
    let mut sb = StompBoard::new_full(media, boot, opts)?;
    configure_board(&mut sb, &a)?;
    eprintln!(
        "stomp: HX Stomp full board (LPC4350 32 MiB SDRAM + single ADSP-21469; DSP pins CS={} RESET={} READY={})",
        sb.opts.dsp_cs_pin, sb.opts.dsp_reset_pin, sb.opts.dsp_ready_pin
    );
    for s in &sb.stand_ins {
        eprintln!("  stand-in: {s}");
    }
    let lcd_snaps = config::parse_lcd_snaps(&a.lcd_at)?;
    let out = loop_run::execute(&mut sb, &a, &lcd_snaps);
    save_dai_outputs(&sb, "stomp", &a.dai_out)?;
    report::finish(&mut sb, &a, &out)?;
    Ok(ExitCode::SUCCESS)
}
