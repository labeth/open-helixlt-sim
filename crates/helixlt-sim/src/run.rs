// ENGMODEL-OWNER-UNIT: FU-CLI
//! `helixlt-sim run`: the inputs are checked, the board is built and wired to its files, ports
//! and front ends, the main loop runs it, and the end of the run writes the outputs and the
//! report (`report.rs`).

#[cfg(feature = "snapshot")]
use crate::checkpoint;
use crate::debug::GdbPorts;
#[cfg(feature = "live-audio")]
use crate::live;
use crate::usbscript::{usb_action, usb_trace_to, UsbWorld};
#[cfg(feature = "window")]
use crate::window;
use crate::{
    leds_json, leds_sample, load_package, parse_dsp_pin, parse_u64, power_cut_now, screenshot,
    span_io, write_time_file, Host, RunArgs, Sink, Terminals, R, STOP,
};
#[cfg(feature = "web")]
use crate::{web, WebPass};
use board::audio::{read_wav, Source};
use board::helix::{HelixBoard, Parts};
use board::image;
use board::package::Package;
use board::script::{self, Action};
use board::wiring::BoardOptions;
use sim_core::{Ps, PS_PER_MS, PS_PER_S};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Arc;

/// Instruction counts per PC of one host core (`--host-profile`).
pub(crate) type PcCounts = Arc<std::sync::Mutex<std::collections::HashMap<u32, u64>>>;

/// `--host-profile FILE[,from=TIME][,elf=PATH]`; `counts` once the cores are traced.
pub(crate) struct HostProf {
    pub(crate) file: PathBuf,
    pub(crate) from: Ps,
    pub(crate) elf: Option<PathBuf>,
    pub(crate) counts: Option<[PcCounts; 2]>,
}

/// `--dsp-profile dspN=FILE[,from=TIME]`; `prof` once the profiler is attached.
pub(crate) struct DspProf {
    pub(crate) dsp: usize,
    pub(crate) file: PathBuf,
    pub(crate) from: Ps,
    pub(crate) prof: Option<Arc<std::sync::Mutex<sharc::profile::Profiler>>>,
}

/// The `--dsp`, `--dsp1` and `--dsp2` files, compared with what the host booted at the end.
pub(crate) type DspFiles = [Option<(PathBuf, Vec<u8>)>; 3];

/// The firmware the board is built with.
struct FirmwareIn {
    pkg: Option<Package>,
    host: Option<image::LoadImage>,
    panel_flash: Option<Vec<u8>>,
}

/// Everything read from the files the user gave, before the board is built.
struct Inputs {
    fw: FirmwareIn,
    dsp_files: DspFiles,
    steps: Vec<script::Step>,
    /// `--driven-pins`.
    pin_list: Option<crate::pins::List>,
}

/// Probes and fault injection acting during the run, and snapshots to write.
pub(crate) struct Probes {
    pub(crate) emmc_cut: Option<(u64, Ps)>,
    pub(crate) host_prof: Option<HostProf>,
    pub(crate) profiles: Vec<DspProf>,
    pub(crate) spi_logs: Vec<(usize, PathBuf)>,
    pub(crate) record: crate::hostopts::Record,
    #[cfg(feature = "snapshot")]
    pub(crate) snap_saves: Vec<(Option<Ps>, PathBuf)>,
    #[cfg(feature = "snapshot")]
    pub(crate) ckpt: Option<checkpoint::Checkpointer>,
}

/// The audio files written at the end: converter outputs and DAI pins.
pub(crate) struct AudioOuts {
    pub(crate) outs: Vec<(Vec<usize>, PathBuf)>,
    pub(crate) dai_outs: Vec<(u8, u8, String)>,
}

/// `--leds-out`: the file and the sampling state.
pub(crate) struct LedsOut {
    file: Option<std::io::BufWriter<std::fs::File>>,
    next: Ps,
    last: Vec<Vec<u16>>,
}

/// Debugger ports and USB hosts.
pub(crate) struct Ports {
    pub(crate) gdb: GdbPorts,
    pub(crate) usb: Option<usbip::server::Exporter>,
    pub(crate) usb_host: Option<usbip::host::UsbHost>,
    hold_noted: bool,
}

/// Live front ends (audio devices, window, web page) and the LED file.
struct Front {
    leds: LedsOut,
    #[cfg(feature = "live-audio")]
    live_outs: Vec<live::LiveOut>,
    #[cfg(feature = "live-audio")]
    live_ins: Vec<live::LiveIn>,
    #[cfg(feature = "window")]
    window: Option<window::Live>,
    #[cfg(feature = "web")]
    web: Option<web::Web>,
    #[cfg(feature = "web")]
    web_pass: WebPass,
}

/// Simulated time of the run: where it ends, the main-loop step, the script steps to come.
struct Clock {
    end: Ps,
    /// The end by `--time`, whatever the USB/IP client does.
    limit: Ps,
    chunk: Ps,
    steps: std::iter::Peekable<std::vec::IntoIter<script::Step>>,
    time_written: std::time::Instant,
}

/// One run of the board with everything attached to it.
pub(crate) struct Session<'a> {
    pub(crate) a: &'a RunArgs,
    pub(crate) hb: HelixBoard,
    terms: Terminals,
    pub(crate) ports: Ports,
    pub(crate) probes: Probes,
    pub(crate) audio: AudioOuts,
    pub(crate) dsp_files: DspFiles,
    front: Front,
    clock: Clock,
    pub(crate) code: ExitCode,
    /// `--driven-pins`.
    pub(crate) pin_list: Option<crate::pins::List>,
    verdict: Option<crate::verdict::Watch>,
    /// SHA-256 of the `--emmc` file, the base of `--emmc-out-delta`.
    pub(crate) emmc_base_sha: Option<[u8; 32]>,
    /// A hash of the user area that is known, and the written blocks it had then.
    pub(crate) emmc_sha: Option<(usize, [u8; 32])>,
    injections: crate::injections::Tally,
    pub(crate) misuse: crate::misuse::Printed,
    pub(crate) host_image: crate::host_image::Waiting,
}

/// What the main loop does after a pass.
#[derive(PartialEq, Eq)]
enum Flow {
    Next,
    Stop,
}

// ENGMODEL-LINKS: SM-SIM-RUN, STATE-RESET, STATE-RUNNING, STATE-RUN-ENDED, TR-SIM-RUN-START, TR-SIM-RUN-END
// ENGMODEL-LINKS: EVT-RUN, EVT-RUN-ENDS, FLOW-RUN-USER-FIRMWARE, DO-FIRMWARE, FLOW-AUDIO-FILES, DO-AUDIO-FRAME
// TRLC-LINKS: REQ-SIM-026, REQ-SIM-027, REQ-SIM-030, REQ-SIM-034
/// `run`: check the inputs, build and wire the board, run it, write the outputs.
pub(crate) fn run(mut a: RunArgs) -> R {
    // dropped last: the closing line comes on every way out
    let count = crate::misuse::Count::new();
    // evidence from a run names the exact simulator source (build.rs)
    eprintln!("simulator commit: {}", env!("HELIXLT_SIM_COMMIT"));
    if a.host.is_none() && a.spifi.is_none() {
        let bad = crate::emmc_read_error::all(&a.emmc_read_error);
        a.host_opts.see_read_errors(&bad);
    }
    let emmc_in = crate::emmc_delta::input(a.emmc.as_deref(), a.emmc_delta.as_deref())?;
    let inputs = load_inputs(&a)?;
    eprintln!("{}", crate::verdict::run_config_line(&a, &inputs.steps)?);
    let mut hb = build_board(&a, inputs.fw, &emmc_in)?;
    crate::host_image::print(&a, &mut hb);
    let (probes, restore) = setup_probes(&a, &mut hb)?;
    let list = inputs.pin_list.as_ref().filter(|_| a.pin_writes);
    let known = list.map(crate::pins::List::known_host_pins);
    a.host_opts.record(&mut hb, known.as_deref());
    crate::emmc_cut::start_write_log(a.emmc_write_log.as_deref(), &mut hb, emmc_in.sha)?;
    let card_sha = emmc_in.sha;
    let card_sha = card_sha.filter(|_| crate::emmc_trace::is_image(&mut hb, emmc_in.len));
    if a.emmc_trace.is_some() {
        crate::emmc_trace::card_line("start", card_sha, &mut hb);
    }
    let audio = setup_audio(&a, &mut hb)?;
    let terms = open_terminals(&a, &hb)?;
    let mut gdb = GdbPorts::open(a.gdb.as_deref())?;
    let mut usb = open_usbip(&a, restore)?;
    configure_host(&a, &mut hb);
    gdb.wait_attach(&mut hb);
    let mut usb_host = scripted_usb_host(&a, &inputs.steps, usb.as_ref())?;
    let hosts = [usb.as_mut().map(|e| &mut e.host), usb_host.as_mut()];
    let verdict = open_verdict(&a, &mut hb, hosts)?;
    #[cfg(feature = "snapshot")]
    if usb_host.is_some() && (probes.ckpt.is_some() || a.load_snapshot.is_some()) {
        eprintln!(
            "note: the scripted USB host (usb lines) is not part of snapshots; a resumed run plugs it in again"
        );
    }
    let front = Front::open(&a, &hb)?;
    let clock = Clock::start(&a, &hb, inputs.steps)?;
    let misuse = crate::misuse::Printed::new(&hb, a.load_snapshot.is_some(), count);
    let mut s = Session {
        a: &a,
        hb,
        terms,
        ports: Ports {
            gdb,
            usb,
            usb_host,
            hold_noted: false,
        },
        probes,
        audio,
        dsp_files: inputs.dsp_files,
        front,
        clock,
        code: ExitCode::SUCCESS,
        pin_list: inputs.pin_list,
        verdict,
        emmc_base_sha: emmc_in.base_sha,
        emmc_sha: card_sha.map(|h| (0, h)),
        injections: Default::default(),
        host_image: crate::host_image::Waiting::new(&a),
        misuse,
    };
    if let Err(e) = s.main_loop() {
        s.record();
        return Err(e);
    }
    end(s)
}

// TRLC-LINKS: REQ-SIM-023
/// `--verdict`: read the rules and watch the board and the USB hosts of the run.
fn open_verdict(
    a: &RunArgs,
    hb: &mut HelixBoard,
    hosts: [Option<&mut usbip::host::UsbHost>; 2],
) -> Result<Option<crate::verdict::Watch>, String> {
    let Some(rules) = a.verdict.as_deref() else {
        return Ok(None);
    };
    let how = crate::verdict::How {
        rules,
        no_dsp: a.no_dsp,
        resumed: a.load_snapshot.is_some(),
        hold: a.verdict_hold,
    };
    crate::verdict::Watch::open(&how, hb, hosts).map(Some)
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-030
/// Write the outputs; with `--verdict` the verdict is the last line of the run and gives its
/// exit status.
fn end(mut s: Session<'_>) -> R {
    let Some(mut v) = s.verdict.take() else {
        return s.finish();
    };
    let why = crate::verdict::end_reason(&s.hb);
    let code = v.finish(&mut s.hb, &why);
    let r = s.finish();
    eprintln!("{}", v.line());
    r.map(|_| code)
}

// ---- inputs: check everything the user gave, before building the board

// TRLC-LINKS: REQ-SIM-030
fn load_inputs(a: &RunArgs) -> Result<Inputs, String> {
    let pkg = a.package.as_deref().map(load_package).transpose()?;
    if let Some(p) = &pkg {
        eprintln!(
            "package: {} records, version {:08x}",
            p.records.len(),
            p.records.first().map_or(0, |r| r.version)
        );
    }
    let host = a.host.as_deref().map(load_host_image).transpose()?;
    let panel_flash = a.panel.as_deref().map(load_panel_flash).transpose()?;
    let dsp_files = load_dsp_files(a)?;
    let steps = match &a.inputs {
        Some(p) => script::parse(&read_text(p)?).map_err(|e| format!("{}: {e}", p.display()))?,
        None => Vec::new(),
    };
    Ok(Inputs {
        fw: FirmwareIn {
            pkg,
            host,
            panel_flash,
        },
        dsp_files,
        steps,
        pin_list: a
            .driven_pins
            .as_deref()
            .map(crate::pins::List::load)
            .transpose()?,
    })
}

// TRLC-LINKS: REQ-SIM-030
fn read_file(p: &Path) -> Result<Vec<u8>, String> {
    std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()))
}

// TRLC-LINKS: REQ-SIM-030
fn read_text(p: &Path) -> Result<String, String> {
    std::fs::read_to_string(p).map_err(|e| format!("{}: {e}", p.display()))
}

// TRLC-LINKS: REQ-SIM-030
/// `--host`: an ELF or a spec 02 §4.1 host image.
fn load_host_image(h: &Path) -> Result<image::LoadImage, String> {
    let f = read_file(h)?;
    let li = if image::is_elf(&f) {
        image::parse_elf32(&f).map_err(|e| e.to_string())?.0
    } else {
        image::parse_host_image(&f).map_err(|e| e.to_string())?.load
    };
    eprintln!(
        "host image: entry {:#010x}, {} segments",
        li.entry,
        li.segments.len()
    );
    Ok(li)
}

// TRLC-LINKS: REQ-SIM-030
/// `--panel`: an ELF (its segments in the 512 KiB flash), a spec 06 §2.1 image or a raw flash
/// image.
fn load_panel_flash(p: &Path) -> Result<Vec<u8>, String> {
    let f = read_file(p)?;
    if image::is_elf(&f) {
        let (li, _) = image::parse_elf32(&f).map_err(|e| e.to_string())?;
        return Ok(panel_flash_of(&li));
    }
    Ok(match image::parse_panel_image(&f) {
        Ok(pi) => pi.flash,
        Err(_) => f,
    })
}

// TRLC-LINKS: REQ-SIM-030
/// The panel flash holding the segments of an ELF that lie in it (erased elsewhere).
fn panel_flash_of(li: &image::LoadImage) -> Vec<u8> {
    const FLASH: usize = 512 << 10;
    let mut flash = vec![0xFFu8; FLASH];
    for s in li.segments.iter().filter(|s| (s.addr as usize) < FLASH) {
        let end = (s.addr as usize + s.data.len()).min(FLASH);
        flash[s.addr as usize..end].copy_from_slice(&s.data[..end - s.addr as usize]);
    }
    flash
}

// TRLC-LINKS: REQ-SIM-031
/// The DSP stream files (size and CRC printed) and a check that `--panel` and `--m0` read.
fn load_dsp_files(a: &RunArgs) -> Result<DspFiles, String> {
    let mut files: DspFiles = [None, None, None];
    for (n, p) in [
        ("dsp", &a.dsp),
        ("dsp1", &a.dsp1),
        ("dsp2", &a.dsp2),
        ("panel", &a.panel),
        ("m0", &a.m0),
    ] {
        let Some(p) = p else { continue };
        let d = std::fs::read(p).map_err(|e| format!("{n}: {}: {e}", p.display()))?;
        if !n.starts_with("dsp") {
            continue;
        }
        eprintln!(
            "{n} stream: {} {} bytes crc32 {:#010x} (booted only if the host firmware sends it)",
            p.display(),
            d.len(),
            crc32fast::hash(&d)
        );
        files[["dsp", "dsp1", "dsp2"]
            .iter()
            .position(|x| *x == n)
            .unwrap_or(0)] = Some((p.clone(), d));
    }
    Ok(files)
}

// ---- board

// TRLC-LINKS: REQ-SIM-017
/// `dspN` with N 1 or 2.
fn dsp_number<T: std::str::FromStr + From<u8> + PartialOrd>(d: &str) -> Option<T> {
    d.strip_prefix("dsp")
        .and_then(|n| n.parse::<T>().ok())
        .filter(|n| *n >= T::from(1) && *n <= T::from(2))
}

// TRLC-LINKS: REQ-SIM-017
/// A DAI pin number, `P` or `p` prefix allowed.
fn pin_number(p: &str) -> Option<u8> {
    p.trim_start_matches(['P', 'p']).parse().ok()
}

// TRLC-LINKS: REQ-SIM-017
/// `--i2s0-pins TX,RX`.
fn parse_i2s0_pins(s: Option<&str>) -> Result<(Option<u8>, Option<u8>), String> {
    let Some(s) = s else {
        return Ok((None, None));
    };
    let (t, r) = s.split_once(',').ok_or("--i2s0-pins TX,RX")?;
    let pin = |x: &str| pin_number(x).ok_or_else(|| format!("--i2s0-pins: {x}"));
    Ok((Some(pin(t)?), Some(pin(r)?)))
}

/// A DSP pin as (DSP 1-2, pin).
type DspPinRef = (u8, u8);

// TRLC-LINKS: REQ-SIM-017
/// `--dsp-spdif-link dspA:PIN>dspB:PIN`.
fn parse_spdif_link(x: &str) -> Result<(DspPinRef, DspPinRef), String> {
    let bad = || format!("--dsp-spdif-link {x}: dspA:PIN>dspB:PIN");
    let end = |e: &str| -> Result<DspPinRef, String> {
        let (d, p) = e.split_once(':').ok_or_else(bad)?;
        let d: u8 = dsp_number(d).ok_or_else(bad)?;
        Ok((d, pin_number(p).ok_or_else(bad)?))
    };
    let (s, d) = x.split_once('>').ok_or_else(bad)?;
    Ok((end(s)?, end(d)?))
}

// TRLC-LINKS: REQ-SIM-017
/// `--dsp-strap dspN:PIN=0|1` (repeatable, `none` for no straps; the default without any).
fn parse_dsp_straps(list: &[String]) -> Result<[Vec<(u8, bool)>; 2], String> {
    if list.is_empty() {
        return Ok(BoardOptions::default().dsp_straps);
    }
    let mut st: [Vec<(u8, bool)>; 2] = [vec![], vec![]];
    for x in list.iter().filter(|x| *x != "none") {
        let bad = || format!("--dsp-strap {x}: dspN:PIN=0|1");
        let (d, rest) = x.split_once(':').ok_or_else(bad)?;
        let (p, v) = rest.split_once('=').ok_or_else(bad)?;
        let d: usize = dsp_number(d).ok_or_else(bad)?;
        st[d - 1].push((pin_number(p).ok_or_else(bad)?, v == "1"));
    }
    Ok(st)
}

// TRLC-LINKS: REQ-SIM-017
fn board_options(a: &RunArgs) -> Result<BoardOptions, String> {
    let mut opts = BoardOptions {
        i2s0_dsp: a.i2s0_dsp,
        i2s0_pins: parse_i2s0_pins(a.i2s0_pins.as_deref())?,
        i2s0_trace: a.trace_i2s0.is_some(),
        link_lead_words: if a.exact { 1 } else { 4 },
        dsp_spdif_links: a
            .dsp_spdif_link
            .iter()
            .map(|x| parse_spdif_link(x))
            .collect::<Result<_, String>>()?,
        dsp_ready: parse_dsp_pin(&a.dsp_ready).map_err(|e| format!("--dsp-ready: {e}"))?,
        unit_serial: a.unit_serial.unwrap_or(BoardOptions::default().unit_serial),
        dsp_straps: parse_dsp_straps(&a.dsp_strap)?,
        host: a.host_opts.setup()?,
        host_words: a.host_opts.words()?,
        ..Default::default()
    };
    if let Some(s) = a.emmc_sectors {
        opts.emmc_sectors = s;
    }
    Ok(opts)
}

// TRLC-LINKS: REQ-SIM-030
/// Build the board from the firmware and options, with the timing mode asked for.
fn build_board(
    a: &RunArgs,
    fw: FirmwareIn,
    emmc_in: &crate::emmc_delta::Input,
) -> Result<HelixBoard, String> {
    let opts = board_options(a)?;
    let emmc = match (&a.emmc, fw.pkg) {
        (Some(p), _) => crate::emmc_delta::device(p, emmc_in, opts.emmc_sectors)?
            .unwrap_or_else(|| board::assemble::EmmcSource::Image(p.clone())),
        (None, Some(p)) => board::assemble::EmmcSource::Package(Box::new(p)),
        (None, None) => board::assemble::EmmcSource::Empty,
    };
    let mut parts = Parts::default();
    if a.no_dsp {
        parts.dsp1 = Some(Box::new(board::helix::Absent::new("dsp1")));
        parts.dsp2 = Some(Box::new(board::helix::Absent::new("dsp2")));
    }
    let fw = board::assemble::Firmware {
        emmc,
        host: fw.host,
        panel_flash: fw.panel_flash,
        parts,
        spifi_image: a.spifi.as_deref().map(read_file).transpose()?,
    };
    let mut hb = board::assemble::build(fw, opts)?;
    accelerator_waits(&mut hb, !a.no_accelerator_waits);
    set_timing(a, &mut hb)?;
    Ok(hb)
}

// TRLC-LINKS: REQ-SIM-026, REQ-SIM-027
/// Quantum, `--exact`, `--speculate` and `--no-link-lockstep`; the mode is printed.
fn set_timing(a: &RunArgs, hb: &mut HelixBoard) -> Result<(), String> {
    hb.board.quantum = a.quantum_us.max(1) * sim_core::PS_PER_US;
    if a.exact && a.quantum_us == 1 {
        exact_steps(a, hb)?;
    }
    if a.exact {
        strict_dsps(hb);
    }
    if a.no_link_lockstep {
        hb.board.clear_lockstep();
    }
    eprintln!("timing mode: {}", timing_mode(a, hb));
    Ok(())
}

// TRLC-LINKS: REQ-SIM-011
/// Whether the DSPs' accelerators and cores wait for each other's DMA (`--no-accelerator-waits`).
fn accelerator_waits(hb: &mut HelixBoard, on: bool) {
    for id in hb.ids.dsp {
        if let Some(d) = hb.board.get_mut::<board::dsp::DspChip>(id) {
            d.per.set_accelerator_waits(on);
        }
    }
}

// TRLC-LINKS: REQ-SIM-026
/// The reference mode stops on DSP code with undefined hardware behaviour (PGR loop rules,
/// undefined opcodes, unbacked memory) instead of guessing it.
fn strict_dsps(hb: &mut HelixBoard) {
    for id in hb.ids.dsp {
        if let Some(d) = hb.board.get_mut::<board::dsp::DspChip>(id) {
            d.sharc.strict = true;
        }
    }
}

// TRLC-LINKS: REQ-SIM-026, REQ-SIM-027
/// --exact: 100 ns steps, so a wire edge from a chip later in the step order reaches an
/// earlier one at most 100 ns late; `--speculate` spans on top.
fn exact_steps(a: &RunArgs, hb: &mut HelixBoard) -> Result<(), String> {
    hb.board.quantum = board::cosim::LATE_CALL_PS;
    // the host cores alternate on the same 100 ns grid
    if let Some(h) = hb.board.get_mut::<Host>(hb.ids.host) {
        h.interleave = board::cosim::LATE_CALL_PS;
    }
    // Speculative long spans keep that timing (a span with any late delivery is run again
    // at 100 ns). Profilers and debuggers act outside the board state, so they would see a
    // discarded span twice: no speculation with them.
    let outside = a.host_profile.is_some() || !a.dsp_profile.is_empty() || a.gdb.is_some();
    let Some(sp) = a.speculate.as_ref().filter(|_| !outside) else {
        return Ok(());
    };
    let (q, span) = sp.split_once(',').ok_or("--speculate Q,SPAN (µs)")?;
    let q = parse_u64(q)?.max(1) * sim_core::PS_PER_US;
    let span = parse_u64(span)?.max(1) * sim_core::PS_PER_US;
    // diagnostics the chips print during a span are held back until it is kept
    if let Some(h) = span_io::hold_stderr() {
        hb.board.span_io = Some(h);
        hb.board.speculate = Some(board::cosim::Speculate { quantum: q, span });
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-026, REQ-SIM-027
fn timing_mode(a: &RunArgs, hb: &HelixBoard) -> &'static str {
    if a.exact && hb.board.speculate.is_some() {
        "exact (DSP link lockstep 1 word, 100 ns steps; speculative longer steps where nothing is late)"
    } else if a.exact {
        "exact (DSP link lockstep 1 word, 100 ns steps)"
    } else if a.no_link_lockstep {
        "fast (no DSP link lockstep)"
    } else {
        "default (DSP link lockstep 4 words; --exact for the reference mode)"
    }
}

// ---- probes, traces, snapshots

// TRLC-LINKS: REQ-SIM-033
/// `--emmc-cut-after-writes N[@TIME]`.
fn parse_emmc_cut(s: Option<&str>) -> Result<Option<(u64, Ps)>, String> {
    let Some(s) = s else { return Ok(None) };
    let (n, t) = s.split_once('@').unwrap_or((s, "0s"));
    Ok(Some((parse_u64(n)?, script::parse_time(t)?)))
}

// TRLC-LINKS: REQ-SIM-034
/// `--host-profile FILE[,from=TIME][,elf=PATH]`.
fn parse_host_profile(s: Option<&str>) -> Result<Option<HostProf>, String> {
    let Some(s) = s else { return Ok(None) };
    let mut it = s.split(',');
    let f = it.next().unwrap_or_default();
    let (mut from, mut elf) = (0, None);
    for kv in it {
        match kv.split_once('=') {
            Some(("from", t)) => from = script::parse_time(t)?,
            Some(("elf", p)) => elf = Some(PathBuf::from(p)),
            _ => return Err(format!("--host-profile {s}: FILE[,from=TIME][,elf=PATH]")),
        }
    }
    Ok(Some(HostProf {
        file: f.into(),
        from,
        elf,
        counts: None,
    }))
}

// TRLC-LINKS: REQ-SIM-034
/// `dsp1` or `dsp2` of a DSP option.
fn dsp_index(d: &str) -> Option<usize> {
    match d {
        "dsp1" => Some(0),
        "dsp2" => Some(1),
        _ => None,
    }
}

// TRLC-LINKS: REQ-SIM-034
/// `OPT dspN=FILE[,from=TIME]` (`--dsp-profile`, `--spi-log`): (DSP, file, from).
fn parse_dsp_file(opt: &str, s: &str) -> Result<(usize, PathBuf, Ps), String> {
    let (d, rest) = s
        .split_once('=')
        .ok_or(format!("{opt} {s}: dspN=FILE[,from=TIME]"))?;
    let d = dsp_index(d).ok_or_else(|| format!("{opt} {s}: dsp1 or dsp2"))?;
    let (f, from) = match rest.split_once(",from=") {
        Some((f, t)) => (f, script::parse_time(t)?),
        None => (rest, 0),
    };
    Ok((d, f.into(), from))
}

// TRLC-LINKS: REQ-SIM-034
fn parse_dsp_profile(s: &str) -> Result<DspProf, String> {
    let (dsp, file, from) = parse_dsp_file("--dsp-profile", s)?;
    Ok(DspProf {
        dsp,
        file,
        from,
        prof: None,
    })
}

// ENGMODEL-LINKS: TR-SIM-RUN-RESUME, FLOW-CHECKPOINT-RESUME, IF-SNAPSHOT-FILE, DO-SNAPSHOT, EVT-RUN-RESUMED
// TRLC-LINKS: REQ-SIM-020, REQ-SIM-024
/// `--load-snapshot`: the board continues from the file; a USB/IP session in it is returned
/// for the exporter (with `--usbip`).
#[cfg(feature = "snapshot")]
fn load_snapshot(
    a: &RunArgs,
    hb: &mut HelixBoard,
) -> Result<Option<usbip::server::ExporterState>, String> {
    let Some(p) = &a.load_snapshot else {
        return Ok(None);
    };
    let data = read_file(p)?;
    let sections = hb
        .load_snapshot_with(&data)
        .map_err(|e| format!("{}: {e}", p.display()))?;
    eprintln!(
        "loaded snapshot {} at {:.6} s",
        p.display(),
        hb.now() as f64 / 1e12
    );
    let mut usb_restore = None;
    for (_, b) in sections.iter().filter(|s| s.0 == checkpoint::USB_SECTION) {
        let st =
            usbip::server::ExporterState::decode(b).map_err(|e| format!("{}: {e}", p.display()))?;
        if a.usbip.is_some() {
            usb_restore = Some(st);
        } else {
            eprintln!(
                "note: {} holds a USB/IP session; without --usbip the device stays configured with no host",
                p.display()
            );
        }
    }
    Ok(usb_restore)
}

// TRLC-LINKS: REQ-SIM-020
#[cfg(not(feature = "snapshot"))]
fn load_snapshot(
    _a: &RunArgs,
    _hb: &mut HelixBoard,
) -> Result<Option<usbip::server::ExporterState>, String> {
    Ok(None)
}

// TRLC-LINKS: REQ-SIM-034
/// `--trace-link`: both DSPs log their link-port words.
fn log_links(hb: &mut HelixBoard) {
    for d in 0..2 {
        if let Some(c) = hb.board.get_mut::<board::dsp::DspChip>(hb.ids.dsp[d]) {
            c.link_log = Some(Vec::new());
        }
    }
}

// TRLC-LINKS: REQ-SIM-034
/// `--link-slip dspN@TIME=HALVES`.
fn link_slip(hb: &mut HelixBoard, s: &str) -> Result<(), String> {
    let bad = || format!("--link-slip {s}: dspN@TIME=HALVES");
    let (d, rest) = s.split_once('@').ok_or_else(bad)?;
    let (t, n) = rest.split_once('=').ok_or_else(bad)?;
    let d = dsp_index(d).ok_or_else(bad)?;
    let t = script::parse_time(t)?;
    let n: u32 = n.parse().map_err(|_| bad())?;
    if let Some(c) = hb.board.get_mut::<board::dsp::DspChip>(hb.ids.dsp[d]) {
        c.spi_slips.push((t, n));
        c.spi_slips.sort();
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-034
/// `--spi-log dspN=FILE[,from=TIME]`: the DSP logs from TIME on.
fn spi_log(hb: &mut HelixBoard, s: &str) -> Result<(usize, PathBuf), String> {
    let (d, f, from) = parse_dsp_file("--spi-log", s)?;
    if let Some(c) = hb.board.get_mut::<board::dsp::DspChip>(hb.ids.dsp[d]) {
        c.spi_log_from = Some(from);
        c.spi_log.clear();
    }
    Ok((d, f))
}

// TRLC-LINKS: REQ-SIM-034, REQ-SIM-042
/// The link-port, eMMC and SPI logs and the link slips: switched on in the chips.
fn setup_traces(a: &RunArgs, hb: &mut HelixBoard) -> Result<Vec<(usize, PathBuf)>, String> {
    if a.trace_link.is_some() {
        log_links(hb);
    }
    for s in &a.link_slip {
        link_slip(hb, s)?;
    }
    if let Some(p) = &a.emmc_trace {
        crate::emmc_trace::start(p, a.load_snapshot.is_some(), hb)?;
    } else {
        crate::emmc_trace::none(hb);
    }
    a.spi_log.iter().map(|s| spi_log(hb, s)).collect()
}

// TRLC-LINKS: REQ-SIM-020
/// `--save-snapshot FILE[@TIME]` (REQ-SIM-020: snapshots to file).
fn parse_snap_saves(a: &RunArgs) -> Result<Vec<(Option<Ps>, PathBuf)>, String> {
    let mut v = Vec::new();
    for s in &a.save_snapshot {
        match s.rsplit_once('@') {
            Some((f, t)) => v.push((Some(script::parse_time(t)?), f.into())),
            None => v.push((None, s.into())),
        }
    }
    Ok(v)
}

// TRLC-LINKS: REQ-SIM-020
/// Snapshot options in a build without the `snapshot` feature are an error.
#[cfg(not(feature = "snapshot"))]
fn snapshot_unsupported(a: &RunArgs, saves: &[(Option<Ps>, PathBuf)]) -> Result<(), String> {
    if a.load_snapshot.is_some() || !saves.is_empty() || a.checkpoint.is_some() {
        return Err(
            "--save-snapshot/--load-snapshot/--checkpoint need a build with the `snapshot` feature"
                .into(),
        );
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-020, REQ-SIM-024, REQ-SIM-033, REQ-SIM-034
/// Fault injection, profiles, logs and snapshots, in the order the options act: a snapshot
/// restores whole chip states (trace and log switches included), so it is loaded before the
/// trace and log options, which then act on the run from the snapshot on.
fn setup_probes(
    a: &RunArgs,
    hb: &mut HelixBoard,
) -> Result<(Probes, Option<usbip::server::ExporterState>), String> {
    let emmc_cut = parse_emmc_cut(a.emmc_cut_after_writes.as_deref())?;
    let host_prof = parse_host_profile(a.host_profile.as_deref())?;
    let profiles = a
        .dsp_profile
        .iter()
        .map(|s| parse_dsp_profile(s))
        .collect::<Result<_, _>>()?;
    let restore = load_snapshot(a, hb)?;
    let bad = crate::emmc_read_error::all(&a.emmc_read_error);
    crate::emmc_read_error::apply(&bad, a.load_snapshot.is_some(), hb)?;
    a.host_opts.apply(a.load_snapshot.is_some(), hb)?;
    let spi_logs = setup_traces(a, hb)?;
    #[cfg(feature = "snapshot")]
    let snap_saves = parse_snap_saves(a)?;
    #[cfg(not(feature = "snapshot"))]
    snapshot_unsupported(a, &parse_snap_saves(a)?)?;
    let probes = Probes {
        emmc_cut,
        host_prof,
        profiles,
        spi_logs,
        record: a.host_opts.open()?,
        #[cfg(feature = "snapshot")]
        snap_saves,
        #[cfg(feature = "snapshot")]
        ckpt: a
            .checkpoint
            .as_deref()
            .map(|s| checkpoint::parse(s).map(|sp| checkpoint::Checkpointer::new(sp, hb.now())))
            .transpose()?,
    };
    if a.trace_signals.is_some() {
        hb.board.fabric.trace = Some(Vec::new());
    }
    board_notes(hb);
    Ok((probes, restore))
}

// TRLC-LINKS: REQ-SIM-080
/// Chips without a model and netlist ends on none.
fn board_notes(hb: &HelixBoard) {
    if !hb.absent.is_empty() {
        eprintln!(
            "note: no model yet for {}; those chips are absent (idle, inputs recorded)",
            hb.absent.join(", ")
        );
    }
    for n in &hb.unresolved {
        eprintln!("note: netlist end not on any model: {n}");
    }
}

// ---- audio

// TRLC-LINKS: REQ-SIM-050
/// `--audio-in JACK=FILE.wav[:CHANNEL]` (`guitar` = both guitar conversions).
fn audio_in(hb: &mut HelixBoard, spec: &str) -> Result<(), String> {
    let (jack, file) = spec
        .split_once('=')
        .ok_or(format!("--audio-in {spec}: JACK=FILE"))?;
    let (file, ch) = match file.rsplit_once(':') {
        Some((f, c)) if c.parse::<usize>().is_ok() => (f, c.parse().unwrap_or_default()),
        _ => (file, 0usize),
    };
    let pcm = Arc::new(read_wav(Path::new(file)).map_err(|e| format!("{file}: {e}"))?);
    let jacks: Vec<&str> = if jack == "guitar" {
        vec!["guitar_lo", "guitar_hi"]
    } else {
        vec![jack]
    };
    for j in jacks {
        let adc = hb.adc();
        let k = adc
            .cfg
            .jacks
            .iter()
            .position(|x| x == j)
            .ok_or(format!("unknown input jack {j}"))?;
        adc.inputs[k] = Source::File {
            pcm: pcm.clone(),
            channel: ch,
        };
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-050
/// `--audio-out JACK[,JACK...]=FILE.wav` (`main` = main_l,main_r): output indices and file.
fn audio_out(hb: &mut HelixBoard, spec: &str) -> Result<(Vec<usize>, PathBuf), String> {
    let (jacks, file) = spec
        .split_once('=')
        .ok_or(format!("--audio-out {spec}: JACK=FILE"))?;
    let names: Vec<&str> = if jacks == "main" {
        vec!["main_l", "main_r"]
    } else {
        jacks.split(',').collect()
    };
    let dac = hb.dac();
    let idx: Result<Vec<usize>, String> = names
        .iter()
        .map(|j| {
            dac.cfg
                .jacks
                .iter()
                .position(|x| x == j)
                .ok_or(format!("unknown output jack {j}"))
        })
        .collect();
    Ok((idx?, PathBuf::from(file)))
}

// TRLC-LINKS: REQ-SIM-050
/// A DAI tap `dspN:PIN=FILE`: (DSP 1-2, pin 1-20, file).
fn parse_dai(spec: &str) -> Result<(u8, u8, String), String> {
    let (pin, file) = spec
        .split_once('=')
        .ok_or(format!("{spec}: dspN:PIN=FILE"))?;
    let (d, p) = pin.split_once(':').ok_or(format!("{spec}: dspN:PIN"))?;
    let d: u8 = dsp_number(d).ok_or(format!("{spec}: dsp1 or dsp2"))?;
    let p: u8 = pin_number(p)
        .filter(|x| (1..=20).contains(x))
        .ok_or(format!("{spec}: DAI pin 1-20"))?;
    Ok((d, p, file.to_string()))
}

// TRLC-LINKS: REQ-SIM-050
/// `--dai-in dspN:PIN=FILE.wav`: slot k of the pin's frames takes channel k of the file.
fn dai_in(hb: &mut HelixBoard, spec: &str) -> Result<(), String> {
    let (d, p, file) = parse_dai(spec)?;
    let pcm = Arc::new(read_wav(Path::new(&file)).map_err(|e| format!("{file}: {e}"))?);
    let tap = hb
        .board
        .get_mut::<board::audio::DaiTap>(hb.ids.daitap)
        .unwrap();
    for k in 0..pcm.channels as usize {
        let port = board::audio::DaiTap::port(d, p).index;
        tap.sources.insert(
            (port, k),
            Source::File {
                pcm: pcm.clone(),
                channel: k,
            },
        );
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-050
fn setup_audio(a: &RunArgs, hb: &mut HelixBoard) -> Result<AudioOuts, String> {
    for spec in &a.audio_in {
        audio_in(hb, spec)?;
    }
    let outs = a
        .audio_out
        .iter()
        .map(|s| audio_out(hb, s))
        .collect::<Result<_, _>>()?;
    for spec in &a.dai_in {
        dai_in(hb, spec)?;
    }
    let dai_outs = a
        .dai_out
        .iter()
        .map(|s| parse_dai(s))
        .collect::<Result<_, _>>()?;
    Ok(AudioOuts { outs, dai_outs })
}

// ---- terminals, ports

// TRLC-LINKS: REQ-SIM-023
/// `--uart NAME=stdout|file:PATH|none`: the terminal and where its bytes go.
fn parse_uart(u: &str) -> Result<(&str, Sink), String> {
    let (name, to) = u
        .split_once('=')
        .ok_or(format!("--uart {u}: NAME=stdout|file:PATH|none"))?;
    let name = match name {
        "usart2" => "console",
        "usart3" => "linkctl",
        "uart1" => "midi",
        _ => name,
    };
    let s = match (to, to.strip_prefix("file:")) {
        ("stdout", _) => Sink::Stdout,
        ("none", _) => Sink::None,
        (_, Some(p)) => Sink::File(std::fs::File::create(p).map_err(|e| format!("{p}: {e}"))?),
        (_, None) => return Err(format!("--uart {u}")),
    };
    Ok((name, s))
}

// TRLC-LINKS: REQ-SIM-023
fn open_terminals(a: &RunArgs, hb: &HelixBoard) -> Result<Terminals, String> {
    let mut sinks: Vec<(&'static str, Sink)> = vec![
        ("console", Sink::Stdout),
        ("midi", Sink::None),
        ("linkctl", Sink::None),
    ];
    for u in &a.uart {
        let (name, s) = parse_uart(u)?;
        let slot = sinks
            .iter_mut()
            .find(|s| s.0 == name)
            .ok_or(format!("unknown terminal {name}"))?;
        slot.1 = s;
    }
    Ok(Terminals {
        ids: [hb.ids.console, hb.ids.midi, hb.ids.linkctl],
        sinks,
        tee: a.web.as_ref().map(|_| Vec::new()),
    })
}

// ENGMODEL-LINKS: TR-SIM-RUN-RESUME-SESSION, EVT-RUN-RESUMED-SESSION
// TRLC-LINKS: REQ-SIM-024, REQ-SIM-042
/// `--usbip ADDR`: the USB/IP server, continuing a restored session if there is one.
fn open_usbip(
    a: &RunArgs,
    restore: Option<usbip::server::ExporterState>,
) -> Result<Option<usbip::server::Exporter>, String> {
    if a.usbip_end.is_some() && a.usbip.is_none() && a.usbip_replay.is_none() {
        return Err("--usbip-end needs --usbip or --usbip-replay".into());
    }
    if let Some(p) = &a.usbip_replay {
        let log = read_file(p)?;
        let mut e = usbip::server::Exporter::replay(&log, usbip::server::ExportConfig::default())
            .map_err(|e| format!("--usbip-replay {}: {e}", p.display()))?;
        if let Some(p) = &a.usb_trace {
            usb_trace_to(&mut e.host, p)?;
        }
        eprintln!("USB/IP replay of {}", p.display());
        return Ok(Some(e));
    }
    let Some(addr) = &a.usbip else {
        return Ok(None);
    };
    let mut e =
        usbip::server::Exporter::bind(addr.as_str(), usbip::server::ExportConfig::default())
            .map_err(|e| format!("--usbip {addr}: {e}"))?;
    if let Some(p) = &a.usb_trace {
        usb_trace_to(&mut e.host, p)?;
    }
    if let Some(p) = &a.usbip_log {
        let f = std::fs::File::create(p).map_err(|e| format!("{}: {e}", p.display()))?;
        e.set_log(Box::new(std::io::BufWriter::new(f)))
            .map_err(|e| format!("--usbip-log {}: {e}", p.display()))?;
    }
    if let Some(st) = restore {
        let t = st.time();
        e.restore(st)?;
        eprintln!(
            "USB/IP session restored at {:.6} s (device addressed and configured, no re-enumeration)",
            t as f64 / PS_PER_S as f64
        );
    }
    eprintln!("USB/IP server on {addr} (usbip attach -r <host> -b 1-1)");
    Ok(Some(e))
}

// TRLC-LINKS: REQ-SIM-030, REQ-SIM-080
/// Host chip switches of the run.
fn configure_host(a: &RunArgs, hb: &mut HelixBoard) {
    if let Some(h) = hb.board.get_mut::<Host>(hb.ids.host) {
        h.exit_on_bkpt = a.exit_on_bkpt;
        h.ssp_burst = a.ssp_burst;
        // identity-device transactions are attributed to the core write that started them
        h.traced_pins = board::ident::HOST_PINS
            .iter()
            .filter_map(|n| board::host::host_pin(n))
            .collect();
    }
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// Scripted USB host: the port exists from the start when the script uses it.
fn scripted_usb_host(
    a: &RunArgs,
    steps: &[script::Step],
    usb: Option<&usbip::server::Exporter>,
) -> Result<Option<usbip::host::UsbHost>, String> {
    // with an exporter the port events are its host's
    let needs_host =
        |u: &script::UsbAction| usb.is_none() || crate::usbscript::port_event(u).is_none();
    let mut usb_host = steps
        .iter()
        .any(|s| matches!(&s.action, Action::Usb(u) if needs_host(u)))
        .then(|| usbip::host::UsbHost::new(usbip::host::HostConfig::default()));
    if let (Some(h), Some(p), None) = (usb_host.as_mut(), &a.usb_trace, usb) {
        usb_trace_to(h, p)?;
    }
    Ok(usb_host)
}

impl LedsOut {
    // TRLC-LINKS: REQ-SIM-018
    fn open(p: Option<&Path>) -> Result<Self, String> {
        let file = match p {
            Some(p) => Some(std::io::BufWriter::new(
                std::fs::File::create(p).map_err(|e| format!("{}: {e}", p.display()))?,
            )),
            None => None,
        };
        Ok(LedsOut {
            file,
            next: 0,
            last: Vec::new(),
        })
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Sample the LED rings every 20 ms of simulated time.
    fn sample(&mut self, hb: &mut HelixBoard) {
        let Some(f) = self.file.as_mut() else { return };
        if hb.now() >= self.next {
            self.next = hb.now() + 20 * PS_PER_MS;
            leds_sample(hb, f, &mut self.last);
        }
    }
}

// TRLC-LINKS: REQ-SIM-053
/// `dspN:PIN[:L,R]` of `--live-out`/`--live-in`.
fn parse_live(spec: &str) -> Result<(u8, u8, (usize, usize)), String> {
    let mut it = spec.split(':');
    let d: u8 = it
        .next()
        .and_then(|x| x.strip_prefix("dsp"))
        .and_then(|x| x.parse().ok())
        .ok_or(format!("{spec}: dspN:PIN[:L,R]"))?;
    let p: u8 = it
        .next()
        .and_then(pin_number)
        .ok_or(format!("{spec}: DAI pin"))?;
    let sl = match it.next() {
        Some(lr) => {
            let (l, r) = lr.split_once(',').ok_or(format!("{spec}: L,R slots"))?;
            let slot = |x: &str| x.parse().map_err(|_| format!("{spec}: slot"));
            (slot(l)?, slot(r)?)
        }
        None => (0, 1),
    };
    Ok((d, p, sl))
}

impl Front {
    // TRLC-LINKS: REQ-SIM-046, REQ-SIM-053
    /// The LED file, live audio, window and web page as asked (an error if the build lacks
    /// the feature).
    fn open(a: &RunArgs, hb: &HelixBoard) -> Result<Self, String> {
        let leds = LedsOut::open(a.leds_out.as_deref())?;
        #[cfg(feature = "live-audio")]
        let (live_outs, live_ins) = open_live(a)?;
        #[cfg(not(feature = "live-audio"))]
        if !a.live_out.is_empty() || !a.live_in.is_empty() {
            for s in a.live_out.iter().chain(&a.live_in) {
                parse_live(s)?;
            }
            return Err("--live-out/--live-in need a build with the `live-audio` feature".into());
        }
        #[cfg(feature = "window")]
        let window = a.window.then(window::Live::open).transpose()?;
        #[cfg(not(feature = "window"))]
        if a.window {
            return Err("--window needs a build with the `window` feature".into());
        }
        #[cfg(feature = "web")]
        let web = open_web(a, hb)?;
        #[cfg(not(feature = "web"))]
        if a.web.is_some() {
            return Err("--web needs a build with the `web` feature".into());
        }
        let _ = hb;
        Ok(Front {
            leds,
            #[cfg(feature = "live-audio")]
            live_outs,
            #[cfg(feature = "live-audio")]
            live_ins,
            #[cfg(feature = "window")]
            window,
            #[cfg(feature = "web")]
            web,
            #[cfg(feature = "web")]
            web_pass: WebPass {
                chunk: step_chunk(hb),
                own_leds: a.leds_out.is_none(),
            },
        })
    }
}

// TRLC-LINKS: REQ-SIM-053
#[cfg(feature = "live-audio")]
fn open_live(a: &RunArgs) -> Result<(Vec<live::LiveOut>, Vec<live::LiveIn>), String> {
    let outs = a
        .live_out
        .iter()
        .map(|s| parse_live(s).and_then(|(d, p, sl)| live::LiveOut::open(d, p, sl)))
        .collect::<Result<_, _>>()?;
    let ins = a
        .live_in
        .iter()
        .map(|s| parse_live(s).and_then(|(d, p, sl)| live::LiveIn::open(d, p, sl)))
        .collect::<Result<_, _>>()?;
    Ok((outs, ins))
}

// ENGMODEL-LINKS: FLOW-WEB-SESSION
// TRLC-LINKS: REQ-SIM-046
#[cfg(feature = "web")]
fn open_web(a: &RunArgs, hb: &HelixBoard) -> Result<Option<web::Web>, String> {
    let Some(addr) = &a.web else {
        return Ok(None);
    };
    let cfg = web::Config {
        out: web::parse_out(&a.web_out)?,
        phones: match a.web_phones.as_str() {
            "none" => None,
            s => Some(web::parse_out(s)?),
        },
        input: web::parse_input(&a.web_in)?,
        keep_tx: !a.dai_out.is_empty(),
        dsps: !a.no_dsp,
    };
    let w = web::Web::start(addr, cfg, hb)?;
    eprintln!("web: open {}", w.url());
    Ok(Some(w))
}

// TRLC-LINKS: REQ-SIM-023
/// The main loop's step: speculative spans grow up to 16 ms and never cross a call: longer
/// calls while speculating (USB, script and snapshot times still end a call early).
fn step_chunk(hb: &HelixBoard) -> Ps {
    if hb.board.speculate.is_some() {
        16 * PS_PER_MS
    } else {
        PS_PER_MS
    }
}

impl Clock {
    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-023
    /// The end of the run (the web front end runs until stopped) and the script steps still to
    /// come: from a snapshot, the steps up to its time already happened in the run that saved
    /// it (steps at a time are applied before a snapshot at that time is written).
    fn start(a: &RunArgs, hb: &HelixBoard, mut steps: Vec<script::Step>) -> Result<Self, String> {
        let end = if a.forever || a.web.is_some() {
            Ps::MAX
        } else {
            a.time
        };
        if a.load_snapshot.is_some() && hb.now() > 0 {
            let t0 = hb.now();
            let n = steps.len();
            steps.retain(|s| s.at > t0);
            if steps.len() < n {
                eprintln!(
                    "snapshot at {:.6} s: {} script steps up to that time skipped (they happened before it)",
                    t0 as f64 / PS_PER_S as f64,
                    n - steps.len()
                );
            }
        }
        if let Some(p) = &a.time_file {
            write_time_file(p, hb.now()).map_err(|e| format!("{}: {e}", p.display()))?;
        }
        Ok(Clock {
            end,
            limit: end,
            chunk: step_chunk(hb),
            steps: steps.into_iter().peekable(),
            time_written: std::time::Instant::now(),
        })
    }
}

// ---- the main loop

// TRLC-LINKS: REQ-SIM-044
fn any_halted(hb: &HelixBoard) -> bool {
    (0..hb.board.chip_count()).any(|i| hb.board.chip(i).halted())
}

// TRLC-LINKS: REQ-SIM-034
/// Trace the PCs of both host cores and count peripheral reads (`--host-profile`).
fn trace_host_pcs(h: &mut Host) -> [PcCounts; 2] {
    let c: [PcCounts; 2] = Default::default();
    for (core, cc) in [&mut h.m4, &mut h.m0].into_iter().zip(c.iter()) {
        let cc = cc.clone();
        core.cpu
            .set_trace(Some(Box::new(move |r: &armv7m::TraceRec| {
                *cc.lock().unwrap().entry(r.pc).or_default() += 1;
            })));
    }
    h.mem.mmio_reads = Some(Default::default());
    c
}

// ENGMODEL-LINKS: TR-CKPT-SAVE, EVT-CHECKPOINT-DUE
// TRLC-LINKS: REQ-SIM-020, REQ-SIM-024
/// Write a due checkpoint and report it.
#[cfg(feature = "snapshot")]
fn save_checkpoint_noted(hb: &HelixBoard, st: Option<&usbip::server::ExporterState>, p: &Path) {
    match crate::save_checkpoint_file(hb, st, p) {
        Ok(()) => eprintln!(
            "saved checkpoint {} at {:.6} s",
            p.display(),
            hb.now() as f64 / PS_PER_S as f64
        ),
        Err(e) => eprintln!("error: checkpoint not saved: {e}"),
    }
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// Run the USB host port up to now when it has something due.
fn advance_usb_port(
    hb: &mut HelixBoard,
    next: Option<Ps>,
    f: &mut dyn FnMut(Ps, &mut dyn sim_core::usb::UsbDevicePort),
) {
    if next.is_none_or(|u| u > hb.now()) {
        return;
    }
    let now = hb.now();
    hb.board.with_chip(hb.ids.host, |c, _| {
        if let Some(h) = c.as_any_mut().downcast_mut::<Host>() {
            h.with_usb0(|port| f(now, port));
        }
    });
}

// TRLC-LINKS: REQ-SIM-023
/// A script line acting on the board (inputs, faults); an error is reported with the line.
fn apply_action(hb: &mut HelixBoard, action: &Action, line: usize) {
    if let Err(e) = hb.apply(action) {
        eprintln!("inputs line {line}: {e}");
    }
}

// TRLC-LINKS: REQ-SIM-018, REQ-SIM-023, REQ-SIM-045
/// `leds FILE` and `screenshot FILE` script lines.
fn script_output(hb: &mut HelixBoard, action: &Action, line: usize) {
    match action {
        Action::Leds { path } => {
            let json = leds_json(hb);
            if let Err(e) = std::fs::write(path, json) {
                eprintln!("inputs line {line}: {path}: {e}");
            }
        }
        Action::Screenshot { path } => {
            if let Err(e) = screenshot(hb, Path::new(path)) {
                eprintln!("inputs line {line}: {e}");
            }
        }
        _ => {}
    }
}

impl Session<'_> {
    // ENGMODEL-LINKS: TR-SIM-RUN-STOP, EVT-STOP-REQUEST
    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-023
    /// Run until the end time, a stop, or the end of the script.
    fn main_loop(&mut self) -> Result<(), String> {
        while self.hb.now() < self.clock.end {
            if self.pass()? == Flow::Stop {
                break;
            }
        }
        Ok(())
    }

    // ENGMODEL-LINKS: TR-SIM-RUN-STOP, EVT-STOP-REQUEST, TR-SIM-RUN-HALTED-STOP
    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-023, REQ-SIM-044, REQ-SIM-046
    /// One pass of the main loop: the holds (USB/IP client, debugger, paused page), then a step
    /// of the board and what follows it.
    fn pass(&mut self) -> Result<Flow, String> {
        if STOP.load(std::sync::atomic::Ordering::SeqCst) {
            eprintln!(
                "stopping on signal at {:.6} s",
                self.hb.now() as f64 / PS_PER_S as f64
            );
            return Ok(Flow::Stop);
        }
        if self.usb_hold() {
            return Ok(Flow::Next);
        }
        // REQ-SIM-020: checkpoints between board steps, at a USB-quiet point
        #[cfg(feature = "snapshot")]
        self.checkpoint_if_due();
        if self.debugger_holds() {
            return Ok(Flow::Next);
        }
        // REQ-SIM-046: time stands while the page pauses; the checks above still run
        #[cfg(feature = "web")]
        if let Some(w) = self.front.web.as_mut().filter(|w| w.paused()) {
            self.front.web_pass.run(w, &mut self.hb, &mut self.terms);
            return Ok(Flow::Next);
        }
        let t = self.step_target()?;
        self.hb.board.run_until(t);
        Ok(self.after_step())
    }

    // ENGMODEL-LINKS: STATE-RUN-USB-HOLD, TR-SIM-RUN-HOLD-STOP, TR-SIM-RUN-CLIENT-BACK, EVT-USBIP-IMPORT
    // TRLC-LINKS: REQ-SIM-024
    /// Resumed from a checkpoint taken during a USB/IP session: simulated time waits until
    /// the client has imported again, so the session goes on where it was saved.
    fn usb_hold(&mut self) -> bool {
        let Some(e) = self.ports.usb.as_mut().filter(|e| e.waiting_for_client()) else {
            return false;
        };
        if !self.ports.hold_noted {
            self.ports.hold_noted = true;
            eprintln!(
                "waiting at {:.6} s for the USB/IP client to import again (checkpoint taken during a session)",
                self.hb.now() as f64 / PS_PER_S as f64
            );
        }
        self.hb.board.with_chip(self.hb.ids.host, |c, _| {
            if let Some(h) = c.as_any_mut().downcast_mut::<Host>() {
                h.with_usb0(|port| e.poll_inputs(port));
            }
        });
        std::thread::sleep(std::time::Duration::from_millis(2));
        true
    }

    // ENGMODEL-LINKS: SM-SIM-CHECKPOINT, TR-CKPT-SAVE, TR-CKPT-DEFER, TR-CKPT-SAVE-DEFERRED
    // ENGMODEL-LINKS: EVT-CHECKPOINT-DUE, EVT-USB-TRANSFER-END
    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-024
    #[cfg(feature = "snapshot")]
    fn checkpoint_if_due(&mut self) {
        let now = self.hb.now();
        let Some(ck) = self.probes.ckpt.as_mut() else {
            return;
        };
        if !ck.due(now) {
            return;
        }
        let usb_state = match &self.ports.usb {
            Some(e) => e.state().map(Some),
            None => Some(None),
        };
        match usb_state {
            Some(st) => {
                #[cfg(feature = "snapshot")]
                crate::emmc_trace::snapshot(&mut self.hb);
                save_checkpoint_noted(&self.hb, st.as_ref(), &ck.spec.path.clone());
                ck.saved(now);
            }
            None => {
                if let Some(n) = ck.deferred(now) {
                    eprintln!("note: {n}");
                }
            }
        }
    }

    // ENGMODEL-LINKS: STATE-HALTED, TR-SIM-RUN-DEBUG-STOP, EVT-DEBUG-STOP, TR-SIM-RUN-UNIMPL-HOLD
    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    /// Serve the GDB ports; REQ-SIM-044: the whole board waits while a debugger holds a core.
    fn debugger_holds(&mut self) -> bool {
        if self.ports.gdb.is_empty() {
            return false;
        }
        self.ports.gdb.service(&mut self.hb);
        let halted = any_halted(&self.hb);
        if self.ports.gdb.attached() && halted {
            std::thread::sleep(std::time::Duration::from_millis(2));
            return true;
        }
        false
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-023, REQ-SIM-033, REQ-SIM-060
    /// Where the next board step ends: a chunk on, cut short by the next fault, snapshot,
    /// script step, USB event or profile start.
    fn step_target(&mut self) -> Result<Ps, String> {
        let now = self.hb.now();
        let mut t = (now + self.clock.chunk).min(self.clock.end);
        if let Some((_, from)) = self.probes.emmc_cut.filter(|c| c.1 > now) {
            t = t.min(from);
        }
        #[cfg(feature = "snapshot")]
        {
            t = self.snapshots_due(t)?;
        }
        if let Some(s) = self.clock.steps.peek() {
            t = t.min(s.at.max(now));
        }
        let usb = [
            self.ports.usb.as_ref().and_then(|e| e.next_event()),
            self.ports.usb_host.as_ref().and_then(|h| h.next_event()),
        ];
        for u in usb.into_iter().flatten() {
            t = t.min(u.max(now + 1));
        }
        t = self.attach_host_profile(t);
        Ok(self.attach_dsp_profiles(t))
    }

    // TRLC-LINKS: REQ-SIM-020
    /// Write the snapshots due by now; the step ends at the next one.
    #[cfg(feature = "snapshot")]
    fn snapshots_due(&mut self, mut t: Ps) -> Result<Ps, String> {
        let now = self.hb.now();
        if self
            .probes
            .snap_saves
            .iter()
            .any(|s| s.0.is_some_and(|x| x <= now))
        {
            crate::emmc_trace::snapshot(&mut self.hb);
        }
        let timed = self
            .probes
            .snap_saves
            .iter_mut()
            .filter_map(|(at, p)| at.as_mut().map(|x| (x, p)));
        for (x, p) in timed {
            if *x <= now {
                crate::save_snapshot_file(&self.hb, p)?;
                *x = Ps::MAX;
            } else {
                t = t.min(*x);
            }
        }
        Ok(t)
    }

    // TRLC-LINKS: REQ-SIM-034
    /// Start the host profile at its time; the step ends there.
    fn attach_host_profile(&mut self, t: Ps) -> Ps {
        let Some(hp) = self
            .probes
            .host_prof
            .as_mut()
            .filter(|p| p.counts.is_none())
        else {
            return t;
        };
        if hp.from > self.hb.now() {
            return t.min(hp.from);
        }
        if let Some(h) = self.hb.board.get_mut::<Host>(self.hb.ids.host) {
            hp.counts = Some(trace_host_pcs(h));
        }
        t
    }

    // TRLC-LINKS: REQ-SIM-034
    /// Start the DSP profiles at their times; the step ends at the next one.
    fn attach_dsp_profiles(&mut self, mut t: Ps) -> Ps {
        let now = self.hb.now();
        for p in self.probes.profiles.iter_mut().filter(|p| p.prof.is_none()) {
            if p.from > now {
                t = t.min(p.from);
            } else if let Some(c) = self
                .hb
                .board
                .get_mut::<board::dsp::DspChip>(self.hb.ids.dsp[p.dsp])
            {
                p.prof = Some(sharc::profile::Profiler::attach(&mut c.sharc, None, None));
            }
        }
        t
    }

    // ENGMODEL-LINKS: STATE-RUN-POWER-CUT, TR-SIM-RUN-POWER-CUT, EVT-POWER-CUT
    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-033
    /// After a board step: time file, eMMC power cut, USB, script, host output, front ends.
    fn after_step(&mut self) -> Flow {
        self.update_time_file();
        if self.verdict.as_mut().is_some_and(|v| v.step(&mut self.hb)) {
            return Flow::Stop;
        }
        if let Some((n, _)) = self.probes.emmc_cut.filter(|c| self.hb.now() >= c.1) {
            let _ = self
                .hb
                .apply(&Action::Emmc(script::EmmcFault::CutAfterWrites(n)));
            self.probes.emmc_cut = None;
        }
        let cut = self
            .hb
            .board
            .get::<Host>(self.hb.ids.host)
            .is_some_and(|h| h.emmc_faults.cut);
        if cut {
            power_cut_now(&mut self.hb);
            return Flow::Stop;
        }
        self.advance_usb();
        self.end_after_session();
        if self.apply_steps() == Flow::Stop || self.host_output() == Flow::Stop {
            return Flow::Stop;
        }
        self.front_ends()
    }

    // TRLC-LINKS: REQ-SIM-023
    /// `--time-file` about every 100 ms of wall time; a failed write is retried at the next
    /// interval (an output only).
    fn update_time_file(&mut self) {
        let Some(p) = &self.a.time_file else { return };
        if self.clock.time_written.elapsed() >= std::time::Duration::from_millis(100) {
            let _ = write_time_file(p, self.hb.now());
            self.clock.time_written = std::time::Instant::now();
        }
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
    /// `--usbip-end`: the run ends this long after the last session was closed; while one is
    /// open, by `--time` alone.
    fn end_after_session(&mut self) {
        let (Some(after), Some(e)) = (self.a.usbip_end, self.ports.usb.as_ref()) else {
            return;
        };
        let closed = e.session_closed();
        let end = closed.map_or(self.clock.limit, |t| {
            t.saturating_add(after).min(self.clock.limit)
        });
        if end == self.clock.end {
            return;
        }
        self.clock.end = end;
        let s = |t: Ps| t as f64 / PS_PER_S as f64;
        match closed {
            Some(t) => eprintln!(
                "usbip-end: session closed at {:.9} s, the run ends at {:.9} s",
                s(t),
                s(end)
            ),
            None => eprintln!("usbip-end: a client opened a new session"),
        }
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// Keep the scripted host's port alive between requests (SOFs, suspend/resume), then the
    /// USB/IP exporter's.
    fn advance_usb(&mut self) {
        if let Some(uh) = self.ports.usb_host.as_mut() {
            let next = uh.next_event();
            advance_usb_port(&mut self.hb, next, &mut |now, port| uh.advance(now, port));
            if next.is_some_and(|u| u <= self.hb.now()) {
                let _ = uh.take_completions();
            }
            self.injections.port_events(uh.take_fired());
        }
        if let Some(e) = self.ports.usb.as_mut() {
            let next = e.next_event();
            advance_usb_port(&mut self.hb, next, &mut |now, port| e.advance(now, port));
            self.injections.port_events(e.take_port_events());
        }
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-033
    /// Apply the script steps due by now (a scripted USB request advances the time).
    fn apply_steps(&mut self) -> Flow {
        while let Some(s) = self.clock.steps.next_if(|s| s.at <= self.hb.now()) {
            match &s.action {
                Action::Stop => return Flow::Stop,
                Action::PowerCut => {
                    self.injections.step(&s, true);
                    power_cut_now(&mut self.hb);
                    return Flow::Stop;
                }
                Action::Usb(u) => self.scripted_usb(u, &s),
                Action::Leds { .. } | Action::Screenshot { .. } => {
                    script_output(&mut self.hb, &s.action, s.line)
                }
                other => apply_action(&mut self.hb, other, s.line),
            }
        }
        Flow::Next
    }

    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn scripted_usb(&mut self, u: &script::UsbAction, s: &script::Step) {
        if let (Some(e), Some((f, delay))) = (&mut self.ports.usb, crate::usbscript::port_event(u))
        {
            e.host.arm(self.hb.now() + delay, f);
            return;
        }
        let h = self.ports.usb_host.as_mut().expect("usb host");
        let world = UsbWorld {
            hb: &mut self.hb,
            term: &mut self.terms,
            stop: &STOP,
        };
        // the cable goes at once, the other port events when they are due
        let cable = match u {
            script::UsbAction::Port { .. } => None,
            _ => crate::usbscript::port_event(u).map(|(f, _)| (f, h.meets(f))),
        };
        let r = usb_action(world, h, u);
        let done = cable.map(|(f, meets)| (self.hb.now(), f, meets && r.is_ok()));
        self.injections.port_events(done.into_iter().collect());
        match r {
            Ok(m) => eprintln!("{:.6} s usb: {m}", self.hb.now() as f64 / PS_PER_S as f64),
            Err(e) => eprintln!("inputs line {}: usb: {e}", s.line),
        }
    }

    // TRLC-LINKS: REQ-SIM-042
    /// The account of the injected faults, for the end of the run.
    pub(crate) fn report_injections(&mut self) {
        let hosts = [
            self.ports.usb_host.as_ref(),
            self.ports.usb.as_ref().map(|e| &e.host),
        ];
        for h in hosts.into_iter().flatten() {
            self.injections.not_due(h.armed());
        }
        if let Some((n, at)) = self.probes.emmc_cut {
            let what = format!("--emmc-cut-after-writes {n}: the run did not reach {at} ps");
            self.injections
                .add(board::injections::Outcome::once(what, false));
        }
        self.injections.not_reached(self.clock.steps.by_ref());
        for l in self.injections.report(&self.hb) {
            eprintln!("{l}");
        }
    }

    // TRLC-LINKS: REQ-SIM-041, REQ-SIM-042
    /// Events, accesses and machine states of the host; a record that cannot be written ends the
    /// run's claim to be complete, so it fails.
    pub(crate) fn record(&mut self) {
        self.host_image.look(self.a, &mut self.hb);
        let news = self.misuse.news(&self.hb);
        if let Err(e) = self.probes.record.drain(&mut self.hb, news) {
            eprintln!("{e}");
            self.code = ExitCode::FAILURE;
        }
    }

    // ENGMODEL-LINKS: TR-SIM-RUN-CORE-STOP
    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-030, REQ-SIM-048
    /// Terminal bytes, semihosting output, and the host's exit (semihosting or BKPT).
    fn host_output(&mut self) -> Flow {
        self.terms.drain(&mut self.hb);
        self.record();
        let Some(h) = self.hb.board.get_mut::<Host>(self.hb.ids.host) else {
            return Flow::Next;
        };
        let out = std::mem::take(&mut h.semihost_out);
        if !out.is_empty() {
            let mut o = std::io::stdout().lock();
            let _ = o.write_all(&out);
            let _ = o.flush();
        }
        let Some(c) = h.exit_code else {
            return Flow::Next;
        };
        eprintln!("host: exit {c}");
        self.code = ExitCode::from(c.clamp(0, 255) as u8);
        Flow::Stop
    }

    // ENGMODEL-LINKS: TR-SIM-RUN-UNIMPL-STOP, STATE-STOPPED-UNIMPL, EVT-UNIMPL-ACCESS
    // ENGMODEL-LINKS: TR-SIM-RUN-UNIMPL-DETACH, EVT-GDB-DETACH
    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-046, REQ-SIM-053
    /// Live audio, window, web page, LED file; a halted core with no debugger ends the run
    /// (exit code 3).
    fn front_ends(&mut self) -> Flow {
        #[cfg(feature = "live-audio")]
        self.pump_live();
        #[cfg(feature = "window")]
        if !self.window_update() {
            return Flow::Stop;
        }
        #[cfg(feature = "web")]
        if let Some(w) = self.front.web.as_mut() {
            self.front.web_pass.run(w, &mut self.hb, &mut self.terms);
        }
        self.front.leds.sample(&mut self.hb);
        if !self.ports.gdb.attached() && any_halted(&self.hb) {
            self.code = ExitCode::from(3);
            return Flow::Stop;
        }
        Flow::Next
    }

    // TRLC-LINKS: REQ-SIM-053
    #[cfg(feature = "live-audio")]
    fn pump_live(&mut self) {
        for o in self.front.live_outs.iter_mut() {
            o.pump(&self.hb);
        }
        for i in self.front.live_ins.iter_mut() {
            i.pump(&mut self.hb);
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// The live window; false when it was closed.
    #[cfg(feature = "window")]
    fn window_update(&mut self) -> bool {
        let Some(w) = self.front.window.as_mut() else {
            return true;
        };
        let leds = self
            .a
            .leds_out
            .is_none()
            .then(|| crate::leds_now(&mut self.hb));
        w.update(&mut self.hb, leds)
    }
}
