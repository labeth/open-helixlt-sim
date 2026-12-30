// ENGMODEL-OWNER-UNIT: FU-CLI
//! `helixlt-sim`: command line of the Helix LT simulator.
//!
//! - `info PACKAGE`: list the records of an update package (spec 01).
//! - `mkemmc PACKAGE -o IMAGE`: write an eMMC image in the factory layout (spec 09 §2.1).
//! - `emmc-cut ...`: the eMMC image a power cut during a logged block write leaves (`emmc_cut`).
//! - `emmc-materialise ...`: the full image of an eMMC image delta (`emmc_delta`).
//! - `run ...`: assemble the board, load firmware, run for a time or forever, with audio files,
//!   scripted inputs, consoles, screenshots and statistics.

#[cfg(feature = "snapshot")]
mod checkpoint;
mod compare;
mod debug;
mod emmc_cut;
mod emmc_delta;
mod emmc_read_error;
mod emmc_trace;
mod host_image;
mod hostopts;
mod injections;
#[cfg(feature = "live-audio")]
mod live;
mod misuse;
mod pins;
mod report;
mod run;
mod span_io;
mod stomp_dsp;
mod stomp_run;
mod usbscript;
mod verdict;
#[cfg(feature = "web")]
mod web;
#[cfg(feature = "window")]
mod window;

use board::image;
use board::package::Package;
use board::script;
use board::storage;
use clap::{Args, Parser, Subcommand};
use sim_core::{Ps, PS_PER_S};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

#[derive(Parser)]
#[command(
    name = "helixlt-sim",
    version,
    about = "Simulator of the Helix LT hardware"
)]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// List the records of an update package.
    Info { package: PathBuf },
    /// Write an eMMC image holding every record of a package in the factory layout.
    Mkemmc {
        package: PathBuf,
        #[arg(short, long)]
        output: PathBuf,
        /// Device size in sectors (default 0x760000).
        #[arg(long, value_parser = parse_u64)]
        sectors: Option<u64>,
        /// Also fill the user-data volumes from the package's factory records, as a unit has
        /// them after its first start (spec 09 §2.2 factory reset).
        #[arg(long = "user-data")]
        user_data: bool,
    },
    /// Run the board.
    Run(Box<RunArgs>),
    /// Rebuild the eMMC image a power cut during block write N of a logged run leaves
    /// (`run --emmc-write-log`), or list a write log.
    EmmcCut(emmc_cut::CutArgs),
    /// Write the full eMMC image of an image delta (`run --emmc-out-delta`, `emmc-cut
    /// --out-delta`) and check its hash against the delta.
    EmmcMaterialise(emmc_delta::MaterialiseArgs),
    /// Compare what two runs wrote: two files, or two directories file by file. Names the first
    /// difference of each and fails if there is one. The commit of the simulator, which its log
    /// and the write log name, may differ.
    Compare(compare::CompareArgs),
    /// Run the HX Stomp Stage (a) DSP-only simulator (single ADSP-21469 with host stand-in).
    StompDsp(stomp_dsp::StompDspArgs),
    /// Run the HX Stomp Stage (b)/(c) full simulator (LPC4350 host + single ADSP-21469 DSP).
    Stomp(stomp_run::StompRunArgs),
}

#[derive(Args, Debug)]
struct RunArgs {
    /// Update package: its records are placed on the eMMC (spec 09) and booted.
    #[arg(long)]
    package: Option<PathBuf>,
    /// eMMC image (raw, as written by `mkemmc`); never modified (copy-on-write).
    #[arg(long)]
    emmc: Option<PathBuf>,
    /// Start from the image delta FILE over the --emmc base instead of the base itself
    /// (`--emmc-out-delta`, `emmc-cut --out-delta`); format in the user guide.
    #[arg(long = "emmc-delta", requires = "emmc")]
    emmc_delta: Option<PathBuf>,
    /// Host firmware: ELF, or a spec 02 §4.1 image. Replaces record 0 of the package.
    #[arg(long)]
    host: Option<PathBuf>,
    /// SPIFI NOR flash image: boot through the LPC4350 boot ROM from SPIFI (an own resident
    /// loader) instead of the built-in loader model.
    #[arg(long)]
    spifi: Option<PathBuf>,
    /// Separate M0 image (ELF or raw at 0x20000000).
    #[arg(long)]
    m0: Option<PathBuf>,
    /// Panel firmware: raw flash image, spec 06 §2.1 image, or ELF.
    #[arg(long)]
    panel: Option<PathBuf>,
    /// DSP boot stream (spec 03 §3.1) for both DSPs. The board does not boot it: the host
    /// firmware does, from wherever it takes its stream (eMMC record 2 or an embedded copy);
    /// the file's size and CRC-32 are printed at start so a mismatch is visible.
    #[arg(long)]
    dsp: Option<PathBuf>,
    #[arg(long)]
    dsp1: Option<PathBuf>,
    #[arg(long)]
    dsp2: Option<PathBuf>,
    /// Simulated time to run: 2s, 500ms, ...
    #[arg(long, default_value = "1s", value_parser = script::parse_time)]
    time: Ps,
    /// Run until interrupted.
    #[arg(long)]
    forever: bool,
    /// Scripted inputs (see `board::script`).
    #[arg(long)]
    inputs: Option<PathBuf>,
    /// Audio input: JACK=FILE.wav[:CHANNEL] (jacks: aux, mic, return1-4, guitar_lo, guitar_hi,
    /// spdif_in_l, spdif_in_r; `guitar` = both guitar conversions).
    #[arg(long = "audio-in")]
    audio_in: Vec<String>,
    /// Audio output: JACK[,JACK...]=FILE.wav (jacks: send1-4, xlr_l/r, main_l/r, phones_l/r,
    /// spdif_out_l/r; `main` = main_l,main_r).
    #[arg(long = "audio-out")]
    audio_out: Vec<String>,
    /// Audio into a DSP DAI pin (the converter wiring is not in the specs): dspN:PIN=FILE.wav;
    /// slot k of the pin's frames takes channel k of the file.
    #[arg(long = "dai-in")]
    dai_in: Vec<String>,
    /// Record what a DSP transmits on a DAI pin: dspN:PIN=FILE.wav (all slots as channels).
    /// The report tells when: a line `FILE.wav: frames from S s: N` for each piece without a pause.
    #[arg(long = "dai-out")]
    dai_out: Vec<String>,
    /// Panel LED ring states: one line per change, `time_s led c0 c1 c2` with the colour
    /// channels as duty 0.000-1.000 (sampled every 20 ms of simulated time).
    #[arg(long = "leds-out")]
    leds_out: Option<PathBuf>,
    /// MIDI DIN out (UART1 TX) with times: `time_s hexbyte` per byte.
    #[arg(long = "midi-out")]
    midi_out: Option<PathBuf>,
    /// Write the eMMC user area (base image plus everything written) to this file at exit.
    #[arg(long = "emmc-out")]
    emmc_out: Option<PathBuf>,
    /// Write the eMMC user area at exit as an image delta against the --emmc base: only the
    /// sectors that differ from it (`emmc-materialise` writes the full image).
    #[arg(long = "emmc-out-delta", requires = "emmc")]
    emmc_out_delta: Option<PathBuf>,
    /// Exchange DMA-driven SSP link frames with the DSPs a descriptor at a time (faster: the
    /// DSP runs ahead of the board by up to one descriptor). Shown equal to per-frame exchange
    /// for DMA-fed DSP slaves only; off by default.
    #[arg(long = "ssp-burst")]
    ssp_burst: bool,
    /// Per-frame exchange (the default; kept for scripts written while burst was the default).
    #[arg(long = "no-ssp-burst", hide = true)]
    _no_ssp_burst: bool,
    /// Leave the DSPs out (absent): much faster for host-only firmware tests.
    #[arg(long = "no-dsp")]
    no_dsp: bool,
    /// Play two slots of a DSP DAI pin live: dspN:PIN[:L,R] (feature `live-audio`).
    #[arg(long = "live-out")]
    live_out: Vec<String>,
    /// Feed the default audio input into two slots of a DSP DAI pin: dspN:PIN[:L,R].
    #[arg(long = "live-in")]
    live_in: Vec<String>,
    /// Open a live window: LCD and panel LEDs; keys/mouse drive footswitches, panel switches
    /// and encoders (needs the `window` feature).
    #[arg(long)]
    window: bool,
    /// Serve the web front end at ADDR (default 127.0.0.1:8080; feature `web`): LCD, LEDs and
    /// a drawn panel driving the inputs, main/phones audio, an instrument into the guitar
    /// input. Runs until stopped (Ctrl-C), held to real time.
    #[arg(long, num_args = 0..=1, default_missing_value = "127.0.0.1:8080", value_name = "ADDR")]
    web: Option<String>,
    /// Web audio: main outputs as dspN:PIN:L,R (default dsp2:P18:6,7, the 1/4" outputs).
    #[arg(long = "web-out", default_value = "dsp2:P18:6,7")]
    web_out: String,
    /// Web audio: phones as dspN:PIN:L,R (default dsp2:P20:0,1), or `none`.
    #[arg(long = "web-phones", default_value = "dsp2:P20:0,1")]
    web_phones: String,
    /// Where the page's instrument goes: DAI slots dspN:PIN:S[,S] (default dsp1:P13:6,7, the
    /// guitar inputs) or input converter jacks (`guitar`, `aux`, ..., as for --audio-in).
    #[arg(long = "web-in", default_value = "dsp1:P13:6,7")]
    web_in: String,
    /// Power cut when N more eMMC blocks have been written after TIME (default 0): N[@TIME].
    /// Those N blocks land; the next block and all later ones are lost, and no command
    /// reaches the card after the cut. With --emmc-out the next run boots from what survived.
    #[arg(long = "emmc-cut-after-writes")]
    emmc_cut_after_writes: Option<String>,
    /// eMMC sectors that return an uncorrectable read error:
    /// LBA[+COUNT]:heal|stuck[:timeout|timeout-tran|crc] (repeatable). `heal`: a successful write or erase makes a sector readable again, as cards
    /// that remap on write do; `stuck`: it stays unreadable. `timeout` (default): the card sends
    /// no data and waits for CMD12; `timeout-tran`: it sends no data and ends the read by
    /// itself; `crc`: the block arrives with a bad CRC. All set
    /// DEVICE_ECC_FAILED in the next response. `@FILE`: a SPEC in each line. Named in the
    /// `run-config:` line.
    #[arg(long = "emmc-read-error", value_name = "SPEC", value_parser = emmc_read_error::parse_given)]
    emmc_read_error: Vec<emmc_read_error::Given>,
    /// Log every eMMC block write that reaches the card (seq, time, LBA, data) and every
    /// erase to FILE, for offline power-cut images (`emmc-cut`); format in the user guide.
    #[arg(long = "emmc-write-log")]
    emmc_write_log: Option<PathBuf>,
    /// Profile the host cores from TIME: instructions per PC and per function (symbols from the
    /// ELF given with elf=, e.g. the host firmware's), and peripheral register reads per
    /// address: FILE[,from=TIME][,elf=PATH]. Slows the host while active.
    #[arg(long = "host-profile")]
    host_profile: Option<String>,
    /// Profile a DSP core (sharc profiler: cycles per PC/loop, stall breakdown) from TIME and
    /// write the report at the end: dspN=FILE[,from=TIME].
    #[arg(long = "dsp-profile")]
    dsp_profile: Vec<String>,
    /// Log the link-port words between the DSPs (spec 03 §5): `time_ps dspN.LPk word accepted`
    /// (hex word; accepted 0 = the receiver refused it), written at the end of the run.
    #[arg(long = "trace-link")]
    trace_link: Option<PathBuf>,
    /// Test injection: at TIME, DSP N's SPI slave sees HALVES extra 16-bit exchanges (MOSI 0,
    /// their MISO dropped), shifting its word phase: dspN@TIME=HALVES (repeatable).
    #[arg(long = "link-slip")]
    link_slip: Vec<String>,
    /// Trace every command that reaches the card and every read of it, to FILE as the run goes:
    /// `time_ps CMDn arg blocks resp hash [area=NAME] [failed=N first=K]`; the loader model's
    /// reads, `time_ps LOADER lba blocks ok|failed hash`; the simulator's own, `time_ps SIM lba
    /// blocks ok - what=PURPOSE`. The last line `end commands=N` is there only if nothing is
    /// missing. Format in the user guide.
    #[arg(long = "emmc-trace")]
    emmc_trace: Option<PathBuf>,
    /// Trace every USB packet between the device and its host, the USB/IP exporter or the
    /// scripted USB host (`usb` script lines), with simulated times (SOFs left out): text, or
    /// a Wireshark capture if FILE ends in .pcap.
    #[arg(long = "usb-trace")]
    usb_trace: Option<PathBuf>,
    /// Write the simulated time to FILE (seconds, one line) about every 100 ms of wall time and
    /// at the end of the run, replacing the file atomically, so a tool driving the board can
    /// wait on simulated time. Only an output: it never changes the run.
    #[arg(long = "time-file")]
    time_file: Option<PathBuf>,
    /// Log every host<->DSP SPI exchange of a DSP: dspN=FILE[,from=TIME]; lines
    /// `time_ps mosi miso` (hex), written at the end of the run; chip-select edges appear as
    /// `time_ps ffff000L ffff000L` (L = new level).
    #[arg(long = "spi-log")]
    spi_log: Vec<String>,
    /// Save the whole board to FILE at the end of the run, or at a time: FILE[@TIME]
    /// (feature `snapshot`).
    #[arg(long = "save-snapshot")]
    save_snapshot: Vec<String>,
    /// Start from a snapshot file saved by a run with the same firmware and options
    /// (feature `snapshot`); --time stays absolute.
    #[arg(long = "load-snapshot")]
    load_snapshot: Option<PathBuf>,
    /// Crash-safe checkpoints for long runs: FILE[,every=TIME] (feature `snapshot`). The whole
    /// board, and with --usbip the USB/IP session, is saved to FILE every TIME of simulated time
    /// and whenever FILE.request appears or the process gets SIGUSR1 (FILE.request is removed
    /// once saved). Written atomically (FILE.tmp, fsync, rename), the previous one kept as
    /// FILE.prev; each save prints `saved checkpoint FILE at T s` on stderr. With --usbip a
    /// checkpoint waits for a point where no USB transfer is in flight. Resume with
    /// --load-snapshot FILE (same firmware and options); a run resumed from a checkpoint taken
    /// during a USB/IP session holds simulated time until the client imports again, then the
    /// session continues without re-enumeration.
    #[arg(long)]
    checkpoint: Option<String>,
    /// Write the LCD frame at the end of the run.
    #[arg(long = "lcd-png")]
    lcd_png: Option<PathBuf>,
    /// Terminal routing: console=stdout|file:PATH|none (also midi, linkctl).
    #[arg(long)]
    uart: Vec<String>,
    /// GDB ports: m4=3333,m0=3334,panel=3335,dsp1=3336,dsp2=3337.
    #[arg(long)]
    gdb: Option<String>,
    /// USB/IP server address (e.g. 127.0.0.1:3240).
    #[arg(long)]
    usbip: Option<String>,
    /// Record every USB/IP input (client connect, command, unlink, close) with the simulated
    /// time it was applied at to FILE, so that the session can be run again without a client
    /// (`--usbip-replay`).
    #[arg(long = "usbip-log", requires = "usbip")]
    usbip_log: Option<PathBuf>,
    /// Replay a log written with `--usbip-log` instead of serving a socket: every input is
    /// applied at its recorded simulated time (the replies are dropped), so a USB/IP session
    /// can be repeated exactly, e.g. to compare two simulator builds.
    #[arg(long = "usbip-replay", conflicts_with = "usbip")]
    usbip_replay: Option<PathBuf>,
    /// End the run this much simulated time after the client closed its USB/IP session (with
    /// --usbip or --usbip-replay), as --time ends one; the earlier of the two counts. A client
    /// that comes before that time is over opens a new session: the time runs from its close.
    #[arg(long = "usbip-end", value_name = "TIME", value_parser = script::parse_time, conflicts_with = "load_snapshot")]
    usbip_end: Option<Ps>,
    /// Stop with exit code 128+imm on a BKPT other than semihosting.
    #[arg(long = "exit-on-bkpt")]
    exit_on_bkpt: bool,
    /// Quantum in µs (default 1).
    #[arg(long, default_value_t = 1)]
    quantum_us: u64,
    /// Which DSP's serial port the host I2S0 reaches (spec 05 §3.3 leaves it open).
    #[arg(long = "i2s0-dsp", default_value_t = 1)]
    i2s0_dsp: u8,
    /// DAI pins of that DSP for I2S0 data: TX,RX (DSP -> host, host -> DSP), as the DSP firmware
    /// routes them; without them the I2S0 link is not connected.
    #[arg(long = "i2s0-pins")]
    i2s0_pins: Option<String>,
    /// Write the I2S0 words both ways: `time_ps d2h|h2d w0 .. w7` (hex).
    #[arg(long = "trace-i2s0")]
    trace_i2s0: Option<PathBuf>,
    /// DSP DPI pin straps, replacing the default (DSP 1 DPI14 low): dspN:PIN=0|1, repeatable;
    /// `none` for no straps.
    #[arg(long = "dsp-strap")]
    dsp_strap: Vec<String>,
    /// Strict timing everywhere (the reference mode; slower): DSP link ports in exact lockstep
    /// (one link word apart instead of four). Use it for validation before writing to a unit.
    #[arg(long)]
    exact: bool,
    /// With --exact, opt-in: speculative longer spans, each run again at 100 ns if anything in
    /// it was late (the same "0 late" guarantee, faster where chips rarely talk). Q,SPAN in µs
    /// (default 10,1000). Byte-identical to plain --exact (user guide §3); if a check ever finds
    /// a difference, plain --exact is the reference.
    #[arg(
        long = "speculate",
        num_args = 0..=1,
        default_missing_value = "10,1000",
        value_name = "Q,SPAN"
    )]
    speculate: Option<String>,
    /// Run the two DSPs without the link-port lockstep (fastest; link words between the DSPs
    /// may then arrive up to a quantum late).
    #[arg(long = "no-link-lockstep")]
    no_link_lockstep: bool,
    /// The DSPs' FIR, IIR and FFT accelerators do not wait for other DMA, and the cores do not wait
    /// for the accelerators' memory words: to compare with the default, which counts both waits
    /// (that of an accelerator as an upper bound).
    #[arg(long = "no-accelerator-waits")]
    no_accelerator_waits: bool,
    /// Experimental, UNVERIFIED wiring: an S/PDIF link from one DSP's DIT pin to the other's
    /// DIR pin, dspA:PIN>dspB:PIN (repeatable).
    #[arg(long = "dsp-spdif-link")]
    dsp_spdif_link: Vec<String>,
    /// DSP ready output (spec 03 §2 leaves it open): flag0-3, dpiN or daiN.
    #[arg(long = "dsp-ready", default_value = "flag3")]
    dsp_ready: String,
    /// Serial number the identity device reports; default: a placeholder.
    #[arg(long = "unit-serial")]
    unit_serial: Option<u32>,
    #[command(flatten)]
    host_opts: hostopts::HostArgs,
    /// eMMC size in sectors.
    #[arg(long = "emmc-sectors", value_parser = parse_u64)]
    emmc_sectors: Option<u64>,
    /// Compare every pin that the software drives at any time of the run with the list in FILE
    /// (`chip | pin | signal | source` per line; user guide §8). A driven pin that is not listed,
    /// or listed as `guess` or `never`, or driven by the board too, and a chip without any driven
    /// pin end the run with exit status 12. Not seen: outputs of the host's SGPIO block and DAC,
    /// pins with one fixed use (memory and link ports, debug), a second driver on the data and
    /// clock of the SPI and audio links, and on every pin for which the board model has no wire.
    #[arg(long = "driven-pins")]
    driven_pins: Option<PathBuf>,
    /// Print an `event:` line for every write that drives or reconfigures a host pin that the
    /// list of --driven-pins does not have or has as a `guess`, a SPIFI pin or GPIO0[11], with
    /// the core (or `dma`), the instruction and the time; at the end `pin writes:` with the counts.
    /// Inputs that the firmware sets up have to stand in the list, as `never`.
    #[arg(long = "pin-writes", requires = "driven_pins")]
    pin_writes: bool,
    /// Record the inter-chip signal trace to this file.
    #[arg(long = "trace-signals")]
    trace_signals: Option<PathBuf>,
    /// Classify the boot with the rules in FILE (generic conditions: PCs, faults, USB, time;
    /// format in the user guide) and stop once decided. The run ends with the line
    /// `verdict: recovered|bricked|undecided reason="..." at=S milestones=A,B|-` and exit
    /// status 0, 10 or 11.
    #[arg(long)]
    verdict: Option<PathBuf>,
    /// With --verdict: a `recovered ... stop` rule does not end the run; the recovery stays
    /// provisional until the run is stopped (e.g. SIGTERM by the program that drove a client
    /// session on the booted unit) or a later bricked/undecided decision replaces it.
    #[arg(long, requires = "verdict")]
    verdict_hold: bool,
    /// Print board notes and speed statistics at the end.
    #[arg(long, short)]
    verbose: bool,
}

// TRLC-LINKS: REQ-SIM-017
/// A DSP pin: `flag0`-`flag3`, `dpi1`-`dpi14` or `dai1`-`dai20`.
fn parse_dsp_pin(s: &str) -> Result<board::wiring::DspPin, String> {
    use board::wiring::DspPin;
    let num = |p: &str, max: u8, lo: u8| {
        s.strip_prefix(p)
            .and_then(|n| n.parse::<u8>().ok())
            .filter(|n| (lo..=max).contains(n))
    };
    num("flag", 3, 0)
        .map(DspPin::Flag)
        .or_else(|| num("dpi", 14, 1).map(DspPin::Dpi))
        .or_else(|| num("dai", 20, 1).map(DspPin::Dai))
        .ok_or_else(|| format!("{s}: flag0-3, dpi1-14 or dai1-20"))
}

// TRLC-LINKS: REQ-SIM-023
fn parse_u64(s: &str) -> Result<u64, String> {
    let r = if let Some(h) = s.strip_prefix("0x") {
        u64::from_str_radix(h, 16)
    } else {
        s.parse()
    };
    r.map_err(|e| e.to_string())
}

/// Set by SIGINT/SIGTERM: the run stops at the next step and ends normally (outputs written,
/// summary and `timing:` line printed).
static STOP: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

// TRLC-LINKS: REQ-SIM-020
#[cfg(unix)]
fn on_signals() {
    // TRLC-LINKS: REQ-SIM-020
    extern "C" fn handler(_sig: i32) {
        STOP.store(true, std::sync::atomic::Ordering::SeqCst);
    }
    extern "C" {
        fn signal(sig: i32, handler: extern "C" fn(i32)) -> usize;
    }
    // TRLC-LINKS: REQ-SIM-020
    #[cfg(feature = "snapshot")]
    extern "C" fn checkpoint_handler(_sig: i32) {
        checkpoint::REQUEST.store(true, std::sync::atomic::Ordering::SeqCst);
    }
    // SAFETY: the handler only stores to an atomic, which is async-signal-safe.
    unsafe {
        signal(2, handler); // SIGINT
        signal(15, handler); // SIGTERM
    }
    // SAFETY: as above (SIGUSR1 = 10 on Linux; elsewhere the request file still works).
    #[cfg(all(target_os = "linux", feature = "snapshot"))]
    unsafe {
        signal(10, checkpoint_handler);
    }
}
// TRLC-LINKS: REQ-SIM-020
#[cfg(not(unix))]
fn on_signals() {}

// TRLC-LINKS: REQ-SIM-030
fn dispatch(cmd: Cmd) -> R {
    match cmd {
        Cmd::Info { package } => info(&package),
        Cmd::Mkemmc {
            package,
            output,
            sectors,
            user_data,
        } => mkemmc(&Mkemmc {
            package,
            output,
            sectors,
            user_data,
        }),
        Cmd::Run(a) => run::run(*a),
        Cmd::EmmcCut(c) => emmc_cut::emmc_cut(&c),
        other => dispatch_extra(other),
    }
}

// TRLC-LINKS: REQ-SIM-030
fn dispatch_extra(cmd: Cmd) -> R {
    match cmd {
        Cmd::EmmcMaterialise(m) => emmc_delta::materialise(&m),
        Cmd::Compare(c) => compare::compare(&c),
        Cmd::StompDsp(a) => stomp_dsp::run(a),
        Cmd::Stomp(a) => stomp_run::run(a),
        _ => unreachable!(),
    }
}

// TRLC-LINKS: REQ-SIM-030
// ENGMODEL-LINKS: IF-CLI, IF-AUDIO-IO, IF-FIRMWARE-LOAD
fn main() -> ExitCode {
    on_signals();
    let cli = Cli::parse();
    match dispatch(cli.cmd) {
        Ok(code) => code,
        Err(e) => {
            eprintln!("helixlt-sim: {e}");
            ExitCode::from(2)
        }
    }
}

type R = Result<ExitCode, String>;

// TRLC-LINKS: REQ-SIM-030
fn load_package(p: &Path) -> Result<Package, String> {
    let f = std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()))?;
    Package::parse(&f).map_err(|e| format!("{}: {e}", p.display()))
}

// TRLC-LINKS: REQ-SIM-030
fn info(p: &Path) -> R {
    let pkg = load_package(p)?;
    println!("{} records", pkg.records.len());
    for r in &pkg.records {
        let part = storage::partition(r.index)
            .map(|(h, c)| format!("partition header {h:#08x} capacity {c:#x} sectors"))
            .unwrap_or_else(|| "no partition".into());
        println!(
            "  {:2}: kind {} version {:08x} size {:#9x} crc {:08x}  {}",
            r.index,
            r.kind,
            r.version,
            r.image.len(),
            r.crc,
            part
        );
    }
    if let Some(r0) = pkg.record(0) {
        print_host_image(&r0.image);
    }
    Ok(ExitCode::SUCCESS)
}

// TRLC-LINKS: REQ-SIM-030
/// `info`: the entry and sections of the host image in record 0.
fn print_host_image(img: &[u8]) {
    let h = match image::parse_host_image(img) {
        Ok(h) => h,
        Err(e) => return println!("  host image: {e}"),
    };
    println!("  host image: entry {:#010x}", h.load.entry);
    for s in &h.load.segments {
        println!("    section {:#010x} {:#x} bytes", s.addr, s.data.len());
    }
}

/// `mkemmc` arguments.
struct Mkemmc {
    package: PathBuf,
    output: PathBuf,
    sectors: Option<u64>,
    user_data: bool,
}

/// An eMMC image file being written: the first write error is kept, later writes are skipped.
struct ImageFile {
    f: std::fs::File,
    err: Option<String>,
}

impl ImageFile {
    // TRLC-LINKS: REQ-SIM-030
    /// A sparse file of `sectors` sectors: only what is written is stored, the rest reads as
    /// zero (erased).
    fn create(out: &Path, sectors: u64) -> Result<Self, String> {
        let f = std::fs::File::create(out).map_err(|e| e.to_string())?;
        f.set_len(sectors * storage::SECTOR as u64)
            .map_err(|e| e.to_string())?;
        Ok(ImageFile { f, err: None })
    }

    // TRLC-LINKS: REQ-SIM-030
    fn put(&mut self, o: u64, d: &[u8]) {
        use std::io::{Seek, SeekFrom};
        if self.err.is_some() {
            return;
        }
        if let Err(e) = self
            .f
            .seek(SeekFrom::Start(o))
            .and_then(|_| self.f.write_all(d))
        {
            self.err = Some(e.to_string());
        }
    }
}

// TRLC-LINKS: REQ-SIM-030
fn mkemmc(m: &Mkemmc) -> R {
    let pkg = load_package(&m.package)?;
    let sectors = m.sectors.unwrap_or(storage::DEFAULT_SECTORS);
    if sectors < storage::MIN_SECTORS {
        return Err(format!(
            "at least {:#x} sectors needed",
            storage::MIN_SECTORS
        ));
    }
    let mut img = ImageFile::create(&m.output, sectors)?;
    for r in &pkg.records {
        storage::place_record(&mut |o, d| img.put(o, d), r).map_err(|e| format!("{e:?}"))?;
    }
    if m.user_data {
        let done = storage::factory_reset(&mut |o, d| img.put(o, d), &pkg)
            .map_err(|e| format!("{e:?}"))?;
        for (rec, n) in done {
            println!("user data: {n} slot files from record {rec}");
        }
    }
    if let Some(e) = img.err {
        return Err(e);
    }
    println!(
        "{}: {} records, {:#x} sectors",
        m.output.display(),
        pkg.records.len(),
        sectors
    );
    Ok(ExitCode::SUCCESS)
}

/// Where a terminal's bytes go.
enum Sink {
    Stdout,
    File(std::fs::File),
    None,
}

type Host = board::host::HostChip<board::core::Armv7mCore>;

/// What the web page's pass between main-loop steps needs from the run (`--web`).
#[cfg(feature = "web")]
struct WebPass {
    chunk: Ps,
    /// The LED rings are read for the page (no `--leds-out` file reads them).
    own_leds: bool,
}

#[cfg(feature = "web")]
impl WebPass {
    // ENGMODEL-LINKS: FLOW-WEB-SESSION, TR-SIM-RUN-WEB-PAUSE, TR-SIM-RUN-PAUSED-STOP
    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-046
    /// The console text gathered so far, then the page's inputs and outputs (`Web::pump`).
    fn run(&self, w: &mut web::Web, hb: &mut board::helix::HelixBoard, terms: &mut Terminals) {
        if let Some(t) = terms.tee.as_mut() {
            w.console(t);
            t.clear();
        }
        let own = self.own_leds;
        w.pump(hb, self.chunk, &mut |hb| {
            if own {
                leds_now(hb)
            } else {
                Vec::new()
            }
        });
    }
}

/// The serial terminals (console USART2, MIDI UART1, link control USART3) and where their bytes
/// go. Drained between main-loop steps and inside long board runs (scripted USB waits), so
/// that a run that is killed or stops leaves everything printed so far in the file.
struct Terminals {
    ids: [board::cosim::ChipId; 3],
    sinks: Vec<(&'static str, Sink)>,
    /// Console bytes kept for the web page as well (`--web`).
    tee: Option<Vec<u8>>,
}

impl Terminals {
    // TRLC-LINKS: REQ-SIM-023
    fn drain(&mut self, hb: &mut board::helix::HelixBoard) {
        for (i, id) in self.ids.iter().enumerate() {
            let bytes = hb.terminal(*id).take_bytes();
            if bytes.is_empty() {
                continue;
            }
            if let (0, Some(t)) = (i, self.tee.as_mut()) {
                t.extend_from_slice(&bytes);
            }
            match &mut self.sinks[i].1 {
                Sink::Stdout => {
                    let mut o = std::io::stdout().lock();
                    let _ = o.write_all(&bytes);
                    let _ = o.flush();
                }
                // unbuffered: each write reaches the file at once
                Sink::File(f) => {
                    let _ = f.write_all(&bytes);
                }
                Sink::None => {}
            }
        }
    }
}

type PanelM = board::panel::PanelChip<board::core::Armv7mCore>;

// TRLC-LINKS: REQ-SIM-020
/// Write a block store as a sparse file: all-zero 64 KiB chunks are skipped (holes read zero).
fn save_sparse(st: &mut devices::store::CowStore, path: &Path) -> std::io::Result<()> {
    use std::io::{Seek, SeekFrom};
    let mut f = std::fs::File::create(path)?;
    f.set_len(st.len())?;
    let mut buf = vec![0u8; 64 << 10];
    let mut off = 0u64;
    while off < st.len() {
        let n = ((st.len() - off) as usize).min(buf.len());
        st.read(off, &mut buf[..n]);
        if buf[..n].iter().any(|&b| b != 0) {
            f.seek(SeekFrom::Start(off))?;
            f.write_all(&buf[..n])?;
        }
        off += n as u64;
    }
    f.flush()
}

// TRLC-LINKS: REQ-SIM-018
/// Current LED ring states (spec 06 §6) since the last sample.
fn leds_now(hb: &mut board::helix::HelixBoard) -> Vec<Vec<f64>> {
    let now = hb.now();
    match hb.board.get_mut::<PanelM>(hb.ids.panel) {
        Some(p) => p
            .parts
            .leds
            .take_window(now)
            .into_iter()
            .map(|l| l.channels)
            .collect(),
        None => Vec::new(),
    }
}

// TRLC-LINKS: REQ-SIM-018
fn leds_json(hb: &mut board::helix::HelixBoard) -> String {
    let v = leds_now(hb);
    let items: Vec<String> = v
        .iter()
        .enumerate()
        .map(|(i, c)| {
            format!(
                "{{\"led\":{i},\"c\":[{}]}}",
                c.iter()
                    .map(|x| format!("{x:.3}"))
                    .collect::<Vec<_>>()
                    .join(",")
            )
        })
        .collect();
    format!(
        "{{\"time\":{:.6},\"leds\":[{}]}}\n",
        hb.now() as f64 / PS_PER_S as f64,
        items.join(",")
    )
}

// TRLC-LINKS: REQ-SIM-018
fn leds_sample(hb: &mut board::helix::HelixBoard, f: &mut impl Write, last: &mut Vec<Vec<u16>>) {
    let t = hb.now() as f64 / PS_PER_S as f64;
    let v = leds_now(hb);
    last.resize(v.len(), Vec::new());
    for (i, c) in v.iter().enumerate() {
        let q: Vec<u16> = c.iter().map(|x| (x * 1000.0).round() as u16).collect();
        if q != last[i] {
            let _ = writeln!(
                f,
                "{t:.6} {i} {}",
                c.iter()
                    .map(|x| format!("{x:.3}"))
                    .collect::<Vec<_>>()
                    .join(" ")
            );
            last[i] = q;
        }
    }
}

// TRLC-LINKS: REQ-SIM-045
/// Write the current LCD frame as PNG (REQ-SIM-045).
fn screenshot(hb: &board::helix::HelixBoard, path: &Path) -> Result<(), String> {
    let h = hb.board.get::<Host>(hb.ids.host).ok_or("no host model")?;
    let (w, ht, px) = h.screen().ok_or("no LCD frame yet")?;
    std::fs::write(path, devices::png::encode_rgb(w, ht, &px))
        .map_err(|e| format!("{}: {e}", path.display()))?;
    eprintln!(
        "{}: LCD frame {}x{} at {:.3} s ({} frames so far)",
        path.display(),
        w,
        ht,
        hb.now() as f64 / PS_PER_S as f64,
        h.lcd_frames
    );
    Ok(())
}

// ENGMODEL-LINKS: STATE-RUN-POWER-CUT, TR-SIM-RUN-POWER-CUT, EVT-POWER-CUT
// TRLC-LINKS: REQ-SIM-033
// TRLC-LINKS: REQ-SIM-023, REQ-SIM-030, REQ-SIM-051, REQ-SIM-052, REQ-SIM-080
/// REQ-SIM-030: power loss now: the eMMC keeps the completed block writes and forgets its
/// state (as at power-on); the run ends.
fn power_cut_now(hb: &mut board::helix::HelixBoard) {
    let now = hb.now();
    if let Some(h) = hb.board.get_mut::<Host>(hb.ids.host) {
        if let Some(e) = h.emmc.as_mut() {
            e.power_cycle();
        }
        eprintln!(
            "{:.6} s power cut ({} eMMC blocks written)",
            now as f64 / PS_PER_S as f64,
            h.emmc_blocks_written
        );
    }
}

// TRLC-LINKS: REQ-SIM-020
/// Write a snapshot file (REQ-SIM-020).
#[cfg(feature = "snapshot")]
fn save_snapshot_file(hb: &board::helix::HelixBoard, p: &Path) -> Result<(), String> {
    let data = hb.save_snapshot()?;
    std::fs::write(p, &data).map_err(|e| format!("{}: {e}", p.display()))?;
    eprintln!(
        "saved snapshot {} at {:.6} s ({} bytes)",
        p.display(),
        hb.now() as f64 / 1e12,
        data.len()
    );
    Ok(())
}

// ENGMODEL-LINKS: FLOW-CHECKPOINT-RESUME, IF-SNAPSHOT-FILE, DO-SNAPSHOT
// TRLC-LINKS: REQ-SIM-024
// TRLC-LINKS: REQ-SIM-020
/// Write a checkpoint (board, and the USB/IP exporter's state if given), crash-safely.
#[cfg(feature = "snapshot")]
fn save_checkpoint_file(
    hb: &board::helix::HelixBoard,
    usb: Option<&usbip::server::ExporterState>,
    p: &Path,
) -> Result<(), String> {
    let mut sections = Vec::new();
    if let Some(u) = usb {
        sections.push((checkpoint::USB_SECTION, u.encode()?));
    }
    let data = hb.save_snapshot_with(&sections)?;
    checkpoint::write_atomic(p, &data).map_err(|e| format!("{}: {e}", p.display()))
}

// TRLC-LINKS: REQ-SIM-023
/// `--time-file`: the simulated time in seconds (6 decimals) and a newline, written to a
/// temporary file next to `p` and renamed over it, so a reader never sees a partial line.
fn write_time_file(p: &Path, now: Ps) -> std::io::Result<()> {
    let mut tmp = p.as_os_str().to_owned();
    tmp.push(".tmp");
    let tmp = PathBuf::from(tmp);
    std::fs::write(&tmp, format!("{:.6}\n", now as f64 / PS_PER_S as f64))?;
    std::fs::rename(&tmp, p)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::debug::{dsp_gdb_service, gdb_service, DspGdb, Gdb, GdbCore};
    use crate::report::{diagnostics, ident_site_lines, rom_site_lines, rom_use_line};
    use crate::usbscript::UsbWorld;
    use board::helix::Parts;
    use board::wiring::BoardOptions;
    use sim_core::PS_PER_MS;

    // TRLC-LINKS: REQ-SIM-023
    /// --time-file holds one line with the simulated seconds and leaves no temporary file.
    #[test]
    fn time_file_is_replaced_whole() {
        let p = tmp("time-file.txt");
        write_time_file(&p, 1_500_000 * PS_PER_S / 1_000_000).unwrap();
        assert_eq!(std::fs::read_to_string(&p).unwrap(), "1.500000\n");
        write_time_file(&p, 2 * PS_PER_S + PS_PER_MS).unwrap();
        assert_eq!(std::fs::read_to_string(&p).unwrap(), "2.001000\n");
        let mut t = p.as_os_str().to_owned();
        t.push(".tmp");
        assert!(!PathBuf::from(t).exists());
        let _ = std::fs::remove_file(&p);
    }
    use board::package::Record;

    /// A board without firmware (empty eMMC, no host or panel image).
    fn blank_board() -> board::helix::HelixBoard {
        let fw = board::assemble::Firmware {
            emmc: board::assemble::EmmcSource::Empty,
            host: None,
            panel_flash: None,
            parts: Parts::default(),
            spifi_image: None,
        };
        let opts = BoardOptions {
            emmc_sectors: storage::MIN_SECTORS,
            ..Default::default()
        };
        board::assemble::build(fw, opts).unwrap()
    }

    /// The console terminal receives character `b` at time 0.
    fn console_char(hb: &mut board::helix::HelixBoard, b: u8) {
        let id = hb.ids.console;
        let bit_ps = PS_PER_S / hb.terminal(id).baud as u64;
        hb.board.with_chip(id, |c, io| {
            let ch = sim_core::signal::UartChar {
                at: 0,
                data: b as u16,
                bits: 8,
                framing_error: false,
                bit_ps,
                parity: None,
                stop_bits: 1,
            };
            let sig = board::cosim::Signal::Uart(ch);
            c.input(
                board::cosim::SignalIn {
                    at: 0,
                    port: board::cosim::Port::new(board::cosim::PortKind::Uart, 0),
                    sig: &sig,
                },
                io,
            );
        });
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Console bytes reach the file while a scripted USB transfer waits (the board runs inside
    /// the USB host's wait, minutes of wall time for a 1 s timeout), not only between main-loop
    /// steps; after SIGINT/SIGTERM the wait does not advance the board any further.
    #[test]
    fn terminals_drain_during_usb_waits_and_stop_ends_them() {
        use usbip::testhost::SimTarget;
        let mut hb = blank_board();
        let path = tmp("console-drain.txt");
        let mut term = Terminals {
            ids: [hb.ids.console, hb.ids.midi, hb.ids.linkctl],
            sinks: vec![
                ("console", Sink::File(std::fs::File::create(&path).unwrap())),
                ("midi", Sink::None),
                ("linkctl", Sink::None),
            ],
            tee: None,
        };
        // a character arrives at the console terminal
        console_char(&mut hb, b'A');
        let stop = std::sync::atomic::AtomicBool::new(false);
        let t0 = hb.now();
        let mut w = UsbWorld {
            hb: &mut hb,
            term: &mut term,
            stop: &stop,
        };
        w.run_to(t0 + 10 * sim_core::PS_PER_US);
        assert_eq!(
            std::fs::read(&path).unwrap(),
            b"A",
            "written during the wait"
        );
        stop.store(true, std::sync::atomic::Ordering::SeqCst);
        w.run_to(t0 + PS_PER_S);
        assert_eq!(
            hb.now(),
            t0 + 10 * sim_core::PS_PER_US,
            "no advance after a stop request"
        );
    }

    // TRLC-LINKS: REQ-SIM-020
    /// `simulator commit:` names a full git commit (40 hex digits, `-dirty` for a changed
    /// tree) or `unknown` outside a checkout; evidence gates parse it.
    #[test]
    fn simulator_commit_is_a_full_hash() {
        let c = env!("HELIXLT_SIM_COMMIT");
        let h = c.strip_suffix("-dirty").unwrap_or(c);
        assert!(
            c == "unknown" || (h.len() == 40 && h.bytes().all(|b| b.is_ascii_hexdigit())),
            "{c}"
        );
    }

    fn tmp(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("helixlt-sim-test-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        d.join(name)
    }

    // TRLC-LINKS: REQ-SIM-030
    /// `info` and `mkemmc` on a synthetic package: the image holds each record at its spec 09
    /// partition and reads back.
    #[test]
    fn info_and_mkemmc() {
        let img = image::build_host_image(
            &[image::Segment {
                addr: 0x1000_0000,
                data: vec![1; 64],
            }],
            0x1000_0001,
            0,
        );
        let rec = |index, kind, image: Vec<u8>| Record {
            index,
            version: 0x0100_0000,
            kind,
            crc: crc(&image),
            image,
        };
        fn crc(b: &[u8]) -> u32 {
            devices::png::crc32(b)
        }
        let pkg = Package {
            records: vec![rec(0, 2, img.clone()), rec(3, 6, vec![7; 32])],
        };
        let p = tmp("pkg.hxf");
        std::fs::write(&p, pkg.write()).unwrap();
        assert!(info(&p).is_ok());
        let out = tmp("emmc.img");
        let m = Mkemmc {
            package: p.clone(),
            output: out.clone(),
            sectors: Some(storage::MIN_SECTORS),
            user_data: false,
        };
        assert!(mkemmc(&m).is_ok());
        let f = std::fs::File::open(&out).unwrap();
        let mut rd =
            |o: u64, b: &mut [u8]| std::os::unix::fs::FileExt::read_exact_at(&f, b, o).unwrap();
        assert_eq!(storage::read_record(&mut rd, 0).unwrap(), img);
        assert_eq!(storage::read_record(&mut rd, 3).unwrap(), vec![7; 32]);
        let _ = std::fs::remove_dir_all(out.parent().unwrap());
    }

    /// The payload of the first whole packet (`$...#cs`) in what a client received.
    fn rsp_reply(got: &str) -> Option<String> {
        let i = got.find('$')?;
        let j = got[i..].find('#')?;
        (got.len() >= i + j + 3).then(|| got[i + 1..i + j].to_string())
    }

    /// Send `cmd` as a packet on `c`.
    fn rsp_packet(c: &mut std::net::TcpStream, cmd: &str) {
        let sum: u8 = cmd.bytes().fold(0u8, |a, b| a.wrapping_add(b));
        c.write_all(format!("${cmd}#{sum:02x}").as_bytes()).unwrap();
    }

    /// Append what arrived on `c` (if anything) to `got`.
    fn rsp_receive(c: &mut std::net::TcpStream, got: &mut String) {
        use std::io::Read;
        let mut b = [0u8; 8192];
        if let Ok(n) = c.read(&mut b) {
            got.push_str(&String::from_utf8_lossy(&b[..n]));
        }
    }

    /// The board, its M4 GDB port and a client connected to it.
    struct M4Gdb {
        hb: board::helix::HelixBoard,
        gdbs: Vec<Gdb>,
        c: std::net::TcpStream,
    }

    /// Send `cmd` to the M4's GDB port and run the board until the reply arrives.
    fn rsp(s: &mut M4Gdb, cmd: &str) -> String {
        rsp_packet(&mut s.c, cmd);
        let mut got = String::new();
        for _ in 0..2000 {
            gdb_service(&mut s.hb, &mut s.gdbs);
            rsp_receive(&mut s.c, &mut got);
            if let Some(r) = rsp_reply(&got) {
                return r;
            }
            let hb = &mut s.hb;
            if hb.board.chip_count() > 0
                && !(0..hb.board.chip_count()).any(|k| hb.board.chip(k).halted())
            {
                let t = hb.now() + 10 * sim_core::PS_PER_US;
                hb.board.run_until(t);
            }
        }
        panic!("no reply to {cmd}: {got:?}");
    }

    /// A board whose host M4 runs `nop; b .` at 0x1000_0040, a GDB listener for the M4 and a
    /// client connected to it.
    fn m4_under_gdb() -> M4Gdb {
        let mut img = vec![0u8; 0x40];
        img[0..4].copy_from_slice(&0x1000_2000u32.to_le_bytes());
        img[4..8].copy_from_slice(&0x1000_0041u32.to_le_bytes());
        img.extend_from_slice(&[0x00, 0xbf, 0xfd, 0xe7]); // 0x40: nop; 0x42: b 0x40
        let li = image::LoadImage {
            segments: vec![image::Segment {
                addr: 0x1000_0000,
                data: img,
            }],
            entry: 0x1000_0041,
            sp: None,
        };
        let fw = board::assemble::Firmware {
            emmc: board::assemble::EmmcSource::Empty,
            host: Some(li),
            panel_flash: None,
            parts: Parts::default(),
            spifi_image: None,
        };
        let opts = BoardOptions {
            emmc_sectors: storage::MIN_SECTORS,
            ..Default::default()
        };
        let hb = board::assemble::build(fw, opts).unwrap();
        let l = std::net::TcpListener::bind(("127.0.0.1", 0)).unwrap();
        let port = l.local_addr().unwrap().port();
        l.set_nonblocking(true).unwrap();
        let gdbs = vec![Gdb {
            core: GdbCore::M4,
            listener: l,
            stub: None,
        }];
        let c = std::net::TcpStream::connect(("127.0.0.1", port)).unwrap();
        c.set_read_timeout(Some(std::time::Duration::from_millis(5)))
            .unwrap();
        M4Gdb { hb, gdbs, c }
    }

    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    /// GDB remote protocol on the host M4: registers, memory, the whole board halted while the
    /// core is stopped, a breakpoint and continue (program: `b .` at 0x1000_0040).
    #[test]
    fn gdb_stub_registers_memory_break_continue() {
        let mut s = m4_under_gdb();
        let stop = rsp(&mut s, "?");
        assert!(stop.starts_with('T') || stop.starts_with('S'), "{stop}");
        // pc is register 15: 8 hex digits, little-endian
        let regs = rsp(&mut s, "g");
        let pc = u32::from_str_radix(&regs[15 * 8..16 * 8], 16)
            .unwrap()
            .swap_bytes();
        assert_eq!(pc & !1, 0x1000_0040);
        assert_eq!(rsp(&mut s, "m10000040,4"), "00bffde7");
        // REQ-SIM-044: while the core is stopped the board does not advance
        let t0 = s.hb.now();
        assert!(matches!(
            s.hb.board.run_until(t0 + PS_PER_MS),
            board::cosim::StopReason::Halted(_)
        ));
        assert_eq!(s.hb.now(), t0);
        assert_eq!(rsp(&mut s, "Z0,10000042,2"), "OK");
        let r = rsp(&mut s, "c");
        assert!(r.starts_with("T05"), "{r}");
        let regs = rsp(&mut s, "g");
        let pc = u32::from_str_radix(&regs[15 * 8..16 * 8], 16)
            .unwrap()
            .swap_bytes();
        assert_eq!(pc, 0x1000_0042);
        assert!(s.hb.now() > t0, "time ran while continued");
    }

    // TRLC-LINKS: REQ-SIM-047
    // ENGMODEL-LINKS: TR-SIM-RUN-GDB-DROP, EVT-GDB-DROP
    /// A GDB connection that is reset without D or k (the debugger died) lets the core run
    /// on like a detach: no debugger holds it any more, so the board does not stay halted.
    #[test]
    fn gdb_connection_lost_resumes_the_core() {
        let mut s = m4_under_gdb();
        let stop = rsp(&mut s, "?");
        assert!(stop.starts_with('T') || stop.starts_with('S'), "{stop}");
        let M4Gdb {
            mut hb,
            mut gdbs,
            mut c,
        } = s;
        // a request whose reply is never read: closing the socket then resets the connection
        c.write_all(b"$g#67").unwrap();
        for _ in 0..20 {
            gdb_service(&mut hb, &mut gdbs);
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        drop(c);
        for _ in 0..200 {
            gdb_service(&mut hb, &mut gdbs);
            if gdbs[0].stub.is_none() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        assert!(gdbs[0].stub.is_none(), "the lost connection is closed");
        let host = hb.board.get::<Host>(hb.ids.host).unwrap();
        assert_eq!(host.debug_stopped(true), None, "the core runs on");
        let t0 = hb.now();
        hb.board.run_until(t0 + PS_PER_MS);
        assert!(hb.now() > t0, "the board advances");
    }

    // TRLC-LINKS: REQ-SIM-017
    /// `--dsp-ready` reaches the board, and its default is the board's default ready pin.
    #[test]
    fn dsp_ready_option_parses() {
        use board::wiring::DspPin;
        assert_eq!(parse_dsp_pin("flag2"), Ok(DspPin::Flag(2)));
        assert_eq!(parse_dsp_pin("dpi8"), Ok(DspPin::Dpi(8)));
        assert_eq!(parse_dsp_pin("dai20"), Ok(DspPin::Dai(20)));
        assert!(parse_dsp_pin("flag4").is_err() && parse_dsp_pin("dpi0").is_err());
        let a = Cli::parse_from(["helixlt-sim", "run"]);
        let Cmd::Run(r) = a.cmd else { panic!() };
        assert_eq!(
            parse_dsp_pin(&r.dsp_ready),
            Ok(BoardOptions::default().dsp_ready)
        );
    }

    // TRLC-LINKS: REQ-SIM-080
    /// The boot ROM report line has a fixed form (tools parse it), also when unused.
    #[test]
    fn rom_use_line_form() {
        let mut r = board::host::RomUse::default();
        assert_eq!(
            rom_use_line(&r),
            "rom: host boot ROM (not modelled) reads=0 writes=0 first_read=- first_write=- last_read=-"
        );
        r.reads = 2;
        r.first_read = Some((PS_PER_S / 2, board::host::Master::M4, 0x1040_0000));
        r.last_read = Some((PS_PER_S, board::host::Master::M4, 0x1040_0001));
        assert_eq!(
            rom_use_line(&r),
            "rom: host boot ROM (not modelled) reads=2 writes=0 first_read=0.500000:M4:0x10400000 first_write=- last_read=1.000000:M4:0x10400001"
        );
    }

    // TRLC-LINKS: REQ-SIM-080
    /// The per-site identity-device lines group transactions by the core write that started
    /// them, command, address, length and outcome, and always end with the site count.
    #[test]
    fn ident_site_lines_form() {
        use board::ident::{IdentDevice, IdentTxn, TxnOutcome};
        let mut d = IdentDevice::new(1);
        assert_eq!(
            ident_site_lines(&d, &[], Some(3)),
            vec!["ident_sites=0 end".to_string()]
        );
        let txn = |(start, cmd, addr, len, outcome)| IdentTxn {
            start,
            cmd: Some(cmd),
            addr,
            len,
            outcome,
        };
        d.txns = vec![
            txn((PS_PER_S, 0xBD, Some(0x00), 0, TxnOutcome::AddrRefused)),
            txn((2 * PS_PER_S, 0xBE, None, 1, TxnOutcome::Ok)),
            txn((3 * PS_PER_S, 0xBE, None, 1, TxnOutcome::Ok)),
        ];
        let drv = |at, pin, pc| board::host::PinDriver {
            at,
            pin,
            drive: Some(false),
            by: Some((board::host::Master::M4, pc)),
        };
        // the data pin (3) went low for each START; pin 4 is another pin
        let drivers = [
            drv(PS_PER_S, 3, 0x1000_9cd0),
            drv(PS_PER_S + 1, 4, 0x1000_0000),
            drv(2 * PS_PER_S, 3, 0x1000_9cd0),
        ];
        assert_eq!(
            ident_site_lines(&d, &drivers, Some(3)),
            vec![
                "ident_site: master=M4 pc=0x10009cd0 cmd=0xbd addr=0x00 len=0 outcome=addr_refused count=1 first=1.000000 last=1.000000".to_string(),
                "ident_site: master=M4 pc=0x10009cd0 cmd=0xbe addr=- len=1 outcome=ok count=2 first=2.000000 last=3.000000".to_string(),
                "ident_sites=2 end".to_string()
            ]
        );
    }

    // TRLC-LINKS: REQ-SIM-080
    /// The per-site boot ROM lines have a fixed form and always end with the site count.
    #[test]
    fn rom_site_lines_form() {
        let mut r = board::host::RomUse::default();
        assert_eq!(rom_site_lines(&r), vec!["rom_sites=0 end".to_string()]);
        r.sites.push(board::host::RomSite {
            master: board::host::Master::M4,
            pc: 0x2800_2000,
            addr: 0,
            phys: 0x1040_0000,
            count: 40,
            first: PS_PER_S / 2,
            last: PS_PER_S,
        });
        assert_eq!(
            rom_site_lines(&r),
            vec![
                "rom_read: master=M4 pc=0x28002000 addr=0x00000000 phys=0x10400000 count=40 first=0.500000 last=1.000000".to_string(),
                "rom_sites=1 end".to_string()
            ]
        );
    }

    // TRLC-LINKS: REQ-SIM-080
    /// The run report lists a peripheral the firmware touched that is not modelled.
    #[test]
    fn report_lists_unmodelled_hardware() {
        let mut img = vec![0u8; 0x40];
        img[0..4].copy_from_slice(&0x1000_2000u32.to_le_bytes());
        img[4..8].copy_from_slice(&0x1000_0041u32.to_le_bytes());
        // 0x40: ldr r0,[pc,#4]; str r0,[r0]; b .; nop; .word 0x40101000 (SGPIO)
        img.extend_from_slice(&[
            0x01, 0x48, 0x00, 0x60, 0xfe, 0xe7, 0x00, 0xbf, 0x00, 0x10, 0x10, 0x40,
        ]);
        let li = image::LoadImage {
            segments: vec![image::Segment {
                addr: 0x1000_0000,
                data: img,
            }],
            entry: 0x1000_0041,
            sp: None,
        };
        let fw = board::assemble::Firmware {
            emmc: board::assemble::EmmcSource::Empty,
            host: Some(li),
            panel_flash: None,
            parts: Parts::default(),
            spifi_image: None,
        };
        let opts = BoardOptions {
            emmc_sectors: storage::MIN_SECTORS,
            ..Default::default()
        };
        let mut hb = board::assemble::build(fw, opts).unwrap();
        let t = hb.now() + 2 * PS_PER_MS;
        hb.board.run_until(t);
        let d = diagnostics(&hb);
        assert!(
            d.iter()
                .any(|l| l.contains("SGPIO") || l.contains("40101000")),
            "{d:#?}"
        );
    }

    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-044
    /// GDB on a DSP: attach holds the DSP (and the board), registers and memory are served.
    #[test]
    fn dsp_gdb_registers_and_hold() {
        let fw = board::assemble::Firmware {
            emmc: board::assemble::EmmcSource::Empty,
            host: None,
            panel_flash: None,
            parts: Parts::default(),
            spifi_image: None,
        };
        let opts = BoardOptions {
            emmc_sectors: storage::MIN_SECTORS,
            ..Default::default()
        };
        let mut hb = board::assemble::build(fw, opts).unwrap();
        let l = std::net::TcpListener::bind(("127.0.0.1", 0)).unwrap();
        let port = l.local_addr().unwrap().port();
        l.set_nonblocking(true).unwrap();
        let mut g = vec![DspGdb::new(0, l)];
        let mut c = std::net::TcpStream::connect(("127.0.0.1", port)).unwrap();
        c.set_read_timeout(Some(std::time::Duration::from_millis(5)))
            .unwrap();
        let mut ask = |hb: &mut board::helix::HelixBoard, cmd: &str| -> String {
            rsp_packet(&mut c, cmd);
            let mut got = String::new();
            for _ in 0..500 {
                dsp_gdb_service(hb, &mut g);
                rsp_receive(&mut c, &mut got);
                if let Some(r) = rsp_reply(&got) {
                    return r;
                }
            }
            panic!("no reply to {cmd}: {got:?}");
        };
        assert_eq!(ask(&mut hb, "?"), "S05");
        assert!(!ask(&mut hb, "g").is_empty());
        assert!(!ask(&mut hb, "m90000,4").is_empty());
        let t0 = hb.now();
        assert!(matches!(
            hb.board.run_until(t0 + PS_PER_MS),
            board::cosim::StopReason::Halted(_)
        ));
        assert_eq!(hb.now(), t0);
    }
}
