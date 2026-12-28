// ENGMODEL-OWNER-UNIT: FU-USBIP
//! Export the model test device over USB/IP, paced to wall-clock time, for a kernel attach:
//!
//!     cargo run -p usbip --example serve_model -- [--addr 127.0.0.1:3240] [--full-speed]
//!         [--pcap trace.pcap] [--text trace.txt] [--log inputs.bin] [--seconds N]
//!     sudo usbip attach -r 127.0.0.1 -b 1-1
//!
//! Pacing only slows the loop down to real time (vhci-hcd and the PC's drivers use wall-clock
//! timeouts); simulated behaviour does not depend on it.

use sim_core::{Ps, PS_PER_US};
use std::fs::File;
use std::io::BufWriter;
use std::time::{Duration, Instant};
use usbip::host::{HostConfig, SLOT_PS};
use usbip::server::{ExportConfig, Exporter};
use usbip::testdev::ModelDevice;
use usbip::trace::{PcapTrace, TextTrace, TraceEvent, TraceSink};

struct Both(Vec<Box<dyn TraceSink + Send>>);
impl TraceSink for Both {
    // TRLC-LINKS: REQ-SIM-060
    fn event(&mut self, ev: &TraceEvent) {
        for s in self.0.iter_mut() {
            s.event(ev);
        }
    }
}

/// Command-line options.
struct Opts {
    addr: String,
    hs: bool,
    seconds: Option<u64>,
    sinks: Vec<Box<dyn TraceSink + Send>>,
    log: Option<String>,
}

// TRLC-LINKS: REQ-SIM-060
/// The value after option `name`.
fn value(args: &mut impl Iterator<Item = String>, name: &str) -> String {
    args.next().unwrap_or_else(|| panic!("{name} value"))
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-042
fn parse_args() -> std::io::Result<Opts> {
    let mut o = Opts {
        addr: "127.0.0.1:3240".to_string(),
        hs: true,
        seconds: None,
        sinks: Vec::new(),
        log: None,
    };
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        option(&mut o, &a, &mut args)?;
    }
    Ok(o)
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-042
/// Apply option `a` (taking its value from `args`); exit on an unknown one.
fn option(o: &mut Opts, a: &str, args: &mut impl Iterator<Item = String>) -> std::io::Result<()> {
    match a {
        "--addr" => o.addr = value(args, "--addr"),
        "--full-speed" => o.hs = false,
        "--seconds" => o.seconds = Some(value(args, "--seconds").parse().expect("number")),
        "--pcap" => o.sinks.push(pcap(&value(args, "--pcap"))?),
        "--text" => o.sinks.push(text(&value(args, "--text"))?),
        "--log" => o.log = Some(value(args, "--log")),
        _ => {
            eprintln!("unknown argument {a}");
            std::process::exit(2);
        }
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-042
/// pcap trace file without SOFs.
fn pcap(path: &str) -> std::io::Result<Box<dyn TraceSink + Send>> {
    let mut p = PcapTrace::new(BufWriter::new(File::create(path)?))?;
    p.skip_sof = true;
    Ok(Box::new(p))
}

// TRLC-LINKS: REQ-SIM-042
/// Text trace file without SOFs.
fn text(path: &str) -> std::io::Result<Box<dyn TraceSink + Send>> {
    let mut t = TextTrace::new(BufWriter::new(File::create(path)?));
    t.skip_sof = true;
    Ok(Box::new(t))
}

// TRLC-LINKS: REQ-SIM-060
/// The exporter for the options: listening, with replay log and traces.
fn exporter(o: Opts) -> std::io::Result<Exporter> {
    let cfg = ExportConfig {
        host: HostConfig {
            high_speed: o.hs,
            ..Default::default()
        },
        ..Default::default()
    };
    let mut e = Exporter::bind(o.addr.as_str(), cfg)?;
    if let Some(l) = o.log {
        e.set_log(Box::new(BufWriter::new(File::create(l)?)))?;
    }
    if !o.sinks.is_empty() {
        e.host.set_trace(Some(Box::new(Both(o.sinks))));
    }
    Ok(e)
}

/// What the serve loop has reported so far.
#[derive(Default)]
struct Shown {
    ready: bool,
    notes: usize,
}

// TRLC-LINKS: REQ-SIM-060
/// Print export changes and new notes.
fn report(e: &Exporter, shown: &mut Shown, t: Ps) {
    if e.ready() != shown.ready {
        shown.ready = e.ready();
        let what = if shown.ready { "exported" } else { "not ready" };
        println!("usbip: device {what} at {:.3} s", t as f64 / 1e12);
    }
    for n in &e.notes[shown.notes..] {
        println!("usbip: {n}");
    }
    shown.notes = e.notes.len();
}

// TRLC-LINKS: REQ-SIM-060
fn main() -> std::io::Result<()> {
    let o = parse_args()?;
    let seconds = o.seconds;
    let mut e = exporter(o)?;
    let mut dev = ModelDevice::new();
    println!("usbip: serving on {}, busid 1-1", e.local_addr().unwrap());
    let start = Instant::now();
    let mut t: Ps = 0;
    let mut shown = Shown::default();
    loop {
        e.advance(t, &mut dev);
        report(&e, &mut shown, t);
        t += SLOT_PS;
        let sim = Duration::from_nanos(t / 1000);
        let wall = start.elapsed();
        if sim > wall {
            std::thread::sleep(sim - wall);
        }
        if seconds.is_some_and(|s| t >= s * 1_000_000 * PS_PER_US) {
            break;
        }
    }
    let _ = e.host.take_trace();
    Ok(())
}
