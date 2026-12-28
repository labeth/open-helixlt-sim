// ENGMODEL-OWNER-UNIT: FU-CLI
//! Options of `run` for the host chip around a reset, and the record of what happened: restarts,
//! the resident loader, RAM at power-on, blocks without a clock, lockup, SDRAM and card
//! ([`board::hostmodel`]). The `run-config:` line names each option that was given, so a run with
//! one cannot pass for a plain one. What fires during the run is printed as `event:` lines.

use board::helix::HelixBoard;
use board::hostmodel::{
    parse_ram, parse_sdram, parse_timing, peripheral_range, BadAccess, HostModel, HostSetup,
    LoaderModel, Overwrite, ResetModel, Unclocked, Usb0Faults,
};
use devices::emmc_fault::BusModes;
use sha2::{Digest, Sha256};
use sim_core::{Ps, PS_PER_S};
use std::io::Write;
use std::path::PathBuf;

/// The first line of a file of `--start-state-out`.
pub(crate) const STATE_HEAD: &str = "helixlt-state 1";

type Host = board::host::HostChip<board::core::Armv7mCore>;

#[derive(clap::Args, Debug, Default)]
pub(crate) struct HostArgs {
    /// Go on after a reset of the host chip: the loader starts the image in the eMMC again, N
    /// times at most.
    #[arg(long = "chip-restarts", value_name = "N")]
    chip_restarts: Option<u32>,
    /// What such a reset clears, as the manual is not clear about it: `watchdog-flag`,
    /// `backup-registers`, `local-sram`, separated by commas.
    #[arg(long = "reset-loses", value_name = "LIST", requires = "chip_restarts")]
    reset_loses: Option<String>,
    /// The other open points of a reset, KEY=VALUE separated by commas (default first):
    /// sdram=lost|kept, sysreset=rom|memmap, m0=held|restarts, m0-sysreset=chip|ignore,
    /// rgu=reset|cause, wdtof-armed=ignore|reset, wdtof-write1=ignore|set,
    /// wdtof-write0=feed|clear|ignore.
    #[arg(long = "reset-rules", value_name = "RULES", requires = "chip_restarts")]
    reset_rules: Option<String>,
    /// Write a word to the host's memory or registers before its first instruction: ADDR=VALUE.
    #[arg(long = "host-word", value_name = "ADDR=VALUE")]
    host_word: Vec<String>,
    /// The resident loader, KEY=VALUE separated by commas (default first): first=0|1,
    /// check=image|crc|header, fallback=on|off, unreadable=fallback|stop, wdtof=keep|clear|set,
    /// clocks=spec|reset|rom|NMHz, clocks-off=NAME+NAME, reg=ADDR:VALUE, primask=0|1,
    /// m0=held|ADDR, m0-reg=ADDR:VALUE, word18=ignore|stack|clear:BYTES,
    /// after-watchdog=start|hang, card=untouched|idle|transfer, bus=works|wide, delay=TIME,
    /// reg-delay=TIME (after the reg writes, before the image).
    #[arg(long = "loader", value_name = "KEYS", conflicts_with = "spifi")]
    loader: Option<String>,
    /// RAM contents at power-on: zero, or random:SEED.
    #[arg(long = "ram-at-power-on", value_name = "zero|random:SEED")]
    ram_at_power_on: Option<String>,
    /// A range that the boot ROM or the loader overwrites at every start:
    /// ADDR+LEN=zero|random|0xNN|hex:BYTES.
    #[arg(
        long = "boot-overwrites",
        value_name = "RANGE",
        conflicts_with = "spifi"
    )]
    boot_overwrites: Vec<String>,
    /// An access of a core to a block whose clock is off: ignore (carried out, with a note),
    /// fault (bus error) or stall (the core hangs until a reset).
    #[arg(long = "unclocked", value_name = "ignore|fault|stall")]
    unclocked: Option<String>,
    /// Accesses of a core to the peripherals or SPIFI that go wrong, for tests of the firmware
    /// (repeatable): ADDR[+LEN]=hang|fault[,core=m4|m0][,from=TIME][,nth=N][,until=reset]. The core
    /// hangs until it is reset, or gets a bus error.
    #[arg(long = "bad-access", value_name = "RANGE=HOW")]
    bad_access: Vec<String>,
    /// Times of the chip, KEY=VALUE separated by commas (default first): watchdog=manual|all|none
    /// (which writes reach the watchdog after three cycles of its clock), crystal=250us|TIME|never,
    /// pll-lock=50us|TIME, freq-mon=100|PERCENT|never (what the CGU measures).
    #[arg(long = "chip-timing", value_name = "KEYS")]
    chip_timing: Option<String>,
    /// Bus modes in which the card's data fails with a CRC error, from the first start on:
    /// 4bit|8bit|hs[,...]. A loader reads all the same, unless it has bus=wide.
    #[arg(long = "emmc-fails-in", value_name = "MODES", value_parser = BusModes::parse)]
    emmc_fails_in: Option<BusModes>,
    /// USB0 refuses the first N flushes of a primed endpoint, as when a packet is in progress.
    #[arg(long = "usb-refuse-flush", value_name = "N", default_value_t = 0)]
    usb_refuse_flush: u32,
    /// USB0 is broken, for tests of the firmware: no-clock (CLK_M4_USB0 never runs), in-reset
    /// (USBCMD.RST never clears), prime-stuck[@TIME] (ENDPTPRIME never clears), separated by commas;
    /// with until=reset only up to the next reset of the chip.
    #[arg(long = "usb0", value_name = "KEYS")]
    usb0: Option<String>,
    /// A core in lockup: stop the run, or continue, so that a watchdog can act.
    #[arg(long = "lockup", value_name = "stop|continue")]
    lockup: Option<String>,
    /// SDRAM size, SIZE[K|M][:fault|wrap]: what an access behind its end does.
    #[arg(long = "sdram-size", value_name = "SIZE")]
    sdram_size: Option<String>,
    /// The card's addressing, against the rule of its capacity.
    #[arg(long = "emmc-addressing", value_name = "sector|byte")]
    emmc_addressing: Option<String>,
    /// Append the machine state (cores, registers, card, hashes of the RAMs) to FILE: at every
    /// start, or where --dump-state-at says.
    #[arg(long = "dump-state", value_name = "FILE")]
    dump_state: Option<PathBuf>,
    /// Log the hash of the whole board's state before the first instruction of every start, without
    /// the loader's options (`start-state: start=N at=TIME sha256=H`), to compare loader models.
    /// Needs a build with the `snapshot` feature.
    #[arg(long = "start-state")]
    start_state: bool,
    /// Write that state too, as text, to DIR/start-N.state (see `compare`).
    #[arg(long = "start-state-out", value_name = "DIR", requires = "start_state")]
    start_state_out: Option<PathBuf>,
    /// `start`, or an address at which the M4 is about to execute (repeatable).
    #[arg(long = "dump-state-at", value_name = "WHERE", requires = "dump_state")]
    dump_state_at: Vec<String>,
    /// Log every card write and SWITCH, every SPIFI, OTP, EEPROM and watchdog access, and every access that
    /// can program the panel controller (its UART, its reset and bootloader lines) of both cores
    /// and the DMA to FILE.
    #[arg(long = "access-log", value_name = "FILE")]
    access_log: Option<PathBuf>,
    /// Log there, too, every access of the cores to ADDR[+LEN] (peripherals or SPIFI, repeatable)
    /// with the value read or written.
    #[arg(long = "log-range", value_name = "RANGE", requires = "access_log",
          value_parser = peripheral_range)]
    log_range: Vec<(u32, u32)>,
    /// The default loader model starts the unit ([`Self::see_read_errors`]).
    #[arg(skip)]
    model_loader: bool,
}

// TRLC-LINKS: REQ-SIM-018, REQ-SIM-030
/// An unreadable sector lies where the plain loader would read host copy 0. It takes the image
/// from the card's storage and cannot see that, so the loader model has to start the unit.
fn hides_copy_0(errors: &[devices::emmc::ReadError]) -> bool {
    let Some((header, sectors)) = board::storage::partition(0) else {
        return false;
    };
    let (first, end) = (
        u64::from(header),
        u64::from(header) + 1 + u64::from(sectors),
    );
    errors
        .iter()
        .any(|e| e.first < end && e.first.saturating_add(e.count) > first)
}

/// Options that do not change the run and so are not in the `run-config:` line.
type Files = (Option<std::fs::File>, Option<std::fs::File>);

impl HostArgs {
    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-030
    /// The options for a run on a card with unreadable sectors, whose image comes from the card
    /// (not `--host` or `--spifi`).
    pub(crate) fn see_read_errors(&mut self, errors: &[devices::emmc::ReadError]) {
        self.model_loader = self.loader.is_none() && hides_copy_0(errors);
    }

    // TRLC-LINKS: REQ-SIM-030, REQ-SIM-117
    pub(crate) fn setup(&self) -> Result<HostSetup, String> {
        let mut s = HostSetup {
            model: self.model()?,
            ..Default::default()
        };
        if let Some(t) = &self.sdram_size {
            s.sdram = parse_sdram(t).map_err(|e| format!("--sdram-size: {e}"))?;
        }
        s.sector_addressing = match self.emmc_addressing.as_deref() {
            None => None,
            Some("sector") => Some(true),
            Some("byte") => Some(false),
            Some(x) => return Err(format!("--emmc-addressing {x}: sector|byte")),
        };
        Ok(s)
    }

    // TRLC-LINKS: REQ-SIM-030
    fn model(&self) -> Result<HostModel, String> {
        let mut m = HostModel {
            reset: self.resets()?,
            loader: option("--loader", &self.loader, LoaderModel::parse)?
                .or(self.model_loader.then(LoaderModel::default)),
            unclocked: option("--unclocked", &self.unclocked, Unclocked::parse)?
                .unwrap_or_default(),
            timing: option("--chip-timing", &self.chip_timing, parse_timing)?.unwrap_or_default(),
            flushes_refused: self.usb_refuse_flush,
            usb0: option("--usb0", &self.usb0, Usb0Faults::parse)?.unwrap_or_default(),
            ram_seed: option("--ram-at-power-on", &self.ram_at_power_on, parse_ram)?.flatten(),
            ..Default::default()
        };
        for o in &self.boot_overwrites {
            m.overwrites
                .push(Overwrite::parse(o).map_err(|e| format!("--boot-overwrites: {e}"))?);
        }
        for b in &self.bad_access {
            m.bad_accesses
                .push(BadAccess::parse(b).map_err(|e| format!("--bad-access: {e}"))?);
        }
        m.lockup_goes_on = match self.lockup.as_deref() {
            None | Some("stop") => false,
            Some("continue") => true,
            Some(x) => return Err(format!("--lockup {x}: stop|continue")),
        };
        for w in &self.dump_state_at {
            if w == "start" {
                m.dump_starts = true;
            } else {
                let pc = crate::parse_u64(w).ok().and_then(|a| u32::try_from(a).ok());
                m.dump_pcs
                    .push(pc.ok_or_else(|| format!("--dump-state-at {w}: start or an address"))?);
            }
        }
        if self.start_state && cfg!(not(feature = "snapshot")) {
            return Err("--start-state needs a build with the `snapshot` feature".into());
        }
        m.state_starts = self.start_state;
        m.dump_starts |= self.dump_state.is_some() && self.dump_state_at.is_empty();
        Ok(m)
    }

    // TRLC-LINKS: REQ-SIM-117
    fn resets(&self) -> Result<Option<ResetModel>, String> {
        let Some(n) = self.chip_restarts else {
            return Ok(None);
        };
        let text = |o: &Option<String>| o.clone().unwrap_or_default();
        ResetModel::parse(n, &text(&self.reset_loses), &text(&self.reset_rules))
            .map(Some)
            .map_err(|e| format!("--reset-loses, --reset-rules: {e}"))
    }

    // TRLC-LINKS: REQ-SIM-117
    pub(crate) fn words(&self) -> Result<Vec<(u32, u32)>, String> {
        self.host_word.iter().map(|w| host_word(w)).collect()
    }

    // TRLC-LINKS: REQ-SIM-030
    /// The loader model picks the image ([`HostModel::loads_first`]), so that it can be named
    /// only when it has started.
    pub(crate) fn loader_chooses(&self) -> bool {
        self.loader.is_some() || self.model_loader || !self.boot_overwrites.is_empty()
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-030
    /// The fields of the `run-config:` line, each with a leading space; empty without options.
    pub(crate) fn config_fields(&self) -> String {
        let one = |name: &str, v: &Option<String>| {
            v.as_ref().map_or(String::new(), |v| format!(" {name}={v}"))
        };
        let list = |name: &str, v: &[String]| match v {
            [] => String::new(),
            _ => format!(" {name}={}", v.join(";")),
        };
        let refuse = (self.usb_refuse_flush > 0).then(|| self.usb_refuse_flush.to_string());
        [
            one("chip-restarts", &self.chip_restarts.map(|n| n.to_string())),
            one("reset-loses", &self.reset_loses),
            one("reset-rules", &self.reset_rules),
            list("host-word", &self.host_word),
            one("loader", &self.loader),
            one("ram-at-power-on", &self.ram_at_power_on),
            list("boot-overwrites", &self.boot_overwrites),
            one("unclocked", &self.unclocked),
            list("bad-access", &self.bad_access),
            one("chip-timing", &self.chip_timing),
            one("emmc-fails-in", &self.emmc_fails_in.map(|m| m.to_string())),
            one("usb-refuse-flush", &refuse),
            one("usb0", &self.usb0),
            one("lockup", &self.lockup),
            one("sdram-size", &self.sdram_size),
            one("emmc-addressing", &self.emmc_addressing),
        ]
        .concat()
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-030
    /// A run resumed from a snapshot goes on with the snapshot's options, which must be those
    /// of the command line.
    fn check_resumed(&self, hb: &HelixBoard) -> Result<(), String> {
        let s = self.setup()?;
        let Some(h) = hb.board.get::<Host>(hb.ids.host) else {
            return Ok(());
        };
        let addressing = h.emmc.as_ref().and_then(|e| e.cfg.sector_addressing);
        if *h.model() != s.model
            || (h.mem.sdram.len(), h.mem.sdram_wraps) != s.sdram
            || addressing != s.sector_addressing
        {
            return Err(
                "the snapshot was made with other options for resets, loader, memory or card \
                 (its run-config: line has them)"
                    .into(),
            );
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-118
    /// The bus modes that fail from the first start on. A snapshot has its own already.
    fn break_bus(&self, resumed: bool, hb: &mut HelixBoard) -> Result<(), String> {
        let Some(m) = self.emmc_fails_in else {
            return Ok(());
        };
        let host = hb.board.get_mut::<Host>(hb.ids.host);
        let card = host.and_then(|h| h.emmc.as_mut());
        let card = card.ok_or("--emmc-fails-in: no eMMC")?;
        if resumed && card.failing_modes() != m {
            return Err(format!(
                "--emmc-fails-in {m}: the snapshot has {}",
                card.failing_modes()
            ));
        }
        card.set_failing_modes(m);
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-118
    /// The options that act on a board as built or as resumed.
    pub(crate) fn apply(&self, resumed: bool, hb: &mut HelixBoard) -> Result<(), String> {
        if resumed {
            self.check_resumed(hb)?;
        }
        self.break_bus(resumed, hb)
    }

    // TRLC-LINKS: REQ-SIM-041, REQ-SIM-110
    /// What the host records from now on, also after a snapshot: accesses, and writes to pins
    /// that are not among `known`.
    pub(crate) fn record(&self, hb: &mut HelixBoard, known: Option<&[lpc43xx::pins::PinId]>) {
        if let Some(h) = hb.board.get_mut::<Host>(hb.ids.host) {
            h.record(self.access_log.is_some(), known);
            h.log.ranges.clone_from(&self.log_range);
        }
    }

    // TRLC-LINKS: REQ-SIM-041
    pub(crate) fn open(&self) -> Result<Record, String> {
        let create = |p: &Option<PathBuf>| {
            p.as_ref()
                .map(|p| std::fs::File::create(p).map_err(|e| format!("{}: {e}", p.display())))
                .transpose()
        };
        Ok(Record {
            files: (create(&self.dump_state)?, create(&self.access_log)?),
            states: self.start_state_out.clone(),
            loader: self.loader.clone(),
        })
    }
}

// TRLC-LINKS: REQ-SIM-030
fn option<T>(
    name: &str,
    v: &Option<String>,
    parse: impl Fn(&str) -> Result<T, String>,
) -> Result<Option<T>, String> {
    v.as_deref()
        .map(parse)
        .transpose()
        .map_err(|e| format!("{name}: {e}"))
}

/// `ADDR=VALUE`, each decimal or `0x`.
// TRLC-LINKS: REQ-SIM-117
fn host_word(w: &str) -> Result<(u32, u32), String> {
    let word = |s: &str| u32::try_from(crate::parse_u64(s).ok()?).ok();
    w.split_once('=')
        .and_then(|(a, v)| Some((word(a)?, word(v)?)))
        .filter(|w| w.0 % 4 == 0)
        .ok_or_else(|| format!("--host-word {w}: not ADDR=VALUE of a whole word"))
}

/// Where the record of the run goes.
pub(crate) struct Record {
    files: Files,
    /// `--start-state-out`.
    states: Option<PathBuf>,
    /// `--loader`.
    loader: Option<String>,
}

impl Record {
    // TRLC-LINKS: REQ-SIM-041, REQ-SIM-042
    /// Print and write what the host has recorded since the last call, and the `reports` of misuse in
    /// their places among its events.
    pub(crate) fn drain(
        &mut self,
        hb: &mut HelixBoard,
        reports: Vec<(Ps, String)>,
    ) -> Result<(), String> {
        let mut reports = reports.into_iter().peekable();
        let Some(h) = hb.board.get_mut::<Host>(hb.ids.host) else {
            return Ok(());
        };
        for (at, text) in std::mem::take(&mut h.log.events) {
            while let Some((t, r)) = reports.next_if(|r| r.0 < at) {
                event(t, &r);
            }
            event(at, &text);
        }
        for (at, text) in reports {
            event(at, &text);
        }
        let dropped = std::mem::take(&mut h.log.dropped);
        if dropped > 0 {
            return Err(format!(
                "error: {dropped} events left out, too many at once"
            ));
        }
        if let (Some(f), Some(v)) = (&mut self.files.1, &mut h.log.access) {
            let lines: String = std::mem::take(v)
                .iter()
                .map(|(at, t)| format!("{at} {t}\n"))
                .collect();
            f.write_all(lines.as_bytes())
                .map_err(|e| format!("--access-log: {e}"))?;
        }
        for (_, text) in std::mem::take(&mut h.dumps) {
            if let Some(f) = &mut self.files.0 {
                f.write_all(text.as_bytes())
                    .map_err(|e| format!("--dump-state: {e}"))?;
            }
        }
        for s in std::mem::take(&mut h.states) {
            self.start_state(&s)?;
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-117
    /// The line of `--start-state`, and the file.
    fn start_state(&self, s: &board::host::StartState) -> Result<(), String> {
        let body = s.text.as_ref().map_err(|e| format!("--start-state: {e}"))?;
        let text = format!("{STATE_HEAD}\n{body}");
        let sha = crate::emmc_cut::hex(&Sha256::digest(&text));
        let at = s.at as f64 / PS_PER_S as f64;
        eprintln!("start-state: start={} at={at:.9} sha256={sha}", s.start);
        let (from, keys) = match &s.loader {
            Some(k) => ("script", k.as_str()),
            None => ("option", self.loader.as_deref().unwrap_or("-")),
        };
        eprintln!("start-loader: start={} from={from} keys={keys}", s.start);
        let Some(d) = &self.states else {
            return Ok(());
        };
        let p = d.join(format!("start-{}.state", s.start));
        std::fs::create_dir_all(d)
            .and_then(|()| std::fs::write(&p, text))
            .map_err(|e| format!("{}: {e}", p.display()))
    }
}

// TRLC-LINKS: REQ-SIM-042
/// One line for something that happened to the unit at `at`.
pub(crate) fn event(at: Ps, text: &str) {
    eprintln!("event: {:.9} s {text}", at as f64 / PS_PER_S as f64);
}

#[cfg(test)]
mod tests {
    use super::*;
    use clap::Parser;

    #[derive(Parser)]
    struct Line {
        #[arg(long)]
        spifi: Option<PathBuf>,
        #[command(flatten)]
        host: HostArgs,
    }

    fn args(line: &str) -> Result<HostArgs, String> {
        let words = std::iter::once("x").chain(line.split_whitespace());
        let l = Line::try_parse_from(words).map_err(|e| e.to_string())?;
        assert!(l.spifi.is_none());
        Ok(l.host)
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Without options the board is built as it always was, and the line says nothing.
    #[test]
    fn no_option_no_change() {
        let a = args("").unwrap();
        assert_eq!(a.setup(), Ok(HostSetup::default()));
        assert_eq!(a.config_fields(), "");
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-030
    /// Only an unreadable sector of host copy 0 changes how a run without `--loader` starts.
    #[test]
    fn an_unreadable_copy_0_needs_the_loader_model() {
        let with = |spec: &str, line: &str| {
            let mut a = args(line).unwrap();
            a.see_read_errors(&[crate::emmc_read_error::parse(spec).unwrap()]);
            a.setup().unwrap().model.loader
        };
        for spec in ["0:heal", "5:stuck:crc", "0+0x8000:heal"] {
            assert_eq!(with(spec, ""), Some(LoaderModel::default()), "{spec}");
        }
        let (_, sectors) = board::storage::partition(0).unwrap();
        assert_eq!(with(&format!("{}:heal", sectors + 1), ""), None);
        assert_eq!(with("0:heal", "--loader first=1").unwrap().first, 1);
    }

    // TRLC-LINKS: REQ-SIM-030, REQ-SIM-117
    #[test]
    fn options_reach_the_model_and_the_line() {
        let line = "--chip-restarts 3 --reset-loses local-sram --reset-rules sdram=kept \
                    --host-word 0x40041000=5 --loader first=1 --ram-at-power-on random:7 \
                    --boot-overwrites 0x10080000+512=random --unclocked stall \
                    --bad-access 0x40006000+0x1000=hang,core=m0,from=2ms,nth=3,until=reset \
                    --chip-timing watchdog=all,crystal=never,pll-lock=1ms,freq-mon=90 \
                    --emmc-fails-in 8bit,hs --usb-refuse-flush 2 \
                    --usb0 no-clock,in-reset,prime-stuck,until=reset --lockup continue \
                    --sdram-size 8M:wrap --emmc-addressing byte";
        let a = args(line).unwrap();
        let s = a.setup().unwrap();
        let r = s.model.reset.unwrap();
        assert!(r.max == 3 && r.loses.local_sram && r.sdram_kept);
        assert_eq!(s.model.loader.as_ref().unwrap().first, 1);
        assert_eq!(s.model.ram_seed, Some(7));
        assert_eq!(s.model.overwrites.len(), 1);
        assert_eq!(s.model.unclocked, Unclocked::Stall);
        let bad = BadAccess {
            addr: 0x4000_6000,
            len: 0x1000,
            hangs: true,
            m4: Some(false),
            from: PS_PER_S / 500,
            nth: Some(3),
            until_reset: true,
        };
        assert_eq!(s.model.bad_accesses, [bad]);
        let usb0 = Usb0Faults {
            no_clock: true,
            in_reset: true,
            primes_stick: Some(0),
            until_reset: true,
        };
        assert_eq!(s.model.usb0, usb0);
        assert!(s.model.lockup_goes_on && !s.model.dump_starts);
        assert_eq!(
            (s.sdram, s.sector_addressing),
            ((8 << 20, true), Some(false))
        );
        let t = lpc43xx::timing::ChipTiming {
            watchdog: lpc43xx::timing::WdtSync::All,
            crystal: None,
            pll_lock: PS_PER_S / 1000,
            freq_mon: lpc43xx::timing::FreqMon::Percent(90),
        };
        assert_eq!((s.model.timing, s.model.flushes_refused), (t, 2));
        assert_eq!(a.words(), Ok(vec![(0x4004_1000, 5)]));
        let want = line.replace("--", "");
        let mut want = want.split_whitespace();
        for field in a.config_fields().split_whitespace() {
            let (name, value) = field.split_once('=').unwrap();
            assert_eq!((Some(name), Some(value)), (want.next(), want.next()));
        }
        assert_eq!(want.next(), None);
        let a = args("--dump-state f --dump-state-at 0x10000000").unwrap();
        let m = a.setup().unwrap().model;
        assert!(!m.dump_starts && m.dump_pcs == [0x1000_0000]);
        assert!(
            args("--dump-state f")
                .unwrap()
                .setup()
                .unwrap()
                .model
                .dump_starts
        );
        for bad in [
            "--reset-loses local-sram",
            "--reset-rules sdram=kept",
            "--dump-state-at start",
            "--spifi x --loader first=1",
            "--emmc-fails-in 2bit",
            "--log-range 0x40086000",
            "--access-log f --log-range 0x10000000",
        ] {
            assert!(args(bad).is_err(), "{bad}");
        }
        for bad in [
            "--chip-restarts 1 --reset-rules x=1",
            "--lockup go",
            "--usb0 until=reset",
            "--usb0 no-clock@1ms",
            "--usb0 dead",
            "--bad-access 0x40006000",
            "--bad-access 0x40006000=stop",
            "--bad-access 0x10000000=fault",
            "--bad-access 0x40101000+0x2000=fault",
            "--bad-access 0x40006000+0=fault",
            "--bad-access 0x40006000=hang,nth=0",
            "--bad-access 0x40006000=hang,core=m1",
            "--chip-timing freq-mon=x",
            "--chip-timing watchdog=maybe",
            "--loader first=2",
            "--emmc-addressing auto",
        ] {
            assert!(args(bad).unwrap().setup().is_err(), "{bad}");
        }
        assert!(args("--host-word 1=2").unwrap().words().is_err());
    }
}
