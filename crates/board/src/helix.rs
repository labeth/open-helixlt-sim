// ENGMODEL-OWNER-UNIT: FU-BOARD
//! The whole Helix LT: host controller, two DSPs, panel controller and the off-chip parts,
//! connected by the netlist of [`crate::wiring`] in one [`Board`].
//!
//! Each chip slot takes any [`Chip`] implementation: the full models (LPC4350, ADSP-21469,
//! LPC40xx glue in this crate) or a stand-in a test harness supplies. A slot without a model
//! holds an [`Absent`] chip, which accepts every port name, stays idle and records what reaches
//! it, so the rest of the board can still run (and the report says what was missing).

use crate::audio::{Converter, ConverterConfig};
use crate::cosim::{Board, BoardNote, Chip, ChipId, Io, NetKind, Port, PortKind, Signal, SignalIn};
use crate::parts::{Observer, SwitchMux, Terminal};
use crate::wiring::{self, BoardOptions, End, Kind};
use sim_core::Ps;

/// A placeholder for a chip that is not modelled in this run.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Absent {
    name: String,
    now: Ps,
    ports: Vec<String>,
    /// Signals that reached it: (time, port name, signal).
    pub received: Vec<(Ps, String, Signal)>,
}

impl Absent {
    // TRLC-LINKS: REQ-SIM-017
    pub fn new(name: &str) -> Self {
        Absent {
            name: name.into(),
            now: 0,
            ports: Vec::new(),
            received: Vec::new(),
        }
    }
    // TRLC-LINKS: REQ-SIM-017
    /// Ports are numbered in the order they are first asked for; names are fixed per board, so
    /// the numbering is deterministic.
    fn index(&self, name: &str) -> Option<u32> {
        self.ports.iter().position(|p| p == name).map(|i| i as u32)
    }
    // TRLC-LINKS: REQ-SIM-017
    pub fn declare(&mut self, name: &str) -> Port {
        let i = self.index(name).unwrap_or_else(|| {
            self.ports.push(name.into());
            self.ports.len() as u32 - 1
        });
        Port::new(PortKind::Other, i)
    }
}

impl Chip for Absent {
    // TRLC-LINKS: REQ-SIM-017
    fn name(&self) -> &str {
        &self.name
    }
    // TRLC-LINKS: REQ-SIM-021
    fn now(&self) -> Ps {
        self.now
    }
    // TRLC-LINKS: REQ-SIM-021
    fn run(&mut self, until: Ps, _io: &mut Io<'_>) {
        self.now = until;
    }
    // TRLC-LINKS: REQ-SIM-021
    fn next_event(&self) -> Option<Ps> {
        None
    }
    // TRLC-LINKS: REQ-SIM-021
    fn time_only(&self) -> bool {
        true
    }
    // TRLC-LINKS: REQ-SIM-017
    fn input(&mut self, SignalIn { at, port, sig }: SignalIn<'_>, _io: &mut Io<'_>) {
        if self.received.len() < 100_000 {
            let n = self
                .ports
                .get(port.index as usize)
                .cloned()
                .unwrap_or_default();
            self.received.push((at, n, sig.clone()));
        }
    }
    // TRLC-LINKS: REQ-SIM-017
    fn port_by_name(&self, name: &str) -> Option<Port> {
        self.index(name).map(|i| Port::new(PortKind::Other, i))
    }
    crate::impl_chip_any!();
    crate::impl_chip_save!();
}

/// Chip ids of the assembled board.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Ids {
    pub host: ChipId,
    pub dsp: [ChipId; 2],
    pub panel: ChipId,
    pub adc: ChipId,
    pub dac: ChipId,
    pub swmux: ChipId,
    pub console: ChipId,
    pub linkctl: ChipId,
    pub midi: ChipId,
    pub observer: ChipId,
    pub daitap: ChipId,
    pub ident: ChipId,
}

/// The chip models to put on the board. None = [`Absent`].
#[derive(Default)]
pub struct Parts {
    pub host: Option<Box<dyn Chip>>,
    pub dsp1: Option<Box<dyn Chip>>,
    pub dsp2: Option<Box<dyn Chip>>,
    pub panel: Option<Box<dyn Chip>>,
    /// Converter on DSP 1's input serial port (spec 05 §1: DSP 1 owns the inputs).
    pub adc: Option<ConverterConfig>,
    /// Converter on DSP 2's output serial port.
    pub dac: Option<ConverterConfig>,
}

/// Input converter channels in graph order (spec 05 §2): aux, mic, returns 1-4, guitar low,
/// guitar high, S/PDIF L/R.
pub const ADC_JACKS: [&str; 10] = [
    "aux",
    "mic",
    "return1",
    "return2",
    "return3",
    "return4",
    "guitar_lo",
    "guitar_hi",
    "spdif_in_l",
    "spdif_in_r",
];
/// Output channels in link-channel order (spec 05 §2).
pub const DAC_JACKS: [&str; 12] = [
    "send1",
    "send2",
    "send3",
    "send4",
    "xlr_l",
    "xlr_r",
    "main_l",
    "main_r",
    "phones_l",
    "phones_r",
    "spdif_out_l",
    "spdif_out_r",
];

// TRLC-LINKS: REQ-SIM-018, REQ-SIM-050
pub fn default_adc() -> ConverterConfig {
    let mut c = ConverterConfig::tdm("adc", ADC_JACKS.len());
    c.jacks = ADC_JACKS.iter().map(|s| s.to_string()).collect();
    c
}
// TRLC-LINKS: REQ-SIM-018, REQ-SIM-050
pub fn default_dac() -> ConverterConfig {
    let mut c = ConverterConfig::tdm("dac", DAC_JACKS.len());
    c.jacks = DAC_JACKS.iter().map(|s| s.to_string()).collect();
    c
}

// TRLC-LINKS: REQ-SIM-017
// ENGMODEL-LINKS: IF-BOARD
pub struct HelixBoard {
    pub board: Board,
    pub ids: Ids,
    pub opts: BoardOptions,
    /// Netlist ends no chip model knows (reported once at build time).
    pub unresolved: Vec<String>,
    /// Which slots hold an [`Absent`] chip.
    pub absent: Vec<&'static str>,
}

/// Snapshot file header (feature `snapshot`).
#[cfg(feature = "snapshot")]
const SNAP_MAGIC: &[u8; 8] = b"HLXSNAP1";

/// Revision of the saved fields: raised whenever a field starts or stops being saved without
/// changing a state type's size (2: identity-device transactions and traced pin drivers saved;
/// 3: the board state is length-prefixed and followed by tagged sections, e.g. the USB/IP
/// exporter of a checkpoint; 4: the pins driven so far; 5: the host's options, restarts and
/// events, the card's faults by count and command; 6: watched pins, what came of injected faults;
/// 7: what the loader leaves in the cores and the clocks; 8: times of the chip, a loader that
/// reads over a wide bus; 9: refused flushes of USB0, reports of misuse).
#[cfg(feature = "snapshot")]
const SNAP_FORMAT: u32 = 9;

/// A tagged section after the board state in a snapshot file (state of things outside the
/// board, such as the USB/IP exporter, saved by the caller).
#[cfg(feature = "snapshot")]
pub type SnapSection = ([u8; 4], Vec<u8>);

// TRLC-LINKS: REQ-SIM-017
/// Add a chip slot's model, or an [`Absent`] stand-in (its name kept in `absent`).
fn add_slot(
    b: &mut Board,
    absent: &mut Vec<&'static str>,
    (c, name): (Option<Box<dyn Chip>>, &'static str),
) -> ChipId {
    match c {
        Some(c) => b.add(c),
        None => {
            absent.push(name);
            b.add(Box::new(Absent::new(name)))
        }
    }
}

// TRLC-LINKS: REQ-SIM-017
/// Add the passive board parts in their fixed order: switch mux, identity device, the three
/// terminals, the observer and the DAI tap. Returns their ids in that order.
fn add_board_parts(b: &mut Board, opts: &BoardOptions) -> [ChipId; 7] {
    let swmux = b.add(Box::new(SwitchMux::default()));
    let ident = b.add(Box::new(crate::ident::IdentDevice::new(opts.unit_serial)));
    let console = b.add(Box::new(Terminal::new("console", 115_200)));
    let linkctl = b.add(Box::new(Terminal::new("linkctl", 230_400)));
    let midi = b.add(Box::new(Terminal::new("midi", 31_250)));
    let mut obs_pins: Vec<&str> = wiring::OBSERVED_OUTPUTS.iter().map(|o| o.0).collect();
    obs_pins.extend(["TIP", "RING", "POWER", "EN"]);
    let observer = b.add(Box::new(Observer::new("observer", &obs_pins)));
    let daitap = b.add(Box::new(dai_tap(opts)));
    [swmux, ident, console, linkctl, midi, observer, daitap]
}

// TRLC-LINKS: REQ-SIM-013, REQ-SIM-017
/// The DAI tap with the host I2S0 bridge and the S/PDIF links the options ask for.
fn dai_tap(opts: &BoardOptions) -> crate::audio::DaiTap {
    let mut tap = crate::audio::DaiTap::default();
    tap.i2s0 = crate::audio::I2s0Link {
        dsp: opts.i2s0_dsp.clamp(1, 2),
        tx_pin: opts.i2s0_pins.0,
        rx_pin: opts.i2s0_pins.1,
        trace: opts.i2s0_trace.then(Vec::new),
        ..Default::default()
    };
    tap.spdif = opts
        .dsp_spdif_links
        .iter()
        .map(|&((sd, sp), (dd, dp))| crate::audio::SpdifLink {
            src: crate::audio::DaiTap::port(sd, sp).index,
            dst: crate::audio::DaiTap::port(dd, dp).index,
            ..Default::default()
        })
        .collect();
    tap
}

/// A net to connect: name, kind and its ends.
type NetSpec = (String, NetKind, Vec<End>);

// TRLC-LINKS: REQ-SIM-017
/// Every net of the board: the netlist of [`wiring`], one net per observed output (host ->
/// observer), and the serial audio nets.
fn net_defs() -> Vec<NetSpec> {
    let mut defs: Vec<NetSpec> = wiring::all_nets()
        .map(|d| {
            let kind = match d.kind {
                Kind::Wire(p) => NetKind::Wire(p),
                Kind::Uart | Kind::Spi | Kind::Audio | Kind::Link => NetKind::Channel,
            };
            (d.name.to_string(), kind, d.ends.to_vec())
        })
        .collect();
    // Observed outputs: one net per pin, host -> observer.
    for o in wiring::OBSERVED_OUTPUTS {
        defs.push((
            format!("out_{}", o.0),
            NetKind::Wire(crate::cosim::Pull::None),
            vec![End::Host(o.0), End::Dev("observer", o.0)],
        ));
    }
    defs.extend(audio_net_defs());
    defs
}

// TRLC-LINKS: REQ-SIM-013, REQ-SIM-017
/// Serial audio: I2S0 to the tap, which bridges it to the chosen DSP's DAI pins (spec 05 §3);
/// every DAI pin of both DSPs to the tap (converter wiring unknown, spec 05 §1); converters to
/// DSP 1 (inputs) and DSP 2 (outputs) (spec 05 §1).
fn audio_net_defs() -> Vec<NetSpec> {
    let mut defs = vec![(
        "usb_i2s".into(),
        NetKind::Channel,
        vec![End::Host("I2S0"), End::Dev("daitap", "I2S0")],
    )];
    for (net, dai, tap) in dai_net_names() {
        let d = if net.starts_with("dsp1") { 1 } else { 2 };
        defs.push((
            net.clone(),
            NetKind::Channel,
            vec![End::Dsp(d, dai), End::Dev("daitap", tap)],
        ));
    }
    defs.push((
        "adc_tdm".into(),
        NetKind::Channel,
        vec![End::Dsp(1, "SPORT_ADC"), End::Dev("adc", "TDM")],
    ));
    defs.push((
        "dac_tdm".into(),
        NetKind::Channel,
        vec![End::Dsp(2, "SPORT_DAC"), End::Dev("dac", "TDM")],
    ));
    defs
}

// TRLC-LINKS: REQ-SIM-013, REQ-SIM-017
/// (net, DSP pin, tap port) names of the DAI nets, made once (the ends need static names).
fn dai_net_names() -> &'static [(String, &'static str, &'static str)] {
    static NAMES: std::sync::OnceLock<Vec<(String, &'static str, &'static str)>> =
        std::sync::OnceLock::new();
    NAMES.get_or_init(|| {
        (1..=2u8)
            .flat_map(|d| (1..=20u8).map(move |k| (d, k)))
            .map(|(d, k)| {
                let dai: &'static str = Box::leak(format!("DAI{k}").into_boxed_str());
                let tap: &'static str = Box::leak(format!("DSP{d}.DAI{k}").into_boxed_str());
                (format!("dsp{d}_dai{k}"), dai, tap)
            })
            .collect()
    })
}

impl HelixBoard {
    // TRLC-LINKS: REQ-SIM-020
    /// Fingerprint of the state layout a snapshot file depends on: the format revision
    /// [`SNAP_FORMAT`], the crate version and the sizes of the chip state types, plus the chip
    /// names in board order. A file is only loaded
    /// into a build with the same fingerprint.
    #[cfg(feature = "snapshot")]
    pub fn snapshot_layout(&self) -> u64 {
        use crate::core::Armv7mCore;
        let mut key = format!(
            "{} {} {} {} {} {} {} {} {} {} {}",
            SNAP_FORMAT,
            env!("CARGO_PKG_VERSION"),
            size_of::<crate::host::HostChip<Armv7mCore>>(),
            size_of::<crate::dsp::DspChip>(),
            size_of::<crate::panel::PanelChip<Armv7mCore>>(),
            size_of::<lpc43xx::chip::Lpc4350>(),
            size_of::<lpc40xx::Lpc40xx>(),
            size_of::<adsp2146x::Adsp2146x>(),
            size_of::<sharc::Snapshot>(),
            size_of::<armv7m::State>(),
            size_of::<devices::emmc::Emmc>(),
        );
        for n in self.board.chip_names() {
            key.push(' ');
            key.push_str(&n);
        }
        // FNV-1a
        key.bytes().fold(0xcbf2_9ce4_8422_2325u64, |h, b| {
            (h ^ b as u64).wrapping_mul(0x100_0000_01b3)
        })
    }

    // TRLC-LINKS: REQ-SIM-020
    /// The whole board as a snapshot file image: header (magic, layout fingerprint) and the
    /// state of time, nets and every chip, eMMC overlay and DDR2 contents included. Base image
    /// files are not copied; a load needs a board built from the same firmware and options.
    #[cfg(feature = "snapshot")]
    pub fn save_snapshot(&self) -> Result<Vec<u8>, String> {
        self.save_snapshot_with(&[])
    }

    // TRLC-LINKS: REQ-SIM-020
    /// [`HelixBoard::save_snapshot`] with sections after the board state. File layout: magic,
    /// layout fingerprint (u64 LE), board state length (u64 LE), board state, then per section
    /// its tag (4 bytes), length (u64 LE) and bytes.
    #[cfg(feature = "snapshot")]
    pub fn save_snapshot_with(&self, sections: &[SnapSection]) -> Result<Vec<u8>, String> {
        let state = self.board.save()?;
        let mut out = SNAP_MAGIC.to_vec();
        out.extend_from_slice(&self.snapshot_layout().to_le_bytes());
        out.extend_from_slice(&(state.len() as u64).to_le_bytes());
        out.extend_from_slice(&state);
        for (tag, b) in sections {
            out.extend_from_slice(tag);
            out.extend_from_slice(&(b.len() as u64).to_le_bytes());
            out.extend_from_slice(b);
        }
        Ok(out)
    }

    // TRLC-LINKS: REQ-SIM-020
    /// Load a [`HelixBoard::save_snapshot`] image into this board (built the same way); the
    /// file's sections, if any, are not looked at.
    #[cfg(feature = "snapshot")]
    pub fn load_snapshot(&mut self, data: &[u8]) -> Result<(), String> {
        self.load_snapshot_with(data).map(|_| ())
    }

    // TRLC-LINKS: REQ-SIM-020
    /// Load the board state of a snapshot file and return its sections (in file order).
    #[cfg(feature = "snapshot")]
    pub fn load_snapshot_with(&mut self, data: &[u8]) -> Result<Vec<SnapSection>, String> {
        let bad = || "truncated snapshot file".to_string();
        let u64_at = |o: usize| -> Option<u64> {
            Some(u64::from_le_bytes(
                data.get(o..o.checked_add(8)?)?.try_into().ok()?,
            ))
        };
        if data.get(..8) != Some(SNAP_MAGIC.as_slice()) {
            return Err("not a snapshot file".into());
        }
        let layout = u64_at(8).ok_or_else(bad)?;
        if layout != self.snapshot_layout() {
            return Err(format!(
                "snapshot layout {layout:016x} does not match this build and board ({:016x})",
                self.snapshot_layout()
            ));
        }
        let n = usize::try_from(u64_at(16).ok_or_else(bad)?).map_err(|_| bad())?;
        let end = 24usize.checked_add(n).ok_or_else(bad)?;
        let state = data.get(24..end).ok_or_else(bad)?;
        let mut sections = Vec::new();
        let mut o = end;
        while o < data.len() {
            let tag: [u8; 4] = data
                .get(o..o + 4)
                .and_then(|t| t.try_into().ok())
                .ok_or_else(bad)?;
            let len = usize::try_from(u64_at(o + 4).ok_or_else(bad)?).map_err(|_| bad())?;
            let from = o + 12;
            let to = from.checked_add(len).ok_or_else(bad)?;
            sections.push((tag, data.get(from..to).ok_or_else(bad)?.to_vec()));
            o = to;
        }
        self.board.load(state)?;
        Ok(sections)
    }

    // TRLC-LINKS: REQ-SIM-017
    pub fn new(parts: Parts, opts: BoardOptions) -> Self {
        let mut b = Board::new();
        let mut absent = Vec::new();
        // Fixed order (REQ-SIM-021): host, DSP 1, DSP 2, panel, then the passive parts.
        let host = add_slot(&mut b, &mut absent, (parts.host, "host"));
        let dsp1 = add_slot(&mut b, &mut absent, (parts.dsp1, "dsp1"));
        let dsp2 = add_slot(&mut b, &mut absent, (parts.dsp2, "dsp2"));
        // link ports DSP 1 <-> DSP 2 (spec 03 §5): timed words both ways
        b.set_lockstep(dsp1, dsp2);
        let panel = add_slot(&mut b, &mut absent, (parts.panel, "panel"));
        let adc = b.add(Box::new(Converter::new(
            parts.adc.unwrap_or_else(default_adc),
        )));
        let dac = b.add(Box::new(Converter::new(
            parts.dac.unwrap_or_else(default_dac),
        )));
        let [swmux, ident, console, linkctl, midi, observer, daitap] =
            add_board_parts(&mut b, &opts);
        let ids = Ids {
            host,
            dsp: [dsp1, dsp2],
            panel,
            adc,
            dac,
            swmux,
            console,
            linkctl,
            midi,
            observer,
            ident,
            daitap,
        };
        let mut hb = HelixBoard {
            board: b,
            ids,
            opts,
            unresolved: Vec::new(),
            absent,
        };
        hb.connect_all();
        hb.board.power_on();
        hb
    }

    // TRLC-LINKS: REQ-SIM-017
    fn chip_of(&self, e: &End) -> ChipId {
        match e {
            End::Host(_) => self.ids.host,
            End::Panel(_) => self.ids.panel,
            End::Dsp(n, _) => self.ids.dsp[(*n - 1) as usize],
            End::Dev(d, pin) => self.dev_chip(d, pin),
        }
    }

    // TRLC-LINKS: REQ-SIM-017
    /// The chip of an off-chip device end; the MIDI terminal only for its DIN pin, the
    /// observer for every other device.
    fn dev_chip(&self, d: &str, pin: &str) -> ChipId {
        let ids = &self.ids;
        if d == "midi" && pin == "DIN" {
            return ids.midi;
        }
        let devices = [
            ("swmux", ids.swmux),
            ("console", ids.console),
            ("linkctl", ids.linkctl),
            ("adc", ids.adc),
            ("daitap", ids.daitap),
            ("ident", ids.ident),
            ("dac", ids.dac),
        ];
        devices
            .iter()
            .find(|x| x.0 == d)
            .map_or(ids.observer, |x| x.1)
    }

    // TRLC-LINKS: REQ-SIM-017
    fn resolve(&mut self, e: &End) -> Option<(ChipId, Port)> {
        let (chip, name) = (
            self.chip_of(e),
            match e {
                End::Host(n) | End::Panel(n) | End::Dsp(_, n) | End::Dev(_, n) => *n,
            },
        );
        if let Some(p) = self.board.chip(chip).port_by_name(name) {
            return Some((chip, p));
        }
        if let Some(a) = self.board.get_mut::<Absent>(chip) {
            return Some((chip, a.declare(name)));
        }
        self.unresolved
            .push(format!("{}: {}", self.board.name(chip), name));
        None
    }

    // TRLC-LINKS: REQ-SIM-017
    fn connect_all(&mut self) {
        for (name, kind, ends) in net_defs() {
            let members: Vec<_> = ends.iter().filter_map(|e| self.resolve(e)).collect();
            if members.len() >= 2 {
                self.board.connect(&name, kind, &members);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-017
    pub fn now(&self) -> Ps {
        self.board.now()
    }

    // TRLC-LINKS: REQ-SIM-009
    pub fn notes(&self) -> &[BoardNote] {
        &self.board.fabric.notes
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Close/open host-read switch `index` (spec 10 §3.4: 32-43 footswitches, 44 toe).
    pub fn host_switch(&mut self, index: u32, closed: bool, at: Ps) {
        if (32..=44).contains(&index) {
            let k = (index - 32) as usize;
            self.board.with_chip(self.ids.swmux, |c, io| {
                c.as_any_mut()
                    .downcast_mut::<SwitchMux>()
                    .unwrap()
                    .set((k, closed), at, io)
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Queue bytes on a terminal ("console", "linkctl", "midi").
    pub fn type_into(&mut self, term: &str, bytes: &[u8]) {
        let id = match term {
            "console" => self.ids.console,
            "linkctl" => self.ids.linkctl,
            "midi" => self.ids.midi,
            _ => return,
        };
        if let Some(t) = self.board.get_mut::<Terminal>(id) {
            t.type_bytes(bytes);
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Apply one scripted action now (the caller has run the board up to its time).
    /// Returns Err when the action needs a chip model this board does not have.
    pub fn apply(&mut self, a: &crate::script::Action) -> Result<(), String> {
        use crate::script::Action::*;
        let at = self.now();
        match a {
            HostSwitch { index, closed } => {
                self.host_switch(*index, *closed, at);
                Ok(())
            }
            Type { terminal, bytes } => {
                self.type_into(terminal, bytes);
                Ok(())
            }
            Stop | PowerCut => Ok(()),
            Emmc(f) => {
                let r = self.emmc_fault(f);
                self.note_injection(a, r)
            }
            Host(h) => {
                let r = self.host_action(h.clone());
                self.note_injection(a, r)
            }
            Pedal { channel, position } => self.pedal(*channel, *position),
            other => self.panel_action(at, other).unwrap_or_else(|| {
                Err(format!(
                    "{other:?}: not supported by the chip models on this board yet"
                ))
            }),
        }
    }

    // TRLC-LINKS: REQ-SIM-042
    /// The host keeps account of the faults that it was asked for.
    fn note_injection(
        &mut self,
        a: &crate::script::Action,
        r: Result<(), String>,
    ) -> Result<(), String> {
        type Host = crate::host::HostChip<crate::core::Armv7mCore>;
        if let Some(h) = self.board.get_mut::<Host>(self.ids.host) {
            h.note_injection(a, r.is_ok());
        }
        r
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-030
    /// Scripted eMMC fault injection on the host's eMMC.
    fn emmc_fault(&mut self, f: &crate::script::EmmcFault) -> Result<(), String> {
        use crate::script::EmmcFault as F;
        let id = self.ids.host;
        let h = self
            .board
            .get_mut::<crate::host::HostChip<crate::core::Armv7mCore>>(id)
            .ok_or("no host model")?;
        match f {
            F::FailWrites(on) => h.emmc_faults.fail_writes = *on,
            F::FailReads(on) => h.emmc_faults.fail_reads = *on,
            F::Sector(f) => h.emmc.as_mut().ok_or("no eMMC")?.inject(*f)?,
            F::CutAfterWrites(n) => h.emmc_faults.cut_at = Some(h.emmc_blocks_written + n),
            F::Busy(on) => h.card_busy(*on)?,
            F::FailsIn(m) => h.emmc.as_mut().ok_or("no eMMC")?.set_failing_modes(*m),
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Scripted resets, power cycles and core faults.
    fn host_action(&mut self, a: crate::script::HostAction) -> Result<(), String> {
        use crate::script::HostAction as A;
        let id = self.ids.host;
        let h = self
            .board
            .get_mut::<crate::host::HostChip<crate::core::Armv7mCore>>(id)
            .ok_or("no host model")?;
        match a {
            A::Core(m4, f) => h.inject_core_fault(m4, f),
            A::Reset(r) => h.scripted_reset(r),
            A::PowerCycle { off, keep_sram } => {
                h.power_cycle(off, keep_sram);
                Ok(())
            }
            A::DisableEndpoint(ep) => h.disable_usb_endpoint(ep),
            A::Loader(l) => h.set_next_loader(*l),
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Pedal position 0..1 on host ADC channel `channel` (low 3 bits).
    fn pedal(&mut self, channel: u8, position: f32) -> Result<(), String> {
        let id = self.ids.host;
        let Some(h) = self
            .board
            .get_mut::<crate::host::HostChip<crate::core::Armv7mCore>>(id)
        else {
            return Err("no host model".into());
        };
        // Position 0..1 as a fraction of the ADC reference (VDDA 3.3 V assumed; the pedal as a
        // potentiometer across it, origin not recorded; channels: spec 10 §3.1).
        h.adc_mv[(channel & 7) as usize] = (position.clamp(0.0, 1.0) * 3300.0) as u32;
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Panel switch, encoder and touch actions; None for any other action.
    fn panel_action(&mut self, at: Ps, a: &crate::script::Action) -> Option<Result<(), String>> {
        use crate::script::Action::*;
        Some(match *a {
            PanelSwitch { index, pressed } => {
                self.with_panel(|p| p.press_switch(at, index as usize, pressed))
            }
            Encoder { index, detents } => {
                self.with_panel(|p| p.turn_encoder(at, index as usize, detents))
            }
            Touch { index, on } => self.with_panel(|p| p.touch(at, index as usize, on)),
            _ => return None,
        })
    }

    // TRLC-LINKS: REQ-SIM-017
    fn with_panel(
        &mut self,
        f: impl FnOnce(&mut crate::panel::PanelChip<crate::core::Armv7mCore>),
    ) -> Result<(), String> {
        let id = self.ids.panel;
        match self
            .board
            .get_mut::<crate::panel::PanelChip<crate::core::Armv7mCore>>(id)
        {
            Some(p) => {
                f(p);
                Ok(())
            }
            None => Err("no panel model".into()),
        }
    }

    // TRLC-LINKS: REQ-SIM-017
    pub fn terminal(&mut self, id: ChipId) -> &mut Terminal {
        self.board.get_mut::<Terminal>(id).expect("terminal")
    }
    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-050
    pub fn adc(&mut self) -> &mut Converter {
        let id = self.ids.adc;
        self.board.get_mut::<Converter>(id).unwrap()
    }
    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-050
    pub fn dac(&mut self) -> &mut Converter {
        let id = self.ids.dac;
        self.board.get_mut::<Converter>(id).unwrap()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-017
    #[test]
    fn builds_with_every_chip_absent() {
        let mut hb = HelixBoard::new(Parts::default(), BoardOptions::default());
        assert_eq!(hb.absent, vec!["host", "dsp1", "dsp2", "panel"]);
        assert!(hb.unresolved.is_empty(), "{:?}", hb.unresolved);
        // every spec net is present
        for d in wiring::all_nets() {
            assert!(hb.board.net(d.name).is_some(), "{}", d.name);
        }
        // the host sees a pressed footswitch on the sense line once it selects it: here the
        // select lines float, so nothing is reported yet
        hb.host_switch(32, true, 0);
        hb.board.run_until(sim_core::PS_PER_MS);
        assert_eq!(hb.board.net("mux_sense_a").unwrap().level(), Some(true));
        // console text typed by the user reaches the (absent) host
        hb.type_into("console", b"x");
        hb.board.run_until(2 * sim_core::PS_PER_MS);
        let host: &Absent = hb.board.get(hb.ids.host).unwrap();
        assert!(host
            .received
            .iter()
            .any(|r| r.1 == "USART2" && matches!(r.2, Signal::Uart(_))));
    }
}
