// ENGMODEL-OWNER-UNIT: FU-BOARD
//! What the host records for a run beyond its state, when a run asks for it: the access log
//! (non-volatile memories and the programming of the panel controller), the writes that drive or
//! reconfigure pins that nobody knows enough about, and what came of the injected faults.

use super::*;
use crate::hostmodel::{BadSpot, PinKind, PinRoles};
use crate::injections::{describe, Injection, Outcome, Struck, Switch};
use crate::script::{Action, EmmcFault};
use lpc43xx::pins::{self, PinId};
use lpc43xx::pinwatch::{PinWatch, PinWrite};

/// The host pins that put the panel controller into its ROM bootloader: its reset line and the
/// line that it samples at reset, low for the bootloader (spec 06 §2.2, §2.4;
/// [`crate::wiring::PANEL_NETS`]).
const PANEL_RESET: &str = "PF_1";
const PANEL_ISP: &str = "PE_15";

// TRLC-LINKS: REQ-SIM-041
/// The access log's name for the block `what` of [`lpc43xx::reset::logged`]: USART0 goes to the
/// panel controller (spec 06 §2.2).
pub(super) fn log_name(what: &'static str) -> &'static str {
    if what == "usart0" {
        "panel-uart"
    } else {
        what
    }
}

// TRLC-LINKS: REQ-SIM-110
fn level(l: Option<bool>) -> &'static str {
    match l {
        Some(true) => "1",
        Some(false) => "0",
        None => "-",
    }
}

// TRLC-LINKS: REQ-SIM-041, REQ-SIM-110
/// Who wrote: the GPDMA, or a core with the address of the instruction (none: a debugger did).
fn writer(w: &PinWrite, by: Option<(Master, u32)>) -> String {
    if w.master == Master::Dma {
        return "dma".into();
    }
    let core = core_name(w.master == Master::M4);
    match by.filter(|b| b.0 == w.master) {
        Some((_, pc)) => format!("{core} pc={pc:#010x}"),
        None => format!("{core} pc=none"),
    }
}

// TRLC-LINKS: REQ-SIM-041, REQ-SIM-110
/// The pin writes since the last call go to the logs. `by`: the core that has just made an access,
/// with the address of the instruction.
pub(super) fn take_pin_writes(chip: &mut Lpc4350, log: &mut HostLog, by: Option<(Master, u32)>) {
    let Some(w) = chip.p.pin_watch.as_mut().filter(|w| !w.writes.is_empty()) else {
        return;
    };
    for w in std::mem::take(&mut w.writes) {
        let who = writer(&w, by);
        panel_line(chip, log, (&w, &who));
        let Some(kind) = log.pins.as_mut().and_then(|r| r.count(w.pin)) else {
            continue;
        };
        let text = format!(
            "pin write: kind={} pin={} {who} addr={:#010x} value={:#x} function={} level={}",
            kind.name(),
            pins::def(w.pin).name,
            w.addr,
            w.value,
            chip.p.scu.function(w.pin),
            level(w.after),
        );
        log.event(w.at, text);
    }
}

// TRLC-LINKS: REQ-SIM-041
/// A write to one of the panel controller's two lines, for the access log; and the panel leaving
/// its reset while the other line is low, by which it enters its bootloader.
fn panel_line(chip: &Lpc4350, log: &mut HostLog, (w, who): (&PinWrite, &str)) {
    let name = match pins::def(w.pin).name {
        PANEL_RESET => "panel-reset",
        PANEL_ISP => "panel-isp-line",
        _ => return,
    };
    log.access(w.at, || {
        let (a, v, l) = (w.addr, w.value, level(w.after));
        format!("{name} {who} addr={a:#010x} write={v:#x} level={l}")
    });
    let low = |p| pins::pin(p).and_then(|p| chip.p.gpio.chip_drive(&chip.p.scu, p)) == Some(false);
    let released = w.after == Some(true) && w.before != Some(true);
    if name == "panel-reset" && released && low(PANEL_ISP) {
        log.access(w.at, || format!("panel-isp-entry {who}"));
    }
}

impl PinRoles {
    // TRLC-LINKS: REQ-SIM-110
    /// Pins of a known role are `known`; the SPIFI pins and GPIO0[11], whose purpose nobody has
    /// measured (spec 02 §8.7), are kinds of their own.
    pub fn new(known: &[PinId]) -> Self {
        let kind = |id: PinId, funcs: &[&str]| match pins::gpio_of(id) {
            _ if funcs.iter().any(|f| f.starts_with("SPIFI_")) => Some(PinKind::Spifi),
            Some(g) if (g.port, g.bit) == (0, 11) => Some(PinKind::Gpio0_11),
            _ if known.contains(&id) => None,
            _ => Some(PinKind::Unknown),
        };
        let all = (0..=PinId::MAX).zip(pins::PINS.iter());
        PinRoles {
            kinds: all
                .filter_map(|(id, p)| Some((id, kind(id, &p.funcs)?)))
                .collect(),
            counts: [0; 3],
        }
    }

    // TRLC-LINKS: REQ-SIM-110
    /// One more write to `pin`; its kind, None for a pin of a known role.
    fn count(&mut self, pin: PinId) -> Option<PinKind> {
        let kind = *self.kinds.get(&pin)?;
        self.counts[kind as usize] += 1;
        Some(kind)
    }
}

impl<C: ArmCore> HostChip<C> {
    // TRLC-LINKS: REQ-SIM-041, REQ-SIM-110
    /// Record from now on, or no longer: accesses to non-volatile memory and those that program
    /// the panel controller; and writes to the pins that are not among `known_pins`.
    pub fn record(&mut self, access: bool, known_pins: Option<&[PinId]>) {
        let entries = self.log.access.take();
        self.log.access = access.then(|| entries.unwrap_or_default());
        self.log.pins = known_pins.map(PinRoles::new);
        let seen = self.chip.p.dma_watch.take();
        self.chip.p.dma_watch = access.then(|| seen.unwrap_or_default());
        let lines = [PANEL_RESET, PANEL_ISP].into_iter().filter(|_| access);
        let mut watched: std::collections::BTreeSet<_> = lines.filter_map(pins::pin).collect();
        watched.extend(self.log.pins.iter().flat_map(|r| r.kinds.keys()));
        self.chip.p.pin_watch = (!watched.is_empty()).then(|| PinWatch {
            pins: watched,
            writes: Vec::new(),
        });
    }

    // TRLC-LINKS: REQ-SIM-041, REQ-SIM-110
    /// The GPDMA's accesses, seen by the chip only, join the logs.
    pub(super) fn take_dma_accesses(&mut self) {
        take_pin_writes(&mut self.chip, &mut self.log, None);
        let Some(w) = self.chip.p.dma_watch.as_mut().filter(|w| !w.is_empty()) else {
            return;
        };
        for d in std::mem::take(w) {
            let what = log_name(lpc43xx::reset::logged(d.addr, d.write).unwrap_or(""));
            let how = if d.write { "write" } else { "read" };
            self.log.access(d.at, || {
                format!("{what} dma addr={:#010x} bytes={} {how}", d.addr, d.len)
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-041, REQ-SIM-110
    /// What the loader writes is not the software's doing.
    pub(super) fn forget_pin_writes(&mut self) {
        if let Some(w) = &mut self.chip.p.pin_watch {
            w.writes.retain(|w| w.master == Master::Dma);
        }
    }

    // ---- injections

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-118
    /// The script action `a` has been carried out, `ok` as asked.
    pub fn note_injection(&mut self, a: &Action, ok: bool) {
        if let Some(s) = switch_of(a) {
            self.settle(s);
        }
        if matches!(a, Action::Emmc(EmmcFault::CutAfterWrites(_))) {
            self.settle_cut();
        }
        if !crate::injections::is_injection(a) {
            return;
        }
        let struck = match (ok, a) {
            (false, _) => Struck::Known(false),
            (_, Action::Emmc(EmmcFault::Sector(_))) => Struck::Card(
                self.emmc
                    .as_ref()
                    .map_or(0, |e| e.faults_given().saturating_sub(1)),
            ),
            (_, Action::Emmc(EmmcFault::CutAfterWrites(_))) => Struck::Cut,
            _ => switch_of(a).map_or(Struck::Known(true), |s| Struck::Since(s, self.strikes(s))),
        };
        let what = describe(a);
        self.log.injections.push(Injection { what, struck });
    }

    // TRLC-LINKS: REQ-SIM-118
    /// How often a fault that can be switched on has struck so far.
    fn strikes(&self, s: Switch) -> u64 {
        match s {
            Switch::FailWrites => self.emmc_faults.failed_writes,
            Switch::FailReads => self.emmc_faults.failed_reads,
            Switch::BusModes => self.emmc.as_ref().map_or(0, |e| e.mode_strikes()),
        }
    }

    // TRLC-LINKS: REQ-SIM-118
    /// `s` is switched: whether it struck since the last time is known now.
    fn settle(&mut self, s: Switch) {
        let n = self.strikes(s);
        for i in &mut self.log.injections {
            if let Struck::Since(x, from) = i.struck {
                if x == s {
                    i.struck = Struck::Known(n > from);
                }
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-118
    /// Another cut takes the place of the one before.
    fn settle_cut(&mut self) {
        let cut = self.emmc_faults.cut;
        let open = self.log.injections.iter_mut();
        for i in open.filter(|i| i.struck == Struck::Cut) {
            i.struck = Struck::Known(cut);
        }
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-118
    /// What came of every injection so far, the unreadable sectors of the card included.
    pub fn outcomes(&self) -> Vec<Outcome> {
        let given = |n| self.emmc.as_ref().and_then(|e| e.fault_strikes(n));
        let one = |i: &Injection| {
            let struck = match i.struck {
                Struck::Known(yes) => yes,
                Struck::Since(s, from) => self.strikes(s) > from,
                Struck::Cut => self.emmc_faults.cut,
                Struck::Card(n) => {
                    let (struck, asked) = given(n).unwrap_or((0, 1));
                    return Outcome {
                        what: i.what.clone(),
                        struck,
                        asked,
                    };
                }
            };
            Outcome::once(i.what.clone(), struck)
        };
        let faults = self.log.injections.iter().map(one);
        let flushes = self.refused_flushes().into_iter();
        let bad = |b: &BadSpot| Outcome::once(b.what.to_string(), b.struck > 0);
        let bad = self.bad.iter().map(bad);
        let rest = self
            .unreadable()
            .into_iter()
            .chain(flushes)
            .chain(self.usb0_struck())
            .chain(bad);
        faults.chain(rest).collect()
    }

    // TRLC-LINKS: REQ-SIM-061, REQ-SIM-118
    fn refused_flushes(&self) -> Option<Outcome> {
        let asked = self.model.flushes_refused;
        (asked > 0).then(|| Outcome {
            what: "USB0 flush of a primed endpoint refused".into(),
            struck: asked.saturating_sub(self.chip.p.usb[0].flushes_to_refuse()),
            asked,
        })
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-061, REQ-SIM-118
    /// The faults of USB0 ([`crate::hostmodel::Usb0Faults`]).
    fn usb0_struck(&self) -> Vec<Outcome> {
        let (f, p) = (&self.model.usb0, &self.chip.p);
        let n = p.usb[0].struck();
        let all = [
            (
                f.no_clock,
                "CLK_M4_USB0 never runs",
                p.clocks.ccu1.dead_reads(),
            ),
            (f.in_reset, "USB0 controller reset does not end", n.in_reset),
            (f.primes_stick.is_some(), "USB0 primes do not end", n.primes),
        ];
        let given = all.into_iter().filter(|a| a.0);
        given
            .map(|(_, what, n)| Outcome::once(what.into(), n > 0))
            .collect()
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-118
    /// Each range of unreadable sectors; a long list ([`RANGES_NAMED`]) is one injection, which
    /// has struck when any of its sectors was read.
    fn unreadable(&self) -> Vec<Outcome> {
        let Some(e) = &self.emmc else { return vec![] };
        let n = e.read_errors().len();
        if n > RANGES_NAMED {
            let hit = e.read_error_sectors().any(|(_, s)| s.failed > 0);
            return vec![Outcome::once(
                format!("unreadable sectors, {n} ranges"),
                hit,
            )];
        }
        let one = |r: &devices::emmc::ReadError| {
            let mut hit = e.read_error_sectors().filter(|(_, s)| s.failed > 0);
            let range = r.first..r.first + r.count;
            let what = format!("unreadable sectors {:#x}+{}", r.first, r.count);
            Outcome::once(what, hit.any(|(n, _)| range.contains(&n)))
        };
        e.read_errors().iter().map(one).collect()
    }
}

/// Ranges of unreadable sectors that count as an injection each.
pub const RANGES_NAMED: usize = 16;

// TRLC-LINKS: REQ-SIM-118
/// The fault that `a` switches on or off.
fn switch_of(a: &Action) -> Option<Switch> {
    match a {
        Action::Emmc(EmmcFault::FailWrites(_)) => Some(Switch::FailWrites),
        Action::Emmc(EmmcFault::FailReads(_)) => Some(Switch::FailReads),
        Action::Emmc(EmmcFault::FailsIn(_)) => Some(Switch::BusModes),
        _ => None,
    }
}
