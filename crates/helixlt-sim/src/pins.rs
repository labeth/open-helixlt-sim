// ENGMODEL-OWNER-UNIT: FU-CLI
//! `--driven-pins FILE`: every pin that the software drives at any time of the run has to stand in a
//! list of pins that are known to be outputs of that chip on this board. Two outputs that work
//! against each other can damage a unit; a simulator run without the check does not show it.
//!
//! The file: one pin per line, `chip | pin | signal | source`; empty lines and lines that start with
//! `#` are skipped. `chip` is `host`, `dsp1`, `dsp2` or `panel`; `pin` as the chip's manual names it
//! (`P3_1`, `DAI5`, `DPI2`, `FLAG3`, `P0.15`). `source` starts with one of [`Source::NAMES`].

use board::helix::HelixBoard;
use board::hostmodel::PinKind;
use sim_core::driven::DrivenPin;
use sim_core::{Ps, PS_PER_S};
use std::collections::BTreeMap;
use std::path::Path;

/// Exit status of a run whose driven pins do not pass.
pub(crate) const EXIT: u8 = 12;

const CHIPS: [&str; 4] = ["host", "dsp1", "dsp2", "panel"];

/// Where it is known from that the pin is an output of the chip on this board.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Source {
    Known,
    /// A specification names the pin as an output, but where that was learnt is not recorded.
    NotRecorded,
    /// In no specification: driving it is an error.
    Guess,
    /// A specification says that the board drives the pin: driving it is an error.
    Never,
}

impl Source {
    const NAMES: [(&'static str, Source); 6] = [
        ("manual", Source::Known),
        ("maker's firmware", Source::Known),
        ("measured", Source::Known),
        ("not recorded", Source::NotRecorded),
        ("guess", Source::Guess),
        ("never", Source::Never),
    ];

    // TRLC-LINKS: REQ-SIM-110
    /// The kind of the text `s`: a name of [`Source::NAMES`], alone or before a comma.
    fn parse(s: &str) -> Option<Source> {
        let kind = s.split_once(',').map_or(s, |(k, _)| k).trim_end();
        let names = Source::NAMES.iter();
        names.clone().find(|n| n.0 == kind).map(|n| n.1)
    }
}

/// The pins of a list file, by chip and pin.
#[derive(Debug)]
pub(crate) struct List(BTreeMap<(&'static str, String), Source>);

impl List {
    // TRLC-LINKS: REQ-SIM-110
    pub(crate) fn load(p: &Path) -> Result<List, String> {
        let text = std::fs::read_to_string(p).map_err(|e| format!("{}: {e}", p.display()))?;
        List::parse(&text).map_err(|e| format!("{}: {e}", p.display()))
    }

    // TRLC-LINKS: REQ-SIM-110
    fn parse(text: &str) -> Result<List, String> {
        let mut pins = BTreeMap::new();
        for (n, l) in (1..).zip(text.lines().map(str::trim)) {
            if l.is_empty() || l.starts_with('#') {
                continue;
            }
            let (key, source) = entry(l).map_err(|e| format!("line {n}: {e}"))?;
            if pins.contains_key(&key) {
                return Err(format!("line {n}: {} {} stands there twice", key.0, key.1));
            }
            pins.insert(key, source);
        }
        Ok(List(pins))
    }

    // TRLC-LINKS: REQ-SIM-110
    /// What the list says of `pin` of `chip`.
    fn source(&self, chip: &str, pin: &str) -> Option<Source> {
        let listed = self.0.iter().find(|(k, _)| k.0 == chip && k.1 == pin);
        listed.map(|l| *l.1)
    }

    // TRLC-LINKS: REQ-SIM-110
    /// The host's pins whose role is known, outputs and inputs, for `--pin-writes`.
    pub(crate) fn known_host_pins(&self) -> Vec<lpc43xx::pins::PinId> {
        let host = self.0.iter().filter(|(k, _)| k.0 == "host");
        let known = host.filter(|(_, s)| **s != Source::Guess);
        known
            .filter_map(|(k, _)| lpc43xx::pins::pin(&k.1))
            .collect()
    }

    // TRLC-LINKS: REQ-SIM-110
    /// What is wrong with the driven pin `d` of `chip`.
    fn faults(&self, chip: &str, d: &DrivenPin) -> Vec<String> {
        let bad = match self.source(chip, &d.pin) {
            None => Some("driven, but not in the list"),
            Some(Source::Guess) => Some("driven, but the list has only a guess for it"),
            Some(Source::Never) => Some("driven, but by the list the board drives this pin"),
            Some(Source::NotRecorded | Source::Known) => None,
        };
        let fight = d.fight.map(secs);
        let fight = fight.map(|t| format!("the board drives this pin too, first at {t:.6} s"));
        let what = format!("{chip} {} ({}, first at {:.6} s)", d.pin, d.by, secs(d.at));
        let all = bad.map(String::from).into_iter().chain(fight);
        all.map(|f| format!("error: {what}: {f}")).collect()
    }

    // TRLC-LINKS: REQ-SIM-110
    /// The pins of `chip` in the list that it may drive and that are not among `driven`.
    fn idle(&self, chip: &str, driven: &[DrivenPin]) -> Vec<&str> {
        let mine = self.0.iter().filter(|(k, _)| k.0 == chip);
        mine.filter(|(_, s)| **s != Source::Never)
            .filter(|(k, _)| !driven.iter().any(|d| d.pin == k.1))
            .map(|(k, _)| k.1.as_str())
            .collect()
    }

    // TRLC-LINKS: REQ-SIM-110
    /// Whether the list has a pin that `chip` may drive.
    fn may_drive(&self, chip: &str) -> bool {
        let mut mine = self.0.iter().filter(|(k, _)| k.0 == chip);
        mine.any(|(_, s)| matches!(s, Source::Known | Source::NotRecorded))
    }

    // TRLC-LINKS: REQ-SIM-110
    /// The report on `driven` of `chip`, and whether it passes. A chip that drives nothing passes only
    /// if the list has no pin that it may drive.
    fn compare(&self, chip: &str, driven: &[DrivenPin]) -> (Vec<String>, bool) {
        if driven.is_empty() && !self.may_drive(chip) {
            let line = format!("{chip}: drives no pin, none in the list that it may drive");
            return (vec![line], true);
        }
        let mut out: Vec<String> = driven.iter().flat_map(|d| self.faults(chip, d)).collect();
        if driven.is_empty() {
            out.push(format!(
                "error: {chip}: no driven pin seen, nothing compared"
            ));
        }
        let ok = out.is_empty();
        let pins = driven.iter().map(|d| d.pin.as_str());
        let open: Vec<&str> = pins
            .filter(|p| self.source(chip, p) == Some(Source::NotRecorded))
            .collect();
        out.push(format!(
            "{chip}: {} driven pins compared, {} of them with a source not recorded{}{}",
            driven.len(),
            open.len(),
            named(": ", &open),
            named("; in the list, not driven: ", &self.idle(chip, driven))
        ));
        (out, ok)
    }
}

// TRLC-LINKS: REQ-SIM-110
/// `pins` after `lead`, nothing if there are none.
fn named(lead: &str, pins: &[&str]) -> String {
    match pins {
        [] => String::new(),
        _ => format!("{lead}{}", pins.join(" ")),
    }
}

// TRLC-LINKS: REQ-SIM-110
fn secs(t: Ps) -> f64 {
    t as f64 / PS_PER_S as f64
}

// TRLC-LINKS: REQ-SIM-110
/// One line of the list.
fn entry(l: &str) -> Result<((&'static str, String), Source), String> {
    let f: Vec<&str> = l.split('|').map(str::trim).collect();
    let [chip, pin, signal, source] = f[..] else {
        return Err("needs four fields: chip | pin | signal | source".into());
    };
    let chip = CHIPS.into_iter().find(|&c| c == chip);
    let chip = chip.ok_or_else(|| format!("chip is one of {}", CHIPS.join(", ")))?;
    if !pin_exists(chip, pin) {
        return Err(format!("{chip} has no pin `{pin}`"));
    }
    if signal.is_empty() {
        return Err("no signal".into());
    }
    let source = Source::parse(source).ok_or_else(|| {
        let names = Source::NAMES.map(|n| n.0).join(", ");
        format!("source `{source}`: starts with one of {names}, then a comma and the place")
    })?;
    Ok(((chip, pin.to_string()), source))
}

// TRLC-LINKS: REQ-SIM-110
fn pin_exists(chip: &str, pin: &str) -> bool {
    match chip {
        "host" => lpc43xx::pins::pin(pin).is_some(),
        "panel" => {
            let mut all = (0..6u8).flat_map(|p| (0..32u8).map(move |n| (p, n)));
            all.any(|(p, n)| n < lpc40xx::iocon::pins_in_port(p) && pin == format!("P{p}.{n}"))
        }
        _ => [("FLAG", 0..4), ("DAI", 1..21), ("DPI", 1..15)]
            .into_iter()
            .any(|(k, r)| r.into_iter().any(|n| pin == format!("{k}{n}"))),
    }
}

// TRLC-LINKS: REQ-SIM-110
/// Compare what each chip that ran has driven with the list; the report goes to stderr. True if all
/// passes.
pub(crate) fn check(hb: &HelixBoard, list: &List) -> bool {
    let mut ok = true;
    let mut say = |lines: Vec<String>, pass: bool| {
        ok &= pass;
        lines.iter().for_each(|l| eprintln!("driven pins: {l}"));
    };
    for (chip, driven) in hb.driven_pins() {
        let (lines, pass) = list.compare(chip, &driven);
        say(lines, pass);
    }
    for (net, at, who) in hb.board.fabric.fights() {
        let line = format!(
            "error: net {net}: driven by {who} at once, first at {:.6} s",
            secs(*at)
        );
        say(vec![line], false);
    }
    ok
}

// TRLC-LINKS: REQ-SIM-110
/// `--pin-writes`: how many there were of each kind.
pub(crate) fn writes_line(hb: &HelixBoard) -> Option<String> {
    let h = hb.board.get::<crate::Host>(hb.ids.host)?;
    let counts = h.log.pins.as_ref()?.counts;
    let kinds = PinKind::ALL.iter().zip(counts);
    let fields: String = kinds.map(|(k, n)| format!(" {}={n}", k.name())).collect();
    Some(format!("pin writes:{fields}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIST: &str = "# a comment\n\n\
        host | P3_1 | reset | manual, board part X\n\
        dsp1 | DAI5 | data | not recorded, spec 05 \u{a7}1.1\n\
        dsp1 | DAI6 | data | guess\n\
        dsp1 | DAI1 | frame clock | never, spec 05 \u{a7}1.1\n\
        dsp1 | FLAG3 | ready | maker's firmware, in the simulator\n\
        panel | P0.15 | led | measured\n";

    fn pin(name: &str) -> DrivenPin {
        DrivenPin {
            pin: name.into(),
            at: PS_PER_S,
            by: "x".into(),
            fight: None,
        }
    }

    // TRLC-LINKS: REQ-SIM-110
    #[test]
    fn a_list_is_read_strictly() {
        assert_eq!(List::parse(LIST).unwrap().0.len(), 6);
        let more = format!("{LIST}host | P8_0 | sense | never\nhost | P9_3 | output 2 | guess\n");
        let known = List::parse(&more).unwrap().known_host_pins();
        let name = |id: &lpc43xx::pins::PinId| lpc43xx::pins::def(*id).name;
        assert_eq!(known.iter().map(name).collect::<Vec<_>>(), ["P3_1", "P8_0"]);
        for bad in [
            "host | P3_1 | reset",
            "dsp3 | DAI5 | data | guess",
            "dsp1 | DAI21 | data | guess",
            "dsp1 | FLAG4 | data | guess",
            "host | P0.15 | data | guess",
            "panel | P9.1 | data | guess",
            "dsp1 | DAI5 | | guess",
            "dsp1 | DAI5 | data |",
            "dsp1 | DAI5 | data | spec 05",
            "dsp1 | DAI5 | data | guesswork",
            "dsp1 | DAI5 | a | guess\ndsp1 | DAI5 | b | guess",
        ] {
            assert!(List::parse(bad).is_err(), "{bad}");
        }
    }

    // TRLC-LINKS: REQ-SIM-110
    #[test]
    fn driven_pins_are_judged_by_the_list() {
        let l = List::parse(LIST).unwrap();
        let (out, ok) = l.compare("dsp1", &[pin("DAI5"), pin("FLAG3")]);
        assert!(ok, "{out:?}");
        assert_eq!(
            out,
            [
                "dsp1: 2 driven pins compared, 1 of them with a source not recorded: DAI5; in the \
              list, not driven: DAI6"
            ]
        );
        let judged = |chip: &str, d: &[DrivenPin], why: &str| {
            let (out, ok) = l.compare(chip, d);
            assert!(!ok && out[0].contains(why), "{out:?}");
        };
        judged("dsp1", &[pin("DAI6")], "only a guess");
        judged("dsp1", &[pin("DAI1")], "the board drives this pin");
        judged("dsp1", &[pin("DAI4")], "not in the list");
        judged("dsp2", &[pin("DAI5")], "not in the list");
        judged("dsp1", &[], "nothing compared");
        judged("panel", &[], "nothing compared");
        let fight = DrivenPin {
            fight: Some(PS_PER_S),
            ..pin("FLAG3")
        };
        judged("dsp1", &[fight], "the board drives this pin too");
    }

    // TRLC-LINKS: REQ-SIM-110
    #[test]
    fn a_chip_without_a_pin_to_drive_may_drive_none() {
        let only_barred = "panel | P0.15 | led | guess\npanel | P0.16 | key | never\n";
        for list in ["", only_barred] {
            let l = List::parse(list).unwrap();
            let (out, ok) = l.compare("panel", &[]);
            assert!(ok && out[0].contains("drives no pin"), "{out:?}");
            assert!(!l.compare("panel", &[pin("P0.15")]).1);
        }
    }
}
