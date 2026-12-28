// ENGMODEL-OWNER-UNIT: FU-BOARD
//! What a script or an option asked to go wrong, and whether it did: a fault that never struck
//! proves nothing, so the end of a run names it (`helixlt-sim run`, the `injections:` line).

use crate::script::{Action, EmmcFault, UsbAction};
use devices::emmc_fault::{BusModes, Fault, FaultKind, ANY_SECTOR};

/// Faults that stay on until they are switched off; the index of their counters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Switch {
    FailWrites,
    FailReads,
    BusModes,
}

/// How to know whether an injection struck.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Struck {
    Known(bool),
    /// The n-th fault given to the card, which counts for itself.
    Card(usize),
    /// Switched on when the counter of its strikes was at this value.
    Since(Switch, u64),
    /// The power cut after a number of blocks.
    Cut,
}

#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Injection {
    pub what: String,
    pub struck: Struck,
}

/// How [`describe`] begins for a script line that gives the loader other keys.
const LOADER_LINE: &str = "host Loader(";

impl Injection {
    // TRLC-LINKS: REQ-SIM-117, REQ-SIM-118
    /// A `loader` line of the script: it chooses the loader of the next starts and does nothing
    /// to the unit.
    pub fn sets_the_loader(&self) -> bool {
        self.what.starts_with(LOADER_LINE)
    }
}

/// What came of an injection: how often it struck, of how often it was to.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Outcome {
    pub what: String,
    pub struck: u32,
    pub asked: u32,
}

impl Outcome {
    // TRLC-LINKS: REQ-SIM-118
    /// For something that happens once.
    pub fn once(what: String, struck: bool) -> Self {
        Outcome {
            what,
            struck: u32::from(struck),
            asked: 1,
        }
    }
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-118
/// The script action makes something go wrong (or happen to the USB port); one that ends a fault,
/// and one that is an input of a player, does not.
pub fn is_injection(a: &Action) -> bool {
    match a {
        Action::Emmc(f) => !ends_a_fault(f),
        Action::Usb(u) => matches!(
            u,
            UsbAction::Unplug | UsbAction::Plug | UsbAction::Port { .. }
        ),
        Action::Host(_) | Action::PowerCut => true,
        _ => false,
    }
}

// TRLC-LINKS: REQ-SIM-118
/// The action in the words of the log.
pub fn describe(a: &Action) -> String {
    match a {
        Action::Emmc(EmmcFault::Sector(f)) => describe_fault(f),
        Action::Emmc(f) => format!("card {f:?}"),
        Action::Usb(u) => format!("USB port {u:?}"),
        Action::Host(h) => format!("host {h:?}"),
        _ => format!("{a:?}"),
    }
}

// TRLC-LINKS: REQ-SIM-118
fn describe_fault(f: &Fault) -> String {
    let place = match (f.kind, f.sector) {
        (FaultKind::Command(i, _), _) => format!("cmd{i}"),
        (_, ANY_SECTOR) => "any lba".into(),
        (_, s) => format!("lba={s:#x}"),
    };
    let nth = match f.after {
        0 => String::new(),
        n => format!(" from access {} on", u64::from(n) + 1),
    };
    format!("card fault {} at {place}{nth}", f.kind.name())
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-118
fn ends_a_fault(f: &EmmcFault) -> bool {
    match f {
        EmmcFault::FailWrites(on) | EmmcFault::FailReads(on) | EmmcFault::Busy(on) => !on,
        EmmcFault::FailsIn(m) => *m == BusModes::default(),
        EmmcFault::CutAfterWrites(_) | EmmcFault::Sector(_) => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-117, REQ-SIM-118
    #[test]
    fn a_loader_line_is_known_among_the_injections() {
        for (line, want) in [("loader check=crc", true), ("reset pin", false)] {
            let s = crate::script::parse(&format!("0 {line}")).unwrap();
            let i = Injection {
                what: describe(&s[0].action),
                struck: Struck::Known(true),
            };
            assert_eq!(i.sets_the_loader(), want, "{i:?}");
        }
    }

    // TRLC-LINKS: REQ-SIM-118
    #[test]
    fn what_counts_as_an_injection() {
        for (line, want) in [
            ("emmc fault read-crc any", true),
            ("emmc fail-reads on", true),
            ("emmc fail-reads off", false),
            ("emmc busy off", false),
            ("emmc fails-in hs", true),
            ("emmc fails-in none", false),
            ("emmc cut-after-writes 3", true),
            ("core m0 hang", true),
            ("reset pin", true),
            ("powercycle", true),
            ("powercut", true),
            ("usb bus-reset in 3ms", true),
            ("usb unplug", true),
            ("usb config 1", false),
            ("fs 3 press", false),
            ("stop", false),
        ] {
            let s = crate::script::parse(&format!("0 {line}")).unwrap();
            assert_eq!(is_injection(&s[0].action), want, "{line}");
        }
    }
}
