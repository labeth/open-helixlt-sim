// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Loud reporting of unmodelled or questionable behaviour (CONTRIBUTING: "Unknown behaviour is
//! reported loudly"). Every peripheral holds a clone of the chip's [`Diag`]; the board drains it.
//! In strict mode an `unimpl` panics, so tests and bring-up runs stop at the first gap.

use sim_core::Ps;
use std::collections::HashSet;
use std::sync::{Arc, Mutex};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Severity {
    /// Documented behaviour that the model does not implement.
    Unimpl,
    /// Software did something the manual forbids or calls undefined (reserved value, access to
    /// an unclocked block, ...). The model picks a documented-closest behaviour.
    Misuse,
    /// Informational trace (configuration changes worth seeing in a log).
    Info,
}

#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Note {
    pub at: Ps,
    #[cfg_attr(
        feature = "snapshot",
        serde(deserialize_with = "sim_core::snap::leak_str")
    )]
    pub block: sim_core::StaticStr,
    pub sev: Severity,
    pub msg: String,
}

#[derive(Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Inner {
    notes: Vec<Note>,
    strict: bool,
    /// Keep at most this many notes (older ones are dropped, the count is kept).
    cap: usize,
    dropped: u64,
    reports: Reports,
}

/// Reports of one start that are kept; more of them are only counted.
const REPORTS_MAX: usize = 10_000;

/// The `Unimpl` and `Misuse` notes for the log of a run: the same text of a block once per start.
#[derive(Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Reports {
    list: Vec<Note>,
    /// The start that each of `list` belongs to.
    of_start: Vec<u32>,
    #[cfg_attr(
        feature = "snapshot",
        serde(serialize_with = "sim_core::snap::sorted_set")
    )]
    seen: HashSet<String>,
    start: u32,
    /// Length of `list` at that start.
    first: usize,
    left_out: u64,
}

impl Reports {
    // TRLC-LINKS: REQ-SIM-009
    fn key(start: u32, n: &Note) -> String {
        format!("{start} {:?} {}: {}", n.sev, n.block, n.msg)
    }

    // TRLC-LINKS: REQ-SIM-009
    fn add(&mut self, n: &Note) {
        let key = Self::key(self.start, n);
        if n.sev == Severity::Info || self.seen.contains(&key) {
            return;
        }
        if self.list.len().saturating_sub(self.first) >= REPORTS_MAX {
            self.left_out += 1;
            return;
        }
        self.seen.insert(key);
        self.list.push(n.clone());
        self.of_start.push(self.start);
    }

    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-020
    fn rewind(&mut self, m: &Mark) {
        while self.list.len() > m.reports {
            if let (Some(n), Some(start)) = (self.list.pop(), self.of_start.pop()) {
                self.seen.remove(&Self::key(start, &n));
            }
        }
        (self.start, self.first, self.left_out) = (m.start, m.first, m.left_out);
    }
}

/// How far a [`Diag`] was, to forget what came later ([`Diag::rewind`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Mark {
    notes: usize,
    reports: usize,
    start: u32,
    first: usize,
    left_out: u64,
}

/// Shared, cloneable diagnostics sink.
#[derive(Clone)]
pub struct Diag(Arc<Mutex<Inner>>);

impl Default for Diag {
    // TRLC-LINKS: REQ-SIM-009
    fn default() -> Self {
        Diag(Arc::new(Mutex::new(Inner {
            cap: 10_000,
            ..Default::default()
        })))
    }
}

impl Diag {
    // TRLC-LINKS: REQ-SIM-009
    pub fn new() -> Self {
        Self::default()
    }
    // TRLC-LINKS: REQ-SIM-009
    /// Strict: `Unimpl` and `Misuse` panic (for tests and bring-up).
    pub fn set_strict(&self, on: bool) {
        self.0.lock().unwrap().strict = on;
    }
    // TRLC-LINKS: REQ-SIM-009
    /// Record a note (strict mode: panic on anything but `Info`); the oldest note is dropped
    /// once the log is full.
    pub fn note(&self, n: Note) {
        let mut g = self.0.lock().unwrap();
        assert!(
            !g.strict || n.sev == Severity::Info,
            "{} @{} ps: {:?}: {}",
            n.block,
            n.at,
            n.sev,
            n.msg
        );
        g.reports.add(&n);
        if g.notes.len() >= g.cap {
            g.notes.remove(0);
            g.dropped += 1;
        }
        g.notes.push(n);
    }
    // TRLC-LINKS: REQ-SIM-009
    pub fn unimpl(&self, at: Ps, block: &'static str, msg: impl Into<String>) {
        let (sev, msg) = (Severity::Unimpl, msg.into());
        self.note(Note {
            at,
            block,
            sev,
            msg,
        })
    }
    // TRLC-LINKS: REQ-SIM-009
    pub fn misuse(&self, at: Ps, block: &'static str, msg: impl Into<String>) {
        let (sev, msg) = (Severity::Misuse, msg.into());
        self.note(Note {
            at,
            block,
            sev,
            msg,
        })
    }
    // TRLC-LINKS: REQ-SIM-009
    pub fn info(&self, at: Ps, block: &'static str, msg: impl Into<String>) {
        let (sev, msg) = (Severity::Info, msg.into());
        self.note(Note {
            at,
            block,
            sev,
            msg,
        })
    }
    // TRLC-LINKS: REQ-SIM-009
    /// The unit starts (again): a report that came before may come once more.
    pub fn new_start(&self) {
        let r = &mut self.0.lock().unwrap().reports;
        r.start += 1;
        r.first = r.list.len();
    }
    // TRLC-LINKS: REQ-SIM-009
    /// The `Unimpl` and `Misuse` notes from the `from`-th on, each text of a block once per start,
    /// and how many were left out as too many.
    pub fn reports(&self, from: usize) -> (Vec<Note>, u64) {
        let r = &self.0.lock().unwrap().reports;
        let new = r.list.get(from..).unwrap_or_default();
        (new.to_vec(), r.left_out)
    }
    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-020
    pub fn mark(&self) -> Mark {
        let g = self.0.lock().unwrap();
        Mark {
            notes: g.notes.len(),
            reports: g.reports.list.len(),
            start: g.reports.start,
            first: g.reports.first,
            left_out: g.reports.left_out,
        }
    }
    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-020
    /// Forget what came after `m`: a span of time that is run again, or a look at the registers.
    pub fn rewind(&self, m: &Mark) {
        let mut g = self.0.lock().unwrap();
        g.notes.truncate(m.notes);
        g.reports.rewind(m);
    }
    // TRLC-LINKS: REQ-SIM-009
    /// Take all notes collected so far.
    pub fn drain(&self) -> Vec<Note> {
        std::mem::take(&mut self.0.lock().unwrap().notes)
    }
    // TRLC-LINKS: REQ-SIM-009
    /// Copy of the notes without removing them.
    pub fn snapshot(&self) -> Vec<Note> {
        self.0.lock().unwrap().notes.clone()
    }
    // TRLC-LINKS: REQ-SIM-009
    pub fn count(&self, sev: Severity) -> usize {
        self.0
            .lock()
            .unwrap()
            .notes
            .iter()
            .filter(|n| n.sev == sev)
            .count()
    }
}

// Snapshots (feature `snapshot`): a sink is saved with an identity (its order of first
// appearance inside `save_scope`) so that the clones held by the blocks of one chip share one
// sink again after a load (inside `load_scope`).
#[cfg(feature = "snapshot")]
thread_local! {
    static LOADING: std::cell::RefCell<Vec<(u64, Diag)>> = const { std::cell::RefCell::new(Vec::new()) };
    static SAVING: std::cell::RefCell<Vec<usize>> = const { std::cell::RefCell::new(Vec::new()) };
}

#[cfg(feature = "snapshot")]
impl serde::Serialize for Diag {
    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-020
    fn serialize<S: serde::Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        let ptr = Arc::as_ptr(&self.0) as usize;
        let id = SAVING.with(|l| {
            let mut l = l.borrow_mut();
            match l.iter().position(|&p| p == ptr) {
                Some(i) => i as u64,
                None => {
                    l.push(ptr);
                    (l.len() - 1) as u64
                }
            }
        });
        let inner = self.0.lock().unwrap();
        (id, &*inner).serialize(s)
    }
}

#[cfg(feature = "snapshot")]
impl<'de> serde::Deserialize<'de> for Diag {
    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-020
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let (id, inner): (u64, Inner) = serde::Deserialize::deserialize(d)?;
        Ok(LOADING.with(|l| {
            let mut l = l.borrow_mut();
            if let Some((_, g)) = l.iter().find(|(i, _)| *i == id) {
                return g.clone();
            }
            let g = Diag(Arc::new(Mutex::new(inner)));
            l.push((id, g.clone()));
            g
        }))
    }
}

// TRLC-LINKS: REQ-SIM-009, REQ-SIM-020
/// Run a serialization of one snapshot: sinks get identities in order of appearance.
#[cfg(feature = "snapshot")]
pub fn save_scope<R>(f: impl FnOnce() -> R) -> R {
    SAVING.with(|l| l.borrow_mut().clear());
    let r = f();
    SAVING.with(|l| l.borrow_mut().clear());
    r
}

// TRLC-LINKS: REQ-SIM-009, REQ-SIM-020
/// Run a deserialization of one snapshot: sinks saved as one are shared again inside `f`.
#[cfg(feature = "snapshot")]
pub fn load_scope<R>(f: impl FnOnce() -> R) -> R {
    LOADING.with(|l| l.borrow_mut().clear());
    let r = f();
    LOADING.with(|l| l.borrow_mut().clear());
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-009
    /// Each text of a block once per start; a rewind forgets later ones, so that they can come again.
    #[test]
    fn reports_come_once_per_start() {
        let d = Diag::new();
        let texts = |from| {
            let (v, left) = d.reports(from);
            assert_eq!(left, 0);
            v.iter()
                .map(|n| format!("{} {}: {}", n.at, n.block, n.msg))
                .collect::<Vec<_>>()
        };
        d.info(1, "USB0", "a");
        d.misuse(2, "USB0", "a");
        d.misuse(3, "USB0", "a");
        d.unimpl(4, "USB1", "a");
        assert_eq!(texts(0), ["2 USB0: a", "4 USB1: a"]);
        let m = d.mark();
        d.new_start();
        d.misuse(5, "USB0", "a");
        d.misuse(6, "USB0", "b");
        assert_eq!(texts(2), ["5 USB0: a", "6 USB0: b"]);
        d.rewind(&m);
        d.misuse(7, "USB0", "a");
        d.misuse(8, "USB0", "b");
        assert_eq!(texts(2), ["8 USB0: b"]);
        assert_eq!(texts(9), Vec::<String>::new());
    }

    // TRLC-LINKS: REQ-SIM-009
    #[test]
    fn too_many_reports_are_counted() {
        let d = Diag::new();
        for k in 0..REPORTS_MAX + 3 {
            d.misuse(0, "X", k.to_string());
        }
        d.new_start();
        d.misuse(0, "X", "0");
        let (v, left) = d.reports(0);
        assert_eq!((v.len(), left), (REPORTS_MAX + 1, 3));
    }
}
