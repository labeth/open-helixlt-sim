// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! Diagnostics: every model choice the manuals leave open, every access to something not
//! modelled, and every dangerous condition (code read protection) is recorded here with its
//! simulation time. Repeated reports with the same key are counted, not repeated.

use sim_core::Ps;
use std::collections::HashMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Severity {
    /// Normal events worth a trace line (boot decisions, ISP commands).
    Info,
    /// Firmware did something the manual says not to do, or the model had to choose.
    Warn,
    /// Behaviour not modelled (`unimpl!` in CONTRIBUTING terms): the result is a guess.
    Unimpl,
    /// A condition that would make a real part unrecoverable or unprogrammable.
    Danger,
}

#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Report {
    pub at: Ps,
    pub severity: Severity,
    pub key: String,
    pub msg: String,
}

/// What happens when firmware uses unmodelled behaviour (REQ-SIM-009).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Policy {
    /// Report and continue with the documented fallback (read as zero, write ignored).
    #[default]
    Continue,
    /// Report and ask the board to stop the simulation (`Diag::stop` is set).
    Stop,
}

#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Diag {
    pub reports: Vec<Report>,
    #[cfg_attr(
        feature = "snapshot",
        serde(serialize_with = "sim_core::snap::sorted_map")
    )]
    counts: HashMap<String, u64>,
    /// Print Warn and above to stderr as they happen (default on; tests turn it off).
    pub echo: bool,
    /// Upper bound on stored Info reports (Warn and above are always stored once per key).
    pub max_info: usize,
    info_n: usize,
    /// Policy for `Severity::Unimpl` and `Severity::Danger` reports.
    pub policy: Policy,
    /// Set by an Unimpl/Danger report under `Policy::Stop`; the board stops and clears it.
    pub stop: Option<Report>,
    /// Program counter of the access being handled (set by the chip from the board's context),
    /// appended to every report.
    pub pc: Option<u32>,
}

impl Diag {
    // TRLC-LINKS: REQ-SIM-009
    pub fn new() -> Self {
        Diag {
            echo: true,
            max_info: 100_000,
            ..Default::default()
        }
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Record `msg` under `key`. Only the first report per key is stored; later ones are counted.
    fn report(&mut self, (at, severity): (Ps, Severity), key: &str, msg: impl Into<String>) {
        // Stop policy: every occurrence counts, not only the first.
        if self.stopping(severity) && self.counts.contains_key(key) {
            self.stop = Some(Report {
                at,
                severity,
                key: key.to_string(),
                msg: String::new(),
            });
        }
        if !self.first_of(key) || !self.admit(severity) {
            return;
        }
        let r = Report {
            at,
            severity,
            key: key.to_string(),
            msg: self.with_pc(msg.into()),
        };
        self.echo_report(&r);
        if self.stopping(severity) {
            self.stop = Some(r.clone());
        }
        self.reports.push(r);
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Whether a report of `severity` now sets `stop` (Unimpl/Danger under `Policy::Stop`).
    fn stopping(&self, severity: Severity) -> bool {
        severity >= Severity::Unimpl && self.policy == Policy::Stop && self.stop.is_none()
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Count one occurrence of `key`; true for the first one.
    fn first_of(&mut self, key: &str) -> bool {
        let c = self.counts.entry(key.to_string()).or_insert(0);
        *c += 1;
        *c == 1
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Info reports are stored up to `max_info`; the others always.
    fn admit(&mut self, severity: Severity) -> bool {
        if severity != Severity::Info {
            return true;
        }
        if self.info_n >= self.max_info {
            return false;
        }
        self.info_n += 1;
        true
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Append the program counter of the access being handled, if known.
    fn with_pc(&self, msg: String) -> String {
        match self.pc {
            Some(pc) => format!("{msg} (pc {pc:#010x})"),
            None => msg,
        }
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Print Warn and above to stderr when `echo` is on.
    fn echo_report(&self, r: &Report) {
        if self.echo && r.severity >= Severity::Warn {
            eprintln!(
                "lpc40xx [{:?}] t={} ps {}: {}",
                r.severity, r.at, r.key, r.msg
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Record a normal event worth a trace line (de-duplicated by `key`).
    pub fn info(&mut self, at: Ps, key: &str, msg: impl Into<String>) {
        self.report((at, Severity::Info), key, msg);
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Record firmware misuse or a model choice (de-duplicated by `key`).
    pub fn warn(&mut self, at: Ps, key: &str, msg: impl Into<String>) {
        self.report((at, Severity::Warn), key, msg);
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Record use of unmodelled behaviour (de-duplicated by `key`; may stop under `Policy::Stop`).
    pub fn unimpl(&mut self, at: Ps, key: &str, msg: impl Into<String>) {
        self.report((at, Severity::Unimpl), key, msg);
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Record a condition that would brick a real part (de-duplicated by `key`).
    pub fn danger(&mut self, at: Ps, key: &str, msg: impl Into<String>) {
        self.report((at, Severity::Danger), key, msg);
    }

    // TRLC-LINKS: REQ-SIM-041
    /// Info that is stored every time (not de-duplicated), e.g. ISP command trace.
    pub fn trace(&mut self, at: Ps, msg: impl Into<String>) {
        if self.info_n < self.max_info {
            self.info_n += 1;
            let msg = msg.into();
            self.reports.push(Report {
                at,
                severity: Severity::Info,
                key: String::new(),
                msg,
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-009
    pub fn count(&self, key: &str) -> u64 {
        self.counts.get(key).copied().unwrap_or(0)
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Reports at or above `s`.
    pub fn at_least(&self, s: Severity) -> impl Iterator<Item = &Report> {
        self.reports.iter().filter(move |r| r.severity >= s)
    }

    // TRLC-LINKS: REQ-SIM-009
    pub fn has(&self, key_prefix: &str) -> bool {
        self.reports.iter().any(|r| r.key.starts_with(key_prefix))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-009
    #[test]
    fn dedup_and_stop_policy() {
        let mut d = Diag::new();
        d.echo = false;
        d.pc = Some(0x1234);
        d.unimpl(5, "k", "first");
        d.unimpl(6, "k", "again");
        assert_eq!(d.count("k"), 2);
        assert_eq!(d.reports.len(), 1);
        assert!(d.reports[0].msg.contains("0x00001234"));
        assert!(d.stop.is_none());
        d.policy = Policy::Stop;
        d.unimpl(7, "k", "third");
        assert_eq!(d.stop.as_ref().unwrap().at, 7);
    }
}
