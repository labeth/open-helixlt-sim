// ENGMODEL-OWNER-UNIT: FU-CLI
//! `run --verdict RULES`: classify a boot as `recovered`, `bricked` or `undecided` from generic
//! observations of the board, and stop the run as soon as the answer is known.
//!
//! Observations (all generic hardware facts, no firmware knowledge in the simulator):
//! - a host core executes an address named in the rules (counted by the core model as the
//!   instruction starts, with its cycle; the core never stops for it, so the run is unchanged:
//!   comparable to a DWT PC-match comparator, Armv7-M ARM C1.8);
//! - a host core is locked up (Armv7-M ARM B1.5.15) or is in a fault handler: IPSR 3 HardFault,
//!   4-6 MemManage/BusFault/UsageFault (B1.5.2), sampled after every main-loop step (at most
//!   1 ms of simulated time apart);
//! - the device attaches to the USB host of the run (pull-up seen, USB 2.0 §7.1.7.3) or is
//!   configured (a SET_CONFIGURATION request with a non-zero value completes its status stage,
//!   USB 2.0 §9.4.7), or sends data to the host on a non-control endpoint (a non-empty DATA
//!   packet answering an IN token for an endpoint other than 0, USB 2.0 §8.5.2: some function
//!   on the device replied to a client);
//! - simulated time.
//!
//! Rules file: one rule per line, `#` starts a comment, a reason is a double-quoted string.
//!
//! ```text
//! milestone NAME COND           # NAME is reached when COND holds (first time)
//! bricked "REASON" COND         # final: the run stops
//! undecided "REASON" COND       # final: the run stops
//! needs-dsp "REASON" COND       # with --no-dsp only: final undecided (the run left the part
//!                               # of the firmware --no-dsp is exact for)
//! recovered when A[,B...] [unless C[,D...]] [stop]
//!                               # all of A, B reached and none of C, D: recovered; with
//!                               # `stop` final, else provisional (a later bricked or
//!                               # undecided decision, or reaching C or D, replaces it)
//! budget TIME [bricked|undecided "REASON"]
//!                               # simulated time TIME reached without a final decision
//!                               # (default: undecided "simulated-time budget exhausted")
//! COND:
//!   pc ADDR [m0] [count>N | for>TIME]   # the M4 (or M0) executes ADDR: the first time, more
//!                                       # than N times, or again more than TIME after the first
//!   lockup | hardfault | fault-handler>TIME
//!   usb-attached | usb-configured | usb-data-in
//!   no usb-attached by TIME | no usb-configured by TIME | no usb-data-in by TIME
//!   no milestone NAME by TIME
//! ```
//!
//! `run --verdict-hold`: a `recovered ... stop` rule does not end the run; its recovery stays
//! provisional (as without `stop`) until something else ends the run, typically the program
//! driving it (SIGTERM) once a client session on the booted unit is done. A later bricked or
//! undecided decision, the budget included, still replaces it.
//!
//! The run ends with exactly one line `verdict: KIND reason="..." at=SECONDS milestones=A,B`
//! (`-` for none) on standard error and exit status 0 (recovered), 10 (bricked) or
//! 11 (undecided). Without a final decision the provisional one counts; without one at all the
//! verdict is undecided with the reason the run ended.
//!
//! Limits: poll-loop fast-forward skips whole iterations of a detected polling loop, so a PC
//! inside such a loop is counted only for the iterations actually executed; fault states are
//! sampled, so a fault handler that returns within one step can be missed (name its address with
//! a `pc` rule to catch every entry).

use crate::Host;
use board::core::ArmCore;
use board::helix::HelixBoard;
use sim_core::usb::Handshake;
use sim_core::{Ps, PS_PER_S};
use std::collections::HashMap;
use std::path::Path;
use std::process::ExitCode;
use std::sync::{Arc, Mutex};
use usbip::trace::{BusEvent, TokenPid, TraceEvent, TraceSink};

/// The three outcomes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Kind {
    Recovered,
    Bricked,
    Undecided,
}

impl Kind {
    // TRLC-LINKS: REQ-SIM-023
    fn name(self) -> &'static str {
        match self {
            Kind::Recovered => "recovered",
            Kind::Bricked => "bricked",
            Kind::Undecided => "undecided",
        }
    }
    /// Exit status of the run.
    // TRLC-LINKS: REQ-SIM-023
    pub(crate) fn code(self) -> u8 {
        match self {
            Kind::Recovered => 0,
            Kind::Bricked => 10,
            Kind::Undecided => 11,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum UsbEv {
    Attached,
    Configured,
    /// Non-empty data from the device on a non-control IN endpoint.
    DataIn,
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum Event {
    Usb(UsbEv),
    Milestone(String),
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum Cond {
    Pc {
        m4: bool,
        addr: u32,
        more_than: Option<u64>,
        longer_than: Option<Ps>,
    },
    Lockup,
    HardFault,
    FaultHandler(Ps),
    Usb(UsbEv),
    Missing {
        what: Event,
        by: Ps,
    },
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum Action {
    Milestone(String),
    Final(Kind, String),
    NeedsDsp(String),
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct Rule {
    line: usize,
    action: Action,
    cond: Cond,
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct Recover {
    all: Vec<String>,
    unless: Vec<String>,
    stop: bool,
}

/// A parsed rules file.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct Rules {
    rules: Vec<Rule>,
    recover: Vec<Recover>,
    budget: Option<(Ps, Kind, String)>,
}

/// A decision: outcome, reason, simulated time.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Decision {
    pub(crate) kind: Kind,
    pub(crate) reason: String,
    pub(crate) at: Ps,
}

// ---- parsing

/// Words of a line up to a `#` comment; a double-quoted string is one word (without the
/// quotes).
// TRLC-LINKS: REQ-SIM-023
fn words(line: &str) -> Result<Vec<String>, String> {
    let mut out = Vec::new();
    let mut rest = line.trim();
    while !rest.is_empty() {
        if let Some(q) = rest.strip_prefix('"') {
            let end = q.find('"').ok_or("unterminated \"")?;
            out.push(q[..end].to_string());
            rest = q[end + 1..].trim_start();
        } else if rest.starts_with('#') {
            break;
        } else {
            let end = rest.find(char::is_whitespace).unwrap_or(rest.len());
            out.push(rest[..end].to_string());
            rest = rest[end..].trim_start();
        }
    }
    Ok(out)
}

// TRLC-LINKS: REQ-SIM-023
fn time(s: &str) -> Result<Ps, String> {
    board::script::parse_time(s)
}

// TRLC-LINKS: REQ-SIM-023
fn addr(s: &str) -> Result<u32, String> {
    let h = s
        .strip_prefix("0x")
        .ok_or_else(|| format!("address {s}: write it as 0x..."))?;
    u32::from_str_radix(h, 16)
        .map(|a| a & !1)
        .map_err(|e| format!("address {s}: {e}"))
}

// TRLC-LINKS: REQ-SIM-023
fn name(s: &str) -> Result<String, String> {
    let ok = !s.is_empty()
        && s.chars()
            .all(|c| matches!(c, 'a'..='z' | '0'..='9' | '-' | '_'));
    ok.then(|| s.to_string())
        .ok_or_else(|| format!("milestone name {s:?}: use a-z, 0-9, - and _"))
}

// TRLC-LINKS: REQ-SIM-023
fn names(s: &str) -> Result<Vec<String>, String> {
    s.split(',').map(name).collect()
}

// TRLC-LINKS: REQ-SIM-023
fn cond(w: &[String]) -> Result<Cond, String> {
    let w: Vec<&str> = w.iter().map(String::as_str).collect();
    let unknown = || format!("unknown condition {:?}", w.join(" "));
    match w.as_slice() {
        ["pc", a, rest @ ..] => pc_cond(a, rest),
        ["lockup"] => Ok(Cond::Lockup),
        ["hardfault"] => Ok(Cond::HardFault),
        ["no", what @ .., "by", t] => Ok(Cond::Missing {
            what: event(what)?.ok_or_else(unknown)?,
            by: time(t)?,
        }),
        [x] => match x.strip_prefix("fault-handler>") {
            Some(t) => Ok(Cond::FaultHandler(time(t)?)),
            None => usb_event(x).map(Cond::Usb).ok_or_else(unknown),
        },
        _ => Err(unknown()),
    }
}

// TRLC-LINKS: REQ-SIM-023
/// `pc ADDR` with its options.
fn pc_cond(a: &str, options: &[&str]) -> Result<Cond, String> {
    let (mut m4, mut more_than, mut longer_than) = (true, None, None);
    for x in options {
        if ["m0", "m4"].contains(x) {
            m4 = *x == "m4";
        } else if let Some(n) = x.strip_prefix("count>") {
            more_than = Some(n.parse::<u64>().map_err(|e| format!("{x}: {e}"))?);
        } else if let Some(t) = x.strip_prefix("for>") {
            longer_than = Some(time(t)?);
        } else {
            return Err(format!("pc: unknown {x:?} (m0, count>N, for>TIME)"));
        }
    }
    if more_than.is_some() && longer_than.is_some() {
        return Err("pc: count> and for> together".into());
    }
    Ok(Cond::Pc {
        m4,
        addr: addr(a)?,
        more_than,
        longer_than,
    })
}

// TRLC-LINKS: REQ-SIM-023
/// What a `no ... by` condition waits for; `None` if these words name nothing.
fn event(w: &[&str]) -> Result<Option<Event>, String> {
    Ok(match w {
        ["milestone", n] => Some(Event::Milestone(name(n)?)),
        [x] => usb_event(x).map(Event::Usb),
        _ => None,
    })
}

// TRLC-LINKS: REQ-SIM-023
fn usb_event(s: &str) -> Option<UsbEv> {
    match s {
        "usb-attached" => Some(UsbEv::Attached),
        "usb-configured" => Some(UsbEv::Configured),
        "usb-data-in" => Some(UsbEv::DataIn),
        _ => None,
    }
}

// TRLC-LINKS: REQ-SIM-023
/// The action of a rule with a condition: `KEYWORD NAME|"REASON"`.
fn action(w: &[String]) -> Result<Action, String> {
    let known = match w {
        [k, n, ..] if k == "milestone" => Some(Action::Milestone(name(n)?)),
        [k, r, ..] if k == "needs-dsp" => Some(Action::NeedsDsp(r.clone())),
        [k, r, ..] => final_kind(k).map(|kind| Action::Final(kind, r.clone())),
        _ => None,
    };
    known.ok_or_else(|| format!("unknown rule {:?}", w.join(" ")))
}

// TRLC-LINKS: REQ-SIM-023
fn final_kind(k: &str) -> Option<Kind> {
    match k {
        "bricked" => Some(Kind::Bricked),
        "undecided" => Some(Kind::Undecided),
        _ => None,
    }
}

impl Rules {
    // TRLC-LINKS: REQ-SIM-023
    /// Parse a rules file's text (see the module documentation).
    pub(crate) fn parse(text: &str) -> Result<Self, String> {
        let mut r = Rules::default();
        for (i, raw) in text.lines().enumerate() {
            let line = i + 1;
            let w = words(raw).map_err(|e| format!("line {line}: {e}"))?;
            r.line(line, &w).map_err(|e| format!("line {line}: {e}"))?;
        }
        Ok(r)
    }

    // TRLC-LINKS: REQ-SIM-023
    fn line(&mut self, line: usize, w: &[String]) -> Result<(), String> {
        let Some(head) = w.first() else {
            return Ok(());
        };
        match (head.as_str(), w.get(1)) {
            ("budget", Some(t)) => return self.budget(time(t)?, &w[2..]),
            ("recovered", _) => return self.recovered(&w[1..]),
            _ => {}
        }
        let action = action(w)?;
        let cond = cond(&w[2..])?;
        if matches!(action, Action::Milestone(_)) && matches!(cond, Cond::Missing { .. }) {
            return Err("a milestone cannot be the absence of an event".into());
        }
        self.rules.push(Rule { line, action, cond });
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-023
    fn budget(&mut self, t: Ps, rest: &[String]) -> Result<(), String> {
        let (k, why) = match rest {
            [] => (
                Kind::Undecided,
                "simulated-time budget exhausted".to_string(),
            ),
            [k, r] if final_kind(k).is_some() => {
                (final_kind(k).unwrap_or(Kind::Undecided), r.clone())
            }
            _ => return Err("budget TIME [bricked|undecided \"REASON\"]".into()),
        };
        self.budget = Some((t, k, why));
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-023
    fn recovered(&mut self, w: &[String]) -> Result<(), String> {
        let w: Vec<&str> = w.iter().map(String::as_str).collect();
        let (all, rest) = match w.as_slice() {
            ["when", a, rest @ ..] => (names(a)?, rest),
            _ => return Err("recovered when A[,B] [unless C[,D]] [stop]".into()),
        };
        let (unless, rest) = match rest {
            ["unless", u, rest @ ..] => (names(u)?, rest),
            r => (Vec::new(), r),
        };
        let stop = match rest {
            [] => false,
            ["stop"] => true,
            _ => return Err(format!("recovered: unexpected {:?}", rest.join(" "))),
        };
        self.recover.push(Recover { all, unless, stop });
        Ok(())
    }

    /// The host addresses to watch: (M4?, address).
    // TRLC-LINKS: REQ-SIM-023
    fn pcs(&self) -> Vec<(bool, u32)> {
        let mut v: Vec<(bool, u32)> = self
            .rules
            .iter()
            .filter_map(|r| match r.cond {
                Cond::Pc { m4, addr, .. } => Some((m4, addr)),
                _ => None,
            })
            .collect();
        v.sort_unstable();
        v.dedup();
        v
    }

    /// Whether any rule needs a USB host to observe.
    // TRLC-LINKS: REQ-SIM-023
    fn uses_usb(&self) -> bool {
        self.rules.iter().any(|r| {
            matches!(
                r.cond,
                Cond::Usb(_)
                    | Cond::Missing {
                        what: Event::Usb(_),
                        ..
                    }
            )
        })
    }
}

// ---- judging

/// The rules applied to the observations of one run (no board access: testable alone).
pub(crate) struct Judge {
    rules: Rules,
    no_dsp: bool,
    /// `--verdict-hold`: `stop` recoveries stay provisional.
    hold: bool,
    milestones: Vec<(String, Ps)>,
    usb: Vec<UsbEv>,
    /// Per watched address: hits and the time of the first.
    pcs: HashMap<(bool, u32), (u64, Ps)>,
    /// Per core (M4, M0): since when it is in a fault handler.
    fault_since: [Option<Ps>; 2],
    /// Fired rules (by index): each fires once.
    fired: Vec<bool>,
    final_: Option<Decision>,
    provisional: Option<Decision>,
}

/// One host core as sampled after a step.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct CoreSample {
    pub(crate) locked: bool,
    pub(crate) ipsr: u32,
}

impl Judge {
    // TRLC-LINKS: REQ-SIM-023
    pub(crate) fn new(rules: Rules, no_dsp: bool) -> Self {
        let n = rules.rules.len();
        Judge {
            rules,
            no_dsp,
            hold: false,
            milestones: Vec::new(),
            usb: Vec::new(),
            pcs: HashMap::new(),
            fault_since: [None; 2],
            fired: vec![false; n],
            final_: None,
            provisional: None,
        }
    }

    /// A final decision was made: the run can stop.
    // TRLC-LINKS: REQ-SIM-023
    pub(crate) fn done(&self) -> bool {
        self.final_.is_some()
    }

    // TRLC-LINKS: REQ-SIM-023
    fn reached(&self, m: &str) -> Option<Ps> {
        self.milestones.iter().find(|x| x.0 == m).map(|x| x.1)
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Deadlines and the budget up to time `t` (before an event at `t` is taken).
    pub(crate) fn advance_to(&mut self, t: Ps) {
        for i in 0..self.rules.rules.len() {
            if let Some(by) = self.missed(i, t) {
                self.fire(i, by);
            }
        }
        let over = self.rules.budget.as_ref().filter(|(at, ..)| t >= *at);
        if let Some((at, kind, reason)) = over.cloned() {
            self.decide(Decision { kind, reason, at });
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// The deadline of rule `i`, if the event it waits for had not come by then and it is over
    /// at `t`.
    fn missed(&self, i: usize, t: Ps) -> Option<Ps> {
        let Cond::Missing { what, by } = &self.rules.rules[i].cond else {
            return None;
        };
        if t < *by || self.fired[i] {
            return None;
        }
        let seen = match what {
            Event::Milestone(m) => self.reached(m).is_some_and(|x| x <= *by),
            Event::Usb(u) => self.usb.contains(u),
        };
        (!seen).then_some(*by)
    }

    /// Rule `i` holds at time `at`.
    // TRLC-LINKS: REQ-SIM-023
    fn fire(&mut self, i: usize, at: Ps) {
        if self.fired[i] || self.done() {
            return;
        }
        self.fired[i] = true;
        match self.rules.rules[i].action.clone() {
            Action::Milestone(m) => self.milestone(&m, at),
            Action::Final(kind, reason) => self.decide(Decision { kind, reason, at }),
            Action::NeedsDsp(reason) if self.no_dsp => self.decide(Decision {
                kind: Kind::Undecided,
                reason: format!("{reason} (not exact with --no-dsp)"),
                at,
            }),
            Action::NeedsDsp(_) => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    fn decide(&mut self, d: Decision) {
        if self.final_.is_none() {
            self.final_ = Some(d);
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    fn milestone(&mut self, m: &str, at: Ps) {
        if self.reached(m).is_some() {
            return;
        }
        eprintln!("{:.6} s milestone {m}", at as f64 / PS_PER_S as f64);
        self.milestones.push((m.to_string(), at));
        self.withdraw(m);
        self.recover(at);
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Reaching an `unless` milestone withdraws a provisional recovery.
    fn withdraw(&mut self, m: &str) {
        let withdrawn = self
            .rules
            .recover
            .iter()
            .any(|r| !r.stop && r.unless.iter().any(|u| u == m));
        if withdrawn {
            self.provisional = None;
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Apply the `recovered` rules to the milestones reached by `at`.
    fn recover(&mut self, at: Ps) {
        for r in self.rules.recover.clone() {
            let all = r.all.iter().all(|a| self.reached(a).is_some());
            let none = r.unless.iter().all(|u| self.reached(u).is_none());
            if !(all && none) {
                continue;
            }
            let d = Decision {
                kind: Kind::Recovered,
                reason: format!("{} reached", r.all.join(",")),
                at,
            };
            if r.stop && !self.hold {
                self.decide(d);
            } else if self.provisional.is_none() {
                self.provisional = Some(d);
            }
        }
    }

    /// The core executed a watched address at `at`.
    // TRLC-LINKS: REQ-SIM-023
    pub(crate) fn pc_hit(&mut self, at: Ps, m4: bool, addr: u32) {
        self.advance_to(at);
        let e = self.pcs.entry((m4, addr)).or_insert((0, at));
        e.0 += 1;
        let (n, first) = *e;
        for i in 0..self.rules.rules.len() {
            let Cond::Pc {
                m4: c4,
                addr: ca,
                more_than,
                longer_than,
            } = self.rules.rules[i].cond
            else {
                continue;
            };
            if (c4, ca) != (m4, addr) {
                continue;
            }
            let holds = match (more_than, longer_than) {
                (Some(k), _) => n > k,
                (_, Some(t)) => at - first > t,
                _ => true,
            };
            if holds {
                self.fire(i, at);
            }
        }
    }

    /// The USB host saw `ev` at `at`.
    // TRLC-LINKS: REQ-SIM-023
    pub(crate) fn usb_event(&mut self, at: Ps, ev: UsbEv) {
        self.advance_to(at);
        if !self.usb.contains(&ev) {
            self.usb.push(ev);
        }
        for i in 0..self.rules.rules.len() {
            if self.rules.rules[i].cond == Cond::Usb(ev) {
                self.fire(i, at);
            }
        }
    }

    /// The host cores (M4, M0) as sampled at `now`.
    // TRLC-LINKS: REQ-SIM-023
    pub(crate) fn sample(&mut self, now: Ps, cores: [CoreSample; 2]) {
        self.advance_to(now);
        for (since, c) in self.fault_since.iter_mut().zip(&cores) {
            let in_fault = (3..=6).contains(&c.ipsr);
            *since = in_fault.then(|| since.unwrap_or(now));
        }
        for i in 0..self.rules.rules.len() {
            if self.sampled(&self.rules.rules[i].cond, now, &cores) {
                self.fire(i, now);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Whether a condition on the state of the host cores holds at `now`.
    fn sampled(&self, cond: &Cond, now: Ps, cores: &[CoreSample; 2]) -> bool {
        match cond {
            Cond::Lockup => cores.iter().any(|c| c.locked),
            Cond::HardFault => cores.iter().any(|c| c.ipsr == 3),
            Cond::FaultHandler(t) => self.fault_since.iter().flatten().any(|s| now - s > *t),
            _ => false,
        }
    }

    /// The verdict at the end of the run (`why`: how the run ended).
    // TRLC-LINKS: REQ-SIM-023
    pub(crate) fn end(&mut self, now: Ps, why: &str) -> Decision {
        self.advance_to(now);
        self.final_
            .clone()
            .or_else(|| self.provisional.clone())
            .unwrap_or_else(|| Decision {
                kind: Kind::Undecided,
                reason: why.to_string(),
                at: now,
            })
    }

    /// `verdict: KIND reason="..." at=S milestones=A,B`
    // TRLC-LINKS: REQ-SIM-023
    pub(crate) fn line(&self, d: &Decision) -> String {
        let m: Vec<&str> = self.milestones.iter().map(|x| x.0.as_str()).collect();
        format!(
            "verdict: {} reason=\"{}\" at={:.6} milestones={}",
            d.kind.name(),
            d.reason.replace('"', "'"),
            d.at as f64 / PS_PER_S as f64,
            if m.is_empty() {
                "-".to_string()
            } else {
                m.join(",")
            }
        )
    }
}

// ---- the board side

/// An observation of one step: time, then a counted address (M4?, address) or a USB event.
type Observed = (Ps, Option<(bool, u32)>, Option<UsbEv>);

/// USB events seen by a USB host of the run, with their times.
type UsbSeen = Arc<Mutex<Vec<(Ps, UsbEv)>>>;

/// A trace sink in front of a USB host's own trace: notes attach and configuration, passes
/// every event on.
struct UsbWatch {
    inner: Option<Box<dyn TraceSink + Send>>,
    seen: UsbSeen,
    /// The last token was an IN token for a non-zero endpoint.
    data_in: bool,
    /// A SET_CONFIGURATION (non-zero value) setup packet was sent; then the device acked it.
    set_config: (bool, bool),
}

impl UsbWatch {
    // TRLC-LINKS: REQ-SIM-042
    fn data(&mut self, at: Ps, from_host: bool, data: &[u8]) {
        if from_host {
            self.host_data(data);
        } else {
            self.device_data(at, data);
        }
    }

    // TRLC-LINKS: REQ-SIM-042
    fn note(&self, at: Ps, e: UsbEv) {
        self.seen.lock().unwrap().push((at, e));
    }

    // TRLC-LINKS: REQ-SIM-042
    /// A setup packet begins a request. USB 2.0 §9.4.7: bmRequestType 0, bRequest 9
    /// (SET_CONFIGURATION), wValue.
    fn host_data(&mut self, data: &[u8]) {
        if let [kind, request, lo, hi, _, _, _, _] = data {
            self.set_config = (*kind == 0 && *request == 9 && (lo | hi) != 0, false);
        }
    }

    // TRLC-LINKS: REQ-SIM-042
    /// The device's DATA packet. An empty one is the status stage of a SET_CONFIGURATION;
    /// another answers the IN token before it (USB 2.0 §8.5.2).
    fn device_data(&mut self, at: Ps, data: &[u8]) {
        if !data.is_empty() {
            if self.data_in {
                self.note(at, UsbEv::DataIn);
            }
        } else if self.set_config == (true, true) {
            self.set_config = (false, false);
            self.note(at, UsbEv::Configured);
        }
    }
}

impl TraceSink for UsbWatch {
    // TRLC-LINKS: REQ-SIM-042
    fn event(&mut self, ev: &TraceEvent) {
        match ev {
            TraceEvent::Bus {
                at,
                ev: BusEvent::Attach,
            } => self.note(*at, UsbEv::Attached),
            TraceEvent::Token { pid, ep, .. } => self.data_in = *pid == TokenPid::In && *ep != 0,
            TraceEvent::Handshake {
                hs: Handshake::Ack,
                from_host: false,
                ..
            } => self.set_config.1 = self.set_config.0,
            TraceEvent::Data {
                at,
                data,
                from_host,
                ..
            } => self.data(*at, *from_host, data),
            _ => {}
        }
        if let Some(t) = self.inner.as_mut() {
            t.event(ev);
        }
    }
}

/// `--verdict RULES` and the options that change how the rules are read.
#[derive(Clone, Copy, Debug)]
pub(crate) struct How<'a> {
    pub(crate) rules: &'a Path,
    pub(crate) no_dsp: bool,
    /// `--verdict-hold`.
    pub(crate) hold: bool,
}

// TRLC-LINKS: REQ-SIM-042
/// Put a [`UsbWatch`] in front of the trace of each USB host.
fn watch_usb(hosts: [Option<&mut usbip::host::UsbHost>; 2]) -> UsbSeen {
    let usb: UsbSeen = Arc::default();
    for h in hosts.into_iter().flatten() {
        let inner = h.take_trace();
        h.set_trace(Some(Box::new(UsbWatch {
            inner,
            seen: usb.clone(),
            data_in: false,
            set_config: (false, false),
        })));
    }
    usb
}

/// `--verdict`: the judge and what it watches on the board.
pub(crate) struct Watch {
    judge: Judge,
    usb: UsbSeen,
    last: String,
}

impl Watch {
    // TRLC-LINKS: REQ-SIM-023
    /// Read the rules, hook the watched addresses on the host cores and the USB hosts' traces.
    pub(crate) fn open(
        how: &How<'_>,
        hb: &mut HelixBoard,
        usb_hosts: [Option<&mut usbip::host::UsbHost>; 2],
    ) -> Result<Self, String> {
        let (path, no_dsp) = (how.rules, how.no_dsp);
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let rules = Rules::parse(&text).map_err(|e| format!("{}: {e}", path.display()))?;
        let have_usb = usb_hosts.iter().any(Option::is_some);
        if rules.uses_usb() && !have_usb {
            return Err(format!(
                "{}: USB rules need a USB host (--usbip or usb script lines)",
                path.display()
            ));
        }
        let usb = watch_usb(usb_hosts);
        let pcs = rules.pcs();
        let h = hb
            .board
            .get_mut::<Host>(hb.ids.host)
            .ok_or("--verdict: no host model")?;
        for (m4, a) in &pcs {
            let core = if *m4 { &mut h.m4 } else { &mut h.m0 };
            core.cpu.add_pc_count(*a);
        }
        eprintln!(
            "verdict rules {}: {} rules, {} watched addresses{}",
            path.display(),
            rules.rules.len() + rules.recover.len() + usize::from(rules.budget.is_some()),
            pcs.len(),
            if no_dsp { ", run without DSPs" } else { "" }
        );
        if how.hold {
            eprintln!("verdict hold: a recovery stays provisional until the run is stopped");
        }
        let mut judge = Judge::new(rules, no_dsp);
        judge.hold = how.hold;
        Ok(Watch {
            judge,
            usb,
            last: String::new(),
        })
    }

    // TRLC-LINKS: REQ-SIM-023
    /// After a board step: take the PC hits and USB events in time order, sample the cores.
    /// True when the verdict is final (the run stops).
    pub(crate) fn step(&mut self, hb: &mut HelixBoard) -> bool {
        let now = hb.now();
        let Some(h) = hb.board.get_mut::<Host>(hb.ids.host) else {
            return false;
        };
        let mut ev: Vec<Observed> = h
            .pc_hits
            .drain(..)
            .map(|(t, m4, a)| (t, Some((m4, a)), None))
            .collect();
        ev.extend(
            self.usb
                .lock()
                .unwrap()
                .drain(..)
                .map(|(t, u)| (t, None, Some(u))),
        );
        ev.sort_by_key(|e| e.0);
        for (t, pc, u) in ev {
            if let Some((m4, a)) = pc {
                self.judge.pc_hit(t, m4, a);
            }
            if let Some(u) = u {
                self.judge.usb_event(t, u);
            }
        }
        let sample = |c: &board::core::Armv7mCore| CoreSample {
            locked: c.cpu.locked_up(),
            ipsr: c.reg(16) & 0x1ff,
        };
        let cores = [sample(&h.m4), sample(&h.m0)];
        self.judge.sample(now, cores);
        self.judge.done()
    }

    // TRLC-LINKS: REQ-SIM-023
    /// The verdict at the end of the run and its exit status; `why` tells how the run ended.
    pub(crate) fn finish(&mut self, hb: &mut HelixBoard, why: &str) -> ExitCode {
        self.step(hb);
        let d = self.judge.end(hb.now(), why);
        self.last = self.judge.line(&d);
        ExitCode::from(d.kind.code())
    }

    /// The `verdict:` line (after [`Watch::finish`]).
    // TRLC-LINKS: REQ-SIM-023
    pub(crate) fn line(&self) -> &str {
        &self.last
    }
}

// TRLC-LINKS: REQ-SIM-023
/// How a run ended without a final verdict: the reason of an undecided verdict.
pub(crate) fn end_reason(hb: &HelixBoard) -> String {
    if crate::STOP.load(std::sync::atomic::Ordering::SeqCst) {
        return "run stopped by a signal before a decision".into();
    }
    let Some(h) = hb.board.get::<Host>(hb.ids.host) else {
        return "run ended before a decision".into();
    };
    if h.emmc_faults.cut {
        "power cut before a decision".into()
    } else if let Some(c) = h.exit_code {
        format!("host exited ({c}) before a decision")
    } else if let Some((core, why)) = h.stopped() {
        format!("host {core} stopped ({why:?}) before a decision")
    } else {
        "end of the run time before a decision".into()
    }
}

// TRLC-LINKS: REQ-SIM-030
/// Switches held at power-on: the state after every script step at time 0, as `FS1`-`FS12`,
/// `TOE` (host-read footswitches) and `SWn` (panel switches), in that order.
pub(crate) fn held_at_power_on(steps: &[board::script::Step]) -> Vec<String> {
    use board::script::Action;
    let mut held: Vec<(u32, String)> = Vec::new();
    for s in steps.iter().filter(|s| s.at == 0) {
        let (key, name, on) = match s.action {
            Action::HostSwitch { index, closed } if (32..=43).contains(&index) => {
                (index, format!("FS{}", index - 31), closed)
            }
            Action::HostSwitch { index: 44, closed } => (44, "TOE".into(), closed),
            Action::PanelSwitch { index, pressed } => (1000 + index, format!("SW{index}"), pressed),
            _ => continue,
        };
        held.retain(|h| h.0 != key);
        if on {
            held.push((key, name));
        }
    }
    held.sort();
    held.into_iter().map(|h| h.1).collect()
}

// TRLC-LINKS: REQ-SIM-030
/// The `run-config:` line printed at the start of a run: what decides which firmware path the
/// boot takes (DSPs, inputs, front ends, switches held at power-on, verdict rules). `script` is
/// reserved for a future separate script option (always `-`). `emmc-read-error=` is there only
/// when errors are injected, and each option of the host's resets, loader and memory
/// ([`crate::hostopts`]) only when it is given.
pub(crate) fn run_config_line(
    a: &crate::RunArgs,
    steps: &[board::script::Step],
) -> Result<String, String> {
    let hash = |p: Option<&Path>| -> Result<String, String> {
        Ok(match p {
            Some(p) => crate::emmc_cut::sha256_file(p)?
                .iter()
                .map(|b| format!("{b:02x}"))
                .collect(),
            None => "-".into(),
        })
    };
    let onoff = |b: bool| if b { "on" } else { "off" };
    let held = held_at_power_on(steps);
    Ok(format!(
        "run-config: dsp={} inputs={} script=- window={} usbip={} switches={} verdict={}{}{}",
        onoff(!a.no_dsp),
        hash(a.inputs.as_deref())?,
        onoff(a.window),
        onoff(a.usbip.is_some() || a.usbip_replay.is_some()),
        if held.is_empty() {
            "-".to_string()
        } else {
            held.join(",")
        },
        hash(a.verdict.as_deref())?,
        crate::emmc_read_error::config_field(&a.emmc_read_error),
        a.host_opts.config_fields(),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::{PS_PER_MS, PS_PER_US};

    fn judge(text: &str, no_dsp: bool) -> Judge {
        Judge::new(Rules::parse(text).unwrap(), no_dsp)
    }

    /// A rules file with one line of each kind.
    const RULES: &str = "# comment\n\
         milestone up pc 0x10000041\n\
         bricked \"loop # not a comment\" pc 0x20 m0 count>3 # comment\n\
         bricked \"slow\" pc 0x30 for>5ms\n\
         needs-dsp \"dsp boot\" pc 0x40\n\
         bricked \"x\" fault-handler>1ms\n\
         undecided \"no usb\" no usb-configured by 2s\n\
         recovered when up,usb unless bad stop\n\
         budget 10s bricked \"too slow\"\n";

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn rules_name_their_addresses_and_actions() {
        let r = Rules::parse(RULES).unwrap();
        assert_eq!(r.rules.len(), 6);
        assert_eq!(
            r.pcs(),
            vec![
                (false, 0x20),
                (true, 0x30),
                (true, 0x40),
                (true, 0x1000_0040)
            ]
        );
        assert!(r.uses_usb());
        assert_eq!(
            r.rules[1].action,
            Action::Final(Kind::Bricked, "loop # not a comment".into())
        );
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn rules_state_the_budget_and_the_recovery() {
        let r = Rules::parse(RULES).unwrap();
        assert_eq!(
            r.budget,
            Some((10 * PS_PER_S, Kind::Bricked, "too slow".into()))
        );
        assert_eq!(
            r.recover,
            vec![Recover {
                all: vec!["up".into(), "usb".into()],
                unless: vec!["bad".into()],
                stop: true
            }]
        );
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn wrong_rules_are_rejected() {
        for bad in [
            "bricked \"r\" pc 1234",
            "bricked \"r\" pc 0x10 count>2 for>1s",
            "milestone Bad pc 0x10",
            "milestone m no usb-attached by 1s",
            "recovered a,b",
            "bricked \"unterminated pc 0x10",
            "frobnicate",
            "budget 1s recovered \"x\"",
            "bricked \"r\" pc 0x10 m1",
            "bricked \"r\" no usb-seen by 1s",
            "bricked \"r\" no milestone Bad by 1s",
            "bricked \"r\" usb-seen",
            "bricked",
        ] {
            assert!(Rules::parse(bad).is_err(), "{bad}");
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn counts_milestones_and_provisional_recovery() {
        let mut j = judge(
            "milestone a pc 0x10\nmilestone b pc 0x20\n\
             bricked \"loop\" pc 0x30 count>2\n\
             recovered when a,b\n",
            false,
        );
        j.pc_hit(PS_PER_MS, true, 0x10);
        j.pc_hit(2 * PS_PER_MS, true, 0x20);
        assert!(!j.done(), "recovery without stop is provisional");
        for k in 0..3 {
            j.pc_hit((3 + k) * PS_PER_MS, true, 0x30);
        }
        assert!(j.done());
        let d = j.end(10 * PS_PER_MS, "end");
        assert_eq!((d.kind, d.at), (Kind::Bricked, 5 * PS_PER_MS));
        assert_eq!(
            j.line(&d),
            "verdict: bricked reason=\"loop\" at=0.005000 milestones=a,b"
        );
        // without the loop the provisional recovery stands; an M0 hit does not count for M4
        let mut j = judge("milestone a pc 0x10\nrecovered when a\n", false);
        j.pc_hit(PS_PER_MS, false, 0x10);
        assert_eq!(j.end(PS_PER_S, "end").kind, Kind::Undecided);
        j.pc_hit(2 * PS_PER_MS, true, 0x10);
        let d = j.end(PS_PER_S, "end");
        assert_eq!((d.kind, d.at), (Kind::Recovered, 2 * PS_PER_MS));
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn unless_deadlines_budget_and_dsp() {
        let mut j = judge(
            "milestone ok pc 0x10\nmilestone fail pc 0x20\nrecovered when ok unless fail stop\n",
            false,
        );
        j.pc_hit(PS_PER_MS, true, 0x20);
        j.pc_hit(2 * PS_PER_MS, true, 0x10);
        assert_eq!(j.end(PS_PER_S, "end").kind, Kind::Undecided);

        let mut j = judge(
            "milestone m pc 0x10\nbricked \"late\" no milestone m by 5ms\nbudget 1s\n",
            false,
        );
        j.pc_hit(6 * PS_PER_MS, true, 0x10);
        let d = j.end(PS_PER_S, "end");
        assert_eq!(
            (d.kind, d.at, d.reason.as_str()),
            (Kind::Bricked, 5 * PS_PER_MS, "late")
        );

        let mut j = judge("budget 1s\n", false);
        j.sample(2 * PS_PER_S, Default::default());
        assert!(j.done());
        assert_eq!(j.end(3 * PS_PER_S, "end").at, PS_PER_S);

        for (no_dsp, kind) in [(true, Kind::Undecided), (false, Kind::Recovered)] {
            let mut j = judge(
                "milestone m pc 0x10\nneeds-dsp \"dsp\" pc 0x20\nrecovered when m\n",
                no_dsp,
            );
            j.pc_hit(PS_PER_MS, true, 0x10);
            j.pc_hit(2 * PS_PER_MS, true, 0x20);
            assert_eq!(j.end(PS_PER_S, "end").kind, kind);
        }

        let mut j = judge(
            "milestone u usb-attached\nbricked \"no cfg\" no usb-configured by 1s\n",
            false,
        );
        j.usb_event(PS_PER_MS, UsbEv::Attached);
        j.usb_event(2 * PS_PER_MS, UsbEv::Configured);
        let d = j.end(2 * PS_PER_S, "end of time");
        assert_eq!(
            (d.kind, d.reason.as_str()),
            (Kind::Undecided, "end of time")
        );
        assert_eq!(j.line(&d).rsplit_once(' ').unwrap().1, "milestones=u");
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn fault_samples() {
        let f = |ipsr| CoreSample {
            locked: false,
            ipsr,
        };
        let mut j = judge("bricked \"fh\" fault-handler>2ms\n", false);
        j.sample(PS_PER_MS, [f(3), f(0)]);
        j.sample(2 * PS_PER_MS, [f(0), f(0)]);
        j.sample(3 * PS_PER_MS, [f(5), f(0)]);
        j.sample(5 * PS_PER_MS, [f(5), f(0)]);
        assert!(!j.done(), "left the handler in between");
        j.sample(6 * PS_PER_MS, [f(5), f(0)]);
        assert!(j.done());
        let mut j = judge("bricked \"hf\" hardfault\nbricked \"lk\" lockup\n", false);
        j.sample(PS_PER_MS, [f(15), f(3)]);
        assert_eq!(j.end(PS_PER_S, "").reason, "hf");
        let mut j = judge("bricked \"hf\" hardfault\nbricked \"lk\" lockup\n", false);
        j.sample(
            PS_PER_MS,
            [
                CoreSample {
                    locked: true,
                    ipsr: 0,
                },
                f(0),
            ],
        );
        assert_eq!(j.end(PS_PER_S, "").reason, "lk");
    }

    /// A board whose host M4 runs `code` (Thumb halfwords) at 0x1000_0040, HardFault handler
    /// `b .` at 0x1000_0080.
    fn board_running(code: &[u16]) -> HelixBoard {
        let mut img = vec![0u8; 0x84];
        img[0..4].copy_from_slice(&0x1000_2000u32.to_le_bytes());
        img[4..8].copy_from_slice(&0x1000_0041u32.to_le_bytes());
        img[12..16].copy_from_slice(&0x1000_0081u32.to_le_bytes());
        for (k, h) in code.iter().enumerate() {
            img[0x40 + 2 * k..0x42 + 2 * k].copy_from_slice(&h.to_le_bytes());
        }
        img[0x80..0x82].copy_from_slice(&0xe7feu16.to_le_bytes()); // b .
        let li = board::image::LoadImage {
            segments: vec![board::image::Segment {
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
            parts: board::helix::Parts::default(),
            spifi_image: None,
        };
        let opts = board::wiring::BoardOptions {
            emmc_sectors: board::storage::MIN_SECTORS,
            ..Default::default()
        };
        board::assemble::build(fw, opts).unwrap()
    }

    fn rules_file(name: &str, text: &str) -> std::path::PathBuf {
        let p = std::env::temp_dir().join(format!("verdict-{}-{name}", std::process::id()));
        std::fs::write(&p, text).unwrap();
        p
    }

    /// Run until the verdict is final or `until`.
    fn run(hb: &mut HelixBoard, w: &mut Watch, until: Ps) -> bool {
        while hb.now() < until {
            let t = hb.now() + 100 * PS_PER_US;
            hb.board.run_until(t);
            if w.step(hb) {
                return true;
            }
            if hb.now() < t {
                return false; // a halted core holds the board (the run would end here)
            }
        }
        false
    }

    /// The board after running this program under these rules until the verdict was final, and
    /// its line; the exit status is that of a bricked unit.
    fn bricked(program: &[u16], (name, rules): (&str, &str)) -> (HelixBoard, String) {
        let mut hb = board_running(program);
        let p = rules_file(name, rules);
        let mut w = Watch::open(&plain(&p), &mut hb, [None, None]).unwrap();
        let _ = std::fs::remove_file(p);
        assert!(run(&mut hb, &mut w, 50 * PS_PER_MS));
        assert_eq!(w.finish(&mut hb, "end"), ExitCode::from(10));
        let line = w.line().to_string();
        (hb, line)
    }

    /// These rules without options.
    fn plain(rules: &Path) -> How<'_> {
        How {
            rules,
            no_dsp: false,
            hold: false,
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// On a running board counted addresses see a loop's iterations; adjacent counted
    /// instructions leave the core's timing as in a plain run.
    #[test]
    fn board_loop_is_counted_without_changing_the_run() {
        // 0x40: nop; 0x42: b 0x40
        let program = [0xbf00, 0xe7fd];
        let rules = "milestone start pc 0x10000040\nbricked \"spins\" pc 0x10000042 count>1000\n";
        let (hb, line) = bricked(&program, ("loop", rules));
        let start = "verdict: bricked reason=\"spins\" at=0.0";
        assert!(line.starts_with(start), "{line}");
        assert!(line.ends_with(" milestones=start"), "{line}");
        // a plain run reaches the same instruction count at the same time
        let mut other = board_running(&program);
        other.board.run_until(hb.now());
        let [a, b] = [&hb, &other].map(|x| {
            let h = x.board.get::<Host>(x.ids.host).unwrap();
            h.m4.instructions()
        });
        assert_eq!(a, b, "counting does not change the run");
    }

    // TRLC-LINKS: REQ-SIM-023
    /// A HardFault handler loop is seen by sampling.
    #[test]
    fn board_fault_loop_is_sampled() {
        // VTOR = 0x1000_0000 (B3.2.5), then udf #0 -> HardFault, handler `b .`:
        // 0x40 ldr r0,[pc,#8]; 0x42 ldr r1,[pc,#12]; 0x44 str r1,[r0]; 0x46 udf; 0x48 nops;
        // 0x4c .word 0xE000ED08; 0x50 .word 0x10000000
        let program = [
            0x4802, 0x4903, 0x6001, 0xde00, 0xbf00, 0xbf00, 0xed08, 0xe000, 0x0000, 0x1000,
        ];
        let rules = "bricked \"fault loop\" fault-handler>2ms\nbudget 1s\n";
        let (_, line) = bricked(&program, ("fault", rules));
        let start = "verdict: bricked reason=\"fault loop\"";
        assert!(line.starts_with(start), "{line}");
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Without VTOR the vector read of the fault finds no handler: lockup (B1.5.15).
    #[test]
    fn board_lockup_is_sampled() {
        let rules = "bricked \"locked\" lockup\nbudget 1s\n";
        let (_, line) = bricked(&[0xde00], ("lockup", rules));
        let start = "verdict: bricked reason=\"locked\"";
        assert!(line.starts_with(start), "{line}");
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn usb_rules_need_a_usb_host() {
        let mut hb = board_running(&[0xe7fe]);
        let p = rules_file("usb", "bricked \"x\" no usb-attached by 1s\n");
        let e = Watch::open(&plain(&p), &mut hb, [None, None]).err();
        let _ = std::fs::remove_file(p);
        assert!(e.unwrap().contains("USB rules need a USB host"));
    }

    // TRLC-LINKS: REQ-SIM-030
    #[test]
    fn switches_held_at_power_on() {
        let steps = board::script::parse(
            "0s fs 12 press\n0s fs 6 press\n0s fs 6 press\n0s switch 3 press\n\
             0s toe press\n0s toe release\n1s fs 1 press\n",
        )
        .unwrap();
        assert_eq!(held_at_power_on(&steps), ["FS6", "FS12", "SW3"]);
        assert!(held_at_power_on(&[]).is_empty());
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn hold_keeps_a_stop_recovery_provisional() {
        let text = "milestone ok pc 0x10\nbricked \"late\" pc 0x20\nrecovered when ok stop\n\
                    budget 1s\n";
        let mut j = judge(text, false);
        j.pc_hit(PS_PER_MS, true, 0x10);
        assert!(j.done(), "without hold a stop recovery is final");
        let mut j = judge(text, false);
        j.hold = true;
        j.pc_hit(PS_PER_MS, true, 0x10);
        assert!(!j.done(), "held");
        let d = j.end(2 * PS_PER_MS, "run stopped by a signal before a decision");
        assert_eq!((d.kind, d.at), (Kind::Recovered, PS_PER_MS));
        // a later final decision still replaces the held recovery: a fault, or the budget
        j.pc_hit(3 * PS_PER_MS, true, 0x20);
        assert_eq!(j.end(4 * PS_PER_MS, "end").kind, Kind::Bricked);
        let mut j = judge(text, false);
        j.hold = true;
        j.pc_hit(PS_PER_MS, true, 0x10);
        assert_eq!(j.end(2 * PS_PER_S, "end").kind, Kind::Undecided);
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn data_in_is_a_reply_on_a_non_control_endpoint() {
        use sim_core::usb::DataPid;
        let seen: UsbSeen = Arc::default();
        let mut w = UsbWatch {
            inner: None,
            seen: seen.clone(),
            data_in: false,
            set_config: (false, false),
        };
        let tok = |at, pid, ep| TraceEvent::Token {
            at,
            pid,
            addr: 1,
            ep,
        };
        let data = |at, n: usize, from_host| TraceEvent::Data {
            at,
            pid: DataPid::Data0,
            data: vec![0x5a; n],
            from_host,
        };
        // control IN data, an empty bulk IN packet, bulk OUT data: none is a reply
        for e in [
            tok(1, TokenPid::In, 0),
            data(2, 18, false),
            tok(3, TokenPid::In, 1),
            data(4, 0, false),
            tok(5, TokenPid::Out, 2),
            data(6, 64, true),
        ] {
            w.event(&e);
        }
        assert!(seen.lock().unwrap().is_empty());
        w.event(&tok(7, TokenPid::In, 1));
        w.event(&data(8, 64, false));
        assert_eq!(*seen.lock().unwrap(), vec![(8, UsbEv::DataIn)]);
        let mut j = judge(
            "milestone reply usb-data-in\nbricked \"silent\" no usb-data-in by 1s\n",
            false,
        );
        j.usb_event(8, UsbEv::DataIn);
        assert_eq!(j.end(2 * PS_PER_S, "end").kind, Kind::Undecided);
        assert_eq!(j.milestones.len(), 1);
        assert!(Rules::parse("bricked \"x\" no usb-data-in by 2s\n").is_ok());
    }
}
