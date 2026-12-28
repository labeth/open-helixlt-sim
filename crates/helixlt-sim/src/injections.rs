// ENGMODEL-OWNER-UNIT: FU-CLI
//! The account of the injected faults at the end of a run: a test whose fault never struck has
//! shown nothing, so each such fault gets a line `did not fire`, and one line has the counts:
//! `injections: asked=5 fired=3 partly=1 not-fired=1`. Without injections nothing is printed.
//! The faults of the host and the card are in [`board::injections`]; those of the USB port and
//! the script lines that the run did not reach are counted here.

use crate::Host;
use board::helix::HelixBoard;
use board::injections::{describe, is_injection, Outcome};
use board::script::Step;
use sim_core::{Ps, PS_PER_S};
use usbip::host::PortFault;

/// What came of the injections that the board does not account for.
#[derive(Debug, Default)]
pub(crate) struct Tally(Vec<Outcome>);

impl Tally {
    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-118
    /// The script step `s` was carried out here, if it is an injection.
    pub(crate) fn step(&mut self, s: &Step, struck: bool) {
        if is_injection(&s.action) {
            self.0.push(Outcome::once(describe(&s.action), struck));
        }
    }

    // TRLC-LINKS: REQ-SIM-118, REQ-SIM-062
    /// An `event:` line for each port event that came due.
    pub(crate) fn port_events(&mut self, due: Vec<(Ps, PortFault, bool)>) {
        for (at, f, acted) in due {
            let how = if acted { "injected" } else { "did not fire" };
            crate::hostopts::event(at, &format!("{how}: USB port {f:?}"));
            self.0.push(Outcome::once(format!("USB port {f:?}"), acted));
        }
    }

    // TRLC-LINKS: REQ-SIM-118, REQ-SIM-062
    /// Port events that the run ended before.
    pub(crate) fn not_due(&mut self, armed: &[(Ps, PortFault)]) {
        let what = |a: &(Ps, PortFault)| format!("USB port {:?}, due at {}", a.1, secs(a.0));
        let late = armed.iter().map(|a| Outcome::once(what(a), false));
        self.0.extend(late);
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-118
    /// Script steps that the run ended before.
    pub(crate) fn not_reached(&mut self, steps: impl Iterator<Item = Step>) {
        for s in steps.filter(|s| is_injection(&s.action)) {
            let (line, what) = (s.line, describe(&s.action));
            let what = format!("{what}, inputs line {line} at {} not reached", secs(s.at));
            self.0.push(Outcome::once(what, false));
        }
    }

    // TRLC-LINKS: REQ-SIM-118
    pub(crate) fn add(&mut self, o: Outcome) {
        self.0.push(o);
    }

    // TRLC-LINKS: REQ-SIM-118
    /// The lines at the end of the run, with the board's own injections; empty without any.
    pub(crate) fn report(&self, hb: &HelixBoard) -> Vec<String> {
        let host = hb.board.get::<Host>(hb.ids.host);
        let mut all = host.map_or(vec![], |h| h.outcomes());
        all.extend(self.0.iter().cloned());
        lines(&all)
    }
}

// TRLC-LINKS: REQ-SIM-118
fn secs(t: Ps) -> String {
    format!("{:.9} s", t as f64 / PS_PER_S as f64)
}

// TRLC-LINKS: REQ-SIM-118
fn lines(all: &[Outcome]) -> Vec<String> {
    if all.is_empty() {
        return vec![];
    }
    let mut n = [0; 3];
    let mut out = Vec::new();
    for o in all {
        let kind = usize::from(o.struck < o.asked) + usize::from(o.struck == 0);
        n[kind] += 1;
        match kind {
            0 => {}
            1 => out.push(format!(
                "injection: fired {} of {} times: {}",
                o.struck, o.asked, o.what
            )),
            _ => out.push(format!("injection: did not fire: {}", o.what)),
        }
    }
    let [fired, partly, not] = n;
    out.push(format!(
        "injections: asked={} fired={fired} partly={partly} not-fired={not}",
        all.len()
    ));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-118
    #[test]
    fn faults_that_did_not_fire_have_a_line_and_a_count() {
        assert_eq!(lines(&[]), Vec::<String>::new());
        let of = |what: &str, struck, asked| Outcome {
            what: what.into(),
            struck,
            asked,
        };
        assert_eq!(
            lines(&[of("a", 1, 1), of("b", 1, 3), of("c", 0, 2), of("d", 2, 2)]),
            [
                "injection: fired 1 of 3 times: b",
                "injection: did not fire: c",
                "injections: asked=4 fired=2 partly=1 not-fired=1",
            ]
        );
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-118, REQ-SIM-062
    #[test]
    fn port_events_and_steps_are_counted() {
        let text = "1 usb unplug\n2 fs 3 press\n3 emmc fault write-crc 7\n4 powercut\n";
        let mut steps = board::script::parse(text).unwrap().into_iter();
        let mut t = Tally::default();
        t.step(&steps.next().unwrap(), true);
        t.port_events(vec![
            (5, PortFault::Plug, true),
            (6, PortFault::Plug, false),
        ]);
        t.not_due(&[(2_000_000_000, PortFault::BusReset)]);
        t.not_reached(steps);
        let l = lines(&t.0);
        assert_eq!(
            l[1..],
            [
                "injection: did not fire: USB port BusReset, due at 0.002000000 s",
                "injection: did not fire: card fault write-crc at lba=0x7, inputs line 3 at \
                 3.000000000 s not reached",
                "injection: did not fire: PowerCut, inputs line 4 at 4.000000000 s not reached",
                "injections: asked=6 fired=2 partly=0 not-fired=4",
            ]
        );
    }
}
