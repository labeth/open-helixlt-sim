// ENGMODEL-OWNER-UNIT: FU-CLI
//! What the host firmware did that the manual forbids, and what the model of the host chip does not
//! have, in the log of a run: `event: T s misuse: BLOCK: TEXT` and `event: T s unimpl: BLOCK: TEXT` when
//! it happens, the same text of a block once per start of the unit, and one closing line
//! `misuse reports: N` on every way out of a run, so that a log without reports shows that there were
//! none. N counts both kinds.

use crate::Host;
use board::helix::HelixBoard;
use lpc43xx::diag::{Note, Severity};
use sim_core::Ps;
use std::cell::Cell;
use std::rc::Rc;

/// The closing line, once: when asked for, or else when the run is dropped.
#[derive(Clone)]
pub(crate) struct Count(Rc<Line>);

struct Line {
    n: Cell<u64>,
    said: Cell<bool>,
}

impl Count {
    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-080
    pub(crate) fn new() -> Self {
        let (n, said) = (Cell::new(0), Cell::new(false));
        Count(Rc::new(Line { n, said }))
    }

    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-080
    pub(crate) fn close(&self) {
        self.0.close();
    }
}

impl Line {
    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-080
    fn close(&self) {
        if !self.said.replace(true) {
            eprintln!("misuse reports: {}", self.n.get());
        }
    }
}

impl Drop for Line {
    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-080
    fn drop(&mut self) {
        self.close();
    }
}

/// The reports of a run that are printed already.
pub(crate) struct Printed {
    list: usize,
    left_out: u64,
    count: Count,
}

impl Printed {
    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-020
    /// Those that the board has now come from a snapshot, and the run that wrote it printed them.
    pub(crate) fn new(hb: &HelixBoard, resumed: bool, count: Count) -> Self {
        let (list, left_out) = match reports(hb, 0) {
            Some((v, left)) if resumed => (v.len(), left),
            _ => (0, 0),
        };
        Printed {
            list,
            left_out,
            count,
        }
    }

    // TRLC-LINKS: REQ-SIM-009, REQ-SIM-080
    pub(crate) fn close(&self) {
        self.count.close();
    }

    // TRLC-LINKS: REQ-SIM-009
    /// The events for the reports since the last call.
    pub(crate) fn news(&mut self, hb: &HelixBoard) -> Vec<(Ps, String)> {
        let Some((new, left_out)) = reports(hb, self.list) else {
            return vec![];
        };
        let left = left_out.saturating_sub(self.left_out);
        self.list += new.len();
        self.left_out = left_out;
        let n = &self.count.0.n;
        n.set(n.get() + new.len() as u64 + left);
        let mut v: Vec<(Ps, String)> = new.iter().map(|n| (n.at, text(n))).collect();
        if left > 0 {
            let t = format!("misuse: {left} more reports left out, too many in one start");
            v.push((hb.now(), t));
        }
        v
    }
}

// TRLC-LINKS: REQ-SIM-009
fn reports(hb: &HelixBoard, from: usize) -> Option<(Vec<Note>, u64)> {
    let h = hb.board.get::<Host>(hb.ids.host)?;
    Some(h.chip.diag().reports(from))
}

// TRLC-LINKS: REQ-SIM-009
fn text(n: &Note) -> String {
    let kind = match n.sev {
        Severity::Unimpl => "unimpl",
        _ => "misuse",
    };
    format!("{kind}: {}: {}", n.block, n.msg.replace('\n', " "))
}
