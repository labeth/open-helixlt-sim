// ENGMODEL-OWNER-UNIT: FU-BOARD
//! `--emmc-trace`: every command that reaches the card, and every read of the card outside the
//! SD/MMC controller, as text, written as the run goes. Format 2 (user guide, "Trace of the
//! card"):
//!
//! ```text
//! emmc-trace 2 kinds=host,loader,sim
//! TIME CMDn ARG BLOCKS RESP HASH [area=NAME] [failed=N first=K]
//! TIME LOADER LBA BLOCKS ok|failed HASH
//! TIME SIM LBA BLOCKS ok - what=PURPOSE [area=NAME]
//! end commands=N
//! ```
//!
//! ARG is as the card takes it, a sector or a byte address by its capacity (JESD84-B50 §6.6.3); the
//! block of CMD8 is EXT_CSD (§6.6.1), and `area` is the partition that EXT_CSD selects (§6.2.4).
//!
//! The last line is there only if nothing is missing. What was read comes from the account that
//! the stores of the card keep of every read ([`devices::store::ReadLog`]): a read that no
//! command and no loader line explains takes the last line away, and a read of the simulator
//! itself has a line of its own, with a purpose or as `other`.

use super::{fnv1a, wlog};
use devices::emmc::{Emmc, Partition};
use devices::store::Reader;
use sim_core::Ps;
use std::io::{BufWriter, Seek, SeekFrom, Write};
use std::path::Path;
use std::sync::{Arc, Mutex};

const HEAD: &str = "emmc-trace 2 kinds=host,loader,sim\n";

/// Commands held back while a data command before them is still open: past this many it is
/// written with the blocks it has, and a further block of it makes the trace incomplete.
const HELD_MAX: usize = 4096;

/// The file, shared by the chip and its speculative copies.
#[derive(Debug)]
struct Out {
    f: BufWriter<std::fs::File>,
    bytes: u64,
    err: Option<String>,
}

impl Out {
    // TRLC-LINKS: REQ-SIM-042
    fn put(&mut self, s: &str) {
        if let Err(e) = self.f.write_all(s.as_bytes()) {
            self.err.get_or_insert(e.to_string());
        }
        self.bytes += s.len() as u64;
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-042
    /// Cut the file back to `n` bytes (a speculative span runs again).
    fn truncate(&mut self, n: u64) {
        if n >= self.bytes {
            return;
        }
        let r = self.f.flush().and_then(|()| {
            let f = self.f.get_mut();
            f.set_len(n)?;
            f.seek(SeekFrom::Start(n)).map(|_| ())
        });
        if let Err(e) = r {
            self.err.get_or_insert(e.to_string());
        }
        self.bytes = n;
    }
}

/// One command of the host, until its line is written.
#[derive(Clone, Debug, Default)]
struct Command {
    at: Ps,
    cmd: u8,
    arg: u32,
    resp: Option<u32>,
    blocks: u32,
    /// Over the good blocks: now, and before the last of them.
    hash: u64,
    hash_before: u64,
    area: Option<&'static str>,
    /// Failed blocks, and the first of them (from 0).
    failed: u32,
    first_failed: u32,
}

impl Command {
    // TRLC-LINKS: REQ-SIM-042
    fn fail(&mut self, block: u32) {
        if self.failed == 0 {
            self.first_failed = block;
        }
        self.failed += 1;
    }

    // TRLC-LINKS: REQ-SIM-042
    fn line(&self) -> String {
        let resp = self.resp.map_or("-".into(), |v| format!("{v:#010x}"));
        let hash = hash_text(self.hash);
        let mut s = format!(
            "{} CMD{} {:#010x} {} {resp} {hash}",
            self.at, self.cmd, self.arg, self.blocks
        );
        if let Some(a) = self.area {
            s += &format!(" area={a}");
        }
        if self.failed > 0 {
            s += &format!(" failed={} first={}", self.failed, self.first_failed);
        }
        s.push('\n');
        s
    }
}

// TRLC-LINKS: REQ-SIM-042
/// The name of an area other than the user area.
pub(super) fn area_of(p: Partition) -> Option<&'static str> {
    (p != Partition::User).then(|| wlog::area_name(wlog::area_of(p)))
}

// TRLC-LINKS: REQ-SIM-042
/// The reads of the card that follow are the simulator's, for `what`; for whom they were.
pub fn reads_for(card: &mut Emmc, what: Reader) -> Reader {
    let mut was = what;
    for (_, s) in card.areas() {
        was = s.set_reader(what);
    }
    was
}

// TRLC-LINKS: REQ-SIM-042
/// `-` where no data was moved.
fn hash_text(h: u64) -> String {
    match h {
        0 => "-".into(),
        h => format!("{h:016x}"),
    }
}

/// A line that is not written yet.
#[derive(Clone, Debug)]
enum Held {
    Command(Command),
    Line(String),
}

/// The trace as one copy of the chip has it.
#[derive(Clone, Debug)]
pub struct CardTrace {
    out: Arc<Mutex<Out>>,
    /// What this copy has written: a restored copy cuts the file back to it.
    bytes: u64,
    lines: u64,
    /// Commands not written yet: the last one, or those from an open data command on.
    held: Vec<Held>,
    /// The card moves data for the first command in `held`.
    data: bool,
    /// The open data command was written before its end ([`HELD_MAX`]).
    let_go: bool,
    /// Why the trace is not complete.
    lost: Option<&'static str>,
}

impl CardTrace {
    // TRLC-LINKS: REQ-SIM-042
    /// Create the file. `missing`: why the trace cannot have the whole run.
    pub fn create(p: &Path, missing: Option<&'static str>) -> std::io::Result<Self> {
        let mut o = Out {
            f: BufWriter::new(std::fs::File::create(p)?),
            bytes: 0,
            err: None,
        };
        o.put(HEAD);
        Ok(CardTrace {
            bytes: o.bytes,
            out: Arc::new(Mutex::new(o)),
            lines: 0,
            held: Vec::new(),
            data: false,
            let_go: false,
            lost: missing,
        })
    }

    // TRLC-LINKS: REQ-SIM-042
    fn write(&mut self, line: &str) {
        self.out.lock().unwrap().put(line);
        self.bytes += line.len() as u64;
        self.lines += 1;
    }

    // TRLC-LINKS: REQ-SIM-042
    fn write_held(&mut self) {
        self.data = false;
        for h in std::mem::take(&mut self.held) {
            match h {
                Held::Command(c) => self.write(&c.line()),
                Held::Line(l) => self.write(&l),
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-042
    /// The command that a data block belongs to.
    fn mover(&mut self) -> Option<&mut Command> {
        let (is_open, let_go) = (self.data, self.let_go);
        let mut all = self.held.iter_mut().filter_map(|h| match h {
            Held::Command(c) if !let_go => Some(c),
            _ => None,
        });
        match is_open {
            true => all.next(),
            false => all.next_back(),
        }
    }

    // TRLC-LINKS: REQ-SIM-042
    /// Take the account of the card's reads at `at`: the line before it explains `explained`
    /// blocks that the card read for the board.
    pub fn account(&mut self, at: Ps, card: &mut Emmc, explained: u64) {
        let mut device = 0;
        for (p, s) in card.areas() {
            let r = s.take_reads();
            device += r.device;
            for r in r.sim {
                self.sim(at, r.what, (r.first, r.end - r.first), area_of(p));
            }
        }
        if device > explained {
            self.lost.get_or_insert("the card was read without a line");
        }
    }

    // TRLC-LINKS: REQ-SIM-042
    /// `n` blocks from `first` on that the simulator read for itself.
    pub fn sim(&mut self, at: Ps, what: &str, (first, n): (u64, u64), area: Option<&'static str>) {
        let area = area.map_or(String::new(), |a| format!(" area={a}"));
        let line = format!("{at} SIM {first:#x} {n} ok - what={what}{area}\n");
        self.held.push(Held::Line(line));
        if self.held.len() == 1 {
            self.write_held();
        }
    }

    // TRLC-LINKS: REQ-SIM-042
    /// A command reached the card. `open`: the card had a data phase before and after it.
    pub(super) fn command(
        &mut self,
        (at, cmd, arg): (Ps, u8, u32),
        resp: Option<u32>,
        open: (bool, bool),
    ) {
        let goes_on = (self.data || self.let_go) && open == (true, true);
        let is_full = self.held.len() >= HELD_MAX;
        if !goes_on || is_full {
            self.write_held();
        }
        self.let_go = goes_on && (self.let_go || is_full);
        if !goes_on && open.1 {
            self.data = true;
        }
        self.held.push(Held::Command(Command {
            at,
            cmd,
            arg,
            resp,
            ..Default::default()
        }));
    }

    // TRLC-LINKS: REQ-SIM-042
    /// A block of the open data command, or of the last one: a card without a data phase gives
    /// the controller none, which is a failed block of the command it has just refused.
    pub(super) fn block(&mut self, data: &[u8], is_good: bool, area: Option<&'static str>) {
        let Some(c) = self.mover() else {
            self.lost
                .get_or_insert("a data block came long after its command");
            return;
        };
        c.hash_before = c.hash;
        if is_good {
            c.hash = fnv1a(c.hash, data);
        } else {
            c.fail(c.blocks);
        }
        c.area = c.area.or(area);
        c.blocks += 1;
    }

    // TRLC-LINKS: REQ-SIM-042
    /// The controller did not get the block that the card has just sent.
    pub(super) fn last_block_failed(&mut self) {
        if let Some(c) = self.mover().filter(|c| c.blocks > 0) {
            c.hash = c.hash_before;
            c.fail(c.blocks - 1);
        }
    }

    // TRLC-LINKS: REQ-SIM-042
    /// The loader model's read of `data` from sector `lba` on.
    pub(super) fn loader(&mut self, at: Ps, (lba, data): (u64, &[u8]), is_good: bool) {
        self.write_held();
        let n = data.len().div_ceil(crate::storage::SECTOR);
        let how = if is_good { "ok" } else { "failed" };
        let hash = hash_text(if is_good { fnv1a(0, data) } else { 0 });
        self.write(&format!("{at} LOADER {lba:#x} {n} {how} {hash}\n"));
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-042
    /// This copy of the chip goes on: what another one has written after it was made goes.
    pub(super) fn rewind(&self) {
        self.out.lock().unwrap().truncate(self.bytes);
    }

    // TRLC-LINKS: REQ-SIM-042
    /// The end of the run: the lines written, and why the trace is not complete if it is not.
    pub fn finish(mut self) -> Result<(u64, Option<&'static str>), String> {
        self.write_held();
        let mut o = self.out.lock().unwrap();
        if self.lost.is_none() && o.err.is_none() {
            o.put(&format!("end commands={}\n", self.lines));
        }
        if let Err(e) = o.f.flush() {
            o.err.get_or_insert(e.to_string());
        }
        match &o.err {
            Some(e) => Err(e.clone()),
            None => Ok((self.lines, self.lost)),
        }
    }
}
