// ENGMODEL-OWNER-UNIT: FU-CLI
//! `--emmc-trace FILE`: the trace of the card ([`board::host::trace`]) from the start of the run
//! to its end.

use crate::emmc_cut::hex;
use board::helix::HelixBoard;
use board::host::trace::CardTrace;
use devices::emmc::Partition;
use devices::store::{CowStore, Reader};
use sha2::{Digest, Sha256};
use std::cell::RefCell;
use std::path::Path;

type Host = board::host::HostChip<board::core::Armv7mCore>;

thread_local! {
    /// Reads of the image file past the card's store (whole-image hashes): purpose, sectors.
    static FILE_READS: RefCell<Vec<(&'static str, u64)>> = const { RefCell::new(Vec::new()) };
}

// TRLC-LINKS: REQ-SIM-042
/// `bytes` from the start of the card's image file were read for `what`.
pub(crate) fn file_read(what: &'static str, bytes: u64) {
    FILE_READS.with_borrow_mut(|v| v.push((what, bytes.div_ceil(512))));
}

// TRLC-LINKS: REQ-SIM-042
fn write_file_reads(t: &mut CardTrace, at: sim_core::Ps) {
    for (what, n) in FILE_READS.take() {
        t.sim(at, what, (0, n), None);
    }
}

// TRLC-LINKS: REQ-SIM-042
/// Open the trace; its first lines are what the simulator read before the start. A run from a
/// snapshot has nothing of what came before that, so its trace does not count as complete.
pub(crate) fn start(p: &Path, resumed: bool, hb: &mut HelixBoard) -> Result<(), String> {
    let now = hb.now();
    let host = hb.board.get_mut::<Host>(hb.ids.host);
    let h = host.ok_or("--emmc-trace: no host model")?;
    let missing = resumed.then_some("the run started from a snapshot");
    let mut t = CardTrace::create(p, missing).map_err(|e| format!("{}: {e}", p.display()))?;
    write_file_reads(&mut t, now);
    if let Some(e) = h.emmc.as_mut() {
        t.account(now, e, 0);
        e.account_reads(Some("other"));
    }
    h.emmc_faults.trace = Some(t);
    Ok(())
}

// TRLC-LINKS: REQ-SIM-042
/// No trace: no account of the reads.
pub(crate) fn none(hb: &mut HelixBoard) {
    let host = hb.board.get_mut::<Host>(hb.ids.host);
    if let Some(e) = host.and_then(|h| h.emmc.as_mut()) {
        e.account_reads(None);
    }
}

// TRLC-LINKS: REQ-SIM-020, REQ-SIM-042
/// A snapshot is about to take every written sector.
#[cfg(feature = "snapshot")]
pub(crate) fn snapshot(hb: &mut HelixBoard) {
    let host = hb.board.get_mut::<Host>(hb.ids.host);
    let Some(h) = host.filter(|h| h.emmc_faults.trace.is_some()) else {
        return;
    };
    h.account_card(0);
    for (_, s) in h.emmc.iter_mut().flat_map(|e| e.areas()) {
        let was = s.set_reader(Reader::Sim("snapshot"));
        s.note_written_read();
        s.set_reader(was);
    }
    h.account_card(0);
}

// TRLC-LINKS: REQ-SIM-042
/// The last line, and a line in the log.
pub(crate) fn finish(p: &Path, hb: &mut HelixBoard) -> Result<(), String> {
    let now = hb.now();
    let Some(h) = hb.board.get_mut::<Host>(hb.ids.host) else {
        return Ok(());
    };
    let Some(mut t) = h.emmc_faults.trace.take() else {
        return Ok(());
    };
    if let Some(e) = h.emmc.as_mut() {
        t.account(now, e, 0);
    }
    write_file_reads(&mut t, now);
    let (n, lost) = t.finish().map_err(|e| format!("{}: {e}", p.display()))?;
    let sha = crate::emmc_cut::sha256_file(p)?;
    eprintln!(
        "emmc-trace: {} commands={n} sha256={}",
        p.display(),
        hex(&sha)
    );
    if let Some(why) = lost {
        eprintln!("note: the trace of the card is not complete, no end line: {why}");
    }
    Ok(())
}

/// Unreadable sectors that a line lists; of more it has the count and a hash.
const LISTED: usize = 16;

// TRLC-LINKS: REQ-SIM-030, REQ-SIM-042
/// `emmc-card: start|end user-sha256=H unreadable=LIST boot1-sha256=H boot2-sha256=H
/// ext-csd-sha256=H`: which card the traced run began and ended with. `user`: the hash of the
/// user area, if it is known already.
pub(crate) fn card_line(when: &str, user: Option<[u8; 32]>, hb: &mut HelixBoard) {
    let host = hb.board.get_mut::<Host>(hb.ids.host);
    let Some(e) = host.and_then(|h| h.emmc.as_mut()) else {
        return;
    };
    let mut line = format!("emmc-card: {when}");
    let known = |p| user.filter(|_| p == Partition::User);
    for (p, s) in e.areas() {
        let name = match p {
            Partition::User => "user",
            Partition::Boot1 => "boot1",
            _ => "boot2",
        };
        let sha = known(p).unwrap_or_else(|| store_sha(s));
        line += &format!(" {name}-sha256={}", hex(&sha));
    }
    let bad = e.read_error_sectors().filter(|s| s.1.healed_at.is_none());
    let bad: Vec<String> = bad.map(|s| format!("{:#x}", s.0)).collect();
    line += &format!(" unreadable={}", unreadable(&bad));
    let csd = Sha256::digest(e.ext_csd());
    eprintln!("{line} ext-csd-sha256={}", hex(&csd));
    if let Some(h) = hb.board.get_mut::<Host>(hb.ids.host) {
        h.account_card(0); // the lines of these reads have the time of now
    }
}

// TRLC-LINKS: REQ-SIM-030
/// `none`, the sectors, or `N:sha256=H` with the hash of the list, joined by commas.
fn unreadable(bad: &[String]) -> String {
    match bad.len() {
        0 => "none".into(),
        n if n > LISTED => format!("{n}:sha256={}", hex(&Sha256::digest(bad.join(",")))),
        _ => bad.join(","),
    }
}

// TRLC-LINKS: REQ-SIM-030
fn store_sha(s: &mut CowStore) -> [u8; 32] {
    let was = s.set_reader(Reader::Sim("card-hash"));
    let (mut h, mut buf) = (Sha256::new(), vec![0; 1 << 20]);
    let mut off = 0;
    while off < s.len() {
        let k = (s.len() - off).min(buf.len() as u64);
        s.read(off, &mut buf[..k as usize]);
        h.update(&buf[..k as usize]);
        off += k;
    }
    s.set_reader(was);
    h.finalize().into()
}

// TRLC-LINKS: REQ-SIM-030
/// Whether the user area is exactly the image of `len` bytes that the run was given.
pub(crate) fn is_image(hb: &mut HelixBoard, len: u64) -> bool {
    let host = hb.board.get_mut::<Host>(hb.ids.host);
    let e = host.and_then(|h| h.emmc.as_mut());
    let s = e.and_then(|e| e.store(Partition::User));
    s.is_some_and(|s| s.dirty_blocks() == 0 && s.len() == len && s.base_len() == len)
}
