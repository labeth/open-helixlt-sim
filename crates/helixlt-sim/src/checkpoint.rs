// ENGMODEL-OWNER-UNIT: FU-CLI
//! Checkpoints for long runs (`--checkpoint FILE[,every=TIME]`): the whole board, plus the
//! USB/IP exporter's session when `--usbip` is on, saved to FILE every TIME of simulated time
//! and whenever asked (FILE.request appears, or SIGUSR1). A run continues from one with
//! `--load-snapshot FILE`.
//!
//! - Crash safety: the file is written as FILE.tmp, flushed to disk, the current FILE is kept
//!   as FILE.prev (hard link, then rename), and FILE.tmp is renamed to FILE; a run killed at
//!   any point leaves a complete FILE or FILE.prev (POSIX rename is atomic).
//! - USB/IP: a checkpoint is taken only where no transfer is in flight (the exporter is
//!   quiescent); a due or requested checkpoint waits for such a point. A driver asks for one at
//!   a quiet point of its own (FILE.request) and waits for the line
//!   `saved checkpoint FILE at T s` on stderr; FILE.request is removed after that line.
//! - A checkpoint never changes the run: it is taken between two board steps at the time the
//!   board reached, without shortening a step.

use sim_core::Ps;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

/// Set by SIGUSR1: take a checkpoint at the next quiet point.
pub static REQUEST: AtomicBool = AtomicBool::new(false);

/// Snapshot section tag of the USB/IP exporter state.
pub const USB_SECTION: [u8; 4] = *b"USBX";

/// How often the request file is looked for (wall time).
const POLL: Duration = Duration::from_millis(50);

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Spec {
    pub path: PathBuf,
    pub every: Option<Ps>,
}

// TRLC-LINKS: REQ-SIM-020
/// `FILE[,every=TIME]`.
pub fn parse(s: &str) -> Result<Spec, String> {
    let (f, every) = match s.rsplit_once(",every=") {
        Some((f, t)) => {
            let t = board::script::parse_time(t)?;
            if t == 0 {
                return Err(format!("--checkpoint {s}: every= must be more than 0"));
            }
            (f, Some(t))
        }
        None => (s, None),
    };
    if f.is_empty() {
        return Err("--checkpoint FILE[,every=TIME]: no file".into());
    }
    Ok(Spec {
        path: f.into(),
        every,
    })
}

// TRLC-LINKS: REQ-SIM-020
fn with_suffix(p: &Path, suffix: &str) -> PathBuf {
    let mut s = p.as_os_str().to_owned();
    s.push(suffix);
    s.into()
}

// TRLC-LINKS: REQ-SIM-020
/// The file whose appearance asks for a checkpoint.
pub fn request_path(p: &Path) -> PathBuf {
    with_suffix(p, ".request")
}

// TRLC-LINKS: REQ-SIM-020
/// The previous checkpoint.
pub fn prev_path(p: &Path) -> PathBuf {
    with_suffix(p, ".prev")
}

// TRLC-LINKS: REQ-SIM-020
/// Write `data` to `p` crash-safely, keeping the file it replaces as `p.prev`.
pub fn write_atomic(p: &Path, data: &[u8]) -> std::io::Result<()> {
    let tmp = with_suffix(p, ".tmp");
    {
        let mut f = std::fs::File::create(&tmp)?;
        f.write_all(data)?;
        f.sync_all()?;
    }
    if p.exists() {
        let prev = prev_path(p);
        let prev_tmp = with_suffix(p, ".prev.tmp");
        let _ = std::fs::remove_file(&prev_tmp);
        // a hard link keeps FILE in place until the new one replaces it
        if std::fs::hard_link(p, &prev_tmp).is_ok() {
            std::fs::rename(&prev_tmp, &prev)?;
        } else {
            std::fs::rename(p, &prev)?;
        }
    }
    std::fs::rename(&tmp, p)?;
    let dir = p
        .parent()
        .filter(|d| !d.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    if let Ok(d) = std::fs::File::open(dir) {
        let _ = d.sync_all();
    }
    Ok(())
}

// ENGMODEL-LINKS: SM-SIM-CHECKPOINT, STATE-CKPT-IDLE, STATE-CKPT-DEFERRED
/// When the next checkpoint is due.
#[derive(Debug)]
pub struct Checkpointer {
    pub spec: Spec,
    next_due: Option<Ps>,
    requested: bool,
    polled: Option<Instant>,
    /// Simulated time since which a due checkpoint waits for a quiet USB point.
    deferred_since: Option<Ps>,
    deferral_noted: bool,
}

impl Checkpointer {
    // TRLC-LINKS: REQ-SIM-020
    pub fn new(spec: Spec, now: Ps) -> Self {
        let next_due = spec.every.map(|e| now.saturating_add(e));
        Checkpointer {
            spec,
            next_due,
            requested: false,
            polled: None,
            deferred_since: None,
            deferral_noted: false,
        }
    }

    // TRLC-LINKS: REQ-SIM-024
    // TRLC-LINKS: REQ-SIM-020
    /// A checkpoint is wanted at `now`: `every=` reached, SIGUSR1, or the request file exists
    /// (looked for at most every 50 ms of wall time).
    pub fn due(&mut self, now: Ps) -> bool {
        if REQUEST.swap(false, Ordering::SeqCst) {
            self.requested = true;
        }
        if !self.requested && self.polled.is_none_or(|t| t.elapsed() >= POLL) {
            self.polled = Some(Instant::now());
            if request_path(&self.spec.path).exists() {
                self.requested = true;
            }
        }
        self.requested || self.next_due.is_some_and(|t| now >= t)
    }

    // ENGMODEL-LINKS: TR-CKPT-DEFER, TR-CKPT-DEFER-BUSY, EVT-CHECKPOINT-DUE, EVT-USB-TRANSFER-START
    // TRLC-LINKS: REQ-SIM-025
    // TRLC-LINKS: REQ-SIM-020
    /// A due checkpoint cannot be taken at `now` (USB transfer in flight): returns a note to
    /// print once when the wait has lasted 10 s of simulated time.
    pub fn deferred(&mut self, now: Ps) -> Option<String> {
        let since = *self.deferred_since.get_or_insert(now);
        if !self.deferral_noted && now.saturating_sub(since) >= 10 * sim_core::PS_PER_S {
            self.deferral_noted = true;
            return Some(format!(
                "checkpoint {} waits for a point without USB transfers in flight (since {:.6} s)",
                self.spec.path.display(),
                since as f64 / sim_core::PS_PER_S as f64
            ));
        }
        None
    }

    // ENGMODEL-LINKS: TR-CKPT-SAVE, TR-CKPT-SAVE-DEFERRED, EVT-CHECKPOINT-DUE, EVT-USB-TRANSFER-END
    // TRLC-LINKS: REQ-SIM-020
    /// A checkpoint was written (or failed with an error line) at `now`: the next one is due
    /// `every` later; the request (and its file, after the acknowledgement or error line was
    /// printed) is cleared.
    pub fn saved(&mut self, now: Ps) {
        self.next_due = self.spec.every.map(|e| now.saturating_add(e));
        self.deferred_since = None;
        self.deferral_noted = false;
        if self.requested {
            self.requested = false;
            let _ = std::fs::remove_file(request_path(&self.spec.path));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::PS_PER_S;

    fn dir(name: &str) -> PathBuf {
        let d =
            std::env::temp_dir().join(format!("helixlt-sim-ckpt-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    // TRLC-LINKS: REQ-SIM-020
    #[test]
    fn spec_parses() {
        assert_eq!(
            parse("a/b.snap,every=30s").unwrap(),
            Spec {
                path: "a/b.snap".into(),
                every: Some(30 * PS_PER_S)
            }
        );
        assert_eq!(parse("x,y.snap").unwrap().path, PathBuf::from("x,y.snap"));
        assert_eq!(parse("x.snap").unwrap().every, None);
    }

    // TRLC-LINKS: REQ-SIM-020
    #[test]
    fn spec_errors() {
        assert!(parse("x.snap,every=0s").is_err());
        assert!(parse(",every=1s").is_err());
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-024
    /// Every write leaves a complete file; the one it replaces becomes FILE.prev; no temporary
    /// file stays behind.
    #[test]
    fn atomic_write_keeps_previous() {
        let d = dir("atomic");
        let p = d.join("run.ckpt");
        write_atomic(&p, b"first").unwrap();
        assert_eq!(std::fs::read(&p).unwrap(), b"first");
        assert!(!prev_path(&p).exists());
        write_atomic(&p, b"second").unwrap();
        write_atomic(&p, b"third").unwrap();
        assert_eq!(std::fs::read(&p).unwrap(), b"third");
        assert_eq!(std::fs::read(prev_path(&p)).unwrap(), b"second");
        let mut names: Vec<String> = std::fs::read_dir(&d)
            .unwrap()
            .map(|e| e.unwrap().file_name().into_string().unwrap())
            .collect();
        names.sort();
        assert_eq!(names, ["run.ckpt", "run.ckpt.prev"]);
        // a stale temporary file of a run killed while writing is simply replaced
        std::fs::write(d.join("run.ckpt.tmp"), b"partial").unwrap();
        write_atomic(&p, b"fourth").unwrap();
        assert_eq!(std::fs::read(&p).unwrap(), b"fourth");
        assert!(!d.join("run.ckpt.tmp").exists());
        let _ = std::fs::remove_dir_all(&d);
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-024
    #[test]
    fn due_by_time_request_file_and_signal() {
        let d = dir("due");
        let p = d.join("c.snap");
        let mut c = Checkpointer::new(
            Spec {
                path: p.clone(),
                every: Some(PS_PER_S),
            },
            0,
        );
        assert!(!c.due(PS_PER_S - 1));
        assert!(c.due(PS_PER_S));
        c.saved(PS_PER_S + 5);
        assert!(!c.due(2 * PS_PER_S));
        assert!(c.due(2 * PS_PER_S + 5));
        c.saved(2 * PS_PER_S + 5);
        // request file: due at once (first poll), cleared with the save
        std::fs::write(request_path(&p), b"").unwrap();
        c.polled = None;
        assert!(c.due(2 * PS_PER_S + 6));
        c.saved(2 * PS_PER_S + 6);
        assert!(!request_path(&p).exists());
        c.polled = None;
        assert!(!c.due(2 * PS_PER_S + 7));
        REQUEST.store(true, Ordering::SeqCst);
        assert!(c.due(2 * PS_PER_S + 8));
        c.saved(2 * PS_PER_S + 8);
        assert!(!c.due(2 * PS_PER_S + 9));
        // a waiting checkpoint is noted once after 10 s simulated
        assert!(c.deferred(3 * PS_PER_S).is_none());
        assert!(c.deferred(13 * PS_PER_S).is_some());
        assert!(c.deferred(14 * PS_PER_S).is_none());
        let _ = std::fs::remove_dir_all(&d);
    }
}
