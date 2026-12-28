// ENGMODEL-OWNER-UNIT: FU-CLI
//! `helixlt-sim compare A B`: whether two runs gave the same, and where they part. The files
//! are equal byte by byte, but for the commit of the simulator, which two builds have to
//! differ in: the `simulator commit:` line of a log, the commit field in the header of a card
//! write log, and with it the hash of that file in the log.

use crate::hostopts::STATE_HEAD;
use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

/// `compare` arguments.
#[derive(clap::Args, Debug)]
pub(crate) struct CompareArgs {
    /// A file, or a directory with the files of a run.
    a: PathBuf,
    /// The same of the other run, under the same names.
    b: PathBuf,
}

const COMMIT_LINE: &str = "simulator commit: ";
const WRITE_LOG_LINE: &str = "emmc-write-log: ";
/// The commit in the header of a write log (`board::host::wlog`).
const WRITE_LOG_COMMIT: std::ops::Range<usize> = 48..88;
/// Longest part of a line that is shown.
const SHOWN: usize = 200;

/// How two files compare.
#[derive(Debug, PartialEq, Eq)]
enum Found {
    Same,
    /// Only the simulator's commit differs.
    OtherCommit,
    /// The first difference.
    Different(String),
}

// TRLC-LINKS: REQ-SIM-021, REQ-SIM-030
pub(crate) fn compare(c: &CompareArgs) -> crate::R {
    let mut bad = 0;
    let names = names(&c.a, &c.b)?;
    for n in &names {
        let (a, b) = match n.as_os_str().is_empty() {
            true => (c.a.clone(), c.b.clone()),
            false => (c.a.join(n), c.b.join(n)),
        };
        let name = if n.as_os_str().is_empty() { &a } else { n };
        let text = match files(&a, &b)? {
            Found::Same => "same".into(),
            Found::OtherCommit => "same, but for the commit of the simulator".into(),
            Found::Different(d) => {
                bad += 1;
                format!("DIFFERENT: {d}")
            }
        };
        println!("{}: {text}", name.display());
    }
    println!("compare: files={} different={bad}", names.len());
    Ok(ExitCode::from(u8::from(bad > 0)))
}

// TRLC-LINKS: REQ-SIM-021
/// The files to compare: those of both directories, or the empty name for two files.
fn names(a: &Path, b: &Path) -> Result<BTreeSet<PathBuf>, String> {
    match (a.is_dir(), b.is_dir()) {
        (false, false) => Ok([PathBuf::new()].into()),
        (true, true) => {
            let mut all = BTreeSet::new();
            for d in [a, b] {
                list(d, Path::new(""), &mut all).map_err(|e| format!("{}: {e}", d.display()))?;
            }
            Ok(all)
        }
        _ => Err("compare: two files or two directories".into()),
    }
}

// TRLC-LINKS: REQ-SIM-021
fn list(top: &Path, sub: &Path, all: &mut BTreeSet<PathBuf>) -> std::io::Result<()> {
    for e in std::fs::read_dir(top.join(sub))? {
        let e = e?;
        let name = sub.join(e.file_name());
        if e.file_type()?.is_dir() {
            list(top, &name, all)?;
        } else {
            all.insert(name);
        }
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-021
fn files(a: &Path, b: &Path) -> Result<Found, String> {
    for (p, other) in [(a, b), (b, a)] {
        if !p.exists() {
            let d = format!("only {} exists", other.display());
            return Ok(Found::Different(d));
        }
    }
    let read = |p: &Path| std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()));
    let (da, db) = (read(a)?, read(b)?);
    if da == db {
        return Ok(Found::Same);
    }
    let (ta, tb) = (std::str::from_utf8(&da), std::str::from_utf8(&db));
    Ok(match (ta, tb) {
        _ if [&da, &db].iter().all(|d| d.starts_with(b"HXWLOG1\n")) => write_logs(da, db),
        (Ok(ta), Ok(tb)) => texts((ta, a), (tb, b)),
        _ => Found::Different(bytes(&da, &db)),
    })
}

// TRLC-LINKS: REQ-SIM-021
fn bytes(a: &[u8], b: &[u8]) -> String {
    let n = a.iter().zip(b).take_while(|(x, y)| x == y).count();
    let one = |d: &[u8]| d.get(n).map_or("the end".into(), |v| format!("{v:#04x}"));
    format!("at byte {n:#x}: {} and {}", one(a), one(b))
}

// TRLC-LINKS: REQ-SIM-021, REQ-SIM-030
/// Two write logs that are not equal.
fn write_logs(mut a: Vec<u8>, mut b: Vec<u8>) -> Found {
    use board::host::wlog;
    for d in [&mut a, &mut b] {
        if let Some(c) = d.get_mut(WRITE_LOG_COMMIT) {
            c.fill(0);
        }
    }
    if a == b {
        return Found::OtherCommit;
    }
    let first = a.iter().zip(&b).take_while(|(x, y)| x == y).count() as u64;
    let place = match first.checked_sub(wlog::HEADER) {
        None => "in the header, ".into(),
        Some(o) => format!("in entry {}, ", o / wlog::ENTRY + 1),
    };
    Found::Different(place + &bytes(&a, &b))
}

/// A line of a text with the commit taken out.
#[derive(PartialEq, Eq)]
struct Line<'a> {
    text: &'a str,
    /// It named the commit, or a hash of a file that has it.
    had_commit: bool,
}

// TRLC-LINKS: REQ-SIM-021
/// The lines of a text; `log`: the log of a run, whose write logs (if both runs kept them,
/// [`kept`]) are compared themselves.
fn lines<'a>(t: &'a str, log: bool, kept: &dyn Fn(&str) -> bool) -> Vec<Line<'a>> {
    let one = |l: &'a str| {
        let mut text = l;
        if log && l.starts_with(COMMIT_LINE) {
            text = COMMIT_LINE;
        } else if let Some(r) = l.strip_prefix(WRITE_LOG_LINE).filter(|_| log) {
            let cut = l.rfind(" sha256=");
            let file = r.split(" writes=").next().unwrap_or("");
            if let Some(n) = cut.filter(|_| kept(file)) {
                text = &l[..n];
            }
        }
        Line {
            text,
            had_commit: text.len() != l.len(),
        }
    };
    t.split('\n').map(one).collect()
}

// TRLC-LINKS: REQ-SIM-021
fn texts((a, pa): (&str, &Path), (b, pb): (&str, &Path)) -> Found {
    let is_log = [a, b].iter().all(|t| {
        let mut head = t.lines().take(10);
        head.any(|l| l.starts_with(COMMIT_LINE))
    });
    // the write log that a line names: of the same content beside both logs
    let kept = |f: &str| {
        let beside = |p: &Path| p.parent().unwrap_or(Path::new("")).join(f);
        let (x, y) = (beside(pa), beside(pb));
        x != y && matches!(files(&x, &y), Ok(Found::Same | Found::OtherCommit))
    };
    let (la, lb) = (lines(a, is_log, &kept), lines(b, is_log, &kept));
    let n = la
        .iter()
        .zip(&lb)
        .take_while(|(x, y)| x.text == y.text)
        .count();
    if n == la.len() && n == lb.len() {
        return match la.iter().chain(&lb).any(|l| l.had_commit) {
            true => Found::OtherCommit,
            false => Found::Same,
        };
    }
    let one = |l: &[Line<'_>]| {
        let t = l.get(n).map_or("the end", |l| l.text);
        t.chars().take(SHOWN).collect::<String>()
    };
    let (x, y) = (one(&la), one(&lb));
    // the lines of two states have names: the one that comes in both tells most
    let what = match a.starts_with(STATE_HEAD) && b.starts_with(STATE_HEAD) {
        true => format!("state of {}, ", x.split('=').next().unwrap_or("")),
        false => String::new(),
    };
    Found::Different(format!("{what}line {}: `{x}` and `{y}`", n + 1))
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-021, REQ-SIM-030
    #[test]
    fn only_the_commit_may_differ() {
        let top = std::env::temp_dir().join(format!("helixlt-compare-{}", std::process::id()));
        let dir = |n: &str, commit: &str, last: u8, log: &str| {
            let d = top.join(n);
            std::fs::create_dir_all(d.join("sub")).unwrap();
            let mut w = b"HXWLOG1\n".to_vec();
            w.resize(48, 1);
            w.extend(commit.as_bytes());
            w.resize(88 + 2 * 536, 0);
            *w.last_mut().unwrap() = last;
            std::fs::write(d.join("w"), &w).unwrap();
            let sha = format!("{commit}{last}");
            let l = format!("simulator commit: {commit}\nx\n{log}: w writes=2 sha256={sha}\n");
            std::fs::write(d.join("log"), l).unwrap();
            std::fs::write(
                d.join("sub/s"),
                format!("{STATE_HEAD}\na.b=1\na.c={last}\n"),
            )
            .unwrap();
            d
        };
        let is = |a: &Path, b: &Path, f: &str| files(&a.join(f), &b.join(f)).unwrap();
        let log = "emmc-write-log";
        let (a, b) = (dir("a", "1111", 0, log), dir("b", "2222", 0, log));
        assert_eq!(names(&a, &b).unwrap().len(), 3);
        assert_eq!(is(&a, &b, "w"), Found::OtherCommit);
        assert_eq!(is(&a, &b, "log"), Found::OtherCommit);
        assert_eq!(is(&a, &b, "sub/s"), Found::Same);
        let args = |a: &Path, b: &Path| CompareArgs {
            a: a.into(),
            b: b.into(),
        };
        let ok = |a: &Path, b: &Path| compare(&args(a, b)).unwrap() == ExitCode::SUCCESS;
        assert!(ok(&a, &b) && ok(&a.join("w"), &b.join("w")));
        assert!(compare(&args(&a, &b.join("w"))).is_err());

        // another content of the write log shows in it and in the log
        let c = dir("c", "2222", 7, log);
        let diff = |f: &str| match is(&a, &c, f) {
            Found::Different(d) => d,
            x => panic!("{f}: {x:?}"),
        };
        assert!(
            diff("w").starts_with("in entry 2, at byte 0x487: "),
            "{}",
            diff("w")
        );
        assert!(diff("log").contains("sha256=1111"), "{}", diff("log"));
        assert_eq!(diff("sub/s"), "state of a.c, line 3: `a.c=0` and `a.c=7`");
        assert!(!ok(&a, &c));
        // a hash of another file is compared
        let e = dir("e", "1111", 0, "emmc-trace");
        let f = dir("f", "2222", 0, "emmc-trace");
        assert!(matches!(is(&e, &f, "log"), Found::Different(_)));
        // a file that is missing
        std::fs::remove_file(b.join("sub/s")).unwrap();
        assert!(!ok(&a, &b));
        std::fs::remove_dir_all(&top).unwrap();
    }
}
