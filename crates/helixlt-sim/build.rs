// ENGMODEL-OWNER-UNIT: FU-CLI
//! The simulator's own git commit, printed by `helixlt-sim run` (`simulator commit: ...`), so
//! that evidence from a run names the exact source it came from: the full commit hash, with
//! `-dirty` when the working tree had changes, or `unknown` outside a git checkout.
use std::path::Path;
use std::process::Command;

// TRLC-LINKS: REQ-SIM-020
fn git(args: &[&str]) -> Option<String> {
    let o = Command::new("git").args(args).output().ok()?;
    o.status
        .success()
        .then(|| String::from_utf8_lossy(&o.stdout).trim().to_string())
}

// TRLC-LINKS: REQ-SIM-020
/// The full commit hash, with `-dirty` when tracked files changed; `unknown` outside git.
fn commit_id() -> String {
    let Some(h) = git(&["rev-parse", "HEAD"]).filter(|h| h.len() == 40) else {
        return "unknown".to_string();
    };
    let dirty =
        git(&["status", "--porcelain", "--untracked-files=no"]).is_some_and(|s| !s.is_empty());
    if dirty {
        format!("{h}-dirty")
    } else {
        h
    }
}

// TRLC-LINKS: REQ-SIM-020
/// Rerun on a new commit: HEAD, the index and the refs of this worktree's git dir and of the
/// common git dir (worktrees share refs there).
fn rerun_on_git_changes() {
    let Some(d) = git(&["rev-parse", "--absolute-git-dir"]) else {
        return;
    };
    for f in ["HEAD", "index", "refs", "packed-refs"] {
        println!("cargo:rerun-if-changed={d}/{f}");
    }
    let Some(c) = git(&["rev-parse", "--git-common-dir"]) else {
        return;
    };
    let c = if Path::new(&c).is_absolute() {
        c
    } else {
        format!(
            "{}/{c}",
            std::env::var("CARGO_MANIFEST_DIR").unwrap_or_default()
        )
    };
    println!("cargo:rerun-if-changed={c}/refs");
    println!("cargo:rerun-if-changed={c}/packed-refs");
}

// TRLC-LINKS: REQ-SIM-020
fn main() {
    println!("cargo:rustc-env=HELIXLT_SIM_COMMIT={}", commit_id());
    // a new commit (HEAD, branch refs, the index) or any source change in the workspace
    rerun_on_git_changes();
    let ws = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    for d in ["crates", "Cargo.toml", "Cargo.lock"] {
        println!("cargo:rerun-if-changed={}", ws.join(d).display());
    }
}
