//! Model checkers on the JVM (TLC, Apalache) default to heaps of 4 to 8 GB, which nearly filled the
//! swap of a machine. A script that runs `quint verify` must cap them: JVM_ARGS with -Xmx2G for
//! Apalache, and `--tlc-config` (a tlc.json with maxHeap -Xmx2G) on every TLC run.

use std::fs;
use std::path::{Path, PathBuf};

fn repo_root() -> PathBuf {
    let mut d = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    while !d.join(".git").exists() {
        assert!(d.pop(), "no repository root above the policy crate");
    }
    d
}

/// Whether a directory named `name` is walked for scripts (build output and caches are not).
fn walked(name: &str) -> bool {
    !matches!(name, ".git" | "target" | "node_modules" | ".quint") && !name.starts_with("target-")
}

/// Every `*.sh` file under `dir`, skipping build output and caches.
fn scripts(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(rd) = fs::read_dir(dir) else { return };
    for e in rd.flatten() {
        let p = e.path();
        let name = e.file_name().to_string_lossy().into_owned();
        if p.is_dir() && walked(&name) {
            scripts(&p, out);
        } else if !p.is_dir() && name.ends_with(".sh") {
            out.push(p);
        }
    }
}

/// Whether a script runs `quint verify` (an uncommented line with ` verify ` in a script that
/// mentions quint).
fn runs_quint_verify(text: &str) -> bool {
    text.contains("quint")
        && text
            .lines()
            .any(|l| !l.trim_start().starts_with('#') && l.contains(" verify "))
}

/// The heap-cap violations of one script `f` with contents `text`.
fn heap_violations(f: &Path, text: &str, bad: &mut Vec<String>) {
    if !text.contains("JVM_ARGS") || !text.contains("-Xmx2G") {
        bad.push(format!(
            "{}: runs quint verify without JVM_ARGS=-Xmx2G",
            f.display()
        ));
    }
    for (i, l) in text.lines().enumerate() {
        if l.contains("--backend tlc") && !l.contains("--tlc-config") {
            bad.push(format!(
                "{}:{}: TLC run without --tlc-config",
                f.display(),
                i + 1
            ));
        }
    }
}

// TRLC-LINKS: REQ-SIM-070
#[test]
fn quint_jvm_heaps_capped() {
    let mut files = Vec::new();
    scripts(&repo_root(), &mut files);
    let mut bad = Vec::new();
    for f in files {
        let text = fs::read_to_string(&f).unwrap_or_default();
        if runs_quint_verify(&text) {
            heap_violations(&f, &text, &mut bad);
        }
    }
    assert!(bad.is_empty(), "uncapped JVM model checkers: {bad:#?}");
}
