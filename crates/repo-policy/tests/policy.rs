// ENGMODEL-OWNER-UNIT: FU-SIM-POLICY
//! Repository policy tests (see the crate README).

use repo_policy::{fnv1a, repo_root, tracked_files, without_notice};
use std::fs;

/// Sibling repositories checked out next to this one (CI and the local workspace).
const SIBLINGS: &[&str] = &[
    "open-helixlt-sim",
    "open-sharc-toolchain",
    "open-helixlt-sdk",
    "open-helixlt-sounds",
    "open-helixlt-firmware",
];

/// Hashes of vendor and vendor-product names, exact case (FNV-1a 64 of the name).
const VENDOR_HASHES: &[u64] = &[
    0xe881f8063fb32e49,
    0x695e3e6014116e69,
    0x787c15b5462dcb23,
    0x8c9476c0a9893a43,
    0x7999fc7a8c006fb6,
    0xf5df852869b720d6,
    0x28b8e4eece31a676,
    0x8113b1128068068c,
    0x478e087bf59703ac,
    0x0b7bc596b2df93ff,
    0xfda1bca6851457fb,
    0x397df863b4bb579b,
    0xd314bb9a83a5971b,
    0xca93255d13dd08eb,
    0xead17086492da759,
    0x6d36b717fe4d62f9,
    0xe57ff0846630b2b4,
    0x030ce9044a2b14d4,
];

/// Crates whose source files model documented behaviour and must cite their sources.
const CITING_CRATES: &[&str] = &[
    "armv7m",
    "sharc",
    "adsp2146x",
    "lpc43xx",
    "lpc40xx",
    "devices",
    "board",
    "usbip",
];

/// Source files of those crates that model no documented behaviour (glue, CLI, test support).
const CITATION_EXEMPT: &[&str] = &[
    "crates/adsp2146x/src/mock.rs",       // test support (mock CPU port)
    "crates/adsp2146x/src/tests_lp.rs",   // tests
    "crates/adsp2146x/src/tests_twi.rs",  // tests
    "crates/adsp2146x/src/tests_uart.rs", // tests
    "crates/board/src/injections.rs",     // account of the injected faults (no hardware behaviour)
    "crates/board/src/tracked.rs",        // remembers next events (no hardware behaviour)
    "crates/devices/src/lib.rs",          // module list and re-exports
    "crates/devices/src/store.rs", // our own copy-on-write image store (no hardware behaviour)
    "crates/lpc40xx/src/diag.rs",  // diagnostics log
    "crates/lpc40xx/src/timebase.rs", // cycle arithmetic for variable clocks (no documented behaviour)
    "crates/lpc43xx/src/diag.rs",     // diagnostics log
    "crates/lpc43xx/src/ext.rs",      // interface to off-chip parts
    "crates/lpc43xx/src/stub.rs",     // register store for unmodelled blocks (reports unimpl)
];

/// A citation: a spec, a manual, a standard or one of our own format documents.
const CITATION_MARKERS: &[&str] = &[
    "spec 0",
    "spec 1",
    "§",
    "UM10",
    "Table ",
    "PGR",
    "HWR",
    "data sheet",
    "datasheet",
    "loader manual",
    "JEDEC",
    "USB 2",
    "UAC2",
    "USB MIDI",
    "gABI",
    "DWARF",
    "ISO",
    "RFC",
    "IEEE",
    "docs/",
    "SVD",
    "usbip_protocol",
    "ARM",
    "Armv7",
    "Armv6",
    "TRM",
    "chapter",
    "ch. ",
    "USB/IP",
    "remote serial protocol",
    "Debug Adapter Protocol",
];

/// The registry crate a `[[package]]` block of Cargo.lock names, if it comes from a registry.
fn registry_crate(pkg: &str) -> Option<&str> {
    let name = pkg
        .lines()
        .find_map(|l| l.strip_prefix("name = \""))
        .map(|s| s.trim_end_matches('"'))?;
    pkg.contains("source = \"registry+").then_some(name)
}

/// The text of a file that a check needs: without it nothing would be compared.
// TRLC-LINKS: REQ-SIM-070
fn needed_text(path: &std::path::Path) -> String {
    fs::read_to_string(path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

// TRLC-LINKS: REQ-SIM-070
#[test]
fn dependencies_recorded() {
    let root = repo_root();
    // A crate pulled in through a sibling repository's path dependency is recorded by that sibling.
    let mut listed = needed_text(&root.join("docs/third-party.md"));
    for sib in SIBLINGS {
        listed += &needed_text(&root.join("..").join(sib).join("docs/third-party.md"));
    }
    let files = tracked_files();
    let locks: Vec<_> = files.iter().filter(|f| f.ends_with("Cargo.lock")).collect();
    assert!(!locks.is_empty(), "no Cargo.lock is tracked");
    let mut missing = Vec::new();
    for f in locks {
        let lock = needed_text(&root.join(f));
        let crates: Vec<&str> = lock
            .split("[[package]]")
            .filter_map(registry_crate)
            .collect();
        assert!(!crates.is_empty(), "{f}: no registry crate found");
        let unlisted = crates
            .iter()
            .filter(|c| !listed.contains(&format!("`{c}`")));
        missing.extend(unlisted.map(|c| format!("{f}: {c}")));
    }
    assert!(
        missing.is_empty(),
        "registry crates missing from docs/third-party.md: {missing:?}"
    );
}

/// Whether a line holds a vendor name: a word, or two adjacent words with or without a space.
fn line_has_vendor_name(line: &str) -> bool {
    let words: Vec<&str> = line
        .split(|c: char| !(c.is_alphanumeric() || c == '-'))
        .filter(|w| !w.is_empty())
        .collect();
    let hit = |c: &str| VENDOR_HASHES.contains(&fnv1a(c));
    let single = words.iter().any(|w| hit(w));
    single
        || words
            .windows(2)
            .any(|p| hit(&format!("{} {}", p[0], p[1])) || hit(&format!("{}{}", p[0], p[1])))
}

/// `file:line` of every vendor name in a tracked text file (binary and huge files are skipped).
fn vendor_hits(f: &str, bytes: &[u8]) -> Vec<String> {
    if bytes.len() > 8 << 20 || bytes.contains(&0) {
        return Vec::new();
    }
    without_notice(f, &String::from_utf8_lossy(bytes))
        .lines()
        .enumerate()
        .filter(|(_, line)| line_has_vendor_name(line))
        .map(|(n, _)| format!("{f}:{}", n + 1))
        .collect()
}

/// The notice is let through in its own file, and only word for word.
// TRLC-LINKS: REQ-SIM-072
#[test]
fn only_the_notice_may_name_the_maker() {
    let readme = fs::read_to_string(repo_root().join("README.md")).expect("the README");
    let rest = without_notice("README.md", &readme);
    assert!(rest.len() < readme.len(), "the README lacks the notice");
    assert_eq!(rest.lines().count(), readme.lines().count());
    assert_eq!(without_notice("docs/ci.md", &readme), readme);
    let changed = readme.replace("not affiliated", "affiliated");
    assert_eq!(without_notice("README.md", &changed), changed);
}

// TRLC-LINKS: REQ-SIM-072
#[test]
fn no_vendor_names() {
    let root = repo_root();
    let hits: Vec<String> = tracked_files()
        .into_iter()
        .filter_map(|f| fs::read(root.join(&f)).ok().map(|b| vendor_hits(&f, &b)))
        .flatten()
        .collect();
    assert!(hits.is_empty(), "vendor names found: {hits:?}");
}

/// Content this project made itself, allowed despite the ban (prefix, suffix); each with its reason.
/// Every allowed file must have its sha256 listed in `<prefix>README.md` (its provenance record),
/// so a file without a recorded provenance cannot use the exception.
const CONTENT_ALLOWED: &[(&str, &str)] = &[];

/// The complaint for an allowed content file under prefix `p` whose sha256 its README lacks.
fn unrecorded_content(f: &str, p: &str) -> Option<String> {
    let readme = fs::read_to_string(repo_root().join(p).join("README.md")).unwrap_or_default();
    let out = std::process::Command::new("sha256sum")
        .arg(repo_root().join(f))
        .output()
        .expect("sha256sum");
    let sum = String::from_utf8_lossy(&out.stdout)
        .split_whitespace()
        .next()
        .unwrap_or("")
        .to_string();
    (sum.len() != 64 || !readme.contains(&sum))
        .then(|| format!("{f} (sha256 {sum} not recorded in {p}README.md)"))
}

/// The complaint for a tracked file that is firmware, content or a build output, if it is one.
fn banned_file(f: String) -> Option<String> {
    const BANNED_EXT: &[&str] = &[
        ".hxf", ".bin", ".img", ".ldr", ".dxe", ".doj", ".dlb", ".nam", ".wav", ".aif", ".aiff",
        ".flac", ".pcap", ".pcapng", ".sal", ".elf", ".hex",
    ];
    let allowed = CONTENT_ALLOWED
        .iter()
        .find(|(p, x)| f.starts_with(p) && f.ends_with(x));
    if let Some((p, _)) = allowed {
        return unrecorded_content(&f, p);
    }
    let low = f.to_lowercase();
    let in_build_dir = low.split('/').any(|p| p == "target");
    (in_build_dir || BANNED_EXT.iter().any(|e| low.ends_with(e))).then_some(f)
}

// TRLC-LINKS: REQ-SIM-073, REQ-SIM-032
#[test]
fn no_firmware_or_content_files() {
    let mut bad: Vec<String> = tracked_files()
        .into_iter()
        .filter_map(banned_file)
        .collect();
    bad.truncate(20);
    assert!(
        bad.is_empty(),
        "firmware, content or build files are tracked: {bad:?}"
    );
}

// TRLC-LINKS: REQ-SIM-071
#[test]
fn behaviour_files_cite_sources() {
    let root = repo_root();
    let mut bad = Vec::new();
    for f in tracked_files() {
        let Some(rest) = f.strip_prefix("crates/") else {
            continue;
        };
        let krate = rest.split('/').next().unwrap_or("");
        if !CITING_CRATES.contains(&krate) || !f.contains("/src/") || !f.ends_with(".rs") {
            continue;
        }
        if CITATION_EXEMPT.contains(&f.as_str()) {
            continue;
        }
        let text = fs::read_to_string(root.join(&f)).unwrap_or_default();
        if !CITATION_MARKERS.iter().any(|m| text.contains(m)) {
            bad.push(f);
        }
    }
    assert!(
        bad.is_empty(),
        "source files without a source citation: {bad:?}"
    );
}

// TRLC-LINKS: REQ-SIM-111
#[test]
fn the_ci_builds_the_programs_that_are_passed_on() {
    let ci = needed_text(&repo_root().join(".github/workflows/ci.yml"));
    let runs = ci.lines().any(|l| l.trim() == "run: scripts/release.sh");
    assert!(runs, "scripts/release.sh searches them for directories");
}
