// ENGMODEL-OWNER-UNIT: FU-SIM-POLICY
//! The licence rule: every package and every file of ours is under the licence of the
//! repository, and what is not is named in [`EXCEPTIONS`] and in the README, with its reason
//! (ADR-SIM-LICENCE-ONE).

/// The licence of this repository.
pub const LICENCE: &str = "GPL-3.0-or-later";

/// FNV-1a 64 of the text in `LICENSE`: the GPL-3.0 as the FSF publishes it, the same in every
/// repository of the project.
pub const LICENCE_TEXT: u64 = 0x3a7b_2fcb_c1b6_6470;

/// Something in this repository under another licence.
#[derive(Clone, Copy, Debug)]
pub struct Exception {
    /// A file, or a directory with its `/`.
    pub path: &'static str,
    /// Its SPDX identifier.
    pub licence: &'static str,
    pub reason: &'static str,
}

/// What is not under [`LICENCE`]: nothing. Third-party code that is copied in keeps its own
/// licence and notices and is listed here; dependencies are in `docs/third-party.md`.
pub const EXCEPTIONS: &[Exception] = &[];

/// Words that state a licence at the head of a source file, in lower case, and its name.
const PROSE: &[(&str, &str)] = &[
    (concat!("mit", " licen"), "MIT"),
    (concat!("apache", " licen"), "Apache-2.0"),
    (concat!("bsd", " licen"), "BSD"),
    (concat!("gnu", " lesser"), "LGPL"),
    (concat!("mozilla", " public licen"), "MPL-2.0"),
];

/// How many lines the head of a file has, where its licence is stated.
const HEAD: usize = 30;

/// The licence `path` must have.
// TRLC-LINKS: REQ-SIM-070
pub fn expected(path: &str, exceptions: &[Exception]) -> &'static str {
    let named =
        |e: &&Exception| path == e.path || (e.path.ends_with('/') && path.starts_with(e.path));
    exceptions.iter().find(named).map_or(LICENCE, |e| e.licence)
}

/// Every licence that the file `path` with content `text` states: a package its field (`none`
/// if it has none), any file its SPDX headers, a source file also the words at its head.
// TRLC-LINKS: REQ-SIM-070
pub fn stated(path: &str, text: &str) -> Vec<String> {
    let name = path.rsplit('/').next().unwrap_or(path);
    let mut found = match name {
        "Cargo.toml" => cargo_field(text),
        "package.json" => vec![json_field(text)],
        _ => Vec::new(),
    };
    found.extend(spdx(text));
    if !name.ends_with(".md") {
        found.extend(prose(text));
    }
    found
}

/// Files whose licence is not the expected one, as `path: licence`.
// TRLC-LINKS: REQ-SIM-070
pub fn wrong(path: &str, text: &str, exceptions: &[Exception]) -> Vec<String> {
    let want = expected(path, exceptions);
    stated(path, text)
        .into_iter()
        .filter(|l| l != want)
        .map(|l| format!("{path}: {l}, not {want}"))
        .collect()
}

/// The licence fields of a Cargo manifest; one that inherits its field has the workspace's.
// TRLC-LINKS: REQ-SIM-070
fn cargo_field(text: &str) -> Vec<String> {
    let lines = || text.lines().map(str::trim);
    let own = |l: &str| {
        let v = l.strip_prefix("license")?.trim_start().strip_prefix('=')?;
        Some(quoted(v))
    };
    let mut found: Vec<String> = lines().filter_map(own).collect();
    if lines().any(|l| l == "license.workspace = true") {
        found.push(LICENCE.into());
    }
    if found.is_empty() && lines().any(|l| l == "[package]") {
        found.push("none".into());
    }
    found
}

/// The licence field of an npm `package.json`.
// TRLC-LINKS: REQ-SIM-070
fn json_field(text: &str) -> String {
    let field = text
        .lines()
        .find_map(|l| l.trim().strip_prefix("\"license\":"));
    field.map_or("none".into(), quoted)
}

/// The first quoted string of `v`.
// TRLC-LINKS: REQ-SIM-070
fn quoted(v: &str) -> String {
    v.split('"').nth(1).unwrap_or("none").to_string()
}

/// The identifiers of the SPDX headers in `text`.
// TRLC-LINKS: REQ-SIM-070
fn spdx(text: &str) -> Vec<String> {
    let marker = concat!("SPDX-License", "-Identifier:");
    text.lines()
        .filter_map(|l| l.split_once(marker))
        .map(|(_, id)| id.trim().trim_end_matches("*/").trim_end().to_string())
        .collect()
}

/// The licences that words at the head of `text` state.
// TRLC-LINKS: REQ-SIM-070
fn prose(text: &str) -> Vec<String> {
    let head: Vec<&str> = text.lines().take(HEAD).collect();
    let head = head.join("\n").to_lowercase();
    let said = PROSE.iter().filter(|(words, _)| head.contains(words));
    said.map(|(_, l)| (*l).to_string()).collect()
}
