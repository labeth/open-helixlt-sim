// ENGMODEL-OWNER-UNIT: FU-SIM-POLICY
//! The licence rule on this repository's tracked files, and on made-up ones.

use repo_policy::licence::{expected, wrong, Exception, EXCEPTIONS, LICENCE, LICENCE_TEXT};
use repo_policy::{fnv1a, repo_root, tracked_files};
use std::fs;

// TRLC-LINKS: REQ-SIM-070
#[test]
fn everything_is_under_the_repository_licence() {
    let root = repo_root();
    let bad: Vec<String> = tracked_files()
        .iter()
        .filter_map(|f| Some((f, fs::read_to_string(root.join(f)).ok()?)))
        .flat_map(|(f, text)| wrong(f, &text, EXCEPTIONS))
        .collect();
    assert!(bad.is_empty(), "another licence: {bad:#?}");
}

// TRLC-LINKS: REQ-SIM-070
#[test]
fn licence_text_and_readme() {
    let read = |f: &str| fs::read_to_string(repo_root().join(f)).unwrap();
    assert_eq!(fnv1a(&read("LICENSE")), LICENCE_TEXT, "LICENSE changed");
    let readme = read("README.md");
    assert!(readme.contains(LICENCE), "README must name {LICENCE}");
    let files = tracked_files();
    for e in EXCEPTIONS {
        assert!(
            files.iter().any(|f| expected(f, &[*e]) != LICENCE),
            "{e:?}: nothing here has it"
        );
        for words in [e.path, e.licence, e.reason] {
            assert!(readme.contains(words), "{words} missing in README: {e:?}");
        }
    }
}

const COPIED: &[Exception] = &[Exception {
    path: "copied/",
    licence: "MIT",
    reason: "third-party code",
}];

// TRLC-LINKS: REQ-SIM-070
#[test]
fn another_licence_is_found() {
    let spdx = concat!("SPDX-License", "-Identifier:");
    let package = "[package]\nname = \"x\"\n";
    for (path, text, found) in [
        (
            "a/Cargo.toml",
            format!("{package}license = \"MIT\"\n"),
            true,
        ),
        ("a/Cargo.toml", package.to_string(), true),
        (
            "a/Cargo.toml",
            format!("{package}license.workspace = true\n"),
            false,
        ),
        ("a/Cargo.toml", "[workspace]\n".into(), false),
        ("package.json", "  \"license\": \"MIT\",\n".into(), true),
        ("package.json", "{}\n".into(), true),
        ("a.sh", format!("# {spdx} MIT\n"), true),
        ("a.c", format!("/* {spdx} {LICENCE} */\n"), false),
        ("a.h", concat!("/* MIT", " licence. */\n").into(), true),
        ("a.md", concat!("the MIT", " licence\n").into(), false),
        ("copied/a.sh", format!("# {spdx} MIT\n"), false),
        ("copied/a.sh", format!("# {spdx} {LICENCE}\n"), true),
    ] {
        let bad = wrong(path, &text, COPIED);
        assert_eq!(!bad.is_empty(), found, "{path}: {text}: {bad:?}");
    }
}
