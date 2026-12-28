// ENGMODEL-OWNER-UNIT: FU-SIM-POLICY
//! `scripts/compare-builds.sh` finds two builds alike only when their files say something: audio
//! files without sound are equal and compare nothing.

use std::fs;
use std::os::unix::fs::PermissionsExt;
use std::path::{Path, PathBuf};
use std::process::Command;

/// The script, from the repository this crate is in.
fn script() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scripts/compare-builds.sh")
}

/// A WAV file: 24-bit, two channels, 48 kHz, with the given samples.
fn wav(samples: &[i32]) -> Vec<u8> {
    let data: Vec<u8> = samples
        .iter()
        .flat_map(|s| s.to_le_bytes().into_iter().take(3))
        .collect();
    let len = u32::try_from(data.len()).unwrap();
    let mut f = b"RIFF".to_vec();
    f.extend((36 + len).to_le_bytes());
    f.extend(b"WAVEfmt \x10\0\0\0\x01\0\x02\0");
    f.extend(48_000u32.to_le_bytes());
    f.extend(288_000u32.to_le_bytes());
    f.extend(b"\x06\0\x18\0data");
    f.extend(len.to_le_bytes());
    f.extend(data);
    f
}

/// Compare two "builds" that write the files `a` and `b` as their audio: whether the script
/// finds them alike, and what it says.
fn compare(name: &str, a: &[u8], b: &[u8]) -> (bool, String) {
    let dir = std::env::temp_dir().join(format!("compare-{name}-{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    let build = |side: &str, audio: &[u8]| {
        fs::write(dir.join(format!("{side}.sound")), audio).unwrap();
        let p = dir.join(side);
        fs::write(&p, "#!/bin/sh\ncp \"$0.sound\" \"$1\"\n").unwrap();
        fs::set_permissions(&p, fs::Permissions::from_mode(0o755)).unwrap();
        p
    };
    let out = Command::new("sh")
        .arg(script())
        .args([build("a", a), build("b", b), dir.join("out")])
        .args(["--", "@OUT@/x.wav"])
        .env("JOBS", "1")
        .output()
        .unwrap();
    fs::remove_dir_all(&dir).unwrap();
    let said = String::from_utf8_lossy(&out.stdout).into_owned();
    (out.status.success(), said)
}

// TRLC-LINKS: REQ-SIM-020
#[test]
fn equal_sound_is_alike_and_its_level_is_named() {
    let sound = wav(&[0, 1 << 22, 0, 0]);
    let (alike, said) = compare("sound", &sound, &sound);
    assert!(alike && said.contains("IDENTICAL"), "{said}");
    let level = "x.wav: 2 frames, peak 0.000000 0.500000";
    assert_eq!(said.matches(level).count(), 2, "{said}");
}

// TRLC-LINKS: REQ-SIM-020
#[test]
fn other_sound_is_a_difference() {
    let (alike, said) = compare("other", &wav(&[5, 5]), &wav(&[5, 6]));
    assert!(!alike && said.contains("DIFF x.wav"), "{said}");
}

// TRLC-LINKS: REQ-SIM-020
#[test]
fn audio_files_without_sound_compare_nothing() {
    for (name, samples) in [("empty", &[][..]), ("silent", &[0; 8][..])] {
        let quiet = wav(samples);
        let (alike, said) = compare(name, &quiet, &quiet);
        assert!(!alike && !said.contains("IDENTICAL"), "{name}: {said}");
        assert_eq!(said.matches("NO SOUND").count(), 2, "{name}: {said}");
    }
}
