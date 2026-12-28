// ENGMODEL-OWNER-UNIT: FU-CLI
//! `run --emmc-read-error SPEC` (REQ-SIM-018): eMMC sectors that return an uncorrectable read
//! error, as a card may do after a write torn by a power cut.
//!
//! SPEC is `LBA[+COUNT]:heal|stuck[:timeout|timeout-tran|crc]`. The `run-config:` line names every range in
//! its canonical form (`0xLBA+COUNT:heal:timeout`), or the count and the hash of a long list, so a run with injected errors cannot pass
//! for a plain one, and the end of the run prints one `emmc-read-error:` line per range or
//! sector that was used. Without the option nothing is printed and nothing changes.

use board::helix::HelixBoard;
use devices::emmc::{ReadError, ReadErrorKind, ReadErrorSector};
use sha2::{Digest, Sha256};

type Host = board::host::HostChip<board::core::Armv7mCore>;

/// Sectors one option may name (a limit against typing errors: each sector is tracked).
const MAX_SECTORS: u64 = 1 << 20;

/// Ranges that the `run-config:` line lists; of more it has the count and a hash.
const LISTED: usize = board::host::RANGES_NAMED;

/// One `--emmc-read-error` value: a range, or those of a file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Given(pub(crate) Vec<ReadError>);

// TRLC-LINKS: REQ-SIM-018, REQ-SIM-030
/// SPEC, or `@FILE` with a SPEC in each line (`#` starts a comment).
pub(crate) fn parse_given(s: &str) -> Result<Given, String> {
    let Some(f) = s.strip_prefix('@') else {
        return parse(s).map(|e| Given(vec![e]));
    };
    let text = std::fs::read_to_string(f).map_err(|e| format!("{f}: {e}"))?;
    let mut set = Vec::new();
    for (n, l) in text.lines().enumerate() {
        let l = l.split('#').next().unwrap_or("").trim();
        if !l.is_empty() {
            set.push(parse(l).map_err(|e| format!("{f}, line {}: {e}", n + 1))?);
        }
    }
    if set.is_empty() {
        return Err(format!("{f}: names no sector"));
    }
    let sectors = set.iter().map(|e| e.count).sum::<u64>();
    if sectors > MAX_SECTORS {
        return Err(format!("{f}: more than {MAX_SECTORS} sectors"));
    }
    Ok(Given(set))
}

// TRLC-LINKS: REQ-SIM-018
/// The ranges of all values, in their order.
pub(crate) fn all(given: &[Given]) -> Vec<ReadError> {
    given.iter().flat_map(|g| g.0.iter().copied()).collect()
}

// TRLC-LINKS: REQ-SIM-018, REQ-SIM-030
/// One range.
pub(crate) fn parse(s: &str) -> Result<ReadError, String> {
    let bad = || format!("{s}: LBA[+COUNT]:heal|stuck[:timeout|timeout-tran|crc]");
    let mut it = s.split(':');
    let range = it.next().ok_or_else(bad)?;
    let (first, count) = range.split_once('+').unwrap_or((range, "1"));
    let first = crate::parse_u64(first).map_err(|_| bad())?;
    let count = crate::parse_u64(count).map_err(|_| bad())?;
    let heal = match it.next() {
        Some("heal") => true,
        Some("stuck") => false,
        _ => return Err(bad()),
    };
    let kind = kind(it.next().unwrap_or("timeout")).ok_or_else(bad)?;
    if it.next().is_some() || count == 0 {
        return Err(bad());
    }
    if count > MAX_SECTORS {
        return Err(format!("{s}: more than {MAX_SECTORS} sectors"));
    }
    Ok(ReadError {
        first,
        count,
        heal,
        kind,
    })
}

/// The names of the kinds.
const KINDS: [(&str, ReadErrorKind); 3] = [
    ("timeout", ReadErrorKind::Timeout),
    ("timeout-tran", ReadErrorKind::TimeoutTran),
    ("crc", ReadErrorKind::Crc),
];

// TRLC-LINKS: REQ-SIM-018
fn kind(name: &str) -> Option<ReadErrorKind> {
    KINDS.iter().find(|(n, _)| *n == name).map(|(_, k)| *k)
}

// TRLC-LINKS: REQ-SIM-018
fn mode(heal: bool, kind: ReadErrorKind) -> String {
    let heal = if heal { "heal" } else { "stuck" };
    let name = KINDS.iter().find(|(_, k)| *k == kind).map(|(n, _)| *n);
    format!("{heal}:{}", name.unwrap_or("unknown"))
}

// TRLC-LINKS: REQ-SIM-018, REQ-SIM-030
/// The field of the `run-config:` line, with its leading space; empty without the option.
pub(crate) fn config_field(set: &[ReadError]) -> String {
    if set.is_empty() {
        return String::new();
    }
    let v: Vec<String> = set
        .iter()
        .map(|e| format!("{:#x}+{}:{}", e.first, e.count, mode(e.heal, e.kind)))
        .collect();
    let list = v.join(",");
    if v.len() > LISTED {
        let sha = crate::emmc_cut::hex(&Sha256::digest(&list));
        return format!(" emmc-read-error={}:sha256={sha}", v.len());
    }
    format!(" emmc-read-error={list}")
}

// TRLC-LINKS: REQ-SIM-018, REQ-SIM-020
/// Set the errors in the card. A run resumed from a snapshot goes on with the snapshot's
/// (sectors healed since stay healed), which must be the ones the command line names: the
/// `run-config:` line has to be true for the whole run.
pub(crate) fn apply(set: &[ReadError], resumed: bool, hb: &mut HelixBoard) -> Result<(), String> {
    let emmc = hb
        .board
        .get_mut::<Host>(hb.ids.host)
        .and_then(|h| h.emmc.as_mut());
    let Some(e) = emmc else {
        return match set {
            [] => Ok(()),
            _ => Err("--emmc-read-error: no eMMC".into()),
        };
    };
    if resumed {
        if e.read_errors() != set {
            return Err(format!(
                "--emmc-read-error: the snapshot has{}, the command line{}",
                or_none(e.read_errors()),
                or_none(set)
            ));
        }
        return Ok(());
    }
    if set.is_empty() {
        return Ok(());
    }
    e.set_read_errors(set)
        .map_err(|m| format!("--emmc-read-error: {m}"))
}

// TRLC-LINKS: REQ-SIM-018
fn or_none(set: &[ReadError]) -> String {
    match set {
        [] => " none".into(),
        _ => config_field(set),
    }
}

// TRLC-LINKS: REQ-SIM-018, REQ-SIM-030
/// The report at the end of the run: a summary, then a line per sector read or written.
pub(crate) fn report_lines(h: &Host) -> Vec<String> {
    let Some(e) = h.emmc.as_ref().filter(|e| !e.read_errors().is_empty()) else {
        return Vec::new();
    };
    let all: Vec<_> = e.read_error_sectors().collect();
    let mut v = vec![format!(
        "emmc-read-errors: sectors={} failed-reads={} unreadable-at-end={}",
        all.len(),
        all.iter().map(|(_, s)| s.failed).sum::<u64>(),
        all.iter().filter(|(_, s)| s.healed_at.is_none()).count()
    )];
    v.extend(
        all.iter()
            .filter(|(_, s)| s.failed > 0 || s.writes > 0)
            .map(|(n, s)| sector_line(*n, s)),
    );
    v
}

// TRLC-LINKS: REQ-SIM-018
fn sector_line(n: u64, s: &ReadErrorSector) -> String {
    let t = |on: bool, at: u64| {
        if on {
            format!("{:.6}", at as f64 / sim_core::PS_PER_S as f64)
        } else {
            "-".into()
        }
    };
    format!(
        "emmc-read-error: lba={n:#x} {} failed-reads={} first={} last={} writes={} healed={}",
        mode(s.heal, s.kind),
        s.failed,
        t(s.failed > 0, s.first_at),
        t(s.failed > 0, s.last_at),
        s.writes,
        t(s.healed_at.is_some(), s.healed_at.unwrap_or(0)),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-030
    #[test]
    fn specs_parse_and_are_named_in_full() {
        let set = [
            parse("0x40:heal").unwrap(),
            parse("100+3:stuck:crc").unwrap(),
        ];
        assert_eq!(
            config_field(&set),
            " emmc-read-error=0x40+1:heal:timeout,0x64+3:stuck:crc"
        );
        assert_eq!(config_field(&[]), "");
        // the canonical form reads back
        assert_eq!(parse("0x64+3:stuck:crc"), Ok(set[1]));
        let tran = parse("7:stuck:timeout-tran").unwrap();
        assert_eq!(
            config_field(&[tran]),
            " emmc-read-error=0x7+1:stuck:timeout-tran"
        );
        for bad in [
            "",
            "5",
            "5:maybe",
            "x:heal",
            "5+0:heal",
            "5:heal:late",
            "5:heal:crc:x",
            "5+x:heal",
            "0+0x100001:heal",
        ] {
            assert!(parse(bad).is_err(), "{bad}");
        }
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-030
    /// A file is the same as its lines given one by one; a long list has its hash in the line.
    #[test]
    fn specs_come_from_a_file() {
        let p = std::env::temp_dir().join(format!("helixlt-sectors-{}", std::process::id()));
        let read = |text: &str| {
            std::fs::write(&p, text).unwrap();
            parse_given(&format!("@{}", p.display()))
        };
        let got = read("# never read\n0x40:heal  # one\n\n100+3:stuck:crc\n").unwrap();
        let one = |s| parse_given(s).unwrap();
        assert_eq!(
            all(&[got]),
            all(&[one("0x40:heal"), one("100+3:stuck:crc")])
        );
        let many = |n: u64| {
            let text: String = (0..n).map(|i| format!("{}:heal\n", 2 * i)).collect();
            all(&[read(&text).unwrap()])
        };
        let (a, b) = (config_field(&many(5000)), config_field(&many(4999)));
        assert!(a.starts_with(" emmc-read-error=5000:sha256=") && a.len() < 100);
        assert_ne!(a.split_once("sha256"), b.split_once("sha256"));
        assert!(config_field(&many(16)).ends_with(",0x1e+1:heal:timeout"));
        for bad in ["", "# nothing\n", "1:heal\n2\n", "0+0xFFFFF:heal\n0+2:heal"] {
            assert!(read(bad).is_err(), "{bad}");
        }
        assert!(read("1:heal\n2").unwrap_err().contains("line 2"));
        std::fs::remove_file(&p).unwrap();
        assert!(parse_given(&format!("@{}", p.display())).is_err());
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-020
    #[test]
    fn errors_are_set_reported_and_checked_on_resume() {
        use sim_core::sd::SdCard;
        let source = board::assemble::EmmcSource::Empty;
        let fw = board::assemble::Firmware {
            emmc: source,
            host: None,
            panel_flash: None,
            parts: Default::default(),
            spifi_image: None,
        };
        let mut hb = board::assemble::build(fw, Default::default()).unwrap();
        let set = [parse("8+2:heal").unwrap()];
        apply(&[], false, &mut hb).unwrap();
        let id = hb.ids.host;
        assert!(report_lines(hb.board.get::<Host>(id).unwrap()).is_empty());
        apply(&set, false, &mut hb).unwrap();
        // a resumed run must name the same errors
        apply(&set, true, &mut hb).unwrap();
        assert!(apply(&[], true, &mut hb).is_err());
        let far = [parse("0xffffffffff:heal").unwrap()];
        assert!(apply(&far, false, &mut hb).is_err());
        let h = hb.board.get_mut::<Host>(id).unwrap();
        assert_eq!(
            report_lines(h),
            ["emmc-read-errors: sectors=2 failed-reads=0 unreadable-at-end=2"]
        );
        // a trim of sector 8 heals it (card brought to the transfer state first)
        let e = h.emmc.as_mut().unwrap();
        let rca = 1 << 16;
        let mut t = 0;
        e.command(t, 0, 0);
        for _ in 0..3 {
            t += sim_core::PS_PER_S;
            e.command(t, 1, 0x40FF_8080);
        }
        for (c, a) in [(2, 0), (3, rca), (7, rca), (35, 8), (36, 8), (38, 1)] {
            t += sim_core::PS_PER_S;
            e.command(t, c, a);
        }
        assert_eq!(
            report_lines(h),
            [
                "emmc-read-errors: sectors=2 failed-reads=0 unreadable-at-end=1",
                "emmc-read-error: lba=0x8 heal:timeout failed-reads=0 first=- last=- writes=1 \
                 healed=9.000000"
            ]
        );
        // a long list is one injection
        let long: Vec<_> = (0..17u32)
            .map(|i| parse(&format!("{}:heal", 2 * i)).unwrap())
            .collect();
        apply(&long, false, &mut hb).unwrap();
        let h = hb.board.get_mut::<Host>(id).unwrap();
        for (lba, struck) in [(1, 0), (32, 1)] {
            let read = h.emmc.as_mut().unwrap().read_sectors(t, lba, &mut [0; 512]);
            assert_eq!(read.is_err(), struck == 1);
            let o = h.outcomes();
            assert_eq!((o.len(), o[0].struck), (1, struck), "{o:?}");
            assert_eq!(o[0].what, "unreadable sectors, 17 ranges");
        }
    }
}
