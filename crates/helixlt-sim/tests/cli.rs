// ENGMODEL-OWNER-UNIT: FU-CLI
//! `helixlt-sim run` as a process, for what only the command line puts together: scripted USB
//! port events with `--usbip`, the account of injected faults at the end, `--pin-writes`, and
//! the options of a run resumed from a snapshot. The firmware is a few register writes.

use std::path::{Path, PathBuf};
use std::process::Command;

const ENTRY: u32 = 0x1000_0040;

/// `[address] = value` for each pair, then a loop: a Thumb program in SRAM, as an ELF.
fn elf(writes: &[(u32, u32)]) -> Vec<u8> {
    let mut code: Vec<u16> = Vec::new();
    for _ in writes {
        code.extend([0xCC03, 0x6001]); // ldmia r4!, {r0, r1}; str r1, [r0]
    }
    code.push(0xE7FE);
    if code.len().is_multiple_of(2) {
        code.push(0xBF00);
    }
    // adr r4, table (PC-relative to the word after the next)
    let words = u16::try_from(code.len().div_ceil(2)).unwrap();
    code.insert(0, 0xA400 | (words - 1));
    let mut seg = [0x1000_7000u32, ENTRY | 1, ENTRY | 1, ENTRY | 1]
        .iter()
        .flat_map(|w| w.to_le_bytes())
        .collect::<Vec<u8>>();
    seg.resize(0x40, 0);
    seg.extend(code.iter().flat_map(|h| h.to_le_bytes()));
    let table = writes.iter().flat_map(|w| [w.0, w.1]);
    seg.extend(table.flat_map(u32::to_le_bytes));
    let len = u32::try_from(seg.len()).unwrap();
    let mut f = b"\x7fELF\x01\x01\x01".to_vec();
    f.resize(16, 0);
    f.extend([2u16, 40].iter().flat_map(|h| h.to_le_bytes()));
    let head = [1, ENTRY | 1, 52, 0, 0x0500_0000];
    f.extend(head.iter().flat_map(|w| u32::to_le_bytes(*w)));
    f.extend(
        [52u16, 32, 1, 40, 0, 0]
            .iter()
            .flat_map(|h| h.to_le_bytes()),
    );
    let ph = [1, 84, 0x1000_0000, 0x1000_0000, len, len, 7, 4];
    f.extend(ph.iter().flat_map(|w| u32::to_le_bytes(*w)));
    f.extend(seg);
    f
}

/// USB0 as a device with its pull-up on: PHY power, 480 MHz from PLL0USB, device mode, run.
fn usb_device() -> Vec<(u32, u32)> {
    let cgu = 0x4005_0000;
    vec![
        (0x4004_3004, 0),                             // CREG0: PHY on
        (cgu + 0x018, 0),                             // crystal on
        (cgu + 0x024, lpc43xx::clocks::encode_m(20)), // PLL0USB_MDIV
        (cgu + 0x020, 6 << 24 | 0x1C),                // PLL0USB_CTRL: crystal, direct
        (cgu + 0x060, 7 << 24),                       // BASE_USB0_CLK
        (0x4000_61A8, 2),                             // USBMODE: device
        (0x4000_61A4, 1 << 3),                        // OTGSC: OT
        (0x4000_6140, 1),                             // USBCMD: run
    ]
}

/// A directory of its own, gone when the test passes.
struct Dir(PathBuf);

impl Dir {
    fn new(name: &str) -> Self {
        let top = format!("helixlt-sim-cli-{}-{name}", std::process::id());
        let d = std::env::temp_dir().join(top);
        std::fs::create_dir_all(&d).unwrap();
        Dir(d)
    }
    fn file(&self, name: &str, data: impl AsRef<[u8]>) -> PathBuf {
        let p = self.0.join(name);
        std::fs::write(&p, data).unwrap();
        p
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        if !std::thread::panicking() {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }
}

/// `run --host FW --no-dsp ARGS`: whether it succeeded, and its report.
fn run(fw: &Path, args: &str) -> (bool, String) {
    run_with_card(fw, 0x40_0000, args)
}

/// [`run`] with a card of so many sectors.
fn run_with_card(fw: &Path, sectors: u32, args: &str) -> (bool, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_helixlt-sim"))
        .args(["run", "--no-dsp", "--emmc-sectors", &sectors.to_string()])
        .arg("--host")
        .arg(fw)
        .args(args.split_whitespace())
        .output()
        .unwrap();
    let text = String::from_utf8_lossy(&out.stderr).into_owned();
    (out.status.success(), text)
}

/// The lines of the report that start with `head`, without it.
fn lines<'a>(report: &'a str, head: &str) -> Vec<&'a str> {
    let all = report.lines();
    all.filter_map(|l| l.strip_prefix(head)).collect()
}

/// The `event:` lines, without their times.
fn events(report: &str) -> Vec<&str> {
    let all = lines(report, "event: ").into_iter();
    all.filter_map(|l| Some(l.split_once(" s ")?.1)).collect()
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
/// `--usbip-end`: the run ends by the close of the recorded session, or by `--time` if that is
/// earlier; it is refused where there is no session.
#[test]
fn run_ends_after_the_session() {
    let d = Dir::new("usbip-end");
    let fw = d.file("spin.elf", elf(&[]));
    let mut log = b"open-helixlt-sim usbip input log 1\n".to_vec();
    for (ms, kind) in [(4u64, 1u8), (6, 3)] {
        log.extend((ms * 1_000_000_000).to_le_bytes());
        log.push(kind);
        log.extend(1u64.to_le_bytes());
        log.extend(0u32.to_le_bytes());
    }
    let log = d.file("session.ulog", &log);
    let end = |args: &str| {
        let replay = format!("--usbip-replay {} --usbip-end 3ms {args}", log.display());
        let (ok, report) = run(&fw, &replay);
        assert!(ok, "{report}");
        assert!(report.contains(" usbip-end=0.003s"), "{report}");
        let line = report.lines().find(|l| l.starts_with("stopped at "));
        line.expect("a last line").to_string()
    };
    assert_eq!(end("--forever"), "stopped at 0.009000 s simulated");
    assert_eq!(end("--time 20ms"), "stopped at 0.009000 s simulated");
    assert_eq!(end("--time 8ms"), "stopped at 0.008000 s simulated");
    assert_eq!(end("--time 5ms"), "stopped at 0.005000 s simulated");
    let (ok, report) = run(&fw, "--time 5ms --usbip-end 3ms");
    assert!(!ok && report.contains("--usbip-end needs"), "{report}");
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-042, REQ-SIM-062
/// The port lines of a script reach the port of `--usbip`, and a device that is attached sees
/// them; the same lines without a device say that they did not fire.
#[test]
fn port_events_with_usbip() {
    let d = Dir::new("usbip");
    let script = "20ms usb bus-reset in 1ms\n40ms usb speed full\n60ms usb unplug\n\
                  61ms usb bus-reset\n62ms usb plug\n63ms usb unplug in 1s\n";
    // the host that the script runs itself has its cable out at first
    let own = d.file("own.txt", format!("1ms usb plug\n{script}"));
    let script = d.file("script.txt", script);
    let args = format!(
        "--time 70ms --usbip 127.0.0.1:0 --inputs {}",
        script.display()
    );
    let device = d.file("usb.elf", elf(&usb_device()));
    let (ok, out) = run(&device, &args);
    assert!(ok, "{out}");
    assert_eq!(
        events(&out),
        [
            "injected: USB port BusReset",
            "injected: USB port HighSpeed(false)",
            "injected: USB port Unplug",
            "did not fire: USB port BusReset",
            "injected: USB port Plug",
        ],
        "{out}"
    );
    assert_eq!(
        lines(&out, "injections: "),
        ["asked=6 fired=4 partly=0 not-fired=2"]
    );
    assert_eq!(
        lines(&out, "injection: did not fire: "),
        ["USB port BusReset", "USB port Unplug, due at 1.063000000 s"]
    );

    let (ok, scripted) = run(&device, &format!("--time 70ms --inputs {}", own.display()));
    assert!(ok, "{scripted}");
    let seen = events(&scripted);
    assert_eq!(seen[0], "injected: USB port Plug", "{scripted}");
    assert_eq!(seen[1..], events(&out), "{scripted}");

    let none = d.file("none.elf", elf(&[]));
    let (ok, out) = run(&none, &args);
    assert!(ok, "{out}");
    let why = "no device at the port";
    assert_eq!(events(&out)[0], "did not fire: USB port BusReset", "{why}");
    assert_eq!(
        lines(&out, "injections: "),
        ["asked=6 fired=2 partly=0 not-fired=4"],
        "{out}"
    );
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-042
/// Injections that the run ends before, that nothing meets, or that find no running core have
/// a line and are counted; a run without any says nothing.
#[test]
fn faults_that_did_not_fire_are_named() {
    let d = Dir::new("faults");
    let fw = d.file("fw.elf", elf(&[]));
    let script = "1ms emmc fault write-crc 7\n2ms emmc busy on\n3ms core m0 hang\n9s reset pin\n";
    let script = d.file("script.txt", script);
    let args = "--time 5ms --emmc-cut-after-writes 3 --emmc-read-error 5:stuck --inputs";
    let (ok, out) = run(&fw, &format!("{args} {}", script.display()));
    assert!(ok, "{out}");
    assert_eq!(
        lines(&out, "injection: did not fire: "),
        [
            "card CutAfterWrites(3)",
            "card fault write-crc at lba=0x7",
            "host Core(false, Hang)",
            "unreadable sectors 0x5+1",
            "host Reset(Pin), inputs line 4 at 9.000000000 s not reached",
        ],
        "{out}"
    );
    assert_eq!(
        lines(&out, "injections: "),
        ["asked=6 fired=1 partly=0 not-fired=5"]
    );
    let (ok, out) = run(&fw, "--time 5ms");
    assert!(ok && !out.contains("injection"), "{out}");
}

// TRLC-LINKS: REQ-SIM-020, REQ-SIM-021, REQ-SIM-117
/// The state at a start is the same in two runs, whatever the first one hashed first.
#[cfg(feature = "snapshot")]
#[test]
fn equal_runs_have_equal_states() {
    let d = Dir::new("state");
    let fw = d.file("fw.elf", elf(&[]));
    let state = |name: &str| {
        let dir = d.0.join(name);
        let args = format!(
            "--time 1ms --start-state --start-state-out {}",
            dir.display()
        );
        let (ok, out) = run(&fw, &args);
        assert!(ok, "{out}");
        let l: Vec<_> = lines(&out, "start-state: ")
            .iter()
            .map(|l| l.to_string())
            .collect();
        assert!(l.len() == 1 && l[0].starts_with("start=1 at="), "{out}");
        (l, std::fs::read(dir.join("start-1.state")).unwrap())
    };
    assert!(state("a") == state("b"));
    let same = |b: &str| {
        let mut c = Command::new(env!("CARGO_BIN_EXE_helixlt-sim"));
        let c = c.arg("compare").arg(d.0.join("a")).arg(d.0.join(b));
        c.output().unwrap().status.success()
    };
    assert!(same("b"));
    d.file("b/start-1.state", "other");
    assert!(!same("b"));
}

// TRLC-LINKS: REQ-SIM-042
/// The trace of the card has what the simulator reads of it before the start and at the end; a
/// trace that cannot be written fails the run.
#[test]
fn the_trace_of_the_card_has_the_simulators_own_reads() {
    let d = Dir::new("trace");
    let fw = d.file("fw.elf", elf(&[]));
    let (p, img) = (d.0.join("t"), d.file("card.img", vec![0; 1 << 20]));
    let lba = board::storage::partition(3).unwrap().0;
    let args = format!(
        "--time 1ms --emmc {} --emmc-out-delta {} --emmc-trace {}",
        img.display(),
        d.0.join("out").display(),
        p.display()
    );
    let (ok, out) = run_with_card(&fw, lba + 0x100, &args);
    assert!(ok, "{out}");
    let text = std::fs::read_to_string(&p).unwrap();
    let l: Vec<_> = text.lines().collect();
    assert_eq!(l[0], "emmc-trace 2 kinds=host,loader,sim");
    assert_eq!(l[1], "0 SIM 0x0 2048 ok - what=card-hash");
    // the header of record 3, for the flash of the panel
    assert_eq!(l[2], format!("0 SIM {lba:#x} 1 ok - what=setup"));
    let n = l.len();
    let end = format!("end commands={}", n - 2);
    assert!(l[n - 2].ends_with(" ok - what=card-out"), "{l:?}");
    assert_eq!(l[n - 1], end);
    // the card did not change, and the log has the hash of the trace
    let cards = lines(&out, "emmc-card: ");
    let (s, e) = (
        cards[0].strip_prefix("start "),
        cards[1].strip_prefix("end "),
    );
    assert!(s.is_some() && s == e && cards.len() == 2, "{cards:?}");
    assert!(s.unwrap().contains(" unreadable=none ext-csd-sha256="));
    let named = format!("{} commands={} sha256=", p.display(), n - 2);
    let trace = lines(&out, "emmc-trace: ");
    assert!(trace.len() == 1 && trace[0].starts_with(&named), "{out}");
    let (ok, _) = run_with_card(&fw, lba + 0x100, "--time 1ms --emmc-trace /dev/full");
    assert!(!ok);
}

// TRLC-LINKS: REQ-SIM-041, REQ-SIM-110
/// `--pin-writes` with the list of `--driven-pins`, and the panel's lines in the access log.
#[test]
fn pin_writes_and_panel_lines() {
    let d = Dir::new("pins");
    let list = "host | PF_9 | select | manual, test\nhost | P8_0 | sense | never, test\n\
                host | PF_1 | panel reset | manual, test\nhost | P9_3 | output 2 | guess\n";
    let list = d.file("pins.txt", list);
    let log = d.0.join("access.txt");
    let sfs = |n: &str| {
        0x4008_6000 + u32::from(lpc43xx::pins::def(lpc43xx::pins::pin(n).unwrap()).scu_off)
    };
    let clean = [
        (sfs("PF_9"), 4),
        (sfs("P8_0"), 0x40),
        (sfs("PF_1"), 4),
        (0x400F_601C, 1 << 23 | 1 << 16), // GPIO7 DIR
    ];
    let args = format!(
        "--time 2ms --pin-writes --driven-pins {} --access-log {}",
        list.display(),
        log.display()
    );
    let (ok, out) = run(&d.file("clean.elf", elf(&clean)), &args);
    assert!(ok, "{out}");
    assert_eq!(events(&out), Vec::<&str>::new());
    assert_eq!(
        lines(&out, "pin writes: "),
        ["unknown=0 spifi=0 gpio0-11=0"]
    );
    let text = std::fs::read_to_string(&log).unwrap();
    assert_eq!(
        text.matches(" panel-reset m4 pc=0x1000").count(),
        2,
        "{text}"
    );

    let bad = [
        (sfs("P9_3"), 0),
        (sfs("P3_3"), 0),
        (sfs("P1_4"), 0),
        (sfs("P2_7"), 0),
    ];
    let (_, out) = run(&d.file("bad.elf", elf(&bad)), &args);
    let kinds: Vec<_> = events(&out)
        .iter()
        .map(|e| e.split(" m4").next().unwrap())
        .collect();
    assert_eq!(
        kinds,
        [
            "pin write: kind=unknown pin=P9_3",
            "pin write: kind=spifi pin=P3_3",
            "pin write: kind=gpio0-11 pin=P1_4",
            "pin write: kind=unknown pin=P2_7",
        ],
        "{out}"
    );
    assert_eq!(
        lines(&out, "pin writes: "),
        ["unknown=2 spifi=1 gpio0-11=1"]
    );
    let (ok, _) = run(&d.file("fw.elf", elf(&[])), "--time 1ms --pin-writes");
    assert!(!ok, "it needs the list");
}

// TRLC-LINKS: REQ-SIM-020, REQ-SIM-030
/// A snapshot goes on only with the options it was made with; what only records may differ.
#[cfg(feature = "snapshot")]
#[test]
fn a_snapshot_goes_on_with_its_own_options() {
    let d = Dir::new("snapshot");
    let fw = d.file("fw.elf", elf(&[]));
    let snap = d.0.join("s.snap");
    let made = "--chip-restarts 3 --unclocked stall --sdram-size 1M:wrap --emmc-addressing byte";
    let (ok, out) = run(
        &fw,
        &format!("--time 2ms {made} --save-snapshot {}", snap.display()),
    );
    assert!(ok, "{out}");
    let go_on = |opts: &str| {
        run(
            &fw,
            &format!("--time 3ms --load-snapshot {} {opts}", snap.display()),
        )
    };
    let (ok, out) = go_on(&format!(
        "{made} --access-log {}",
        d.0.join("log").display()
    ));
    assert!(ok, "{out}");
    for other in [
        String::new(),
        made.replace("restarts 3", "restarts 4"),
        made.replace("stall", "fault"),
        made.replace("1M", "2M"),
        made.replace(":wrap", ""),
        made.replace("byte", "sector"),
        format!("{made} --lockup continue"),
        format!("{made} --loader first=1"),
        format!("{made} --ram-at-power-on random:1"),
        format!("{made} --boot-overwrites 0x10080000+4=zero"),
        format!("{made} --reset-loses local-sram"),
        format!("{made} --reset-rules sdram=kept"),
    ] {
        let (ok, out) = go_on(&other);
        assert!(
            !ok && out.contains("made with other options"),
            "{other}: {out}"
        );
    }
}

/// A card of 12 MiB with host copies 0 and 1, which differ in one word they write.
fn card() -> Vec<u8> {
    use board::image::{build_host_image, Segment};
    use board::storage::{place_record, SECTOR};
    let mut card = vec![0u8; 0x6000 * SECTOR];
    for n in 0..2u32 {
        let data = elf(&[(0x1000_6000, n)]).split_off(84);
        let segment = Segment {
            addr: 0x1000_0000,
            data,
        };
        let image = build_host_image(&[segment], ENTRY | 1, 0);
        let r = board::package::Record {
            index: n,
            version: 1,
            kind: 0,
            crc: crc32fast::hash(&image),
            image,
        };
        let mut write = |at: u64, d: &[u8]| {
            let at = usize::try_from(at).unwrap();
            card[at..at + d.len()].copy_from_slice(d);
        };
        place_record(&mut write, &r).unwrap();
    }
    card
}

/// `run --emmc IMG --no-dsp ARGS` for 3 ms: its report.
fn run_card(img: &Path, args: &str) -> String {
    let out = Command::new(env!("CARGO_BIN_EXE_helixlt-sim"))
        .args(["run", "--no-dsp", "--time", "3ms", "--emmc"])
        .arg(img)
        .args(args.split_whitespace())
        .output()
        .unwrap();
    let text = String::from_utf8_lossy(&out.stderr).into_owned();
    assert!(out.status.success(), "{text}");
    text
}

// TRLC-LINKS: REQ-SIM-113
/// A run has one `host-image:` line, and the loader model gives the same one for the same card as
/// a start without it. It names the image of the first start, whatever starts later, and has no hash if
/// nothing started.
#[test]
fn one_line_names_the_image_of_the_first_start() {
    let d = Dir::new("image");
    let img = d.file("card.img", card());
    let given = d.file("given.elf", elf(&[(0x1000_6000, 7)]));
    let resets = d.file("resets.txt", "2ms reset pin\n");
    let line = |args: &str| {
        let out = run_card(&img, args);
        let l = lines(&out, "host-image: ");
        assert_eq!(l.len(), 1, "{args}: {out}");
        l[0].to_string()
    };
    let plain = line("");
    let sha = plain.strip_prefix("record 0 sha256=").unwrap();
    assert!(sha.len() == 64 && sha.bytes().all(|b| b.is_ascii_hexdigit()));
    for args in ["--loader first=0", "--boot-overwrites 0x10080000+16=zero"] {
        assert_eq!(line(args), plain, "{args}");
    }
    let other = line("--loader first=1");
    let sha_1 = other.strip_prefix("record 1 sha256=").unwrap();
    assert!(sha_1.len() == 64 && sha_1 != sha);
    assert_eq!(line("--loader first=0 --emmc-read-error 0:stuck"), other);
    let none = "none, the loader started no image";
    assert_eq!(
        line("--loader unreadable=stop --emmc-read-error 0:stuck"),
        none
    );

    let host = format!("--host {}", given.display());
    let given = line(&host);
    assert!(given.starts_with("given sha256="), "{given}");
    let restart = format!(
        "{host} --loader first=0 --chip-restarts 2 --inputs {}",
        resets.display()
    );
    assert_eq!(line(&restart), given);
    let out = run_card(&img, &restart);
    assert!(
        events(&out)
            .iter()
            .any(|e| e.starts_with("start 2: copy 0")),
        "{out}"
    );
}

// TRLC-LINKS: REQ-SIM-018, REQ-SIM-030, REQ-SIM-118
/// The loader does not start a copy that it cannot read, with `--loader` and without, and an
/// unreadable sector elsewhere changes nothing.
#[test]
fn the_loader_sees_unreadable_sectors() {
    let d = Dir::new("unreadable");
    let img = d.file("card.img", card());
    let run = |args: &str| run_card(&img, args);
    let refused = "loader: copy 0 refused: its header: sector 0x0 cannot be read: bad CRC";
    for (args, started) in [
        ("--emmc-read-error 0:stuck:crc", 1),
        ("--emmc-read-error 0:stuck:crc --loader first=0", 1),
        ("--emmc-read-error 0:stuck:crc --loader unreadable=stop", 0),
    ] {
        let out = run(args);
        let ev = events(&out);
        assert_eq!(ev[0], refused, "{out}");
        let start = ev.iter().filter(|e| e.starts_with("start 1: copy 1 "));
        assert_eq!(start.count(), started, "{out}");
        assert_eq!(
            ev.contains(&"loader: gives up, as a copy cannot be read"),
            started == 0
        );
        assert_eq!(
            lines(&out, "injections: "),
            ["asked=1 fired=1 partly=0 not-fired=0"]
        );
    }
    let out = run("--emmc-read-error 0x5000:stuck:crc");
    assert!(events(&out).is_empty(), "{out}");
    assert_eq!(
        lines(&out, "host-image: ")[0].split(' ').next(),
        Some("record")
    );
}

// TRLC-LINKS: REQ-SIM-009, REQ-SIM-080, REQ-SIM-117
/// A report of misuse is an event when it happens, once per start and text; the closing line counts
/// them and comes once on every way out.
#[test]
fn misuse_is_reported_when_it_happens_and_counted_at_the_end() {
    const RESERVED: u32 = 0x4008_0010; // WWDT (UM10503 Table 901)
    let d = Dir::new("misuse");
    let twice = [(RESERVED, 0), (RESERVED, 1), (RESERVED + 0xC, 0)];
    let bad = d.file("bad.elf", elf(&twice));
    let good = d.file("good.elf", elf(&[]));
    let script = d.file("in.txt", "1ms reset pin\n");
    let again = format!("--time 3ms --chip-restarts 1 --inputs {}", script.display());
    let misuse = |out: &str| {
        events(out)
            .iter()
            .filter(|e| e.starts_with("misuse: "))
            .count()
    };
    for (fw, args, want, ok) in [
        (&good, "--time 2ms", 0, true),
        (&bad, "--time 2ms", 2, true),
        (&bad, again.as_str(), 4, true),
        (&bad, "--time 2ms --midi-out /no/such/dir/x", 2, false),
        (&bad, "--time 2ms --inputs /no/such/file", 0, false),
    ] {
        let (done, out) = run(fw, args);
        assert_eq!((done, misuse(&out)), (ok, want), "{args}: {out}");
        assert_eq!(
            lines(&out, "misuse reports: "),
            [want.to_string()],
            "{args}"
        );
    }
    let (_, out) = run(&bad, "--time 2ms");
    let first = "misuse: WWDT: write to reserved/read-only offset 0x10";
    assert!(events(&out).contains(&first), "{out}");
}
