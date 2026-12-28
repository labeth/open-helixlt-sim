// ENGMODEL-OWNER-UNIT: FU-CLI
//! eMMC write log and offline power-cut images (REQ-SIM-030).
//!
//! - `run --emmc-write-log FILE` records every data block that reaches the card, and every
//!   erase, in the format of [`board::host::wlog`]; at the end of the run it prints
//!   `emmc-write-log: FILE writes=N sha256=HEX`.
//! - `run --emmc IMG` prints `emmc-image: IMG sha256=HEX` at the start (`emmc_delta::input`),
//!   `--emmc-out FILE` prints `emmc-out: FILE sha256=HEX` after writing it: a chain of hashes
//!   binding a run to its input and output images.
//! - `emmc-cut --base IMG --log LOG --at N [--tear MODE] --out OUT` rebuilds the user area a
//!   power cut during block write N leaves, without running the update again: the base image
//!   with writes 1..N-1 (and the erases before write N) applied, write N according to the tear
//!   mode, later ones lost. `--tear old` equals `run --emmc-cut-after-writes N-1` from power-on.
//! - `emmc-cut ... --out-delta D` writes the cut image as an image delta (`emmc_delta`).
//! - `emmc-cut --base IMG --log LOG --plan FILE [--delta]` builds many cuts in one pass over
//!   the log (one `AT TEAR SEED|- OUT` per line); each output and provenance line is the one
//!   the single command gives.
//! - `emmc-cut --list LOG` lists the log compactly (runs of consecutive sectors merged).
//!
//! What a cut image does not model (real page size, paired-page corruption of earlier writes,
//! FTL metadata, reliable write): docs/open-questions.md, helixlt-sim (eMMC cut images).

use crate::emmc_delta::{Base, Head, Sector};
use crate::R;
use board::host::wlog;
use clap::Args;
use sha2::{Digest, Sha256};
use std::fs::File;
use std::io::{BufReader, Read, Seek, SeekFrom, Write};
use std::ops::Range;
use std::os::unix::fs::FileExt;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::mpsc::{channel, sync_channel, Receiver, SyncSender};
use std::sync::Mutex;

type Host = board::host::HostChip<board::core::Armv7mCore>;

/// Bytes of one user-area sector.
const SECTOR: u64 = 512;

// TRLC-LINKS: REQ-SIM-030
/// Lower-case hex of bytes.
pub(crate) fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

// TRLC-LINKS: REQ-SIM-030
/// SHA-256 of a whole file.
pub(crate) fn sha256_file(p: &Path) -> Result<[u8; 32], String> {
    let mut f = File::open(p).map_err(|e| format!("{}: {e}", p.display()))?;
    let mut h = Sha256::new();
    let mut buf = vec![0u8; 1 << 20];
    loop {
        let n = f
            .read(&mut buf)
            .map_err(|e| format!("{}: {e}", p.display()))?;
        if n == 0 {
            break;
        }
        h.update(&buf[..n]);
    }
    Ok(h.finalize().into())
}

// TRLC-LINKS: REQ-SIM-030
/// `emmc-out: FILE sha256=HEX` after `--emmc-out` wrote FILE.
pub(crate) fn out_line(p: &Path) {
    match sha256_file(p) {
        Ok(h) => eprintln!("emmc-out: {} sha256={}", p.display(), hex(&h)),
        Err(e) => eprintln!("emmc-out: {e}"),
    }
}

// TRLC-LINKS: REQ-SIM-030
/// `--emmc-write-log FILE`: open the log in the host's eMMC glue (after a snapshot load, so
/// the log covers the run from here on).
pub(crate) fn start_write_log(
    log: Option<&Path>,
    hb: &mut board::helix::HelixBoard,
    base: Option<[u8; 32]>,
) -> Result<(), String> {
    let Some(p) = log else { return Ok(()) };
    let commit = env!("HELIXLT_SIM_COMMIT");
    let l = board::host::EmmcWriteLog::create(p, base.unwrap_or([0; 32]), commit)
        .map_err(|e| format!("{}: {e}", p.display()))?;
    let h = hb
        .board
        .get_mut::<Host>(hb.ids.host)
        .ok_or("--emmc-write-log: no host model")?;
    if h.emmc.is_none() {
        return Err("--emmc-write-log: no eMMC".into());
    }
    h.emmc_faults.write_log = Some(std::sync::Arc::new(Mutex::new(l)));
    h.emmc_faults.write_log_entries = 0;
    Ok(())
}

// TRLC-LINKS: REQ-SIM-030
/// End of the run: flush the write log and print `emmc-write-log: FILE writes=N sha256=HEX`
/// (N = block writes logged, erases not counted).
pub(crate) fn finish_write_log(
    log: Option<&Path>,
    hb: &mut board::helix::HelixBoard,
) -> Result<(), String> {
    let Some(p) = log else { return Ok(()) };
    let Some(l) = hb
        .board
        .get_mut::<Host>(hb.ids.host)
        .and_then(|h| h.emmc_faults.write_log.take())
    else {
        return Ok(());
    };
    l.lock()
        .map_err(|_| "--emmc-write-log: poisoned")?
        .finish()
        .map_err(|e| format!("{}: {e}", p.display()))?;
    let sc = scan_log(p, false, |_| Ok(()))?;
    eprintln!(
        "emmc-write-log: {} writes={} sha256={}",
        p.display(),
        sc.writes,
        hex(&sc.sha)
    );
    Ok(())
}

/// `emmc-cut` arguments.
#[derive(Args, Debug)]
pub(crate) struct CutArgs {
    /// List the entries of this write log (seq, time in ps, area, LBA; consecutive sectors
    /// written in a row merged) instead of building an image.
    #[arg(long, conflicts_with_all = ["base", "log", "at", "out", "plan"])]
    list: Option<PathBuf>,
    /// The base image: the one the logged run was given with --emmc.
    #[arg(long, required_unless_present = "list")]
    base: Option<PathBuf>,
    /// The write log of that run (--emmc-write-log).
    #[arg(long, required_unless_present = "list")]
    log: Option<PathBuf>,
    /// The block write during which the power fails (1-based; the seq of the log entry).
    #[arg(long, required_unless_present_any = ["list", "plan"])]
    at: Option<u64>,
    /// Build many cuts in one pass over the log: FILE has one `AT TEAR SEED|- OUT` per line
    /// (blank lines and `#` comments skipped); the provenance lines go to stdout in plan order.
    #[arg(long, conflicts_with_all = ["at", "out", "out_delta", "seed"])]
    plan: Option<PathBuf>,
    /// With --plan: write every cut as an image delta instead of a full image.
    #[arg(long, requires = "plan")]
    delta: bool,
    /// With --plan: hash and write this many cuts at once (default 1).
    #[arg(long, default_value_t = 1, requires = "plan")]
    jobs: usize,
    /// What write N leaves in its sector: old (lost), new (complete), erased (the erased
    /// value), partial@N (bytes 0..N new, N..512 old; N from 1 to 511), partial-old@N (bytes
    /// 0..N old, N..512 new), partial (partial@--partial-bytes), garbage (seeded random).
    #[arg(long, value_parser = Tear::parse, default_value = "old")]
    tear: Tear,
    /// Seed of the garbage bytes (required with --tear garbage).
    #[arg(long, value_parser = crate::parse_u64)]
    seed: Option<u64>,
    /// The split of a bare `--tear partial` (default 256: `partial` is `partial@256`).
    #[arg(long = "partial-bytes", default_value_t = 256)]
    partial_bytes: usize,
    /// Erased value for --tear erased (default: the card model's EXT_CSD ERASED_MEM_CONT).
    #[arg(long = "erased-byte", value_parser = crate::parse_u64)]
    erased_byte: Option<u64>,
    /// The image to write (a reflink copy of the base where the file system allows).
    #[arg(long, required_unless_present_any = ["list", "plan", "out_delta"])]
    out: Option<PathBuf>,
    /// Write the cut image as an image delta against --base instead (`emmc-materialise`
    /// writes the full image).
    #[arg(long = "out-delta", conflicts_with = "out")]
    out_delta: Option<PathBuf>,
    /// Take the base hash from the log header instead of hashing --base (tests only).
    #[arg(long = "trust-base-hash", hide = true)]
    trust_base_hash: bool,
}

impl CutArgs {
    // TRLC-LINKS: REQ-SIM-030
    /// `--base` and `--log`, which clap requires for every cut.
    fn inputs(&self) -> (&Path, &Path) {
        (self.base.as_deref().unwrap(), self.log.as_deref().unwrap())
    }
}

/// What a power cut leaves in the sector being written.
///
/// The order in which a card programs the bytes of one sector is not known (JEDEC eMMC
/// specifies none; docs/open-questions.md, eMMC cut images): a partial tear splits the
/// sector at byte N either way round, so that a split can land inside a small header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Tear {
    Old,
    New,
    Erased,
    /// `partial@N`: bytes 0..N new, N..512 old.
    Partial(u16),
    /// `partial-old@N`: bytes 0..N old, N..512 new.
    PartialOld(u16),
    /// A bare `partial`: `partial@K` with K from `--partial-bytes` ([`Tear::resolve`]).
    PartialBytes,
    Garbage,
}

impl Tear {
    /// The modes without a split, by name.
    const WORDS: [(&'static str, Tear); 5] = [
        ("old", Tear::Old),
        ("new", Tear::New),
        ("erased", Tear::Erased),
        ("partial", Tear::PartialBytes),
        ("garbage", Tear::Garbage),
    ];

    // TRLC-LINKS: REQ-SIM-030
    /// `old`, `new`, `erased`, `partial`, `partial@N`, `partial-old@N` (N 1..=511), `garbage`.
    pub(crate) fn parse(s: &str) -> Result<Tear, String> {
        let split = |n: &str| {
            n.parse::<u16>()
                .ok()
                .filter(|v| Tear::splits(*v))
                .ok_or_else(|| format!("{s}: the split is a byte offset from 1 to 511"))
        };
        if let Some(n) = s.strip_prefix("partial@") {
            return split(n).map(Tear::Partial);
        }
        if let Some(n) = s.strip_prefix("partial-old@") {
            return split(n).map(Tear::PartialOld);
        }
        let word = Tear::WORDS.iter().find(|(w, _)| *w == s);
        word.map(|(_, t)| *t).ok_or_else(|| {
            format!("{s}: old, new, erased, partial, partial@N, partial-old@N or garbage")
        })
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Whether a split at byte `n` tears the sector (both parts hold bytes).
    fn splits(n: u16) -> bool {
        (1..512).contains(&n)
    }

    // TRLC-LINKS: REQ-SIM-030
    /// A bare `partial` as `partial@K` (`--partial-bytes K`); the others unchanged.
    fn resolve(self, partial_bytes: usize) -> Result<Tear, String> {
        match self {
            Tear::PartialBytes => match u16::try_from(partial_bytes) {
                Ok(v) if Tear::splits(v) => Ok(Tear::Partial(v)),
                _ => Err(format!(
                    "--partial-bytes {partial_bytes}: from 1 to 511 (0 is --tear old, 512 \
                     --tear new)"
                )),
            },
            t => Ok(t),
        }
    }

    /// The name the provenance line records: a partial tear always with its split.
    // TRLC-LINKS: REQ-SIM-030
    fn name(self) -> String {
        match self {
            Tear::Old => "old".into(),
            Tear::New => "new".into(),
            Tear::Erased => "erased".into(),
            Tear::Partial(n) => format!("partial@{n}"),
            Tear::PartialOld(n) => format!("partial-old@{n}"),
            Tear::PartialBytes => "partial".into(),
            Tear::Garbage => "garbage".into(),
        }
    }
}

/// A write log header.
struct Header {
    base_sha: [u8; 32],
    commit: String,
}

/// One log entry.
struct Entry {
    seq: u64,
    at: u64,
    lba: u64,
    data: [u8; 512],
}

impl Header {
    // TRLC-LINKS: REQ-SIM-030
    /// The header in `h`, checked: magic, version and block size.
    fn decode(h: &[u8; wlog::HEADER as usize]) -> Result<Header, String> {
        if &h[0..8] != wlog::MAGIC {
            return Err("not an eMMC write log".into());
        }
        let ver = u32::from_le_bytes(h[8..12].try_into().unwrap());
        let bs = u32::from_le_bytes(h[12..16].try_into().unwrap());
        if ver != wlog::VERSION || bs != 512 {
            return Err(format!(
                "write log version {ver}, block size {bs} (expected {}, 512)",
                wlog::VERSION
            ));
        }
        Ok(Header {
            base_sha: h[16..48].try_into().unwrap(),
            commit: String::from_utf8_lossy(&h[48..88])
                .trim_end_matches('\0')
                .to_string(),
        })
    }
}

impl Entry {
    // TRLC-LINKS: REQ-SIM-030
    fn decode(e: &[u8; wlog::ENTRY as usize]) -> Entry {
        Entry {
            seq: u64::from_le_bytes(e[0..8].try_into().unwrap()),
            at: u64::from_le_bytes(e[8..16].try_into().unwrap()),
            lba: u64::from_le_bytes(e[16..24].try_into().unwrap()),
            data: e[24..536].try_into().unwrap(),
        }
    }
    // TRLC-LINKS: REQ-SIM-030
    fn area(&self) -> u64 {
        wlog::area(self.lba)
    }
    // TRLC-LINKS: REQ-SIM-030
    fn is_erase(&self) -> bool {
        self.area() == wlog::AREA_ERASE
    }
    /// An erase entry: (start byte, end byte, fill, area of the partition, WP units skipped).
    // TRLC-LINKS: REQ-SIM-030
    fn erase(&self) -> (u64, u64, u8, u64, bool) {
        let d = &self.data;
        (
            u64::from_le_bytes(d[0..8].try_into().unwrap()),
            u64::from_le_bytes(d[8..16].try_into().unwrap()),
            d[16],
            d[17] as u64,
            d[18] != 0,
        )
    }
}

/// What a scan of a whole write log found.
struct Scan {
    hdr: Header,
    sha: [u8; 32],
    /// Block writes (entries other than erases), and the seq of the last one.
    writes: u64,
    last: u64,
}

// TRLC-LINKS: REQ-SIM-030
/// Read a write log entry by entry, calling `f` on each; with `check`, the seq order is
/// checked (block writes 1, 2, 3 ... from power-on, erases repeating the seq of the write
/// before them).
fn scan_log(
    p: &Path,
    check: bool,
    mut f: impl FnMut(&Entry) -> Result<(), String>,
) -> Result<Scan, String> {
    let at = |m: String| format!("{}: {m}", p.display());
    let err = |e: std::io::Error| at(e.to_string());
    let mut r = BufReader::with_capacity(1 << 20, File::open(p).map_err(err)?);
    let mut sha = Sha256::new();
    let mut h = [0u8; wlog::HEADER as usize];
    r.read_exact(&mut h)
        .map_err(|_| at("not an eMMC write log".into()))?;
    sha.update(h);
    let hdr = Header::decode(&h).map_err(at)?;
    let len = std::fs::metadata(p).map_err(err)?.len();
    if !(len - wlog::HEADER).is_multiple_of(wlog::ENTRY) {
        return Err(at("truncated entry at the end".into()));
    }
    let (mut last, mut writes) = (0u64, 0u64);
    let mut e = [0u8; wlog::ENTRY as usize];
    for i in 0..(len - wlog::HEADER) / wlog::ENTRY {
        r.read_exact(&mut e).map_err(err)?;
        sha.update(e);
        let x = Entry::decode(&e);
        let write = u64::from(!x.is_erase());
        let want = last + write;
        if check && x.seq != want {
            return Err(at(format!(
                "entry {i} has seq {} where {want} belongs (a log must start at power-on, \
                 not from a snapshot)",
                x.seq
            )));
        }
        writes += write;
        last = x.seq;
        f(&x)?;
    }
    Ok(Scan {
        hdr,
        sha: sha.finalize().into(),
        writes,
        last,
    })
}

// TRLC-LINKS: REQ-SIM-030
/// Whether a block write goes to the user area (another area is only counted); `Err` if it
/// cannot be rebuilt on an image of `size` bytes.
fn landing(e: &Entry, size: u64) -> Result<bool, String> {
    match e.area() {
        0 => {}
        wlog::AREA_UNALIGNED => {
            return Err(format!(
                "write {} is not a whole aligned sector (byte-addressed card): not rebuildable",
                e.seq
            ))
        }
        _ => return Ok(false),
    }
    if e.lba * SECTOR + SECTOR > size {
        return Err(format!(
            "write {} to LBA {:#x} is beyond the base image ({size} bytes)",
            e.seq, e.lba
        ));
    }
    Ok(true)
}

// TRLC-LINKS: REQ-SIM-030
/// The bytes of an image of `size` bytes that an erase fills, and with what (`None`: another
/// area, only counted); `Err` if it cannot be rebuilt.
fn erased_bytes(e: &Entry, size: u64) -> Result<Option<(Range<u64>, u8)>, String> {
    let (start, end, fill, part, wp) = e.erase();
    if part != 0 {
        return Ok(None);
    }
    if wp {
        return Err(format!(
            "the erase after write {} left write-protected units: not rebuildable",
            e.seq
        ));
    }
    Ok(Some((start..end.min(size), fill)))
}

// TRLC-LINKS: REQ-SIM-030
/// `emmc-cut`.
pub(crate) fn emmc_cut(c: &CutArgs) -> R {
    if let Some(p) = &c.list {
        return list(p);
    }
    let lines = if let Some(p) = &c.plan {
        let text = std::fs::read_to_string(p).map_err(|e| format!("{}: {e}", p.display()))?;
        let items = parse_plan(&text).map_err(|e| format!("{}: {e}", p.display()))?;
        batch(c, items, c.delta)?
    } else if let Some(out) = &c.out_delta {
        let item = Item {
            at: c.at.unwrap(),
            tear: c.tear,
            seed: c.seed,
            out: out.clone(),
        };
        batch(c, vec![item], true)?
    } else {
        vec![cut(c)?]
    };
    for l in lines {
        println!("{l}");
    }
    Ok(ExitCode::SUCCESS)
}

/// Splitmix64 (Steele, Lea, Flood 2014): the garbage bytes of `--tear garbage`.
// TRLC-LINKS: REQ-SIM-030
fn splitmix(s: &mut u64) -> u64 {
    *s = s.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z = *s;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// How write N is torn: the mode ([`Tear::resolve`]d), the seed of `garbage` and the value of
/// an erased byte.
#[derive(Clone, Copy)]
struct Torn {
    tear: Tear,
    seed: Option<u64>,
    erased: u8,
}

impl Torn {
    // TRLC-LINKS: REQ-SIM-030
    /// What write N leaves in its sector (None: the old contents, nothing written).
    fn sector(self, mut old: [u8; 512], new: &[u8; 512]) -> Option<[u8; 512]> {
        Some(match self.tear {
            Tear::Old => return None,
            Tear::New => *new,
            Tear::Erased => [self.erased; 512],
            Tear::Partial(n) => {
                let n = usize::from(n);
                old[..n].copy_from_slice(&new[..n]);
                old
            }
            Tear::PartialBytes => unreachable!("a bare partial is resolved before the cut"),
            Tear::PartialOld(n) => {
                let n = usize::from(n);
                old[n..].copy_from_slice(&new[n..]);
                old
            }
            Tear::Garbage => garbage(self.seed.unwrap_or(0)),
        })
    }
}

// TRLC-LINKS: REQ-SIM-030
/// The sector of `--tear garbage` with this seed.
fn garbage(mut seed: u64) -> [u8; 512] {
    let mut g = [0u8; 512];
    for ch in g.chunks_mut(8) {
        ch.copy_from_slice(&splitmix(&mut seed).to_le_bytes());
    }
    g
}

/// The state of an image being rebuilt by `emmc-cut`.
struct Rebuild {
    torn: Torn,
    n: u64,
    f: File,
    size: u64,
    touched: Vec<Range<u64>>,
    erases: u64,
    other: u64,
    cut_lba: u64,
}

impl Rebuild {
    // TRLC-LINKS: REQ-SIM-030
    /// The copy of the base in `out`, before any entry; the power fails at write `n`.
    fn open(out: &Path, torn: Torn, n: u64) -> Result<Rebuild, String> {
        let f = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open(out)
            .map_err(|e| format!("{}: {e}", out.display()))?;
        let size = f.metadata().map_err(text)?.len();
        Ok(Rebuild {
            torn,
            n,
            f,
            size,
            touched: Vec::new(),
            erases: 0,
            other: 0,
            cut_lba: 0,
        })
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Apply one log entry, if it lands before the cut (or is the torn write N).
    fn apply(&mut self, e: &Entry) -> Result<(), String> {
        let ends = self.n + u64::from(!e.is_erase());
        if e.seq >= ends {
            return Ok(());
        }
        if e.is_erase() {
            return self.erase(e);
        }
        if e.seq == self.n {
            self.cut_lba = e.lba;
        }
        if !landing(e, self.size)? {
            self.other += 1;
            return Ok(());
        }
        if let Some(data) = self.content(e).map_err(text)? {
            self.f.write_all_at(&data, e.lba * SECTOR).map_err(text)?;
            self.touched.push(e.lba..e.lba + 1);
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-030
    fn erase(&mut self, e: &Entry) -> Result<(), String> {
        let Some((bytes, fill)) = erased_bytes(e, self.size)? else {
            self.other += 1;
            return Ok(());
        };
        if !bytes.is_empty() {
            self.touched
                .push(bytes.start / SECTOR..bytes.end.div_ceil(SECTOR));
            fill_range(&mut self.f, bytes, fill).map_err(text)?;
        }
        self.erases += 1;
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-030
    /// What a write to the user area stores: its data, or for write N what the tear leaves.
    fn content(&self, e: &Entry) -> std::io::Result<Option<[u8; 512]>> {
        if e.seq < self.n {
            return Ok(Some(e.data));
        }
        let old = sector_at(&self.f, self.size, e.lba)?;
        Ok(self.torn.sector(old, &e.data))
    }
}

// TRLC-LINKS: REQ-SIM-030
fn text(e: std::io::Error) -> String {
    e.to_string()
}

// TRLC-LINKS: REQ-SIM-030
/// Sector `lba` of an image file of `size` bytes; zeros where the file does not hold it whole.
fn sector_at(f: &File, size: u64, lba: u64) -> std::io::Result<[u8; 512]> {
    let mut x = [0u8; 512];
    let pos = lba * SECTOR;
    if pos + SECTOR <= size {
        f.read_exact_at(&mut x, pos)?;
    }
    Ok(x)
}

// TRLC-LINKS: REQ-SIM-030
/// The options every cut shares, checked; the erased value.
fn erased_value(c: &CutArgs) -> Result<u8, String> {
    match c.erased_byte {
        Some(0) => Ok(0u8),
        Some(0xFF) => Ok(0xFF),
        Some(v) => Err(format!("--erased-byte {v:#x}: 0x00 or 0xFF")),
        None => Ok(devices::emmc::EmmcConfig::new(0).erased_value),
    }
}

// TRLC-LINKS: REQ-SIM-030
/// The base's hash: checked against the log header (or taken from it with
/// --trust-base-hash).
fn base_hash(c: &CutArgs, base: &Path, hdr: &Header) -> Result<[u8; 32], String> {
    if c.trust_base_hash {
        return Ok(hdr.base_sha);
    }
    let h = sha256_file(base)?;
    if h != hdr.base_sha {
        return Err(format!(
            "{}: sha256 {} is not the base of the log ({})",
            base.display(),
            hex(&h),
            hex(&hdr.base_sha)
        ));
    }
    Ok(h)
}

// TRLC-LINKS: REQ-SIM-030
/// Check that a cut can be built from a log whose last block write is `last`.
fn check_cut((tear, seed): (Tear, Option<u64>), at: u64, last: u64) -> Result<(), String> {
    if tear == Tear::Garbage && seed.is_none() {
        return Err("--tear garbage needs --seed".into());
    }
    if at == 0 || at > last {
        return Err(format!("--at {at}: the log has block writes 1..={last}"));
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-030
/// The second pass over the log, which must not have changed since the first one (`sc`).
fn scan_again(
    log: &Path,
    sc: &Scan,
    f: impl FnMut(&Entry) -> Result<(), String>,
) -> Result<(), String> {
    let again = scan_log(log, true, f).map_err(|e| format!("{}: {e}", log.display()))?;
    if again.sha != sc.sha {
        return Err(format!("{}: changed while being read", log.display()));
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-030
/// Build the cut image `--out` at `--at`; the provenance line.
fn cut(c: &CutArgs) -> Result<String, String> {
    let ((base, log), out) = (c.inputs(), c.out.as_deref().unwrap());
    let n = c.at.unwrap();
    let torn = Torn {
        tear: c.tear.resolve(c.partial_bytes)?,
        seed: c.seed,
        erased: erased_value(c)?,
    };
    // first pass: check the whole log, its hash and its length
    let sc = scan_log(log, true, |_| Ok(()))?;
    check_cut((c.tear, c.seed), n, sc.last)?;
    let base_sha = base_hash(c, base, &sc.hdr)?;
    copy_base(base, out)?;
    let mut rb = Rebuild::open(out, torn, n)?;
    scan_again(log, &sc, |e| rb.apply(e))?;
    rb.f.sync_all().map_err(text)?;
    let (changed, delta) = delta(base, &rb.f, rb.touched)?;
    Ok(Prov {
        base: base_sha,
        log: sc.sha,
        at: n,
        lba: rb.cut_lba,
        tear: (torn.tear, c.seed),
        changed,
        delta,
        erases: rb.erases,
        other: rb.other,
        out: sha256_file(out)?,
    }
    .line())
}

/// The fields of an emmc-cut provenance line.
struct Prov {
    base: [u8; 32],
    log: [u8; 32],
    at: u64,
    lba: u64,
    tear: (Tear, Option<u64>),
    changed: u64,
    delta: [u8; 32],
    erases: u64,
    other: u64,
    out: [u8; 32],
}

impl Prov {
    // TRLC-LINKS: REQ-SIM-030
    /// `emmc-cut base=… log=… at=N lba=0x… tear=M seed=S|- changed-sectors=C delta-sha256=H
    /// erases=E other-area=O out=H`.
    fn line(&self) -> String {
        let seed = match self.tear {
            (Tear::Garbage, Some(s)) => s.to_string(),
            _ => "-".into(),
        };
        format!(
            "emmc-cut base={} log={} at={} lba={:#x} tear={} seed={seed} \
             changed-sectors={} delta-sha256={} erases={} other-area={} out={}",
            hex(&self.base),
            hex(&self.log),
            self.at,
            self.lba,
            self.tear.0.name(),
            self.changed,
            hex(&self.delta),
            self.erases,
            self.other,
            hex(&self.out)
        )
    }
}

/// One cut of a batch (`--plan` line, or `--out-delta`).
#[derive(Clone, Debug, PartialEq)]
struct Item {
    at: u64,
    tear: Tear,
    seed: Option<u64>,
    out: PathBuf,
}

// TRLC-LINKS: REQ-SIM-030
/// A `--plan` file: `AT TEAR SEED|- OUT` per line; blank lines and `#` comments skipped.
fn parse_plan(text: &str) -> Result<Vec<Item>, String> {
    let mut v = Vec::new();
    for (i, l) in text.lines().enumerate() {
        let l = l.split('#').next().unwrap_or("").trim();
        if l.is_empty() {
            continue;
        }
        let e = |m: &str| format!("line {}: {m} (want AT TEAR SEED|- OUT)", i + 1);
        let w: Vec<&str> = l.split_whitespace().collect();
        let [at, tear, seed, out] = w[..] else {
            return Err(e("not four fields"));
        };
        let at = crate::parse_u64(at).map_err(|_| e("bad AT"))?;
        let tear = Tear::parse(tear).map_err(|m| e(&m))?;
        let seed = match seed {
            "-" => None,
            s => Some(crate::parse_u64(s).map_err(|_| e("bad SEED"))?),
        };
        if tear == Tear::Garbage && seed.is_none() {
            return Err(e("tear garbage needs a seed"));
        }
        v.push(Item {
            at,
            tear,
            seed,
            out: out.into(),
        });
    }
    Ok(v)
}

/// The content of a sector of a cut image being built, where it is not the base's.
enum Cell {
    Data(Box<[u8; 512]>),
    Fill(u8),
}

impl Cell {
    // TRLC-LINKS: REQ-SIM-030
    fn bytes(&self) -> [u8; 512] {
        match self {
            Cell::Data(d) => **d,
            Cell::Fill(v) => [*v; 512],
        }
    }
}

/// The state of a batch after a prefix of the log: every sector written or erased so far,
/// whether it now differs from the base, and the counts the provenance line reports.
struct State<'a> {
    base: &'a Base,
    cells: std::collections::BTreeMap<u64, (Cell, bool)>,
    erases: u64,
    other: u64,
    /// Set once a write or erase that cannot be rebuilt has landed: every later cut fails.
    bad: Option<String>,
}

impl<'a> State<'a> {
    // TRLC-LINKS: REQ-SIM-030
    fn new(base: &'a Base) -> State<'a> {
        State {
            base,
            cells: std::collections::BTreeMap::new(),
            erases: 0,
            other: 0,
            bad: None,
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    fn base_sector(&self, lba: u64) -> std::io::Result<[u8; 512]> {
        sector_at(&self.base.file, self.base.len, lba)
    }

    // TRLC-LINKS: REQ-SIM-030
    fn sector(&self, lba: u64) -> std::io::Result<[u8; 512]> {
        match self.cells.get(&lba) {
            Some((c, _)) => Ok(c.bytes()),
            None => self.base_sector(lba),
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    fn set(&mut self, lba: u64, c: Cell) -> std::io::Result<()> {
        let differs = c.bytes() != self.base_sector(lba)?;
        self.cells.insert(lba, (c, differs));
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Apply an entry that lands (as [`Rebuild::apply`] does for one before the cut); one that
    /// cannot be rebuilt is kept in `bad`.
    fn apply(&mut self, e: &Entry) -> Result<(), String> {
        let applied = if e.is_erase() {
            erased_bytes(e, self.base.len).map(|x| self.erase(x))
        } else {
            landing(e, self.base.len).map(|user| self.write(e, user))
        };
        match applied {
            Ok(done) => done.map_err(text),
            Err(m) => {
                self.bad.get_or_insert(m);
                Ok(())
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Store a block write to the `user` area, or count one to another area.
    fn write(&mut self, e: &Entry, user: bool) -> std::io::Result<()> {
        if user {
            return self.set(e.lba, Cell::Data(Box::new(e.data)));
        }
        self.other += 1;
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Fill the erased bytes (`None`: count an erase in another area).
    fn erase(&mut self, erased: Option<(Range<u64>, u8)>) -> std::io::Result<()> {
        let Some((bytes, v)) = erased else {
            self.other += 1;
            return Ok(());
        };
        let mut a = bytes.start;
        while a < bytes.end {
            let (lba, o) = (a / SECTOR, a % SECTOR);
            let k = (SECTOR - o).min(bytes.end - a);
            let cell = if k == SECTOR {
                Cell::Fill(v)
            } else {
                let mut d = self.sector(lba)?;
                d[o as usize..(o + k) as usize].fill(v);
                Cell::Data(Box::new(d))
            };
            self.set(lba, cell)?;
            a += k;
        }
        self.erases += 1;
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-030
    /// The sectors that differ from the base, ascending, where `torn` replaces one of them.
    fn differing(&self, torn: Option<(u64, Box<[u8; 512]>)>) -> std::io::Result<Vec<Sector>> {
        let over = torn.as_ref().map(|(lba, _)| *lba);
        let mut v: Vec<Sector> = self
            .cells
            .iter()
            .filter(|(lba, (_, differs))| *differs && Some(**lba) != over)
            .map(|(lba, (cell, _))| (*lba, Box::new(cell.bytes())))
            .collect();
        if let Some((lba, d)) = torn {
            if *d != self.base_sector(lba)? {
                let i = v.partition_point(|x| x.0 < lba);
                v.insert(i, (lba, d));
            }
        }
        Ok(v)
    }
}

/// A cut ready to be written and hashed: its plan index, item, the sectors where it differs
/// from the base (ascending) and its provenance (`out` still to fill in).
struct Job {
    idx: usize,
    item: Item,
    sectors: Vec<Sector>,
    prov: Prov,
}

/// The base of a batch: its path, open file and hash.
struct BaseImage<'a> {
    path: &'a Path,
    data: Base,
    sha: [u8; 32],
}

/// The pass of a batch over the log: the state so far and the cuts still to come.
struct Pass<'a> {
    st: State<'a>,
    items: &'a [Item],
    /// Indices of the items not yet cut, the next one last.
    left: Vec<usize>,
    erased: u8,
    base_sha: [u8; 32],
    log_sha: [u8; 32],
}

impl Pass<'_> {
    // TRLC-LINKS: REQ-SIM-030
    /// Send every cut at entry `e` to the workers, then apply `e` if cuts are left.
    fn entry(&mut self, e: &Entry, workers: &SyncSender<Job>) -> Result<(), String> {
        while let Some(idx) = self.due(e) {
            workers
                .send(self.job(e, idx)?)
                .map_err(|_| "a cut worker stopped".to_string())?;
        }
        if self.left.is_empty() {
            return Ok(());
        }
        self.st.apply(e)
    }

    // TRLC-LINKS: REQ-SIM-030
    /// The next item, taken off the list, if its power fails during `e`.
    fn due(&mut self, e: &Entry) -> Option<usize> {
        self.left
            .pop_if(|i| !e.is_erase() && self.items[*i].at == e.seq)
    }

    // TRLC-LINKS: REQ-SIM-030
    /// The cut of item `idx` at its write `e` (not yet applied): the sectors where it differs
    /// from the base and its provenance (the out hash still zero).
    fn job(&self, e: &Entry, idx: usize) -> Result<Job, String> {
        let (st, item) = (&self.st, &self.items[idx]);
        let user = landing(e, st.base.len);
        if let Some(m) = &st.bad {
            return Err(m.clone());
        }
        let user = user?;
        let torn = if user { self.torn(e, item)? } else { None };
        let sectors = st
            .differing(torn.map(|d| (e.lba, Box::new(d))))
            .map_err(text)?;
        let mut h = Sha256::new();
        for (lba, d) in &sectors {
            h.update(lba.to_le_bytes());
            h.update(&d[..]);
        }
        Ok(Job {
            idx,
            item: item.clone(),
            prov: Prov {
                base: self.base_sha,
                log: self.log_sha,
                at: item.at,
                lba: e.lba,
                tear: (item.tear, item.seed),
                changed: sectors.len() as u64,
                delta: h.finalize().into(),
                erases: st.erases,
                other: st.other + u64::from(!user),
                out: [0; 32],
            },
            sectors,
        })
    }

    // TRLC-LINKS: REQ-SIM-030
    /// What the torn write `e` of `item` leaves in its sector (None: the old contents).
    fn torn(&self, e: &Entry, item: &Item) -> Result<Option<[u8; 512]>, String> {
        let torn = Torn {
            tear: item.tear,
            seed: item.seed,
            erased: self.erased,
        };
        let old = self.st.sector(e.lba).map_err(text)?;
        Ok(torn.sector(old, &e.data))
    }
}

/// The provenance line of the cut with this plan index.
type Done = (usize, Result<String, String>);

// TRLC-LINKS: REQ-SIM-030
/// The next cut to work on; `None` once the pass has ended and every cut is taken.
fn next_job(jobs: &Mutex<Receiver<Job>>) -> Option<Job> {
    jobs.lock().ok()?.recv().ok()
}

// TRLC-LINKS: REQ-SIM-030
/// Run `pass` while `n` threads do `work` on the cuts that it sends; its result and the lines
/// of the cuts.
fn with_workers<T>(
    n: usize,
    work: impl Fn(Job) -> Done + Sync,
    pass: impl FnOnce(SyncSender<Job>) -> T,
) -> (T, Vec<Done>) {
    let (tx, rx) = sync_channel::<Job>(n);
    let rx = Mutex::new(rx);
    let (done_tx, done_rx) = channel::<Done>();
    let passed = std::thread::scope(|scope| {
        for _ in 0..n {
            let (rx, work, done) = (&rx, &work, done_tx.clone());
            scope.spawn(move || {
                while let Some(job) = next_job(rx) {
                    let _ = done.send(work(job));
                }
            });
        }
        drop(done_tx);
        pass(tx)
    });
    (passed, done_rx.into_iter().collect())
}

// TRLC-LINKS: REQ-SIM-030
/// Build every cut of `items` in one pass over the log (outputs written as deltas with
/// `delta`); the provenance lines in plan order, each the one `emmc-cut --at` gives.
fn batch(c: &CutArgs, mut items: Vec<Item>, delta: bool) -> Result<Vec<String>, String> {
    let (base, log) = c.inputs();
    let erased = erased_value(c)?;
    for it in &mut items {
        it.tear = it.tear.resolve(c.partial_bytes)?;
    }
    let sc = scan_log(log, true, |_| Ok(()))?;
    for it in &items {
        check_cut((it.tear, it.seed), it.at, sc.last)?;
    }
    let base = open_base(base, base_hash(c, base, &sc.hdr)?, delta)?;
    let mut left: Vec<usize> = (0..items.len()).collect();
    left.sort_by_key(|&i| items[i].at);
    left.reverse();
    let mut pass = Pass {
        st: State::new(&base.data),
        items: &items,
        left,
        erased,
        base_sha: base.sha,
        log_sha: sc.sha,
    };
    let (passed, done) = with_workers(
        c.jobs.max(1),
        |job| (job.idx, finish(job, &base, delta)),
        |workers| scan_again(log, &sc, |e| pass.entry(e, &workers)),
    );
    passed?;
    let mut lines = vec![Err("a cut was not built".to_string()); items.len()];
    for (i, l) in done {
        lines[i] = l;
    }
    lines.into_iter().collect()
}

// TRLC-LINKS: REQ-SIM-030
/// Open the base of a batch; a `delta` needs one of whole sectors.
fn open_base(path: &Path, sha: [u8; 32], delta: bool) -> Result<BaseImage<'_>, String> {
    let data = Base::open(path)?;
    if delta && !data.len.is_multiple_of(SECTOR) {
        return Err(format!(
            "{}: {} bytes is not whole sectors (no delta)",
            path.display(),
            data.len
        ));
    }
    Ok(BaseImage { path, data, sha })
}

// TRLC-LINKS: REQ-SIM-030
/// Write a cut (a delta, or a full image: a reflink copy of the base with the sectors written)
/// and hash its logical image; its provenance line.
fn finish(job: Job, base: &BaseImage<'_>, delta: bool) -> Result<String, String> {
    let out = &job.item.out;
    let secs = || job.sectors.iter().map(|(i, d)| (*i, &**d));
    let len = base.data.len;
    let sha = crate::emmc_delta::image_sha(&base.data, len, secs())
        .map_err(|e| format!("{}: {e}", base.path.display()))?;
    if delta {
        let head = Head {
            base_sha: base.sha,
            image_sha: sha,
            image_len: len,
            base_len: len,
        };
        crate::emmc_delta::write(out, &head, secs())?;
    } else {
        copy_base(base.path, out)?;
        let err = |e: std::io::Error| format!("{}: {e}", out.display());
        let f = std::fs::OpenOptions::new()
            .write(true)
            .open(out)
            .map_err(err)?;
        for (lba, d) in secs() {
            f.write_all_at(d, lba * SECTOR).map_err(err)?;
        }
        f.sync_all().map_err(err)?;
    }
    Ok(Prov {
        out: sha,
        ..job.prov
    }
    .line())
}

// TRLC-LINKS: REQ-SIM-030
/// Fill these bytes of the file with `v`.
fn fill_range(f: &mut File, bytes: Range<u64>, v: u8) -> std::io::Result<()> {
    let buf = vec![v; 1 << 20];
    let mut a = bytes.start;
    f.seek(SeekFrom::Start(a))?;
    while a < bytes.end {
        let k = (bytes.end - a).min(buf.len() as u64) as usize;
        f.write_all(&buf[..k])?;
        a += k as u64;
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-030
/// Ranges of sectors in ascending order, those that touch or overlap made one.
fn merged(mut ranges: Vec<Range<u64>>) -> Vec<Range<u64>> {
    ranges.sort_unstable_by_key(|r| (r.start, r.end));
    let mut v: Vec<Range<u64>> = Vec::new();
    for r in ranges {
        match v.last_mut() {
            Some(m) if r.start <= m.end => m.end = m.end.max(r.end),
            _ => v.push(r),
        }
    }
    v
}

// TRLC-LINKS: REQ-SIM-030
/// The sectors (in `touched` ranges) where `out` differs from `base`: their count and the
/// SHA-256 over (u64 LE LBA, 512 data bytes) of each, in ascending LBA order.
fn delta(base: &Path, out: &File, touched: Vec<Range<u64>>) -> Result<(u64, [u8; 32]), String> {
    let b = File::open(base).map_err(|e| format!("{}: {e}", base.display()))?;
    let blen = b.metadata().map_err(text)?.len();
    let mut h = Sha256::new();
    let mut changed = 0u64;
    let mut y = [0u8; 512];
    for lba in merged(touched).into_iter().flatten() {
        let x = sector_at(&b, blen, lba).map_err(text)?;
        out.read_exact_at(&mut y, lba * SECTOR).map_err(text)?;
        if x != y {
            changed += 1;
            h.update(lba.to_le_bytes());
            h.update(y);
        }
    }
    Ok((changed, h.finalize().into()))
}

// TRLC-LINKS: REQ-SIM-030
/// Copy `base` to `out`: a reflink (shared extents, FICLONE) where the file system allows,
/// else a sparse copy (all-zero MiB chunks left as holes).
pub(crate) fn copy_base(base: &Path, out: &Path) -> Result<(), String> {
    let src = File::open(base).map_err(|e| format!("{}: {e}", base.display()))?;
    let dst = File::create(out).map_err(|e| format!("{}: {e}", out.display()))?;
    if reflink(&src, &dst) {
        return Ok(());
    }
    sparse_copy(src, dst).map_err(|e| format!("{}: {e}", out.display()))
}

// TRLC-LINKS: REQ-SIM-030
#[cfg(target_os = "linux")]
fn reflink(src: &File, dst: &File) -> bool {
    use std::os::fd::AsRawFd;
    extern "C" {
        fn ioctl(fd: i32, req: u64, ...) -> i32;
    }
    // FICLONE = _IOW(0x94, 9, int) (linux/fs.h)
    const FICLONE: u64 = 0x4004_9409;
    // SAFETY: both descriptors are open files owned by the caller for the whole call; FICLONE
    // takes the source descriptor as its integer argument and touches no memory of ours.
    unsafe { ioctl(dst.as_raw_fd(), FICLONE, src.as_raw_fd()) == 0 }
}

// TRLC-LINKS: REQ-SIM-030
#[cfg(not(target_os = "linux"))]
fn reflink(_src: &File, _dst: &File) -> bool {
    false
}

// TRLC-LINKS: REQ-SIM-030
fn sparse_copy(mut src: File, mut dst: File) -> std::io::Result<()> {
    let len = src.metadata()?.len();
    dst.set_len(len)?;
    let mut buf = vec![0u8; 1 << 20];
    let mut off = 0u64;
    while off < len {
        let k = ((len - off) as usize).min(buf.len());
        src.read_exact(&mut buf[..k])?;
        if buf[..k].iter().any(|&b| b != 0) {
            dst.seek(SeekFrom::Start(off))?;
            dst.write_all(&buf[..k])?;
        }
        off += k as u64;
    }
    dst.flush()
}

/// A run of block writes to consecutive sectors of one area, for `--list`.
struct Run {
    seq: (u64, u64),
    at: (u64, u64),
    area: u64,
    idx: u64,
    count: u64,
}

impl Run {
    // TRLC-LINKS: REQ-SIM-030
    fn start(e: &Entry) -> Run {
        Run {
            seq: (e.seq, e.seq),
            at: (e.at, e.at),
            area: e.area(),
            idx: index(e),
            count: 1,
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Take in `e` if it is the write after this run's last one, to the next sector of the
    /// same area; whether it was.
    fn join(&mut self, e: &Entry) -> bool {
        let sectors =
            ![wlog::AREA_ERASE, wlog::AREA_BUS_TEST, wlog::AREA_UNALIGNED].contains(&e.area());
        let next = (self.area, self.idx + self.count, self.seq.1 + 1);
        let joins = sectors && (e.area(), index(e), e.seq) == next;
        if joins {
            self.seq.1 = e.seq;
            self.at.1 = e.at;
            self.count += 1;
        }
        joins
    }

    // TRLC-LINKS: REQ-SIM-030
    fn line(&self) -> String {
        let name = wlog::area_name(self.area);
        if self.count == 1 {
            format!("{} {} {name} {:#x}", self.seq.0, self.at.0, self.idx)
        } else {
            format!(
                "{}-{} {}-{} {name} {:#x}+{}",
                self.seq.0, self.seq.1, self.at.0, self.at.1, self.idx, self.count
            )
        }
    }
}

// TRLC-LINKS: REQ-SIM-030
/// `emmc-cut --list LOG`: one line per run of block writes to consecutive sectors of one area
/// (`SEQ[-SEQ] TIME_PS[-TIME_PS] AREA INDEX[+COUNT]`), one per erase, after a header line.
fn list(p: &Path) -> R {
    let mut o = std::io::BufWriter::new(std::io::stdout().lock());
    for l in list_lines(p)? {
        writeln!(o, "{l}").map_err(|e| e.to_string())?;
    }
    Ok(ExitCode::SUCCESS)
}

// TRLC-LINKS: REQ-SIM-030
/// The sector index of a block write within its area.
fn index(e: &Entry) -> u64 {
    e.lba & ((1 << 56) - 1)
}

// TRLC-LINKS: REQ-SIM-030
/// The line of an erase in `--list`.
fn erase_line(e: &Entry) -> String {
    let (s, end, fill, part, wp) = e.erase();
    format!(
        "{} {} erase {} bytes {s:#x}-{end:#x} fill {fill:#04x}{}",
        e.seq,
        e.at,
        wlog::area_name(part),
        if wp { " wp-skipped" } else { "" }
    )
}

// TRLC-LINKS: REQ-SIM-030
/// The lines of `--list`.
fn list_lines(p: &Path) -> Result<Vec<String>, String> {
    let mut lines: Vec<String> = Vec::new();
    let mut run: Option<Run> = None;
    let sc = scan_log(p, false, |e| {
        if run.as_mut().is_some_and(|r| r.join(e)) {
            return Ok(());
        }
        lines.extend(run.take().map(|r| r.line()));
        if e.is_erase() {
            lines.push(erase_line(e));
        } else {
            run = Some(Run::start(e));
        }
        Ok(())
    })?;
    lines.extend(run.map(|r| r.line()));
    lines.insert(
        0,
        format!(
            "# eMMC write log version {} base-sha256={} commit={} writes={} sha256={}",
            wlog::VERSION,
            hex(&sc.hdr.base_sha),
            sc.hdr.commit,
            sc.writes,
            hex(&sc.sha)
        ),
    );
    Ok(lines)
}

#[cfg(test)]
mod tests {
    use super::*;
    use board::script::{Action, EmmcFault};
    use sim_core::sd::{SdCard, SdResponse};
    use sim_core::Ps;

    /// User area of the test card: 1 MiB (byte addressing, like every card up to 2 GiB).
    const SECTORS: u64 = 2048;

    /// A directory of its own with a base image; it goes when the test passes.
    struct World {
        dir: PathBuf,
        base: PathBuf,
        log: PathBuf,
    }

    impl World {
        fn new(name: &str) -> World {
            let top = format!("helixlt-sim-emmc-cut-{}", std::process::id());
            let dir = std::env::temp_dir().join(top).join(name);
            std::fs::create_dir_all(&dir).unwrap();
            let (base, log) = (dir.join("base.img"), dir.join("w.log"));
            base_image(&base);
            World { dir, base, log }
        }

        /// With the write log of one run of the workload.
        fn logged(name: &str) -> World {
            let w = World::new(name);
            Case {
                log: Some(&w.log),
                ..Case::from(w.base.as_path())
            }
            .run_to(&w.path("full.img"));
            w
        }

        fn path(&self, name: &str) -> PathBuf {
            self.dir.join(name)
        }

        /// The logged run's write count: blocks written (array and bus test).
        fn writes(&self) -> u64 {
            scan_log(&self.log, true, |_| Ok(())).unwrap().writes
        }

        /// The arguments of `emmc-cut` for a cut of this log.
        fn args(&self, at: u64, tear: Tear, out: &Path) -> CutArgs {
            CutArgs {
                list: None,
                base: Some(self.base.clone()),
                log: Some(self.log.clone()),
                at: Some(at),
                tear,
                seed: None,
                partial_bytes: 256,
                erased_byte: None,
                out: Some(out.into()),
                trust_base_hash: false,
                plan: None,
                delta: false,
                jobs: 1,
                out_delta: None,
            }
        }

        /// The provenance line and the image of one cut.
        fn cut(&self, at: u64, (tear, seed): (Tear, Option<u64>)) -> (String, Vec<u8>) {
            let out = self.path("cut.img");
            let mut a = self.args(at, tear, &out);
            a.seed = seed;
            (cut(&a).unwrap(), read(&out))
        }
    }

    impl Drop for World {
        fn drop(&mut self) {
            if !std::thread::panicking() {
                let _ = std::fs::remove_dir_all(&self.dir);
            }
        }
    }

    /// Block `lba` of write generation `g`: a pattern no two writes share.
    fn block(lba: u32, g: u8) -> [u8; 512] {
        let mut b = [0u8; 512];
        for (i, x) in b.iter_mut().enumerate() {
            *x = (i as u32 ^ lba.wrapping_mul(31) ^ (g as u32) << 3) as u8 | 1;
        }
        b
    }

    /// A base image with recognisable old contents in the sectors the workload writes.
    fn base_image(p: &Path) {
        let mut f = File::create(p).unwrap();
        f.set_len(SECTORS * SECTOR).unwrap();
        for lba in [3u32, 4, 5, 6, 7, 8, 9, 10, 40, 41, 42] {
            f.seek(SeekFrom::Start(lba as u64 * SECTOR)).unwrap();
            f.write_all(&[0xA0 | (lba as u8 & 0xF); 512]).unwrap();
        }
    }

    /// One step of the synthetic host workload.
    enum Op {
        /// CMD24 to a sector.
        Write(u32, u8),
        /// CMD23 + CMD25: consecutive sectors.
        Multi(u32, u32, u8),
        /// CMD35/36/38 trim of sectors a..=b.
        Trim(u32, u32),
        /// CMD19 bus-test block and its CMD14 read-back.
        BusTest,
    }

    /// Writes (single, multi-block, a rewrite), a trim between them, a bus test (a counted
    /// block that is not an array write), ending with a write.
    fn workload() -> Vec<Op> {
        vec![
            Op::Write(3, 1),
            Op::BusTest,
            Op::Multi(4, 5, 2),
            Op::Write(40, 3),
            Op::Trim(41, 42),
            Op::Write(5, 4),
            Op::Multi(9, 3, 5),
            Op::Write(3, 6),
        ]
    }

    /// The host side of the test: the card, the time, every response.
    struct Drv<'c> {
        card: &'c mut dyn SdCard,
        t: Ps,
        out: Vec<String>,
    }

    impl Drv<'_> {
        fn cmd(&mut self, i: u8, arg: u32) -> SdResponse {
            let r = self.card.command(self.t, i, arg);
            self.t += r.busy_ps + sim_core::PS_PER_MS;
            self.out.push(format!("CMD{i} {:?}", r.resp));
            r.resp
        }
        fn data(&mut self, d: &[u8]) {
            let r = self.card.write_data(self.t, d);
            self.t += r.unwrap_or(0) + sim_core::PS_PER_MS;
            self.out.push(format!("data {r:?}"));
        }
        /// Identification and select (JESD84-B50 §6.4).
        fn select(&mut self) {
            self.cmd(0, 0);
            for _ in 0..3000 {
                if matches!(self.cmd(1, 0x40FF_8080), SdResponse::R48(v) if v & 1 << 31 != 0) {
                    break;
                }
            }
            self.cmd(2, 0);
            self.cmd(3, 0x0001_0000);
            self.cmd(7, 0x0001_0000);
        }
        fn op(&mut self, op: Op) {
            match op {
                Op::Write(lba, g) => {
                    self.cmd(24, lba * 512);
                    self.data(&block(lba, g));
                }
                Op::Multi(lba, n, g) => {
                    self.cmd(23, n);
                    self.cmd(25, lba * 512);
                    for k in 0..n {
                        self.data(&block(lba + k, g));
                    }
                }
                Op::Trim(a, b) => {
                    self.cmd(35, a * 512);
                    self.cmd(36, b * 512);
                    self.cmd(38, 1);
                }
                Op::BusTest => {
                    self.cmd(19, 0);
                    self.data(&[0x5A; 8]);
                    self.cmd(14, 0);
                    let mut b = [0u8; 8];
                    let r = self.card.read_data(self.t, &mut b);
                    self.out.push(format!("read {r:?} {b:?}"));
                }
            }
            self.t += 100 * sim_core::PS_PER_MS;
        }
    }

    /// Identification, then the workload; every response.
    fn drive(card: &mut dyn SdCard) -> Vec<String> {
        let mut h = Drv {
            card,
            t: 0,
            out: Vec::new(),
        };
        h.select();
        for op in workload() {
            h.op(op);
        }
        h.out
    }

    /// What a run leaves: the responses the host saw, the eMMC trace and the log line.
    type RunResult = (Vec<String>, String);

    /// What [`Case::run`] saw: responses, trace, `emmc-image:` and `emmc-out:` hashes (full
    /// image, delta).
    struct Ran {
        resp: Vec<String>,
        trace: String,
        image: Option<[u8; 32]>,
        out: (Option<[u8; 32]>, Option<[u8; 32]>),
    }

    /// `run --emmc BASE [--emmc-delta DELTA] [--emmc-cut-after-writes CUT]
    /// [--emmc-write-log LOG] [--emmc-out OUT] [--emmc-out-delta OUT_DELTA]`.
    #[derive(Clone, Copy)]
    struct Case<'a> {
        base: &'a Path,
        delta: Option<&'a Path>,
        cut: Option<u64>,
        log: Option<&'a Path>,
        out: Option<&'a Path>,
        out_delta: Option<&'a Path>,
    }

    impl<'a> From<&'a Path> for Case<'a> {
        fn from(base: &'a Path) -> Case<'a> {
            Case {
                base,
                delta: None,
                cut: None,
                log: None,
                out: None,
                out_delta: None,
            }
        }
    }

    impl<'a> Case<'a> {
        /// Run it with the workload as the host firmware, writing its image to `out`.
        fn run_to(self, out: &'a Path) -> RunResult {
            let r = Case {
                out: Some(out),
                ..self
            }
            .run();
            (r.resp, r.trace)
        }

        fn board(&self, inp: &crate::emmc_delta::Input) -> board::helix::HelixBoard {
            let emmc = crate::emmc_delta::device(self.base, inp, SECTORS)
                .unwrap()
                .unwrap_or_else(|| board::assemble::EmmcSource::Image(self.base.to_path_buf()));
            let fw = board::assemble::Firmware {
                emmc,
                host: None,
                panel_flash: None,
                parts: board::helix::Parts::default(),
                spifi_image: None,
            };
            let opts = board::wiring::BoardOptions {
                emmc_sectors: SECTORS,
                ..Default::default()
            };
            board::assemble::build(fw, opts).unwrap()
        }

        fn run(&self) -> Ran {
            let inp = crate::emmc_delta::input(Some(self.base), self.delta).unwrap();
            let mut hb = self.board(&inp);
            start_write_log(self.log, &mut hb, inp.sha).unwrap();
            let id = hb.ids.host;
            let tr = self.base.with_extension("trace");
            crate::emmc_trace::start(&tr, false, &mut hb).unwrap();
            if let Some(k) = self.cut {
                hb.apply(&Action::Emmc(EmmcFault::CutAfterWrites(k)))
                    .unwrap();
            }
            let resp = hb.board.with_chip(id, |c, io| {
                let h = c.as_any_mut().downcast_mut::<Host>().unwrap();
                h.with_sd_card(io, drive).unwrap()
            });
            if hb.board.get_mut::<Host>(id).unwrap().emmc_faults.cut {
                crate::power_cut_now(&mut hb);
            }
            finish_write_log(self.log, &mut hb).unwrap();
            crate::emmc_trace::finish(&tr, &mut hb).unwrap();
            let trace = std::fs::read_to_string(&tr).unwrap();
            assert!(trace.lines().last().unwrap().starts_with("end commands="));
            let h = hb.board.get_mut::<Host>(id).unwrap();
            let st = h
                .emmc
                .as_mut()
                .unwrap()
                .store(devices::emmc::Partition::User)
                .unwrap();
            let full = self.out.map(|o| {
                crate::save_sparse(st, o).unwrap();
                sha256_file(o).unwrap()
            });
            let d = self.out_delta.map(|o| {
                crate::emmc_delta::save_store(st, (self.base, inp.base_sha.unwrap()), o).unwrap()
            });
            Ran {
                resp,
                trace,
                image: inp.sha,
                out: (full, d),
            }
        }
    }

    fn read(p: &Path) -> Vec<u8> {
        std::fs::read(p).unwrap()
    }

    // TRLC-LINKS: REQ-SIM-030
    /// (a) Rebuilding at the last write with `--tear new` gives the run's own `--emmc-out`
    /// image, and (c) the log does not change the run: same image, same responses, same
    /// eMMC command trace with and without it.
    #[test]
    fn rebuild_of_whole_log_equals_emmc_out_and_log_changes_nothing() {
        let w = World::new("a");
        let (plain_img, logged_img) = (w.path("plain.img"), w.path("logged.img"));
        let plain = Case::from(w.base.as_path()).run_to(&plain_img);
        let logged = Case {
            log: Some(&w.log),
            ..Case::from(w.base.as_path())
        }
        .run_to(&logged_img);
        assert_eq!(plain, logged, "responses and trace");
        assert!(read(&plain_img) == read(&logged_img), "image");
        let n = w.writes();
        assert_eq!(n, 13, "1 + bus test + 5 + 1 + 1 + 3 + 1 blocks");
        let (line, img) = w.cut(n, (Tear::New, None));
        assert!(img == read(&logged_img), "{line}");
        assert!(line.contains(" erases=1 other-area=1 "), "{line}");
    }

    // TRLC-LINKS: REQ-SIM-030
    /// (b) For every K: `run --emmc-cut-after-writes K` (from power-on: K blocks land) leaves
    /// byte for byte the image `emmc-cut --at K+1 --tear old` builds from the full run's log,
    /// and `--at K --tear new` the same; the card is dead after the cut (the trim after a
    /// cut point does not happen).
    #[test]
    fn cut_image_equals_run_cut_after_writes_for_every_k() {
        let w = World::logged("b");
        let mut erase_after = Vec::new();
        scan_log(&w.log, true, |e| {
            if e.is_erase() {
                erase_after.push(e.seq);
            }
            Ok(())
        })
        .unwrap();
        assert_eq!(erase_after, [8], "the trim follows write 8");
        for k in 0..w.writes() {
            let real = w.path("real.img");
            Case {
                cut: Some(k),
                ..Case::from(w.base.as_path())
            }
            .run_to(&real);
            let real = read(&real);
            let (line, img) = w.cut(k + 1, (Tear::Old, None));
            assert!(img == real, "K={k}: {line}");
            if k > 0 {
                // write K complete and nothing after it: the same, unless an erase came
                // between write K and the attempt at K+1 (it lands in the run, not here)
                let same = w.cut(k, (Tear::New, None)).1 == real;
                assert_eq!(same, !erase_after.contains(&k), "K={k} new");
            }
        }
    }

    /// Bytes of write 4 of the workload, the second block of the CMD25 to sector 4: sector 5,
    /// generation 2.
    const TORN: Range<usize> = 5 * 512..6 * 512;

    /// The name and the content of write 4 torn this way, where the old content is `old`.
    fn torn_write(tear: Tear, old: &[u8]) -> (String, Vec<u8>) {
        let new = block(5, 2);
        let mix = |a: &[u8], b: &[u8], n: u16| {
            let n = usize::from(n);
            [&a[..n], &b[n..]].concat()
        };
        match tear {
            Tear::New => ("new".into(), new.to_vec()),
            Tear::Erased => ("erased".into(), vec![0; 512]),
            Tear::PartialBytes => ("partial@256".into(), mix(&new, old, 256)),
            Tear::Partial(n) => (format!("partial@{n}"), mix(&new, old, n)),
            Tear::PartialOld(n) => (format!("partial-old@{n}"), mix(old, &new, n)),
            Tear::Old | Tear::Garbage => panic!("{tear:?} has no content of its own"),
        }
    }

    /// Every field of a provenance line of write 4.
    fn check_provenance(line: &str, tear: &str, seed: &str) {
        assert!(line.starts_with("emmc-cut base="), "{line}");
        let (tear, seed) = (format!(" tear={tear} "), format!(" seed={seed} "));
        for f in [
            " log=",
            " at=4 ",
            " lba=0x5 ",
            &tear,
            &seed,
            " changed-sectors=",
            " delta-sha256=",
            " erases=0 ",
            " other-area=1 ",
            " out=",
        ] {
            assert!(line.contains(f), "{f} in {line}");
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    /// The tear modes change only sector N, as documented; the provenance line has every field.
    #[test]
    fn tear_modes_and_provenance() {
        let w = World::logged("c");
        let (_, old) = w.cut(4, (Tear::Old, None));
        for tear in [
            Tear::New,
            Tear::Erased,
            Tear::PartialBytes,
            Tear::Partial(4),
            Tear::Partial(511),
            Tear::PartialOld(12),
        ] {
            let (line, img) = w.cut(4, (tear, None));
            let (name, content) = torn_write(tear, &old[TORN]);
            check_provenance(&line, &name, "-");
            assert!(img[TORN] == content[..], "{tear:?}");
            assert!(img[..TORN.start] == old[..TORN.start], "{tear:?}: before");
            assert!(img[TORN.end..] == old[TORN.end..], "{tear:?}: after");
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Garbage changes only sector N too, and is reproducible from its seed, without which it
    /// is refused.
    #[test]
    fn garbage_follows_its_seed() {
        let w = World::logged("garbage");
        let (_, old) = w.cut(4, (Tear::Old, None));
        let [a, b, other] = [7, 7, 8].map(|seed| {
            let (line, mut img) = w.cut(4, (Tear::Garbage, Some(seed)));
            check_provenance(&line, "garbage", &seed.to_string());
            let sector = img[TORN].to_vec();
            img[TORN].copy_from_slice(&old[TORN]);
            assert!(img == old, "seed {seed}: only sector N differs");
            sector
        });
        assert_eq!(a, b, "same seed, same garbage");
        assert_ne!(a, other, "other seed, other garbage");
        let e = cut(&w.args(4, Tear::Garbage, &w.path("x.img")));
        assert!(e.unwrap_err().contains("needs --seed"));
    }

    // TRLC-LINKS: REQ-SIM-030
    /// `--partial-bytes` sets the split of a bare partial; a split must tear the sector.
    #[test]
    fn partial_bytes_split_a_bare_partial() {
        let w = World::logged("partial");
        let out = w.path("pb.img");
        let mut a = w.args(4, Tear::PartialBytes, &out);
        a.partial_bytes = 8;
        let line = cut(&a).unwrap();
        assert!(line.contains(" tear=partial@8 "), "{line}");
        let mut b = w.args(4, Tear::Partial(8), &out);
        b.partial_bytes = 100;
        assert_eq!(cut(&b).unwrap(), line);
        for k in [0, 512] {
            a.partial_bytes = k;
            assert!(cut(&a).is_err(), "--partial-bytes {k}");
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    /// A base that is not the log's and a write that the log does not have are refused.
    #[test]
    fn a_wrong_base_or_write_is_refused() {
        let w = World::logged("wrong");
        let out = w.path("x.img");
        let mut a = w.args(1, Tear::Old, &out);
        let other = w.path("other.img");
        std::fs::write(&other, vec![1u8; 4096]).unwrap();
        a.base = Some(other);
        assert!(cut(&a).unwrap_err().contains("is not the base of the log"));
        for at in [0, 99] {
            let e = cut(&w.args(at, Tear::Old, &out)).unwrap_err();
            assert!(e.contains("the log has block writes 1..=13"), "{e}");
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    /// `--list` merges runs and names the areas.
    #[test]
    fn list_merges_runs_and_names_areas() {
        let w = World::logged("list");
        let l = list_lines(&w.log).unwrap();
        let header = "# eMMC write log version 1 base-sha256=";
        assert!(l[0].starts_with(header), "{l:?}");
        let body: Vec<String> = l[1..]
            .iter()
            .map(|x| x.split(' ').skip(2).collect::<Vec<_>>().join(" "))
            .collect();
        assert_eq!(
            body,
            [
                "user 0x3",
                "bus-test 0x0",
                "user 0x4+5",
                "user 0x28",
                "erase user bytes 0x5200-0x5600 fill 0x00",
                "user 0x5",
                "user 0x9+3",
                "user 0x3"
            ]
        );
        assert!(l[3].starts_with("3-7 "), "{l:?}");
    }

    // TRLC-LINKS: REQ-SIM-030
    /// The header holds magic, version, block size, base hash and commit; entries are 536
    /// bytes with consecutive seq; the user-area LBA is the sector index.
    #[test]
    fn log_header_and_entries() {
        let w = World::logged("d");
        let b = read(&w.log);
        assert_eq!(&b[0..8], b"HXWLOG1\n");
        assert_eq!(&b[8..16], &[1, 0, 0, 0, 0, 2, 0, 0]);
        assert_eq!(b[16..48], sha256_file(&w.base).unwrap());
        assert_eq!((b.len() - 88) % 536, 0);
        let e = |i: usize, f: usize| {
            let o = 88 + i * 536 + f * 8;
            u64::from_le_bytes(b[o..o + 8].try_into().unwrap())
        };
        assert_eq!((e(0, 0), e(0, 2)), (1, 3), "first write: seq 1, sector 3");
        assert_eq!(e(1, 2) >> 56, 0x84, "bus test tagged");
        assert_eq!((e(2, 0), e(2, 2)), (3, 4), "CMD25: seq 3 at sector 4");
        assert_eq!(&b[88 + 2 * 536 + 24..88 + 3 * 536], &block(4, 2));
    }

    /// The full image of a delta file, as `emmc-materialise` writes it.
    fn materialised(base: &Path, delta: &Path, out: &Path) -> Vec<u8> {
        let d = crate::emmc_delta::read(delta).unwrap();
        crate::emmc_delta::write_image(base, &d, out).unwrap();
        assert_eq!(
            sha256_file(out).unwrap(),
            d.head.image_sha,
            "header names the image"
        );
        read(out)
    }

    /// Every (write, tear) of the test log: AT TEAR SEED|- OUT lines, in reverse order and
    /// with a repeat, so that the batch must sort and may build one cut twice.
    fn plan_items(last: u64, dir: &Path, ext: &str) -> Vec<Item> {
        let mut v = Vec::new();
        for at in (1..=last).rev() {
            for (tear, seed) in [
                (Tear::Old, None),
                (Tear::New, None),
                (Tear::Erased, None),
                (Tear::PartialBytes, None),
                (Tear::Partial(4), None),
                (Tear::PartialOld(300), None),
                (Tear::Garbage, Some(at * 3 + 1)),
            ] {
                let out = dir.join(format!("p{}-{at}-{}.{ext}", v.len(), tear.name()));
                v.push(Item {
                    at,
                    tear,
                    seed,
                    out,
                });
            }
        }
        let mut again = v[7].clone();
        again.out = dir.join(format!("again.{ext}"));
        v.push(again);
        v
    }

    // TRLC-LINKS: REQ-SIM-030
    /// `emmc-cut --plan` (full images, two jobs; and deltas) gives for every write and tear
    /// mode the provenance line `emmc-cut --at N` prints, byte for byte, and the same image
    /// (a delta materialises to it, and its header names its hash).
    #[test]
    fn batch_cuts_equal_single_cuts() {
        let w = World::logged("e");
        let last = w.writes();
        let items = plan_items(last, &w.dir, "img");
        let single: Vec<_> = items
            .iter()
            .map(|it| w.cut(it.at, (it.tear, it.seed)))
            .collect();
        let mut a = w.args(1, Tear::Old, &w.path("unused"));
        a.jobs = 2;
        let lines = batch(&a, items.clone(), false).unwrap();
        for (i, it) in items.iter().enumerate() {
            assert_eq!(lines[i], single[i].0, "line {i}");
            assert!(read(&it.out) == single[i].1, "image {i}: {}", lines[i]);
        }
        let ditems = plan_items(last, &w.dir, "delta");
        a.jobs = 1;
        let lines = batch(&a, ditems.clone(), true).unwrap();
        let m = w.path("m.img");
        for (i, it) in ditems.iter().enumerate() {
            assert_eq!(lines[i], single[i].0, "delta line {i}");
            assert!(
                materialised(&w.base, &it.out, &m) == single[i].1,
                "delta {i}"
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    /// A plan file gives its items, comments and blank lines skipped; a tear that is none and
    /// garbage without a seed are refused.
    #[test]
    fn a_plan_file_parses() {
        let items = plan_items(3, Path::new("/cuts"), "img");
        let text: String = items
            .iter()
            .map(|it| {
                let seed = it.seed.map_or("-".into(), |s| s.to_string());
                let (tear, out) = (it.tear.name(), it.out.display());
                format!("{} {tear} {seed} {out}  # c\n\n", it.at)
            })
            .collect();
        assert_eq!(parse_plan(&text).unwrap(), items);
        for bad in [
            "garbage",
            "partial@0",
            "partial@512",
            "partial@x",
            "partial-old@",
            "torn",
        ] {
            assert!(parse_plan(&format!("3 {bad} - x")).is_err(), "{bad}");
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    /// The parent's own output delta equals its full output.
    #[test]
    fn output_delta_equals_full_output() {
        let w = World::new("parent");
        let (full, delta) = (w.path("full0.img"), w.path("out0.delta"));
        let p = Case {
            out: Some(&full),
            out_delta: Some(&delta),
            ..Case::from(w.base.as_path())
        }
        .run();
        assert_eq!(p.out.0, p.out.1, "delta hash = full image hash");
        assert!(materialised(&w.base, &delta, &w.path("m0.img")) == read(&full));
    }

    /// Cut the log as a full image and as a delta (the same provenance line), run from both and
    /// compare the runs.
    fn compare_runs(w: &World, at: u64, (tear, seed): (Tear, Option<u64>)) {
        let (cimg, cdel) = (w.path("cut.img"), w.path("cut.delta"));
        let (line, _) = w.cut(at, (tear, seed));
        let it = Item {
            at,
            tear,
            seed,
            out: cdel.clone(),
        };
        let a = w.args(at, tear, &cimg);
        let lines = batch(&a, vec![it], true).unwrap();
        assert_eq!(lines, std::slice::from_ref(&line));
        let (lf, ld) = (w.path("rf.log"), w.path("rd.log"));
        let (of, od) = (w.path("rf.img"), w.path("rd.delta"));
        let full = Case {
            log: Some(&lf),
            out: Some(&of),
            ..Case::from(cimg.as_path())
        }
        .run();
        let from_delta = Case {
            delta: Some(&cdel),
            ..Case::from(w.base.as_path())
        };
        let del = Case {
            log: Some(&ld),
            out_delta: Some(&od),
            ..from_delta
        }
        .run();
        assert_eq!(full.resp, del.resp, "at {at}: responses");
        assert_eq!(full.trace, del.trace, "at {at}: trace");
        assert_eq!(full.image, del.image, "at {at}: emmc-image");
        let out = format!(" out={}", hex(&full.image.unwrap()));
        assert!(line.ends_with(&out), "at {at}: {line}");
        assert!(read(&lf) == read(&ld), "at {at}: write logs");
        assert_eq!(full.out.0, del.out.1, "at {at}: emmc-out");
        let m = materialised(&w.base, &od, &w.path("m.img"));
        assert!(m == read(&of), "at {at}: output");
        // delta in, full image out
        let of2 = w.path("rf2.img");
        let mixed = Case {
            out: Some(&of2),
            ..from_delta
        }
        .run();
        assert_eq!(mixed.out.0, full.out.0, "at {at}: delta in, full out");
    }

    // TRLC-LINKS: REQ-SIM-030
    /// A run from a base plus a delta equals the run from the full image: same responses,
    /// trace, `emmc-image:` hash (the cut's `out=`), write log byte for byte, and `emmc-out:`
    /// hash; its `--emmc-out-delta` materialises to the full run's `--emmc-out`. A wrong base
    /// is refused.
    #[test]
    fn delta_run_equals_full_image_run() {
        let w = World::logged("f");
        compare_runs(&w, 4, (Tear::Garbage, Some(9)));
        compare_runs(&w, 8, (Tear::New, None));
        compare_runs(&w, w.writes(), (Tear::Old, None));
        let other = w.path("other.img");
        let mut b = read(&w.base);
        b[1000 * 512] ^= 1;
        std::fs::write(&other, b).unwrap();
        let e = crate::emmc_delta::input(Some(&other), Some(&w.path("cut.delta")));
        assert!(e.err().unwrap().contains("wrong base"));
    }

    // TRLC-LINKS: REQ-SIM-030
    /// The delta header holds magic, version, sector size, base and image hashes, lengths and
    /// the count; sectors are (index, data) ascending and only those that differ from the base.
    #[test]
    fn delta_format() {
        let w = World::new("g");
        let (full, delta) = (w.path("full.img"), w.path("o.delta"));
        let p = Case {
            out: Some(&full),
            out_delta: Some(&delta),
            ..Case::from(w.base.as_path())
        }
        .run();
        let b = read(&delta);
        assert_eq!(&b[0..8], b"HXDELT1\n");
        assert_eq!(&b[8..16], &[1, 0, 0, 0, 0, 2, 0, 0]);
        assert_eq!(b[16..48], sha256_file(&w.base).unwrap());
        assert_eq!(b[48..80], p.out.0.unwrap());
        let u = |o: usize| u64::from_le_bytes(b[o..o + 8].try_into().unwrap());
        assert_eq!((u(80), u(88)), (SECTORS * 512, SECTORS * 512));
        let (bi, fi) = (read(&w.base), read(&full));
        let want: Vec<u64> = (0..SECTORS)
            .filter(|&s| bi[s as usize * 512..][..512] != fi[s as usize * 512..][..512])
            .collect();
        assert_eq!(u(96), want.len() as u64);
        assert_eq!(b.len(), 128 + want.len() * 520);
        let got: Vec<u64> = (0..want.len()).map(|i| u(128 + i * 520)).collect();
        assert_eq!(got, want, "only the sectors that differ, ascending");
    }
}
