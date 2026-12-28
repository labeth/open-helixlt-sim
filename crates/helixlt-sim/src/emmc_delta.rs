// ENGMODEL-OWNER-UNIT: FU-CLI
//! eMMC image deltas (REQ-SIM-030): an image stored as a base file plus the sectors where it
//! differs, so that power-cut sweeps do not write a full card image per cut and per recovery.
//!
//! - `run --emmc BASE --emmc-delta IN` boots from BASE with IN's sectors replacing BASE's;
//!   `run --emmc BASE --emmc-out-delta OUT` saves the user area as a delta against BASE.
//! - `emmc-cut ... --out-delta OUT` (and `--plan` with `--delta`) writes cut images as deltas.
//! - `emmc-materialise --base BASE --delta D --out IMG` writes the full image of a delta.
//!
//! Image identity is unchanged: `emmc-image:`, `emmc-out:` and emmc-cut's `out=` give the
//! SHA-256 of the full logical image (streamed from the base file and the delta, never stored),
//! the same value as for the materialised file, so evidence from delta runs and full-image runs
//! is comparable and chains across both.
//!
//! Format (version 1, little-endian), a 128-byte header then the sectors:
//!
//! | bytes   | field                                                     |
//! |---------|-----------------------------------------------------------|
//! | 0..8    | magic `HXDELT1\n`                                         |
//! | 8..12   | u32 version (1)                                           |
//! | 12..16  | u32 sector size (512)                                     |
//! | 16..48  | SHA-256 of the base file                                  |
//! | 48..80  | SHA-256 of the logical image                              |
//! | 80..88  | u64 image length in bytes (a multiple of the sector size) |
//! | 88..96  | u64 base file length in bytes                             |
//! | 96..104 | u64 number of sectors                                     |
//! | 104..128| zero                                                      |
//!
//! then per sector, in strictly ascending order: u64 sector index, 512 data bytes. The logical
//! image is `image length` bytes: a listed sector holds its data, any other byte is the base
//! file's byte at that offset, or zero beyond the base file's end. Writers list exactly the
//! sectors that differ from that (so equal images give equal deltas against one base).

use crate::emmc_cut::hex;
use sha2::{Digest, Sha256};
use std::collections::HashMap;
use std::fs::File;
use std::io::{BufReader, BufWriter, Read, Write};
use std::os::unix::fs::FileExt;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Arc;

/// File magic.
pub(crate) const MAGIC: &[u8; 8] = b"HXDELT1\n";
/// Format version.
pub(crate) const VERSION: u32 = 1;
/// Header bytes.
pub(crate) const HEADER: usize = 128;
/// Sector bytes.
pub(crate) const SECTOR: u64 = 512;

/// One sector of a delta.
pub(crate) type Sector = (u64, Box<[u8; 512]>);

/// What a delta's header says of its base and of the logical image.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Head {
    pub(crate) base_sha: [u8; 32],
    pub(crate) image_sha: [u8; 32],
    pub(crate) image_len: u64,
    pub(crate) base_len: u64,
}

impl Head {
    // TRLC-LINKS: REQ-SIM-030
    /// The header in `h` of a file of `file_len` bytes, checked, and the number of sectors.
    fn decode(h: &[u8; HEADER], file_len: u64) -> Result<(Head, u64), String> {
        if &h[0..8] != MAGIC {
            return Err("not an eMMC image delta".into());
        }
        let u32_at = |o: usize| u32::from_le_bytes(h[o..o + 4].try_into().unwrap());
        let u64_at = |o: usize| u64::from_le_bytes(h[o..o + 8].try_into().unwrap());
        let (ver, ss) = (u32_at(8), u32_at(12));
        if ver != VERSION || u64::from(ss) != SECTOR {
            return Err(format!(
                "delta version {ver}, sector size {ss} (expected {VERSION}, {SECTOR})"
            ));
        }
        let (image_len, base_len, n) = (u64_at(80), u64_at(88), u64_at(96));
        if !image_len.is_multiple_of(SECTOR) {
            return Err(format!("image length {image_len} is not whole sectors"));
        }
        if Some(file_len) != n.checked_mul(8 + SECTOR).map(|x| x + HEADER as u64) {
            return Err(format!(
                "{n} sectors do not match the file length {file_len}"
            ));
        }
        let head = Head {
            base_sha: h[16..48].try_into().unwrap(),
            image_sha: h[48..80].try_into().unwrap(),
            image_len,
            base_len,
        };
        Ok((head, n))
    }

    // TRLC-LINKS: REQ-SIM-030
    /// The header of a delta of `n` sectors.
    fn encode(&self, n: u64) -> [u8; HEADER] {
        let mut h = [0u8; HEADER];
        h[0..8].copy_from_slice(MAGIC);
        h[8..12].copy_from_slice(&VERSION.to_le_bytes());
        h[12..16].copy_from_slice(&(SECTOR as u32).to_le_bytes());
        h[16..48].copy_from_slice(&self.base_sha);
        h[48..80].copy_from_slice(&self.image_sha);
        h[80..88].copy_from_slice(&self.image_len.to_le_bytes());
        h[88..96].copy_from_slice(&self.base_len.to_le_bytes());
        h[96..104].copy_from_slice(&n.to_le_bytes());
        h
    }
}

/// A delta file's header and sectors.
pub(crate) struct Delta {
    pub(crate) head: Head,
    /// Ascending by index.
    pub(crate) sectors: Vec<Sector>,
}

// TRLC-LINKS: REQ-SIM-030
/// Read and check a delta file (header, length, sector order and range).
pub(crate) fn read(p: &Path) -> Result<Delta, String> {
    let err = |m: String| format!("{}: {m}", p.display());
    let f = File::open(p).map_err(|e| err(e.to_string()))?;
    let flen = f.metadata().map_err(|e| err(e.to_string()))?.len();
    let mut r = BufReader::with_capacity(1 << 20, f);
    let mut h = [0u8; HEADER];
    r.read_exact(&mut h)
        .map_err(|_| err("not an eMMC image delta".into()))?;
    let (head, n) = Head::decode(&h, flen).map_err(err)?;
    let sectors = read_sectors(&mut r, n, head.image_len / SECTOR).map_err(err)?;
    Ok(Delta { head, sectors })
}

// TRLC-LINKS: REQ-SIM-030
/// The `n` sectors of a delta: in ascending order, all below `end`.
fn read_sectors(r: &mut impl Read, n: u64, end: u64) -> Result<Vec<Sector>, String> {
    let mut sectors: Vec<Sector> = Vec::with_capacity(n as usize);
    for _ in 0..n {
        let mut ix = [0u8; 8];
        let mut d = Box::new([0u8; 512]);
        r.read_exact(&mut ix).map_err(|e| e.to_string())?;
        r.read_exact(&mut d[..]).map_err(|e| e.to_string())?;
        let ix = u64::from_le_bytes(ix);
        if sectors.last().is_some_and(|q| ix <= q.0) || ix >= end {
            return Err(format!("sector {ix:#x} out of order or beyond the image"));
        }
        sectors.push((ix, d));
    }
    Ok(sectors)
}

// TRLC-LINKS: REQ-SIM-030
/// Write a delta file (`sectors` ascending, each differing from the base).
pub(crate) fn write<'a>(
    p: &Path,
    head: &Head,
    sectors: impl ExactSizeIterator<Item = (u64, &'a [u8; 512])>,
) -> Result<(), String> {
    let err = |e: std::io::Error| format!("{}: {e}", p.display());
    let mut w = BufWriter::with_capacity(1 << 20, File::create(p).map_err(err)?);
    w.write_all(&head.encode(sectors.len() as u64))
        .map_err(err)?;
    for (ix, d) in sectors {
        w.write_all(&ix.to_le_bytes()).map_err(err)?;
        w.write_all(d).map_err(err)?;
    }
    w.into_inner()
        .map_err(|e| err(e.into_error()))?
        .sync_all()
        .map_err(err)
}

/// An open base file and its length.
pub(crate) struct Base {
    pub(crate) file: File,
    pub(crate) len: u64,
}

impl Base {
    // TRLC-LINKS: REQ-SIM-030
    pub(crate) fn open(p: &Path) -> Result<Base, String> {
        let err = |e: std::io::Error| format!("{}: {e}", p.display());
        let file = File::open(p).map_err(err)?;
        let len = file.metadata().map_err(err)?.len();
        Ok(Base { file, len })
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Read the bytes at `off` into `buf`, zero beyond the file's end.
    fn read(&self, off: u64, buf: &mut [u8]) -> std::io::Result<()> {
        let k = self.len.saturating_sub(off).min(buf.len() as u64) as usize;
        self.file.read_exact_at(&mut buf[..k], off)?;
        buf[k..].fill(0);
        Ok(())
    }
}

// TRLC-LINKS: REQ-SIM-030
/// SHA-256 of the logical image of `image_len` bytes: the base file (zero beyond its end)
/// with the sectors replaced (ascending). Streamed: nothing is materialised.
pub(crate) fn image_sha<'a>(
    base: &Base,
    image_len: u64,
    sectors: impl IntoIterator<Item = (u64, &'a [u8; 512])>,
) -> std::io::Result<[u8; 32]> {
    const CHUNK: u64 = 1 << 20;
    let mut h = Sha256::new();
    let mut buf = vec![0u8; CHUNK as usize];
    let mut it = sectors.into_iter().peekable();
    let mut off = 0u64;
    while off < image_len {
        let k = (image_len - off).min(CHUNK);
        let b = &mut buf[..k as usize];
        base.read(off, b)?;
        while let Some((ix, d)) = it.next_if(|(ix, _)| ix * SECTOR < off + k) {
            let o = (ix * SECTOR - off) as usize;
            b[o..o + SECTOR as usize].copy_from_slice(d);
        }
        h.update(&*b);
        off += k;
    }
    Ok(h.finalize().into())
}

/// Sectors of a delta as the eMMC store takes them, by index.
pub(crate) type Layer = Arc<HashMap<u64, Box<[u8]>>>;

/// The eMMC image a run starts from (`--emmc`, `--emmc-delta`).
pub(crate) struct Input {
    /// SHA-256 of the logical image (`emmc-image:`; the write log's base).
    pub(crate) sha: Option<[u8; 32]>,
    /// Length of the logical image.
    pub(crate) len: u64,
    /// SHA-256 of the `--emmc` file itself, the base of an `--emmc-out-delta`.
    pub(crate) base_sha: Option<[u8; 32]>,
    /// With `--emmc-delta`: its sectors and the image length.
    pub(crate) layer: Option<(Layer, u64)>,
}

// TRLC-LINKS: REQ-SIM-030
/// `emmc-image: IMG sha256=HEX` for `--emmc IMG`; with `--emmc-delta D`, `emmc-image: D
/// sha256=HEX` (the logical image's hash, checked against D's header) and an `emmc-delta:`
/// line naming the base.
pub(crate) fn input(base: Option<&Path>, delta: Option<&Path>) -> Result<Input, String> {
    let Some(b) = base else {
        return Ok(Input {
            sha: None,
            len: 0,
            base_sha: None,
            layer: None,
        });
    };
    let Some(dp) = delta else {
        let h = crate::emmc_cut::sha256_file(b)?;
        let len = Base::open(b)?.len;
        crate::emmc_trace::file_read("card-hash", len);
        eprintln!("emmc-image: {} sha256={}", b.display(), hex(&h));
        return Ok(Input {
            sha: Some(h),
            len,
            base_sha: Some(h),
            layer: None,
        });
    };
    let d = read(dp)?;
    let base = Base::open(b)?;
    check_image((b, &base), (dp, &d))?;
    crate::emmc_trace::file_read("card-hash", d.head.image_len);
    let Head {
        image_sha,
        base_sha,
        image_len,
        ..
    } = d.head;
    eprintln!("emmc-image: {} sha256={}", dp.display(), hex(&image_sha));
    eprintln!(
        "emmc-delta: {} base={} base-sha256={} sectors={}",
        dp.display(),
        b.display(),
        hex(&base_sha),
        d.sectors.len()
    );
    Ok(Input {
        sha: Some(image_sha),
        len: image_len,
        base_sha: Some(base_sha),
        layer: Some((Arc::new(layer(d, &base)), image_len)),
    })
}

// TRLC-LINKS: REQ-SIM-030
/// Check that the delta `d` over this base gives the image that its header names.
fn check_image((b, base): (&Path, &Base), (dp, d): (&Path, &Delta)) -> Result<(), String> {
    if base.len != d.head.base_len {
        return Err(format!(
            "{}: {} bytes; {} was made against a base of {} bytes",
            b.display(),
            base.len,
            dp.display(),
            d.head.base_len
        ));
    }
    let secs = d.sectors.iter().map(|(i, s)| (*i, &**s));
    let sha =
        image_sha(base, d.head.image_len, secs).map_err(|e| format!("{}: {e}", b.display()))?;
    if sha != d.head.image_sha {
        return Err(format!(
            "{}: base {} plus the delta gives an image with sha256 {}, the delta names {} \
             (wrong base, its sha256 should be {})",
            dp.display(),
            b.display(),
            hex(&sha),
            hex(&d.head.image_sha),
            hex(&d.head.base_sha)
        ));
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-030
/// The sectors of `d` for the eMMC store. Bytes beyond the base file are zero in the image; the
/// store reads them as the erased value, so a non-zero erased value needs them listed.
fn layer(d: Delta, base: &Base) -> HashMap<u64, Box<[u8]>> {
    let mut layer: HashMap<u64, Box<[u8]>> = HashMap::with_capacity(d.sectors.len());
    for (i, s) in d.sectors {
        layer.insert(i, s);
    }
    if devices::emmc::EmmcConfig::new(0).erased_value != 0 {
        for i in base.len / SECTOR..d.head.image_len / SECTOR {
            layer.entry(i).or_insert_with(|| {
                let mut s = vec![0u8; SECTOR as usize];
                let _ = base.read(i * SECTOR, &mut s);
                s.into_boxed_slice()
            });
        }
    }
    layer
}

// TRLC-LINKS: REQ-SIM-030
/// The eMMC of `--emmc BASE --emmc-delta D`, for the board builder.
pub(crate) fn device(
    base: &Path,
    inp: &Input,
    emmc_sectors: u64,
) -> Result<Option<board::assemble::EmmcSource>, String> {
    let Some((layer, len)) = &inp.layer else {
        return Ok(None);
    };
    let cfg = devices::emmc::EmmcConfig::new(emmc_sectors * SECTOR);
    let image = devices::store::Layered {
        base,
        len: *len,
        blocks: layer.clone(),
    };
    let e = devices::emmc::Emmc::from_image_layered(cfg, image)
        .map_err(|e| format!("{}: {e}", base.display()))?;
    Ok(Some(board::assemble::EmmcSource::Device(Box::new(e))))
}

// TRLC-LINKS: REQ-SIM-030
/// `--emmc-out-delta OUT`: the user area as a delta against the `--emmc` base file (only the
/// sectors that differ from it); the logical image's SHA-256.
pub(crate) fn save_store(
    st: &mut devices::store::CowStore,
    (base, base_sha): (&Path, [u8; 32]),
    out: &Path,
) -> Result<[u8; 32], String> {
    if st.block_size() as u64 != SECTOR {
        return Err("--emmc-out-delta: the user area is not in 512-byte sectors".into());
    }
    let file = Base::open(base)?;
    let (len, blen) = (st.len(), file.len);
    let ioe = |e: std::io::Error| format!("{}: {e}", base.display());
    let mut sectors: Vec<Sector> = Vec::new();
    let (mut cur, mut was) = ([0u8; 512], [0u8; 512]);
    let mut check = |ix: u64, st: &mut devices::store::CowStore| -> Result<(), String> {
        st.read(ix * SECTOR, &mut cur);
        file.read(ix * SECTOR, &mut was).map_err(ioe)?;
        if cur != was {
            sectors.push((ix, Box::new(cur)));
        }
        Ok(())
    };
    let end = len / SECTOR;
    let mut cand: Vec<u64> = st.touched_blocks();
    cand.retain(|&i| i < end);
    // sectors the store does not read from the base file (beyond the part of it it uses) can
    // differ too, unless they read as zero like the delta's base beyond its end
    let seen = st.base_len().min(blen);
    if !(seen == blen && (st.fill == 0 || len <= blen)) {
        cand.extend(seen / SECTOR..end);
        cand.sort_unstable();
        cand.dedup();
    }
    for ix in cand {
        check(ix, st)?;
    }
    let secs = || sectors.iter().map(|(i, s)| (*i, &**s));
    let head = Head {
        base_sha,
        image_sha: image_sha(&file, len, secs()).map_err(ioe)?,
        image_len: len,
        base_len: blen,
    };
    crate::emmc_trace::file_read("card-out", len);
    write(out, &head, secs())?;
    Ok(head.image_sha)
}

/// `emmc-materialise` arguments.
#[derive(clap::Args, Debug)]
pub(crate) struct MaterialiseArgs {
    /// The base image the delta was made against.
    #[arg(long)]
    base: PathBuf,
    /// The delta (`run --emmc-out-delta`, `emmc-cut --out-delta`).
    #[arg(long)]
    delta: PathBuf,
    /// The full image to write (a reflink copy of the base where the file system allows).
    #[arg(long)]
    out: PathBuf,
}

// TRLC-LINKS: REQ-SIM-030
/// `emmc-materialise`: write the full image of a delta, hash the written file and check it
/// against the delta's header; prints `emmc-materialise: OUT sha256=HEX`.
pub(crate) fn materialise(a: &MaterialiseArgs) -> crate::R {
    let d = read(&a.delta)?;
    let blen = std::fs::metadata(&a.base)
        .map_err(|e| format!("{}: {e}", a.base.display()))?
        .len();
    if blen != d.head.base_len {
        return Err(format!(
            "{}: {blen} bytes; the delta was made against a base of {} bytes",
            a.base.display(),
            d.head.base_len
        ));
    }
    write_image(&a.base, &d, &a.out)?;
    let h = crate::emmc_cut::sha256_file(&a.out)?;
    println!("emmc-materialise: {} sha256={}", a.out.display(), hex(&h));
    if h != d.head.image_sha {
        return Err(format!(
            "{}: sha256 {} is not the image the delta names ({}; is {} its base, sha256 {}?)",
            a.out.display(),
            hex(&h),
            hex(&d.head.image_sha),
            a.base.display(),
            hex(&d.head.base_sha)
        ));
    }
    Ok(ExitCode::SUCCESS)
}

// TRLC-LINKS: REQ-SIM-030
/// The full image of `d` over `base`, at `out`.
pub(crate) fn write_image(base: &Path, d: &Delta, out: &Path) -> Result<(), String> {
    crate::emmc_cut::copy_base(base, out)?;
    let err = |e: std::io::Error| format!("{}: {e}", out.display());
    let f = std::fs::OpenOptions::new()
        .write(true)
        .open(out)
        .map_err(err)?;
    f.set_len(d.head.image_len).map_err(err)?;
    for (ix, s) in &d.sectors {
        f.write_all_at(&s[..], ix * SECTOR).map_err(err)?;
    }
    f.sync_all().map_err(err)
}
