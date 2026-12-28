// ENGMODEL-OWNER-UNIT: FU-DEVICES
//! Copy-on-write block store: a read-only base image file (or none) plus an in-memory overlay of
//! written blocks. The base file is never modified; `save_as` writes base + overlay to a new
//! file. Used by the eMMC partitions and the serial NOR flash.

use std::collections::HashMap;
use std::fs::File;
use std::io::{self, Write};
use std::os::unix::fs::FileExt;
use std::path::Path;
use std::sync::Arc;

/// Who reads a store.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reader {
    /// The device itself, for the board (a command, a boot, the loader's sectors).
    Device,
    /// The simulator, for the purpose that the word names.
    Sim(&'static str),
}

/// Blocks that the simulator read, one after the other.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SimRead {
    pub what: &'static str,
    pub first: u64,
    pub end: u64,
}

/// Every read of a store since the account was last taken.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ReadLog {
    /// Blocks that the device read.
    pub device: u64,
    pub sim: Vec<SimRead>,
}

/// Clone gives an independent snapshot: the read-only base file is shared, the overlay of
/// written blocks is copied.
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct CowStore {
    #[cfg_attr(feature = "snapshot", serde(skip))]
    base: Option<Arc<File>>,
    /// Read-only blocks layered over the base file (an image delta): part of the base, not
    /// written by the run; shared by snapshots like the file.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    layer: Option<Arc<HashMap<u64, Box<[u8]>>>>,
    base_len: u64,
    len: u64,
    block: usize,
    /// Value of bytes not present in the base image (beyond its end, or no image).
    pub fill: u8,
    #[cfg_attr(
        feature = "snapshot",
        serde(serialize_with = "sim_core::snap::sorted_map")
    )]
    over: HashMap<u64, Box<[u8]>>,
    /// Who reads now, and the account of the reads, if it is kept.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    reads: Option<(Reader, ReadLog)>,
}

/// An image given as a base file plus a delta.
#[derive(Clone, Debug)]
pub struct Layered<'a> {
    /// The base file.
    pub base: &'a Path,
    /// Bytes of the image: the base is read up to here, the rest reads as erased.
    pub len: u64,
    /// The blocks that replace the base's, by index.
    pub blocks: Arc<HashMap<u64, Box<[u8]>>>,
}

impl CowStore {
    // TRLC-LINKS: REQ-SIM-030
    /// An empty store of `len` bytes reading as `fill`.
    pub fn in_memory(len: u64, block: usize, fill: u8) -> Self {
        CowStore {
            base: None,
            layer: None,
            base_len: 0,
            len,
            block,
            fill,
            over: HashMap::new(),
            reads: None,
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    /// A store backed by `path` (opened read-only). `len` = logical size; None = file size.
    /// Bytes beyond the end of the file read as `fill`.
    pub fn from_file(
        path: &Path,
        len: Option<u64>,
        (block, fill): (usize, u8),
    ) -> io::Result<Self> {
        let f = File::open(path)?;
        let base_len = f.metadata()?.len();
        Ok(CowStore {
            base: Some(Arc::new(f)),
            layer: None,
            base_len,
            len: len.unwrap_or(base_len),
            block,
            fill,
            over: HashMap::new(),
            reads: None,
        })
    }

    // TRLC-LINKS: REQ-SIM-030
    /// A store of `len` bytes that holds a layered image.
    pub fn from_file_layered(
        image: Layered<'_>,
        len: u64,
        (block, fill): (usize, u8),
    ) -> io::Result<Self> {
        let mut s = Self::from_file(image.base, Some(len), (block, fill))?;
        s.base_len = s.base_len.min(image.len);
        s.layer = Some(image.blocks);
        Ok(s)
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Blocks that may differ from the base file: those of the layer and those written, in
    /// ascending order.
    pub fn touched_blocks(&self) -> Vec<u64> {
        let mut v: Vec<u64> = self.over.keys().copied().collect();
        if let Some(l) = &self.layer {
            v.extend(l.keys().copied().filter(|k| !self.over.contains_key(k)));
        }
        v.sort_unstable();
        v
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Bytes of the base file the store reads (beyond them it reads `fill`).
    pub fn base_len(&self) -> u64 {
        self.base_len
    }

    // TRLC-LINKS: REQ-SIM-030
    /// A store whose base contents are `data` (kept in the overlay); for tests and small images.
    /// `layout` is (block size, erased byte value).
    pub fn from_bytes(data: &[u8], len: u64, layout: (usize, u8)) -> Self {
        let (block, fill) = layout;
        let mut s = Self::in_memory(len, block, fill);
        s.write(0, &data[..data.len().min(len as usize)]);
        s.over.retain(|_, b| b.iter().any(|&x| x != fill));
        s
    }

    // TRLC-LINKS: REQ-SIM-042
    /// Keep an account of every read from now on, those that follow being `reader`'s; None: none.
    pub fn account_reads(&mut self, reader: Option<Reader>) {
        self.reads = reader.map(|r| (r, ReadLog::default()));
    }

    // TRLC-LINKS: REQ-SIM-042
    /// The reads that follow are for `reader`; who it was before.
    pub fn set_reader(&mut self, reader: Reader) -> Reader {
        let now = self.reads.as_mut().map(|r| &mut r.0);
        now.map_or(reader, |r| std::mem::replace(r, reader))
    }

    // TRLC-LINKS: REQ-SIM-042
    /// The reads since the last call.
    pub fn take_reads(&mut self) -> ReadLog {
        let log = self.reads.as_mut().map(|r| &mut r.1);
        log.map(std::mem::take).unwrap_or_default()
    }

    // TRLC-LINKS: REQ-SIM-042
    fn note_read(&mut self, off: u64, len: usize) {
        let Some((reader, log)) = self.reads.as_mut().filter(|_| len > 0) else {
            return;
        };
        let bs = self.block as u64;
        let (first, end) = (off / bs, (off + len as u64).div_ceil(bs));
        let what = match *reader {
            Reader::Device => {
                log.device += end - first;
                return;
            }
            Reader::Sim(what) => what,
        };
        match log.sim.last_mut() {
            Some(l) if l.what == what && (l.first..=l.end).contains(&first) => {
                l.end = l.end.max(end)
            }
            _ => log.sim.push(SimRead { what, first, end }),
        }
    }

    // TRLC-LINKS: REQ-SIM-042
    /// The written blocks go somewhere as a whole (a snapshot, an overlay file).
    pub fn note_written_read(&mut self) {
        let mut keys: Vec<_> = self.over.keys().copied().collect();
        keys.sort_unstable();
        for k in keys {
            self.note_read(k * self.block as u64, self.block);
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    pub fn len(&self) -> u64 {
        self.len
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn block_size(&self) -> usize {
        self.block
    }
    // TRLC-LINKS: REQ-SIM-018
    /// Number of blocks held in the overlay (written since load).
    pub fn dirty_blocks(&self) -> usize {
        self.over.len()
    }

    // TRLC-LINKS: REQ-SIM-018
    fn load_block(&mut self, n: u64) -> Box<[u8]> {
        if let Some(b) = self.layer.as_ref().and_then(|l| l.get(&n)) {
            return b.clone();
        }
        let mut b = vec![self.fill; self.block].into_boxed_slice();
        let start = n * self.block as u64;
        if let Some(f) = self.base.as_ref() {
            if start < self.base_len {
                let k = ((self.base_len - start) as usize).min(self.block);
                // A read error of the base image is a host I/O failure, not card behaviour.
                // Positional reads keep the shared file handle stateless (snapshots).
                f.read_exact_at(&mut b[..k], start)
                    .expect("read base image");
            }
        }
        b
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Read whole blocks from block `n` on, as many as are neither layered nor written, in one
    /// go; the bytes read.
    fn read_plain(&self, n: u64, buf: &mut [u8]) -> usize {
        let bs = self.block as u64;
        let has = |m: &HashMap<u64, Box<[u8]>>, k| m.contains_key(&k);
        let plain = |k| !has(&self.over, k) && !self.layer.as_ref().is_some_and(|l| has(l, k));
        let most = (self.len.saturating_sub(n * bs) / bs).min(buf.len() as u64 / bs);
        let count = (n..n + most).take_while(|&k| plain(k)).count();
        let (buf, start) = (&mut buf[..count * self.block], n * bs);
        let k = usize::try_from(self.base_len.saturating_sub(start)).unwrap_or(usize::MAX);
        let k = k.min(buf.len());
        if let Some(f) = self.base.as_ref().filter(|_| k > 0) {
            f.read_exact_at(&mut buf[..k], start)
                .expect("read base image");
        }
        let k = if self.base.is_some() { k } else { 0 };
        buf[k..].fill(self.fill);
        buf.len()
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Read bytes; the range must lie within `len` (bytes beyond read as `fill`).
    pub fn read(&mut self, off: u64, buf: &mut [u8]) {
        self.note_read(off, buf.len());
        let bs = self.block as u64;
        let mut pos = 0usize;
        while pos < buf.len() {
            let a = off + pos as u64;
            let n = a / bs;
            let o = (a % bs) as usize;
            let k = (self.block - o).min(buf.len() - pos);
            if a >= self.len {
                buf[pos..].fill(self.fill);
                return;
            }
            if o == 0 && buf.len() - pos > self.block {
                let done = self.read_plain(n, &mut buf[pos..]);
                pos += done;
                if done > 0 {
                    continue;
                }
            }
            if let Some(b) = self.over.get(&n) {
                buf[pos..pos + k].copy_from_slice(&b[o..o + k]);
            } else {
                let b = self.load_block(n);
                buf[pos..pos + k].copy_from_slice(&b[o..o + k]);
            }
            pos += k;
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    fn block_mut(&mut self, n: u64) -> &mut [u8] {
        if !self.over.contains_key(&n) {
            let b = self.load_block(n);
            self.over.insert(n, b);
        }
        self.over.get_mut(&n).unwrap()
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Apply `f(old, new) -> stored` per byte (plain write: `|_, n| n`; NOR program: `|o, n| o & n`).
    pub fn modify(&mut self, off: u64, data: &[u8], f: impl Fn(u8, u8) -> u8) {
        let bs = self.block as u64;
        let mut pos = 0usize;
        while pos < data.len() {
            let a = off + pos as u64;
            if a >= self.len {
                return;
            }
            let o = (a % bs) as usize;
            let k = (self.block - o).min(data.len() - pos);
            let b = self.block_mut(a / bs);
            for i in 0..k {
                b[o + i] = f(b[o + i], data[pos + i]);
            }
            pos += k;
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    pub fn write(&mut self, off: u64, data: &[u8]) {
        self.modify(off, data, |_, n| n);
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Set `n` bytes at `off` to `value` (erase).
    pub fn fill_range(&mut self, off: u64, n: u64, value: u8) {
        let bs = self.block as u64;
        let end = (off + n).min(self.len);
        let mut a = off;
        while a < end {
            let o = a % bs;
            let k = (bs - o).min(end - a);
            if self.erases_block((o, k), value) {
                self.over.remove(&(a / bs));
            } else {
                let b = self.block_mut(a / bs);
                b[o as usize..(o + k) as usize].fill(value);
            }
            a += k;
        }
    }

    // TRLC-LINKS: REQ-SIM-018
    /// Filling the whole block (offset `o`, `k` bytes) of an in-memory store with the fill
    /// value just drops its overlay.
    fn erases_block(&self, (o, k): (u64, u64), value: u8) -> bool {
        let whole = o == 0 && k == self.block as u64;
        whole && self.base.is_none() && value == self.fill
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Write the whole logical contents (base + overlay) to a new file.
    pub fn save_as(&mut self, path: &Path) -> io::Result<()> {
        let mut f = File::create(path)?;
        let mut buf = vec![0u8; self.block];
        let blocks = self.len.div_ceil(self.block as u64);
        for n in 0..blocks {
            let k = ((self.len - n * self.block as u64) as usize).min(self.block);
            self.read(n * self.block as u64, &mut buf[..k]);
            f.write_all(&buf[..k])?;
        }
        f.flush()
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Write only the overlay: for each dirty block, an 8-byte little-endian block number
    /// followed by the block. Compact for large images.
    pub fn save_overlay(&mut self, path: &Path) -> io::Result<()> {
        self.note_written_read();
        let mut f = File::create(path)?;
        let mut keys: Vec<_> = self.over.keys().copied().collect();
        keys.sort_unstable();
        for k in keys {
            f.write_all(&k.to_le_bytes())?;
            f.write_all(&self.over[&k])?;
        }
        f.flush()
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Load an overlay written by `save_overlay` on top of the current contents.
    pub fn load_overlay(&mut self, path: &Path) -> io::Result<()> {
        let data = std::fs::read(path)?;
        let rec = 8 + self.block;
        if data.len() % rec != 0 {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "overlay size"));
        }
        for r in data.chunks(rec) {
            let n = u64::from_le_bytes(r[..8].try_into().unwrap());
            self.over.insert(n, r[8..].to_vec().into_boxed_slice());
        }
        Ok(())
    }
}

#[cfg(feature = "snapshot")]
impl CowStore {
    // TRLC-LINKS: REQ-SIM-020
    /// After a snapshot load: take the base image file from the live store (it is not saved).
    pub fn snapshot_rebase(&mut self, live: &CowStore) {
        self.base = live.base.clone();
        self.layer = live.layer.clone();
        self.reads = live.reads.clone();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmp(name: &str) -> std::path::PathBuf {
        let d = std::env::temp_dir().join(format!("devices-store-test-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        d.join(name)
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn cow_over_file() {
        let p = tmp("base.img");
        std::fs::write(&p, (0..1000u32).map(|i| i as u8).collect::<Vec<_>>()).unwrap();
        let mut s = CowStore::from_file(&p, Some(2048), (512, 0xEE)).unwrap();
        let mut b = [0u8; 4];
        s.read(510, &mut b);
        assert_eq!(b, [254, 255, 0, 1]);
        s.read(998, &mut b);
        assert_eq!(b, [230, 231, 0xEE, 0xEE]);
        s.write(511, &[9, 9]);
        s.read(510, &mut b);
        assert_eq!(b, [254, 9, 9, 1]);
        assert_eq!(s.dirty_blocks(), 2);
        // a long read is the same as one of each byte
        let (mut long, mut each) = ([0; 3000], [0; 3000]);
        s.read(100, &mut long);
        for (i, b) in each.iter_mut().enumerate() {
            s.read(100 + i as u64, std::slice::from_mut(b));
        }
        assert_eq!(long, each);
        // base unchanged
        assert_eq!(std::fs::read(&p).unwrap()[511], 255);
        let out = tmp("out.img");
        s.save_as(&out).unwrap();
        let o = std::fs::read(&out).unwrap();
        assert_eq!(o.len(), 2048);
        assert_eq!((o[511], o[512], o[999], o[1000]), (9, 9, 231, 0xEE));
        let ov = tmp("ov.bin");
        s.save_overlay(&ov).unwrap();
        let mut s2 = CowStore::from_file(&p, Some(2048), (512, 0xEE)).unwrap();
        s2.load_overlay(&ov).unwrap();
        s2.read(510, &mut b);
        assert_eq!(b, [254, 9, 9, 1]);
    }

    // TRLC-LINKS: REQ-SIM-018
    #[test]
    fn modify_and_fill() {
        let mut s = CowStore::in_memory(8192, 4096, 0xFF);
        s.modify(10, &[0xF0, 0x0F], |o, n| o & n);
        s.modify(10, &[0x3C, 0xFF], |o, n| o & n);
        let mut b = [0u8; 2];
        s.read(10, &mut b);
        assert_eq!(b, [0x30, 0x0F]);
        s.fill_range(0, 4096, 0xFF);
        assert_eq!(s.dirty_blocks(), 0);
        s.read(10, &mut b);
        assert_eq!(b, [0xFF, 0xFF]);
    }
}

#[cfg(test)]
mod account_tests {
    use super::*;
    // TRLC-LINKS: REQ-SIM-042
    #[test]
    fn every_read_is_in_the_account() {
        let mut s = CowStore::in_memory(1 << 20, 512, 0);
        s.read(0, &mut [0; 512]);
        assert_eq!(s.take_reads(), ReadLog::default());
        s.account_reads(Some(Reader::Sim("a")));
        s.read(512, &mut [0; 600]);
        s.read(1536, &mut [0; 512]);
        assert_eq!(s.set_reader(Reader::Device), Reader::Sim("a"));
        s.read(0, &mut [0; 1024]);
        s.set_reader(Reader::Sim("b"));
        s.write(5120, &[1; 512]);
        let p = std::env::temp_dir().join(format!("devices-account-{}", std::process::id()));
        s.save_overlay(&p).unwrap();
        std::fs::remove_file(&p).unwrap();
        s.save_as(Path::new("/dev/null")).unwrap();
        let r = |what, first, end| SimRead { what, first, end };
        let l = s.take_reads();
        assert_eq!(l.device, 2);
        assert_eq!(l.sim, [r("a", 1, 4), r("b", 10, 11), r("b", 0, 2048)]);
        assert_eq!(s.take_reads(), ReadLog::default());
    }
}

#[cfg(test)]
mod clone_tests {
    use super::*;
    // TRLC-LINKS: REQ-SIM-020
    #[test]
    fn clone_is_an_independent_snapshot() {
        let mut a = CowStore::in_memory(4096, 512, 0xFF);
        a.write(0, &[1, 2, 3]);
        let mut b = a.clone();
        b.write(0, &[9]);
        let mut x = [0u8; 3];
        a.read(0, &mut x);
        assert_eq!(x, [1, 2, 3]);
        b.read(0, &mut x);
        assert_eq!(x, [9, 2, 3]);
    }
}
