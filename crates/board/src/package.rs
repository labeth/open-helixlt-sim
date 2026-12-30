// ENGMODEL-OWNER-UNIT: FU-BOARD
//! Update package reader (open-helixlt spec 01): IFF container, zlib archive, records.
//!
//! The simulator never ships a package; the user supplies one they own. This module only
//! unpacks it so that its records can be placed on the simulated eMMC (spec 09 §2.1).

use md5::{Digest, Md5};
use std::fmt;
use std::io::Read;

/// Form type of the outer IFF chunk (spec 01 §1).
pub const FORM_TYPE: [u8; 4] = *b"L6FF";
/// Archive magic (spec 01 §3).
pub const ARCHIVE_MAGIC: [u8; 4] = *b"L6IA";
/// Storage header magic, record header offset 0x24 (spec 01 §4, spec 09 §2.1).
pub const STORAGE_MAGIC: u32 = 0x5611_2603;
/// Record header length (spec 01 §4).
pub const RECORD_HEADER: usize = 0x224;
/// Archive header length (spec 01 §3).
pub const ARCHIVE_HEADER: usize = 0x18;

#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum PackageError {
    Truncated(&'static str),
    BadMagic(&'static str),
    Inflate(String),
    SizeMismatch {
        stated: u32,
        actual: usize,
    },
    Md5Mismatch,
    RecordCrc {
        index: u32,
    },
    RecordSize {
        index: u32,
    },
    VersionMismatch {
        index: u32,
        version: u32,
        first: u32,
    },
    TrailingBytes(usize),
}

impl fmt::Display for PackageError {
    // TRLC-LINKS: REQ-SIM-030
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{self:?}")
    }
}
impl std::error::Error for PackageError {}

/// One record (spec 01 §4) with its image in the in-memory (word-swapped, little-endian) form.
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Record {
    pub index: u32,
    pub version: u32,
    pub kind: u32,
    /// CRC-32 of `image` as stored in the record header (spec 01 §6).
    pub crc: u32,
    /// Image as the processors use it (after the word swap of spec 01 §4).
    pub image: Vec<u8>,
}

impl fmt::Debug for Record {
    // TRLC-LINKS: REQ-SIM-030
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "Record {{ index: {}, version: {:#010x}, kind: {}, crc: {:#010x}, size: {:#x} }}",
            self.index,
            self.version,
            self.kind,
            self.crc,
            self.image.len()
        )
    }
}

impl Record {
    // TRLC-LINKS: REQ-SIM-030
    /// The 16-byte storage header the unit keeps in front of the image (spec 09 §2.1).
    pub fn storage_header(&self) -> [u8; 16] {
        let mut h = [0u8; 16];
        h[0..4].copy_from_slice(&STORAGE_MAGIC.to_le_bytes());
        h[4..8].copy_from_slice(&self.version.to_le_bytes());
        h[8..12].copy_from_slice(&self.crc.to_le_bytes());
        h[12..16].copy_from_slice(&(self.image.len() as u32).to_le_bytes());
        h
    }
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Package {
    pub records: Vec<Record>,
}

// TRLC-LINKS: REQ-SIM-030
fn be32(b: &[u8], o: usize) -> Option<u32> {
    b.get(o..o + 4)
        .map(|s| u32::from_be_bytes(s.try_into().unwrap()))
}

// TRLC-LINKS: REQ-SIM-030
/// Swap the four bytes of every 32-bit word (spec 01 §4, "Byte order of images").
pub fn word_swap(data: &[u8]) -> Vec<u8> {
    let mut out = data.to_vec();
    for w in out.chunks_exact_mut(4) {
        w.reverse();
    }
    out
}

// TRLC-LINKS: REQ-SIM-030
/// Outer IFF container magic and form type (spec 01 §1).
fn check_form(file: &[u8]) -> Result<(), PackageError> {
    if file.get(0..4) != Some(b"FORM") {
        return Err(PackageError::BadMagic("FORM"));
    }
    if file.get(8..12) != Some(&FORM_TYPE[..]) {
        return Err(PackageError::BadMagic("form type"));
    }
    Ok(())
}

/// The chunk bodies of the outer container a reader needs (spec 01 §1).
#[derive(Default)]
struct FormChunks<'a> {
    head: Option<&'a [u8]>,
    dinf: Option<&'a [u8]>,
    data: Option<&'a [u8]>,
}

impl<'a> FormChunks<'a> {
    // TRLC-LINKS: REQ-SIM-030
    /// Walk the chunks after the form type; the last of each id wins.
    fn scan(file: &'a [u8]) -> Result<Self, PackageError> {
        let mut c = FormChunks::default();
        let mut o = 12;
        while o + 8 <= file.len() {
            let len = be32(file, o + 4).unwrap() as usize;
            let body = file
                .get(o + 8..o + 8 + len)
                .ok_or(PackageError::Truncated("chunk"))?;
            c.put(&file[o..o + 4], body);
            // An odd body is padded, except that the last chunk may lack its pad (§1).
            o += 8 + len + (len & 1);
        }
        Ok(c)
    }

    // TRLC-LINKS: REQ-SIM-030
    fn put(&mut self, id: &[u8], body: &'a [u8]) {
        match id {
            b"HEAD" => self.head = Some(body),
            b"dinf" => self.dinf = Some(body),
            b"data" => self.data = Some(body),
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    /// HEAD and data bodies; HEAD, dinf and data must be present and HEAD long enough.
    fn required(self) -> Result<(&'a [u8], &'a [u8]), PackageError> {
        let head = self.head.ok_or(PackageError::Truncated("HEAD"))?;
        self.dinf.ok_or(PackageError::Truncated("dinf"))?;
        let data = self.data.ok_or(PackageError::Truncated("data"))?;
        if head.len() < 0x24 {
            return Err(PackageError::Truncated("HEAD body"));
        }
        Ok((head, data))
    }
}

// TRLC-LINKS: REQ-SIM-030
/// §2: inflate the data chunk and check the stated size and the MD5 of the archive.
fn inflate_checked(head: &[u8], data: &[u8]) -> Result<Vec<u8>, PackageError> {
    let stated = be32(head, 0x10).unwrap();
    let mut archive = Vec::with_capacity(stated as usize);
    flate2::read::ZlibDecoder::new(data)
        .read_to_end(&mut archive)
        .map_err(|e| PackageError::Inflate(e.to_string()))?;
    if archive.len() != stated as usize {
        return Err(PackageError::SizeMismatch {
            stated,
            actual: archive.len(),
        });
    }
    let md5 = Md5::digest(&archive);
    if md5[..] != head[0x14..0x24] {
        return Err(PackageError::Md5Mismatch);
    }
    Ok(archive)
}

// TRLC-LINKS: REQ-SIM-030
/// One record at offset `o` of the archive (spec 01 §4) and the offset after it.
fn parse_record(a: &[u8], o: usize) -> Result<(Record, usize), PackageError> {
    let h = a
        .get(o..o + RECORD_HEADER)
        .ok_or(PackageError::Truncated("record header"))?;
    let index = be32(h, 0).unwrap();
    if be32(h, 0x24).unwrap() != STORAGE_MAGIC {
        return Err(PackageError::BadMagic("storage header"));
    }
    let crc = be32(h, 0x2C).unwrap();
    let size = be32(h, 0x30).unwrap() as usize;
    if !size.is_multiple_of(4) {
        return Err(PackageError::RecordSize { index });
    }
    let stored = a
        .get(o + RECORD_HEADER..o + RECORD_HEADER + size)
        .ok_or(PackageError::Truncated("record image"))?;
    let image = word_swap(stored);
    // §6: CRC over the image after the swap
    if crc32fast::hash(&image) != crc {
        return Err(PackageError::RecordCrc { index });
    }
    let record = Record {
        index,
        version: be32(h, 4).unwrap(),
        kind: be32(h, 8).unwrap(),
        crc,
        image,
    };
    Ok((record, o + RECORD_HEADER + size))
}

// TRLC-LINKS: REQ-SIM-030
/// §5: the version fields of all records must agree with the first.
fn check_versions(records: &[Record]) -> Result<(), PackageError> {
    let Some(first) = records.first().map(|r| r.version) else {
        return Ok(());
    };
    match records.iter().find(|r| r.version != first) {
        Some(r) => Err(PackageError::VersionMismatch {
            index: r.index,
            version: r.version,
            first,
        }),
        None => Ok(()),
    }
}

// TRLC-LINKS: REQ-SIM-030
/// Record header of `r` as a writer emits it (spec 01 §4), big-endian fields.
fn record_header(r: &Record) -> Vec<u8> {
    let mut h = vec![0u8; RECORD_HEADER];
    let fields = [
        (0, r.index),
        (4, r.version),
        (8, r.kind),
        (0xC, 4),
        (0x10, (r.image.len() as u32 + 0x200) / 4),
        (0x24, STORAGE_MAGIC),
        (0x28, r.version),
        (0x2C, crc32fast::hash(&r.image)),
        (0x30, r.image.len() as u32),
    ];
    for (o, v) in fields {
        h[o..o + 4].copy_from_slice(&v.to_be_bytes());
    }
    h
}

// TRLC-LINKS: REQ-SIM-030
/// HEAD chunk body (spec 01 §2): fixed words, archive size, MD5 of the archive, 16 zero bytes.
fn head_body(archive: &[u8]) -> Vec<u8> {
    let mut head = Vec::new();
    for v in [0x0001_0000u32, 0x0201_0100, 0, 1, archive.len() as u32] {
        head.extend_from_slice(&v.to_be_bytes());
    }
    head.extend_from_slice(&Md5::digest(archive));
    head.extend_from_slice(&[0; 16]);
    head
}

// TRLC-LINKS: REQ-SIM-030
/// dinf chunk body (spec 01 §2).
fn dinf_body(archive: &[u8]) -> Vec<u8> {
    let mut dinf = Vec::new();
    for v in [0u32, 0x0201_0100, 0, archive.len() as u32] {
        dinf.extend_from_slice(&v.to_be_bytes());
    }
    dinf
}

// TRLC-LINKS: REQ-SIM-030
/// The outer IFF file (spec 01 §1): FORM, size, form type, then HEAD, dinf and data chunks;
/// odd bodies are padded except the last.
fn iff_file(head: &[u8], dinf: &[u8], data: &[u8]) -> Vec<u8> {
    let mut f = Vec::new();
    f.extend_from_slice(b"FORM");
    f.extend_from_slice(&[0; 4]);
    f.extend_from_slice(&FORM_TYPE);
    for (id, body, last) in [
        (b"HEAD", head, false),
        (b"dinf", dinf, false),
        (b"data", data, true),
    ] {
        f.extend_from_slice(id);
        f.extend_from_slice(&(body.len() as u32).to_be_bytes());
        f.extend_from_slice(body);
        if body.len() & 1 == 1 && !last {
            f.push(0);
        }
    }
    let n = (f.len() - 8) as u32;
    f[4..8].copy_from_slice(&n.to_be_bytes());
    f
}

impl Package {
    // TRLC-LINKS: REQ-SIM-030
    /// Parse a package file. Checks every rule spec 01 states for a reader.
    pub fn parse(file: &[u8]) -> Result<Package, PackageError> {
        // §1 outer container
        check_form(file)?;
        let (head, data) = FormChunks::scan(file)?.required()?;
        Self::parse_archive(&inflate_checked(head, data)?)
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Parse an HX Stomp package file: like [`Package::parse`], but reads the entry count from
    /// L6IA header word +0x14 and ignores any trailing updater image after the last record.
    pub fn parse_stomp(file: &[u8]) -> Result<Package, PackageError> {
        check_form(file)?;
        let (head, data) = FormChunks::scan(file)?.required()?;
        Self::parse_archive_stomp(&inflate_checked(head, data)?)
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Parse an HX Stomp inflated L6IA archive, stopping after the header's record count so a
    /// trailing updater image after the records is ignored.
    pub fn parse_archive_stomp(a: &[u8]) -> Result<Package, PackageError> {
        if a.get(0..4) != Some(&ARCHIVE_MAGIC[..]) {
            return Err(PackageError::BadMagic("archive"));
        }
        let count = be32(a, 0x14).ok_or(PackageError::Truncated("archive header"))? as usize;
        let mut o = ARCHIVE_HEADER;
        let mut records = Vec::with_capacity(count);
        for _ in 0..count {
            let (record, next) = parse_record(a, o)?;
            records.push(record);
            o = next;
        }
        Ok(Package { records })
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Parse the inflated archive (spec 01 §3, §4).
    pub fn parse_archive(a: &[u8]) -> Result<Package, PackageError> {
        if a.get(0..4) != Some(&ARCHIVE_MAGIC[..]) {
            return Err(PackageError::BadMagic("archive"));
        }
        let mut o = ARCHIVE_HEADER;
        let mut records = Vec::new();
        while o < a.len() {
            let (record, next) = parse_record(a, o)?;
            records.push(record);
            o = next;
        }
        if o != a.len() {
            return Err(PackageError::TrailingBytes(o - a.len()));
        }
        check_versions(&records)?;
        Ok(Package { records })
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Record by index (spec 01 §5: identify by index, not by position).
    pub fn record(&self, index: u32) -> Option<&Record> {
        self.records.iter().find(|r| r.index == index)
    }

    // TRLC-LINKS: REQ-SIM-030
    /// Build a package file from records (used by tests and by tools that repackage own images).
    /// Compression is zlib default; spec 01 §1 accepts any valid stream.
    pub fn write(&self) -> Vec<u8> {
        let mut archive = Vec::new();
        archive.extend_from_slice(&ARCHIVE_MAGIC);
        for v in [2u32, 1, 1, 0x40, 0x10] {
            archive.extend_from_slice(&v.to_be_bytes());
        }
        for r in &self.records {
            archive.extend_from_slice(&record_header(r));
            archive.extend_from_slice(&word_swap(&r.image));
        }
        let mut z = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::default());
        std::io::Write::write_all(&mut z, &archive).unwrap();
        let data = z.finish().unwrap();
        iff_file(&head_body(&archive), &dinf_body(&archive), &data)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rec(index: u32, kind: u32, n: usize) -> Record {
        let image: Vec<u8> = (0..n).map(|i| (i * 7 + index as usize) as u8).collect();
        Record {
            index,
            version: 0x0100_0000,
            kind,
            crc: crc32fast::hash(&image),
            image,
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    #[test]
    fn round_trip_and_checks() {
        let p = Package {
            records: vec![rec(0, 2, 64), rec(1, 3, 64), rec(2, 6, 12)],
        };
        let f = p.write();
        let q = Package::parse(&f).unwrap();
        assert_eq!(q.records.len(), 3);
        assert_eq!(q.record(2).unwrap().image, p.records[2].image);
        // corrupt the MD5
        let mut g = f.clone();
        g[0x0C + 8 + 0x14] ^= 1;
        assert_eq!(Package::parse(&g).unwrap_err(), PackageError::Md5Mismatch);
    }

    // TRLC-LINKS: REQ-SIM-030
    #[test]
    fn version_mismatch_rejected() {
        let mut r1 = rec(1, 3, 8);
        r1.version = 0x0200_0000;
        let p = Package {
            records: vec![rec(0, 2, 8), r1],
        };
        assert!(matches!(
            Package::parse(&p.write()),
            Err(PackageError::VersionMismatch { .. })
        ));
    }

    // TRLC-LINKS: REQ-SIM-030
    #[test]
    fn parse_stomp_ignores_trailing_updater() {
        let p = Package {
            records: vec![rec(0, 2, 32), rec(2, 6, 16)],
        };
        let mut archive = Vec::new();
        archive.extend_from_slice(&ARCHIVE_MAGIC);
        for v in [2u32, 1, 1, 0x40, 2] {
            archive.extend_from_slice(&v.to_be_bytes());
        }
        for r in &p.records {
            archive.extend_from_slice(&record_header(r));
            archive.extend_from_slice(&word_swap(&r.image));
        }
        // Append simulated trailing updater bytes after the last L6IA record
        archive.extend_from_slice(&[0x55u8; 64]);
        let mut z = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::default());
        std::io::Write::write_all(&mut z, &archive).unwrap();
        let data = z.finish().unwrap();
        let file = iff_file(&head_body(&archive), &dinf_body(&archive), &data);
        let q = Package::parse_stomp(&file).unwrap();
        assert_eq!(q.records.len(), 2);
        assert_eq!(q.record(2).unwrap().image, p.records[1].image);
    }

    // TRLC-LINKS: REQ-SIM-030
    #[test]
    fn storage_header_layout() {
        let r = rec(3, 6, 16);
        let h = r.storage_header();
        assert_eq!(
            u32::from_le_bytes(h[0..4].try_into().unwrap()),
            STORAGE_MAGIC
        );
        assert_eq!(u32::from_le_bytes(h[12..16].try_into().unwrap()), 16);
    }
}
