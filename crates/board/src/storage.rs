// ENGMODEL-OWNER-UNIT: FU-BOARD
//! eMMC contents in the factory layout of open-helixlt spec 09 §2: one partition per package
//! record (a header sector with the 16-byte storage header, then the image), fixed sector map,
//! no partition table. User-data volumes (§2.2) are left erased, which the firmware treats as
//! empty slots (§3).

use crate::package::{Package, Record, STORAGE_MAGIC};
use devices::store::CowStore;

pub const SECTOR: usize = 512;

/// Spec 09 §2.1: (record, header sector, capacity of the data area in sectors). The data area
/// starts at header + 1.
pub const PARTITIONS: [(u32, u32, u32); 16] = [
    (0, 0x000000, 0x4001),
    (1, 0x004003, 0x4001),
    (2, 0x008006, 0x0400),
    (3, 0x008809, 0x0080),
    (4, 0x00890C, 0x0800),
    (5, 0x00910F, 0x7BF8),
    (8, 0x0130E8, 0x0080),
    (9, 0x01327B, 0x6000),
    (6, 0x01CFBC, 0x0020),
    (7, 0x01CFFD, 0x0040),
    (10, 0x11F5C8, 0x1202),
    (13, 0x1207CB, 0x00A0),
    (12, 0x12086C, 0x00A0),
    (11, 0x12090C, 0x80400),
    (14, 0x1A134D, 0x80400),
    (15, 0x2A3C06, 0x113A00),
];

/// Highest sector the map uses + 1 (record 15's data area end, spec 09 §1 "at least 0x3B7607").
pub const MIN_SECTORS: u64 = 0x2A3C07 + 0x113A00;

/// Default capacity of the simulated device: 0x760000 sectors (3.69 GiB). It must be at least
/// 2 GiB so that a firmware using the sector/byte addressing rule of the JEDEC standard (sector
/// addressing above 2 GiB, JESD84-B50 §6.6.4 / OCR bit 30) uses sector addresses.
pub const DEFAULT_SECTORS: u64 = 0x76_0000;

// TRLC-LINKS: REQ-SIM-030
pub fn partition(record: u32) -> Option<(u32, u32)> {
    PARTITIONS
        .iter()
        .find(|p| p.0 == record)
        .map(|p| (p.1, p.2))
}

#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum StorageError {
    UnknownRecord(u32),
    TooLarge {
        record: u32,
        size: usize,
        capacity: u32,
    },
    ImageTooSmall,
    /// A factory record is not the MessagePack array of slot files spec 09 §5-§8 describe.
    BadFactoryRecord(u32),
}

// TRLC-LINKS: REQ-SIM-030
/// Write one record into its partition through `write(byte offset, data)`.
pub fn place_record(write: &mut dyn FnMut(u64, &[u8]), r: &Record) -> Result<(), StorageError> {
    let (hdr, cap) = partition(r.index).ok_or(StorageError::UnknownRecord(r.index))?;
    if r.image.len() > cap as usize * SECTOR {
        return Err(StorageError::TooLarge {
            record: r.index,
            size: r.image.len(),
            capacity: cap,
        });
    }
    let mut h = [0u8; SECTOR];
    h[..16].copy_from_slice(&r.storage_header());
    write(hdr as u64 * SECTOR as u64, &h);
    // The image padded with zero to whole sectors, as sector writes of it would leave it.
    let mut d = r.image.clone();
    d.resize(d.len().div_ceil(SECTOR) * SECTOR, 0);
    write((hdr as u64 + 1) * SECTOR as u64, &d);
    Ok(())
}

// TRLC-LINKS: REQ-SIM-030
/// Build a device of `sectors` sectors (copy-on-write, erased bytes 0x00 = the JEDEC erased
/// state that EXT_CSD ERASED_MEM_CONT = 0 reports) holding every record of the package.
pub fn build_store(pkg: &Package, sectors: u64) -> Result<CowStore, StorageError> {
    if sectors < MIN_SECTORS {
        return Err(StorageError::ImageTooSmall);
    }
    let mut st = CowStore::in_memory(sectors * SECTOR as u64, SECTOR, 0);
    for r in &pkg.records {
        place_record(&mut |o, d| st.write(o, d), r)?;
    }
    Ok(st)
}

/// User-data volumes and the factory record each is reset from (spec 09 §2.2): (record, first
/// sector, sectors per slot, slots).
pub const FACTORY_VOLUMES: [(u32, u32, u32, u32); 5] = [
    (10, 0x01DA80, 36, 128),   // IR table
    (13, 0x01EC82, 20, 8),     // global settings
    (12, 0x01ED24, 20, 8),     // setlists
    (14, 0x01EDC6, 512, 1026), // presets
    (11, 0x09F1C8, 512, 1026), // preset sources
];

// TRLC-LINKS: REQ-SIM-031
/// A factory reset of the user-data volumes from the package's factory records (spec 09 §2.2:
/// "a factory reset copies them into the user volumes"), as a unit has them after its first
/// start. Each factory record is a MessagePack array (fixarray or array16, §5-§8) whose element
/// k is nil (slot k stays empty) or a string holding slot k's file; the file goes into copy 0 of
/// slot k with sequence 1 (§3). Returns (record, files written).
pub fn factory_reset(
    write: &mut dyn FnMut(u64, &[u8]),
    pkg: &Package,
) -> Result<Vec<(u32, usize)>, StorageError> {
    let mut done = Vec::new();
    for vol in &FACTORY_VOLUMES {
        if let Some(r) = pkg.record(vol.0) {
            done.push((vol.0, reset_volume(write, &r.image, *vol)?));
        }
    }
    Ok(done)
}

// TRLC-LINKS: REQ-SIM-031
/// Write the slot files of one factory record into copy 0 of its volume's slots (spec 09 §2.2,
/// §3); returns the number of files written.
fn reset_volume(
    write: &mut dyn FnMut(u64, &[u8]),
    image: &[u8],
    (rec, first, per_slot, slots): (u32, u32, u32, u32),
) -> Result<usize, StorageError> {
    let files = slot_files(image).ok_or(StorageError::BadFactoryRecord(rec))?;
    let cap = (per_slot as usize * SECTOR - 0x18) / 2;
    let mut n = 0;
    for (k, f) in files.iter().enumerate().take(slots as usize) {
        let Some(f) = f else { continue };
        if f.len() > cap {
            return Err(StorageError::BadFactoryRecord(rec));
        }
        let base = (first as u64 + k as u64 * per_slot as u64) * SECTOR as u64;
        write_slot_copy(write, base, f);
        n += 1;
    }
    Ok(n)
}

// TRLC-LINKS: REQ-SIM-031
/// One slot copy at byte `base` (spec 09 §3): length, sequence 1, CRC-32 of those 8 bytes, then
/// the file at +0x18.
fn write_slot_copy(write: &mut dyn FnMut(u64, &[u8]), base: u64, f: &[u8]) {
    let mut hdr = Vec::with_capacity(12);
    hdr.extend_from_slice(&(f.len() as u32).to_le_bytes());
    hdr.extend_from_slice(&1u32.to_le_bytes());
    let crc = crc32fast::hash(&hdr);
    hdr.extend_from_slice(&crc.to_le_bytes());
    write(base, &hdr);
    write(base + 0x18, f);
}

// TRLC-LINKS: REQ-SIM-030
/// The elements of a factory record's top-level MessagePack array (spec 09 §7): nil or a
/// string's bytes.
fn slot_files(d: &[u8]) -> Option<Vec<Option<&[u8]>>> {
    let (n, mut i) = match *d.first()? {
        b @ 0x90..=0x9F => ((b & 0x0F) as usize, 1),
        0xDC => (u16::from_be_bytes([*d.get(1)?, *d.get(2)?]) as usize, 3),
        _ => return None,
    };
    let mut out = Vec::with_capacity(n);
    for _ in 0..n {
        let (elem, used) = slot_element(d, i)?;
        out.push(elem);
        i += used;
    }
    Some(out)
}

// TRLC-LINKS: REQ-SIM-030
/// The array element at `i` (spec 09 §7): nil, or a str8/16/32 or fixstr's bytes; with the
/// number of bytes it occupies.
fn slot_element(d: &[u8], i: usize) -> Option<(Option<&[u8]>, usize)> {
    let (len, h) = match *d.get(i)? {
        0xC0 => return Some((None, 1)),
        b @ 0xA0..=0xBF => ((b & 0x1F) as usize, 1),
        0xD9 => (*d.get(i + 1)? as usize, 2),
        0xDA => (
            u16::from_be_bytes([*d.get(i + 1)?, *d.get(i + 2)?]) as usize,
            3,
        ),
        0xDB => (
            u32::from_be_bytes(d.get(i + 1..i + 5)?.try_into().ok()?) as usize,
            5,
        ),
        _ => return None,
    };
    Some((Some(d.get(i + h..i + h + len)?), h + len))
}

/// Header fields of a partition (spec 09 §2.1) read from a device image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct PartHeader {
    pub magic: u32,
    pub version: u32,
    pub crc: u32,
    pub size: u32,
}

impl PartHeader {
    // TRLC-LINKS: REQ-SIM-030
    pub fn valid(&self, capacity: u32) -> bool {
        self.magic == STORAGE_MAGIC && self.size != 0 && self.size as u64 <= capacity as u64 * 512
    }
}

// TRLC-LINKS: REQ-SIM-030
pub fn read_header(read: &mut dyn FnMut(u64, &mut [u8]), record: u32) -> Option<PartHeader> {
    let (hdr, _) = partition(record)?;
    let mut b = [0u8; 16];
    read(hdr as u64 * SECTOR as u64, &mut b);
    let w = |o: usize| u32::from_le_bytes(b[o..o + 4].try_into().unwrap());
    Some(PartHeader {
        magic: w(0),
        version: w(4),
        crc: w(8),
        size: w(12),
    })
}

// TRLC-LINKS: REQ-SIM-030
/// Read a record image back from a device (checks magic, size and CRC).
pub fn read_record(read: &mut dyn FnMut(u64, &mut [u8]), record: u32) -> Option<Vec<u8>> {
    let (hdr, cap) = partition(record)?;
    let h = read_header(read, record)?;
    if !h.valid(cap) {
        return None;
    }
    let mut img = vec![0u8; h.size as usize];
    read((hdr as u64 + 1) * SECTOR as u64, &mut img);
    (crc32fast::hash(&img) == h.crc).then_some(img)
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-031
    /// Spec 09 §2.2/§3/§6: a factory record's array element k lands in slot k with a valid
    /// header (length, sequence, CRC-32 of the first 8 bytes); nil slots stay empty. Copy 0 and
    /// sequence 1 for a fresh slot: origin not recorded.
    #[test]
    fn factory_reset_fills_slots() {
        // record 13: fixarray(3) [nil, str16 "abc", fixstr "xy"]
        let img = vec![
            0x93, 0xC0, 0xDA, 0x00, 0x03, b'a', b'b', b'c', 0xA2, b'x', b'y', 0,
        ];
        let pkg = Package {
            records: vec![Record {
                index: 13,
                version: 0,
                kind: 0,
                crc: 0,
                image: img,
            }],
        };
        let mut w: Vec<(u64, Vec<u8>)> = Vec::new();
        let done = factory_reset(&mut |o, d| w.push((o, d.to_vec())), &pkg).unwrap();
        assert_eq!(done, vec![(13, 2)]);
        let slot = |k: u64| (0x01EC82 + k * 20) * SECTOR as u64;
        let hdr = |n: u32| {
            let mut h = n.to_le_bytes().to_vec();
            h.extend(1u32.to_le_bytes());
            let c = crc32fast::hash(&h);
            h.extend(c.to_le_bytes());
            h
        };
        assert_eq!(
            w,
            vec![
                (slot(1), hdr(3)),
                (slot(1) + 0x18, b"abc".to_vec()),
                (slot(2), hdr(2)),
                (slot(2) + 0x18, b"xy".to_vec()),
            ]
        );
    }

    // TRLC-LINKS: REQ-SIM-030
    #[test]
    fn map_is_disjoint_and_ordered() {
        let mut v: Vec<_> = PARTITIONS.iter().map(|p| (p.1, p.1 + 1 + p.2)).collect();
        v.sort();
        for w in v.windows(2) {
            // spec 09 §2.1 notes record 12's listed area reaches record 11's header exactly
            assert!(w[0].1 <= w[1].0 + 1, "{w:?}");
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    #[test]
    fn place_and_read_back() {
        let image: Vec<u8> = (0..1000u32).map(|i| i as u8).collect();
        let r = Record {
            index: 3,
            version: 7,
            kind: 6,
            crc: crc32fast::hash(&image),
            image,
        };
        let pkg = Package {
            records: vec![r.clone()],
        };
        let mut st = build_store(&pkg, MIN_SECTORS).unwrap();
        let mut rd = |o: u64, b: &mut [u8]| st.read(o, b);
        assert_eq!(read_record(&mut rd, 3).unwrap(), r.image);
        assert!(read_record(&mut rd, 4).is_none());
    }
}
