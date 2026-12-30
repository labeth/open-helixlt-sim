// ENGMODEL-OWNER-UNIT: FU-BOARD
//! HX Stomp memory, eMMC partition layout, host image header, and single-DSP netlist
//! (see `docs/stomp-sim.md`, `spec 01`, and `spec 09`).

use crate::cosim::Pull;
use crate::image::{HostImage, LoadImage, Segment, HOST_IMAGE_MAGIC};
use crate::package::{Package, Record};
use crate::storage::{StorageError, SECTOR};
use crate::wiring::{End, Kind, NetDef};
use devices::emmc::{Emmc, EmmcConfig, Partition};

/// HX Stomp host SDRAM size on EMC CS0: 32 MiB (`0x2800_0000..0x2A00_0000`, two 128 Mbit x16
/// parts on a 32-bit bus; `hxtra/src/ramboot/sdram.h`, verified on unit).
pub const STOMP_SDRAM_BYTES: usize = 32 << 20;

/// HX Stomp eMMC partition header sectors (`hxtra/tools/hxf_ram.py`, 15 entries).
/// Payload starts at `header + 1`. Entry 14 has no listed upper bound (`0x100000` sentinel).
pub const STOMP_PARTITIONS: [(u32, u32, u32); 15] = [
    (0, 0x000000, 0x008000),
    (1, 0x008001, 0x000800),
    (2, 0x008802, 0x000400),
    (3, 0x008C03, 0x000808),
    (4, 0x00940C, 0x007BF8),
    (5, 0x011005, 0x000400),
    (6, 0x011406, 0x008000),
    (7, 0x019407, 0x000800),
    (8, 0x019C08, 0x105B4A),
    (9, 0x11F753, 0x001202),
    (10, 0x120956, 0x0000A0),
    (11, 0x1209F7, 0x0000A0),
    (12, 0x120A98, 0x080A41),
    (13, 0x1A14DA, 0x08137B),
    (14, 0x222856, 0x100000),
];

/// Host <-> single DSP wiring for the HX Stomp (`docs/stomp-sim.md`).
/// `SSP0` is confirmed in `hxtra/src/ramboot/lpc4350.h`; exact host GPIO pins for CS/RESET/READY
/// are UNKNOWN on HX Stomp (Helix LT DSP 1 pins are kept as configurable placeholders).
pub const STOMP_DSP_NETS: &[NetDef] = &[
    NetDef {
        name: "dsp_spi",
        kind: Kind::Spi,
        ends: &[End::Host("SSP0"), End::Dsp(1, "SPI")],
        cite: "hxtra/src/ramboot/lpc4350.h: SSP0 (0x40083000) SHARC boot + host link",
    },
    NetDef {
        name: "dsp_cs",
        kind: Kind::Wire(Pull::Up),
        ends: &[End::Host("P9_0"), End::Dsp(1, "SPIDS")],
        cite: "UNKNOWN on HX Stomp (Helix LT DSP 1 placeholder: P9_0 -> SPIDS)",
    },
    NetDef {
        name: "dsp_reset",
        kind: Kind::Wire(Pull::Down),
        ends: &[End::Host("PE_1"), End::Dsp(1, "RESET")],
        cite: "UNKNOWN on HX Stomp (Helix LT DSP 1 placeholder: PE_1 -> RESET)",
    },
    NetDef {
        name: "dsp_ready",
        kind: Kind::Wire(Pull::Up),
        ends: &[End::Host("PE_0"), End::Dsp(1, "READY")],
        cite: "UNKNOWN on HX Stomp (Helix LT DSP 1 placeholder: PE_0 <- READY)",
    },
];

// TRLC-LINKS: REQ-SIM-120
/// Look up an HX Stomp eMMC partition `(header_sector, capacity_sectors)` by L6IA record index.
pub fn stomp_partition(record: u32) -> Option<(u32, u32)> {
    STOMP_PARTITIONS
        .iter()
        .find(|p| p.0 == record)
        .map(|p| (p.1, p.2))
}

// TRLC-LINKS: REQ-SIM-120
/// Write one HX Stomp L6IA record into its eMMC partition (16-byte storage header at `hdr`,
/// zero-padded payload at `hdr + 1`; spec 09 §2.1).
pub fn place_stomp_record(
    write: &mut dyn FnMut(u64, &[u8]),
    r: &Record,
) -> Result<(), StorageError> {
    let (hdr, cap) = stomp_partition(r.index).ok_or(StorageError::UnknownRecord(r.index))?;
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
    let mut d = r.image.clone();
    d.resize(d.len().div_ceil(SECTOR) * SECTOR, 0);
    write((hdr as u64 + 1) * SECTOR as u64, &d);
    Ok(())
}

// TRLC-LINKS: REQ-SIM-120
fn read_le32(buf: &[u8], off: usize) -> u32 {
    u32::from_le_bytes(buf[off..off + 4].try_into().unwrap())
}

// TRLC-LINKS: REQ-SIM-120
fn check_host_crc(img: &[u8], size: usize, stored_crc: u32) -> Result<(), String> {
    if size < 0x34 || size > img.len() {
        return Err(format!(
            "bad entry 0 size {size:#x} (buffer len {:#x})",
            img.len()
        ));
    }
    let computed = crc32fast::hash(&img[0x34..size]);
    if stored_crc == 0 || computed != stored_crc {
        return Err(format!(
            "entry 0 CRC mismatch: stored {stored_crc:#x}, computed {computed:#x}"
        ));
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-120
fn check_host_header(img: &[u8]) -> Result<(usize, usize, u32, u32), String> {
    if img.len() < 0x34 {
        return Err("entry 0 is too short".into());
    }
    let (magic, size, stored_crc, kind) = (
        read_le32(img, 0),
        read_le32(img, 4) as usize,
        read_le32(img, 8),
        read_le32(img, 0x0c),
    );
    if magic != HOST_IMAGE_MAGIC || kind != 2 {
        return Err(format!("bad entry 0 magic {magic:#x} / kind {kind}"));
    }
    check_host_crc(img, size, stored_crc)?;
    Ok((
        size,
        read_le32(img, 0x10) as usize,
        read_le32(img, 0x14),
        read_le32(img, 0x18),
    ))
}

// TRLC-LINKS: REQ-SIM-120
fn parse_host_segments(img: &[u8], size: usize, nseg: usize) -> Result<Vec<Segment>, String> {
    let mut segments = Vec::with_capacity(nseg);
    let mut off = 0x34usize;
    for i in 0..nseg {
        if off + 12 > size {
            return Err(format!("entry 0 segment {i} header truncated at {off:#x}"));
        }
        let n = read_le32(img, off) as usize;
        let addr = read_le32(img, off + 4);
        let data = img
            .get(off + 12..off + 12 + n)
            .ok_or_else(|| format!("entry 0 segment {i} body truncated at {off:#x}+{n:#x}"))?
            .to_vec();
        segments.push(Segment { addr, data });
        off += 12 + n;
    }
    Ok(segments)
}

// TRLC-LINKS: REQ-SIM-120
/// Parse an HX Stomp Entry 0 host image (format documented in `hxtra/tools/hxf_ram.py`):
/// header magic `0x230B0C5E`, `size <= img.len()`, CRC-32 over `0x34..size`, `nseg` sequential
/// `(len, addr, _end)` records starting at `0x34`.
pub fn parse_stomp_host_image(img: &[u8]) -> Result<HostImage, String> {
    let (size, nseg, entry, param) = check_host_header(img)?;
    let segments = parse_host_segments(img, size, nseg)?;
    Ok(HostImage {
        load: LoadImage {
            segments,
            entry,
            sp: None,
        },
        header_word_18: param,
    })
}

// TRLC-LINKS: REQ-SIM-120
/// Build an in-memory HX Stomp eMMC holding all records of `pkg` at [`STOMP_PARTITIONS`].
pub fn build_stomp_emmc(pkg: &Package, sectors: u64) -> Result<Emmc, String> {
    let mut cfg = EmmcConfig::new(sectors * SECTOR as u64);
    cfg.sector_addressing = Some(true);
    let mut emmc = Emmc::in_memory(cfg);
    let st = emmc
        .store(Partition::User)
        .ok_or("no eMMC user partition")?;
    for r in &pkg.records {
        place_stomp_record(&mut |o, d| st.write(o, d), r).map_err(|e| format!("{e:?}"))?;
    }
    Ok(emmc)
}
