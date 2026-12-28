// ENGMODEL-OWNER-UNIT: FU-BOARD
//! Firmware image formats the board loads: the host image of open-helixlt spec 02 §4.1, the
//! panel image header of spec 06 §2.1, and ELF32 executables (own firmware), all reduced to a
//! list of memory segments plus an entry point.

use std::fmt;

/// A block of bytes to place at a load address.
#[derive(Clone, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Segment {
    pub addr: u32,
    pub data: Vec<u8>,
}

impl fmt::Debug for Segment {
    // TRLC-LINKS: REQ-SIM-030
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "Segment {{ addr: {:#010x}, len: {:#x} }}",
            self.addr,
            self.data.len()
        )
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct LoadImage {
    pub segments: Vec<Segment>,
    /// Entry address (Thumb bit as given by the format).
    pub entry: u32,
    /// Initial stack pointer if the format gives one.
    pub sp: Option<u32>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum ImageError {
    BadMagic,
    Truncated,
    Crc { stored: u32, computed: u32 },
    Length { field: u32, actual: usize },
    SectionCount { header: u32, chain: u32 },
    BadChain(u32),
    Elf(&'static str),
    PanelChecksum { stored: u32, computed: u32 },
}

impl fmt::Display for ImageError {
    // TRLC-LINKS: REQ-SIM-030
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{self:?}")
    }
}
impl std::error::Error for ImageError {}

// TRLC-LINKS: REQ-SIM-030
fn le32(b: &[u8], o: usize) -> Result<u32, ImageError> {
    b.get(o..o + 4)
        .map(|s| u32::from_le_bytes(s.try_into().unwrap()))
        .ok_or(ImageError::Truncated)
}
// TRLC-LINKS: REQ-SIM-030
fn le16(b: &[u8], o: usize) -> Result<u16, ImageError> {
    b.get(o..o + 2)
        .map(|s| u16::from_le_bytes(s.try_into().unwrap()))
        .ok_or(ImageError::Truncated)
}

/// Host image magic (spec 02 §4.1, offset 0x00).
pub const HOST_IMAGE_MAGIC: u32 = 0x230B_0C5E;

// TRLC-LINKS: REQ-SIM-030
/// Parse and check a host image (spec 02 §4.1). Every check of the resident loader's step 3
/// (spec 02 §4.2) is applied: magic, length, CRC over 0x34..end, the section chain.
pub fn parse_host_image(img: &[u8]) -> Result<HostImage, ImageError> {
    check_host_header(img)?;
    let count = le32(img, 0x10)?;
    let entry = le32(img, 0x14)?;
    let arg = le32(img, 0x18)?;
    let segments = host_sections(img)?;
    if segments.len() as u32 != count {
        return Err(ImageError::SectionCount {
            header: count,
            chain: segments.len() as u32,
        });
    }
    Ok(HostImage {
        load: LoadImage {
            segments,
            entry,
            sp: None,
        },
        header_word_18: arg,
    })
}

// TRLC-LINKS: REQ-SIM-030
/// Entry, word 0x18 and sections of a host image without the checks of [`parse_host_image`]:
/// what a loader that trusts its storage header would copy.
pub fn host_image_sections(img: &[u8]) -> Result<HostImage, ImageError> {
    Ok(HostImage {
        load: LoadImage {
            segments: host_sections(img)?,
            entry: le32(img, 0x14)?,
            sp: None,
        },
        header_word_18: le32(img, 0x18)?,
    })
}

// TRLC-LINKS: REQ-SIM-030
/// Host image magic, length field and CRC over 0x34..end (spec 02 §4.1).
fn check_host_header(img: &[u8]) -> Result<(), ImageError> {
    if le32(img, 0)? != HOST_IMAGE_MAGIC {
        return Err(ImageError::BadMagic);
    }
    let len = le32(img, 4)?;
    if len as usize != img.len() {
        return Err(ImageError::Length {
            field: len,
            actual: img.len(),
        });
    }
    let stored = le32(img, 8)?;
    let computed = crc32fast::hash(img.get(0x34..).ok_or(ImageError::Truncated)?);
    if stored != computed {
        return Err(ImageError::Crc { stored, computed });
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-030
/// Follow the section chain from 0x34 to the end of the image (spec 02 §4.1): each section is
/// size, load address, offset of the next section, data; the chain must move forward and
/// holds at most 65 sections.
fn host_sections(img: &[u8]) -> Result<Vec<Segment>, ImageError> {
    let mut segments = Vec::new();
    let mut o = 0x34usize;
    loop {
        let size = le32(img, o)? as usize;
        let addr = le32(img, o + 4)?;
        let next = le32(img, o + 8)?;
        let data = img
            .get(o + 12..o + 12 + size)
            .ok_or(ImageError::Truncated)?;
        segments.push(Segment {
            addr,
            data: data.to_vec(),
        });
        if next as usize == img.len() {
            return Ok(segments);
        }
        if (next as usize) <= o || segments.len() > 64 {
            return Err(ImageError::BadChain(next));
        }
        o = next as usize;
    }
}

/// A checked host image (spec 02 §4.1).
#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct HostImage {
    pub load: LoadImage,
    /// Header word 0x18 (an address in local SRAM bank 2; meaning UNVERIFIED in the spec).
    pub header_word_18: u32,
}

// TRLC-LINKS: REQ-SIM-030
/// Build a host image from segments (for own firmware and tests). Header format 2.
pub fn build_host_image(segments: &[Segment], entry: u32, word_18: u32) -> Vec<u8> {
    let mut v = vec![0u8; 0x34];
    let mut offs = Vec::new();
    for s in segments {
        offs.push(v.len());
        v.extend_from_slice(&(s.data.len() as u32).to_le_bytes());
        v.extend_from_slice(&s.addr.to_le_bytes());
        v.extend_from_slice(&[0; 4]);
        v.extend_from_slice(&s.data);
        while !v.len().is_multiple_of(4) {
            v.push(0);
        }
    }
    let total = v.len() as u32;
    for (i, &o) in offs.iter().enumerate() {
        let next = offs.get(i + 1).map(|&n| n as u32).unwrap_or(total);
        v[o + 8..o + 12].copy_from_slice(&next.to_le_bytes());
    }
    let put = |v: &mut Vec<u8>, o: usize, x: u32| v[o..o + 4].copy_from_slice(&x.to_le_bytes());
    put(&mut v, 0, HOST_IMAGE_MAGIC);
    put(&mut v, 4, total);
    put(&mut v, 0xC, 2);
    put(&mut v, 0x10, segments.len() as u32);
    put(&mut v, 0x14, entry);
    put(&mut v, 0x18, word_18);
    put(&mut v, 0x1C, 0x20);
    let crc = crc32fast::hash(&v[0x34..]);
    put(&mut v, 8, crc);
    v
}

/// Panel firmware image (spec 06 §2.1): header + flash image programmed at address 0.
pub const PANEL_IMAGE_MAGIC: u32 = 0x3132_3334;

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct PanelImage {
    pub version: u32,
    pub flash: Vec<u8>,
}

// TRLC-LINKS: REQ-SIM-030
pub fn parse_panel_image(img: &[u8]) -> Result<PanelImage, ImageError> {
    if le32(img, 0)? != PANEL_IMAGE_MAGIC {
        return Err(ImageError::BadMagic);
    }
    let version = le32(img, 4)?;
    let n = le32(img, 8)? as usize;
    let stored = le32(img, 0xC)?;
    let flash = img
        .get(0x10..0x10 + 4 * n)
        .ok_or(ImageError::Truncated)?
        .to_vec();
    let computed = flash.chunks_exact(4).fold(0u32, |a, w| {
        a.wrapping_add(u32::from_le_bytes(w.try_into().unwrap()))
    });
    if computed != stored {
        return Err(ImageError::PanelChecksum { stored, computed });
    }
    Ok(PanelImage { version, flash })
}

// TRLC-LINKS: REQ-SIM-030
/// Set vector-table word 7 so that words 0-7 sum to zero: the valid-image signature the
/// LPC17xx/40xx boot ROM checks (UM10470 §32.3.1.1, UM10562 §38.3.1.1).
pub fn fix_vector_checksum(flash: &mut [u8]) {
    if flash.len() < 32 {
        return;
    }
    let s = (0..7).fold(0u32, |a, i| {
        a.wrapping_add(u32::from_le_bytes(
            flash[4 * i..4 * i + 4].try_into().unwrap(),
        ))
    });
    flash[28..32].copy_from_slice(&s.wrapping_neg().to_le_bytes());
}

// TRLC-LINKS: REQ-SIM-030
/// ELF32 little-endian executable: PT_LOAD segments with file data (p_filesz) plus zero fill up
/// to p_memsz, placed at their physical address (p_paddr, the load address; ELF spec
/// "Program Header"). Works for Arm (EM_ARM 40) and any other 32-bit LE machine.
pub fn parse_elf32(f: &[u8]) -> Result<(LoadImage, u16), ImageError> {
    check_elf_ident(f)?;
    let machine = le16(f, 18)?;
    let entry = le32(f, 24)?;
    let phoff = le32(f, 28)? as usize;
    let phentsize = le16(f, 42)? as usize;
    let phnum = le16(f, 44)? as usize;
    let mut segments = Vec::new();
    for i in 0..phnum {
        if let Some(s) = elf_load_segment(f, phoff + i * phentsize)? {
            segments.push(s);
        }
    }
    if segments.is_empty() {
        return Err(ImageError::Elf("no PT_LOAD segment"));
    }
    Ok((
        LoadImage {
            segments,
            entry,
            sp: None,
        },
        machine,
    ))
}

// TRLC-LINKS: REQ-SIM-030
/// ELF identification: magic, ELFCLASS32, little-endian.
fn check_elf_ident(f: &[u8]) -> Result<(), ImageError> {
    if f.get(0..4) != Some(b"\x7fELF") {
        return Err(ImageError::BadMagic);
    }
    if f.get(4) != Some(&1) {
        return Err(ImageError::Elf("not ELFCLASS32"));
    }
    if f.get(5) != Some(&1) {
        return Err(ImageError::Elf("not little-endian"));
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-030
/// The program header at `p`: a segment for a PT_LOAD with p_memsz > 0, else `None`.
fn elf_load_segment(f: &[u8], p: usize) -> Result<Option<Segment>, ImageError> {
    let ptype = le32(f, p)?;
    if ptype != 1 {
        return Ok(None);
    }
    let off = le32(f, p + 4)? as usize;
    let paddr = le32(f, p + 12)?;
    let filesz = le32(f, p + 16)? as usize;
    let memsz = le32(f, p + 20)? as usize;
    if memsz == 0 {
        return Ok(None);
    }
    let mut data = f
        .get(off..off + filesz)
        .ok_or(ImageError::Truncated)?
        .to_vec();
    data.resize(memsz.max(filesz), 0);
    Ok(Some(Segment { addr: paddr, data }))
}

// TRLC-LINKS: REQ-SIM-030
pub fn is_elf(f: &[u8]) -> bool {
    f.starts_with(b"\x7fELF")
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-030
    #[test]
    fn host_image_round_trip() {
        let segs = vec![
            Segment {
                addr: 0x1000_0000,
                data: vec![1, 2, 3, 4, 5, 6, 7, 8],
            },
            Segment {
                addr: 0x2000_0000,
                data: vec![9; 12],
            },
        ];
        let img = build_host_image(&segs, 0x1000_0001, 0);
        let h = parse_host_image(&img).unwrap();
        assert_eq!(h.load.segments, segs);
        assert_eq!(h.load.entry, 0x1000_0001);
        let mut bad = img.clone();
        *bad.last_mut().unwrap() ^= 1;
        assert!(matches!(
            parse_host_image(&bad),
            Err(ImageError::Crc { .. })
        ));
    }

    // TRLC-LINKS: REQ-SIM-030
    #[test]
    fn panel_checksum() {
        let mut flash = vec![0u8; 64];
        flash[0..4].copy_from_slice(&0x1000_7FE0u32.to_le_bytes());
        flash[4..8].copy_from_slice(&0x101u32.to_le_bytes());
        fix_vector_checksum(&mut flash);
        let s = (0..8).fold(0u32, |a, i| {
            a.wrapping_add(u32::from_le_bytes(
                flash[4 * i..4 * i + 4].try_into().unwrap(),
            ))
        });
        assert_eq!(s, 0);
        let sum = flash.chunks_exact(4).fold(0u32, |a, w| {
            a.wrapping_add(u32::from_le_bytes(w.try_into().unwrap()))
        });
        let mut img = Vec::new();
        for v in [PANEL_IMAGE_MAGIC, 5, 16, sum] {
            img.extend_from_slice(&v.to_le_bytes());
        }
        img.extend_from_slice(&flash);
        let p = parse_panel_image(&img).unwrap();
        assert_eq!(p.version, 5);
        assert_eq!(p.flash, flash);
    }

    // TRLC-LINKS: REQ-SIM-030
    #[test]
    fn minimal_elf() {
        // Hand-built ELF32 LE header + one PT_LOAD of 4 bytes + 4 bytes bss.
        let mut f = vec![0u8; 0x54 + 4];
        f[0..4].copy_from_slice(b"\x7fELF");
        f[4] = 1;
        f[5] = 1;
        f[6] = 1;
        f[16..18].copy_from_slice(&2u16.to_le_bytes());
        f[18..20].copy_from_slice(&40u16.to_le_bytes());
        f[24..28].copy_from_slice(&0x1000_0001u32.to_le_bytes());
        f[28..32].copy_from_slice(&0x34u32.to_le_bytes());
        f[42..44].copy_from_slice(&32u16.to_le_bytes());
        f[44..46].copy_from_slice(&1u16.to_le_bytes());
        let p = 0x34;
        f[p..p + 4].copy_from_slice(&1u32.to_le_bytes());
        f[p + 4..p + 8].copy_from_slice(&0x54u32.to_le_bytes());
        f[p + 12..p + 16].copy_from_slice(&0x1000_0000u32.to_le_bytes());
        f[p + 16..p + 20].copy_from_slice(&4u32.to_le_bytes());
        f[p + 20..p + 24].copy_from_slice(&8u32.to_le_bytes());
        f[0x54..0x58].copy_from_slice(&[0xAA, 0xBB, 0xCC, 0xDD]);
        let (li, m) = parse_elf32(&f).unwrap();
        assert_eq!(m, 40);
        assert_eq!(
            li.segments[0].data,
            vec![0xAA, 0xBB, 0xCC, 0xDD, 0, 0, 0, 0]
        );
    }
}
