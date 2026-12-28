// ENGMODEL-OWNER-UNIT: FU-DEVICES
//! Dependency-free PNG writer: 8-bit RGB, no filtering, zlib stream of stored (uncompressed)
//! deflate blocks. Sources: PNG specification (ISO/IEC 15948, W3C PNG 2nd ed.) §5 (chunks),
//! §11.2.2 (IHDR); RFC 1950 (zlib, Adler-32); RFC 1951 §3.2.4 (stored blocks).

// TRLC-LINKS: REQ-SIM-045
/// CRC-32 as used by PNG chunks (ISO 3309 / ITU-T V.42 polynomial, reflected 0xEDB88320).
pub fn crc32(data: &[u8]) -> u32 {
    crc32_update(0xFFFF_FFFF, data) ^ 0xFFFF_FFFF
}

// TRLC-LINKS: REQ-SIM-045
fn crc32_update(c: u32, data: &[u8]) -> u32 {
    data.iter().fold(c, |c, &b| crc32_byte(c ^ b as u32))
}

// TRLC-LINKS: REQ-SIM-045
/// Eight reflected CRC-32 steps for one byte already XORed into `c`.
fn crc32_byte(mut c: u32) -> u32 {
    for _ in 0..8 {
        c = if c & 1 != 0 {
            0xEDB8_8320 ^ (c >> 1)
        } else {
            c >> 1
        };
    }
    c
}

// TRLC-LINKS: REQ-SIM-045
/// Adler-32 (RFC 1950 §2.2).
pub fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for chunk in data.chunks(5552) {
        for &x in chunk {
            a += x as u32;
            b += a;
        }
        a %= 65521;
        b %= 65521;
    }
    (b << 16) | a
}

// TRLC-LINKS: REQ-SIM-045
fn chunk(out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(kind);
    out.extend_from_slice(data);
    let c = crc32_update(crc32_update(0xFFFF_FFFF, kind), data) ^ 0xFFFF_FFFF;
    out.extend_from_slice(&c.to_be_bytes());
}

// TRLC-LINKS: REQ-SIM-045
/// zlib stream of stored deflate blocks (RFC 1950 header 0x78 0x01, RFC 1951 BTYPE=00).
pub fn zlib_stored(raw: &[u8]) -> Vec<u8> {
    let mut z = Vec::with_capacity(raw.len() + raw.len() / 65535 * 5 + 16);
    z.extend_from_slice(&[0x78, 0x01]);
    let mut blocks = raw.chunks(65535).peekable();
    if blocks.peek().is_none() {
        z.extend_from_slice(&[1, 0, 0, 0xFF, 0xFF]);
    }
    while let Some(b) = blocks.next() {
        let last = blocks.peek().is_none();
        z.push(last as u8);
        let n = b.len() as u16;
        z.extend_from_slice(&n.to_le_bytes());
        z.extend_from_slice(&(!n).to_le_bytes());
        z.extend_from_slice(b);
    }
    z.extend_from_slice(&adler32(raw).to_be_bytes());
    z
}

/// Encode `pixels` (0x00RRGGBB, row-major, `width * height` entries) as a PNG file.
// TRLC-LINKS: REQ-SIM-045
pub fn encode_rgb(width: u32, height: u32, pixels: &[u32]) -> Vec<u8> {
    assert_eq!(
        pixels.len(),
        (width as usize) * (height as usize),
        "pixel count"
    );
    let mut raw = Vec::with_capacity((width as usize * 3 + 1) * height as usize);
    for row in pixels.chunks(width.max(1) as usize).take(height as usize) {
        raw.push(0); // filter type None (PNG §9.2)
        for &p in row {
            raw.extend_from_slice(&[(p >> 16) as u8, (p >> 8) as u8, p as u8]);
        }
    }
    let mut out = vec![0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A];
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&width.to_be_bytes());
    ihdr.extend_from_slice(&height.to_be_bytes());
    // bit depth 8, colour type 2 (truecolour), compression 0, filter 0, interlace 0
    ihdr.extend_from_slice(&[8, 2, 0, 0, 0]);
    chunk(&mut out, b"IHDR", &ihdr);
    chunk(&mut out, b"IDAT", &zlib_stored(&raw));
    chunk(&mut out, b"IEND", &[]);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-045
    #[test]
    fn check_values() {
        // Standard check values: CRC-32("123456789") and Adler-32("Wikipedia").
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(adler32(b"Wikipedia"), 0x11E6_0398);
    }

    /// Walk the chunks of a PNG, verify every CRC and check IHDR; returns the chunk kinds and
    /// the concatenated IDAT data.
    fn chunks(png: &[u8], (w, h): (u32, u32)) -> (Vec<Vec<u8>>, Vec<u8>) {
        let mut i = 8;
        let mut idat = vec![];
        let mut kinds = vec![];
        while i < png.len() {
            let n = u32::from_be_bytes(png[i..i + 4].try_into().unwrap()) as usize;
            let kind = &png[i + 4..i + 8];
            let data = &png[i + 8..i + 8 + n];
            let crc = u32::from_be_bytes(png[i + 8 + n..i + 12 + n].try_into().unwrap());
            assert_eq!(crc, crc32(&png[i + 4..i + 8 + n]));
            if kind == b"IHDR" {
                assert_eq!(&data[..8], [w.to_be_bytes(), h.to_be_bytes()].concat());
                assert_eq!(&data[8..], &[8, 2, 0, 0, 0]);
            }
            if kind == b"IDAT" {
                idat.extend_from_slice(data);
            }
            kinds.push(kind.to_vec());
            i += 12 + n;
        }
        (kinds, idat)
    }

    /// Inflate a zlib stream of stored blocks; checks the header, LEN/NLEN and Adler-32.
    fn inflate_stored(idat: &[u8]) -> Vec<u8> {
        assert_eq!(idat[0], 0x78);
        assert_eq!(((idat[0] as u16) << 8 | idat[1] as u16) % 31, 0);
        let mut p = 2;
        let mut raw = vec![];
        loop {
            let last = idat[p] & 1;
            let len = u16::from_le_bytes([idat[p + 1], idat[p + 2]]) as usize;
            let nlen = u16::from_le_bytes([idat[p + 3], idat[p + 4]]);
            assert_eq!(!(len as u16), nlen);
            raw.extend_from_slice(&idat[p + 5..p + 5 + len]);
            p += 5 + len;
            if last == 1 {
                break;
            }
        }
        assert_eq!(
            u32::from_be_bytes(idat[p..p + 4].try_into().unwrap()),
            adler32(&raw)
        );
        raw
    }

    /// Walk the chunks of our own output, verify every CRC, inflate the stored blocks and
    /// compare with the input.
    // TRLC-LINKS: REQ-SIM-045
    #[test]
    fn decodes_own_output() {
        let (w, h) = (3u32, 2u32);
        let px = [0xFF0000, 0x00FF00, 0x0000FF, 0x123456, 0xABCDEF, 0x000000];
        let png = encode_rgb(w, h, &px);
        assert_eq!(&png[..8], b"\x89PNG\r\n\x1a\n");
        let (kinds, idat) = chunks(&png, (w, h));
        assert_eq!(
            kinds,
            [b"IHDR".to_vec(), b"IDAT".to_vec(), b"IEND".to_vec()]
        );
        let raw = inflate_stored(&idat);
        assert_eq!(raw.len(), (3 * 3 + 1) * 2);
        assert_eq!(&raw[0..4], &[0, 0xFF, 0, 0]);
        assert_eq!(&raw[10..14], &[0, 0x12, 0x34, 0x56]);
    }

    // TRLC-LINKS: REQ-SIM-045
    #[test]
    fn multi_block() {
        let z = zlib_stored(&vec![7u8; 70000]);
        assert_eq!(z[2], 0); // first block not final
        assert_eq!(z[2 + 5 + 65535], 1); // second block final
    }
}
