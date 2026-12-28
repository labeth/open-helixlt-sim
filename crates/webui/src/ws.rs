// ENGMODEL-OWNER-UNIT: FU-CLI
//! Minimal HTTP/1.1 request head and WebSocket (RFC 6455) framing for the web front end, with
//! the SHA-1 (RFC 3174) and base64 (RFC 4648) the opening handshake needs. Written here to keep
//! the dependency count at zero; only what a browser on the same machine uses is supported.

use std::io::{self, Read, Write};

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
/// SHA-1 of `data` (RFC 3174); used only for the handshake key, not for security.
pub fn sha1(data: &[u8]) -> [u8; 20] {
    let mut h: [u32; 5] = [
        0x6745_2301,
        0xEFCD_AB89,
        0x98BA_DCFE,
        0x1032_5476,
        0xC3D2_E1F0,
    ];
    let mut msg = data.to_vec();
    let bits = (data.len() as u64).wrapping_mul(8);
    msg.push(0x80);
    msg.resize(msg.len() + (120 - msg.len() % 64) % 64, 0);
    msg.extend_from_slice(&bits.to_be_bytes());
    for block in msg.chunks_exact(64) {
        sha1_block(&mut h, block);
    }
    let mut out = [0u8; 20];
    for (o, x) in out.chunks_exact_mut(4).zip(h) {
        o.copy_from_slice(&x.to_be_bytes());
    }
    out
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
/// The SHA-1 message schedule W0..W79 of one 64-byte block (RFC 3174 §6.1 steps a, b).
fn sha1_schedule(block: &[u8]) -> [u32; 80] {
    let mut w = [0u32; 80];
    for (i, c) in block.chunks_exact(4).enumerate() {
        w[i] = u32::from_be_bytes([c[0], c[1], c[2], c[3]]);
    }
    for i in 16..80 {
        w[i] = (w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16]).rotate_left(1);
    }
    w
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
/// f(t; B, C, D) and K(t) of SHA-1 round `i` (RFC 3174 §5).
fn sha1_fk(i: usize, [b, c, d]: [u32; 3]) -> (u32, u32) {
    match i {
        0..=19 => ((b & c) | (!b & d), 0x5A82_7999),
        20..=39 => (b ^ c ^ d, 0x6ED9_EBA1),
        40..=59 => ((b & c) | (b & d) | (c & d), 0x8F1B_BCDC),
        _ => (b ^ c ^ d, 0xCA62_C1D6),
    }
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
/// Process one 64-byte block into the hash state `h` (RFC 3174 §6.1 steps c-e).
fn sha1_block(h: &mut [u32; 5], block: &[u8]) {
    let [mut a, mut b, mut c, mut d, mut e] = *h;
    for (i, wi) in sha1_schedule(block).iter().enumerate() {
        let (f, k) = sha1_fk(i, [b, c, d]);
        let t = a
            .rotate_left(5)
            .wrapping_add(f)
            .wrapping_add(e)
            .wrapping_add(k)
            .wrapping_add(*wi);
        e = d;
        d = c;
        c = b.rotate_left(30);
        b = a;
        a = t;
    }
    for (x, y) in h.iter_mut().zip([a, b, c, d, e]) {
        *x = x.wrapping_add(y);
    }
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
/// Standard base64 with padding (RFC 4648 §4).
pub fn base64(data: &[u8]) -> String {
    const A: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut s = String::new();
    for c in data.chunks(3) {
        let n = (c[0] as u32) << 16
            | (*c.get(1).unwrap_or(&0) as u32) << 8
            | *c.get(2).unwrap_or(&0) as u32;
        // c.len() + 1 symbols carry data, the rest of the quantum is padding
        s.extend((0..=c.len()).map(|k| A[(n >> (18 - 6 * k) & 63) as usize] as char));
        s.extend(std::iter::repeat_n('=', 3 - c.len()));
    }
    s
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
/// The `Sec-WebSocket-Accept` value for a client key (RFC 6455 §4.2.2).
pub fn accept_key(key: &str) -> String {
    base64(&sha1(
        format!("{}258EAFA5-E914-47DA-95CA-C5AB0DC85B11", key.trim()).as_bytes(),
    ))
}

/// A parsed request head: method, path and headers (names lower-case).
#[derive(Debug)]
pub struct Request {
    pub method: String,
    pub path: String,
    pub headers: Vec<(String, String)>,
}

impl Request {
    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
    pub fn header(&self, name: &str) -> Option<&str> {
        self.headers
            .iter()
            .find(|(n, _)| n == name)
            .map(|(_, v)| v.as_str())
    }
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
/// Read a request head (up to the empty line, at most 16 KiB).
pub fn read_request(r: &mut impl Read) -> io::Result<Request> {
    let mut head = Vec::new();
    let mut b = [0u8; 1];
    while !head.ends_with(b"\r\n\r\n") {
        if head.len() > 16 << 10 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "request head too long",
            ));
        }
        if r.read(&mut b)? == 0 {
            return Err(io::ErrorKind::UnexpectedEof.into());
        }
        head.push(b[0]);
    }
    let text = String::from_utf8_lossy(&head);
    let mut lines = text.split("\r\n");
    let first = lines.next().unwrap_or("");
    let mut it = first.split_whitespace();
    let method = it.next().unwrap_or("").to_string();
    let path = it.next().unwrap_or("").to_string();
    let headers = lines
        .filter_map(|l| l.split_once(':'))
        .map(|(n, v)| (n.trim().to_ascii_lowercase(), v.trim().to_string()))
        .collect();
    Ok(Request {
        method,
        path,
        headers,
    })
}

/// A WebSocket message (control frames are handled by [`read_message`]).
#[derive(Debug)]
pub enum Message {
    Text(String),
    Binary(Vec<u8>),
    Ping(Vec<u8>),
    Close,
}

/// Largest message accepted from the page (an audio file upload).
pub const MAX_MESSAGE: usize = 64 << 20;

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
/// Read one complete message (continuation frames joined). Client frames must be masked
/// (RFC 6455 §5.1).
pub fn read_message(r: &mut impl Read) -> io::Result<Message> {
    let mut data = Vec::new();
    let mut kind = None;
    loop {
        let (fin, op, p) = read_frame(r, data.len())?;
        match op {
            0x8 => return Ok(Message::Close),
            0x9 => return Ok(Message::Ping(p)),
            0xA => continue,
            _ => kind = data_opcode(op, kind)?,
        }
        data.extend_from_slice(&p);
        if fin {
            return Ok(message(kind, data));
        }
    }
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
/// A complete data message of opcode `kind` (text is decoded lossily as UTF-8).
fn message(kind: Option<u8>, data: Vec<u8>) -> Message {
    match kind {
        Some(0x1) => Message::Text(String::from_utf8_lossy(&data).into_owned()),
        _ => Message::Binary(data),
    }
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
/// The data opcode of a message after a data frame with opcode `op`: text or binary start a
/// message, continuation (0) keeps the current `kind`; anything else is a protocol error.
fn data_opcode(op: u8, kind: Option<u8>) -> io::Result<Option<u8>> {
    match op {
        0x1 | 0x2 => Ok(Some(op)),
        0x0 if kind.is_some() => Ok(kind),
        _ => Err(io::Error::new(io::ErrorKind::InvalidData, "bad opcode")),
    }
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
/// Read one masked client frame (RFC 6455 §5.2): (FIN, opcode, unmasked payload). `have` is
/// the size of the message so far (a message may not exceed [`MAX_MESSAGE`]).
fn read_frame(r: &mut impl Read, have: usize) -> io::Result<(bool, u8, Vec<u8>)> {
    let mut h = [0u8; 2];
    r.read_exact(&mut h)?;
    let len = read_len(r, h[1] & 0x7F)?;
    if h[1] & 0x80 == 0 || !fits(len, have) {
        return Err(io::Error::new(io::ErrorKind::InvalidData, "bad frame"));
    }
    let mut mask = [0u8; 4];
    r.read_exact(&mut mask)?;
    let mut p = vec![0u8; len as usize];
    r.read_exact(&mut p)?;
    for (i, x) in p.iter_mut().enumerate() {
        *x ^= mask[i & 3];
    }
    Ok((h[0] & 0x80 != 0, h[0] & 0x0F, p))
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
/// Whether a frame payload of `len` bytes fits after the `have` bytes of the message so far
/// (at most [`MAX_MESSAGE`] in all). Compared without adding, so a 64-bit length near
/// `u64::MAX` (or with its most significant bit set, which RFC 6455 §5.2 forbids) is refused
/// instead of wrapping.
fn fits(len: u64, have: usize) -> bool {
    len <= MAX_MESSAGE.saturating_sub(have) as u64
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
/// The payload length of a frame from its 7-bit length field and the extended length that
/// follows for 126 (16 bits) and 127 (64 bits) (RFC 6455 §5.2).
fn read_len(r: &mut impl Read, len7: u8) -> io::Result<u64> {
    match len7 {
        126 => {
            let mut e = [0u8; 2];
            r.read_exact(&mut e)?;
            Ok(u16::from_be_bytes(e) as u64)
        }
        127 => {
            let mut e = [0u8; 8];
            r.read_exact(&mut e)?;
            Ok(u64::from_be_bytes(e))
        }
        n => Ok(n as u64),
    }
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
/// One unmasked server frame (FIN set) with the given opcode.
pub fn frame(op: u8, payload: &[u8]) -> Vec<u8> {
    let mut f = Vec::with_capacity(payload.len() + 10);
    f.push(0x80 | op);
    let n = payload.len();
    if n < 126 {
        f.push(n as u8);
    } else if n <= 0xFFFF {
        f.push(126);
        f.extend_from_slice(&(n as u16).to_be_bytes());
    } else {
        f.push(127);
        f.extend_from_slice(&(n as u64).to_be_bytes());
    }
    f.extend_from_slice(payload);
    f
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
pub fn send_text(w: &mut impl Write, s: &str) -> io::Result<()> {
    w.write_all(&frame(0x1, s.as_bytes()))
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
pub fn send_binary(w: &mut impl Write, b: &[u8]) -> io::Result<()> {
    w.write_all(&frame(0x2, b))
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
    #[test]
    fn sha1_and_base64_vectors() {
        // RFC 3174 §7.3 test 1, RFC 4648 §10
        let h: String = sha1(b"abc").iter().map(|b| format!("{b:02x}")).collect();
        assert_eq!(h, "a9993e364706816aba3e25717850c26c9cd0d89d");
        let h: String = sha1(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq")
            .iter()
            .map(|b| format!("{b:02x}"))
            .collect();
        assert_eq!(h, "84983e441c3bd26ebaae4aa1f95129e5e54670f1");
        assert_eq!(base64(b"fo"), "Zm8=");
        assert_eq!(base64(b"foob"), "Zm9vYg==");
        assert_eq!(base64(b"foobar"), "Zm9vYmFy");
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
    #[test]
    fn handshake_key_of_rfc6455() {
        // RFC 6455 §1.3 example
        assert_eq!(
            accept_key("dGhlIHNhbXBsZSBub25jZQ=="),
            "s3pPLMBiTxaQ9kYGzzhZRbK+xOo="
        );
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
    #[test]
    fn masked_frames_round_trip() {
        // a masked client text frame split in two fragments, then a masked ping
        let mask = [1u8, 2, 3, 4];
        let enc = |op: u8, fin: bool, p: &[u8]| {
            let mut f = vec![if fin { 0x80 } else { 0 } | op, 0x80 | p.len() as u8];
            f.extend_from_slice(&mask);
            f.extend(p.iter().enumerate().map(|(i, b)| b ^ mask[i & 3]));
            f
        };
        let mut wire = enc(0x1, false, b"fs 1 ");
        wire.extend(enc(0x0, true, b"press"));
        wire.extend(enc(0x9, true, b"x"));
        let mut r = &wire[..];
        assert!(matches!(read_message(&mut r).unwrap(), Message::Text(t) if t == "fs 1 press"));
        assert!(matches!(read_message(&mut r).unwrap(), Message::Ping(p) if p == b"x"));
        // unmasked frames are refused
        let mut r = &frame(0x1, b"x")[..];
        assert!(read_message(&mut r).is_err());
        // long server frames carry the 16-bit length
        let f = frame(0x2, &[0u8; 300]);
        assert_eq!(&f[..4], &[0x82, 126, 1, 44]);
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
    #[test]
    fn huge_frame_lengths_are_refused_without_panic() {
        // a first fragment, then a continuation claiming a 64-bit length near u64::MAX
        // (wraps a naive `len + have` check) and one with the most significant bit set,
        // which RFC 6455 §5.2 forbids
        let mask = [0u8; 4];
        let mut first = vec![0x01, 0x80 | 3];
        first.extend_from_slice(&mask);
        first.extend_from_slice(b"abc");
        for len in [u64::MAX - 1, u64::MAX, 1 << 63, MAX_MESSAGE as u64 - 2] {
            let mut wire = first.clone();
            wire.extend_from_slice(&[0x80, 0x80 | 127]);
            wire.extend_from_slice(&len.to_be_bytes());
            wire.extend_from_slice(&mask);
            let e = read_message(&mut &wire[..]).unwrap_err();
            assert_eq!(e.kind(), io::ErrorKind::InvalidData, "length {len:#x}");
        }
    }
}
