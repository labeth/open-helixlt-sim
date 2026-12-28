// ENGMODEL-OWNER-UNIT: FU-USBIP
//! Kani proof harnesses (`cargo kani` in this crate, scripts/kani.sh): the USB/IP command parser
//! reads only what a message holds, whatever bytes a client sends. The messages are small (a
//! 48-byte header and a few bytes or one iso descriptor) so each proof stays within the memory
//! cap of scripts/kani.sh.
#![cfg(kani)]

use crate::proto::{parse_cmd, Cmd, DIR_OUT};

/// Checks one parse of `b`: a parsed CMD_SUBMIT carries exactly the OUT data and iso descriptors
/// its header announces, all inside the message.
fn check(b: &[u8]) -> Option<(usize, usize)> {
    match parse_cmd(b) {
        Some(Cmd::Submit {
            dir,
            length,
            packets,
            data,
            iso,
            ..
        }) => {
            let dl = if dir == DIR_OUT { length as usize } else { 0 };
            assert_eq!(data.len(), dl);
            assert_eq!(iso.len(), if packets > 0 { packets as usize } else { 0 });
            assert!(48 + data.len() + 16 * iso.len() <= b.len());
            Some((data.len(), iso.len()))
        }
        Some(Cmd::Unlink { .. }) => Some((0, 0)),
        None => None,
    }
}

/// USB/IP command parsing (USB/IP protocol, CMD_SUBMIT and CMD_UNLINK): any message of up to 52
/// bytes is parsed or refused without panicking, and a CMD_SUBMIT's OUT data lies inside it.
// TRLC-LINKS: REQ-SIM-060
#[kani::proof]
#[kani::unwind(6)]
fn parse_cmd_short_message() {
    let buf: [u8; 52] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= buf.len());
    let r = check(&buf[..len]);
    kani::cover!(matches!(r, Some((d, 0)) if d > 0));
    kani::cover!(r.is_none() && len >= 48);
}

/// USB/IP command parsing with one iso descriptor (64-byte CMD_SUBMIT): the descriptors a header
/// announces are read only when the message holds them.
// TRLC-LINKS: REQ-SIM-060
#[kani::proof]
#[kani::unwind(3)]
fn parse_cmd_iso_descriptor() {
    let buf: [u8; 64] = kani::any();
    // IN direction: no OUT data, so the bytes after the header are descriptors
    kani::assume(u32::from_be_bytes([buf[0x0C], buf[0x0D], buf[0x0E], buf[0x0F]]) == 1);
    let r = check(&buf);
    kani::cover!(matches!(r, Some((0, 1))));
    kani::cover!(r.is_none());
}
