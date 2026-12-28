//! Inputs found by the fuzz target (fuzz/fuzz_targets/usbip.rs), kept as regression tests.

use std::io::Cursor;

// TRLC-LINKS: REQ-SIM-060
/// A RET_SUBMIT whose actual_length (0xFFFFFFFA) and ISO packet count come from the peer:
/// reading it must fail cleanly, not allocate gigabytes.
#[test]
fn ret_submit_with_huge_lengths_is_rejected() {
    let mut b = [0u8; 48];
    b[..16].copy_from_slice(&[0x25, 0, 0, 0, 0, 0, 0, 0xf9, 0xff, 0, 0, 0, 0, 0, 0, 0]);
    b[16..32].copy_from_slice(&[
        0, 0, 0, 0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfa, 0, 0, 0, 0,
    ]);
    let r = usbip::proto::read_ret(&mut Cursor::new(&b[..]), |seq| seq & 1 == 1);
    // rejected by the length check, before any buffer is sized (not an EOF after a huge one)
    assert_eq!(
        r.err().map(|e| e.kind()),
        Some(std::io::ErrorKind::InvalidData)
    );
}
