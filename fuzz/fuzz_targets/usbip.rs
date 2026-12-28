// ENGMODEL-OWNER-UNIT: FU-USBIP
//! USB/IP messages from the network (any client may connect): the command, reply and device
//! record decoders and the stream readers report errors, never panic.
#![no_main]
use libfuzzer_sys::fuzz_target;
use std::io::Cursor;
use usbip::{desc, proto};

fuzz_target!(|data: &[u8]| {
    let _ = proto::parse_cmd(data);
    let _ = proto::DeviceRecord::decode(data);
    let _ = desc::EpInfo::parse(data);
    let _ = proto::read_cmd_raw(&mut Cursor::new(data));
    let _ = proto::read_ret(&mut Cursor::new(data), |seq| seq & 1 == 1);
});
