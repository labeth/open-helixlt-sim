// ENGMODEL-OWNER-UNIT: FU-USBIP
//! USB/IP wire format, per Linux `Documentation/usb/usbip_protocol.rst` (protocol version
//! 0x0111). All fields are big-endian. The iso packet descriptor is 16 bytes (offset, length,
//! actual_length, status), as `struct usbip_iso_packet_descriptor` in
//! `include/uapi/linux/usbip.h`.

use std::io::{self, Read};

pub const VERSION: u16 = 0x0111;
pub const OP_REQ_DEVLIST: u16 = 0x8005;
pub const OP_REP_DEVLIST: u16 = 0x0005;
pub const OP_REQ_IMPORT: u16 = 0x8003;
pub const OP_REP_IMPORT: u16 = 0x0003;
pub const CMD_SUBMIT: u32 = 1;
pub const CMD_UNLINK: u32 = 2;
pub const RET_SUBMIT: u32 = 3;
pub const RET_UNLINK: u32 = 4;
pub const DIR_OUT: u32 = 0;
pub const DIR_IN: u32 = 1;
/// `USBIP_URB_ZERO_PACKET`.
pub const URB_ZERO_PACKET: u32 = 0x0040;
/// `USBIP_URB_ISO_ASAP`.
pub const URB_ISO_ASAP: u32 = 0x0002;
/// Linux `enum usb_device_speed`.
pub const SPEED_FULL: u32 = 2;
pub const SPEED_HIGH: u32 = 3;

// Linux errno values used in RET_SUBMIT/RET_UNLINK status.
pub const EPIPE: i32 = 32;
pub const EPROTO: i32 = 71;
pub const EOVERFLOW: i32 = 75;
pub const ECONNRESET: i32 = 104;
pub const ESHUTDOWN: i32 = 108;

/// The exported device as listed by OP_REP_DEVLIST / OP_REP_IMPORT.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct DeviceRecord {
    pub path: String,
    pub busid: String,
    pub busnum: u32,
    pub devnum: u32,
    pub speed: u32,
    pub vid: u16,
    pub pid: u16,
    pub bcd_device: u16,
    pub class: u8,
    pub subclass: u8,
    pub protocol: u8,
    pub config_value: u8,
    pub num_configs: u8,
    /// (class, subclass, protocol) of alternate setting 0 of each interface.
    pub interfaces: Vec<(u8, u8, u8)>,
}

impl DeviceRecord {
    // TRLC-LINKS: REQ-SIM-060
    pub fn devid(&self) -> u32 {
        (self.busnum << 16) | self.devnum
    }

    // TRLC-LINKS: REQ-SIM-060
    /// The 312-byte device block (path ... bNumInterfaces).
    pub fn encode(&self) -> Vec<u8> {
        let mut v = Vec::with_capacity(312);
        let mut path = self.path.as_bytes().to_vec();
        path.resize(256, 0);
        let mut bus = self.busid.as_bytes().to_vec();
        bus.resize(32, 0);
        v.extend(path);
        v.extend(bus);
        v.extend(self.busnum.to_be_bytes());
        v.extend(self.devnum.to_be_bytes());
        v.extend(self.speed.to_be_bytes());
        v.extend(self.vid.to_be_bytes());
        v.extend(self.pid.to_be_bytes());
        v.extend(self.bcd_device.to_be_bytes());
        v.extend([
            self.class,
            self.subclass,
            self.protocol,
            self.config_value,
            self.num_configs,
            self.interfaces.len() as u8,
        ]);
        v
    }

    // TRLC-LINKS: REQ-SIM-060
    pub fn decode(b: &[u8]) -> Option<DeviceRecord> {
        if b.len() < 312 {
            return None;
        }
        let cstr = |s: &[u8]| {
            String::from_utf8_lossy(s.split(|&c| c == 0).next().unwrap_or(&[])).into_owned()
        };
        let u32b = |o: usize| u32::from_be_bytes(b[o..o + 4].try_into().unwrap());
        let u16b = |o: usize| u16::from_be_bytes(b[o..o + 2].try_into().unwrap());
        Some(DeviceRecord {
            path: cstr(&b[0..256]),
            busid: cstr(&b[256..288]),
            busnum: u32b(288),
            devnum: u32b(292),
            speed: u32b(296),
            vid: u16b(300),
            pid: u16b(302),
            bcd_device: u16b(304),
            class: b[306],
            subclass: b[307],
            protocol: b[308],
            config_value: b[309],
            num_configs: b[310],
            interfaces: vec![(0, 0, 0); b[311] as usize],
        })
    }

    // TRLC-LINKS: REQ-SIM-060
    pub fn devlist_reply(devs: &[DeviceRecord]) -> Vec<u8> {
        let mut v = Vec::new();
        v.extend(VERSION.to_be_bytes());
        v.extend(OP_REP_DEVLIST.to_be_bytes());
        v.extend(0u32.to_be_bytes());
        v.extend((devs.len() as u32).to_be_bytes());
        for d in devs {
            v.extend(d.encode());
            for &(c, s, p) in &d.interfaces {
                v.extend([c, s, p, 0]);
            }
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-060
    pub fn import_reply(dev: Option<&DeviceRecord>) -> Vec<u8> {
        let mut v = Vec::new();
        v.extend(VERSION.to_be_bytes());
        v.extend(OP_REP_IMPORT.to_be_bytes());
        match dev {
            Some(d) => {
                v.extend(0u32.to_be_bytes());
                v.extend(d.encode());
            }
            None => v.extend(1u32.to_be_bytes()),
        }
        v
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct IsoDesc {
    pub offset: u32,
    pub length: u32,
    pub actual: u32,
    pub status: i32,
}

impl IsoDesc {
    // TRLC-LINKS: REQ-SIM-060
    fn encode(&self, v: &mut Vec<u8>) {
        v.extend(self.offset.to_be_bytes());
        v.extend(self.length.to_be_bytes());
        v.extend(self.actual.to_be_bytes());
        v.extend(self.status.to_be_bytes());
    }
    // TRLC-LINKS: REQ-SIM-060
    fn decode(b: &[u8]) -> IsoDesc {
        let g = |o: usize| u32::from_be_bytes(b[o..o + 4].try_into().unwrap());
        IsoDesc {
            offset: g(0),
            length: g(4),
            actual: g(8),
            status: g(12) as i32,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Cmd {
    Submit {
        seq: u32,
        devid: u32,
        dir: u32,
        ep: u32,
        flags: u32,
        length: u32,
        start_frame: i32,
        /// As sent: the packet count for iso, 0 or 0xFFFFFFFF (-1) otherwise.
        packets: i32,
        interval: u32,
        setup: [u8; 8],
        data: Vec<u8>,
        iso: Vec<IsoDesc>,
    },
    Unlink {
        seq: u32,
        devid: u32,
        unlink_seq: u32,
    },
}

// TRLC-LINKS: REQ-SIM-060
fn be32(b: &[u8], o: usize) -> u32 {
    u32::from_be_bytes(b[o..o + 4].try_into().unwrap())
}

// TRLC-LINKS: REQ-SIM-060
/// Number of iso descriptors announced by a header (`number_of_packets`; 0 and -1 mean none).
fn iso_count(hdr: &[u8]) -> usize {
    let n = be32(hdr, 0x20) as i32;
    if n > 0 {
        n as usize
    } else {
        0
    }
}

// TRLC-LINKS: REQ-SIM-060
/// Read one CMD_SUBMIT/CMD_UNLINK from the stream, returning its raw bytes (for the replay log).
pub fn read_cmd_raw(r: &mut impl Read) -> io::Result<Vec<u8>> {
    let mut hdr = vec![0u8; 48];
    r.read_exact(&mut hdr)?;
    let cmd = be32(&hdr, 0);
    match cmd {
        CMD_SUBMIT => {
            let dir = be32(&hdr, 0x0C);
            let len = be32(&hdr, 0x18) as usize;
            let np = iso_count(&hdr);
            if len > 16 << 20 || np > 4096 {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "CMD_SUBMIT too large",
                ));
            }
            let extra = if dir == DIR_OUT { len } else { 0 } + 16 * np;
            let mut rest = vec![0u8; extra];
            r.read_exact(&mut rest)?;
            hdr.extend(rest);
            Ok(hdr)
        }
        CMD_UNLINK => Ok(hdr),
        _ => Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("bad USB/IP command {cmd:#x}"),
        )),
    }
}

// TRLC-LINKS: REQ-SIM-060
pub fn parse_cmd(b: &[u8]) -> Option<Cmd> {
    if b.len() < 48 {
        return None;
    }
    match be32(b, 0) {
        CMD_SUBMIT => {
            let dir = be32(b, 0x0C);
            let length = be32(b, 0x18);
            let np = iso_count(b);
            let dl = if dir == DIR_OUT { length as usize } else { 0 };
            if b.len() < 48 + dl + 16 * np {
                return None;
            }
            let mut setup = [0u8; 8];
            setup.copy_from_slice(&b[0x28..0x30]);
            let iso = (0..np)
                .map(|i| IsoDesc::decode(&b[48 + dl + 16 * i..]))
                .collect();
            Some(Cmd::Submit {
                seq: be32(b, 4),
                devid: be32(b, 8),
                dir,
                ep: be32(b, 0x10),
                flags: be32(b, 0x14),
                length,
                start_frame: be32(b, 0x1C) as i32,
                packets: be32(b, 0x20) as i32,
                interval: be32(b, 0x24),
                setup,
                data: b[48..48 + dl].to_vec(),
                iso,
            })
        }
        CMD_UNLINK => Some(Cmd::Unlink {
            seq: be32(b, 4),
            devid: be32(b, 8),
            unlink_seq: be32(b, 0x14),
        }),
        _ => None,
    }
}

// TRLC-LINKS: REQ-SIM-060
/// The common header words: command, seqnum, devid, direction, ep.
fn basic(words: [u32; 5]) -> Vec<u8> {
    let mut v = Vec::with_capacity(48);
    for x in words {
        v.extend(x.to_be_bytes());
    }
    v
}

/// The fields of a RET_SUBMIT. `data` is sent only for IN (iso: packed, without the gaps);
/// devid, direction and ep are 0 in server replies.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RetSubmit<'a> {
    pub seq: u32,
    pub status: i32,
    pub actual: u32,
    pub start_frame: i32,
    pub packets: i32,
    pub error_count: u32,
    pub data: &'a [u8],
    pub iso: &'a [IsoDesc],
}

impl RetSubmit<'_> {
    // TRLC-LINKS: REQ-SIM-060
    /// A reply without data or iso descriptors: `seq`, `status`, and `packets` as sent.
    pub fn bare(seq: u32, status: i32, packets: i32) -> Self {
        RetSubmit {
            seq,
            status,
            packets,
            ..Default::default()
        }
    }

    // TRLC-LINKS: REQ-SIM-060
    /// RET_SUBMIT bytes.
    pub fn encode(&self) -> Vec<u8> {
        let mut v = basic([RET_SUBMIT, self.seq, 0, 0, 0]);
        v.extend(self.status.to_be_bytes());
        v.extend(self.actual.to_be_bytes());
        v.extend(self.start_frame.to_be_bytes());
        v.extend(self.packets.to_be_bytes());
        v.extend(self.error_count.to_be_bytes());
        v.extend([0u8; 8]);
        v.extend_from_slice(self.data);
        for d in self.iso {
            d.encode(&mut v);
        }
        v
    }
}

// TRLC-LINKS: REQ-SIM-060
pub fn ret_unlink(seq: u32, status: i32) -> Vec<u8> {
    let mut v = basic([RET_UNLINK, seq, 0, 0, 0]);
    v.extend(status.to_be_bytes());
    v.extend([0u8; 24]);
    v
}

/// The fields of a CMD_SUBMIT (client side: the in-crate client and tests). `data` is sent
/// only for OUT; the packet count is -1 without iso descriptors.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CmdSubmit<'a> {
    pub seq: u32,
    pub devid: u32,
    pub dir: u32,
    pub ep: u32,
    pub flags: u32,
    pub length: u32,
    pub setup: [u8; 8],
    pub data: &'a [u8],
    pub iso: &'a [IsoDesc],
}

impl CmdSubmit<'_> {
    // TRLC-LINKS: REQ-SIM-060
    /// CMD_SUBMIT bytes.
    pub fn encode(&self) -> Vec<u8> {
        let mut v = basic([CMD_SUBMIT, self.seq, self.devid, self.dir, self.ep]);
        let np: i32 = if self.iso.is_empty() {
            -1
        } else {
            self.iso.len() as i32
        };
        v.extend(self.flags.to_be_bytes());
        v.extend(self.length.to_be_bytes());
        v.extend(0i32.to_be_bytes());
        v.extend(np.to_be_bytes());
        v.extend(0u32.to_be_bytes());
        v.extend(self.setup);
        if self.dir == DIR_OUT {
            v.extend_from_slice(self.data);
        }
        for d in self.iso {
            d.encode(&mut v);
        }
        v
    }
}

// TRLC-LINKS: REQ-SIM-060
pub fn cmd_unlink(seq: u32, devid: u32, unlink_seq: u32) -> Vec<u8> {
    let mut v = basic([CMD_UNLINK, seq, devid, 0, 0]);
    v.extend(unlink_seq.to_be_bytes());
    v.extend([0u8; 24]);
    v
}

/// A parsed RET_SUBMIT or RET_UNLINK (client side).
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Ret {
    pub cmd: u32,
    pub seq: u32,
    pub status: i32,
    pub actual: u32,
    pub start_frame: i32,
    pub packets: i32,
    pub error_count: u32,
    pub data: Vec<u8>,
    pub iso: Vec<IsoDesc>,
}

// TRLC-LINKS: REQ-SIM-060
/// Read one reply; `dir_in(seq)` tells whether data follows (the client knows from its seq).
pub fn read_ret(r: &mut impl Read, dir_in: impl Fn(u32) -> bool) -> io::Result<Ret> {
    let mut h = [0u8; 48];
    r.read_exact(&mut h)?;
    let cmd = be32(&h, 0);
    let seq = be32(&h, 4);
    let status = be32(&h, 0x14) as i32;
    if cmd == RET_UNLINK {
        return Ok(Ret {
            cmd,
            seq,
            status,
            actual: 0,
            start_frame: 0,
            packets: 0,
            error_count: 0,
            data: vec![],
            iso: vec![],
        });
    }
    let actual = be32(&h, 0x18);
    let np = iso_count(&h);
    // The peer's lengths size the buffers: the same bounds as CMD_SUBMIT (read_cmd_raw).
    if actual as usize > 16 << 20 || np > 4096 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "RET_SUBMIT too large",
        ));
    }
    let mut data = vec![0u8; if dir_in(seq) { actual as usize } else { 0 }];
    r.read_exact(&mut data)?;
    let mut raw = vec![0u8; 16 * np];
    r.read_exact(&mut raw)?;
    Ok(Ret {
        cmd,
        seq,
        status,
        actual,
        start_frame: be32(&h, 0x1C) as i32,
        packets: be32(&h, 0x20) as i32,
        error_count: be32(&h, 0x24),
        data,
        iso: (0..np).map(|i| IsoDesc::decode(&raw[16 * i..])).collect(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record() -> DeviceRecord {
        DeviceRecord {
            path: "/sys/x".into(),
            busid: "1-1".into(),
            busnum: 1,
            devnum: 2,
            speed: SPEED_HIGH,
            vid: 0x1209,
            pid: 1,
            bcd_device: 0x100,
            class: 0xEF,
            subclass: 2,
            protocol: 1,
            config_value: 1,
            num_configs: 1,
            interfaces: vec![(0xFF, 0, 0), (1, 1, 0x20)],
        }
    }

    // TRLC-LINKS: REQ-SIM-060
    #[test]
    fn device_record_layout() {
        let d = record();
        let e = d.encode();
        assert_eq!(e.len(), 0x138);
        // Offsets of the doc's OP_REP_DEVLIST table minus the 0xC header.
        assert_eq!(&e[0x100..0x104], b"1-1\0");
        assert_eq!(&e[0x12C..0x12E], &[0x12, 0x09]);
        let mut back = DeviceRecord::decode(&e).unwrap();
        back.interfaces = d.interfaces.clone();
        assert_eq!(back, d);
    }

    // TRLC-LINKS: REQ-SIM-060
    #[test]
    fn devlist_and_import_replies() {
        let d = record();
        let r = DeviceRecord::devlist_reply(std::slice::from_ref(&d));
        assert_eq!(r.len(), 12 + 312 + 8);
        assert_eq!(&r[0..8], &[0x01, 0x11, 0x00, 0x05, 0, 0, 0, 0]);
        assert_eq!(&r[0x144..0x148], &[0xFF, 0, 0, 0]);
        let sizes = (
            DeviceRecord::import_reply(Some(&d)).len(),
            DeviceRecord::import_reply(None).len(),
        );
        assert_eq!(sizes, (0x140, 8));
    }

    // TRLC-LINKS: REQ-SIM-060
    #[test]
    fn cmd_submit_round_trip() {
        let desc = |offset| IsoDesc {
            offset,
            length: 4,
            actual: 0,
            status: 0,
        };
        let iso = [desc(0), desc(4)];
        let c = CmdSubmit {
            seq: 7,
            devid: 0x10002,
            dir: DIR_OUT,
            ep: 2,
            flags: URB_ISO_ASAP,
            length: 8,
            setup: [0; 8],
            data: &[1, 2, 3, 4, 5, 6, 7, 8],
            iso: &iso,
        }
        .encode();
        assert_eq!(c.len(), 48 + 8 + 32);
        let raw = read_cmd_raw(&mut &c[..]).unwrap();
        assert_eq!(raw, c);
        let Some(Cmd::Submit {
            seq,
            ep,
            data,
            iso: i,
            packets,
            ..
        }) = parse_cmd(&raw)
        else {
            panic!("not a submit")
        };
        assert_eq!(
            (seq, ep, packets, data),
            (7, 2, 2, vec![1, 2, 3, 4, 5, 6, 7, 8])
        );
        assert_eq!(i, iso.to_vec());
    }

    // TRLC-LINKS: REQ-SIM-060
    #[test]
    fn unlink_and_reply_layouts() {
        let u = cmd_unlink(9, 0x10002, 7);
        let unlink = Cmd::Unlink {
            seq: 9,
            devid: 0x10002,
            unlink_seq: 7,
        };
        assert_eq!(parse_cmd(&u), Some(unlink));
        let r = RetSubmit::bare(7, -EPIPE, 0).encode();
        assert_eq!(r.len(), 48);
        let back = read_ret(&mut &r[..], |_| true).unwrap();
        assert_eq!((back.cmd, back.seq, back.status), (RET_SUBMIT, 7, -32));
        assert_eq!(ret_unlink(9, -ECONNRESET).len(), 48);
    }
}
