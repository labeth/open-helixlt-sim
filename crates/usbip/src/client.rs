// ENGMODEL-OWNER-UNIT: FU-USBIP
//! A minimal blocking USB/IP client (the part `usbip attach` + `vhci-hcd` do), for tests and
//! for tools that drive the simulated device from userspace without the kernel.

use crate::proto::{self, CmdSubmit, DeviceRecord, IsoDesc, Ret};
pub use crate::testhost::Setup;
use std::collections::BTreeMap;
use std::io::{self, Read, Write};
use std::net::{TcpStream, ToSocketAddrs};

// TRLC-LINKS: REQ-SIM-060
/// OP_REQ_DEVLIST: the exported devices with their interface triples.
pub fn devlist(addr: impl ToSocketAddrs) -> io::Result<Vec<DeviceRecord>> {
    let mut s = TcpStream::connect(addr)?;
    let mut req = proto::VERSION.to_be_bytes().to_vec();
    req.extend(proto::OP_REQ_DEVLIST.to_be_bytes());
    req.extend(0u32.to_be_bytes());
    s.write_all(&req)?;
    let mut h = [0u8; 12];
    s.read_exact(&mut h)?;
    let n = u32::from_be_bytes(h[8..12].try_into().unwrap());
    let mut v = Vec::new();
    for _ in 0..n {
        let mut b = vec![0u8; 312];
        s.read_exact(&mut b)?;
        let mut d = DeviceRecord::decode(&b).unwrap();
        for i in d.interfaces.iter_mut() {
            let mut t = [0u8; 4];
            s.read_exact(&mut t)?;
            *i = (t[0], t[1], t[2]);
        }
        v.push(d);
    }
    Ok(v)
}

/// One transfer request for [`Client::submit`]: endpoint number, direction, URB flags,
/// buffer length, SETUP packet (control), OUT data and iso packet descriptors.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Transfer<'a> {
    pub ep: u8,
    pub dir_in: bool,
    pub flags: u32,
    pub length: u32,
    pub setup: [u8; 8],
    pub data: &'a [u8],
    pub iso: &'a [IsoDesc],
}

pub struct Client {
    s: TcpStream,
    seq: u32,
    pub device: DeviceRecord,
    dirs: BTreeMap<u32, bool>,
    /// Replies read while waiting for another seq.
    early: Vec<Ret>,
}

impl Client {
    // TRLC-LINKS: REQ-SIM-060
    /// OP_REQ_IMPORT of `busid`.
    pub fn import(addr: impl ToSocketAddrs, busid: &str) -> io::Result<Client> {
        let mut s = TcpStream::connect(addr)?;
        s.set_nodelay(true)?;
        let mut req = proto::VERSION.to_be_bytes().to_vec();
        req.extend(proto::OP_REQ_IMPORT.to_be_bytes());
        req.extend(0u32.to_be_bytes());
        let mut b = busid.as_bytes().to_vec();
        b.resize(32, 0);
        req.extend(b);
        s.write_all(&req)?;
        let mut h = [0u8; 8];
        s.read_exact(&mut h)?;
        if u32::from_be_bytes(h[4..8].try_into().unwrap()) != 0 {
            return Err(io::Error::new(
                io::ErrorKind::ConnectionRefused,
                "import refused",
            ));
        }
        let mut d = vec![0u8; 312];
        s.read_exact(&mut d)?;
        Ok(Client {
            s,
            seq: 0,
            device: DeviceRecord::decode(&d).unwrap(),
            dirs: BTreeMap::new(),
            early: Vec::new(),
        })
    }

    // TRLC-LINKS: REQ-SIM-060
    /// Send CMD_SUBMIT for `t` with the next seqnum; returns the seqnum.
    pub fn submit(&mut self, t: Transfer<'_>) -> io::Result<u32> {
        self.seq += 1;
        let dir = if t.dir_in {
            proto::DIR_IN
        } else {
            proto::DIR_OUT
        };
        let m = CmdSubmit {
            seq: self.seq,
            devid: self.device.devid(),
            dir,
            ep: t.ep as u32,
            flags: t.flags,
            length: t.length,
            setup: t.setup,
            data: t.data,
            iso: t.iso,
        }
        .encode();
        self.dirs.insert(self.seq, t.dir_in);
        self.s.write_all(&m)?;
        Ok(self.seq)
    }

    // TRLC-LINKS: REQ-SIM-060
    pub fn unlink(&mut self, seq: u32) -> io::Result<u32> {
        self.seq += 1;
        self.dirs.insert(self.seq, false);
        self.s
            .write_all(&proto::cmd_unlink(self.seq, self.device.devid(), seq))?;
        Ok(self.seq)
    }

    // TRLC-LINKS: REQ-SIM-060
    /// Next reply from the server.
    pub fn recv(&mut self) -> io::Result<Ret> {
        if !self.early.is_empty() {
            return Ok(self.early.remove(0));
        }
        let dirs = &self.dirs;
        let r = proto::read_ret(&mut self.s, |s| dirs.get(&s).copied().unwrap_or(false))?;
        self.dirs.remove(&r.seq);
        Ok(r)
    }

    // TRLC-LINKS: REQ-SIM-060
    /// Wait for the reply to `seq`, keeping others for later [`recv`](Self::recv) calls.
    pub fn wait(&mut self, seq: u32) -> io::Result<Ret> {
        if let Some(i) = self.early.iter().position(|r| r.seq == seq) {
            return Ok(self.early.remove(i));
        }
        loop {
            let dirs = &self.dirs;
            let r = proto::read_ret(&mut self.s, |s| dirs.get(&s).copied().unwrap_or(false))?;
            self.dirs.remove(&r.seq);
            if r.seq == seq {
                return Ok(r);
            }
            self.early.push(r);
        }
    }

    // TRLC-LINKS: REQ-SIM-060
    /// Control transfer with an IN data stage of up to `len` bytes (bmRequestType bit 7 set).
    pub fn control_in(&mut self, s: Setup, len: u16) -> io::Result<Ret> {
        let s = self.submit(Transfer {
            dir_in: true,
            length: len as u32,
            setup: s.device_to_host().packet(len),
            ..Transfer::default()
        })?;
        self.wait(s)
    }

    // TRLC-LINKS: REQ-SIM-060
    /// Control transfer with `data` as OUT data stage (bmRequestType bit 7 clear).
    pub fn control_out(&mut self, s: Setup, data: &[u8]) -> io::Result<Ret> {
        let s = self.submit(Transfer {
            length: data.len() as u32,
            setup: s.host_to_device().packet(data.len() as u16),
            data,
            ..Transfer::default()
        })?;
        self.wait(s)
    }

    // TRLC-LINKS: REQ-SIM-060
    pub fn bulk_out(&mut self, ep: u8, data: &[u8]) -> io::Result<Ret> {
        let s = self.submit(Transfer {
            ep: ep & 0x0F,
            length: data.len() as u32,
            data,
            ..Transfer::default()
        })?;
        self.wait(s)
    }

    // TRLC-LINKS: REQ-SIM-060
    pub fn bulk_in(&mut self, ep: u8, len: u32) -> io::Result<Ret> {
        let s = self.submit(Transfer {
            ep: ep & 0x0F,
            dir_in: true,
            length: len,
            ..Transfer::default()
        })?;
        self.wait(s)
    }
}
