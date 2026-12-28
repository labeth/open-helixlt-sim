// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! The boot ROM's USB DFU download device (UM10503 §5.3.6.5, Fig. 21) as a
//! `sim_core::usb::UsbDevicePort`, so a host (the usbip crate, or dfu-util through USB/IP) can
//! enumerate it and download a boot image.
//!
//! Documented by the UM: DFU class; vendor/product ID 0x1FC9/0x000C unless OTP USB_ID_ENABLE
//! (Table 14); USB0 high/full speed; the received image needs a header (Table 22) and is
//! "processed accordingly to address 0x1000 0000 and executed from there". Not documented and
//! chosen here (docs/open-questions.md): the descriptor details (no strings, DFU 1.1 functional
//! descriptor with download only, wTransferSize 2048, bwPollTimeout 0), and manifestation
//! (not tolerant: after a good image the device leaves the bus and the image runs).
//! Protocol per the USB DFU 1.1 specification (§6.1 download, §6.1.2 GETSTATUS, Table A.1 states).

use crate::bootrom::ImageHeader;
use sim_core::usb::{DataPid, Handshake, InResponse, UsbDevicePort, UsbSpeed, UsbToken};
use sim_core::Ps;

/// DFU states (DFU 1.1 §6.1.2 / Table A.1).
pub mod state {
    pub const DFU_IDLE: u8 = 2;
    pub const DNLOAD_SYNC: u8 = 3;
    pub const DNLOAD_IDLE: u8 = 5;
    pub const MANIFEST_SYNC: u8 = 6;
    pub const MANIFEST: u8 = 7;
    pub const MANIFEST_WAIT_RESET: u8 = 8;
    pub const ERROR: u8 = 10;
}

/// DFU status codes (DFU 1.1 §6.1.2).
pub mod status {
    pub const OK: u8 = 0x00;
    pub const ERR_VERIFY: u8 = 0x07;
    pub const ERR_NOTDONE: u8 = 0x09;
    pub const ERR_STALLEDPKT: u8 = 0x0F;
}

pub const TRANSFER_SIZE: u16 = 2048;
/// SRAM the image goes to (§5.3.6.5).
pub const DFU_LOAD_ADDR: u32 = 0x1000_0000;

/// A validated image the board must place in memory and run.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct DfuBoot {
    pub header: ImageHeader,
    /// Bytes for 0x1000_0000 (the image after the 16-byte header).
    pub image: Vec<u8>,
    pub sp: u32,
    pub pc: u32,
}

#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Ctl {
    Idle,
    /// IN data stage: remaining bytes, next PID, a zero-length packet still owed.
    InData(Vec<u8>, DataPid, bool),
    /// The request was refused: the data/status stage answers STALL.
    Stalled,
    /// OUT data stage: request, expected length, collected bytes.
    OutData([u8; 8], usize, Vec<u8>),
    /// Waiting for the zero-length status packet (IN status after OUT data / no data).
    StatusIn,
    /// Waiting for the host's zero-length OUT status (after IN data).
    StatusOut,
}

#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct DfuBootDevice {
    pub vid: u16,
    pub pid: u16,
    vbus: bool,
    attached: bool,
    speed: Option<UsbSpeed>,
    host_hs: bool,
    addr: u8,
    pending_addr: Option<u8>,
    configured: u8,
    ctl: Ctl,
    last_out_pid: Option<DataPid>,
    pub dfu_state: u8,
    pub dfu_status: u8,
    data: Vec<u8>,
    next_block: u16,
    boot: Option<DfuBoot>,
    /// Max image size: the 128 KiB SRAM at 0x1000_0000.
    pub max_image: usize,
    leave_bus: bool,
    /// USB0 is high-speed capable; USB1 (on-chip PHY) is full speed only (§5.3.6.5).
    pub hs_capable: bool,
}

/// A control request's outcome: data for an IN data stage, none, or refused (STALL).
type Reply = Result<Option<Vec<u8>>, ()>;

// TRLC-LINKS: REQ-SIM-014
fn w_value(req: [u8; 8]) -> u16 {
    u16::from_le_bytes([req[2], req[3]])
}

// TRLC-LINKS: REQ-SIM-014
fn w_length(req: [u8; 8]) -> usize {
    u16::from_le_bytes([req[6], req[7]]) as usize
}

// TRLC-LINKS: REQ-SIM-014, REQ-SIM-061
/// The control stage after a no-OUT-data SETUP was handled.
fn next_stage(r: Reply, is_in: bool, len: usize) -> Ctl {
    match r {
        Ok(Some(d)) if is_in => {
            let zlp = d.len() < len && d.len() % 64 == 0;
            Ctl::InData(d, DataPid::Data1, zlp)
        }
        Ok(_) => Ctl::StatusIn,
        Err(()) => Ctl::Stalled,
    }
}

impl DfuBootDevice {
    // TRLC-LINKS: REQ-SIM-014
    /// `otp_ids`: Some((vid, pid)) when OTP USB_ID_ENABLE is set (Table 14/15).
    pub fn new(otp_ids: Option<(u16, u16)>) -> Self {
        let (vid, pid) = otp_ids.unwrap_or((0x1FC9, 0x000C));
        DfuBootDevice {
            vid,
            pid,
            vbus: false,
            attached: true,
            speed: None,
            host_hs: false,
            addr: 0,
            pending_addr: None,
            configured: 0,
            ctl: Ctl::Idle,
            last_out_pid: None,
            dfu_state: state::DFU_IDLE,
            dfu_status: status::OK,
            data: vec![],
            next_block: 0,
            boot: None,
            max_image: 128 * 1024,
            leave_bus: false,
            hs_capable: true,
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// The validated image, once manifestation has run (the ROM then jumps to it).
    pub fn take_boot(&mut self) -> Option<DfuBoot> {
        self.boot.take()
    }

    // TRLC-LINKS: REQ-SIM-014
    fn device_descriptor(&self) -> Vec<u8> {
        let mut d = vec![18, 1, 0x00, 0x02, 0, 0, 0, 64];
        d.extend_from_slice(&self.vid.to_le_bytes());
        d.extend_from_slice(&self.pid.to_le_bytes());
        d.extend_from_slice(&[0x00, 0x01, 0, 0, 0, 1]);
        d
    }
    // TRLC-LINKS: REQ-SIM-014
    fn config_descriptor(&self) -> Vec<u8> {
        let mut c = vec![9, 2, 0, 0, 1, 1, 0, 0x80, 50];
        // Interface 0: DFU class (0xFE), subclass 1, protocol 2 = DFU mode.
        c.extend_from_slice(&[9, 4, 0, 0, 0, 0xFE, 0x01, 0x02, 0]);
        // DFU functional descriptor: bitCanDnload, detach timeout, transfer size, DFU 1.1.
        c.extend_from_slice(&[9, 0x21, 0x01, 0xFF, 0x00]);
        c.extend_from_slice(&TRANSFER_SIZE.to_le_bytes());
        c.extend_from_slice(&0x0110u16.to_le_bytes());
        let n = c.len() as u16;
        c[2..4].copy_from_slice(&n.to_le_bytes());
        c
    }

    // TRLC-LINKS: REQ-SIM-014
    fn status_reply(&mut self) -> Vec<u8> {
        // GETSTATUS also drives the state machine (DFU 1.1 §6.1.2).
        match self.dfu_state {
            state::DNLOAD_SYNC => self.dfu_state = state::DNLOAD_IDLE,
            state::MANIFEST_SYNC => self.manifest(),
            _ => {}
        }
        vec![self.dfu_status, 0, 0, 0, self.dfu_state, 0]
    }

    // TRLC-LINKS: REQ-SIM-014
    fn manifest(&mut self) {
        let Some((header, n)) = self.checked_image() else {
            self.dfu_state = state::ERROR;
            self.dfu_status = status::ERR_VERIFY;
            return;
        };
        let image = self.data[16..16 + n].to_vec();
        let w = |o: usize| u32::from_le_bytes(image[o..o + 4].try_into().unwrap());
        let (sp, pc) = (w(0), w(4));
        self.boot = Some(DfuBoot {
            header,
            image,
            sp,
            pc,
        });
        self.dfu_state = state::MANIFEST;
        // Not manifestation tolerant: once this GETSTATUS completes the image runs and the
        // ROM's device leaves the bus.
        self.leave_bus = true;
    }

    // TRLC-LINKS: REQ-SIM-014
    /// The downloaded header and image length when the image may boot: USB boot needs a valid
    /// header (Table 22); plain images only on a non-AES part.
    fn checked_image(&self) -> Option<(ImageHeader, usize)> {
        let h = ImageHeader::parse(self.data.get(..16)?.try_into().unwrap());
        let n = h.image_bytes() as usize;
        let fits = n != 0 && n <= self.max_image && self.data.len() >= 16 + n;
        (h.valid_plain() && fits).then_some((h, n))
    }

    // TRLC-LINKS: REQ-SIM-014
    fn standard(&mut self, req: [u8; 8]) -> Reply {
        if req[0] & 0x80 != 0 {
            self.standard_in(req)
        } else {
            self.standard_out(req)
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Standard device-to-host requests (USB 2.0 §9.4).
    fn standard_in(&mut self, req: [u8; 8]) -> Reply {
        match (req[0], req[1]) {
            (0x80, 6) => self.descriptor(req),
            (0x80, 8) => Ok(Some(vec![self.configured])),
            (0x80, 0) => Ok(Some(vec![0, 0])),
            (0x81, 10) => Ok(Some(vec![0])),
            _ => Err(()),
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// GET_DESCRIPTOR: device or configuration, cut to wLength.
    fn descriptor(&self, req: [u8; 8]) -> Reply {
        let mut v = match w_value(req) >> 8 {
            1 => self.device_descriptor(),
            2 => self.config_descriptor(),
            _ => return Err(()),
        };
        v.truncate(w_length(req));
        Ok(Some(v))
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Standard host-to-device requests (USB 2.0 §9.4).
    fn standard_out(&mut self, req: [u8; 8]) -> Reply {
        let value = w_value(req);
        match (req[0], req[1]) {
            (0x00, 5) => self.pending_addr = Some((value & 0x7F) as u8),
            (0x00, 9) => self.configured = value as u8,
            (0x01, 11) => {} // SET_INTERFACE alt 0
            _ => return Err(()),
        }
        Ok(None)
    }

    // TRLC-LINKS: REQ-SIM-014
    fn class(&mut self, req: [u8; 8]) -> Reply {
        match (req[0], req[1]) {
            (0xA1, 3) => Ok(Some(self.status_reply())),  // GETSTATUS
            (0xA1, 5) => Ok(Some(vec![self.dfu_state])), // GETSTATE
            (0x21, 4) => {
                self.clear_status();
                Ok(None)
            }
            (0x21, 6) => {
                // ABORT
                self.dfu_state = state::DFU_IDLE;
                self.data.clear();
                Ok(None)
            }
            (0x21, 1) => self.dnload_end(),
            (0x21, 0) => Ok(None), // DETACH: ignored in DFU mode
            _ => {
                self.dfu_state = state::ERROR;
                self.dfu_status = status::ERR_STALLEDPKT;
                Err(())
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// CLRSTATUS: leave the error state.
    fn clear_status(&mut self) {
        if self.dfu_state == state::ERROR {
            self.dfu_state = state::DFU_IDLE;
            self.dfu_status = status::OK;
        }
    }

    // TRLC-LINKS: REQ-SIM-014
    /// DNLOAD with zero length: end of download (data stage handled elsewhere).
    fn dnload_end(&mut self) -> Reply {
        if self.dfu_state == state::DNLOAD_IDLE {
            self.dfu_state = state::MANIFEST_SYNC;
            return Ok(None);
        }
        self.dfu_state = state::ERROR;
        self.dfu_status = status::ERR_NOTDONE;
        Err(())
    }

    // TRLC-LINKS: REQ-SIM-014
    fn dnload_block(&mut self, req: [u8; 8], data: &[u8]) -> bool {
        let block = w_value(req);
        let ok_state = matches!(self.dfu_state, state::DFU_IDLE | state::DNLOAD_IDLE);
        let fits = data.len() <= TRANSFER_SIZE as usize
            && self.data.len() + data.len() <= self.max_image + 16;
        if !(ok_state && fits) {
            self.dfu_state = state::ERROR;
            self.dfu_status = status::ERR_STALLEDPKT;
            return false;
        }
        if self.dfu_state == state::DFU_IDLE {
            self.data.clear();
            self.next_block = block;
        }
        self.data.extend_from_slice(data);
        self.next_block = block.wrapping_add(1);
        self.dfu_state = state::DNLOAD_SYNC;
        true
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-061
    /// The token addresses this device's control endpoint while it is on the bus.
    fn is_ep0(&self, tok: &UsbToken) -> bool {
        self.attached && tok.addr == self.addr && tok.ep == 0
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-061
    /// An OUT data packet of a control write (with retransmission detection); a complete
    /// DNLOAD block is handed to `dnload_block`.
    fn out_data(
        &mut self,
        (req, len, mut got): ([u8; 8], usize, Vec<u8>),
        pid: DataPid,
        data: &[u8],
    ) -> Handshake {
        if self.last_out_pid == Some(pid) {
            // Retransmission after a lost ACK: acknowledge, do not append.
            self.ctl = Ctl::OutData(req, len, got);
            return Handshake::Ack;
        }
        self.last_out_pid = Some(pid);
        got.extend_from_slice(data);
        if got.len() < len && data.len() >= 64 {
            self.ctl = Ctl::OutData(req, len, got);
            return Handshake::Ack;
        }
        let ok = req[0] == 0x21 && req[1] == 1 && self.dnload_block(req, &got);
        if ok {
            self.ctl = Ctl::StatusIn;
            Handshake::Ack
        } else {
            self.ctl = Ctl::Idle;
            Handshake::Stall
        }
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-061
    /// The next IN data packet; a short packet (or the owed zero-length one) ends the stage.
    fn in_data(&mut self, (mut d, pid, zlp): (Vec<u8>, DataPid, bool), max: usize) -> InResponse {
        let mp = max.min(64);
        let n = d.len().min(mp);
        let pkt: Vec<u8> = d.drain(..n).collect();
        self.ctl = if !d.is_empty() {
            Ctl::InData(d, pid.toggled(), zlp)
        } else if n == mp && zlp {
            Ctl::InData(d, pid.toggled(), false)
        } else {
            Ctl::StatusOut
        };
        InResponse::Data(pid, pkt)
    }
}

impl UsbDevicePort for DfuBootDevice {
    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-061
    fn set_vbus(&mut self, _at: Ps, on: bool) {
        self.vbus = on;
    }
    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-061
    fn pullup(&mut self, _at: Ps) -> Option<UsbSpeed> {
        (self.vbus && self.attached).then_some(UsbSpeed::Full)
    }
    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-061
    fn bus_reset_start(&mut self, _at: Ps, host_hs: bool) {
        self.host_hs = host_hs;
    }
    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-061
    fn bus_reset_end(&mut self, _at: Ps) -> Option<UsbSpeed> {
        if !(self.vbus && self.attached) {
            return None;
        }
        // USB0 is high-speed capable (§5.3.6.5): chirp when the host can answer.
        let s = if self.host_hs && self.hs_capable {
            UsbSpeed::High
        } else {
            UsbSpeed::Full
        };
        self.speed = Some(s);
        self.addr = 0;
        self.configured = 0;
        self.ctl = Ctl::Idle;
        Some(s)
    }
    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-061
    fn sof(&mut self, _at: Ps, _frame: u16) {}
    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-061
    fn suspend(&mut self, _at: Ps) {}
    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-061
    fn resume(&mut self, _at: Ps, _end: bool) {}
    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-061
    fn remote_wakeup(&mut self, _at: Ps) -> bool {
        false
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-061
    fn setup(&mut self, tok: UsbToken, pkt: [u8; 8]) -> Option<Handshake> {
        if !self.is_ep0(&tok) {
            return None;
        }
        self.last_out_pid = None;
        let len = w_length(pkt);
        let is_in = pkt[0] & 0x80 != 0;
        if !is_in && len > 0 {
            self.ctl = Ctl::OutData(pkt, len, vec![]);
            return Some(Handshake::Ack);
        }
        let r = if pkt[0] & 0x60 == 0x20 {
            self.class(pkt)
        } else {
            self.standard(pkt)
        };
        // A SETUP is always ACKed (USB 2.0 §8.5.3); a refused request stalls the next stage.
        self.ctl = next_stage(r, is_in, len);
        Some(Handshake::Ack)
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-061
    fn out(&mut self, tok: UsbToken, pid: DataPid, data: &[u8]) -> Option<Handshake> {
        if !self.is_ep0(&tok) {
            return None;
        }
        Some(match std::mem::replace(&mut self.ctl, Ctl::Idle) {
            Ctl::OutData(req, len, got) => self.out_data((req, len, got), pid, data),
            Ctl::StatusOut | Ctl::InData(..) => {
                // Status stage (or an early status ending the IN stage).
                self.attached &= !self.leave_bus;
                Handshake::Ack
            }
            Ctl::Stalled => {
                self.ctl = Ctl::Stalled;
                Handshake::Stall
            }
            _ => Handshake::Stall,
        })
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-061
    fn ping(&mut self, tok: UsbToken) -> Option<Handshake> {
        self.is_ep0(&tok).then_some(Handshake::Ack)
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-061
    fn input(&mut self, tok: UsbToken, max: usize) -> Option<InResponse> {
        if !self.is_ep0(&tok) {
            return None;
        }
        Some(match std::mem::replace(&mut self.ctl, Ctl::Idle) {
            Ctl::InData(d, pid, zlp) => self.in_data((d, pid, zlp), max),
            Ctl::StatusIn => {
                // Zero-length status packet; SET_ADDRESS takes effect after it (USB 2.0 §9.4.6).
                self.addr = self.pending_addr.take().unwrap_or(self.addr);
                InResponse::Data(DataPid::Data1, vec![])
            }
            stalled @ (Ctl::OutData(..) | Ctl::Stalled) => {
                self.ctl = stalled;
                InResponse::Stall
            }
            _ => InResponse::Stall,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A SETUP packet with wIndex 0.
    fn req(rt: u8, r: u8, (v, l): (u16, u16)) -> [u8; 8] {
        let mut p = [rt, r, 0, 0, 0, 0, 0, 0];
        p[2..4].copy_from_slice(&v.to_le_bytes());
        p[6..8].copy_from_slice(&l.to_le_bytes());
        p
    }
    fn tok(addr: u8) -> UsbToken {
        UsbToken { at: 0, addr, ep: 0 }
    }
    /// A control read: SETUP, IN data until a short packet, OUT status.
    fn ctl_in(d: &mut DfuBootDevice, a: u8, p: [u8; 8]) -> Vec<u8> {
        assert_eq!(d.setup(tok(a), p), Some(Handshake::Ack));
        let mut out = vec![];
        loop {
            let v = match d.input(tok(a), 64).unwrap() {
                InResponse::Data(_, v) => v,
                other => panic!("{other:?}"),
            };
            let n = v.len();
            out.extend(v);
            if n < 64 {
                break;
            }
        }
        assert_eq!(d.out(tok(a), DataPid::Data1, &[]), Some(Handshake::Ack));
        out
    }
    fn ctl_nodata(d: &mut DfuBootDevice, a: u8, p: [u8; 8]) {
        d.setup(tok(a), p);
        let zlp = Some(InResponse::Data(DataPid::Data1, vec![]));
        assert_eq!(d.input(tok(a), 64), zlp);
    }
    /// One DNLOAD block: SETUP, OUT data packets, IN status.
    fn dnload(d: &mut DfuBootDevice, (a, block): (u8, u16), data: &[u8]) {
        d.setup(tok(a), req(0x21, 1, (block, data.len() as u16)));
        let mut pid = DataPid::Data1;
        for c in data.chunks(64) {
            assert_eq!(d.out(tok(a), pid, c), Some(Handshake::Ack));
            pid = pid.toggled();
        }
        let zlp = Some(InResponse::Data(DataPid::Data1, vec![]));
        assert_eq!(d.input(tok(a), 64), zlp);
    }

    // TRLC-LINKS: REQ-SIM-014
    #[test]
    fn enumerate_and_download_boot_image() {
        let mut d = DfuBootDevice::new(None);
        d.set_vbus(0, true);
        assert_eq!(d.pullup(0), Some(UsbSpeed::Full));
        d.bus_reset_start(0, true);
        assert_eq!(d.bus_reset_end(0), Some(UsbSpeed::High));
        let dev = ctl_in(&mut d, 0, req(0x80, 6, (0x0100, 18)));
        assert_eq!((dev[8], dev[9], dev[10], dev[11]), (0xC9, 0x1F, 0x0C, 0x00));
        ctl_nodata(&mut d, 0, req(0x00, 5, (7, 0)));
        let cfg = ctl_in(&mut d, 7, req(0x80, 6, (0x0200, 255)));
        assert_eq!(cfg[9 + 5], 0xFE, "DFU interface class");
        ctl_nodata(&mut d, 7, req(0x00, 9, (1, 0)));
        // Image: header (HASH_SIZE 1 = 512 bytes) + vector table.
        let mut img = vec![0u8; 16 + 512];
        let w0: u32 = 0x1A | (3 << 6) | (0x3F << 8) | (1 << 16);
        img[0..4].copy_from_slice(&w0.to_le_bytes());
        img[12..16].copy_from_slice(&[0xFF; 4]);
        img[16..20].copy_from_slice(&0x1000_4000u32.to_le_bytes());
        img[20..24].copy_from_slice(&0x1000_0101u32.to_le_bytes());
        dnload(&mut d, (7, 0), &img[..300]);
        let st = ctl_in(&mut d, 7, req(0xA1, 3, (0, 6)));
        assert_eq!((st[0], st[4]), (status::OK, state::DNLOAD_IDLE));
        dnload(&mut d, (7, 1), &img[300..]);
        ctl_in(&mut d, 7, req(0xA1, 3, (0, 6)));
        ctl_nodata(&mut d, 7, req(0x21, 1, (2, 0))); // zero-length DNLOAD
        let st = ctl_in(&mut d, 7, req(0xA1, 3, (0, 6)));
        assert_eq!(st[4], state::MANIFEST);
        let b = d.take_boot().unwrap();
        assert_eq!((b.sp, b.pc, b.image.len()), (0x1000_4000, 0x1000_0101, 512));
        assert_eq!(d.pullup(0), None, "the ROM's device leaves the bus");
    }

    // TRLC-LINKS: REQ-SIM-014
    #[test]
    fn image_without_header_is_refused() {
        let mut d = DfuBootDevice::new(Some((0x1234, 0x5678)));
        d.set_vbus(0, true);
        d.bus_reset_start(0, false);
        assert_eq!(d.bus_reset_end(0), Some(UsbSpeed::Full));
        let dev = ctl_in(&mut d, 0, req(0x80, 6, (0x0100, 18)));
        assert_eq!(&dev[8..12], &[0x34, 0x12, 0x78, 0x56]);
        dnload(&mut d, (0, 0), &[0u8; 64]);
        ctl_in(&mut d, 0, req(0xA1, 3, (0, 6)));
        ctl_nodata(&mut d, 0, req(0x21, 1, (1, 0)));
        let st = ctl_in(&mut d, 0, req(0xA1, 3, (0, 6)));
        assert_eq!((st[0], st[4]), (status::ERR_VERIFY, state::ERROR));
        ctl_nodata(&mut d, 0, req(0x21, 4, (0, 0))); // CLRSTATUS
        assert_eq!(
            ctl_in(&mut d, 0, req(0xA1, 5, (0, 1))),
            vec![state::DFU_IDLE]
        );
        assert!(d.take_boot().is_none());
    }
}
