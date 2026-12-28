// ENGMODEL-OWNER-UNIT: FU-USBIP
//! Host-side packet trace.
//!
//! The host reports every packet it sends or receives, plus bus events, as [`TraceEvent`]s with
//! their simulated time. Two writers:
//!
//! - [`TextTrace`]: one line per event, stable and diff-friendly (`<time ps> <what>`), for
//!   golden files and logs.
//! - [`PcapTrace`]: a nanosecond pcap file with link type `LINKTYPE_USB_2_0` (288, "USB 2.0,
//!   1.1 or 1.0 packet ... beginning with a PID", tcpdump.org link-layer registry), so that
//!   Wireshark decodes it as USB packets. Each record is one packet exactly as on the wire
//!   (USB 2.0 ch. 8): PID byte, token fields with CRC5 or data payload with CRC16. Bus events
//!   (reset, suspend) have no packet form and appear only in the text trace.

use sim_core::usb::{DataPid, Handshake, UsbSpeed};
use sim_core::Ps;
use std::io::{self, Write};

/// Token PIDs (USB 2.0 Table 8-1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum TokenPid {
    Out,
    In,
    Setup,
    Ping,
}

impl TokenPid {
    // TRLC-LINKS: REQ-SIM-042
    pub fn byte(self) -> u8 {
        match self {
            TokenPid::Out => 0xE1,
            TokenPid::In => 0x69,
            TokenPid::Setup => 0x2D,
            TokenPid::Ping => 0xB4,
        }
    }
    // TRLC-LINKS: REQ-SIM-042
    fn name(self) -> &'static str {
        match self {
            TokenPid::Out => "OUT",
            TokenPid::In => "IN",
            TokenPid::Setup => "SETUP",
            TokenPid::Ping => "PING",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum BusEvent {
    Vbus(bool),
    Attach,
    Detach,
    ResetStart,
    ResetEnd(UsbSpeed),
    Suspend,
    ResumeStart,
    ResumeEnd,
    RemoteWakeup,
}

/// One traced item. `NoResponse` marks a token or data packet the device did not answer
/// (a timeout on the bus, USB 2.0 §8.6.4).
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum TraceEvent {
    Sof {
        at: Ps,
        frame: u16,
    },
    Token {
        at: Ps,
        pid: TokenPid,
        addr: u8,
        ep: u8,
    },
    Data {
        at: Ps,
        pid: DataPid,
        data: Vec<u8>,
        from_host: bool,
    },
    Handshake {
        at: Ps,
        hs: Handshake,
        from_host: bool,
    },
    NoResponse {
        at: Ps,
    },
    Bus {
        at: Ps,
        ev: BusEvent,
    },
}

impl TraceEvent {
    // TRLC-LINKS: REQ-SIM-042
    pub fn at(&self) -> Ps {
        match self {
            TraceEvent::Sof { at, .. }
            | TraceEvent::Token { at, .. }
            | TraceEvent::Data { at, .. }
            | TraceEvent::Handshake { at, .. }
            | TraceEvent::NoResponse { at }
            | TraceEvent::Bus { at, .. } => *at,
        }
    }

    // TRLC-LINKS: REQ-SIM-042
    /// The packet as transmitted (PID first), or `None` for events with no packet.
    pub fn wire_bytes(&self) -> Option<Vec<u8>> {
        match self {
            TraceEvent::Sof { frame, .. } => Some(token_packet(0xA5, *frame & 0x7FF)),
            TraceEvent::Token { pid, addr, ep, .. } => Some(token_packet(
                pid.byte(),
                (*addr as u16 & 0x7F) | ((*ep as u16 & 0xF) << 7),
            )),
            TraceEvent::Data { pid, data, .. } => {
                let mut v = Vec::with_capacity(data.len() + 3);
                v.push(pid.byte());
                v.extend_from_slice(data);
                v.extend_from_slice(&crc16(data).to_le_bytes());
                Some(v)
            }
            TraceEvent::Handshake { hs, .. } => Some(vec![hs.byte()]),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-042
    /// One line of the text trace (without the newline).
    pub fn text(&self) -> String {
        let at = self.at();
        match self {
            TraceEvent::Sof { frame, .. } => format!("{at} SOF {frame}"),
            TraceEvent::Token { pid, addr, ep, .. } => format!("{at} {} {addr}.{ep}", pid.name()),
            TraceEvent::Data {
                pid,
                data,
                from_host,
                ..
            } => {
                let hex: String = data.iter().map(|b| format!("{b:02x}")).collect();
                format!(
                    "{at} {} {:?} {} [{}]",
                    if *from_host { "H>" } else { "D>" },
                    pid,
                    data.len(),
                    hex
                )
            }
            TraceEvent::Handshake { hs, from_host, .. } => {
                format!("{at} {} {:?}", if *from_host { "H>" } else { "D>" }, hs)
            }
            TraceEvent::NoResponse { .. } => format!("{at} (no response)"),
            TraceEvent::Bus { ev, .. } => format!("{at} bus {ev:?}"),
        }
    }
}

/// Receives trace events from the host.
pub trait TraceSink {
    fn event(&mut self, ev: &TraceEvent);
}

/// Keeps every event in memory (tests).
#[derive(Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct MemTrace {
    pub events: Vec<TraceEvent>,
    /// Drop SOF events (they dominate long traces).
    pub skip_sof: bool,
}

impl TraceSink for MemTrace {
    // TRLC-LINKS: REQ-SIM-042
    fn event(&mut self, ev: &TraceEvent) {
        if self.skip_sof && matches!(ev, TraceEvent::Sof { .. }) {
            return;
        }
        self.events.push(ev.clone());
    }
}

/// Text trace writer.
pub struct TextTrace<W: Write> {
    out: W,
    pub skip_sof: bool,
    pub error: Option<io::Error>,
}

impl<W: Write> TextTrace<W> {
    // TRLC-LINKS: REQ-SIM-042
    pub fn new(out: W) -> Self {
        TextTrace {
            out,
            skip_sof: false,
            error: None,
        }
    }
    // TRLC-LINKS: REQ-SIM-042
    pub fn into_inner(self) -> W {
        self.out
    }
}

impl<W: Write> TraceSink for TextTrace<W> {
    // TRLC-LINKS: REQ-SIM-042
    fn event(&mut self, ev: &TraceEvent) {
        if self.skip_sof && matches!(ev, TraceEvent::Sof { .. }) {
            return;
        }
        if self.error.is_none() {
            if let Err(e) = writeln!(self.out, "{}", ev.text()) {
                self.error = Some(e);
            }
        }
    }
}

/// `LINKTYPE_USB_2_0` in the tcpdump.org link-layer header type registry.
pub const LINKTYPE_USB_2_0: u32 = 288;

/// pcap (nanosecond timestamps, magic 0xA1B23C4D) writer with one packet per record.
pub struct PcapTrace<W: Write> {
    out: W,
    pub skip_sof: bool,
    pub error: Option<io::Error>,
}

impl<W: Write> PcapTrace<W> {
    // TRLC-LINKS: REQ-SIM-042
    pub fn new(mut out: W) -> io::Result<Self> {
        let mut h = Vec::with_capacity(24);
        h.extend_from_slice(&0xA1B2_3C4Du32.to_le_bytes());
        h.extend_from_slice(&2u16.to_le_bytes());
        h.extend_from_slice(&4u16.to_le_bytes());
        h.extend_from_slice(&0i32.to_le_bytes()); // thiszone
        h.extend_from_slice(&0u32.to_le_bytes()); // sigfigs
        h.extend_from_slice(&65_535u32.to_le_bytes()); // snaplen
        h.extend_from_slice(&LINKTYPE_USB_2_0.to_le_bytes());
        out.write_all(&h)?;
        Ok(PcapTrace {
            out,
            skip_sof: false,
            error: None,
        })
    }
    // TRLC-LINKS: REQ-SIM-042
    pub fn into_inner(self) -> W {
        self.out
    }
}

impl<W: Write> TraceSink for PcapTrace<W> {
    // TRLC-LINKS: REQ-SIM-042
    fn event(&mut self, ev: &TraceEvent) {
        if self.skip_sof && matches!(ev, TraceEvent::Sof { .. }) {
            return;
        }
        let Some(pkt) = ev.wire_bytes() else { return };
        if self.error.is_some() {
            return;
        }
        let ns = ev.at() / 1000;
        let mut r = Vec::with_capacity(16 + pkt.len());
        r.extend_from_slice(&((ns / 1_000_000_000) as u32).to_le_bytes());
        r.extend_from_slice(&((ns % 1_000_000_000) as u32).to_le_bytes());
        r.extend_from_slice(&(pkt.len() as u32).to_le_bytes());
        r.extend_from_slice(&(pkt.len() as u32).to_le_bytes());
        r.extend_from_slice(&pkt);
        if let Err(e) = self.out.write_all(&r) {
            self.error = Some(e);
        }
    }
}

// TRLC-LINKS: REQ-SIM-042
/// Token or SOF packet: PID, then 11 bits of fields and the 5-bit CRC, LSB first (USB 2.0
/// §8.3.5.1, Figures 8-5 and 8-6).
fn token_packet(pid: u8, field11: u16) -> Vec<u8> {
    let w = (field11 & 0x7FF) | ((crc5(field11) as u16) << 11);
    vec![pid, w as u8, (w >> 8) as u8]
}

// TRLC-LINKS: REQ-SIM-042
/// USB token CRC: generator x^5 + x^2 + 1, register preset to ones, residual inverted
/// (USB 2.0 §8.3.5.1), over the 11 field bits sent LSB first.
pub fn crc5(field11: u16) -> u8 {
    let mut crc: u8 = 0x1F;
    for i in 0..11 {
        let bit = ((field11 >> i) & 1) as u8;
        let top = (crc >> 4) & 1;
        crc = (crc << 1) & 0x1F;
        if bit ^ top != 0 {
            crc ^= 0x05;
        }
    }
    // The CRC is sent MSB first; return it bit-reversed so that bit 0 is sent first.
    let inv = !crc & 0x1F;
    let mut r = 0;
    for i in 0..5 {
        r |= ((inv >> (4 - i)) & 1) << i;
    }
    r
}

// TRLC-LINKS: REQ-SIM-042
/// USB data CRC: generator x^16 + x^15 + x^2 + 1, preset ones, inverted (USB 2.0 §8.3.5.2);
/// in the reflected form used for LSB-first bytes. Sent low byte first.
pub fn crc16(data: &[u8]) -> u16 {
    !data
        .iter()
        .fold(0xFFFF, |crc, &b| crc16_byte(crc ^ b as u16))
}

// TRLC-LINKS: REQ-SIM-042
/// Eight reflected CRC-16 shifts (one byte, LSB first).
fn crc16_byte(mut crc: u16) -> u16 {
    for _ in 0..8 {
        crc = if crc & 1 != 0 {
            (crc >> 1) ^ 0xA001
        } else {
            crc >> 1
        };
    }
    crc
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-062
    #[test]
    fn crc16_check_and_residual() {
        // CRC-16/USB check value for "123456789" (CRC catalogue: 0xB4C8).
        assert_eq!(crc16(b"123456789"), 0xB4C8);
        // Residual property: CRC over data + CRC gives the USB residual 0x800D (USB 2.0
        // §8.3.5.2: residual 1000000000001101b, here reflected and inverted).
        let d = [0x00u8, 0x01, 0x02, 0x03];
        let mut v = d.to_vec();
        v.extend_from_slice(&crc16(&d).to_le_bytes());
        assert_eq!(!crc16(&v), 0xB001);
    }

    /// The CRC5 register after shifting in the 16 bits of fields + CRC, LSB first.
    fn crc5_residual(f: u16) -> u8 {
        let all = (f as u32) | ((crc5(f) as u32) << 11);
        (0..16).fold(0x1F, |reg: u8, i| {
            let bit = ((all >> i) & 1) as u8;
            let top = (reg >> 4) & 1;
            let reg = (reg << 1) & 0x1F;
            if bit ^ top != 0 {
                reg ^ 0x05
            } else {
                reg
            }
        })
    }

    // TRLC-LINKS: REQ-SIM-062
    #[test]
    fn crc5_residual_check() {
        // Token CRC check: recomputing over the 16 bits (fields + CRC) leaves the residual
        // 01100b (USB 2.0 §8.3.5.1).
        for f in [0u16, 0x7FF, 0x015 | (0xE << 7), 0x3A | (0xA << 7), 0x123] {
            assert_eq!(crc5_residual(f), 0b01100, "field {f:#x}");
        }
    }

    /// A pcap of SETUP at 1.5 s, an ACK 100 ns later, and a suspend (no record).
    fn pcap_bytes() -> Vec<u8> {
        let mut p = PcapTrace::new(Vec::new()).unwrap();
        p.event(&TraceEvent::Token {
            at: 1_500_000_000_000,
            pid: TokenPid::Setup,
            addr: 0,
            ep: 0,
        });
        p.event(&TraceEvent::Handshake {
            at: 1_500_000_100_000,
            hs: Handshake::Ack,
            from_host: false,
        });
        p.event(&TraceEvent::Bus {
            at: 0,
            ev: BusEvent::Suspend,
        });
        p.into_inner()
    }

    fn le32(b: &[u8], o: usize) -> u32 {
        u32::from_le_bytes(b[o..o + 4].try_into().unwrap())
    }

    // TRLC-LINKS: REQ-SIM-062
    #[test]
    fn pcap_header() {
        let b = pcap_bytes();
        assert_eq!(&b[0..4], &0xA1B2_3C4Du32.to_le_bytes());
        assert_eq!(le32(&b, 20), 288);
    }

    // TRLC-LINKS: REQ-SIM-062
    #[test]
    fn pcap_records() {
        let b = pcap_bytes();
        // First record: 1.5 s, 3 bytes: SETUP PID.
        assert_eq!(
            (le32(&b, 24), le32(&b, 28), le32(&b, 32)),
            (1, 500_000_000, 3)
        );
        assert_eq!(b[40], 0x2D);
        // Second record: one byte ACK; the bus event writes no record.
        assert_eq!(b.len(), 24 + 16 + 3 + 16 + 1);
        assert_eq!(*b.last().unwrap(), 0xD2);
    }
}
