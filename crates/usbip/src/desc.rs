// ENGMODEL-OWNER-UNIT: FU-USBIP
//! Standard descriptor parsing (USB 2.0 §9.6) as far as a host needs it: walking a
//! configuration blob, interfaces with alternate settings, endpoints.

/// Endpoint transfer type (bmAttributes bits 1:0, USB 2.0 Table 9-13).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum EpType {
    Control,
    Iso,
    Bulk,
    Interrupt,
}

impl EpType {
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    pub fn from_attr(a: u8) -> Self {
        match a & 3 {
            0 => EpType::Control,
            1 => EpType::Iso,
            2 => EpType::Bulk,
            _ => EpType::Interrupt,
        }
    }
}

/// An endpoint descriptor's host-relevant fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct EpInfo {
    pub addr: u8,
    pub typ: EpType,
    /// wMaxPacketSize bits 10:0.
    pub maxp: usize,
    /// High-bandwidth transactions per microframe: wMaxPacketSize bits 12:11 + 1 (§9.6.6).
    pub mult: usize,
    pub interval: u8,
}

impl EpInfo {
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    pub fn parse(d: &[u8]) -> Option<EpInfo> {
        if d.len() < 7 || d[1] != 5 {
            return None;
        }
        let mps = u16::from_le_bytes([d[4], d[5]]) as usize;
        Some(EpInfo {
            addr: d[2],
            typ: EpType::from_attr(d[3]),
            maxp: mps & 0x7FF,
            mult: ((mps >> 11) & 3) + 1,
            interval: d[6],
        })
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    /// Service period in 125 µs slots (§9.6.6 Table 9-13 bInterval): high speed and full-speed
    /// iso use 2^(bInterval-1) (micro)frames; full-speed interrupt uses bInterval frames.
    pub fn period_slots(&self, high_speed: bool) -> u64 {
        let b = self.interval.max(1) as u64;
        match (high_speed, self.typ) {
            (true, EpType::Iso | EpType::Interrupt) => 1 << (b.min(16) - 1),
            (false, EpType::Iso) => 8 << (b.min(16) - 1),
            (false, EpType::Interrupt) => 8 * b,
            _ => 1,
        }
    }
}

/// One interface alternate setting with its endpoints.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct AltSetting {
    pub number: u8,
    pub alt: u8,
    pub class: u8,
    pub subclass: u8,
    pub protocol: u8,
    pub endpoints: Vec<EpInfo>,
    /// Class-specific descriptors following the interface descriptor (before the next one).
    pub extra: Vec<Vec<u8>>,
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// Iterate over the descriptors in a configuration blob.
pub fn walk(cfg: &[u8]) -> impl Iterator<Item = &[u8]> {
    let mut o = 0usize;
    std::iter::from_fn(move || {
        if o + 2 > cfg.len() {
            return None;
        }
        let n = cfg[o] as usize;
        if n < 2 || o + n > cfg.len() {
            return None;
        }
        let d = &cfg[o..o + n];
        o += n;
        Some(d)
    })
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// All interface alternate settings of a configuration, in descriptor order.
pub fn interfaces(cfg: &[u8]) -> Vec<AltSetting> {
    let mut v: Vec<AltSetting> = Vec::new();
    for d in walk(cfg) {
        match d[1] {
            4 if d.len() >= 9 => v.push(AltSetting {
                number: d[2],
                alt: d[3],
                class: d[5],
                subclass: d[6],
                protocol: d[7],
                endpoints: Vec::new(),
                extra: Vec::new(),
            }),
            5 => add_endpoint(v.last_mut(), d),
            _ => {
                let a = v.last_mut();
                a.into_iter().for_each(|a| a.extra.push(d.to_vec()));
            }
        }
    }
    v
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// An endpoint descriptor belongs to the interface setting before it (none: ignored).
fn add_endpoint(a: Option<&mut AltSetting>, d: &[u8]) {
    if let (Some(a), Some(e)) = (a, EpInfo::parse(d)) {
        a.endpoints.push(e);
    }
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// Text of a string descriptor (UTF-16LE, §9.6.7).
pub fn string_text(d: &[u8]) -> Option<String> {
    if d.len() < 2 || d[1] != 3 {
        return None;
    }
    let n = (d[0] as usize).min(d.len());
    let u: Vec<u16> = d[2..n]
        .chunks_exact(2)
        .map(|c| u16::from_le_bytes([c[0], c[1]]))
        .collect();
    Some(String::from_utf16_lossy(&u))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn config() -> Vec<AltSetting> {
        interfaces(&[
            9, 2, 32, 0, 1, 1, 0, 0x80, 50, // configuration
            9, 4, 0, 0, 2, 0xFF, 0, 0, 0, // interface 0
            7, 5, 0x81, 2, 0x00, 0x02, 0, // EP1 IN bulk 512
            7, 5, 0x02, 1, 0x00, 0x14, 1, // EP2 OUT iso 1024, mult 3
        ])
    }

    // TRLC-LINKS: REQ-SIM-062
    #[test]
    fn parse_config_bulk_endpoint() {
        let i = config();
        assert_eq!(i.len(), 1);
        let bulk = EpInfo {
            addr: 0x81,
            typ: EpType::Bulk,
            maxp: 512,
            mult: 1,
            interval: 0,
        };
        assert_eq!(i[0].endpoints[0], bulk);
    }

    // TRLC-LINKS: REQ-SIM-062
    #[test]
    fn parse_config_high_bandwidth_iso() {
        let e = config()[0].endpoints[1];
        assert_eq!((e.maxp, e.mult), (1024, 3));
        assert_eq!((e.period_slots(true), e.period_slots(false)), (1, 8));
    }

    // TRLC-LINKS: REQ-SIM-062
    #[test]
    fn string_descriptor_text() {
        assert_eq!(
            string_text(&[6, 3, b'h', 0, b'i', 0]).as_deref(),
            Some("hi")
        );
    }
}
