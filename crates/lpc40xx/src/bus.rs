// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! Register access helpers shared by the peripheral models.
//!
//! All peripheral registers are on word boundaries (UM10562 §2.3). The APB/AHB register blocks
//! here accept byte and halfword accesses by lane extraction/merge; where the manual requires
//! word access the block says so.

/// An access the memory system does not decode (precise bus error to the core).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct BusError {
    pub addr: u32,
}

// TRLC-LINKS: REQ-SIM-008
/// Lanes addressed by a narrow read of the 32-bit register value `reg`.
pub fn lane_read(reg: u32, off: u32, size: u8) -> u32 {
    let v = reg >> (8 * (off & 3));
    match size {
        1 => v & 0xFF,
        2 => v & 0xFFFF,
        _ => v,
    }
}

// TRLC-LINKS: REQ-SIM-008
/// Merge a narrow write of `value` into the 32-bit register value `old`.
pub fn lane_merge(old: u32, (off, size): (u32, u8), value: u32) -> u32 {
    if size >= 4 {
        return value;
    }
    let sh = 8 * (off & 3);
    let m = if size == 1 { 0xFFu32 } else { 0xFFFF } << sh;
    (old & !m) | ((value << sh) & m)
}

// TRLC-LINKS: REQ-SIM-008
/// Byte-lane mask (in register bit positions) touched by an access.
pub fn lane_mask(off: u32, size: u8) -> u32 {
    match size {
        1 => 0xFF << (8 * (off & 3)),
        2 => 0xFFFF << (8 * (off & 2)),
        _ => 0xFFFF_FFFF,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn lanes() {
        assert_eq!(lane_read(0x1122_3344, 1, 1), 0x33);
        assert_eq!(lane_read(0x1122_3344, 2, 2), 0x1122);
    }

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn lane_merges() {
        assert_eq!(lane_merge(0x1122_3344, (3, 1), 0xAB), 0xAB22_3344);
        assert_eq!(lane_merge(0x1122_3344, (0, 2), 0xBEEF), 0x1122_BEEF);
        assert_eq!(lane_mask(2, 2), 0xFFFF_0000);
    }
}
