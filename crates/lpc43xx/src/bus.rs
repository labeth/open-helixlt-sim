// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Conventions shared by every LPC43xx peripheral model.
//!
//! - Register access: `read(&mut self, a: &Access, off, size) -> u32` and
//!   `write(&mut self, a: &Access, off, size, value)`; `off` is the byte offset from the block
//!   base, `size` is 1, 2 or 4 bytes. Narrow accesses get the addressed lanes of the 32-bit
//!   register (`lane_read`/`lane_merge`).
//! - Interrupts: level getters (`fn irq(&self) -> bool`) polled by the chip glue, which maps them
//!   to M4 and M0 NVIC inputs (UM10503 Table 30/31 in ch. 8, and ch. 2 for the M0).
//! - Bus masters (GPDMA, SD/MMC IDMAC, LCD, USB): they reach memory only through [`DmaBus`],
//!   which the board implements (SRAM, SDRAM, SPIFI window) and the chip wraps so that a master
//!   can also reach the on-chip peripheral registers.

use sim_core::Ps;

/// Which master issues a register access. Few registers care (CREG event registers, the M0APP
/// memory map shadow), but every access carries it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Master {
    M4,
    M0App,
    Dma,
}

/// Context of one register access.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Access {
    pub now: Ps,
    pub master: Master,
}

impl Access {
    // TRLC-LINKS: REQ-SIM-007
    pub fn m4(now: Ps) -> Self {
        Access {
            now,
            master: Master::M4,
        }
    }
}

/// An AHB bus error seen by a bus master (address not decoded).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct BusError {
    pub addr: u32,
}

/// Memory as seen by an on-chip bus master. Little-endian byte addressing.
pub trait DmaBus {
    fn dma_read(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), BusError>;
    fn dma_write(&mut self, addr: u32, data: &[u8]) -> Result<(), BusError>;

    // TRLC-LINKS: REQ-SIM-008
    fn read_u32(&mut self, addr: u32) -> Result<u32, BusError> {
        let mut b = [0u8; 4];
        self.dma_read(addr, &mut b)?;
        Ok(u32::from_le_bytes(b))
    }
    // TRLC-LINKS: REQ-SIM-008
    fn write_u32(&mut self, addr: u32, v: u32) -> Result<(), BusError> {
        self.dma_write(addr, &v.to_le_bytes())
    }
}

/// A register block on the APB/AHB peripheral bus.
pub trait Peripheral {
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32;
    /// Write `value` (`at.1` bytes wide) at offset `at.0`.
    fn write(&mut self, a: &Access, at: (u32, u8), value: u32);
}

// TRLC-LINKS: REQ-SIM-008
/// A status word from flags: `bits[i]` sets bit `i`.
pub fn flag_bits(bits: &[bool]) -> u32 {
    bits.iter()
        .enumerate()
        .fold(0, |v, (i, &b)| v | (b as u32) << i)
}

// TRLC-LINKS: REQ-SIM-008
/// Extract the lanes addressed by a narrow read of the 32-bit register `reg`.
pub fn lane_read(reg: u32, off: u32, size: u8) -> u32 {
    let sh = 8 * (off & 3);
    let v = reg >> sh;
    match size {
        1 => v & 0xFF,
        2 => v & 0xFFFF,
        _ => v,
    }
}

// TRLC-LINKS: REQ-SIM-008
/// Merge a narrow write into the 32-bit register value `old`.
pub fn lane_merge(old: u32, (off, size): (u32, u8), value: u32) -> u32 {
    if size >= 4 {
        return value;
    }
    let sh = 8 * (off & 3);
    let m = if size == 1 { 0xFFu32 } else { 0xFFFF } << sh;
    (old & !m) | ((value << sh) & m)
}

/// A flat RAM implementing [`DmaBus`], for tests and simple boards.
pub struct FlatMem {
    pub base: u32,
    pub data: Vec<u8>,
}

impl FlatMem {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(base: u32, size: usize) -> Self {
        FlatMem {
            base,
            data: vec![0; size],
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    fn range(&self, addr: u32, n: usize) -> Result<std::ops::Range<usize>, BusError> {
        let o = addr.wrapping_sub(self.base) as usize;
        if addr < self.base || o + n > self.data.len() {
            return Err(BusError { addr });
        }
        Ok(o..o + n)
    }
}

impl DmaBus for FlatMem {
    // TRLC-LINKS: REQ-SIM-008
    fn dma_read(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), BusError> {
        let r = self.range(addr, buf.len())?;
        buf.copy_from_slice(&self.data[r]);
        Ok(())
    }
    // TRLC-LINKS: REQ-SIM-008
    fn dma_write(&mut self, addr: u32, data: &[u8]) -> Result<(), BusError> {
        let r = self.range(addr, data.len())?;
        self.data[r].copy_from_slice(data);
        Ok(())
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
        assert_eq!(lane_merge(0x1122_3344, (3, 1), 0xAB), 0xAB22_3344);
        assert_eq!(lane_merge(0x1122_3344, (0, 2), 0xBEEF), 0x1122_BEEF);
    }
}
