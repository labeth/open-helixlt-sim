// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! Synchronous off-chip peers. Bus protocols where the chip needs the peer's answer within the
//! same transfer (I2C acknowledge and read data, SPI full-duplex words) call the board through
//! this trait; the board routes to the devices. Keeping peers outside the chip keeps `Lpc40xx`
//! `Clone` for snapshots.

use sim_core::signal::{I2cEvent, SpiMode};
use sim_core::Ps;

pub trait Ext {
    // TRLC-LINKS: REQ-SIM-017
    /// One I2C bus event at `(bus, at)` (sim-core `I2cTarget` semantics): returns ACK for
    /// Start/Write; for Read the target's byte goes to `out`. Default: nobody answers.
    fn i2c(&mut self, (bus, at): (usize, Ps), ev: I2cEvent, out: &mut u8) -> bool {
        let _ = (bus, at, ev, out);
        false
    }
    // TRLC-LINKS: REQ-SIM-017
    /// SSPn_SSEL routed by IOCON changed (true = selected).
    fn spi_select(&mut self, ssp: usize, at: Ps, selected: bool) {
        let _ = (ssp, at, selected);
    }
    // TRLC-LINKS: REQ-SIM-017
    /// One SPI frame of `bits` bits in `mode` on SSP `ssp`, ending at `at`; returns MISO.
    /// Default: line pulled high.
    fn spi_exchange(
        &mut self,
        (ssp, at): (usize, Ps),
        mosi: u32,
        (bits, mode): (u8, SpiMode),
    ) -> u32 {
        let _ = (ssp, at, mosi, mode);
        (1u32 << bits) - 1
    }
}

/// No peers attached.
#[derive(Debug)]
pub struct NoExt;
impl Ext for NoExt {}
