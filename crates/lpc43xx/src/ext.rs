// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Transaction-level traits for off-chip parts, defined in `sim-core` and re-exported here.

pub use sim_core::sd::{SdCard, SdCmdResult, SdDataError, SdResponse};
pub use sim_core::serial_flash::{FlashData, FlashXfer, SerialFlash};
