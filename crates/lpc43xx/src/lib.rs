// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! NXP LPC4350 on-chip peripherals, modelled from UM10503 (LPC43xx user manual) and the
//! LPC4350 data sheet. Depends only on `sim-core`; the `board` crate connects the Cortex-M4 and
//! Cortex-M0 cores and the off-chip devices. Conventions: see [`bus`].

pub mod adc;
pub mod bootrom;
pub mod bootrom_dfu;
pub mod bus;
pub mod chip;
pub mod clocks;
pub mod creg;
pub mod diag;
mod driven;
pub mod emc;
pub mod eventrouter;
pub mod ext;
pub mod gima;
pub mod gpdma;
pub mod gpio;
pub mod i2c;
pub mod i2s;
pub mod lcd;
pub mod pins;
pub mod pins_table;
pub mod pinwatch;
pub mod reset;
pub mod rgu;
pub mod rit;
pub mod routing;
pub mod rtc;
pub mod sct;
pub mod scu;
pub mod sdmmc;
pub mod spifi;
pub mod ssp;
pub mod stub;
pub mod timer;
pub mod timing;
pub mod uart;
pub mod usb;
pub mod wwdt;
