// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! NXP LPC177x/8x (UM10470) and LPC407x/8x (UM10562) on-chip peripherals for the Helix LT
//! panel controller (spec 06), selectable by [`part::Part`].
//!
//! Depends only on `sim-core`. The CPU core (armv7m) and the off-chip parts are attached by
//! the `board` crate.

pub mod adc;
pub mod bus;
pub mod chip;
pub mod counter;
pub mod diag;
pub mod ext;
pub mod flash;
pub mod gpio;
pub mod i2c;
pub mod iocon;
pub mod isp;
pub mod part;
pub mod pintab;
pub mod pwm;
pub mod ssp;
pub mod syscon;
pub mod timebase;
pub mod timer;
pub mod uart;

pub use chip::{Config, CoreEvent, Drive, Lpc40xx, Mode, PinEvent};
pub use ext::{Ext, NoExt};
pub use part::Part;
pub use uart::WireFrame;
