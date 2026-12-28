// ENGMODEL-OWNER-UNIT: FU-DEVICES
//! Off-chip parts of the Helix LT (eMMC card, SDRAM array, LCD panel, serial NOR flash, front
//! panel parts). Depends only on `sim-core`; the `board` crate wires them to the chips.

pub mod emmc;
pub mod emmc_fault;
pub mod lcd_panel;
pub mod leds;
pub mod panel;
pub mod panel_touch;
pub mod png;
pub mod sdram;
pub mod spi_nor;
pub mod store;
