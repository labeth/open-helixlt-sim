// ENGMODEL-OWNER-UNIT: FU-BOARD
//! The Helix LT board for the simulator: the wiring of the chips per the open-helixlt specs
//! (02 host pins/clocks/memory, 03 DSP wiring and link, 05 audio I/O, 06 panel, 07 LCD,
//! 09 eMMC map, 10 control I/O), the reset and clock tree, the deterministic co-simulation
//! loop ([`cosim`]), and the inputs the board needs from outside: update packages
//! ([`package`], spec 01), the factory eMMC layout ([`storage`], spec 09) and firmware image
//! formats ([`image`]).

pub mod assemble;
pub mod audio;
pub mod core;
pub mod cosim;
pub mod dsp;
pub mod helix;
pub mod host;
pub mod hostmodel;
pub mod ident;
pub mod image;
pub mod injections;
pub mod package;
pub mod panel;
pub mod panel_parts;
pub mod parts;
pub mod script;
pub mod stomp;
pub mod storage;
pub mod tracked;
pub mod wiring;
