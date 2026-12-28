// ENGMODEL-OWNER-UNIT: FU-USBIP
//! USB side of the Helix LT simulator, host end of the cable.
//!
//! - [`host`]: a USB host port and transfer scheduler in simulated time, driving any
//!   [`sim_core::usb::UsbDevicePort`] (for the board: the LPC43xx USB0 controller).
//! - [`testhost`]: a blocking test host on top of it: enumeration, standard and class requests
//!   (UAC2 clock source, USB MIDI, vendor bulk), for tests without a PC.
//! - [`proto`] and [`server`]: a USB/IP server (Linux `Documentation/usb/usbip_protocol.rst`,
//!   version 0x0111) that exports the simulated device to the PC's `vhci-hcd`, with every
//!   PC input applied at a recorded simulated time so a run can be replayed.
//! - [`trace`]: the host-side packet trace (text, and pcap with `LINKTYPE_USB_2_0`).
//! - [`testdev`]: a device model written from USB 2.0 ch. 9 with our own descriptors, to test
//!   the host and server without a chip model.

pub mod client;
pub mod desc;
pub mod host;
#[cfg(kani)]
mod proofs;
pub mod proto;
pub mod server;
pub mod testdev;
pub mod testhost;
pub mod trace;
