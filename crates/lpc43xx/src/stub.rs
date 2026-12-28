// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Register store for blocks that are not modelled yet: reads return what was written (0 at
//! reset), and the first access of each block is reported as `unimpl` so a run shows which
//! blocks the firmware touches.

use crate::bus::{lane_merge, lane_read, Access, Peripheral};
use crate::diag::Diag;
use std::collections::HashMap;

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Stub {
    #[cfg_attr(
        feature = "snapshot",
        serde(deserialize_with = "sim_core::snap::leak_str")
    )]
    pub name: sim_core::StaticStr,
    #[cfg_attr(
        feature = "snapshot",
        serde(serialize_with = "sim_core::snap::sorted_map")
    )]
    regs: HashMap<u32, u32>,
    reported: bool,
    diag: Diag,
}

impl Stub {
    // TRLC-LINKS: REQ-SIM-009
    pub fn new(name: &'static str, diag: Diag) -> Self {
        Stub {
            name,
            regs: HashMap::new(),
            reported: false,
            diag,
        }
    }
    // TRLC-LINKS: REQ-SIM-009
    pub fn reset(&mut self) {
        self.regs.clear();
    }
    // TRLC-LINKS: REQ-SIM-009
    fn report(&mut self, a: &Access, off: u32, what: &str) {
        if !self.reported {
            self.reported = true;
            self.diag.unimpl(a.now, self.name, format!("block not modelled (first {what} at offset {off:#x}); acts as plain register store"));
        }
    }
}

// TRLC-LINKS: REQ-SIM-009
impl Peripheral for Stub {
    // TRLC-LINKS: REQ-SIM-009
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        self.report(a, off, "read");
        lane_read(
            self.regs.get(&(off & !3)).copied().unwrap_or(0),
            off & 3,
            size,
        )
    }
    // TRLC-LINKS: REQ-SIM-009
    fn write(&mut self, a: &Access, (off, size): (u32, u8), value: u32) {
        self.report(a, off, "write");
        let r = self.regs.entry(off & !3).or_insert(0);
        *r = lane_merge(*r, (off, size), value);
    }
}
