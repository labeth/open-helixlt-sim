// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Which peripheral signals reach a pad, from the SCU (UM10503 §16.2, Table 188).
//!
//! A peripheral talks to the board only through the pins whose SFS MODE selects one of its
//! signals. An output signal needs only the mux; an input signal also needs the pin's input
//! buffer (EZI = 1: "input buffer ... must be enabled for receiving", Table 188). The chip glue
//! consults this map for the links the board connects at peripheral level (SSP, UART, I2S), the
//! same way the GPIO model reads pads through EZI.

use crate::scu::Scu;
use std::collections::HashSet;

#[derive(Clone)]
pub struct Routing {
    gen: u64,
    out: HashSet<&'static str>,
    inp: HashSet<&'static str>,
    /// Diagnostics already given since the last SCU change (one per link and direction).
    warned: u32,
}

impl Default for Routing {
    // TRLC-LINKS: REQ-SIM-017
    fn default() -> Self {
        Routing {
            gen: u64::MAX,
            out: HashSet::new(),
            inp: HashSet::new(),
            warned: 0,
        }
    }
}

impl Routing {
    // TRLC-LINKS: REQ-SIM-017
    /// Rebuild from the SCU if it changed since the last call.
    pub fn sync(&mut self, scu: &Scu) {
        if self.gen == scu.generation {
            return;
        }
        self.gen = scu.generation;
        self.out.clear();
        self.inp.clear();
        self.warned = 0;
        for id in 0..crate::pins::PINS.len() as crate::pins::PinId {
            let f = scu.function(id);
            if f == "R" {
                continue;
            }
            self.out.insert(f);
            if scu.input_enabled(id) {
                self.inp.insert(f);
            }
        }
    }
    // TRLC-LINKS: REQ-SIM-009
    /// True the first time `key` (0..31) is asked for since the routing last changed.
    pub fn first_warning(&mut self, key: u32) -> bool {
        let m = 1 << key;
        let first = self.warned & m == 0;
        self.warned |= m;
        first
    }
    // TRLC-LINKS: REQ-SIM-017
    /// Some pin is muxed to `signal` (enough for an output).
    pub fn output(&self, signal: &str) -> bool {
        self.out.contains(signal)
    }
    // TRLC-LINKS: REQ-SIM-017
    /// Some pin is muxed to `signal` with its input buffer enabled.
    pub fn input(&self, signal: &str) -> bool {
        self.inp.contains(signal)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diag::Diag;
    use crate::pins::pin;

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn mux_and_input_buffer() {
        let mut scu = Scu::new(Diag::new());
        let mut r = Routing::default();
        r.sync(&scu);
        assert!(!r.output("SSP0_MISO"));
        // P9_1 MODE 7 = SSP0_MISO (data sheet Table 3), EZI off: muxed but not receiving.
        scu.set_sfs(pin("P9_1").unwrap(), 7);
        r.sync(&scu);
        assert!(r.output("SSP0_MISO") && !r.input("SSP0_MISO"));
        scu.set_sfs(pin("P9_1").unwrap(), 7 | 1 << 6);
        r.sync(&scu);
        assert!(r.input("SSP0_MISO"));
    }
}
