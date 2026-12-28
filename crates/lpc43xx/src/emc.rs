// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! External Memory Controller (UM10503 ch. 22; ARM PL172-based): register file, SDRAM command
//! sequencing and the decoded SDRAM configuration per dynamic chip select.
//!
//! The memories themselves belong to the board (devices::Sdram). The EMC model turns the
//! initialisation protocol into commands the board applies to the array: DYNAMICCONTROL.I
//! selects NOP / PALL / MODE / NORMAL (Table 414); in MODE, the next access to a chip select's
//! window is a LOAD MODE REGISTER whose value is the row address of that access (decoded with
//! the chip select's address mapping, Table 430). DYNAMICREFRESH sets the auto-refresh
//! interval to 16 x REFRESH EMC_CCLK cycles (Table 415).

use crate::bus::{lane_merge, lane_read, Access, Peripheral};
use crate::diag::Diag;
use sim_core::{Ps, PS_PER_S};

/// Base addresses of the dynamic chip selects DYCS0..3 (UM10503 Table 4 memory map).
pub const DYCS_BASE: [u32; 4] = [0x2800_0000, 0x3000_0000, 0x6000_0000, 0x7000_0000];
/// Base addresses of the static chip selects CS0..3.
pub const CS_BASE: [u32; 4] = [0x1C00_0000, 0x1D00_0000, 0x1E00_0000, 0x1F00_0000];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum EmcCmd {
    Nop,
    PrechargeAll,
    /// LOAD MODE REGISTER on dynamic chip select `cs` with the row-address value `mode`.
    LoadMode {
        cs: u8,
        mode: u16,
    },
    /// NORMAL operation: initialisation is over.
    Normal,
    SelfRefreshEnter,
    SelfRefreshExit,
}

/// Decoded configuration of one dynamic chip select.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct SdramConfig {
    pub base: u32,
    /// Bytes on this chip select (all devices together).
    pub size: u32,
    pub rows: u32,
    pub cols: u32,
    pub banks: u32,
    /// Chip-select data bus width in bits (16 or 32).
    pub bus_width: u8,
    /// true = row-bank-column ("high performance"), false = bank-row-column.
    pub rbc: bool,
    pub ras_latency: u8,
    pub cas_latency: u8,
    pub write_protect: bool,
    /// Auto-refresh interval, None = refresh disabled.
    pub refresh_ps: Option<Ps>,
}

/// (row bits, column bits, banks, Mbit per device).
type Geometry = (u32, u32, u32, u32);

/// SDRAM geometry by (size, organisation) of the address mapping (Table 430).
const GEOMETRY: [((u32, u32), Geometry); 13] = [
    ((0, 0), (11, 9, 2, 16)),
    ((0, 1), (11, 8, 2, 16)),
    ((1, 0), (12, 9, 4, 64)),
    ((1, 1), (12, 8, 4, 64)),
    ((1, 2), (11, 8, 4, 64)),
    ((2, 0), (12, 10, 4, 128)),
    ((2, 1), (12, 9, 4, 128)),
    ((2, 2), (12, 8, 4, 128)),
    ((3, 0), (13, 10, 4, 256)),
    ((3, 1), (13, 9, 4, 256)),
    ((3, 2), (13, 8, 4, 256)),
    ((4, 0), (13, 11, 4, 512)),
    ((4, 1), (13, 10, 4, 512)),
];

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
/// Writable bits of the registers without write side effects.
fn write_mask(o: u32) -> u32 {
    match o {
        0x000 => 7,
        0x028 => 3,
        0x080 => 0x3FF,
        0x100..=0x17F => 0x303, // DYNAMICRASCASn
        _ => 0xFFFF_FFFF,
    }
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Emc {
    control: u32,
    config: u32,
    dyn_control: u32,
    dyn_refresh: u32,
    dyn_readconfig: u32,
    /// DYNAMICRP..DYNAMICMRD (0x030..0x058).
    dyn_timing: [u32; 11],
    static_ext_wait: u32,
    dyn_config: [u32; 4],
    dyn_rascas: [u32; 4],
    /// STATICCONFIG/WAITWEN/WAITOEN/WAITRD/WAITPAGE/WAITWR/WAITTURN per chip select.
    static_regs: [[u32; 7]; 4],
    clk_hz: Option<u64>,
    cmds: Vec<(Ps, EmcCmd)>,
    diag: Diag,
}

impl Emc {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    pub fn new(diag: Diag) -> Self {
        Emc {
            control: 0x3,
            config: 0,
            dyn_control: 0x6,
            dyn_refresh: 0,
            dyn_readconfig: 0,
            dyn_timing: [0xF, 0xF, 0xF, 0xF, 0xF, 0xF, 0x1F, 0x1F, 0x1F, 0xF, 0xF],
            static_ext_wait: 0,
            dyn_config: [0; 4],
            dyn_rascas: [0x303; 4],
            static_regs: [[0, 0, 0, 0x1F, 0x1F, 0x1F, 0xF]; 4],
            clk_hz: None,
            cmds: vec![],
            diag,
        }
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    pub fn reset(&mut self) {
        let (c, d) = (self.clk_hz, self.diag.clone());
        *self = Emc::new(d);
        self.clk_hz = c;
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// EMC_CCLK: CLK_M4_EMCDIV (BASE_M4_CLK / 1 or / 2; CCU1 EMCDIV with CREG6 bit 16).
    pub fn set_clock(&mut self, hz: Option<u64>) {
        self.clk_hz = hz;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    /// SDRAM commands issued since the last call.
    pub fn take_commands(&mut self) -> Vec<(Ps, EmcCmd)> {
        std::mem::take(&mut self.cmds)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    /// Initialisation state (DYNAMICCONTROL.I): 0 normal, 1 MODE, 2 PALL, 3 NOP.
    pub fn init_state(&self) -> u32 {
        (self.dyn_control >> 7) & 3
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    /// The board reports an access to a dynamic chip select window. In MODE state this is the
    /// LOAD MODE REGISTER command (§22.8.5, Table 414 "Issue SDRAM MODE command").
    pub fn sdram_access(&mut self, now: Ps, addr: u32) {
        if self.init_state() != 1 {
            return;
        }
        let Some(cs) = DYCS_BASE
            .iter()
            .position(|&b| addr.wrapping_sub(b) < 0x0800_0000)
        else {
            return;
        };
        let Some(c) = self.sdram_config(cs) else {
            self.diag.misuse(
                now,
                "EMC",
                format!("MODE access on DYCS{cs} with an unsupported address mapping"),
            );
            return;
        };
        let off = addr - c.base;
        let ws = if c.bus_width == 32 { 2 } else { 1 };
        let bank_bits = c.banks.trailing_zeros();
        let col_bits = c.cols.trailing_zeros();
        let row_bits = c.rows.trailing_zeros();
        let shift = if c.rbc {
            col_bits + bank_bits + ws
        } else {
            col_bits + ws
        };
        let mode = ((off >> shift) & ((1 << row_bits) - 1)) as u16;
        self.cmds
            .push((now, EmcCmd::LoadMode { cs: cs as u8, mode }));
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    /// Decoded configuration of DYCSn (Table 429, Table 430), None for reserved mappings.
    pub fn sdram_config(&self, cs: usize) -> Option<SdramConfig> {
        let v = self.dyn_config[cs];
        let am = (v >> 7) & 0xFF; // AM bits 14:7
        let width32 = am & (1 << 7) != 0; // bit 14
        let brc = am & (1 << 5) != 0; // bit 12
        let size = (am >> 2) & 7; // bits 11:9
        let org = am & 3; // bits 8:7: x8, x16, x32
        let &(_, (rows, cols, banks, mbit)) = GEOMETRY.iter().find(|g| g.0 == (size, org))?;
        if org == 2 && !width32 {
            return None;
        }
        let bus_width = if width32 { 32 } else { 16 };
        let dev_width = [8u32, 16, 32][org as usize];
        let devices = bus_width / dev_width;
        let size_bytes = mbit * (1 << 20) / 8 * devices;
        let rc = self.dyn_rascas[cs];
        Some(SdramConfig {
            base: DYCS_BASE[cs],
            size: size_bytes,
            rows: 1 << rows,
            cols: 1 << cols,
            banks,
            bus_width: bus_width as u8,
            rbc: !brc,
            ras_latency: (rc & 3) as u8,
            cas_latency: ((rc >> 8) & 3) as u8,
            write_protect: v & (1 << 20) != 0,
            refresh_ps: self.refresh_ps(),
        })
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    fn refresh_ps(&self) -> Option<Ps> {
        let r = (self.dyn_refresh & 0x7FF) as u64;
        if r == 0 {
            return None;
        }
        self.clk_hz.map(|f| 16 * r * PS_PER_S / f)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    /// Static chip select configuration registers (raw).
    pub fn static_config(&self, cs: usize) -> [u32; 7] {
        self.static_regs[cs]
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    /// The stored register at aligned offset `o` (STATUS and reserved offsets: None).
    fn slot(&mut self, o: u32) -> Option<&mut u32> {
        match o {
            0x030..=0x058 => Some(&mut self.dyn_timing[((o - 0x30) / 4) as usize]),
            0x100..=0x27F => self.cs_slot(o),
            _ => self.scalar_slot(o),
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    fn scalar_slot(&mut self, o: u32) -> Option<&mut u32> {
        Some(match o {
            0x000 => &mut self.control,
            0x008 => &mut self.config,
            0x020 => &mut self.dyn_control,
            0x024 => &mut self.dyn_refresh,
            0x028 => &mut self.dyn_readconfig,
            0x080 => &mut self.static_ext_wait,
            _ => return None,
        })
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    /// Per-chip-select registers: DYNAMICCONFIG/RASCAS at 0x100 + 0x20 n, the seven static
    /// registers at 0x200 + 0x20 n.
    fn cs_slot(&mut self, o: u32) -> Option<&mut u32> {
        let (cs, r) = (((o >> 5) & 3) as usize, o & 0x1F);
        match (o & !0x7F, r) {
            (0x100, 0) => Some(&mut self.dyn_config[cs]),
            (0x100, 4) => Some(&mut self.dyn_rascas[cs]),
            (0x200, 0..=0x18) => Some(&mut self.static_regs[cs][(r / 4) as usize]),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    fn write_config(&mut self, now: Ps, v: u32) {
        self.config = v & 0x101;
        if v & 1 != 0 {
            self.diag.unimpl(now, "EMC", "big-endian mode not modelled");
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    /// DYNAMICCONTROL: I selects NORMAL / MODE / PALL / NOP (Table 414); PALL and NOP are
    /// issued on every write, MODE by the next access.
    fn write_dyn_control(&mut self, now: Ps, v: u32) {
        let old = self.dyn_control;
        self.dyn_control = v & 0x3FBF;
        let i = (v >> 7) & 3;
        let cmd = match i {
            0 => Some(EmcCmd::Normal),
            2 => Some(EmcCmd::PrechargeAll),
            3 => Some(EmcCmd::Nop),
            _ => None,
        };
        let issue = i != (old >> 7) & 3 || i >= 2;
        if let Some(c) = cmd.filter(|_| issue) {
            self.cmds.push((now, c));
        }
        self.self_refresh_change(now, old, v);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    /// DYNAMICCONTROL.SR changed: enter or leave self-refresh.
    fn self_refresh_change(&mut self, now: Ps, old: u32, v: u32) {
        if (old ^ v) & 4 == 0 {
            return;
        }
        let cmd = if v & 4 != 0 {
            EmcCmd::SelfRefreshEnter
        } else {
            EmcCmd::SelfRefreshExit
        };
        self.cmds.push((now, cmd));
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    fn write_refresh(&mut self, now: Ps, v: u32) {
        self.dyn_refresh = v & 0x7FF;
        self.diag.info(
            now,
            "EMC",
            format!("refresh interval {:?} ps", self.refresh_ps()),
        );
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    /// DYNAMICCONFIGn; a reserved address mapping is reported.
    fn write_dyn_config(&mut self, now: Ps, cs: usize, v: u32) {
        self.dyn_config[cs] = v & 0x0018_5F98;
        if self.sdram_config(cs).is_none() && v & (0xFF << 7) != 0 {
            self.diag.misuse(
                now,
                "EMC",
                format!(
                    "DYNAMICCONFIG{cs}: reserved address mapping {:#x}",
                    (v >> 7) & 0xFF
                ),
            );
        }
    }
}

// TRLC-LINKS: REQ-SIM-008
impl Peripheral for Emc {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    fn read(&mut self, a: &Access, off: u32, size: u8) -> u32 {
        let o = off & !3;
        // STATUS: idle, write buffer empty, SA mirrors the self-refresh request (Table 412).
        let status = (self.dyn_control >> 2 & 1) << 2;
        let v = match self.slot(o) {
            Some(r) => *r,
            None if o == 0x004 => status,
            None => {
                self.diag
                    .misuse(a.now, "EMC", format!("read of reserved offset {off:#x}"));
                0
            }
        };
        lane_read(v, off & 3, size)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-018
    fn write(&mut self, a: &Access, (off, size): (u32, u8), value: u32) {
        let o = off & !3;
        let v = lane_merge(0, (off, size), value);
        match o {
            0x008 => self.write_config(a.now, v),
            0x020 => self.write_dyn_control(a.now, v),
            0x024 => self.write_refresh(a.now, v),
            0x100..=0x17F if o & 0x1F == 0 => {
                self.write_dyn_config(a.now, ((o >> 5) & 3) as usize, v)
            }
            _ => match self.slot(o) {
                Some(r) => *r = v & write_mask(o),
                None => self.diag.misuse(
                    a.now,
                    "EMC",
                    format!("write to reserved/read-only offset {off:#x}"),
                ),
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn sdram_init_sequence_and_mode_decode() {
        let d = Diag::new();
        d.set_strict(true);
        let mut e = Emc::new(d);
        e.set_clock(Some(102_000_000));
        let a = Access::m4(0);
        // 32-bit bus, RBC, 256 Mb x16 (two devices): AM = 1 0 011 01 -> bits 14, 11:9 = 3, 8:7 = 1.
        e.write(&a, (0x100, 4), (1 << 14) | (3 << 9) | (1 << 7));
        e.write(&a, (0x104, 4), 0x202);
        let c = e.sdram_config(0).unwrap();
        assert_eq!(
            (c.rows, c.cols, c.banks, c.size, c.bus_width),
            (8192, 512, 4, 64 << 20, 32)
        );
        e.write(&a, (0x020, 4), 0x183); // NOP
        e.write(&a, (0x020, 4), 0x103); // PALL
        e.write(&a, (0x024, 4), 2);
        e.write(&a, (0x020, 4), 0x083); // MODE
                                        // Mode 0x23 (CAS 2, burst 8): row address = 0x23, shift = 9 + 2 + 2.
        e.sdram_access(10, 0x2800_0000 + (0x23 << 13));
        e.write(&a, (0x020, 4), 0x000); // NORMAL
        let cmds: Vec<EmcCmd> = e.take_commands().into_iter().map(|x| x.1).collect();
        // POR state is self-refresh (SR = 1): the first write leaves it.
        assert_eq!(
            cmds,
            vec![
                EmcCmd::Nop,
                EmcCmd::SelfRefreshExit,
                EmcCmd::PrechargeAll,
                EmcCmd::LoadMode { cs: 0, mode: 0x23 },
                EmcCmd::Normal
            ]
        );
        assert_eq!(
            e.sdram_config(0).unwrap().refresh_ps,
            Some(32 * PS_PER_S / 102_000_000)
        );
        assert_eq!(e.read(&a, 0x004, 4) & 4, 0);
    }
}
