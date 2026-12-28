// ENGMODEL-OWNER-UNIT: FU-BOARD
//! The Helix LT netlist: which pin of which part connects where, from the open-helixlt specs
//! only. Each net cites the spec table it comes from. Facts the specs mark UNVERIFIED stay
//! that way here; choices the board has to make without a spec fact (which DSP the I2S0 lines
//! reach, the board pulls) are [`BoardOptions`] and are listed in `docs/open-questions.md`.
//!
//! Endpoint names: host pins by LPC4350 package pin (`"P9_0"`, as in spec 02 §8 / UM10503
//! SCU names); panel MCU pins as `"P2.10"` / `"RESET"`; DSP signals by ADSP-21469 function
//! (`"RESET"`, `"SPIDS"`, `"READY"` for the not-yet-identified ready output); off-chip devices
//! by a device name and its own pin name.

use crate::cosim::Pull;

/// One end of a net.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum End {
    Host(&'static str),
    Panel(&'static str),
    /// DSP 1 or 2.
    Dsp(u8, &'static str),
    /// Off-chip device and its pin.
    Dev(&'static str, &'static str),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Kind {
    /// A digital wire with the board pull when nobody drives it.
    Wire(Pull),
    /// A UART line pair (TXD of one side to RXD of the other, both ways).
    Uart,
    /// An SPI link (host master, peer slave), synchronous per word.
    Spi,
    /// A serial audio link at frame level.
    Audio,
    /// A word link (SHARC link ports).
    Link,
}

#[derive(Clone, Copy, Debug)]
// TRLC-LINKS: REQ-SIM-017
pub struct NetDef {
    pub name: &'static str,
    pub kind: Kind,
    pub ends: &'static [End],
    /// Spec section the connection comes from.
    pub cite: &'static str,
}

use End::*;
use Kind::*;

/// Pulls on lines the specs do not describe electrically. A reset line held by the host's GPIO
/// is pulled to its asserted state so a chip stays in reset until the host drives it (the
/// usual board practice; UNVERIFIED). Chip selects and ready lines idle high (active low).
const RESET_PULL: Pull = Pull::Down;
const IDLE_HIGH: Pull = Pull::Up;

/// Host <-> DSP wiring (spec 03 §2, spec 02 §8.1).
pub const DSP_NETS: &[NetDef] = &[
    NetDef {
        name: "dsp1_spi",
        kind: Spi,
        ends: &[Host("SSP0"), Dsp(1, "SPI")],
        cite: "03 §2, 02 §8.1: SSP0 SCK P3_0, MISO P9_1, MOSI P9_2",
    },
    NetDef {
        name: "dsp1_cs",
        kind: Wire(IDLE_HIGH),
        ends: &[Host("P9_0"), Dsp(1, "SPIDS")],
        cite: "03 §2: GPIO4[12] on P9_0 -> DSP 1 SPIDS",
    },
    NetDef {
        name: "dsp1_reset",
        kind: Wire(RESET_PULL),
        ends: &[Host("PE_1"), Dsp(1, "RESET")],
        cite: "03 §2: GPIO7[1] on PE_1, active low",
    },
    NetDef {
        name: "dsp1_ready",
        kind: Wire(IDLE_HIGH),
        ends: &[Host("PE_0"), Dsp(1, "READY")],
        cite: "03 §2: GPIO7[0] on PE_0, low after boot",
    },
    NetDef {
        name: "dsp2_spi",
        kind: Spi,
        ends: &[Host("SSP1"), Dsp(2, "SPI")],
        cite: "03 §2, 02 §8.1: SSP1 SCK PF_4, MISO PF_6, MOSI PF_7",
    },
    NetDef {
        name: "dsp2_cs",
        kind: Wire(IDLE_HIGH),
        ends: &[Host("PF_5"), Dsp(2, "SPIDS")],
        cite: "03 §2: GPIO7[19] on PF_5 -> DSP 2 SPIDS",
    },
    NetDef {
        name: "dsp2_reset",
        kind: Wire(RESET_PULL),
        ends: &[Host("PD_16"), Dsp(2, "RESET")],
        cite: "03 §2: GPIO6[30] on PD_16, active low",
    },
    NetDef {
        name: "dsp2_ready",
        kind: Wire(IDLE_HIGH),
        ends: &[Host("P6_1"), Dsp(2, "READY")],
        cite: "03 §2: GPIO3[0] on P6_1, low after boot",
    },
    NetDef {
        name: "dsp_link_12",
        kind: Link,
        ends: &[Dsp(1, "LINK1"), Dsp(2, "LINK0")],
        cite: "03 §5: DSP 1 LP1 (transmitter) -> DSP 2 LP0 (receiver), the natural wiring of the link setup in the maker's boot image (UNVERIFIED)",
    },
    NetDef {
        name: "dsp_link_21",
        kind: Link,
        ends: &[Dsp(2, "LINK1"), Dsp(1, "LINK0")],
        cite: "03 §5: DSP 2 LP1 -> DSP 1 LP0, if fitted (UNVERIFIED)",
    },
];

/// Host <-> panel controller (spec 06 §2.2, spec 02 §8.3).
pub const PANEL_NETS: &[NetDef] = &[
    NetDef {
        name: "panel_uart",
        kind: Uart,
        ends: &[Host("USART0"), Panel("UART0")],
        cite: "06 §2.2: U0_TXD PF_10 -> P0.3 RXD, U0_RXD PF_11 <- P0.2 TXD",
    },
    NetDef {
        name: "panel_reset",
        kind: Wire(RESET_PULL),
        ends: &[Host("PF_1"), Panel("RESET")],
        cite: "06 §2.2: GPIO7[16] on PF_1 -> RESET, active low",
    },
    NetDef {
        name: "panel_host_ready",
        kind: Wire(IDLE_HIGH),
        ends: &[Host("PE_15"), Panel("P2.10")],
        cite: "06 §2.2: GPIO7[15] on PE_15 -> P2.10 (ISP entry when low at reset)",
    },
    NetDef {
        name: "panel_ready",
        kind: Wire(IDLE_HIGH),
        ends: &[Panel("P3.0"), Host("PD_10")],
        cite: "06 §2.2: P3.0 -> GPIO6[24] on PD_10",
    },
];

/// Host-read switch multiplexer (spec 02 §8.6, spec 10 §3.4), MIDI (10 §2), switched outputs
/// (10 §4), display power (07 §1.4), consoles (02 §7).
pub const HOST_IO_NETS: &[NetDef] = &[
    NetDef {
        name: "ident_clock",
        kind: Wire(Pull::None),
        ends: &[Host("P2_4"), Dev("ident", "SCL")],
        cite: "origin not recorded: GPIO5[4] on P2_4, identity device clock",
    },
    NetDef {
        name: "ident_data",
        kind: Wire(IDLE_HIGH),
        ends: &[Host("P2_3"), Dev("ident", "SDA")],
        cite: "origin not recorded: GPIO5[3] on P2_3, identity device data (open drain)",
    },
    NetDef {
        name: "mux_sel0",
        kind: Wire(Pull::None),
        ends: &[Host("PF_9"), Dev("swmux", "SEL0")],
        cite: "02 §8.6/§8.8: GPIO7[23] on PF_9, select bit 0",
    },
    NetDef {
        name: "mux_sel1",
        kind: Wire(Pull::None),
        ends: &[Host("P4_0"), Dev("swmux", "SEL1")],
        cite: "02 §8.6/§8.8: GPIO2[0] on P4_0, select bit 1",
    },
    NetDef {
        name: "mux_sel2",
        kind: Wire(Pull::None),
        ends: &[Host("PF_8"), Dev("swmux", "SEL2")],
        cite: "02 §8.6/§8.8: GPIO7[22] on PF_8, select bit 2",
    },
    NetDef {
        name: "mux_sense_a",
        kind: Wire(IDLE_HIGH),
        ends: &[Dev("swmux", "A"), Host("P8_0")],
        cite: "02 §8.6/§8.8: GPIO4[0] on P8_0, switch i, active low",
    },
    NetDef {
        name: "mux_sense_b",
        kind: Wire(IDLE_HIGH),
        ends: &[Dev("swmux", "B"), Host("PC_1")],
        cite: "02 §8.6/§8.8: GPIO6[0] on PC_1, switch i+6, active low",
    },
    NetDef {
        name: "toe_switch",
        kind: Wire(IDLE_HIGH),
        ends: &[Dev("swmux", "TOE"), Host("PC_3")],
        cite: "02 §8.6/§8.8: GPIO6[2] on PC_3, switch 12, active low",
    },
    NetDef {
        name: "midi",
        kind: Uart,
        ends: &[Host("UART1"), Dev("midi", "DIN")],
        cite: "10 §2.1: U1_TXD P3_4 -> MIDI OUT, U1_RXD P3_5 <- MIDI IN",
    },
    NetDef {
        name: "midi_gpio",
        kind: Wire(Pull::None),
        ends: &[Host("PE_14"), Dev("midi", "EN")],
        cite: "02 §8.4: GPIO7[14] on PE_14, pulsed at MIDI start (purpose UNVERIFIED)",
    },
    NetDef {
        name: "ext_amp_tip",
        kind: Wire(Pull::None),
        ends: &[Host("PA_3"), Dev("extamp", "TIP")],
        cite: "10 §4: GPIO4[10] on PA_3, high = closed (UNVERIFIED)",
    },
    NetDef {
        name: "ext_amp_ring",
        kind: Wire(Pull::None),
        ends: &[Host("P8_1"), Dev("extamp", "RING")],
        cite: "10 §4: GPIO4[1] on P8_1, high = closed (UNVERIFIED)",
    },
    NetDef {
        name: "display_power",
        kind: Wire(Pull::None),
        ends: &[Host("P6_7"), Dev("lcd", "POWER")],
        cite: "07 §1.4, 02 §8.5: GPIO5[15] on P6_7, 0 = on (UNVERIFIED)",
    },
    NetDef {
        name: "console",
        kind: Uart,
        ends: &[Host("USART2"), Dev("console", "UART")],
        cite: "02 §7: USART2 debug console, 115 200 Bd",
    },
    NetDef {
        name: "link_ctl",
        kind: Uart,
        ends: &[Host("USART3"), Dev("linkctl", "UART")],
        cite: "02 §7, 10 §5: USART3 digital-link control data, 230 400 Bd",
    },
];

/// General outputs whose purpose the specs leave open (spec 02 §8.7, §8.8, 10 §4). They end on an
/// observer that only records their levels. Origin of the output numbers and of the notes on the
/// console start not recorded.
pub const OBSERVED_OUTPUTS: &[(&str, &str)] = &[
    ("P1_4", "GPIO0[11] set at boot"),
    ("PD_1", "GPIO6[15] output 0"),
    ("PC_8", "GPIO6[7] output 1"),
    ("P9_3", "GPIO4[15] output 2"),
    ("P9_4", "GPIO5[17] output 3"),
    ("P1_16", "GPIO0[3] output 4"),
    ("PD_11", "GPIO6[25] output 5"),
    ("PE_3", "GPIO7[3] output 11"),
    ("P8_2", "GPIO4[2] output 12"),
    ("P6_6", "GPIO0[5] output 13"),
    ("P9_6", "GPIO4[11] output 14"),
    ("PF_2", "GPIO7[17] touched at console start"),
    ("P0_1", "GPIO0[1] touched at console start"),
];

/// USB audio serial port I2S0 (spec 05 §3, 02 §8.2): the far end is a DSP serial port,
/// which one is UNVERIFIED (spec 05 §3.3); see [`BoardOptions::i2s0_dsp`].
pub const I2S0_CITE: &str =
    "05 §3, 02 §8.2: I2S0 RX_SCK P6_0, RX_WS P3_1, TX_SDA P3_2, RX_SDA P6_2; clock slave";

/// Board choices the specs leave open.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct BoardOptions {
    /// DSP (1 or 2) whose serial port carries the I2S0 USB-audio lines (spec 05 §3.3).
    pub i2s0_dsp: u8,
    /// DAI pins of that DSP carrying the I2S0 data (DSP -> host, host -> DSP); not in the specs
    /// (the DSP firmware routes them). None: the I2S0 link is not connected.
    pub i2s0_pins: (Option<u8>, Option<u8>),
    /// Record the I2S0 words both ways (`DaiTap::i2s0_trace`).
    pub i2s0_trace: bool,
    /// Board straps on DSP DPI pins (pin 1..=14, level), per DSP. Default: DPI_P14 low on DSP 1
    /// and nothing on DSP 2, which tells the two DSPs apart (UNVERIFIED, docs/open-questions.md,
    /// board 12; `--dsp-strap dsp2:14=0` gives the other assignment).
    pub dsp_straps: [Vec<(u8, bool)>; 2],
    /// While link-port words flow, the two DSPs stay within this many link word times of each
    /// other (1 = exact: no word arrives more than one word time late). Default 4 (~108 ns at
    /// the usual link clock), a fraction of the cost of exact.
    pub link_lead_words: u32,
    /// S/PDIF links between the DSPs: ((DSP, DIT pin), (DSP, DIR pin)); off by default
    /// (UNVERIFIED, docs/open-questions.md, board).
    pub dsp_spdif_links: Vec<((u8, u8), (u8, u8))>,
    /// DSP pin used as the ready output (spec 03 §2: "a FLAG pin is likely"): a FLAG number
    /// 0-3 or a DPI pin. Default FLAG3 (docs/open-questions.md, board 2).
    pub dsp_ready: DspPin,
    /// DSP pin the host chip select reaches (SPI slave select, ADSP-21469 DS: SPIDS on DPI).
    pub dsp_spids: DspPin,
    /// eMMC capacity in sectors (spec 09 §1: at least 0x3B7607 used).
    pub emmc_sectors: u64,
    /// Host crystal (spec 02 §3: 12 MHz, UNVERIFIED).
    pub host_xtal_hz: u64,
    /// DSP CLKIN (ADSP-21469 DS; board value UNVERIFIED).
    pub dsp_clkin_hz: u64,
    /// Serial number the identity device reports; the default is a placeholder,
    /// not any unit's.
    pub unit_serial: u32,
    /// Resets and restarts, loader, memory and card of the host.
    pub host: crate::hostmodel::HostSetup,
    /// Words written before the host's first instruction: address and value.
    pub host_words: Vec<(u32, u32)>,
    /// Audio clocks that reach each DSP's DAI pins from outside (spec 05 §1: the master clock
    /// is generated or distributed on the DSP side; which part drives which pin is UNVERIFIED).
    pub dsp_clocks: [DspClocks; 2],
}

/// External clocks on a DSP's DAI pins.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct DspClocks {
    /// A free-running clock (master clock) on a DAI pin: (pin, Hz).
    pub mclk: Option<(u8, u64)>,
    /// Frame rate of every frame-sync clock below.
    pub fs_hz: u64,
    /// Frame syncs with their bit clocks: (FS pin, bit-clock pin, bits per frame).
    pub frames: Vec<(u8, Option<u8>, u32)>,
    /// How the owner of a clock drives it, by frame-sync pin: edge, polarity and length of the frame
    /// sync. A clock that is not named suits every program; nothing is known of the real ones.
    pub forms: Vec<(u8, adsp2146x::ClockForm)>,
    /// Bits from the frame sync to the first data bit of the device on a data pin.
    pub data_delay: Vec<(u8, u32)>,
}

impl Default for DspClocks {
    // TRLC-LINKS: REQ-SIM-017
    /// Spec 05 §1.1: a 24.576 MHz (512 fs, inferred) master clock on DAI P07, a 48 kHz frame
    /// clock on P01, and the frame sync / bit clock pairs P16/P17 (TDM8, 256 bits), P10/P11 and
    /// P04/P09 (I2S, 64 bits), all driven from the board side (UNVERIFIED). The pins were first
    /// taken from a run of a DSP program in the simulator, by all our records the maker's
    /// firmware; not measured on a unit.
    fn default() -> Self {
        DspClocks {
            mclk: Some((7, 24_576_000)),
            fs_hz: 48_000,
            frames: vec![
                (1, None, 64),
                (16, Some(17), 256),
                (10, Some(11), 64),
                (4, Some(9), 64),
            ],
            forms: vec![],
            data_delay: vec![],
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum DspPin {
    Flag(u8),
    Dpi(u8),
    Dai(u8),
}

impl Default for BoardOptions {
    // TRLC-LINKS: REQ-SIM-017
    fn default() -> Self {
        BoardOptions {
            i2s0_dsp: 1,
            i2s0_pins: (None, None),
            i2s0_trace: false,
            dsp_straps: [vec![(14, false)], vec![]],
            dsp_spdif_links: vec![],
            link_lead_words: 4,
            dsp_ready: DspPin::Flag(3),
            dsp_spids: DspPin::Dpi(4),
            emmc_sectors: crate::storage::DEFAULT_SECTORS,
            host_xtal_hz: 12_000_000,
            dsp_clkin_hz: 25_000_000,
            unit_serial: 1_234_567,
            host: Default::default(),
            host_words: Vec::new(),
            dsp_clocks: [DspClocks::default(), DspClocks::default()],
        }
    }
}

// TRLC-LINKS: REQ-SIM-017
/// Every net of the board, in a fixed order.
pub fn all_nets() -> impl Iterator<Item = &'static NetDef> {
    DSP_NETS.iter().chain(PANEL_NETS).chain(HOST_IO_NETS)
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-017
    #[test]
    fn names_unique_and_every_net_has_two_ends() {
        let mut names: Vec<_> = all_nets().map(|n| n.name).collect();
        names.sort();
        let len = names.len();
        names.dedup();
        assert_eq!(names.len(), len);
        assert!(all_nets().all(|n| n.ends.len() >= 2 && !n.cite.is_empty()));
    }

    // TRLC-LINKS: REQ-SIM-017
    /// The DSP ready line defaults to FLAG3 (open question board 2): the maker's firmware, run
    /// in the simulator, drops FLAG3 when ready and keeps FLAG2 high. Not measured on a unit.
    #[test]
    fn dsp_ready_defaults_to_flag3() {
        assert_eq!(BoardOptions::default().dsp_ready, DspPin::Flag(3));
    }

    // TRLC-LINKS: REQ-SIM-017
    /// The DSP identity strap (DPI_P14 low) is on DSP 1 (open question board 12): the DSP booted
    /// first takes the role that waits for the other's first link-port message.
    #[test]
    fn identity_strap_is_on_dsp1() {
        assert_eq!(
            BoardOptions::default().dsp_straps,
            [vec![(14, false)], vec![]]
        );
    }

    // TRLC-LINKS: REQ-SIM-017
    #[test]
    fn no_host_pin_used_twice() {
        let mut pins: Vec<&str> = all_nets()
            .flat_map(|n| n.ends.iter())
            .filter_map(|e| if let Host(p) = e { Some(*p) } else { None })
            .chain(OBSERVED_OUTPUTS.iter().map(|o| o.0))
            .collect();
        pins.sort();
        let len = pins.len();
        pins.dedup();
        assert_eq!(pins.len(), len);
    }
}
