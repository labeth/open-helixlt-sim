// ENGMODEL-OWNER-UNIT: FU-BOARD
//! Board assembly and netlist wiring for the HX Stomp Stages (a), (b), and (c)
//! (see `docs/stomp-sim.md`).

use crate::assemble::{m0_config, m4_config};
use crate::audio::{DaiTap, I2s0Link};
use crate::core::Armv7mCore;
use crate::cosim::{Board, ChipId, NetKind, Port, Pull};
use crate::dsp::DspChip;
use crate::host::HostChip;
use crate::ident::IdentDevice;
use crate::parts::{Observer, Terminal};
use crate::stomp::boot::{apply_host_boot, paced_boot_frames, StompHostBoot, StompHostStandIn};
use crate::stomp::layout::STOMP_DSP_NETS;
use crate::stomp::panel::StompPanelStandIn;
use crate::stomp::{StompBoard, StompIds, StompMedia, StompOptions};
use crate::storage::SECTOR;
use crate::wiring::{End, Kind};
use devices::emmc::{Emmc, EmmcConfig};
use sim_core::PS_PER_US;

// TRLC-LINKS: REQ-SIM-120
fn build_dsp_chip(opts: &StompOptions) -> DspChip {
    let cfg = adsp2146x::Config {
        clkin_hz: opts.dsp_clkin_hz,
        ..Default::default()
    };
    let mut dsp = DspChip::new("dsp", cfg, opts.dsp_ready);
    dsp.clocks = opts.dsp_clocks.clone();
    dsp.straps = opts.dsp_straps.clone();
    dsp
}

// TRLC-LINKS: REQ-SIM-120
fn wire_dai_tap(b: &mut Board, dsp: ChipId, daitap: ChipId) {
    for pin in 1..=20u8 {
        let dsp_p = crate::dsp::dai_port(pin);
        let tap_p = DaiTap::port(1, pin);
        b.connect(
            &format!("dsp_dai{pin}"),
            NetKind::Channel,
            &[(dsp, dsp_p), (daitap, tap_p)],
        );
    }
}

// TRLC-LINKS: REQ-SIM-120
fn connect_pair(b: &mut Board, net: (&str, NetKind), ends: ((ChipId, &str), (ChipId, &str))) {
    let ((ca, pa_name), (cc, pc_name)) = ends;
    if let (Some(pa), Some(pc)) = (
        b.chip(ca).port_by_name(pa_name),
        b.chip(cc).port_by_name(pc_name),
    ) {
        b.connect(net.0, net.1, &[(ca, pa), (cc, pc)]);
    }
}

// TRLC-LINKS: REQ-SIM-120
fn resolve_end(b: &Board, pair: (ChipId, ChipId), end: &End) -> Option<(ChipId, Port)> {
    let (cid, pname) = match end {
        End::Host(n) => (pair.0, *n),
        End::Dsp(1, n) => (pair.1, *n),
        _ => return None,
    };
    b.chip(cid).port_by_name(pname).map(|p| (cid, p))
}

// TRLC-LINKS: REQ-SIM-120
fn wire_dsp_only_nets(b: &mut Board, host: ChipId, dsp: ChipId) {
    for net in STOMP_DSP_NETS {
        let kind = match net.kind {
            Kind::Wire(p) => NetKind::Wire(p),
            Kind::Spi | Kind::Audio | Kind::Uart | Kind::Link => NetKind::Channel,
        };
        let members: Vec<(ChipId, Port)> = net
            .ends
            .iter()
            .filter_map(|e| resolve_end(b, (host, dsp), e))
            .collect();
        if members.len() >= 2 {
            b.connect(net.name, kind, &members);
        }
    }
}

// TRLC-LINKS: REQ-SIM-120
pub(crate) fn build_dsp_only(
    ldr_record: Option<&[u8]>,
    opts: StompOptions,
) -> Result<StompBoard, String> {
    let frames = match ldr_record {
        Some(rec) => paced_boot_frames(rec, opts.boot_kernel_pause_us * PS_PER_US)?,
        None => Vec::new(),
    };
    let mut b = Board::new();
    let host = b.add(Box::new(StompHostStandIn::new(frames, &opts)));
    let dsp = b.add(Box::new(build_dsp_chip(&opts)));
    let daitap = b.add(Box::new(DaiTap::default()));
    wire_dsp_only_nets(&mut b, host, dsp);
    wire_dai_tap(&mut b, dsp, daitap);
    b.power_on();
    Ok(StompBoard {
        board: b,
        ids: StompIds {
            host,
            dsp,
            daitap,
            console: None,
            midi: None,
            ident: None,
            observer: None,
            panel: None,
        },
        opts,
        stand_ins: vec![
            "StompHostStandIn (replaces LPC4350 host MCU)",
            "DaiTap (ideal 24-bit converters on DAI1..20, no codec ICs)",
            "DspClocks (board-driven MCLK/FS/SCLK stand-in on DAI pins)",
        ],
    })
}

// TRLC-LINKS: REQ-SIM-120
fn build_stand_in_list(opts: &StompOptions) -> Vec<&'static str> {
    let mut stand_ins = vec![
        "DaiTap (ideal 24-bit converters on DAI1..20, no physical codec ICs)",
        "DspClocks (board-driven 49.152 MHz MCLK stand-in on DAI07; hardware wiring UNVERIFIED)",
        "No front-panel coprocessor SWD peer (PC_8 pulled high as a stand-in)",
        "Mono guitar input jack detect pulled high (P1_17 / GPIO0[12]; physical switch polarity UNVERIFIED)",
        "SPIFI NOR W25Q64 JEDEC stand-in (EF 40 17; physical HX Stomp flash part UNKNOWN)",
    ];
    if opts.panel_events.is_empty() {
        stand_ins.push("No front-panel button/encoder/LED hardware (controls absent)");
    } else {
        stand_ins.push(
            "StompPanelStandIn (front-panel I2C0 slave 0x40 stand-in injecting control events)",
        );
    }
    stand_ins
}

// TRLC-LINKS: REQ-SIM-120
fn build_full_host(
    media: StompMedia,
    boot: StompHostBoot,
    opts: &StompOptions,
) -> Result<(HostChip<Armv7mCore>, Vec<&'static str>), String> {
    let mut stand_ins = build_stand_in_list(opts);
    let mut h = HostChip::new(
        lpc43xx::chip::Lpc4350::new(lpc43xx::clocks::ExtClocks {
            xtal_hz: opts.host_xtal_hz,
            ..Default::default()
        }),
        (Armv7mCore::new(m4_config()), Armv7mCore::new(m0_config())),
        opts.sdram_bytes,
    );
    h.ssp_burst = opts.ssp_burst;
    h.emmc = media.emmc.or_else(|| {
        let mut cfg = EmmcConfig::new(opts.emmc_sectors * SECTOR as u64);
        cfg.sector_addressing = Some(true);
        Some(Emmc::in_memory(cfg))
    });
    if let Some(flash) = media.spifi_flash {
        let ncfg = devices::spi_nor::SpiNorConfig {
            jedec_id: opts.spifi_jedec_id,
            ..Default::default()
        };
        let mut nor = devices::spi_nor::SpiNor::new(ncfg);
        nor.store().write(0, &flash);
        h.spifi = Some(nor);
    }
    apply_host_boot(&mut h, boot, &mut stand_ins)?;
    h.poke(&opts.host_words);
    Ok((h, stand_ins))
}

// TRLC-LINKS: REQ-SIM-120
fn wire_full_peripherals(b: &mut Board, ids: StompIds, opts: &StompOptions) {
    let (host, dsp, daitap) = (ids.host, ids.dsp, ids.daitap);
    connect_pair(
        b,
        ("dsp_spi", NetKind::Channel),
        ((host, "SSP0"), (dsp, "SPI")),
    );
    connect_pair(
        b,
        ("dsp_cs", NetKind::Wire(Pull::Up)),
        ((host, opts.dsp_cs_pin.as_str()), (dsp, "SPIDS")),
    );
    connect_pair(
        b,
        ("dsp_reset", NetKind::Wire(Pull::Down)),
        ((host, opts.dsp_reset_pin.as_str()), (dsp, "RESET")),
    );
    connect_pair(
        b,
        ("dsp_ready", NetKind::Wire(Pull::Up)),
        ((host, opts.dsp_ready_pin.as_str()), (dsp, "READY")),
    );
    connect_pair(
        b,
        ("usb_i2s", NetKind::Channel),
        ((host, "I2S0"), (daitap, "I2S0")),
    );
    connect_pair(
        b,
        ("console", NetKind::Channel),
        ((host, "USART2"), (ids.console.unwrap(), "UART")),
    );
    connect_pair(
        b,
        ("midi", NetKind::Channel),
        ((host, "USART3"), (ids.midi.unwrap(), "DIN")),
    );
}

// TRLC-LINKS: REQ-SIM-120
fn wire_full_straps(b: &mut Board, ids: StompIds) {
    let (host, ident, obs) = (ids.host, ids.ident.unwrap(), ids.observer.unwrap());
    connect_pair(
        b,
        ("ident_clock", NetKind::Wire(Pull::None)),
        ((host, "P2_4"), (ident, "SCL")),
    );
    connect_pair(
        b,
        ("ident_data", NetKind::Wire(Pull::Up)),
        ((host, "P2_3"), (ident, "SDA")),
    );
    connect_pair(
        b,
        ("display_power", NetKind::Wire(Pull::None)),
        ((host, "P6_7"), (obs, "P6_7")),
    );
    // PE_2 (GPIO7[2]): active-low test-mode strap (observed in simulation; physical pull-up UNVERIFIED).
    connect_pair(
        b,
        ("test_mode_strap", NetKind::Wire(Pull::Up)),
        ((host, "PE_2"), (obs, "PE_2")),
    );
    // PC_8 (GPIO6[7]): coprocessor SWD line held high as stand-in when no coprocessor is modelled.
    connect_pair(
        b,
        ("panel_swd_skip", NetKind::Wire(Pull::Up)),
        ((host, "PC_8"), (obs, "PC_8")),
    );
    // P1_17 (GPIO0[12]): mono guitar input jack sense pulled high (physical polarity UNVERIFIED).
    connect_pair(
        b,
        ("guitar_in_l_jack", NetKind::Wire(Pull::Up)),
        ((host, "P1_17"), (obs, "P1_17")),
    );
    if let Some(pid) = ids.panel {
        connect_pair(
            b,
            ("panel_i2c", NetKind::Channel),
            ((host, "I2C0"), (pid, "I2C0")),
        );
    }
}

// TRLC-LINKS: REQ-SIM-120
fn add_full_devices(b: &mut Board, host: ChipId, opts: &StompOptions) -> StompIds {
    let dsp = b.add(Box::new(build_dsp_chip(opts)));
    let mut tap = DaiTap::default();
    tap.i2s0 = I2s0Link {
        dsp: 1,
        tx_pin: opts.i2s0_pins.0,
        rx_pin: opts.i2s0_pins.1,
        ..Default::default()
    };
    let daitap = b.add(Box::new(tap));
    let console = b.add(Box::new(Terminal::new("console", 115_200)));
    let midi = b.add(Box::new(Terminal::new("midi", 31_250)));
    let mut ident_dev = IdentDevice::new(opts.unit_serial);
    ident_dev.allow_any_b1 = true;
    let ident = b.add(Box::new(ident_dev));
    let observer = b.add(Box::new(Observer::new(
        "observer",
        &["P6_7", "PE_2", "PC_8", "P1_17"],
    )));
    let panel = (!opts.panel_events.is_empty())
        .then(|| b.add(Box::new(StompPanelStandIn::new(opts.panel_events.clone()))));
    StompIds {
        host,
        dsp,
        daitap,
        console: Some(console),
        midi: Some(midi),
        ident: Some(ident),
        observer: Some(observer),
        panel,
    }
}

// TRLC-LINKS: REQ-SIM-120
pub(crate) fn build_full(
    media: StompMedia,
    boot: StompHostBoot,
    opts: StompOptions,
) -> Result<StompBoard, String> {
    let (h, stand_ins) = build_full_host(media, boot, &opts)?;
    let mut b = Board::new();
    let host = b.add(Box::new(h));
    let ids = add_full_devices(&mut b, host, &opts);
    wire_full_peripherals(&mut b, ids, &opts);
    wire_full_straps(&mut b, ids);
    wire_dai_tap(&mut b, ids.dsp, ids.daitap);
    b.power_on();
    Ok(StompBoard {
        board: b,
        ids,
        opts,
        stand_ins,
    })
}
