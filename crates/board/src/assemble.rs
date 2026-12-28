// ENGMODEL-OWNER-UNIT: FU-BOARD
//! Put the full chip models on a [`HelixBoard`] and load firmware the way the unit does:
//! the eMMC holds the package records (spec 09 §2.1), the resident loader HLE starts the host
//! from record 0 (spec 02 §4.2), the panel flash holds the panel firmware (spec 06 §2, as
//! programmed at the factory), the DSPs are booted by the host firmware (spec 03 §3).

use crate::core::Armv7mCore;
use crate::dsp::DspChip;
use crate::helix::{HelixBoard, Parts};
use crate::host::HostChip;
use crate::image::{self, LoadImage, Segment};
use crate::package::Package;
use crate::panel::{PanelChip, IAP_ENTRY};
use crate::storage;
use crate::wiring::BoardOptions;
use devices::emmc::{Emmc, EmmcConfig, Partition};
use std::path::PathBuf;

/// Where the eMMC contents come from.
pub enum EmmcSource {
    /// Build the factory layout from a package (in memory, copy-on-write).
    Package(Box<Package>),
    /// A raw device image file (never written).
    Image(PathBuf),
    /// Blank device.
    Empty,
    /// A device kept from an earlier run (power cut, [`power_cut`]).
    Device(Box<Emmc>),
}

pub struct Firmware {
    pub emmc: EmmcSource,
    /// Host image to start instead of reading record 0 from the eMMC (own firmware).
    pub host: Option<LoadImage>,
    /// Panel flash contents (raw image at address 0). None: record 3 of the package, if any.
    pub panel_flash: Option<Vec<u8>>,
    /// Leave chips out (stand-ins supplied by the caller in `parts`).
    pub parts: Parts,
    /// SPIFI NOR flash contents: when given, the host boots through the boot ROM from SPIFI
    /// (an own resident loader, spec 02 §4.2) instead of the loader HLE.
    pub spifi_image: Option<Vec<u8>>,
}

/// SDRAM size on EMC CS0. Spec 02 §2: "at least 8 MiB", the EMC maximum for x16 devices is
/// 64 MiB; 64 MiB is used (UNVERIFIED).
pub const SDRAM_BYTES: usize = 64 << 20;

// TRLC-LINKS: REQ-SIM-030, REQ-SIM-031
/// LPC4350 M4: 53 interrupt lines (UM10503 Table 30, IRQ 0-52), 3 priority bits (§9.3).
pub fn m4_config() -> armv7m::Config {
    armv7m::Config::cortex_m4f(53, 3)
}
// TRLC-LINKS: REQ-SIM-030, REQ-SIM-031
/// LPC4350 M0APP: 32 interrupt lines (UM10503 Table 31).
pub fn m0_config() -> armv7m::Config {
    let mut c = armv7m::Config::cortex_m0(32);
    c.name = "m0app".into();
    c
}
// TRLC-LINKS: REQ-SIM-030, REQ-SIM-031
/// Panel MCU: LPC177x is a Cortex-M3 with 41 IRQs and 5 priority bits (UM10470 §6.1).
pub fn panel_core_config() -> armv7m::Config {
    let mut c = armv7m::Config::cortex_m3(41, 5);
    c.name = "panel".into();
    c
}

// TRLC-LINKS: REQ-SIM-030, REQ-SIM-031
pub(crate) fn sp_for(img: &LoadImage) -> u32 {
    // The image sets its own stack (spec 02 §4.3); the loader starts it with the first word of
    // the segment holding the entry, which is the vector table's initial SP.
    let e = img.entry & !1;
    img.segments
        .iter()
        .find(|s| e >= s.addr && e < s.addr + s.data.len() as u32)
        .and_then(|s| s.data.get(0..4))
        .map(|w| u32::from_le_bytes(w.try_into().unwrap()))
        .unwrap_or(0x1000_8000)
}

// TRLC-LINKS: REQ-SIM-030, REQ-SIM-031
pub fn build(mut fw: Firmware, opts: BoardOptions) -> Result<HelixBoard, String> {
    let src = std::mem::replace(&mut fw.emmc, EmmcSource::Empty);
    let (mut emmc, mut pkg_panel) = factory_emmc(src, &opts)?;
    // ---- panel flash without a package: record 3 read back from the eMMC (a unit's panel MCU
    // holds the firmware of record 3, spec 06 §2; the host only re-flashes it on a mismatch)
    if pkg_panel.is_none() && fw.panel_flash.is_none() {
        pkg_panel = emmc_panel_flash(&mut emmc);
    }
    let given = fw.host.take();
    let host_img = if opts.host.model.loads_first() {
        None // the loader model reads the card itself
    } else {
        host_image(given.clone(), &mut emmc)?
    };
    // ---- chips
    let mut parts = std::mem::take(&mut fw.parts);
    if parts.host.is_none() {
        let boot = (fw.spifi_image.take(), host_img.as_ref());
        parts.host = Some(host_part(emmc, boot, (&opts, given))?);
    }
    for (n, slot) in [(1u8, &mut parts.dsp1), (2, &mut parts.dsp2)] {
        if slot.is_none() {
            *slot = Some(dsp_part(n, &opts));
        }
    }
    if parts.panel.is_none() {
        parts.panel = Some(panel_part(fw.panel_flash.take().or(pkg_panel)));
    }
    Ok(HelixBoard::new(parts, opts))
}

// TRLC-LINKS: REQ-SIM-030, REQ-SIM-031
/// The eMMC (an image file, a device given whole, or blank) with a package's records placed in
/// the factory layout (spec 09 §2.1); with the panel flash of the package's record 3, if any.
fn factory_emmc(src: EmmcSource, opts: &BoardOptions) -> Result<(Emmc, Option<Vec<u8>>), String> {
    let mut cfg = EmmcConfig::new(opts.emmc_sectors * storage::SECTOR as u64);
    cfg.sector_addressing = opts.host.sector_addressing;
    let pkg = match src {
        EmmcSource::Image(p) => {
            let e = Emmc::from_image(cfg, &p).map_err(|e| format!("{}: {e}", p.display()))?;
            return Ok((e, None));
        }
        EmmcSource::Device(d) => return Ok((*d, None)),
        EmmcSource::Empty => return Ok((Emmc::in_memory(cfg), None)),
        EmmcSource::Package(pkg) => pkg,
    };
    let mut emmc = Emmc::in_memory(cfg);
    let st = emmc.store(Partition::User).ok_or("no user partition")?;
    for r in &pkg.records {
        storage::place_record(&mut |o, d| st.write(o, d), r).map_err(|e| format!("{e:?}"))?;
    }
    let panel = pkg
        .record(3)
        .and_then(|r3| image::parse_panel_image(&r3.image).ok().map(|p| p.flash));
    Ok((emmc, panel))
}

// TRLC-LINKS: REQ-SIM-030, REQ-SIM-031
/// The panel flash of record 3 read back from the eMMC, if it holds a valid panel image.
fn emmc_panel_flash(emmc: &mut Emmc) -> Option<Vec<u8>> {
    let st = emmc.store(Partition::User)?;
    let mut rd = |o: u64, b: &mut [u8]| st.read(o, b);
    let r3 = storage::read_record(&mut rd, 3)?;
    image::parse_panel_image(&r3).ok().map(|p| p.flash)
}

// TRLC-LINKS: REQ-SIM-030, REQ-SIM-031
/// The host image: given, or record 0 read back from the eMMC (spec 02 §4.2 step 3).
fn host_image(given: Option<LoadImage>, emmc: &mut Emmc) -> Result<Option<LoadImage>, String> {
    if given.is_some() {
        return Ok(given);
    }
    let st = emmc.store(Partition::User).ok_or("no user partition")?;
    let mut rd = |o: u64, b: &mut [u8]| st.read(o, b);
    storage::read_record(&mut rd, 0)
        .map(|r0| {
            image::parse_host_image(&r0)
                .map(|h| h.load)
                .map_err(|e| format!("record 0: {e}"))
        })
        .transpose()
}

// TRLC-LINKS: REQ-SIM-030, REQ-SIM-031
/// The host chip with the eMMC; it boots through the boot ROM from a SPIFI NOR flash when one
/// is given, else the loader HLE starts the host image.
fn host_part(
    emmc: Emmc,
    (spifi, img): (Option<Vec<u8>>, Option<&LoadImage>),
    (opts, given): (&BoardOptions, Option<LoadImage>),
) -> Result<Box<dyn crate::cosim::Chip>, String> {
    let mut h = HostChip::new(
        lpc43xx::chip::Lpc4350::new(lpc43xx::clocks::ExtClocks {
            xtal_hz: opts.host_xtal_hz,
            ..Default::default()
        }),
        (Armv7mCore::new(m4_config()), Armv7mCore::new(m0_config())),
        opts.host.sdram.0,
    );
    h.mem.sdram_wraps = opts.host.sdram.1;
    h.emmc = Some(emmc);
    let loads_first = opts.host.model.loads_first();
    h.set_model(opts.host.model.clone(), given);
    if let Some(flash) = spifi {
        let mut nor = devices::spi_nor::SpiNor::new(devices::spi_nor::SpiNorConfig::default());
        nor.store().write(0, &flash);
        h.spifi = Some(nor);
        h.rom_boot_pending = true;
    } else if loads_first {
        h.start_by_loader();
    } else if let Some(img) = img {
        h.load_resident(img, sp_for(img))?;
        let m = &opts.host.model;
        if m.reset.is_some() || m.dump_starts || m.state_starts {
            h.note_resident_start();
        }
    }
    h.poke(&opts.host_words);
    Ok(Box::new(h))
}

// TRLC-LINKS: REQ-SIM-030, REQ-SIM-031
/// DSP `n` (1 or 2) with its clocks, straps and link options; the receiving pin of an S/PDIF
/// link carries a stream at the frame rate.
fn dsp_part(n: u8, opts: &BoardOptions) -> Box<dyn crate::cosim::Chip> {
    let cfg = adsp2146x::Config {
        clkin_hz: opts.dsp_clkin_hz,
        ..Default::default()
    };
    let mut clocks = opts.dsp_clocks[(n - 1) as usize].clone();
    for &(_, (dd, dp)) in &opts.dsp_spdif_links {
        if dd == n && !clocks.frames.iter().any(|f| f.0 == dp) {
            clocks.frames.push((dp, None, 64));
        }
    }
    let mut d = DspChip::new(&format!("dsp{n}"), cfg, opts.dsp_ready);
    d.clocks = clocks;
    d.straps = opts.dsp_straps[(n - 1) as usize].clone();
    d.link_lead_words = opts.link_lead_words;
    Box::new(d)
}

// TRLC-LINKS: REQ-SIM-030, REQ-SIM-031
/// The panel MCU with its flash (vector checksum fixed); power is applied with RESET held by
/// the board pull (wiring: RESET_PULL).
fn panel_part(flash: Option<Vec<u8>>) -> Box<dyn crate::cosim::Chip> {
    let mut mcu = lpc40xx::Lpc40xx::new(lpc40xx::Part::Lpc1774, lpc40xx::Config::default());
    if let Some(mut f) = flash {
        image::fix_vector_checksum(&mut f);
        mcu.load_flash(&f);
    }
    mcu.power_on(0, true);
    let mut core = Armv7mCore::new(panel_core_config());
    crate::core::ArmCore::add_pc_hook(&mut core, IAP_ENTRY);
    Box::new(PanelChip::new(mcu, core))
}

type Host = HostChip<Armv7mCore>;
type Panel = PanelChip<Armv7mCore>;

impl HelixBoard {
    // TRLC-LINKS: REQ-SIM-110
    /// The pins that each chip on the board has driven so far, by its name in the lists. A panel
    /// controller without a program is left out: only its ROM bootloader runs.
    pub fn driven_pins(&self) -> Vec<(&'static str, Vec<sim_core::driven::DrivenPin>)> {
        let b = &self.board;
        let dsp = |n: usize| b.get::<DspChip>(self.ids.dsp[n]);
        let of_dsp = |n: usize| dsp(n).map(|d| d.driven_pins(self.opts.dsp_spids));
        let host = b.get::<Host>(self.ids.host);
        let panel = b.get::<Panel>(self.ids.panel);
        let panel = panel.filter(|p| p.mcu.mem.flash.iter().any(|&b| b != 0xFF));
        [
            ("host", host.map(|h| h.chip.p.driven_pins())),
            ("dsp1", of_dsp(0)),
            ("dsp2", of_dsp(1)),
            ("panel", panel.map(|p| p.mcu.driven_pins())),
        ]
        .into_iter()
        .filter_map(|(chip, pins)| Some((chip, pins?)))
        .collect()
    }
}

/// What survives a power cut: the eMMC contents (as written so far) and the panel flash.
pub struct NonVolatile {
    pub emmc: Option<Emmc>,
    pub panel_flash: Option<Vec<u8>>,
}

// TRLC-LINKS: REQ-SIM-018, REQ-SIM-031
/// Cut the power: every chip stops where it is; the non-volatile memories are taken out (the
/// eMMC sees a power cycle: an interrupted write leaves what was programmed so far, JESD84
/// leaves the rest undefined; the model keeps whole blocks only). The board is left inert.
pub fn power_cut(hb: &mut HelixBoard) -> NonVolatile {
    let emmc = hb
        .board
        .get_mut::<Host>(hb.ids.host)
        .and_then(|h| h.emmc.take())
        .map(|mut e| {
            e.power_cycle();
            e
        });
    let panel_flash = hb
        .board
        .get::<Panel>(hb.ids.panel)
        .map(|p| p.mcu.mem.flash.clone());
    NonVolatile { emmc, panel_flash }
}

// TRLC-LINKS: REQ-SIM-018, REQ-SIM-031
/// Cold start from kept non-volatile state; the host is started by the loader HLE from
/// record 0 on that eMMC, as at any power-on.
pub fn cold_start(nv: NonVolatile, opts: BoardOptions) -> Result<HelixBoard, String> {
    let fw = Firmware {
        emmc: nv
            .emmc
            .map_or(EmmcSource::Empty, |e| EmmcSource::Device(Box::new(e))),
        host: None,
        panel_flash: nv.panel_flash,
        parts: Parts::default(),
        spifi_image: None,
    };
    build(fw, opts)
}

// TRLC-LINKS: REQ-SIM-030, REQ-SIM-031
/// Segments of a raw binary placed at `addr`.
pub fn raw(addr: u32, data: Vec<u8>) -> LoadImage {
    let sp = data
        .get(0..4)
        .map(|w| u32::from_le_bytes(w.try_into().unwrap()));
    let entry = data
        .get(4..8)
        .map(|w| u32::from_le_bytes(w.try_into().unwrap()))
        .unwrap_or(addr | 1);
    LoadImage {
        segments: vec![Segment { addr, data }],
        entry,
        sp,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-110
    /// Every real model can be copied, so the whole board snapshots and restores.
    #[test]
    fn full_board_snapshots() {
        let fw = Firmware {
            emmc: EmmcSource::Empty,
            host: None,
            panel_flash: None,
            parts: Parts::default(),
            spifi_image: None,
        };
        let opts = BoardOptions {
            emmc_sectors: storage::MIN_SECTORS,
            ..Default::default()
        };
        let mut hb = build(fw, opts).unwrap();
        assert!(hb.absent.is_empty());
        let chips: Vec<_> = hb.driven_pins().iter().map(|c| c.0).collect();
        assert_eq!(chips, ["host", "dsp1", "dsp2"], "the panel has no program");
        hb.board.run_until(100 * sim_core::PS_PER_US);
        let s = hb.board.snapshot().expect("all chips copyable");
        hb.board.run_until(200 * sim_core::PS_PER_US);
        assert!(hb.board.restore(&s));
        assert_eq!(hb.board.now(), 100 * sim_core::PS_PER_US);
    }

    // TRLC-LINKS: REQ-SIM-031
    /// REQ-SIM-031: an own loader in SPIFI is started by the boot ROM (straps = SPIFI), runs
    /// in place and ends with semihosting SYS_EXIT.
    #[test]
    fn boots_own_loader_from_spifi() {
        let mut img = Vec::new();
        img.extend_from_slice(&0x1000_1000u32.to_le_bytes()); // initial SP
        img.extend_from_slice(&0x1400_0009u32.to_le_bytes()); // reset: Thumb code at offset 8
        for h in [0x2018u16, 0x4901, 0xBEAB, 0xE7FE] {
            img.extend_from_slice(&h.to_le_bytes()); // movs r0,#0x18; ldr r1,[pc,#4]; bkpt 0xab; b .
        }
        img.extend_from_slice(&0x0002_0026u32.to_le_bytes());
        let fw = Firmware {
            emmc: EmmcSource::Empty,
            host: None,
            panel_flash: None,
            parts: Parts::default(),
            spifi_image: Some(img),
        };
        let opts = BoardOptions {
            emmc_sectors: storage::MIN_SECTORS,
            ..Default::default()
        };
        let mut hb = build(fw, opts).unwrap();
        hb.board.run_until(20 * sim_core::PS_PER_MS);
        let h: &Host = hb.board.get(hb.ids.host).unwrap();
        assert_eq!(
            h.exit_code,
            Some(0),
            "boot outcome {:?} stopped {:?} pc {:#x} faults {:x?} notes {:?}",
            h.boot_outcome,
            h.stopped(),
            h.m4.cpu.pc(),
            h.faults,
            h.chip
                .diag()
                .snapshot()
                .iter()
                .rev()
                .take(5)
                .collect::<Vec<_>>()
        );
    }

    /// A SPIFI image: TIMER0 match interrupt every 1200 timer clocks, the handler clears it
    /// with a write to IR and counts its entries at 0x1000_0000.
    fn timer_irq_image() -> Vec<u8> {
        let mut img = vec![0u8; 0x180];
        let w = |img: &mut Vec<u8>, at: usize, v: u32| {
            img[at..at + 4].copy_from_slice(&v.to_le_bytes())
        };
        w(&mut img, 0, 0x1000_1000); // SP
        w(&mut img, 4, 0x1400_0101); // reset: main at 0x100
        w(&mut img, (16 + 12) * 4, 0x1400_0141); // TIMER0 (IRQ 12): handler at 0x140
                                                 // `ldr rt, [pc, #k]` for code at `at` loading the literal at `lit`
        let ldr = |rt: u16, at: usize, lit: usize| {
            0x4800 | rt << 8 | ((lit - ((at + 4) & !3)) / 4) as u16
        };
        let main: Vec<u16> = vec![
            ldr(0, 0x100, 0x170), // r0 = TIMER0
            ldr(1, 0x102, 0x174), // r1 = 1199
            0x6000 | 6 << 6 | 1,  // str r1, [r0, #0x18]  MR0
            0x2103,               // movs r1, #3          MCR: interrupt and reset on MR0
            0x6000 | 5 << 6 | 1,  // str r1, [r0, #0x14]
            ldr(2, 0x10a, 0x178), // r2 = NVIC ISER0
            ldr(1, 0x10c, 0x17c), // r1 = 1 << 12
            0x6011,               // str r1, [r2]
            0x2101,               // movs r1, #1
            0x6000 | 1 << 6 | 1,  // str r1, [r0, #4]     TCR: run
            0x6881,               // 1: ldr r1, [r0, #8]  TC (a peripheral read each pass)
            0xE7FD,               // b 1b
        ];
        let handler: Vec<u16> = vec![
            ldr(0, 0x140, 0x170), // r0 = TIMER0
            0x2101,               // movs r1, #1
            0x6001,               // str r1, [r0]         IR: clear MR0
            ldr(2, 0x146, 0x160), // r2 = 0x1000_0000
            0x6813,               // ldr r3, [r2]
            0x3301,               // adds r3, #1
            0x6013,               // str r3, [r2]
            0x4770,               // bx lr
        ];
        for (base, code) in [(0x100usize, &main), (0x140, &handler)] {
            for (i, h) in code.iter().enumerate() {
                img[base + 2 * i..base + 2 * i + 2].copy_from_slice(&h.to_le_bytes());
            }
        }
        w(&mut img, 0x160, 0x1000_0000);
        w(&mut img, 0x170, 0x4008_4000);
        w(&mut img, 0x174, 1199);
        w(&mut img, 0x178, 0xE000_E100);
        w(&mut img, 0x17c, 1 << 12);
        img
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
    /// The board's result does not depend on how `run_until` is called (100 ns steps, 10 µs
    /// steps, irregular steps): here a host whose timer interrupt is cleared by the handler. A
    /// slice that ran on after the clear (the core still seeing the line high) would enter the
    /// handler again and again until the slice ended.
    #[test]
    fn board_result_does_not_depend_on_the_call_pattern() {
        let img = timer_irq_image();
        let run = |steps: &mut dyn FnMut(sim_core::Ps) -> sim_core::Ps| {
            let fw = Firmware {
                emmc: EmmcSource::Empty,
                host: None,
                panel_flash: None,
                parts: Parts::default(),
                spifi_image: Some(img.clone()),
            };
            let opts = BoardOptions {
                emmc_sectors: storage::MIN_SECTORS,
                ..Default::default()
            };
            let mut hb = build(fw, opts).unwrap();
            let end = 3 * sim_core::PS_PER_MS;
            while hb.now() < end {
                let t = (hb.now() + steps(hb.now())).min(end);
                hb.board.run_until(t);
            }
            let h: &Host = hb.board.get(hb.ids.host).unwrap();
            let count = u32::from_le_bytes(h.mem.sram1[0..4].try_into().unwrap());
            // every chip's own state (the fabric's statistics count calls and quanta)
            #[cfg(feature = "snapshot")]
            let state: Vec<(String, Vec<u8>)> = (0..hb.board.chip_count())
                .map(|i| {
                    (
                        hb.board.name(i).to_string(),
                        hb.board.chip(i).save().unwrap(),
                    )
                })
                .collect();
            #[cfg(not(feature = "snapshot"))]
            let state = (h.m4.cpu.pc(), h.m4.cpu.cycles());
            (count, state)
        };
        let fine = run(&mut |_| 100_000);
        let coarse = run(&mut |_| 10 * sim_core::PS_PER_US);
        let mut x = 12345u64;
        let odd = run(&mut |_| {
            x = x
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            1 + (x >> 33) % (7 * sim_core::PS_PER_US)
        });
        // one entry per timer period after boot (1200 timer clocks; the boot ROM leaves the
        // timer clock at about 96 MHz: about 240 periods in 3 ms)
        assert!((100..=400).contains(&fine.0), "{} handler entries", fine.0);
        assert_eq!(coarse.0, fine.0, "handler entries, 10 µs steps");
        assert_eq!(odd.0, fine.0, "handler entries, irregular steps");
        for (other, what) in [(&coarse, "10 µs steps"), (&odd, "irregular steps")] {
            #[cfg(feature = "snapshot")]
            for ((name, a), (_, b)) in fine.1.iter().zip(&other.1) {
                let at = a.iter().zip(b).position(|(x, y)| x != y);
                assert!(
                    a == b,
                    "{name} state differs with {what} (first byte {at:?} of {})",
                    a.len()
                );
            }
            #[cfg(not(feature = "snapshot"))]
            assert_eq!(other.1, fine.1, "host core differs with {what}");
        }
    }

    // TRLC-LINKS: REQ-SIM-021
    /// `--exact --speculate` is byte-identical to plain `--exact`: the same board (host timer
    /// interrupt cleared by its handler), 100 ns steps against speculative 10 µs steps from
    /// snapshots, ends in the same state in every chip. This equivalence is what lets
    /// speculative runs be used as evidence.
    #[test]
    fn speculative_exact_equals_plain_exact() {
        let img = timer_irq_image();
        let run = |spec: bool| {
            let fw = Firmware {
                emmc: EmmcSource::Empty,
                host: None,
                panel_flash: None,
                parts: Parts::default(),
                spifi_image: Some(img.clone()),
            };
            let opts = BoardOptions {
                emmc_sectors: storage::MIN_SECTORS,
                link_lead_words: 1,
                ..Default::default()
            };
            let mut hb = build(fw, opts).unwrap();
            // the --exact settings
            hb.board.quantum = crate::cosim::LATE_CALL_PS;
            hb.board.get_mut::<Host>(hb.ids.host).unwrap().interleave = crate::cosim::LATE_CALL_PS;
            if spec {
                hb.board.speculate = Some(crate::cosim::Speculate {
                    quantum: 10 * sim_core::PS_PER_US,
                    span: sim_core::PS_PER_MS,
                });
            }
            let end = 4 * sim_core::PS_PER_MS;
            while hb.now() < end {
                let t = (hb.now() + sim_core::PS_PER_MS).min(end);
                hb.board.run_until(t);
            }
            let h: &Host = hb.board.get(hb.ids.host).unwrap();
            let count = u32::from_le_bytes(h.mem.sram1[0..4].try_into().unwrap());
            let st = hb.board.fabric.stats.clone();
            #[cfg(feature = "snapshot")]
            let state: Vec<(String, Vec<u8>)> = (0..hb.board.chip_count())
                .map(|i| {
                    (
                        hb.board.name(i).to_string(),
                        hb.board.chip(i).save().unwrap(),
                    )
                })
                .collect();
            #[cfg(not(feature = "snapshot"))]
            let state = (h.m4.cpu.pc(), h.m4.cpu.cycles());
            (count, state, st)
        };
        let plain = run(false);
        let spec = run(true);
        assert!(plain.0 > 100, "{} handler entries", plain.0);
        assert_eq!(spec.0, plain.0, "handler entries");
        assert!(spec.2.spec_kept > 0, "speculation ran");
        assert_eq!((plain.2.late_signals, spec.2.late_signals), (0, 0));
        #[cfg(feature = "snapshot")]
        for ((name, a), (_, b)) in plain.1.iter().zip(&spec.1) {
            let at = a.iter().zip(b).position(|(x, y)| x != y);
            assert!(
                a == b,
                "{name} differs with --speculate (first byte {at:?} of {})",
                a.len()
            );
        }
        #[cfg(not(feature = "snapshot"))]
        assert_eq!(spec.1, plain.1, "host core");
    }

    /// A board that boots a counting loop from SPIFI (the host stores its count at
    /// 0x1000_0000), no package.
    #[cfg(feature = "snapshot")]
    fn counting_board() -> HelixBoard {
        let mut img = Vec::new();
        img.extend_from_slice(&0x1000_1000u32.to_le_bytes()); // initial SP
        img.extend_from_slice(&0x1400_0009u32.to_le_bytes()); // reset: Thumb code at offset 8
                                                              // movs r0,#0; ldr r1,[pc,#8]; 1: adds r0,#1; str r0,[r1]; b 1b; nop; .word 0x10000000
        for h in [0x2000u16, 0x4902, 0x3001, 0x6008, 0xE7FC, 0xBF00] {
            img.extend_from_slice(&h.to_le_bytes());
        }
        img.extend_from_slice(&0x1000_0000u32.to_le_bytes());
        let fw = Firmware {
            emmc: EmmcSource::Empty,
            host: None,
            panel_flash: None,
            parts: Parts::default(),
            spifi_image: Some(img),
        };
        let opts = BoardOptions {
            emmc_sectors: storage::MIN_SECTORS,
            ..Default::default()
        };
        build(fw, opts).unwrap()
    }

    #[cfg(feature = "snapshot")]
    const T1: sim_core::Ps = sim_core::PS_PER_MS;

    /// A board run to T1 and its snapshot file, and a fresh board loaded from that file.
    #[cfg(feature = "snapshot")]
    fn saved_and_loaded() -> (HelixBoard, Vec<u8>, HelixBoard) {
        let mut a = counting_board();
        a.board.run_until(T1);
        let file = a.save_snapshot().unwrap();
        let mut b = counting_board();
        b.load_snapshot(&file).unwrap();
        (a, file, b)
    }

    // TRLC-LINKS: REQ-SIM-020
    /// Snapshot to file: a load into a freshly built board gives every chip's state back, and a
    /// load followed by a save gives the file back.
    #[cfg(feature = "snapshot")]
    #[test]
    fn snapshot_file_load_restores_every_chip() {
        let (a, file, b) = saved_and_loaded();
        assert_eq!(b.now(), T1);
        for i in 0..a.board.chip_count() {
            let (x, y) = (
                a.board.chip(i).save().unwrap(),
                b.board.chip(i).save().unwrap(),
            );
            let at = x.iter().zip(&y).position(|(p, q)| p != q);
            assert!(
                x == y,
                "load + save changes chip {} ({} vs {} bytes, first difference at {at:?})",
                a.board.chip(i).name(),
                x.len(),
                y.len()
            );
        }
        assert!(
            b.save_snapshot().unwrap() == file,
            "load + save changes the board state"
        );
    }

    // TRLC-LINKS: REQ-SIM-020
    /// Save at T1, load into a freshly built board, continue both to T2: the saved states at
    /// T2 are byte-identical; a file for another board layout is refused.
    #[cfg(feature = "snapshot")]
    #[test]
    fn snapshot_file_save_load_continue() {
        let (mut a, file, mut b) = saved_and_loaded();
        a.board.run_until(2 * T1);
        b.board.run_until(2 * T1);
        let (sa, sb) = (a.save_snapshot().unwrap(), b.save_snapshot().unwrap());
        assert!(sa == sb, "states differ after continuing");
        assert!(sa != file);
        let h: &Host = b.board.get(b.ids.host).unwrap();
        let count = u32::from_le_bytes(h.mem.sram1[0..4].try_into().unwrap());
        assert!(count > 1000, "host program ran ({count})");
        let mut bad = file.clone();
        bad[8] ^= 1;
        assert!(counting_board().load_snapshot(&bad).is_err());
    }

    // TRLC-LINKS: REQ-SIM-020
    /// Sections after the board state come back in order and do not change the board state; a
    /// cut file is refused.
    #[cfg(feature = "snapshot")]
    #[test]
    fn snapshot_file_sections() {
        let (a, file, _) = saved_and_loaded();
        let secs = vec![(*b"USB0", vec![1u8, 2, 3]), (*b"NONE", Vec::new())];
        let with = a.save_snapshot_with(&secs).unwrap();
        let mut c = counting_board();
        assert_eq!(c.load_snapshot_with(&with).unwrap(), secs);
        assert!(
            c.save_snapshot().unwrap() == file,
            "sections do not change the board state"
        );
        for cut in [with.len() - 1, with.len() - 13, 20] {
            assert!(
                counting_board().load_snapshot_with(&with[..cut]).is_err(),
                "cut at {cut}"
            );
        }
    }
}
