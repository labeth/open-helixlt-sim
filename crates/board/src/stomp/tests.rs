// ENGMODEL-OWNER-UNIT: FU-BOARD
//! Self-contained unit tests for the HX Stomp board (no vendor firmware required;
//! cites ADSP-214xx HWR / loader manual and NXP UM10503).

use super::*;
use crate::core::ArmCore;
use crate::image::{LoadImage, Segment};
use lpc43xx::pins;
use sim_core::PS_PER_MS;

// TRLC-LINKS: REQ-SIM-120
fn build_elf(src: &str) -> Vec<u8> {
    let (obj, d) = sharc_as::assemble_str("prog.s", src, &sharc_as::Options::default());
    let obj = obj.unwrap_or_else(|| panic!("assembly failed: {:?}", d.errors));
    let memtext = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../../open-sharc-toolchain/crates/sharc-ld/mem/adsp21469.mem"
    ))
    .unwrap();
    let mem = sharc_ld::memory::MemoryMap::parse(&memtext).unwrap();
    let out = sharc_ld::link(
        &[sharc_ld::Input {
            name: "prog.s".into(),
            obj,
        }],
        &mem,
        &sharc_ld::Options::default(),
    )
    .unwrap_or_else(|e| panic!("link: {}", e.0));
    out.exe.to_bytes()
}

// TRLC-LINKS: REQ-SIM-120
/// Minimal valid ADSP-21469 SPI slave boot stream (0x180-word boot kernel + FINAL tag 0 block)
/// that clears FLAG3 (drives READY low) and writes `0xC0DE_2146` to DM `0x9A000`.
fn minimal_own_boot_stream() -> Vec<u8> {
    let mut src = String::from(".section .ivt, \"ax\"\n.global _start\n_start:\n");
    for i in 0..0x44 {
        src.push_str(if i == 5 {
            "    JUMP _entry;\n"
        } else {
            "    NOP;\n"
        });
    }
    src.push_str(
        "    JUMP _entry;\n\
         _entry:\n\
             BIT SET FLAGS 0x00000080;\n\
             BIT CLR FLAGS 0x00000040;\n\
             R0 = 0xC0DE2146;\n\
             DM(0x9A000) = R0;\n\
         _halt:\n\
             IDLE;\n\
             JUMP _halt;\n",
    );
    let elf = build_elf(&src);
    let mut s = sharc::Sharc::new(150_000_000);
    sharc::elf::load_elf(&mut s, &elf).expect("load elf");
    let mut words = Vec::with_capacity(0x180 + 3 + 384);
    for i in 0..0x180u32 {
        words.push(s.read_dm32(0x92000 + i).unwrap());
    }
    words.extend([0u32, 0, 0]);
    words.extend(std::iter::repeat_n(0u32, 384));
    words.into_iter().flat_map(|w| w.to_be_bytes()).collect()
}

// TRLC-LINKS: REQ-SIM-120
#[test]
fn stomp_board_wires_single_dsp_without_dsp2_or_panel() {
    let sb = StompBoard::new_dsp_only(None, StompOptions::default()).unwrap();
    let expected_nets = ["dsp_spi", "dsp_reset", "dsp_cs", "dsp_ready"];
    let absent_nets = ["dsp2_spi", "panel_uart"];
    assert_eq!(sb.board.chip_count(), 3);
    assert!(expected_nets.iter().all(|n| sb.board.net(n).is_some()));
    assert!(absent_nets.iter().all(|n| sb.board.net(n).is_none()));
    assert_eq!(
        (sb.opts.sdram_bytes, STOMP_PARTITIONS.len()),
        (32 << 20, 15)
    );
}

// TRLC-LINKS: REQ-SIM-120
#[test]
fn stomp_stage_a_boots_own_spi_slave_program_and_drives_ready() {
    let ldr = minimal_own_boot_stream();
    let mut sb = StompBoard::new_dsp_only(Some(&ldr), StompOptions::default()).unwrap();
    sb.run_until(10 * PS_PER_MS);
    let h = sb.host_standin().unwrap();
    assert!(h.boot_done_at.is_some(), "SPI boot stream finished");
    assert!(h.ready_low_at.is_some(), "DSP drove FLAG3 (READY) low");
    assert_eq!(sb.dsp().sharc.read_dm32(0x9A000), Some(0xC0DE_2146));
}

const DAI_PASSTHROUGH_ASM: &str = r#"
    .section .text, "ax"
    .global _start
_start:
    R0 = 0x01000010;
    DM(0x2430) = R0;
    R0 = 0x00F0000F;
    DM(0x2450) = R0;
    R0 = 0x0000000C;
    DM(0x2440) = R0;
    R0 = 0x00000E00;
    DM(0x2464) = R0;
    R0 = 0x00001000;
    DM(0x247B) = R0;
    R0 = 0x000209F1;
    DM(0x0C00) = R0;
    R0 = 0x020209F1;
    DM(0x0800) = R0;
_loop:
    R1 = DM(0x0C00);
    R2 = 0xC0000000;
    R1 = R1 AND R2;
    IF EQ JUMP _loop;
    R0 = DM(0x0C61);
    R0 = ASHIFT R0 BY -1;
    DM(0x0860) = R0;
    JUMP _loop;
"#;

// TRLC-LINKS: REQ-SIM-120
#[test]
fn stomp_stage_a_audio_passthrough_on_dai() {
    let elf = build_elf(DAI_PASSTHROUGH_ASM);
    let mut opts = StompOptions::default();
    opts.dsp_clocks.frames = vec![(16, Some(17), 64)];
    opts.dsp_clocks.data_delay.clear();
    let mut sb = StompBoard::new_dsp_only(None, opts).unwrap();
    sb.set_dai_input(
        13,
        0,
        Source::Sine {
            hz: 1000.0,
            amp: 0.5,
        },
    );
    let info = sb.load_dsp_elf(&elf).unwrap();
    sb.dsp_mut().sharc.core.pc = info.lookup_symbol("_start").unwrap();
    sb.run_until(10 * PS_PER_MS);
    let pcm = sb.dai_output_pcm(18).expect("audio recorded on DAI18");
    let peak = pcm
        .samples
        .iter()
        .step_by(pcm.channels as usize)
        .map(|x| x.abs())
        .fold(0.0f32, f32::max);
    assert!(pcm.frames() > 200, "recorded {} frames", pcm.frames());
    assert!(
        (peak - 0.25).abs() < 0.02,
        "expected ~0.25 peak, got {peak}"
    );
}

// TRLC-LINKS: REQ-SIM-120
fn scu_reg_pair(name: &str, func_substr: &str, ezi: bool) -> (u32, u32) {
    let id = pins::pin(name).unwrap_or_else(|| panic!("unknown pin {name}"));
    let def = pins::def(id);
    let mode = def
        .funcs
        .iter()
        .position(|f| *f == func_substr)
        .unwrap_or_else(|| panic!("pin {name} has no func {func_substr}: {:?}", def.funcs));
    let sfs = (mode as u32) | if ezi { 0x40 } else { 0 };
    (0x4008_6000 + def.scu_off as u32, sfs)
}

// TRLC-LINKS: REQ-SIM-120
fn ssp0_init_table() -> (Vec<(u32, u32)>, pins::GpioLoc, pins::GpioLoc) {
    let cs = pins::gpio_of(pins::pin("P9_0").unwrap()).unwrap();
    let rst = pins::gpio_of(pins::pin("PE_1").unwrap()).unwrap();
    let rdy = pins::gpio_of(pins::pin("PE_0").unwrap()).unwrap();
    let dir = |p: u8| 0x400F_6000 + 4 * p as u32;
    let set = |p: u8| 0x400F_6200 + 4 * p as u32;
    let pairs = vec![
        scu_reg_pair("P3_0", "SSP0_SCK", false),
        scu_reg_pair("P9_2", "SSP0_MOSI", false),
        scu_reg_pair("P9_1", "SSP0_MISO", true),
        scu_reg_pair("P9_0", &format!("GPIO{}[{}]", cs.port, cs.bit), false),
        scu_reg_pair("PE_1", &format!("GPIO{}[{}]", rst.port, rst.bit), false),
        scu_reg_pair("PE_0", &format!("GPIO{}[{}]", rdy.port, rdy.bit), true),
        (dir(cs.port), 1u32 << cs.bit),
        (set(cs.port), 1u32 << cs.bit),
        (dir(rst.port), 1u32 << rst.bit),
        (set(rst.port), 1u32 << rst.bit),
        (0x4008_3010, 20),
        (0x4008_3000, 0x00CF),
        (0x4008_3004, 0x0002),
        (0, 0),
    ];
    (pairs, cs, rdy)
}

// TRLC-LINKS: REQ-SIM-120
fn ldr_to_wire_frames(ldr: &[u8]) -> Vec<u16> {
    let mut frames = Vec::with_capacity(ldr.len() / 2);
    for chunk in ldr.chunks_exact(4) {
        let w = u32::from_be_bytes(chunk.try_into().unwrap());
        frames.push((w as u16).reverse_bits());
        frames.push(((w >> 16) as u16).reverse_bits());
    }
    frames
}

struct ThumbEmit {
    code_base: u32,
    lit_base: u32,
    insns: Vec<u16>,
}

impl ThumbEmit {
    // TRLC-LINKS: REQ-SIM-120
    fn ldr_lit(&mut self, reg: u16, lit_idx: usize) {
        let pc = self.code_base + (self.insns.len() as u32) * 2;
        let imm8 = (self.lit_base + (lit_idx as u32) * 4 - ((pc + 4) & !3)) / 4;
        self.insns.push(0x4800 | (reg << 8) | (imm8 as u16));
    }

    // TRLC-LINKS: REQ-SIM-120
    fn emit_init_and_delay(&mut self) {
        self.ldr_lit(0, 0);
        let loop_init = self.insns.len();
        self.insns.extend([0xC806, 0x2900]);
        let beq_done = self.insns.len();
        self.insns.extend([0xD000, 0x600A]);
        let off = rel_off(loop_init, self.insns.len()) & 0x07FF;
        self.insns.push(0xE000 | off);
        let init_done = self.insns.len();
        self.insns[beq_done] = 0xD000 | (((init_done - beq_done - 2) as u16) & 0xFF);

        self.ldr_lit(1, 1);
        let loop_delay = self.insns.len();
        self.insns.push(0x3901);
        let off = rel_off(loop_delay, self.insns.len()) & 0xFF;
        self.insns.push(0xD100 | off);
    }

    // TRLC-LINKS: REQ-SIM-120
    fn emit_ssp0_stream(&mut self) {
        self.ldr_lit(1, 2);
        self.ldr_lit(2, 3);
        self.insns.push(0x600A);
        self.ldr_lit(0, 4);
        self.ldr_lit(1, 5);
        self.ldr_lit(2, 6);
        self.insns.push(0x2502);
        let loop_send = self.insns.len();
        self.insns.push(0x4288);
        let bhs_done = self.insns.len();
        self.insns.push(0xD200);
        let wait_tnf = self.insns.len();
        self.insns.extend([0x68D4, 0x422C]);
        let off = rel_off(wait_tnf, self.insns.len()) & 0xFF;
        self.insns.push(0xD000 | off);
        self.insns.extend([0x8803, 0x8113, 0x3002]);
        let off = rel_off(loop_send, self.insns.len()) & 0x07FF;
        self.insns.push(0xE000 | off);
        let send_done = self.insns.len();
        self.insns[bhs_done] = 0xD200 | (((send_done - bhs_done - 2) as u16) & 0xFF);
    }

    // TRLC-LINKS: REQ-SIM-120
    fn emit_wait_ready_and_halt(&mut self) {
        self.insns.push(0x2510);
        let wait_bsy = self.insns.len();
        self.insns.extend([0x68D4, 0x422C]);
        let off = rel_off(wait_bsy, self.insns.len()) & 0xFF;
        self.insns.push(0xD100 | off);
        self.ldr_lit(1, 7);
        self.ldr_lit(2, 3);
        self.insns.push(0x600A);
        self.ldr_lit(1, 8);
        self.ldr_lit(2, 9);
        let wait_rdy = self.insns.len();
        self.insns.extend([0x680C, 0x4214]);
        let off = rel_off(wait_rdy, self.insns.len()) & 0xFF;
        self.insns.push(0xD100 | off);
        self.ldr_lit(1, 10);
        self.ldr_lit(2, 11);
        self.insns.extend([0x600A, 0xBE00]);
    }
}

// TRLC-LINKS: REQ-SIM-120
fn rel_off(target: usize, cur: usize) -> u16 {
    ((target as isize) - ((cur + 2) as isize)) as u16
}

// TRLC-LINKS: REQ-SIM-120
fn pack_stage_b_sram(
    code: (&[u16], &[u32; 12]),
    init_pairs: &[(u32, u32)],
    wire_frames: &[u16],
) -> Vec<u8> {
    let (insns, literals) = code;
    let mut sram = vec![0u8; 0x200 + wire_frames.len() * 2];
    for (i, hw) in insns.iter().enumerate() {
        sram[i * 2..i * 2 + 2].copy_from_slice(&hw.to_le_bytes());
    }
    for (i, w) in literals.iter().enumerate() {
        sram[0x80 + i * 4..0x84 + i * 4].copy_from_slice(&w.to_le_bytes());
    }
    for (i, (a, v)) in init_pairs.iter().enumerate() {
        sram[0x100 + i * 8..0x104 + i * 8].copy_from_slice(&a.to_le_bytes());
        sram[0x104 + i * 8..0x108 + i * 8].copy_from_slice(&v.to_le_bytes());
    }
    for (i, f) in wire_frames.iter().enumerate() {
        sram[0x200 + i * 2..0x202 + i * 2].copy_from_slice(&f.to_le_bytes());
    }
    sram
}

// TRLC-LINKS: REQ-SIM-120
fn build_stage_b_m4_image(wire_frames: &[u16]) -> (LoadImage, u32) {
    let (init_pairs, cs, rdy) = ssp0_init_table();
    let (code_base, marker_addr, frames_addr) = (0x1000_0000u32, 0x1000_01FCu32, 0x1000_0200u32);
    let lit_base = code_base + 0x80;
    let literals: [u32; 12] = [
        0x1000_0100,
        2_000,
        0x400F_6280 + 4 * cs.port as u32,
        1u32 << cs.bit,
        frames_addr,
        frames_addr + (wire_frames.len() as u32) * 2,
        0x4008_3000,
        0x400F_6200 + 4 * cs.port as u32,
        0x400F_6100 + 4 * rdy.port as u32,
        1u32 << rdy.bit,
        marker_addr,
        0xBEEF_0001,
    ];
    let mut emit = ThumbEmit {
        code_base,
        lit_base,
        insns: Vec::new(),
    };
    emit.emit_init_and_delay();
    emit.emit_ssp0_stream();
    emit.emit_wait_ready_and_halt();
    let sram = pack_stage_b_sram((&emit.insns, &literals), &init_pairs, wire_frames);
    let img = LoadImage {
        segments: vec![Segment {
            addr: code_base,
            data: sram,
        }],
        entry: code_base | 1,
        sp: Some(0x1000_8000),
    };
    (img, marker_addr)
}

// TRLC-LINKS: REQ-SIM-120
/// Stage (b) self-contained unit test: an own Cortex-M4 program on the real LPC4350 host MCU
/// streams our own SHARC SPI-slave boot image over `SSP0` and waits for `FLAG3` (`READY`).
#[test]
fn stomp_stage_b_host_boots_own_dsp_over_ssp0() {
    let wire_frames = ldr_to_wire_frames(&minimal_own_boot_stream());
    let (img, marker_addr) = build_stage_b_m4_image(&wire_frames);
    let boot = StompHostBoot::Resident {
        img,
        param_block: None,
        r0: None,
        mask_irqs: true,
    };
    let mut sb =
        StompBoard::new_full(StompMedia::default(), boot, StompOptions::default()).unwrap();
    let mut halted = false;
    for step in 1..=20 {
        sb.run_until(step * PS_PER_MS);
        if sb.host().unwrap().stopped().is_some() {
            halted = true;
            break;
        }
    }
    let marker = sb.host_mut().unwrap().mem.read32(marker_addr);
    let h = sb.host().unwrap();
    assert!(
        halted && h.faults.is_empty(),
        "halted={halted} pc={:#x} faults={:x?}",
        h.m4.pc(),
        h.faults
    );
    assert_eq!(marker, Some(0xBEEF_0001));
    assert!(sb.dsp().spi_frames >= wire_frames.len() as u64);
    assert_eq!(sb.dsp().sharc.read_dm32(0x9A000), Some(0xC0DE_2146));
}
