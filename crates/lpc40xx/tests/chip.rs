// ENGMODEL-OWNER-UNIT: FU-LPC40XX
//! Whole-chip tests: boot ROM decisions, ISP sessions over the UART wire model, pads.

use lpc40xx::diag::Severity;
use lpc40xx::flash::{CRP3, SRAM_BASE};
use lpc40xx::isp::uu_encode;
use lpc40xx::{Config, CoreEvent, Drive, Lpc40xx, Mode, NoExt, Part, WireFrame};
use sim_core::{Ps, PS_PER_MS, PS_PER_US};

const GPIO: u32 = 0x2009_8000;
const IOCON: u32 = 0x4002_C000;

fn image(extra: &[u8]) -> Vec<u8> {
    // vector table with a valid checksum (UM10470 §37.3.1.1)
    let mut w = [0x1000_7FE0u32, 0x0000_0101, 0x103, 0x105, 0, 0, 0, 0];
    let s = w[..7].iter().fold(0u32, |a, b| a.wrapping_add(*b));
    w[7] = 0u32.wrapping_sub(s);
    let mut v: Vec<u8> = w.iter().flat_map(|x| x.to_le_bytes()).collect();
    v.resize(0x400, 0);
    v.extend_from_slice(extra);
    v
}

fn chip(part: Part) -> Lpc40xx {
    let mut c = Lpc40xx::new(part, Config::default());
    c.diag.echo = false;
    c
}

fn run(c: &mut Lpc40xx, until: Ps) {
    c.advance(&mut NoExt, until);
}

// TRLC-LINKS: REQ-SIM-014
#[test]
fn boot_valid_image_runs_user_code() {
    let mut c = chip(Part::Lpc1774);
    c.load_flash(&image(&[]));
    c.power_on(0, true);
    c.set_input(&mut NoExt, 0, (2, 10, Some(true)));
    c.set_reset_pin(1000, false);
    assert!(matches!(c.mode, Mode::RomBoot { .. }));
    run(&mut c, 1000 + 300 * PS_PER_US);
    assert_eq!(c.mode, Mode::Run);
    let ev = c.take_core_events();
    assert!(
        ev.contains(&CoreEvent::Reset {
            at: 1000 + 300 * PS_PER_US
        }),
        "{ev:?}"
    );
    assert_eq!(c.cclk_hz(), 12_000_000);
}

// TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
#[test]
fn boot_p2_10_low_or_blank_enters_isp() {
    let mut c = chip(Part::Lpc1774);
    c.load_flash(&image(&[]));
    c.power_on(0, true);
    c.set_input(&mut NoExt, 0, (2, 10, Some(false)));
    c.set_reset_pin(0, false);
    run(&mut c, PS_PER_MS);
    assert_eq!(c.mode, Mode::Isp);
    let mut b = chip(Part::Lpc4074);
    b.power_on(0, false);
    run(&mut b, PS_PER_MS);
    assert_eq!(b.mode, Mode::Isp, "blank flash");
}

// TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
#[test]
fn crp3_blocks_isp_entry_and_is_reported() {
    let mut img = image(&[]);
    img[0x2FC..0x300].copy_from_slice(&CRP3.to_le_bytes());
    let mut c = chip(Part::Lpc1774);
    c.load_flash(&img);
    c.set_input(&mut NoExt, 0, (2, 10, Some(false)));
    c.power_on(0, false);
    run(&mut c, PS_PER_MS);
    assert_eq!(c.mode, Mode::Run);
    assert!(c
        .diag
        .at_least(Severity::Danger)
        .any(|r| r.key == "crp.crp3"));
    assert!(c.diag.has("rom.crp3.isp_ignored"));
}

/// Host side of the ISP link: sends 8N1 frames at `baud`, decodes the chip's frames.
struct Host {
    t: Ps,
    baud: u64,
    rx: Vec<u8>,
}

impl Host {
    fn send(&mut self, c: &mut Lpc40xx, s: &[u8]) {
        for &b in s {
            let f = WireFrame::from_byte((self.t, self.baud), b, (8, None, 1));
            c.uart_rx(&mut NoExt, 0, f);
            self.t = f.end() + 1000;
        }
        self.pump(c, self.t);
    }
    fn pump(&mut self, c: &mut Lpc40xx, until: Ps) {
        run(c, until);
        for f in c.take_uart_tx(0) {
            let bit = f.bit_ps();
            assert!(
                (1e12 / bit - self.baud as f64).abs() / (self.baud as f64) < 0.02,
                "chip baud {}",
                1e12 / bit
            );
            self.rx.push(f.data(8));
        }
    }
    /// Wait until `pat` has been received, return everything received so far and clear.
    fn expect(&mut self, c: &mut Lpc40xx, pat: &str) -> String {
        for _ in 0..4000 {
            if String::from_utf8_lossy(&self.rx).contains(pat) {
                let s = String::from_utf8_lossy(&self.rx).into_owned();
                self.rx.clear();
                return s;
            }
            self.t += 100 * PS_PER_US;
            let t = self.t;
            self.pump(c, t);
        }
        panic!(
            "expected {pat:?}, got {:?}",
            String::from_utf8_lossy(&self.rx)
        );
    }
}

/// Part in ISP mode after the spec 06 handshake at 57 600 Bd with echo off.
fn isp_synced(part: Part) -> (Lpc40xx, Host) {
    let mut c = chip(part);
    c.set_input(&mut NoExt, 0, (2, 10, Some(false)));
    c.power_on(0, false);
    run(&mut c, PS_PER_MS);
    assert_eq!(c.mode, Mode::Isp);
    let mut h = Host {
        t: PS_PER_MS,
        baud: 57_600,
        rx: vec![],
    };
    h.send(&mut c, b"?");
    assert_eq!(h.expect(&mut c, "Synchronized\r\n"), "Synchronized\r\n");
    // Echo is per character and the CR completes the line, so the reply comes between the
    // echoed CR and the echoed LF (see docs/open-questions.md, lpc40xx ISP echo order).
    h.send(&mut c, b"Synchronized\r\n");
    assert_eq!(h.expect(&mut c, "OK\r\n"), "Synchronized\rOK\r\n");
    h.send(&mut c, b"12000\r\n");
    assert_eq!(h.expect(&mut c, "OK\r\n"), "\n12000\rOK\r\n");
    h.send(&mut c, b"A 0\r\n");
    assert_eq!(h.expect(&mut c, "0\r\n"), "\nA 0\r0\r\n");
    (c, h)
}

/// Send `block` UU-encoded with a checksum every 20 lines; every checksum is answered OK.
fn send_uu_block(h: &mut Host, c: &mut Lpc40xx, block: &[u8]) {
    let mut lines = 0;
    let mut sum = 0u32;
    for (i, ch) in block.chunks(45).enumerate() {
        h.send(c, format!("{}\r\n", uu_encode(ch)).as_bytes());
        sum += ch.iter().map(|&b| b as u32).sum::<u32>();
        lines += 1;
        if lines == 20 || (i + 1) * 45 >= block.len() {
            h.send(c, format!("{sum}\r\n").as_bytes());
            assert_eq!(h.expect(c, "\r\n"), "OK\r\n");
            lines = 0;
            sum = 0;
        }
    }
}

// TRLC-LINKS: REQ-SIM-014
#[test]
fn isp_session_programs_flash_like_spec06() {
    let (mut c, mut h) = isp_synced(Part::Lpc1774);
    for cmd in ["U 23130", "P 0 17", "E 0 17"] {
        h.send(&mut c, format!("{cmd}\r\n").as_bytes());
        assert_eq!(h.expect(&mut c, "\r\n"), "0\r\n", "{cmd}");
    }
    // one 1024-byte block per spec 06 §2.4 step 4
    let img = image(&[0xAB; 0x100]);
    let block = &img[..1024];
    h.send(&mut c, b"W 268435968 1024\r\n");
    assert_eq!(h.expect(&mut c, "\r\n"), "0\r\n");
    send_uu_block(&mut h, &mut c, block);
    h.send(&mut c, b"P 0 17\r\n");
    h.expect(&mut c, "0\r\n");
    h.send(&mut c, b"C 0 268435968 1024\r\n");
    let t0 = h.t;
    assert_eq!(h.expect(&mut c, "\r\n"), "0\r\n");
    assert!(
        h.t - t0 >= 4 * PS_PER_MS,
        "programming 1024 bytes takes 4 ms"
    );
    assert_eq!(&c.mem.flash[..1024], block);
    assert!(c.mem.valid_user_code());
    // part ID and a reset into the new image
    h.send(&mut c, b"J\r\n");
    assert_eq!(h.expect(&mut c, "654381362\r\n"), "0\r\n654381362\r\n");
    c.set_input(&mut NoExt, h.t, (2, 10, Some(true)));
    c.set_reset_pin(h.t, true);
    c.set_reset_pin(h.t + PS_PER_MS, false);
    run(&mut c, h.t + 2 * PS_PER_MS);
    assert_eq!(c.mode, Mode::Run);
}

// TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
#[test]
fn isp_locked_and_bad_commands() {
    let mut c = chip(Part::Lpc4074);
    c.power_on(0, false);
    run(&mut c, PS_PER_MS);
    let mut h = Host {
        t: PS_PER_MS,
        baud: 115_200,
        rx: vec![],
    };
    h.send(&mut c, b"?");
    h.expect(&mut c, "Synchronized\r\n");
    h.send(&mut c, b"Synchronized\r\n");
    h.expect(&mut c, "OK\r\n");
    h.send(&mut c, b"12000\r\n");
    h.expect(&mut c, "OK\r\n");
    h.send(&mut c, b"E 0 0\r\n");
    assert_eq!(
        h.expect(&mut c, "15\r\n").trim_start_matches('\n'),
        "E 0 0\r15\r\n"
    ); // CMD_LOCKED
    h.send(&mut c, b"X\r\n");
    assert_eq!(
        h.expect(&mut c, "1\r\n").trim_start_matches('\n'),
        "X\r1\r\n"
    );
    h.send(&mut c, b"U 1\r\n");
    assert_eq!(
        h.expect(&mut c, "16\r\n").trim_start_matches('\n'),
        "U 1\r16\r\n"
    );
    h.send(&mut c, b"J\r\n");
    let s = h.expect(&mut c, "1191252274\r\n");
    assert!(s.ends_with("J\r0\r\n1191252274\r\n"), "{s:?}");
    h.send(&mut c, b"R 0 8\r\n");
    let s = h.expect(&mut c, "2040\r\n"); // 8 bytes of 0xFF
    assert!(
        s.contains("0\r\n(________\r\n") || s.contains("0\r\n("),
        "{s:?}"
    );
}

// TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
#[test]
fn iap_from_user_code() {
    let mut c = chip(Part::Lpc1774);
    c.load_flash(&image(&[]));
    c.cfg.boot_rom = false;
    c.power_on(0, false);
    // IAP read part ID: command table at 0x1000_1000, result at 0x1000_1100
    c.write(&mut NoExt, (0, 0), (SRAM_BASE + 0x1000, 4, 54))
        .unwrap();
    let cyc = c.iap(0, SRAM_BASE + 0x1000, SRAM_BASE + 0x1100);
    assert!(cyc > 0);
    assert_eq!(
        c.read(&mut NoExt, (0, 0), (SRAM_BASE + 0x1104, 4))
            .unwrap()
            .0,
        0x2701_1132
    );
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn gpio_pads_inputs_and_pulls() {
    let mut c = chip(Part::Lpc1774);
    c.cfg.boot_rom = false;
    c.power_on(0, false);
    let x = &mut NoExt;
    // P3.0 output high (panel ready line)
    c.write(x, (0, 0), (GPIO + 0x60, 4, 1)).unwrap();
    c.write(x, (0, 0), (GPIO + 0x78, 4, 1)).unwrap();
    assert_eq!(c.drive(3, 0), Drive::High);
    let ev = c.take_pin_changes();
    assert!(ev
        .iter()
        .any(|e| e.port == 3 && e.pin == 0 && e.drive == Drive::High));
    // switch input P2.7 with reset pull-up reads 1; pressed (board drives low) reads 0
    assert_eq!(c.read(x, (0, 0), (GPIO + 0x54, 4)).unwrap().0 >> 7 & 1, 1);
    c.set_input(x, 10, (2, 7, Some(false)));
    assert_eq!(c.read(x, (10, 0), (GPIO + 0x54, 4)).unwrap().0 >> 7 & 1, 0);
    // encoder pin with pull-down (0x28): released reads 0
    c.write(x, (20, 0), (IOCON + (17 * 4), 4, 0x28)).unwrap();
    assert_eq!(c.read(x, (20, 0), (GPIO + 0x14, 4)).unwrap().0 >> 17 & 1, 0);
    // GPIO interrupt on P2.7 rising edge (release)
    c.write(x, (30, 0), (0x4002_80B0, 4, 1 << 7)).unwrap();
    c.set_input(x, 40, (2, 7, None));
    assert!(c.irq_lines() >> 38 & 1 != 0);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn p1_14_encoder_pin_differs_between_families() {
    // spec 06 §1.2: the maker's firmware writes 0x28 to P1.14 (how seen: not recorded). On LPC407x (type W) that is
    // analog mode and the digital input is not valid; on LPC177x (type D) it is a pull-down input.
    for (part, expect_high) in [(Part::Lpc1774, true), (Part::Lpc4074, false)] {
        let mut c = chip(part);
        c.cfg.boot_rom = false;
        c.power_on(0, false);
        let x = &mut NoExt;
        c.write(x, (0, 0), (IOCON + (32 + 14) * 4, 4, 0x28))
            .unwrap();
        c.set_input(x, 10, (1, 14, Some(true)));
        let v = c.read(x, (10, 0), (GPIO + 0x34, 4)).unwrap().0 >> 14 & 1;
        assert_eq!(v == 1, expect_high, "{part:?}");
    }
}

// TRLC-LINKS: REQ-SIM-017
#[test]
fn uart0_spec06_link_and_routing() {
    let mut c = chip(Part::Lpc1774);
    c.cfg.boot_rom = false;
    c.power_on(0, false);
    let x = &mut NoExt;
    let u = 0x4000_C000;
    // without IOCON routing the frame is dropped and reported
    c.write(x, (0, 0), (u + 0x0C, 4, 0x83)).unwrap();
    c.write(x, (0, 0), (u, 4, 24)).unwrap();
    c.write(x, (0, 0), (u + 0x0C, 4, 0x03)).unwrap();
    c.write(x, (0, 0), (u + 0x08, 4, 0x07)).unwrap();
    // PCLK = CCLK / 4 = 3 MHz at reset: 3e6/16/24 = 7812.5 Bd
    c.write(x, (0, 0), (u, 4, b'R' as u32)).unwrap();
    run(&mut c, 2 * PS_PER_MS);
    assert!(c.take_uart_tx(0).is_empty());
    assert!(c.diag.has("uart0.tx.pins"));
    c.write(x, (2 * PS_PER_MS, 0), (IOCON + 8, 4, 0x31))
        .unwrap();
    c.write(x, (2 * PS_PER_MS, 0), (IOCON + 12, 4, 0x31))
        .unwrap();
    c.write(x, (2 * PS_PER_MS, 0), (u, 4, b'E' as u32)).unwrap();
    run(&mut c, 5 * PS_PER_MS);
    let f = c.take_uart_tx(0);
    assert_eq!(f.len(), 1);
    assert_eq!(f[0].data(8), b'E');
    assert!((1e12 / f[0].bit_ps() - 7812.5).abs() < 0.01);
}

fn no_rom(part: Part) -> Lpc40xx {
    let mut c = chip(part);
    c.cfg.boot_rom = false;
    c.power_on(0, false);
    c
}

// TRLC-LINKS: REQ-SIM-009
#[test]
fn unmodelled_block_reports_pc() {
    let mut c = no_rom(Part::Lpc1774);
    assert_eq!(
        c.read(&mut NoExt, (0, 0x1234), (0x4000_0000, 4)),
        Ok((0, 0))
    );
    assert!(c
        .diag
        .reports
        .iter()
        .any(|r| r.key == "block.WDT" && r.msg.contains("0x00001234")));
}

// TRLC-LINKS: REQ-SIM-009
#[test]
fn unmapped_address_and_unpowered_block() {
    let mut c = no_rom(Part::Lpc1774);
    let x = &mut NoExt;
    assert!(c.read(x, (0, 0), (0x0003_0000, 4)).is_err());
    // peripheral off in PCONP (UART2 resets off)
    assert_eq!(c.read(x, (0, 0), (0x4009_8014, 4)), Ok((0, 0)));
    assert!(c.diag.has("pconp.UART2"));
}

fn booted(part: Part) -> Lpc40xx {
    let mut c = chip(part);
    c.cfg.boot_rom = false;
    c.power_on(0, false);
    c
}

const SYSCON: u32 = 0x400F_C000;

// TRLC-LINKS: REQ-SIM-012
#[test]
fn pll_switch_changes_cpu_and_peripheral_clocks_after_lock() {
    let mut c = booted(Part::Lpc1774);
    let x = &mut NoExt;
    // spec 06 §1.1
    for (off, v) in [
        (0x1A0, 5),
        (0x10C, 0),
        (0x84, 7),
        (0x80, 1),
        (0x8C, 0xAA),
        (0x8C, 0x55),
        (0x104, 1),
        (0x1A8, 1),
    ] {
        c.write(x, (0, 0), (SYSCON + off, 4, v)).unwrap();
    }
    assert_eq!(c.cclk_hz(), 12_000_000);
    assert_eq!(c.pclk_hz(), 12_000_000);
    // poll PLOCK
    let mut t = 0;
    while c.read(x, (t, 0), (SYSCON + 0x88, 4)).unwrap().0 & 0x400 == 0 {
        t += PS_PER_US;
    }
    assert_eq!(t, 100 * PS_PER_US, "default lock time");
    c.write(x, (t, 0), (SYSCON + 0x104, 4, 0x101)).unwrap();
    assert_eq!(c.cclk_hz(), 96_000_000);
    assert_eq!(c.pclk_hz(), 96_000_000);
    // UART0 at DLL 24 now runs at 250 000 Bd
    c.write(x, (t, 0), (IOCON + 8, 4, 0x31)).unwrap();
    let u = 0x4000_C000;
    for (off, v) in [
        (0x0C, 0x83),
        (0, 24),
        (4, 0),
        (0x0C, 3),
        (0x28, 0x10),
        (0x08, 7),
        (0, 0x52),
    ] {
        c.write(x, (t, 0), (u + off, 4, v)).unwrap();
    }
    run(&mut c, t + PS_PER_MS);
    let f = c.take_uart_tx(0);
    assert_eq!(f[0].start, t);
    assert!((f[0].bit_ps() - 4_000_000.0).abs() < 1e-6);
}

// TRLC-LINKS: REQ-SIM-041
#[test]
fn register_trace_records_accesses() {
    let mut c = booted(Part::Lpc4074);
    c.cfg.trace = true;
    let x = &mut NoExt;
    c.write(x, (5, 0x1000), (SYSCON + 0xC4, 4, 0x0408_829E))
        .unwrap();
    c.read(x, (6, 0x1004), (0x4000_C014, 4)).unwrap();
    assert_eq!(c.trace.len(), 2);
    assert_eq!(
        (c.trace[0].block, c.trace[0].write, c.trace[0].pc),
        ("SYSCON", true, 0x1000)
    );
    assert_eq!(
        (c.trace[1].block, c.trace[1].value, c.trace[1].at),
        ("UART0", 0x60, 6)
    );
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-017
#[test]
fn timer_match_pin_and_pwm_pin_drives() {
    let mut c = booted(Part::Lpc1774);
    let x = &mut NoExt;
    // T0_MAT0 on P3.25 (FUNC 3), toggle on MR0 every 10 PCLKs (PCLK 3 MHz at reset)
    c.write(x, (0, 0), (IOCON + (3 * 32 + 25) * 4, 4, 0x33))
        .unwrap();
    let t0 = 0x4000_4000;
    c.write(x, (0, 0), (t0 + 0x18, 4, 9)).unwrap();
    c.write(x, (0, 0), (t0 + 0x14, 4, 2)).unwrap();
    c.write(x, (0, 0), (t0 + 0x3C, 4, 3 << 4)).unwrap();
    c.write(x, (0, 0), (t0 + 0x04, 4, 1)).unwrap();
    c.take_pin_changes();
    run(&mut c, 10 * 1_000_000 / 3 + 10);
    let ev = c.take_pin_changes();
    assert!(
        ev.iter()
            .any(|e| (e.port, e.pin, e.drive) == (3, 25, Drive::High)),
        "{ev:?}"
    );
    // only this pad has been driven; a board drive on it at the same time is a fight
    let driven = |c: &Lpc40xx| {
        let pins = c.driven_pins().into_iter();
        pins.map(|p| (p.pin, p.by, p.fight.is_some()))
            .collect::<Vec<_>>()
    };
    let mat = |fight| vec![("P3.25".to_string(), "T0_MAT0".to_string(), fight)];
    assert_eq!(driven(&c), mat(false));
    c.set_input(x, 0, (3, 25, Some(true)));
    assert_eq!(driven(&c), mat(true));
    c.set_input(x, 0, (3, 25, None));
    // PWM1[1] on P3.24 with reset on MR0: a waveform drive
    c.write(x, (0, 0), (SYSCON + 0xC4, 4, 0x0408_829E | 1 << 6))
        .unwrap();
    c.write(x, (0, 0), (IOCON + (3 * 32 + 24) * 4, 4, 0x32))
        .unwrap();
    let p = 0x4001_8000;
    for (off, v) in [
        (0x18, 100),
        (0x1C, 25),
        (0x14, 2),
        (0x4C, 1 << 9),
        (0x50, 3),
        (0x04, 9),
    ] {
        c.write(x, (4_000_000, 0), (p + off, 4, v)).unwrap();
    }
    run(&mut c, 200_000_000);
    match c.drive(3, 24) {
        Drive::Pwm {
            period_ps, high_ps, ..
        } => assert_eq!(high_ps * 4, period_ps),
        d => panic!("{d:?}"),
    }
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn eint0_on_p2_10_falling_edge() {
    let mut c = booted(Part::Lpc1774);
    let x = &mut NoExt;
    c.write(x, (0, 0), (IOCON + (2 * 32 + 10) * 4, 4, 0x31))
        .unwrap(); // EINT0
    c.write(x, (0, 0), (SYSCON + 0x148, 4, 1)).unwrap(); // edge
    c.write(x, (0, 0), (SYSCON + 0x140, 4, 1)).unwrap();
    assert_eq!(c.irq_lines() >> 18 & 1, 0);
    c.set_input(x, 10, (2, 10, Some(false)));
    assert_eq!(c.irq_lines() >> 18 & 1, 1);
    c.write(x, (20, 0), (SYSCON + 0x140, 4, 1)).unwrap();
    assert_eq!(c.irq_lines() >> 18 & 1, 0);
}

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-013
#[test]
fn uart_frames_handed_over_early_arrive_on_time() {
    let mut c = booted(Part::Lpc1774);
    let x = &mut NoExt;
    c.write(x, (0, 0), (IOCON + 12, 4, 0x31)).unwrap(); // P0.3 U0_RXD
    let u = 0x4000_C000;
    for (off, v) in [(0x0C, 0x83), (0, 1), (4, 0), (0x0C, 3), (0x08, 7)] {
        c.write(x, (0, 0), (u + off, 4, v)).unwrap();
    }
    // PCLK 3 MHz, DL 1: 187 500 Bd
    let mut s = 1000;
    for b in 0..20u8 {
        let f = WireFrame::from_byte((s, 187_500), b, (8, None, 1));
        s = f.end();
        c.uart_rx(x, 0, f);
    }
    let frame = 10 * 1_000_000_000_000u64 / 187_500;
    run(&mut c, 1000 + 2 * frame + frame / 2);
    assert_eq!(c.uart[0].rx_fifo_len(), 2);
}

// TRLC-LINKS: REQ-SIM-007
#[test]
fn pure_reads_for_poll_fast_forward() {
    let mut c = booted(Part::Lpc1774);
    let want = [
        (0x100, true),
        (GPIO + 0x54, true),
        (0x4000_C014, true),  // UART0 LSR, no errors
        (0x4001_C004, true),  // I2C0 STAT
        (0x4000_C000, false), // RBR pops the FIFO
    ];
    for (addr, pure) in want {
        assert_eq!(c.read_is_pure(addr, 4), pure, "{addr:#x}");
    }
    c.write(&mut NoExt, (0, 0), (0x4000_4004, 4, 1)).unwrap(); // Timer0 running
    assert!(!c.read_is_pure(0x4000_4008, 4));
    assert!(!c.read_is_pure(0x4000_0000, 4)); // unmodelled WDT
}
