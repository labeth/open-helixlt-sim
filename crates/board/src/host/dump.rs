// ENGMODEL-OWNER-UNIT: FU-BOARD
//! The machine state as text, one fact per line, so that two starts of an image can be
//! compared with a line diff: the cores (registers, interrupts, MPU, SysTick, FPU), the
//! registers of the blocks that a start may find changed, the card, and hashes of the RAM.

use super::*;
use std::fmt::Write as _;

/// Register blocks in the dump: name, base, first and last offset (UM10503 Table 4 and the
/// chapters of the blocks). Data ports are left out.
const BLOCKS: [(&str, u32, u32, u32); 25] = [
    ("gpdma", 0x4000_2000, 0x000, 0x034),
    ("spifi", 0x4000_3000, 0x000, 0x00C),
    ("spifi-status", 0x4000_3000, 0x018, 0x01C),
    ("sdmmc", 0x4000_4000, 0x000, 0x098),
    ("emc", 0x4000_5000, 0x000, 0x05C),
    ("usb0", 0x4000_6000, 0x100, 0x1DC),
    ("usb1", 0x4000_7000, 0x100, 0x1DC),
    ("lcd", 0x4000_8000, 0x000, 0x02C),
    ("backup-registers", 0x4004_1000, 0x000, 0x0FC),
    ("creg", 0x4004_3000, 0x000, 0x130),
    ("eventrouter", 0x4004_4000, 0x000, 0x004),
    ("eventrouter-status", 0x4004_4000, 0xFE0, 0xFE4),
    ("cgu", 0x4005_0000, 0x014, 0x0CC),
    ("rgu", 0x4005_3000, 0x110, 0x154),
    ("wwdt", 0x4008_0000, 0x000, 0x004),
    ("wwdt-window", 0x4008_0000, 0x014, 0x018),
    ("ssp0", 0x4008_3000, 0x000, 0x004),
    ("timer0", 0x4008_4000, 0x000, 0x028),
    ("timer1", 0x4008_5000, 0x000, 0x028),
    ("scu", 0x4008_6000, 0x000, 0x7AC),
    ("scu-ends", 0x4008_6000, 0xC00, 0xE04),
    ("timer2", 0x400C_3000, 0x000, 0x028),
    ("timer3", 0x400C_4000, 0x000, 0x028),
    ("ssp1", 0x400C_5000, 0x000, 0x004),
    ("gpio-dir-out", 0x400F_4000, 0x2000, 0x209C),
];

impl<C: ArmCore> HostChip<C> {
    // TRLC-LINKS: REQ-SIM-042
    /// Record the machine state now ([`HostChip::dumps`]); `why` heads it.
    pub(super) fn dump(&mut self, why: &str) {
        let cycles = self.m4.cycles();
        if self.restart.dumped == Some(cycles) {
            return; // the same instruction, met again after a restored copy
        }
        self.restart.dumped = Some(cycles);
        let now = self.now_();
        let mut t = format!("machine state: {why}\ntime-ps {now}\n");
        for m4 in [true, false] {
            let name = core_name(m4);
            let _ = writeln!(t, "{name} state {:?}", self.state(m4));
            for l in self.core(m4).state_text().lines() {
                let _ = writeln!(t, "{name} {l}");
            }
        }
        self.dump_blocks(now, &mut t);
        self.dump_card(&mut t);
        self.dump_ram(&mut t);
        self.dumps.push((now, t));
        self.log
            .event(now, format!("machine state recorded: {why}"));
    }

    // TRLC-LINKS: REQ-SIM-042
    /// The registers that are not zero, read from a copy of the chip: no side effects here.
    fn dump_blocks(&self, now: Ps, t: &mut String) {
        let mut chip = self.chip.clone();
        let diag = chip.diag().clone();
        let before = diag.mark();
        let mut mem = lpc43xx::bus::FlatMem::new(0, 0);
        let mut ext = lpc43xx::chip::NoExt;
        let _ = writeln!(t, "wwdt wdtof {}", u8::from(chip.p.wwdt.wdtof()));
        let ccu = lpc43xx::clocks::branch::ALL.iter().map(|b| {
            let base = 0x4005_0000 + 0x1000 * u32::from(b.ccu);
            (b.name, base, u32::from(b.off), u32::from(b.off))
        });
        for (name, base, first, last) in BLOCKS.into_iter().chain(ccu) {
            for off in (first..=last).step_by(4) {
                let a = Access::m4(now);
                let v = chip.read(&a, (base + off, 4), (&mut ext, &mut mem));
                if v != 0 {
                    let _ = writeln!(t, "{name} {:#010x} {v:#010x}", base + off);
                }
            }
        }
        // the copy shares the diagnostics: the reads above leave no notes
        diag.rewind(&before);
    }

    // TRLC-LINKS: REQ-SIM-042
    fn dump_card(&self, t: &mut String) {
        let Some(e) = &self.emmc else { return };
        let (bus, hs) = (e.bus_width(), e.hs_timing());
        let part = e.active_partition();
        let _ = writeln!(
            t,
            "card state {:?} bus {bus:?} hs {hs} partition {part:?} stuck-busy {} blocks-written {}",
            e.state(),
            e.stuck_busy(),
            self.emmc_blocks_written
        );
    }

    // TRLC-LINKS: REQ-SIM-042
    /// A hash per KiB of on-chip RAM and per 64 KiB of SDRAM.
    fn dump_ram(&self, t: &mut String) {
        let m = &self.mem;
        for (base, ram, step) in [
            (SRAM1.0, &m.sram1, 1 << 10),
            (SRAM2.0, &m.sram2, 1 << 10),
            (AHB.0, &m.ahb, 1 << 10),
            (SDRAM.0, &m.sdram, 1 << 16),
        ] {
            for (k, c) in ram.chunks(step).enumerate() {
                let (a, h) = (base as usize + k * step, fnv1a(0, c));
                let _ = writeln!(t, "ram {a:#010x} {h:016x}");
            }
        }
    }
}
