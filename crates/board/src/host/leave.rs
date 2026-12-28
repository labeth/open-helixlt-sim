// ENGMODEL-OWNER-UNIT: FU-BOARD
//! What the resident loader leaves in the cores, and how it reads the card. Nobody knows what
//! the unit's own loader does here (docs/open-questions.md, board), so all of it is an option of
//! [`LoaderModel`].

use super::restart::HOLD_M0;
use super::*;
use crate::hostmodel::LoaderModel;

/// M0APPMEMMAP (UM10503 Table 107).
const M0APPMEMMAP: u32 = 0x4004_3404;
/// Where the program of the M0 counts the interrupts it has taken, from its start.
pub(super) const M0_COUNT: u32 = 0xD4;

// TRLC-LINKS: REQ-SIM-030
/// A program for the M0 at `at`: a vector table for its 32 lines, a loop of WFI, and one handler
/// for all exceptions, which counts them. 512 bytes with the stack.
fn m0_program(at: u32) -> Vec<u8> {
    const CODE: [u16; 8] = [
        0xBF30, 0xE7FD, // 0xC0: wfi; b 0xC0
        0x4802, 0x6801, // 0xC4: ldr r0,=count; ldr r1,[r0]
        0x3101, 0x6001, // adds r1,#1; str r1,[r0]
        0x4770, 0xBF00, // bx lr; nop
    ];
    let mut words = vec![at + 0x200, at + 0xC1];
    words.resize(48, at + 0xC5);
    let mut b: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    b.extend(CODE.iter().flat_map(|h| h.to_le_bytes()));
    b.extend((at + M0_COUNT).to_le_bytes());
    b.resize(0x200, 0);
    b
}

impl<C: ArmCore> HostChip<C> {
    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-030
    /// The loader's write to a register of a core itself, which stays when the image starts.
    pub(super) fn leave_in_core(&mut self, m4: bool, (addr, v): (u32, u32)) {
        let ok = self.core_mut(m4).write_own(addr, v);
        let core = if m4 { "m4" } else { "m0" };
        let how = if ok { "" } else { ": no such register" };
        let now = self.chip.now();
        self.log.event(
            now,
            format!("loader leaves {core} {addr:#010x}={v:#x}{how}"),
        );
    }

    // TRLC-LINKS: REQ-SIM-004, REQ-SIM-030
    /// The M0 as the loader leaves it: in reset, or running its own program, with its registers.
    /// The image is loaded after this, and may overwrite the program.
    pub(super) fn leave_m0(&mut self, l: &LoaderModel) {
        let Some(at) = l.m0_runs else { return };
        let now = self.chip.now();
        if !self.mem.write_bytes(at, &m0_program(at)) {
            let t = format!("loader: no RAM for the m0 at {at:#010x}");
            self.log.event(now, t);
            return;
        }
        self.mem.dma_dirty = vec![(0, u32::MAX)];
        self.loader_write(now, (M0APPMEMMAP, at, 0));
        self.loader_write(now, (HOLD_M0.0, 0, 0));
        self.apply_resets();
        self.log
            .event(now, format!("loader leaves the m0 running at {at:#010x}"));
        for &r in &l.m0_regs {
            self.leave_in_core(false, r);
        }
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-030, REQ-SIM-118
    /// The loader reads sectors of the card, once. It meets the unreadable sectors, the injected
    /// faults of reads, a card that is stuck and one without power.
    pub(super) fn loader_reads(&mut self, lba: u64, buf: &mut [u8]) -> Result<(), String> {
        self.account_card(0);
        let now = self.chip.now();
        let r = self.loader_reads_now(lba, buf);
        let sectors = buf.len().div_ceil(crate::storage::SECTOR) as u64;
        if let Some(t) = self.emmc_faults.trace.as_mut() {
            t.loader(now, (lba, buf), r.is_ok());
        }
        self.account_card(sectors);
        r
    }

    // TRLC-LINKS: REQ-SIM-042
    /// The trace takes the account of the card's reads, `explained` of which have a line.
    pub fn account_card(&mut self, explained: u64) {
        let now = self.chip.now();
        if let (Some(t), Some(e)) = (self.emmc_faults.trace.as_mut(), self.emmc.as_mut()) {
            t.account(now, e, explained);
        }
    }

    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-030, REQ-SIM-118
    fn loader_reads_now(&mut self, lba: u64, buf: &mut [u8]) -> Result<(), String> {
        let now = self.chip.now();
        if self.emmc_faults.cut {
            return Err("the card has no power".into());
        }
        let e = self.emmc.as_mut().ok_or("no card")?;
        let wide = self.model.loader.as_ref().is_some_and(|l| l.wide_bus);
        if let Some(why) = e.failing_modes().fails((8, 1)).filter(|_| wide) {
            self.log.event(
                now,
                format!("card fault: data CRC error, {why}, read by the loader"),
            );
            return Err(format!("sector {lba:#x} cannot be read: bad CRC"));
        }
        let was_stuck = e.stuck_busy();
        let r = e.read_sectors(now, lba, buf);
        if e.stuck_busy() && !was_stuck {
            self.emmc_faults.dat0 = Some((now, true));
        }
        for (t, text) in e.take_struck() {
            self.log
                .event(t, format!("card fault: {text}, read by the loader"));
        }
        if r.is_ok() && self.emmc_faults.fail_reads {
            self.emmc_faults.failed_reads += 1;
            self.log.event(
                now,
                "card fault: fail-reads, data CRC error, read by the loader",
            );
            return Err(format!("sector {lba:#x} cannot be read: bad CRC"));
        }
        r
    }
}
