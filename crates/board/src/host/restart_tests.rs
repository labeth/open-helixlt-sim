// ENGMODEL-OWNER-UNIT: FU-BOARD
//! Resets, loader, clocks, lockup and injected faults, with small Thumb programs on the real
//! core models.

use super::restart::{CoreFault, ScriptedReset};
use super::trace::CardTrace;
use super::*;
use crate::core::Armv7mCore;
use crate::cosim::{Board, ChipId};
use crate::hostmodel::{
    peripheral_range, BadAccess, LoaderModel, Loses, Overwrite, ResetModel, Usb0Faults,
};
use crate::image::Segment;
use crate::package::Record;
use lpc43xx::clocks::ExtClocks;
use sim_core::PS_PER_MS;

const WWDT: u32 = 0x4008_0000;
const TIMER0_TC: u32 = 0x4008_4008;
const CLK_TIMER0: u32 = 0x4005_1000 + lpc43xx::clocks::branch::M4_TIMER0.off as u32;
/// Starts counted by the program, and MOD as each start found it.
const COUNT: u32 = 0x1000_8000;
const MODS: u32 = 0x1000_8100;
/// Set by code that must not run.
const NEVER: u32 = 0x1000_8200;
/// Set by the HardFault handler.
const FAULTED: u32 = 0x1000_8204;

/// A Thumb program: halfwords with literal loads patched at the end.
#[derive(Default)]
struct Asm {
    code: Vec<u16>,
    pool_words: Vec<(usize, u16, u32)>,
}

impl Asm {
    // TRLC-LINKS: REQ-SIM-016
    fn raw(mut self, h: &[u16]) -> Self {
        self.code.extend_from_slice(h);
        self
    }
    // TRLC-LINKS: REQ-SIM-016
    fn lit(mut self, r: u16, v: u32) -> Self {
        self.pool_words.push((self.code.len(), r, v));
        self.code.push(0);
        self
    }
    /// `[addr] = v` (r0, r1).
    // TRLC-LINKS: REQ-SIM-016
    fn store(self, addr: u32, v: u32) -> Self {
        self.lit(0, addr).lit(1, v).raw(&[0x6001])
    }
    /// Read `addr` (r0, r1).
    // TRLC-LINKS: REQ-SIM-007
    fn load(self, addr: u32) -> Self {
        self.lit(0, addr).raw(&[0x6801])
    }
    /// Record MOD of this start and count it; the program hangs once `n` starts happened
    /// before this one.
    // TRLC-LINKS: REQ-SIM-016
    fn start(self, n: u16) -> Self {
        self.lit(2, COUNT)
            .raw(&[0x6813]) // ldr r3,[r2]
            .load(WWDT)
            .lit(0, MODS)
            .raw(&[0xF840, 0x1023]) // str r1,[r0,r3,lsl #2]
            .raw(&[0x1C59, 0x6011]) // adds r1,r3,#1; str r1,[r2]
            .raw(&[0x2B00 | n, 0xDB00, 0xE7FE]) // cmp r3,#n; blt .+4; b .
    }
    /// Three cycles of the watchdog's clock (UM10503 §37.6).
    // TRLC-LINKS: REQ-SIM-007
    fn wait_for_watchdog(self) -> Self {
        self.raw(&[0xBF00; 80])
    }
    /// A watchdog of about 1 ms, reset mode (UM10503 §37.7.1, §37.7.3).
    // TRLC-LINKS: REQ-SIM-016
    fn watchdog(self) -> Self {
        self.store(WWDT + 4, 3000)
            .store(WWDT, 3)
            .wait_for_watchdog()
            .store(WWDT + 8, 0xAA)
            .store(WWDT + 8, 0x55)
    }
    // TRLC-LINKS: REQ-SIM-016
    fn hang(self) -> Self {
        self.raw(&[0xE7FE])
    }
    /// The program at `base`, with a vector table: stack, reset, HardFault (records and
    /// hangs).
    // TRLC-LINKS: REQ-SIM-016
    fn image(self, base: u32) -> LoadImage {
        let handler = Asm::default().store(FAULTED, 1).hang().bytes();
        let entry = base + 0x40 + handler.len() as u32;
        let mut v = vec![0u8; 0x40];
        v[0..4].copy_from_slice(&(base + 0x7000).to_le_bytes());
        v[4..8].copy_from_slice(&(entry | 1).to_le_bytes());
        v[12..16].copy_from_slice(&(base + 0x41).to_le_bytes());
        v.extend(handler);
        // VTOR first
        v.extend(self.bytes());
        LoadImage {
            segments: vec![Segment {
                addr: base,
                data: v,
            }],
            entry: entry | 1,
            sp: None,
        }
    }
    // TRLC-LINKS: REQ-SIM-117
    fn bytes(mut self) -> Vec<u8> {
        if self.code.len() % 2 == 1 {
            self.code.push(0xBF00);
        }
        let pool = self.code.len();
        for (k, &(at, r, _)) in self.pool_words.iter().enumerate() {
            // PC-relative to the word after the next (the code starts word aligned)
            let off = pool / 2 + k - (at + 2) / 2;
            self.code[at] = 0x4800 | r << 8 | off as u16;
        }
        let mut b: Vec<u8> = self.code.iter().flat_map(|h| h.to_le_bytes()).collect();
        b.extend(self.pool_words.iter().flat_map(|l| l.2.to_le_bytes()));
        b
    }
}

/// A program with its vector table in use.
// TRLC-LINKS: REQ-SIM-016
fn program() -> Asm {
    Asm::default().store(0xE000_ED08, 0x1000_0000)
}

type Host = HostChip<Armv7mCore>;

// TRLC-LINKS: REQ-SIM-016
fn bare() -> Host {
    HostChip::new(
        Lpc4350::new(ExtClocks::default()),
        (
            Armv7mCore::new(crate::assemble::m4_config()),
            Armv7mCore::new(crate::assemble::m0_config()),
        ),
        1 << 20,
    )
}

/// Restarts with the `rules` and what a reset `loses`.
// TRLC-LINKS: REQ-SIM-016
fn restarting(rules: &str, loses: &str) -> HostModel {
    HostModel {
        reset: Some(ResetModel::parse(16, loses, rules).unwrap()),
        ..Default::default()
    }
}

struct Rig {
    b: Board,
    id: ChipId,
}

impl Rig {
    // TRLC-LINKS: REQ-SIM-016
    fn of(h: Host) -> Self {
        let mut b = Board::new();
        let id = b.add(Box::new(h));
        Rig { b, id }
    }
    /// `prog` as the given image, started by the loader model `m`.
    // TRLC-LINKS: REQ-SIM-016
    fn new(prog: Asm, m: HostModel) -> Self {
        let mut h = bare();
        h.set_model(m, Some(prog.image(0x1000_0000)));
        h.start_by_loader();
        Self::of(h)
    }
    // TRLC-LINKS: REQ-SIM-016
    fn run(&mut self, ms: u64) -> &mut Self {
        let t = self.b.now() + ms * PS_PER_MS;
        self.b.run_until(t);
        self
    }
    // TRLC-LINKS: REQ-SIM-016
    fn h(&mut self) -> &mut Host {
        self.b.get_mut(self.id).unwrap()
    }
    // TRLC-LINKS: REQ-SIM-016
    fn word(&mut self, a: u32) -> u32 {
        self.h().mem.read32(a).unwrap()
    }
    // TRLC-LINKS: REQ-SIM-016
    fn events(&mut self) -> Vec<String> {
        let e = self.h().log.events.iter();
        e.map(|e| e.1.clone()).collect()
    }
    // TRLC-LINKS: REQ-SIM-016
    fn has(&mut self, text: &str) -> usize {
        self.events().iter().filter(|e| e.contains(text)).count()
    }
    // TRLC-LINKS: REQ-SIM-018
    fn card<R>(&mut self, f: impl FnOnce(&mut dyn SdCard) -> R) -> R {
        let id = self.id;
        self.b.with_chip(id, |c, io| {
            let h = c.as_any_mut().downcast_mut::<Host>().unwrap();
            h.with_sd_card(io, f).unwrap()
        })
    }
}

// ---- resets

// TRLC-LINKS: REQ-SIM-016, REQ-SIM-038
/// A watchdog time-out starts the program again in the same run: SRAM is kept (the count goes
/// on), the time-out flag is set for the second start and not for the first.
#[test]
fn watchdog_timeout_starts_the_unit_again() {
    let mut r = Rig::new(program().start(2).watchdog().hang(), restarting("", ""));
    r.run(20);
    assert_eq!(r.word(COUNT), 3, "{:?}", r.events());
    let m: Vec<u32> = (0..3).map(|k| r.word(MODS + 4 * k) & 4).collect();
    assert_eq!(m, [0, 4, 4]);
    assert_eq!(r.has("watchdog time-out wdtof=1"), 2);
    assert_eq!(r.has("start "), 3);
    assert!(r.h().stopped().is_none());
}

// TRLC-LINKS: REQ-SIM-016
/// A wrong feed resets at once: nothing after the instruction runs, even with interrupts off.
/// The options for the flag decide what the next start sees.
#[test]
fn wrong_feed_resets_before_the_next_instruction() {
    for (loses, flag) in [("", 4), ("watchdog-flag", 0)] {
        let p = program()
            .raw(&[0xB672]) // cpsid i
            .start(1)
            .watchdog()
            .store(WWDT + 8, 0xAA)
            .store(WWDT + 8, 0)
            .store(NEVER, 1)
            .hang();
        let mut r = Rig::new(p, restarting("", loses));
        r.run(20);
        assert_eq!(r.word(COUNT), 2, "{:?}", r.events());
        assert_eq!((r.word(MODS) & 4, r.word(MODS + 4) & 4), (0, flag));
        assert_eq!(r.word(NEVER), 0);
        assert_eq!(r.has("watchdog feed error"), 1);
    }
}

// TRLC-LINKS: REQ-SIM-016, REQ-SIM-038
/// CORE_RST and SYSRESETREQ start the unit again without the flag; without the option they
/// still stop the run.
#[test]
fn software_resets_start_the_unit_again() {
    for (addr, v, name) in [
        (0x4005_3100, 1, "CORE_RST by software"),
        (0xE000_ED0C, 0x05FA_0004, "SYSRESETREQ of the m4"),
    ] {
        let p = || program().start(1).store(addr, v).store(NEVER, 1).hang();
        let mut r = Rig::new(p(), restarting("", ""));
        r.run(20);
        assert_eq!(r.word(COUNT), 2, "{name}: {:?}", r.events());
        assert_eq!((r.word(MODS + 4) & 4, r.word(NEVER)), (0, 0), "{name}");
        assert_eq!(r.has(name), 1);
        let mut r = Rig::new(p(), HostModel::default());
        r.run(20);
        assert_eq!(r.word(COUNT), 1);
        assert_eq!(r.h().stopped(), Some(("m4", CoreStop::ResetRequested)));
    }
}

// TRLC-LINKS: REQ-SIM-016
/// SYSRESETREQ is PERIPH_RST, which leaves the watchdog and CREG alone (Table 166): the
/// watchdog runs out in the next start, and with `sysreset=memmap` that start does not go
/// through the loader.
#[test]
fn sysresetreq_leaves_watchdog_and_memmap() {
    let p = || {
        program()
            .start(2)
            .store(0x4004_3100, 0x1000_0000) // M4MEMMAP
            .watchdog()
            .store(0xE000_ED0C, 0x05FA_0004)
            .hang()
    };
    let mut r = Rig::new(p(), restarting("sysreset=memmap", ""));
    r.run(1); // the loader
    r.run(20);
    assert!(r.has("M4MEMMAP 0x10000000 pc=") >= 1, "{:?}", r.events());
    assert!(r.has("watchdog time-out") >= 1, "{:?}", r.events());
    let mut r = Rig::new(p(), restarting("", ""));
    r.run(20);
    assert_eq!(r.has("M4MEMMAP"), 0);
}

// TRLC-LINKS: REQ-SIM-016
/// The run stops at the reset after `max`.
#[test]
fn endless_resets_end_the_run() {
    let p = program().start(200).store(0x4005_3100, 1).hang();
    let mut m = restarting("", "");
    m.reset.as_mut().unwrap().max = 5;
    let mut r = Rig::new(p, m);
    r.run(50);
    assert_eq!(r.word(COUNT), 6);
    assert_eq!(r.h().stopped(), Some(("m4", CoreStop::ResetRequested)));
}

// TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
/// Resets, loader steps and starts come at the same times however the run is cut into steps,
/// and after going back to a copy taken while the loader runs.
#[test]
fn restarts_do_not_depend_on_the_steps() {
    let new = || Rig::new(program().start(3).watchdog().hang(), restarting("", ""));
    let mut a = new();
    a.run(12);
    let mut b = new();
    for _ in 0..1200 {
        let t = b.b.now() + 10 * PS_PER_US;
        b.b.run_until(t);
    }
    let mut c = new();
    c.b.run_until(PS_PER_MS / 2);
    let s = c.b.snapshot().unwrap();
    c.run(5);
    assert!(c.b.restore(&s));
    c.b.run_until(12 * PS_PER_MS);
    let ev = |r: &mut Rig| (r.h().log.events.clone(), r.h().m4.cpu.cycles());
    let want = ev(&mut a);
    assert_eq!(want.0.len(), 7, "{:?}", want.0);
    assert_eq!(ev(&mut b), want);
    assert_eq!(ev(&mut c), want);
}

// TRLC-LINKS: REQ-SIM-016, REQ-SIM-023
/// Scripted resets: each kind fires, the flag is set only by the watchdog, and without the
/// option they are refused.
#[test]
fn scripted_resets() {
    let mut r = Rig::new(program().start(9).hang(), restarting("", ""));
    r.run(5);
    for (k, (kind, flag)) in [
        (ScriptedReset::Watchdog, 4),
        (ScriptedReset::Pin, 0),
        (ScriptedReset::Core, 0),
        (ScriptedReset::SysReset, 0),
    ]
    .into_iter()
    .enumerate()
    {
        r.h().scripted_reset(kind).unwrap();
        r.run(5);
        assert_eq!(r.word(COUNT), k as u32 + 2, "{kind:?} {:?}", r.events());
        assert_eq!(r.word(MODS + 4 * (k as u32 + 1)) & 4, flag, "{kind:?}");
    }
    let mut r = Rig::new(program().hang(), HostModel::default());
    assert!(r.h().scripted_reset(ScriptedReset::Pin).is_err());
}

// ---- memory

// TRLC-LINKS: REQ-SIM-030
/// Random RAM by seed at power-on; a power cycle gives other contents, a reset none, unless
/// asked for; ranges overwritten at every start.
#[test]
fn ram_contents_over_starts() {
    let model = |rules: &str, loses: &str| HostModel {
        ram_seed: Some(5),
        overwrites: vec![Overwrite::parse("0x20000100+8=hex:a5").unwrap()],
        ..restarting(rules, loses)
    };
    const FREE: u32 = 0x1000_C000;
    let mut r = Rig::new(program().hang(), model("", ""));
    r.run(5);
    let first = r.word(FREE);
    assert_ne!(first, 0);
    assert_ne!(r.word(SDRAM.0), 0);
    assert_eq!(r.word(0x2000_0104), 0xA5A5_A5A5);
    let mut again = Rig::new(program().hang(), model("", ""));
    assert_eq!(again.run(1).word(FREE), first, "the seed decides");
    r.h().mem.write_bytes(0x2000_0100, &[0; 8]);
    r.h().scripted_reset(ScriptedReset::Watchdog).unwrap();
    r.run(5);
    assert_eq!(r.word(FREE), first, "kept over a reset");
    assert_eq!(r.word(0x2000_0104), 0xA5A5_A5A5, "overwritten again");
    r.h().power_cycle(3 * PS_PER_MS, true);
    r.run(9);
    assert_eq!(r.word(FREE), first, "a short cut");
    r.h().power_cycle(3 * PS_PER_MS, false);
    r.run(9);
    assert_ne!(r.word(FREE), first);
    let mut r = Rig::new(program().hang(), model("sdram=kept", "local-sram"));
    r.run(5);
    let sdram = r.word(SDRAM.0);
    r.h().scripted_reset(ScriptedReset::Core).unwrap();
    r.run(5);
    assert_ne!(r.word(FREE), first, "lost over a reset, by option");
    assert_eq!(r.word(SDRAM.0), sdram);
}

// TRLC-LINKS: REQ-SIM-016
/// A 64 KiB SDRAM that wraps: the same word at every multiple, code written through an alias
/// is the code that runs, and an access over the end continues at the start.
#[test]
fn small_sdram_wraps() {
    let mut h = bare();
    h.mem = HostMem::new(1 << 16);
    h.mem.sdram_wraps = true;
    let top = SDRAM.0 + (1 << 16);
    // run `movs r0,#1; b .` in SDRAM, then replace it through the alias and run it again
    let call = SDRAM.0 + 0x101;
    let p = program()
        .store(call - 1, 0x4770_2001) // movs r0,#1; bx lr
        .lit(4, call)
        .raw(&[0x47A0]) // blx r4
        .lit(1, COUNT)
        .raw(&[0x6008])
        .store(top + 0x100, 0x4770_2002)
        .raw(&[0x47A0])
        .lit(1, COUNT + 4)
        .raw(&[0x6008])
        .hang();
    h.set_model(HostModel::default(), Some(p.image(0x1000_0000)));
    h.start_by_loader();
    let mut r = Rig::of(h);
    r.run(5);
    assert_eq!((r.word(COUNT), r.word(COUNT + 4)), (1, 2));
    assert_eq!(r.word(SDRAM_END - (1 << 16) + 0x100), 0x4770_2002);
    let m = &mut r.h().mem;
    assert!(m.write_bytes(top - 2, &[1, 2, 3, 4]));
    assert_eq!(m.read32(top - 2), Some(0x0403_0201));
    assert_eq!(m.read32(SDRAM.0).unwrap() & 0xFFFF, 0x0403);
    m.sdram_wraps = false;
    assert_eq!(m.read32(top), None, "else nothing is there");
}

// ---- faults the watchdog must get out of

// TRLC-LINKS: REQ-SIM-007, REQ-SIM-012, REQ-SIM-038
/// A block without a clock: carried out by default, a bus fault or an endless wait by option.
/// The watchdog ends each of them, and a lockup and an injected hang too.
#[test]
fn the_watchdog_ends_every_hang() {
    let unclocked = || {
        program()
            .start(1)
            .watchdog()
            .store(CLK_TIMER0, 0)
            .load(TIMER0_TC)
            .store(NEVER, 1)
            .hang()
    };
    for (u, fault, on) in [
        (Unclocked::Ignore, 0, 1),
        (Unclocked::Fault, 1, 0),
        (Unclocked::Stall, 0, 0),
    ] {
        let m = HostModel {
            unclocked: u,
            ..restarting("", "")
        };
        let mut r = Rig::new(unclocked(), m);
        r.run(20);
        assert_eq!((r.word(FAULTED), r.word(NEVER)), (fault, on), "{u:?}");
        assert_eq!(r.word(COUNT), 2, "{u:?} {:?}", r.events());
        let logged = usize::from(u != Unclocked::Ignore);
        assert_eq!(r.has("unclocked access: m4 pc=0x100"), logged);
    }
    // a second fault inside the HardFault handler: udf with the vectors at an empty place
    let lock = program()
        .start(1)
        .watchdog()
        .store(0xE000_ED08, 0x1000_4000)
        .raw(&[0xDE00]);
    let m = HostModel {
        lockup_goes_on: true,
        ..restarting("", "")
    };
    let mut r = Rig::new(lock, m.clone());
    r.run(20);
    assert_eq!((r.has("lockup: m4"), r.word(COUNT)), (1, 2));
    for f in [CoreFault::Hang, CoreFault::Lockup, CoreFault::HardFault] {
        let slow = program()
            .start(1)
            .store(WWDT + 4, 15_000) // 5 ms
            .store(WWDT, 3)
            .wait_for_watchdog()
            .store(WWDT + 8, 0xAA)
            .store(WWDT + 8, 0x55)
            .hang();
        let mut r = Rig::new(slow, m.clone());
        r.run(3);
        r.h().inject_core_fault(true, f).unwrap();
        r.run(1);
        assert_eq!(r.word(FAULTED), u32::from(f == CoreFault::HardFault));
        r.run(20);
        assert_eq!(r.word(COUNT), 2, "{f:?} {:?}", r.events());
        assert_eq!(r.has(&format!("injected: {f:?} of the m4")), 1);
    }
}

/// Registers of USB0.
const USBCMD: u32 = 0x4000_6140;
const ENDPTPRIME: u32 = 0x4000_61B0;
/// All of them, for `--bad-access`.
const USB0: &str = "0x40006000+0x1000";

/// Restarts, and accesses that go wrong.
// TRLC-LINKS: REQ-SIM-007
fn bad(what: &[&str]) -> HostModel {
    HostModel {
        bad_accesses: what.iter().map(|w| BadAccess::parse(w).unwrap()).collect(),
        ..restarting("", "")
    }
}

// TRLC-LINKS: REQ-SIM-007, REQ-SIM-030, REQ-SIM-038, REQ-SIM-118
/// A USB0 that does not answer: a read and a write hang the core, the clock's status still says
/// that it runs, the watchdog goes on, and the fault is there after the reset too, unless it
/// ends with it.
#[test]
fn an_access_to_a_dead_block_never_ends() {
    const STAT: u32 = 0x1000_8208;
    let clock = 0x4005_1004 + lpc43xx::clocks::branch::M4_USB0.off as u32;
    let touch = |write: bool| {
        let p = program()
            .start(2)
            .watchdog()
            .load(clock)
            .lit(0, STAT)
            .raw(&[0x6001]);
        let p = if write {
            p.store(USBCMD, 0)
        } else {
            p.load(USBCMD)
        };
        p.store(NEVER, 1).hang()
    };
    for write in [false, true] {
        for (keys, hangs, never) in [("", 2, 0), (",until=reset", 1, 1)] {
            let mut r = Rig::new(touch(write), bad(&[&format!("{USB0}=hang{keys}")]));
            assert_eq!(r.h().outcomes()[0].struck, 0);
            r.run(20);
            let seen = (r.has("bad access 0: m4 pc=0x100"), r.word(NEVER));
            assert_eq!(seen, (hangs, never), "{keys} {:?}", r.events());
            assert_eq!(r.has("addr=0x40006140 nth=1: the core hangs"), 1);
            assert_eq!((r.word(COUNT), r.word(STAT) & 1), (3, 1), "{keys}");
            assert_eq!((r.word(FAULTED), r.h().outcomes()[0].struck), (0, 1));
        }
    }
    let mut r = Rig::new(touch(true), restarting("", ""));
    r.run(20);
    assert_eq!(
        (r.has("bad access"), r.word(NEVER)),
        (0, 1),
        "not without it"
    );
}

// TRLC-LINKS: REQ-SIM-007, REQ-SIM-021, REQ-SIM-030
/// From a time on, or at one access of many: a core that polls a register stops at the right
/// access, with and without the fast-forward of polls. A reset before the time does not end the
/// fault.
#[test]
fn a_block_dies_at_a_time_or_an_access() {
    let polls = || {
        program()
            .start(1)
            .lit(0, ENDPTPRIME)
            .lit(2, SDRAM.0)
            .raw(&[0x6803, 0x3101, 0x6011, 0xE7FB]) // 1: ldr r3,[r0]; adds r1,#1; str r1,[r2]; b 1b
    };
    for ff in [false, true] {
        let run = |keys: &str| {
            let mut r = Rig::new(polls(), bad(&[&format!("{USB0}={keys}")]));
            r.h().poll_ff = ff;
            r.run(1);
            r
        };
        let mut r = run("hang,from=3ms,until=reset");
        r.h().scripted_reset(ScriptedReset::Pin).unwrap();
        r.h().mem.write_bytes(COUNT, &[0; 4]);
        r.run(1);
        assert_eq!(r.has("bad access"), 0);
        r.run(5);
        let e = r.h().log.events.iter();
        let at = e.filter(|e| e.1.contains("bad access")).map(|e| e.0).next();
        let late = at.expect("the core hangs") - 3 * PS_PER_MS;
        assert!(late < PS_PER_MS / 1000, "{ff} {late}");

        let mut r = run("hang,nth=700");
        assert_eq!(r.has("nth=700: the core hangs"), 1, "{:?}", r.events());
        // r1 held the program's own value before the loop
        let mut one = run("hang,nth=1");
        let first = one.h().m4.cpu.reg(1);
        assert_eq!(r.h().m4.cpu.reg(1) - first, 699, "{ff}");
    }
}

// TRLC-LINKS: REQ-SIM-005, REQ-SIM-007, REQ-SIM-030
/// A bus error: a read, and a write without the write buffer, are precise; BFHFNMIGN with
/// FAULTMASK, as code sets them that probes an address, leaves them in CFSR and BFAR only. `nth`
/// takes one of several accesses, and those of two options that fit are both counted.
#[test]
fn an_access_gets_a_bus_error() {
    const PIN: u32 = 0x400F_6000;
    let scan = |probe: bool| {
        let p = program();
        let p = if probe {
            p.store(0xE000_E008, 2) // ACTLR.DISDEFWBUF
                .store(0xE000_ED14, 1 << 8 | 1 << 9)
                .raw(&[0xB671]) // cpsid f
        } else {
            p
        };
        p.load(PIN)
            .load(PIN + 4)
            .store(PIN + 8, 0)
            .load(0xE000_ED28) // CFSR
            .lit(0, MODS)
            .raw(&[0x6001])
            .load(0xE000_ED38) // BFAR
            .lit(0, MODS + 4)
            .raw(&[0x6001])
            .store(NEVER, 1)
            .hang()
    };
    let all = format!("{PIN:#x}+0x100=fault,nth=");
    for (nth, how) in [(1, "read"), (2, "read"), (3, "write")] {
        let addr = PIN + 4 * (nth - 1);
        let hit = format!("{how} addr={addr:#010x} nth={nth}: bus fault");
        let mut r = Rig::new(scan(true), bad(&[&format!("{all}{nth}")]));
        r.run(3);
        assert_eq!((r.word(NEVER), r.word(FAULTED)), (1, 0), "{hit}");
        assert_eq!((r.word(MODS), r.word(MODS + 4)), (0x8200, addr), "{hit}");
        assert_eq!((r.has(&hit), r.has("bad access")), (1, 1));
        let mut r = Rig::new(scan(false), bad(&[&format!("{all}{nth}")]));
        r.run(3);
        assert_eq!(r.word(FAULTED), 1, "{hit}");
    }
    let two = [format!("{all}3"), format!("{:#x}=fault,core=m4", PIN + 4)];
    let mut r = Rig::new(scan(true), bad(&two.each_ref().map(|s| s.as_str())));
    r.run(3);
    let seen = ["access 1: m4", "access 0: m4", "nth=3"].map(|t| r.has(t));
    assert_eq!(seen, [1, 1, 1], "{:?}", r.events());
}

// TRLC-LINKS: REQ-SIM-007, REQ-SIM-030
/// Each core hangs at its own access: the M0 does, the M4 goes on and can hold it in reset and
/// start it again; then the M0 hangs again. With `core=m4` it does not.
#[test]
fn a_dead_block_stops_only_the_core_that_asks() {
    let run = |keys: &str| {
        let m0 = Asm::default().load(USBCMD).store(NEVER, 1).hang();
        let mut img = program()
            .store(0x4004_3404, 0x2000_0000) // M0APPMEMMAP
            .store(0x4005_3104, 0) // release
            .lit(0, COUNT)
            .raw(&[0x6801, 0x3101, 0x6001, 0xE7FB]) // 1: ldr; adds #1; str; b 1b
            .image(0x1000_0000);
        img.segments.extend(m0.image(0x2000_0000).segments);
        let mut h = bare();
        h.set_model(bad(&[&format!("{USB0}=hang{keys}")]), Some(img));
        h.start_by_loader();
        let mut r = Rig::of(h);
        r.run(3);
        r
    };
    let mut r = run("");
    let hangs = "bad access 0: m0 pc=0x200000";
    assert_eq!((r.has(hangs), r.has("access 0: m4")), (1, 0));
    let n = r.word(COUNT);
    for hold in [1 << 24, 0] {
        let now = r.b.now();
        r.h().loader_write(now, (0x4005_3104, hold, 0));
        r.run(1);
    }
    assert_eq!((r.has(hangs), r.word(NEVER)), (2, 0));
    assert!(r.word(COUNT) > n + 1000, "the M4 goes on");
    let mut r = run(",core=m4");
    assert_eq!((r.has("bad access"), r.word(NEVER)), (0, 1));
}

/// The options of a USB0 with `faults`, and restarts.
// TRLC-LINKS: REQ-SIM-012
fn usb0(faults: &str) -> HostModel {
    HostModel {
        usb0: Usb0Faults::parse(faults).unwrap(),
        ..restarting("", "")
    }
}

// TRLC-LINKS: REQ-SIM-012, REQ-SIM-030, REQ-SIM-061, REQ-SIM-118
/// The other faults of USB0: each start sees them, with `until=reset` only the first, and the
/// end of the run knows that they struck. An access without its clock goes by `--unclocked`.
#[test]
fn usb0_faults_of_the_chip() {
    const SEEN: u32 = 0x1000_8300;
    let stat = 0x4005_1004 + lpc43xx::clocks::branch::M4_USB0.off as u32;
    for (fault, reg, set, at) in [
        ("no-clock", stat, 1, stat - 4),
        ("in-reset", USBCMD, 2, USBCMD),
        ("prime-stuck", ENDPTPRIME, 1 << 16, ENDPTPRIME),
    ] {
        // each start writes `set` and keeps what `reg` shows then
        let p = || {
            program()
                .start(2)
                .watchdog()
                .store(at, set)
                .load(reg)
                .lit(2, COUNT)
                .raw(&[0x6813]) // ldr r3,[r2]
                .lit(0, SEEN)
                .raw(&[0xF840, 0x1023]) // str r1,[r0,r3,lsl #2]
                .hang()
        };
        let seen = |keys: &str| {
            let mut r = Rig::new(p(), usb0(keys));
            r.run(20);
            assert_eq!(r.word(COUNT), 3, "{keys} {:?}", r.events());
            assert!(r.h().outcomes()[0].struck > 0, "{keys}");
            [1, 2].map(|n| r.word(SEEN + 4 * n) & set)
        };
        let (bad, good) = if fault == "no-clock" {
            (0, 1)
        } else {
            (set, 0)
        };
        assert_eq!(seen(fault), [bad, bad], "{fault}");
        assert_eq!(
            seen(&format!("{fault},until=reset")),
            [bad, good],
            "{fault}"
        );
    }
    let m = HostModel {
        unclocked: Unclocked::Stall,
        ..usb0("no-clock")
    };
    let mut r = Rig::new(program().load(USBCMD).store(NEVER, 1).hang(), m);
    r.run(3);
    let e = "unclocked access: m4";
    assert_eq!((r.has(e), r.word(NEVER)), (1, 0), "{:?}", r.events());
}

// TRLC-LINKS: REQ-SIM-005, REQ-SIM-016
/// The M0 is a second core that can fault or hang alone; the M4 goes on, a new release of
/// M0APP_RST starts it again, and a fault of a held M0 is reported as not fired.
#[test]
fn the_m0_faults_alone() {
    // the M0 counts at 0x2000_8000
    let m0 = Asm::default()
        .lit(0, 0x2000_8000)
        .raw(&[0x6801, 0x3101, 0x6001, 0xE7FB]) // 1: ldr; adds #1; str; b 1b
        .image(0x2000_0000);
    let mut img = program()
        .store(0x4004_3404, 0x2000_0000) // M0APPMEMMAP
        .store(0x4005_3104, 0) // release
        .hang()
        .image(0x1000_0000);
    img.segments.extend(m0.segments);
    let mut h = bare();
    let m = HostModel {
        lockup_goes_on: true,
        ..Default::default()
    };
    h.set_model(m, Some(img));
    h.start_by_loader();
    let mut r = Rig::of(h);
    assert!(r.h().inject_core_fault(false, CoreFault::Hang).is_err());
    assert_eq!(r.has("did not fire"), 1);
    r.run(3);
    let count = |r: &mut Rig| r.word(0x2000_8000);
    let (a, m4) = (count(&mut r), r.h().m4.cpu.cycles());
    assert!(a > 0);
    r.h().inject_core_fault(false, CoreFault::Hang).unwrap();
    let a = count(&mut r);
    r.run(1);
    assert_eq!(count(&mut r), a);
    assert!(r.h().m4.cpu.cycles() > m4 + 100_000, "the M4 goes on");
    let now = r.b.now();
    r.h().loader_write(now, (0x4005_3104, 1 << 24, 0));
    r.run(1);
    let now = r.b.now();
    r.h().loader_write(now, (0x4005_3104, 0, 0));
    r.run(1);
    assert!(count(&mut r) > a);
    r.h()
        .inject_core_fault(false, CoreFault::HardFault)
        .unwrap();
    r.run(1);
    assert_eq!(r.word(FAULTED), 1, "its own HardFault handler ran");
    assert!(r.h().stopped().is_none());
}

// TRLC-LINKS: REQ-SIM-012, REQ-SIM-016
/// The M0 needs its branch clock: released without it, it executes nothing until the clock is
/// switched on, and it stands still where it was when the clock goes off. The M4 goes on.
#[test]
fn the_m0_needs_its_clock() {
    const CLOCK: u32 = 0x4005_1490; // CLK_M4_M0APP_CFG
    let count = |at| {
        Asm::default()
            .lit(0, at)
            .raw(&[0x6801, 0x3101, 0x6001, 0xE7FB]) // 1: ldr; adds #1; str; b 1b
    };
    let (n4, n0) = (0x2000_8004, 0x2000_8000);
    let mut img = program()
        .store(CLOCK, 0)
        .store(0x4004_3404, 0x2000_0000) // M0APPMEMMAP
        .store(0x4005_3104, 0) // release
        .lit(0, n4)
        .raw(&[0x6801, 0x3101, 0x6001, 0xE7FB])
        .image(0x1000_0000);
    img.segments.extend(count(n0).image(0x2000_0000).segments);
    let mut h = bare();
    h.set_model(restarting("", ""), Some(img));
    h.start_by_loader();
    let mut r = Rig::of(h);
    r.run(3);
    assert_eq!(r.word(n0), 0, "it does not execute");
    assert_eq!(r.has("m0 out of reset with CLK_M4_M0APP off"), 1);
    for _ in 0..2 {
        let set = |r: &mut Rig, on| {
            let now = r.b.now();
            r.h().loader_write(now, (CLOCK, on, 0));
        };
        let (a, m4) = (r.word(n0), r.word(n4));
        set(&mut r, 1);
        r.run(2);
        let b = r.word(n0);
        // about 200 MHz and some ten cycles a turn: only the time with the clock counts
        assert!((10_000..100_000).contains(&(b - a)), "{a} {b}");
        set(&mut r, 0);
        r.run(1);
        let b = r.word(n0);
        r.run(1);
        assert_eq!(r.word(n0), b, "it stands still");
        assert!(r.word(n4) > m4 + 10_000, "the M4 goes on");
    }
    assert!(r.h().stopped().is_none());
}

// TRLC-LINKS: REQ-SIM-005, REQ-SIM-016, REQ-SIM-023
/// A core that hangs for a time executes nothing in it and then goes on where it was, while
/// the other core and the chip go on; a reset in that time ends the hang.
#[test]
fn a_core_hangs_for_a_time() {
    const US: Ps = PS_PER_US;
    let (n4, n0) = (0x2000_8004, 0x2000_8000);
    // 1: ldr; adds #1; str; b 1b
    let count = |at| {
        Asm::default()
            .lit(0, at)
            .raw(&[0x6801, 0x3101, 0x6001, 0xE7FB])
    };
    let mut img = program()
        .store(0x4004_3404, 0x2000_0000) // M0APPMEMMAP
        .store(0x4005_3104, 0) // release
        .lit(0, n4)
        .raw(&[0x6801, 0x3101, 0x6001, 0xE7FB])
        .image(0x1000_0000);
    img.segments.extend(count(n0).image(0x2000_0000).segments);
    let mut h = bare();
    h.set_model(restarting("", ""), Some(img));
    h.start_by_loader();
    let mut r = Rig::of(h);
    r.run(3);
    let ends = |r: &mut Rig| r.has("goes on at pc=");
    for m4 in [true, false] {
        let (mine, other) = if m4 { (n4, n0) } else { (n0, n4) };
        let (at, ended) = (r.b.now(), ends(&mut r));
        let f = CoreFault::HangFor(1200 * US);
        r.h().inject_core_fault(m4, f).unwrap();
        assert!(r.h().inject_core_fault(m4, f).is_err(), "it hangs already");
        let (a, o) = (r.word(mine), r.word(other));
        r.b.run_until(at + 1190 * US);
        assert_eq!((r.word(mine), ends(&mut r)), (a, ended), "m4: {m4}");
        assert!(r.word(other) > o + 1000, "the other core goes on");
        r.b.run_until(at + 1210 * US);
        let after = r.word(mine) - a;
        assert_eq!(ends(&mut r), ended + 1);
        r.b.run_until(at + 1220 * US);
        let ten_us = r.word(mine) - a - after;
        assert!(after > 0 && after < 2 * ten_us, "{after} {ten_us}");
    }
    // both at once: only the chip runs, and both go on
    let (at, a) = (r.b.now(), (r.word(n4), r.word(n0)));
    r.h()
        .inject_core_fault(true, CoreFault::HangFor(300 * US))
        .unwrap();
    r.h()
        .inject_core_fault(false, CoreFault::HangFor(500 * US))
        .unwrap();
    r.b.run_until(at + 290 * US);
    assert_eq!((r.word(n4), r.word(n0)), a);
    r.b.run_until(at + 400 * US);
    assert!(r.word(n4) > a.0 && r.word(n0) == a.1);
    r.b.run_until(at + 600 * US);
    assert!(r.word(n0) > a.1);
    // a reset in that time: the core starts again, and nothing "goes on" later
    let ended = ends(&mut r);
    r.h()
        .inject_core_fault(true, CoreFault::HangFor(5000 * US))
        .unwrap();
    r.h().scripted_reset(ScriptedReset::Pin).unwrap();
    r.run(20);
    assert_eq!(r.has("start 2: "), 1);
    assert!(r.word(n4) > 0, "it runs");
    assert_eq!(ends(&mut r), ended);
}

// ---- the loader

/// A card with host copies 0 and 1; each copy stores its number + 1 at COUNT.
// TRLC-LINKS: REQ-SIM-005
fn card_with_copies() -> Emmc {
    use devices::emmc::{EmmcConfig, EmmcTiming};
    let mut cfg = EmmcConfig::new(crate::storage::DEFAULT_SECTORS * 512);
    cfg.timing = EmmcTiming::fast();
    let mut e = Emmc::in_memory(cfg);
    for n in 0..2u32 {
        let img = program().store(COUNT, n + 1).hang().image(0x1000_0000);
        let image = crate::image::build_host_image(&img.segments, img.entry, 0x1008_1000);
        let r = Record {
            index: n,
            version: 1,
            kind: 0,
            crc: crc32fast::hash(&image),
            image,
        };
        let st = e.store(Partition::User).unwrap();
        crate::storage::place_record(&mut |o, d| st.write(o, d), &r).unwrap();
    }
    e
}

/// Which copy runs with the loader options `l` on a card changed by `f`; its events.
// TRLC-LINKS: REQ-SIM-030
fn started_copy(l: &str, f: impl FnOnce(&mut Emmc)) -> (u32, Rig) {
    let mut h = bare();
    let mut e = card_with_copies();
    f(&mut e);
    h.emmc = Some(e);
    let m = HostModel {
        loader: Some(LoaderModel::parse(l).unwrap()),
        ..restarting("", "")
    };
    h.set_model(m, None);
    h.start_by_loader();
    let mut r = Rig::of(h);
    r.run(5);
    (r.word(COUNT), r)
}

// TRLC-LINKS: REQ-SIM-030
/// Which copy the loader starts, by its options and by what is wrong with the copies.
#[test]
fn loader_chooses_a_copy() {
    let flip = |lba: u64, byte: u64| {
        move |e: &mut Emmc| {
            let st = e.store(Partition::User).unwrap();
            let mut b = [0u8];
            st.read(lba * 512 + byte, &mut b);
            st.write(lba * 512 + byte, &[!b[0]]);
        }
    };
    let bad_sector = |e: &mut Emmc| {
        e.set_read_errors(&[devices::emmc::ReadError {
            first: 1,
            count: 1,
            heal: true,
            kind: devices::emmc::ReadErrorKind::Timeout,
        }])
        .unwrap()
    };
    assert_eq!(started_copy("first=0", |_| {}).0, 1);
    assert_eq!(started_copy("first=1", |_| {}).0, 2);
    // a bit of the storage header's magic: nothing accepts it
    assert_eq!(started_copy("check=header,fallback=off", flip(0, 0)).0, 0);
    assert_eq!(started_copy("check=header,fallback=on", flip(0, 0)).0, 2);
    // a bit in the image that does not run (its version word): only a CRC sees it
    assert_eq!(started_copy("check=header", flip(1, 0x0C)).0, 1);
    let (n, mut r) = started_copy("check=crc,fallback=on", flip(1, 0x0C));
    assert_eq!(
        (n, r.has("copy 0 refused: storage CRC")),
        (2, 1),
        "{:?}",
        r.events()
    );
    let (n, mut r) = started_copy("check=crc,fallback=off", flip(1, 0x0C));
    assert_eq!((n, r.has("no acceptable copy")), (0, 1));
    let (n, mut r) = started_copy("fallback=on", bad_sector);
    assert_eq!((n, r.has("sector 0x1 cannot be read")), (2, 1));
    let (n, _) = started_copy("fallback=on", |e| e.set_stuck_busy(0, true));
    assert_eq!(n, 0);
}

// TRLC-LINKS: REQ-SIM-018, REQ-SIM-117
/// A given image starts first; after a reset the card's copy does, or the given image again if
/// the card is blank, and nothing if the card cannot be read.
#[test]
fn a_given_image_and_the_card() {
    for (blank, stuck, count) in [(true, false, 2), (false, false, 1), (true, true, 1)] {
        let mut h = bare();
        h.emmc = Some(if blank {
            Emmc::in_memory(devices::emmc::EmmcConfig::new(4 << 30))
        } else {
            card_with_copies()
        });
        let image = program().start(9).hang().image(0x1000_0000);
        h.set_model(restarting("", ""), Some(image));
        h.start_by_loader();
        let mut r = Rig::of(h);
        r.run(5);
        assert_eq!((r.word(COUNT), r.has("start 1: given image")), (1, 1));
        if stuck {
            r.h().card_busy(true).unwrap();
        }
        r.h().scripted_reset(ScriptedReset::Pin).unwrap();
        r.run(5);
        assert_eq!(r.has("start 2"), usize::from(!stuck), "{:?}", r.events());
        assert_eq!(r.has("start 2: copy 0 crc32="), usize::from(!blank));
        assert_eq!(r.word(COUNT), count);
    }
}

// TRLC-LINKS: REQ-SIM-012, REQ-SIM-018, REQ-SIM-030
/// What the loader leaves behind: the flag, clocks, registers, word 0x18, the card.
#[test]
fn loader_leaves_its_marks() {
    let l = "wdtof=set,clocks=reset,clocks-off=spifi,reg=0x40084004:3,word18=stack,card=transfer";
    let (n, mut r) = started_copy(l, |_| {});
    assert_eq!(n, 1);
    let h = r.h();
    assert!(h.chip.p.wwdt.wdtof());
    assert_eq!(h.core_clock().hz, lpc43xx::clocks::IRC_HZ);
    assert_eq!(h.chip.unclocked(SPIFI_REGS), Some("M4_SPIFI"));
    let now = h.chip.now();
    let (mut e, a) = (lpc43xx::chip::NoExt, Access::m4(now));
    let v = h.chip.read(&a, (0x4008_4004, 4), (&mut e, &mut h.mem));
    assert_eq!(v, 3);
    assert_eq!(h.m4.reg(13), 0x1008_1000);
    let card = h.emmc.as_ref().unwrap().state();
    assert_eq!(card, devices::emmc::State::Tran);
    let (_, mut r) = started_copy("wdtof=clear,word18=clear:16", |_| {});
    r.h().mem.write_bytes(0x1008_1000, &[1; 32]);
    r.h().scripted_reset(ScriptedReset::Watchdog).unwrap();
    r.run(5);
    assert!(!r.h().chip.p.wwdt.wdtof());
    assert_eq!((r.word(0x1008_100C), r.word(0x1008_1010)), (0, 0x0101_0101));
}

/// Give the card of `r` the fault of the script line `emmc LINE`.
// TRLC-LINKS: REQ-SIM-018
fn give(e: &mut Emmc, line: &str) {
    let action = crate::script::parse(&format!("0 emmc {line}")).unwrap();
    let crate::script::Action::Emmc(crate::script::EmmcFault::Sector(f)) = action[0].action else {
        panic!("{line}");
    };
    e.inject(f).unwrap();
}

// TRLC-LINKS: REQ-SIM-018, REQ-SIM-030, REQ-SIM-118
/// The loader meets unreadable sectors and injected faults of reads: the copy is not started, the
/// event says why, and the loader falls back or gives up. A fault that struck is counted.
#[test]
fn the_loader_sees_read_errors_of_the_card() {
    use devices::emmc::{ReadError, ReadErrorKind as K};
    let sector = |first: u64, kind| {
        move |e: &mut Emmc| {
            let heal = true;
            e.set_read_errors(&[ReadError {
                first,
                count: 1,
                heal,
                kind,
            }])
            .unwrap();
        }
    };
    type Change = Box<dyn Fn(&mut Emmc)>;
    let given = |l: &'static str| -> Change { Box::new(move |e| give(e, l)) };
    let cases: Vec<(Change, &str)> = vec![
        (
            Box::new(sector(0, K::Timeout)),
            "its header: sector 0x0 cannot be read: no data",
        ),
        (
            Box::new(sector(1, K::Crc)),
            "sector 0x1 cannot be read: bad CRC",
        ),
        (
            given("fault read-crc 0"),
            "its header: sector 0x0 cannot be read: bad CRC",
        ),
        (
            given("fault read-crc 1"),
            "sector 0x1 cannot be read: bad CRC",
        ),
        (
            given("fault silent 1"),
            "sector 0x1 cannot be read: no data",
        ),
        (
            given("fault answer 1"),
            "sector 0x1: bad answer to the read command",
        ),
        (
            given("fault read-status 1"),
            "sector 0x1 cannot be read: error status",
        ),
    ];
    for (change, why) in &cases {
        for (l, copy, gave_up) in [
            ("first=0", 2, 0),
            ("fallback=off", 0, 0),
            ("unreadable=stop", 0, 1),
        ] {
            let (n, mut r) = started_copy(l, change);
            let ev = r.events();
            assert_eq!(n, copy, "{l} {why}: {ev:?}");
            assert_eq!(
                r.has(&format!("loader: copy 0 refused: {why}")),
                1,
                "{ev:?}"
            );
            assert_eq!(r.has("loader: gives up"), gave_up, "{ev:?}");
            assert_eq!(r.has("start 1"), usize::from(copy > 0));
            // the loader has read the status that tells of the error
            let t = r.b.now();
            assert_eq!(r.card(|c| status(c, t)) & devices::emmc::ST_ERROR, 0);
        }
    }
    // a copy that can be read and is not valid is no reason to give up
    let zero = |e: &mut Emmc| e.store(Partition::User).unwrap().write(0, &[0; 512]);
    assert_eq!(started_copy("unreadable=stop", zero).0, 2);
    // both, and a card that gets stuck while the loader reads
    let (n, mut r) = started_copy("first=0", |e| {
        give(e, "fault silent any 2");
    });
    assert_eq!(
        (n, r.has("no acceptable copy"), r.has("read by the loader")),
        (0, 1, 2)
    );
    let (n, mut r) = started_copy("first=0", |e| give(e, "fault stuck-read 0"));
    assert_eq!((n, r.has("the card is busy")), (0, 2), "{:?}", r.events());
    assert!(sdmmc_busy(&mut r));
}

// TRLC-LINKS: REQ-SIM-030, REQ-SIM-118
/// A card that carries no data in some bus modes stops the loader only if that reads in one of
/// them; an unreadable sector does in any case.
#[test]
fn a_loader_on_a_wide_bus_meets_the_failing_modes() {
    use devices::emmc::{ReadError, ReadErrorKind};
    use devices::emmc_fault::BusModes;
    let modes =
        |m: &'static str| move |e: &mut Emmc| e.set_failing_modes(BusModes::parse(m).unwrap());
    for (l, m, copy) in [
        ("bus=works", "8bit,hs", 1),
        ("bus=wide", "8bit", 0),
        ("bus=wide", "hs", 0),
        ("bus=wide", "4bit", 1),
        ("bus=wide", "none", 1),
    ] {
        let (n, mut r) = started_copy(l, modes(m));
        assert_eq!(n, copy, "{l} {m}: {:?}", r.events());
        let why = "loader: copy 0 refused: its header: sector 0x0 cannot be read: bad CRC";
        assert_eq!(r.has(why), usize::from(copy == 0));
    }
    let (n, _) = started_copy("bus=works", |e| {
        modes("8bit")(e);
        let bad = ReadError {
            first: 0,
            count: 1,
            heal: false,
            kind: ReadErrorKind::Timeout,
        };
        e.set_read_errors(&[bad]).unwrap();
    });
    assert_eq!(n, 2);
}

// TRLC-LINKS: REQ-SIM-012, REQ-SIM-030
/// A loader that sets up no clocks, or those of the boot ROM, leaves the crystal off
/// (UM10503 Table 123): PLL0USB gets no clock and does not lock.
#[test]
fn without_the_loaders_clocks_the_usb_pll_waits_for_the_crystal() {
    const CGU: u32 = 0x4005_0000;
    for (clocks, locks) in [("reset", false), ("rom", false), ("spec", true)] {
        let mut m = restarting("", "");
        m.loader = Some(LoaderModel::parse(&format!("clocks={clocks}")).unwrap());
        let p = program()
            .store(CGU + 0x24, lpc43xx::clocks::encode_m(20))
            .store(CGU + 0x20, 6 << 24 | 1 << 4 | 1 << 3 | 1 << 2)
            .hang();
        let mut h = bare();
        h.set_model(m, Some(p.image(0x1000_0000)));
        h.start_by_loader();
        let mut r = Rig::of(h);
        r.run(5);
        let h = r.h();
        let now = h.chip.now();
        let cgu = &h.chip.p.clocks.cgu;
        assert_eq!(
            cgu.pll_locked(lpc43xx::clocks::Pll::Pll0Usb, now),
            locks,
            "{clocks}"
        );
    }
}

// TRLC-LINKS: REQ-SIM-018, REQ-SIM-118
/// Faults of the script that come after the first start meet the loader of the next one.
#[test]
fn scripted_faults_meet_the_loader_of_a_restart() {
    for (line, copy) in [
        ("emmc fault read-crc 0", 2),
        ("emmc fail-reads on", 0),
        ("emmc cut-after-writes 0", 0),
    ] {
        let (n, mut r) = started_copy("first=0", |_| {});
        assert_eq!(n, 1);
        ask(&mut r, line);
        if line.contains("cut") {
            r.card(|c| {
                c.command(0, 24, 5);
                let _ = c.write_data(0, &[0; 512]);
            });
        }
        r.h().mem.write_bytes(COUNT, &[0; 4]);
        r.h().scripted_reset(ScriptedReset::Watchdog).unwrap();
        r.run(5);
        assert_eq!(r.word(COUNT), copy, "{line}: {:?}", r.events());
        assert!(r.has("copy 0 refused") == 1);
        let all = r.h().outcomes();
        assert_eq!((all[0].struck, all[0].asked), (1, 1), "{line}");
    }
}

/// The word at `a` of the M4's or the M0's own registers.
// TRLC-LINKS: REQ-SIM-004
fn own(r: &mut Rig, m4: bool, a: u32) -> u32 {
    let mut fake = Vec::new();
    let h = r.h();
    let mut bus = ResetBus {
        mem: &mut h.mem,
        shadow: 0,
        faults: &mut fake,
    };
    let core = if m4 { &mut h.m4 } else { &mut h.m0 };
    core.cpu.debug_read(&mut bus, a, Size::B32).unwrap()
}

const ISER: u32 = 0xE000_E100;
const ISPR: u32 = 0xE000_E200;
const SYST_CSR: u32 = 0xE000_E010;

// TRLC-LINKS: REQ-SIM-004, REQ-SIM-005, REQ-SIM-030
/// The loader leaves the M4 with an interrupt line enabled and pending and with SysTick running:
/// masked, the image finds them so; unmasked, the interrupt is taken before the image runs.
#[test]
fn the_loader_leaves_interrupts_on_the_m4() {
    const LEFT: &str = "reg=0xE000E100:0x40000000,reg=0xE000E200:0x40000000,\
                        reg=0xE000E014:0x1000,reg=0xE000E018:0,reg=0xE000E010:7";
    let (n, mut r) = started_copy(&format!("{LEFT},primask=1"), |_| {});
    assert_eq!(n, 1, "{:?}", r.events());
    assert_eq!(
        (own(&mut r, true, ISER), own(&mut r, true, ISPR)),
        (1 << 30, 1 << 30)
    );
    assert_eq!(own(&mut r, true, SYST_CSR) & 7, 7);
    let pending = own(&mut r, true, 0xE000_ED04) & 1 << 26; // ICSR.PENDSTSET
    assert_ne!(pending, 0, "SysTick has counted down");
    assert_eq!(r.has("loader leaves m4 0xe000e100=0x40000000"), 1);
    // no mask: the vector table is still the boot ROM's, which reads as zeros
    let (n, r) = started_copy(LEFT, |_| {});
    assert_eq!(n, 0);
    drop(r);
    // a chip reset takes all of it away before the loader does it again
    let (_, mut r) = started_copy("first=0", |_| {});
    assert_eq!(
        (own(&mut r, true, ISER), own(&mut r, true, SYST_CSR) & 7),
        (0, 0)
    );
}

// TRLC-LINKS: REQ-SIM-004, REQ-SIM-006, REQ-SIM-030
/// The loader leaves SLEEPONEXIT set (SCR, Armv7-M ARM B1.5.19): an image that does not know it
/// stops after its first interrupt.
#[test]
fn the_loader_leaves_sleep_on_exit() {
    const SCR: u32 = 0xE000_ED10;
    let run = |scr: &str| {
        // counts at COUNT for ever; the SysTick handler only returns
        let p = program()
            .lit(0, COUNT)
            .raw(&[0x6801, 0x3101, 0x6001, 0xE7FB]);
        let mut img = p.image(0x1000_0000);
        let v = &mut img.segments[0].data;
        let handler = 0x1000_0001 + v.len() as u32;
        v[0x3C..0x40].copy_from_slice(&handler.to_le_bytes());
        v.extend([0x70, 0x47]); // bx lr
        let l = format!("{scr}reg=0xE000E014:0xFFFF,reg=0xE000E018:0,reg=0xE000E010:7");
        let mut m = restarting("", "");
        m.loader = Some(LoaderModel::parse(&l).unwrap());
        let mut h = bare();
        h.set_model(m, Some(img));
        h.start_by_loader();
        let mut r = Rig::of(h);
        r.run(5);
        let a = r.word(COUNT);
        r.run(5);
        let scr = own(&mut r, true, SCR);
        (scr, a > 0, r.word(COUNT) > a)
    };
    assert_eq!(run(""), (0, true, true));
    assert_eq!(run("reg=0xE000ED10:2,"), (2, true, false));
}

// TRLC-LINKS: REQ-SIM-004, REQ-SIM-016, REQ-SIM-030
/// The loader leaves the M0 running, with an interrupt line enabled and pending and SysTick on:
/// it takes them while the image runs on the M4. Holding it in reset ends that, and it comes out
/// of the reset with its NVIC clear. Without the option it is held.
#[test]
fn the_loader_leaves_the_m0_running() {
    use super::leave::M0_COUNT;
    const AT: u32 = 0x1008_0000;
    let l = "m0=0x10080000,m0-reg=0xE000E100:8,m0-reg=0xE000E200:8,\
             m0-reg=0xE000E014:0x1000,m0-reg=0xE000E018:0";
    let (n, mut r) = started_copy(l, |_| {});
    assert_eq!((n, r.word(AT + M0_COUNT)), (1, 1), "{:?}", r.events());
    assert_eq!(own(&mut r, false, ISER), 8);
    assert_eq!(r.has("loader leaves the m0 running at 0x10080000"), 1);
    let (_, mut r) = started_copy(&format!("{l},m0-reg=0xE000E010:7"), |_| {});
    let before = r.word(AT + M0_COUNT);
    assert!(before > 100, "SysTick interrupts: {before}");
    let now = r.h().chip.now();
    r.h().loader_write(now, restart::HOLD_M0);
    r.run(1);
    let held = r.word(AT + M0_COUNT);
    r.run(2);
    assert_eq!(r.word(AT + M0_COUNT), held);
    let now = r.h().chip.now();
    r.h().loader_write(now, (restart::HOLD_M0.0, 0, 0));
    r.run(2);
    assert_eq!(
        (own(&mut r, false, ISER), own(&mut r, false, SYST_CSR) & 7),
        (0, 0)
    );
    assert_eq!(r.word(AT + M0_COUNT), held);
    let (_, mut r) = started_copy("m0=0x20000000", |_| {});
    assert_eq!(r.word(0x2000_0000 + M0_COUNT), 0);
    let (_, mut r) = started_copy("m0=held", |_| {});
    assert!(r.h().chip.m0_held());
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-030
/// The loader leaves the watchdog running (UM10503 §37.7): with a short time it resets a unit
/// whose image does not feed it; protected, a new time from the image is a watchdog event at once;
/// with a window an early feed is one. It runs from the internal oscillator whatever the clocks.
#[test]
fn the_loader_leaves_the_watchdog_running() {
    let started = |l: &str, p: Asm| {
        let mut m = restarting("", "");
        m.loader = Some(LoaderModel::parse(l).unwrap());
        let mut r = Rig::new(p, m);
        r.run(5);
        r
    };
    let feeds = || {
        let p = program().store(WWDT + 8, 0xAA).store(WWDT + 8, 0x55);
        p.hang()
    };
    const FEED: &str = "reg=0x40080008:0xAA,reg=0x40080008:0x55";
    for clocks in ["spec", "reset", "96MHz"] {
        // 3000 counts of 3 MHz: 1 ms
        let l = format!("clocks={clocks},reg=0x40080004:3000,reg=0x40080000:0x13,{FEED}");
        let mut r = started(&l, program().hang());
        let all = r.h().log.events.clone();
        let at = |what: &str| all.iter().find(|e| e.1.contains(what)).unwrap().0;
        let took = at("reset 1: watchdog time-out") - at("start 1");
        let us = took / PS_PER_US;
        assert!((990..=1010).contains(&us), "{clocks}: {us} us");
    }
    let long = format!("reg=0x40080004:0xB71B00,reg=0x40080000:0x13,{FEED}");
    assert_eq!(started(&long, feeds()).has("reset 1"), 0);
    let p = program().store(WWDT + 4, 0x10000).hang();
    let mut r = started(&long, p);
    assert_eq!(r.has("reset 1: watchdog"), 1, "{:?}", r.events());
    let window = format!("reg=0x40080018:0x100,{long}");
    let mut r = started(&window, feeds());
    assert_eq!(r.has("reset 1: watchdog"), 1, "{:?}", r.events());
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-030
/// `reg-delay`: time between the loader's last register write and the image, in which the chip
/// runs on. A watchdog without its reset has run out in it: the image finds the counter at 0
/// and WDTOF set by the run-out itself, and is not reset. A timer has counted.
#[test]
fn a_watchdog_runs_out_between_the_loader_and_the_image() {
    const DOG: &str = "reg=0x40080004:3000,reg=0x40080000:1,reg=0x40080008:0xAA,\
                       reg=0x40080008:0x55,reg=0x40084004:1";
    let seen = |delay: &str| {
        let p = program()
            .load(WWDT + 0xC)
            .lit(2, 0x2000_8000)
            .raw(&[0x6011])
            .load(TIMER0_TC)
            .raw(&[0x6051]) // str r1,[r2,#4]
            .start(1)
            .hang();
        let mut m = restarting("", "");
        m.loader = Some(LoaderModel::parse(&format!("{DOG}{delay}")).unwrap());
        let mut r = Rig::new(p, m);
        r.run(40);
        assert_eq!((r.has("reset 1"), r.has("start 1")), (0, 1));
        let start = r.h().log.events.iter().find(|e| e.1.contains("start 1"));
        let at = start.unwrap().0 / PS_PER_US;
        let left = [0, 4].map(|n| r.word(0x2000_8000 + n));
        (at, left, r.word(MODS))
    };
    let (at0, [tv, _], mode) = seen("");
    assert!(tv > 2900 && mode == 1, "{tv} {mode:#x}: it runs");
    let (at, [tv, ticks], mode) = seen(",reg-delay=20ms");
    assert_eq!(at - at0, 20_000);
    // WDEN, WDTOF and WDINT (WARNINT = 0: with the time-out)
    assert_eq!((tv, mode), (0, 0b1101));
    let us = ticks / 204;
    assert!((20_000..20_100).contains(&us), "TIMER0: {us} us");
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-016, REQ-SIM-030
/// A watchdog with its reset that runs out while the loader waits resets the chip: the loader
/// begins again, and no image starts. A run without restarts ends there.
#[test]
fn a_watchdog_ends_the_wait_of_the_loader() {
    const DOG: &str = "reg=0x40080004:3000,reg=0x40080000:3,reg=0x40080008:0xAA,\
                       reg=0x40080008:0x55,reg-delay=20ms";
    let m = |restarts: Option<u32>| HostModel {
        loader: Some(LoaderModel::parse(DOG).unwrap()),
        reset: restarts.map(|n| ResetModel::parse(n, "", "").unwrap()),
        ..Default::default()
    };
    let mut r = Rig::new(program().hang(), m(Some(2)));
    r.run(60);
    assert_eq!((r.has("start 1"), r.has("watchdog time-out")), (0, 3));
    assert_eq!(r.has("no start left after 2 restarts"), 1);
    let e = r.h().log.events.clone();
    let resets: Vec<_> = e.iter().filter(|e| e.1.starts_with("reset ")).collect();
    let apart = (resets[1].0 - resets[0].0) / PS_PER_US;
    assert!((1000..3000).contains(&apart), "{apart} us");
    let mut r = Rig::new(program().hang(), m(None));
    r.run(60);
    assert_eq!(r.has("start 1"), 0);
    assert!(r.h().stopped().is_some());

    // `delay` runs past a watchdog that a reset of the M4 alone left running
    let p = || {
        let p = program().start(1).watchdog();
        p.store(0xE000_ED0C, 0x05FA_0004).hang()
    };
    // without the wait the second start is there before the watchdog
    for (delay, third) in [("0ms", 1), ("20ms", 0)] {
        let mut m = restarting("", "");
        m.loader = Some(LoaderModel::parse(&format!("delay={delay}")).unwrap());
        let mut r = Rig::new(p(), m);
        r.run(80);
        assert_eq!(r.has("reset 1: SYSRESETREQ"), 1, "{:?}", r.events());
        assert_eq!(r.has("watchdog time-out"), 1, "{delay} {:?}", r.events());
        assert_eq!((r.has("start 2"), r.has("start 3")), (1, third), "{delay}");
    }
}

// TRLC-LINKS: REQ-SIM-010, REQ-SIM-012, REQ-SIM-030
/// The loader leaves the cores at another clock: their cycles, SysTick and a timer of a
/// peripheral clock take the time that this clock gives.
#[test]
fn the_loader_leaves_another_core_clock() {
    for (l, mhz, timer_mhz) in [
        ("first=0", 204, 204),
        ("clocks=204MHz", 204, 204),
        ("clocks=96MHz", 96, 96),
        ("clocks=rom", 96, 96),
        ("clocks=120MHz", 120, 120),
        ("clocks=reset", 12, 12),
        ("clocks=12MHz", 12, 12),
        ("reg=0x4005006C:0x01000800", 12, 12),
    ] {
        // TIMER0 on, and SysTick counting down from 2^24 - 1
        let l = format!(
            "{l},reg=0x40084004:1,reg=0xE000E014:0xFFFFFF,reg=0xE000E018:0,reg=0xE000E010:5"
        );
        let (n, mut r) = started_copy(&l, |_| {});
        assert_eq!((n, r.h().core_clock().hz), (1, mhz * 1_000_000), "{l}");
        let read = |r: &mut Rig| {
            let tick = own(r, true, 0xE000_E018);
            let h = r.h();
            let a = Access::m4(h.chip.now());
            let mut e = lpc43xx::chip::NoExt;
            let timer = h.chip.read(&a, (TIMER0_TC, 4), (&mut e, &mut h.mem));
            (h.m4.cpu.cycles(), tick, timer)
        };
        let a = read(&mut r);
        r.run(10);
        let b = read(&mut r);
        let near = |got: u64, mhz: u64| got.abs_diff(mhz * 10_000) < 200;
        assert!(near(b.0 - a.0, mhz), "{l}: {} cycles", b.0 - a.0);
        assert!(near(u64::from(a.1 - b.1), mhz), "{l}: SysTick");
        assert!(near(u64::from(b.2 - a.2), timer_mhz), "{l}: {}", b.2 - a.2);
    }
}

// TRLC-LINKS: REQ-SIM-020, REQ-SIM-030, REQ-SIM-117
/// The state of the board at every start, and another loader model from a restart on: the two
/// runs are alike up to the restart, and then differ only in what the loader left.
#[cfg(feature = "snapshot")]
#[test]
fn two_loaders_are_compared_on_the_same_unit() {
    let run = |first: &str, then: Option<&str>, fault: Option<&str>| {
        let mut h = bare();
        h.emmc = Some(card_with_copies());
        let m = HostModel {
            loader: Some(LoaderModel::parse(first).unwrap()),
            state_starts: true,
            ..restarting("", "")
        };
        h.set_model(m, None);
        h.start_by_loader();
        let mut r = Rig::of(h);
        r.run(5);
        if let Some(l) = then {
            let line = crate::script::parse(&format!("0 loader {l}")).unwrap();
            let l = crate::hostmodel::ScriptLoader::parse(l).unwrap();
            r.h().set_next_loader(l).unwrap();
            r.h().note_injection(&line[0].action, true);
        }
        r.h().scripted_reset(ScriptedReset::Watchdog).unwrap();
        for l in ["reset watchdog"].into_iter().chain(fault) {
            let line = crate::script::parse(&format!("0 {l}")).unwrap();
            r.h().note_injection(&line[0].action, true);
        }
        r.run(5);
        let v = std::mem::take(&mut r.h().states);
        assert_eq!(v.iter().map(|s| s.start).collect::<Vec<_>>(), [1, 2]);
        assert_eq!((&v[0].loader, v[1].loader.as_deref()), (&None, then));
        let asked = 1 + usize::from(then.is_some()) + usize::from(fault.is_some());
        assert_eq!(r.h().outcomes().len(), asked, "the log has the line");
        v.into_iter().map(|s| s.text.unwrap()).collect::<Vec<_>>()
    };
    let states = |first: &str, then: Option<&str>| run(first, then, None);
    let plain = states("first=0", None);
    let text = &plain[0];
    assert!(text.contains("\nhost.emmc.") && text.contains("\nfabric."));
    assert!(
        !text.contains("host.model.loader."),
        "the options are left out"
    );
    assert!(
        plain[1].contains("Reset(Watchdog)"),
        "what was done to the unit"
    );
    // the same loader again, under another name of its options: the line leaves no trace
    assert!(states("first=0", Some("check=image")) == plain);
    for fault in ["emmc fail-reads on", "usb bus-reset"] {
        let v = run("first=0", Some("check=image"), Some(fault));
        assert!(v[0] == plain[0] && v[1] != plain[1], "{fault} stays in it");
    }
    let other = states("first=0", Some("wdtof=clear"));
    assert!(other[0] == plain[0]);
    let differ: Vec<_> = plain[1]
        .lines()
        .zip(other[1].lines())
        .filter(|(a, b)| a != b)
        .map(|(a, _)| a.split('=').next().unwrap())
        .collect();
    assert!(!differ.is_empty(), "the flag of the watchdog");
    assert!(differ.iter().all(|n| n.contains(".wwdt.")), "{differ:?}");
    // the time after the register writes is part of the state, and only when asked for
    const DOG: &str =
        "reg=0x40080004:3000,reg=0x40080000:1,reg=0x40080008:0xAA,reg=0x40080008:0x55";
    let ran_out = |delay: &str| {
        let v = states("first=0", Some(&format!("{DOG}{delay}")));
        v[1].lines()
            .any(|x| x.contains(".wwdt.tv") && x.ends_with("=0"))
    };
    assert!(!ran_out("") && ran_out(",reg-delay=2ms"));
    // the state is that before the first instruction: the core has executed none
    let m4 = plain[0].lines().find(|l| l.starts_with("host.m4["));
    assert!(m4.is_some());
}

// TRLC-LINKS: REQ-SIM-018, REQ-SIM-030
/// A loader that starts nothing after a watchdog reset does so again after a power cycle only.
#[test]
fn loader_that_needs_a_power_cycle() {
    let (_, mut r) = started_copy("after-watchdog=hang", |_| {});
    r.h().scripted_reset(ScriptedReset::Watchdog).unwrap();
    r.run(50);
    assert_eq!((r.has("start 2"), r.has("until the power is cut")), (0, 1));
    r.h().scripted_reset(ScriptedReset::Pin).unwrap();
    r.run(5);
    assert_eq!(r.has("start 2"), 1, "another reset gets it going");
    r.h().power_cycle(PS_PER_MS, false);
    r.run(5);
    assert_eq!((r.word(COUNT), r.has("start 3")), (1, 1));
    assert!(!r.h().chip.p.wwdt.wdtof());
}

// ---- the card

/// The card brought to the transfer state by the loader model, and a time after that.
// TRLC-LINKS: REQ-SIM-018
fn card_rig(faults: &[&str]) -> (Rig, Ps) {
    let (_, mut r) = started_copy("card=transfer", |_| {});
    let card = r.h().emmc.as_mut().unwrap();
    for f in faults {
        let line = format!("0 emmc fault {f}");
        let action = crate::script::parse(&line).unwrap().remove(0).action;
        let crate::script::Action::Emmc(crate::script::EmmcFault::Sector(f)) = action else {
            panic!("{line}");
        };
        card.inject(f).unwrap();
    }
    let t = r.b.now();
    (r, t)
}

// TRLC-LINKS: REQ-SIM-018
fn status(c: &mut dyn SdCard, t: Ps) -> u32 {
    match c.command(t, 13, 1 << 16).resp {
        sim_core::sd::SdResponse::R48(v) => v,
        _ => 0,
    }
}

/// A file of its own for a trace of the card, and what is in it.
// TRLC-LINKS: REQ-SIM-030
fn trace_file(name: &str) -> std::path::PathBuf {
    std::env::temp_dir().join(format!("board-card-trace-{}-{name}", std::process::id()))
}

/// Trace the card from now on.
// TRLC-LINKS: REQ-SIM-018
fn trace(r: &mut Rig, p: &std::path::Path, why: Option<&'static str>) {
    let h = r.h();
    h.emmc.as_mut().unwrap().account_reads(Some("other"));
    h.emmc_faults.trace = Some(CardTrace::create(p, why).unwrap());
}

/// End the trace of the card; its lines (without the head) and why it is not complete.
// TRLC-LINKS: REQ-SIM-030
fn traced(r: &mut Rig, p: &std::path::Path) -> (Vec<String>, Option<&'static str>) {
    r.h().account_card(0);
    let t = r.h().emmc_faults.trace.take().unwrap();
    let (n, lost) = t.finish().unwrap();
    let text = std::fs::read_to_string(p).unwrap();
    std::fs::remove_file(p).unwrap();
    let mut l: Vec<_> = text.lines().map(str::to_string).collect();
    assert_eq!(l.remove(0), "emmc-trace 2 kinds=host,loader,sim");
    let end = l.last().is_some_and(|e| e.starts_with("end "));
    assert_eq!(end, lost.is_none());
    if end {
        assert_eq!(l.pop().unwrap(), format!("end commands={n}"));
    }
    assert_eq!(l.len() as u64, n);
    (l, lost)
}

// TRLC-LINKS: REQ-SIM-030, REQ-SIM-042
/// The loader's reads are in the trace: a header, and an image; one that fails says so.
#[test]
fn the_trace_has_the_loaders_reads() {
    let p = trace_file("loader");
    let [hdr0, hdr1] = [0, 1].map(|n| u64::from(crate::storage::partition(n).unwrap().0));
    let mut h = bare();
    let mut e = card_with_copies();
    e.set_read_errors(&[devices::emmc::ReadError {
        first: hdr0 + 1,
        count: 1,
        heal: false,
        kind: devices::emmc::ReadErrorKind::Timeout,
    }])
    .unwrap();
    e.account_reads(Some("other"));
    h.emmc = Some(e);
    let m = HostModel {
        loader: Some(LoaderModel::parse("fallback=on").unwrap()),
        ..restarting("", "")
    };
    h.set_model(m, None);
    h.emmc_faults.trace = Some(CardTrace::create(&p, None).unwrap());
    h.start_by_loader();
    let mut r = Rig::of(h);
    r.run(5);
    assert_eq!(r.word(COUNT), 2);
    let (l, lost) = traced(&mut r, &p);
    let mut sector = vec![0; 512];
    let e = r.h().emmc.as_mut().unwrap();
    let st = e.store(Partition::User).unwrap();
    st.read(hdr1 * 512, &mut sector);
    let mine: Vec<_> = l
        .iter()
        .filter_map(|l| Some(l.split_once(" LOADER ")?.1))
        .collect();
    assert_eq!((mine.len(), lost), (4, None), "{l:?}");
    assert!(mine[0].starts_with(&format!("{hdr0:#x} 1 ok ")));
    let at = format!("{:#x} ", hdr0 + 1);
    assert!(mine[1].starts_with(&at) && mine[1].ends_with(" failed -"));
    let hash = fnv1a(0, &sector);
    assert_eq!(mine[2], format!("{hdr1:#x} 1 ok {hash:016x}"));
    let at = format!("{:#x} ", hdr1 + 1);
    assert!(mine[3].starts_with(&at) && mine[3].contains(" ok "));
}

// TRLC-LINKS: REQ-SIM-018, REQ-SIM-042
/// Every read and write is in the trace with its command, whatever area it is of and whatever
/// commands come between its blocks; a failed block has a mark.
#[test]
fn the_trace_is_complete() {
    let p = trace_file("host");
    let (mut r, t) = card_rig(&["read-crc 0x21", "write-crc 9"]);
    trace(&mut r, &p, None);
    let ms = PS_PER_MS;
    r.card(|c| {
        let mut b = [0; 512];
        c.command(t, 8, 0);
        c.read_data(t, &mut b).unwrap();
        // a status between the blocks of an open read
        c.command(t, 18, 0x20);
        c.read_data(t, &mut b).unwrap();
        c.command(t, 13, 1 << 16);
        assert!(c.read_data(t, &mut b).is_err());
        c.read_data(t, &mut b).unwrap();
        c.block_lost(t, None);
        c.command(t, 12, 0);
        c.command(t, 24, 9);
        assert!(c.write_data(t, &[1; 512]).is_err());
        c.command(t, 12, 0);
        c.command(t + ms, 24, 10);
        c.write_data(t + ms, &[1; 512]).unwrap();
        c.command(t + 100 * ms, 24, 11);
        c.block_lost(t + 100 * ms, Some(&[1; 512]));
        c.command(t + 100 * ms, 12, 0);
        for part in [1, 2, 3] {
            let t = t + 200 * ms * part;
            c.command(t, 6, 0x03B3_0000 | (part as u32) << 8);
            c.command(t + 100 * ms, 23, 1);
            c.command(t + 100 * ms, 18, 0);
            c.read_data(t + 100 * ms, &mut b).unwrap();
        }
    });
    let (l, lost) = traced(&mut r, &p);
    assert_eq!(lost, None);
    // the lines of a command, without the time and the response
    let of = |cmd: &str| -> Vec<String> {
        let mine = l.iter().map(|l| l.split_once(' ').unwrap().1);
        mine.filter(|l| l.starts_with(cmd))
            .map(|l| {
                let w: Vec<_> = l.split(' ').collect();
                [&w[1..3], &w[4..]].concat().join(" ")
            })
            .collect()
    };
    let hash = |d: &[u8]| format!("{:016x}", fnv1a(0, d));
    let (zero, one) = (hash(&[0; 512]), hash(&[1; 512]));
    assert_eq!(of("CMD8 ").len(), 1);
    assert!(of("CMD8 ")[0].starts_with("0x00000000 1 "));
    assert_eq!(
        of("CMD18 "),
        [
            format!("0x00000020 3 {zero} failed=2 first=1"),
            format!("0x00000000 1 {zero} area=boot1"),
            format!("0x00000000 1 {zero} area=boot2"),
            format!("0x00000000 1 {zero} area=rpmb"),
        ]
    );
    assert_eq!(of("CMD13 "), ["0x00010000 0 -"]);
    assert_eq!(
        of("CMD24 "),
        [
            "0x00000009 1 - failed=1 first=0".to_string(),
            format!("0x0000000a 1 {one}"),
            "0x0000000b 1 - failed=1 first=0".to_string(),
        ]
    );
    let at = |c: &str| l.iter().position(|l| l.contains(c)).unwrap();
    assert!(at("CMD18 ") < at("CMD13 ") && at("CMD13 ") < at("CMD12 "));
}

// TRLC-LINKS: REQ-SIM-018, REQ-SIM-042
/// Injected failures of all reads and writes, and the block at a power cut, have the mark too.
#[test]
fn the_trace_marks_every_failure() {
    let p = trace_file("failures");
    let (mut r, t) = card_rig(&[]);
    trace(&mut r, &p, None);
    let write = |c: &mut dyn SdCard| {
        c.command(t, 24, 3);
        let _ = c.write_data(t, &[1; 512]);
        c.command(t, 12, 0);
    };
    r.h().emmc_faults.fail_writes = true;
    r.card(write);
    r.h().emmc_faults.fail_reads = true;
    r.card(|c| {
        c.command(t, 17, 3);
        assert!(c.read_data(t, &mut [0; 512]).is_err());
    });
    let h = r.h();
    h.emmc_faults.fail_writes = false;
    h.emmc_faults.cut_at = Some(h.emmc_blocks_written);
    r.card(write);
    let (l, lost) = traced(&mut r, &p);
    assert_eq!(lost, None);
    let data: Vec<_> = l.iter().filter(|l| l.contains("failed=")).collect();
    assert_eq!(data.len(), 3, "{l:#?}");
    assert!(data.iter().all(|l| l.ends_with(" - failed=1 first=0")));
}

// TRLC-LINKS: REQ-SIM-020, REQ-SIM-042
/// There is no limit to the number of commands; a trace that lacks something has no last line;
/// a copy of the chip that goes on takes back what another one wrote.
#[test]
fn the_trace_says_when_it_is_not_complete() {
    let p = trace_file("limits");
    let (mut r, t) = card_rig(&[]);
    trace(&mut r, &p, Some("begun late"));
    assert_eq!(traced(&mut r, &p), (vec![], Some("begun late")));
    // the block of a command from before the trace
    r.card(|c| c.command(t, 18, 0));
    trace(&mut r, &p, None);
    r.card(|c| c.read_data(t, &mut [0; 512]).unwrap());
    assert!(traced(&mut r, &p).1.is_some());
    // more commands within an open read than are held back, without and with a block after them
    for more in [false, true] {
        trace(&mut r, &p, None);
        r.card(|c| {
            c.command(t, 12, 0);
            c.command(t, 18, 0);
            for _ in 0..10_000 {
                status(c, t);
            }
            if more {
                c.read_data(t, &mut [0; 512]).unwrap();
            }
        });
        let (l, lost) = traced(&mut r, &p);
        assert_eq!((l.len(), lost.is_some()), (10_002, more));
    }
    trace(&mut r, &p, None);
    r.card(|c| status(c, t));
    let old = r.h().emmc_faults.trace.clone().unwrap();
    r.card(|c| assert!((0..1000).all(|_| status(c, t) != 0)));
    old.rewind();
    r.h().emmc_faults.trace = Some(old);
    r.card(|c| c.command(t, 12, 0));
    let (l, lost) = traced(&mut r, &p);
    assert_eq!((l.len(), lost), (2, None), "{l:?}");
}

// TRLC-LINKS: REQ-SIM-042
/// A read of the card's store is in the trace whoever made it: the simulator's own as such, and
/// one by the card that no command explains takes the last line away.
#[test]
fn no_reader_of_the_card_is_forgotten() {
    let p = trace_file("readers");
    let (mut r, t) = card_rig(&[]);
    trace(&mut r, &p, None);
    let e = r.h().emmc.as_mut().unwrap();
    let boot = e.store(Partition::Boot2).unwrap();
    boot.read(512, &mut [0; 1024]);
    r.card(|c| c.command(t, 18, 0));
    r.h()
        .emmc
        .as_mut()
        .unwrap()
        .store(Partition::User)
        .unwrap()
        .read(0, &mut [0; 512]);
    r.card(|c| c.read_data(t, &mut [0; 512]).unwrap());
    let (l, lost) = traced(&mut r, &p);
    assert_eq!((l.len(), lost), (3, None), "{l:?}");
    assert!(l[0].ends_with(" SIM 0x1 2 ok - what=other area=boot2"));
    assert!(l[1].contains(" CMD18 0x00000000 1 "));
    assert!(l[2].ends_with(" SIM 0x0 1 ok - what=other"));
    trace(&mut r, &p, None);
    let e = r.h().emmc.as_mut().unwrap();
    e.read_sectors(t, 0, &mut [0; 512]).unwrap();
    assert!(traced(&mut r, &p).1.is_some());
}

// TRLC-LINKS: REQ-SIM-018
/// Faults at chosen blocks and commands, as the host's controller sees them, and what the
/// array holds afterwards.
#[test]
fn card_faults() {
    use devices::emmc::ST_ERROR;
    use sim_core::sd::{SdDataError as E, SdResponse, BUSY_FOREVER};
    let ms = PS_PER_MS;
    // (fault, result, error status after it, stored)
    for (f, res, st, stored) in [
        ("write-crc 5", Err(E::Crc), false, false),
        ("write-crc-stored 5", Err(E::Crc), false, true),
        ("program-stored 5", Ok(()), true, true),
        ("program 5", Ok(()), true, false),
        ("stuck-write any", Ok(()), false, true),
    ] {
        let (mut r, t) = card_rig(&[f]);
        let (w, s) = r.card(|c| {
            c.command(t, 24, 5);
            let w = c.write_data(t, &[7; 512]);
            if w == Err(E::Crc) {
                c.command(t, 12, 0);
            }
            (w, status(c, t + 500 * ms))
        });
        assert_eq!(w.map(|_| ()), res, "{f}");
        assert_eq!(s & ST_ERROR != 0, st, "{f}");
        let busy = f.starts_with("stuck");
        assert_eq!((w == Ok(BUSY_FOREVER), (s >> 9) & 0xF == 7), (busy, busy));
        let mut b = [0; 512];
        let e = r.h().emmc.as_mut().unwrap();
        e.store(Partition::User).unwrap().read(5 * 512, &mut b);
        assert_eq!(b == [7; 512], stored, "{f}");
        assert_eq!(
            r.has(&format!(
                "card fault: {} at lba=0x5",
                f.split(' ').next().unwrap()
            )),
            1,
            "{f}"
        );
        if busy {
            r.run(1);
            assert!(sdmmc_busy(&mut r), "DAT0 at the controller");
            r.h().scripted_reset(ScriptedReset::Watchdog).unwrap();
            r.run(1);
            assert!(sdmmc_busy(&mut r), "a chip reset does not reset the card");
            r.h().power_cycle(0, false);
            r.run(1);
            assert!(!sdmmc_busy(&mut r));
        }
    }
    let (mut r, t) = card_rig(&[
        "read-crc any:2",
        "silent any:2",
        "answer cmd13",
        "lost cmd13:2",
    ]);
    r.card(|c| {
        c.command(t, 18, 0);
        let mut b = [0; 512];
        assert_eq!(c.read_data(t, &mut b), Ok(()));
        assert_eq!(c.read_data(t, &mut b), Err(E::Crc));
        assert_eq!(c.read_data(t, &mut b), Err(E::Timeout));
        c.command(t, 12, 0);
        assert!(!c.command(t, 13, 1 << 16).crc_ok);
        assert_eq!(c.command(t, 13, 1 << 16).resp, SdResponse::None);
        assert_eq!((status(c, t) >> 9) & 0xF, 4);
    });
}

/// STATUS.DATA_BUSY of the SD/MMC controller (UM10503 Table 373).
// TRLC-LINKS: REQ-SIM-018
fn sdmmc_busy(r: &mut Rig) -> bool {
    let h = r.h();
    let a = Access::m4(h.chip.now());
    let mut e = lpc43xx::chip::NoExt;
    h.chip.read(&a, (0x4000_4048, 4), (&mut e, &mut h.mem)) >> 9 & 1 != 0
}

// TRLC-LINKS: REQ-SIM-018
/// Bus modes that do not work: transfers fail there and only there.
#[test]
fn card_fails_in_a_bus_mode() {
    let (mut r, t) = card_rig(&[]);
    let modes = devices::emmc_fault::BusModes::parse("8bit,hs").unwrap();
    r.h().emmc.as_mut().unwrap().set_failing_modes(modes);
    let mut read = |t: Ps, switch: u32| {
        r.card(|c| {
            c.command(t, 6, 0x0300_0000 | switch);
            let t = t + 100 * PS_PER_MS;
            c.command(t, 17, 0);
            let x = c.read_data(t, &mut [0; 512]).is_ok();
            c.command(t, 12, 0);
            x
        })
    };
    let s = 1000 * PS_PER_MS;
    assert!(read(t, 183 << 16 | 1 << 8), "4 bits");
    assert!(!read(t + s, 183 << 16 | 2 << 8), "8 bits");
    assert!(read(t + 2 * s, 183 << 16), "1 bit");
    assert!(!read(t + 3 * s, 185 << 16 | 1 << 8), "high speed");
    assert_eq!(r.has("card fault: data CRC error, 8-bit bus"), 1);
    assert_eq!(r.has("card fault: data CRC error, high speed"), 1);
}

// ---- records

// TRLC-LINKS: REQ-SIM-021, REQ-SIM-041
/// Every access of both cores to a range is logged with its value, in order, also those of a poll
/// loop, and nothing else is.
#[test]
fn accesses_to_a_range_are_logged_with_values() {
    const PC_1: u32 = 0x4008_6604;
    let m4 = program()
        .load(PC_1 + 8)
        .store(PC_1, 0x54)
        .raw(&[0x7802]) // ldrb r2,[r0]
        .lit(0, ENDPTPRIME)
        .lit(2, 50)
        .raw(&[0x6803, 0x3A01, 0xD1FC]) // 1: ldr r3,[r0]; subs r2,#1; bne 1b
        .store(0x4004_3404, 0x2000_0000) // M0APPMEMMAP
        .store(0x4005_3104, 0) // release
        .load(PC_1 + 4);
    let mut img = m4.hang().image(0x1000_0000);
    let m0 = Asm::default().load(PC_1).hang();
    img.segments.extend(m0.image(0x2000_0000).segments);
    let mut h = bare();
    h.set_model(bad(&["0x40086608=fault"]), Some(img));
    h.start_by_loader();
    h.record(true, None);
    let ranges = ["0x40086604+5", "0x400061B0"];
    h.log.ranges = ranges.map(|r| peripheral_range(r).unwrap()).to_vec();
    let mut r = Rig::of(h);
    r.run(3);
    let log = r.h().log.access.take().unwrap();
    assert!(log[0].1.starts_with("range m4 pc=0x100000"), "{log:?}");
    let of = |core: &str| -> Vec<&str> {
        let core = format!("range {core} ");
        let lines = log.iter().filter(|l| l.1.starts_with(&core));
        lines.map(|l| l.1.split_once(" addr=").unwrap().1).collect()
    };
    let mut want = vec![
        "0x40086604 bytes=4 write value=0x54",
        "0x40086604 bytes=1 read value=0x54",
    ];
    want.extend(["0x400061b0 bytes=4 read value=0x0"; 50]);
    want.push("0x40086608 bytes=4 read value=none (bus fault)");
    assert_eq!(of("m4"), want);
    assert_eq!(of("m0"), ["0x40086604 bytes=4 read value=0x54"]);
    assert_eq!(log.len(), want.len() + 1);
}

// TRLC-LINKS: REQ-SIM-041
/// The access log has the card's writes with their area, EXT_CSD changes, and the SPIFI, OTP
/// and EEPROM accesses of the cores and the GPDMA.
#[test]
fn accesses_to_nonvolatile_memory_are_logged() {
    let p = program()
        .load(0x4000_3000)
        .store(0x4004_5010, 0)
        .load(0x4000_E000)
        .store(0x4005_1000 + 0x440, 1) // GPDMA clock on
        .store(0x4000_2030, 1) // CONFIG: enable
        .store(0x4000_2100, 0x4000_3000) // C0SRCADDR: SPIFI
        .store(0x4000_2104, 0x1000_C000)
        .store(0x4000_210C, 1 | 2 << 18 | 2 << 21 | 1 << 24) // one word, source by master 1
        .store(0x4000_2110, 1)
        .hang();
    let mut h = bare();
    h.chip.diag().set_strict(false);
    h.set_model(HostModel::default(), Some(p.image(0x1000_0000)));
    h.start_by_loader();
    h.record(true, None);
    h.emmc = Some(card_with_copies());
    let mut r = Rig::of(h);
    r.run(5);
    r.card(|c| {
        let t = 10 * PS_PER_MS;
        c.command(t, 0, 0);
        for k in 0..100 {
            c.command(t + k * PS_PER_MS, 1, 0x40FF_8080);
        }
        let t = 200 * PS_PER_MS;
        c.command(t, 2, 0);
        c.command(t, 3, 1 << 16);
        c.command(t, 7, 1 << 16);
        c.command(t, 6, 0x03B3_0100); // PARTITION_CONFIG: boot 1
        c.command(t + 100 * PS_PER_MS, 24, 2);
        c.write_data(t + 100 * PS_PER_MS, &[1; 512]).unwrap();
        c.command(t + 200 * PS_PER_MS, 17, 2);
        c.read_data(t + 200 * PS_PER_MS, &mut [0; 512]).unwrap();
    });
    r.run(1);
    let log = r.h().log.access.clone().unwrap();
    for want in [
        "spifi m4 pc=0x100000",
        "otp m4 pc=",
        "eeprom m4 pc=",
        "spifi dma addr=0x40003000 bytes=4 read",
        "card cmd6 arg=0x03b30100",
        "card write seq=1 area=boot1 lba=0x2",
        "card read area=boot1 lba=0x2",
    ] {
        assert!(
            log.iter().any(|l| l.1.starts_with(want)),
            "{want}: {log:#?}"
        );
    }
}

/// The SCU's register of pin `name`.
// TRLC-LINKS: REQ-SIM-041
fn sfs(name: &str) -> u32 {
    let id = pins::pin(name).unwrap();
    0x4008_6000 + u32::from(pins::def(id).scu_off)
}

/// GPIO port `n`'s DIR, SET and CLR (UM10503 Tables 258, 262, 263).
// TRLC-LINKS: REQ-SIM-041
fn gpio(n: u32) -> [u32; 3] {
    [0x2000, 0x2200, 0x2280].map(|r| 0x400F_4000 + r + 4 * n)
}

impl Asm {
    /// The GPDMA writes the word `v` to `to` (channel 0, destination by AHB master 1).
    // TRLC-LINKS: REQ-SIM-041
    fn dma(self, to: u32, v: u32) -> Self {
        self.store(0x4005_1000 + 0x440, 1) // its clock on
            .store(0x4000_2030, 1) // CONFIG: enable
            .store(0x1000_C000, v)
            .store(0x4000_2100, 0x1000_C000)
            .store(0x4000_2104, to)
            .store(0x4000_210C, 1 | 2 << 18 | 2 << 21 | 1 << 25)
            .store(0x4000_2110, 1)
    }
}

/// `m4` starts and releases an M0 that runs `m0`; what the host recorded with `known` pins.
// TRLC-LINKS: REQ-SIM-008
fn recorded((m4, m0): (Asm, Asm), known: Option<&[&str]>) -> Rig {
    let mut img = m4
        .store(0x4004_3404, 0x2000_0000) // M0APPMEMMAP
        .store(0x4005_3104, 0) // release
        .hang()
        .image(0x1000_0000);
    img.segments.extend(m0.hang().image(0x2000_0000).segments);
    let mut h = bare();
    h.chip.diag().set_strict(false);
    h.set_model(HostModel::default(), Some(img));
    h.start_by_loader();
    let known: Option<Vec<_>> = known.map(|k| k.iter().map(|n| pins::pin(n).unwrap()).collect());
    h.record(true, known.as_deref());
    let mut r = Rig::of(h);
    r.run(5);
    r
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-041
/// Every access of either core to the watchdog is logged, not those of the loader.
#[test]
fn accesses_to_the_watchdog_are_logged() {
    let m4 = program().watchdog().store(WWDT + 0x18, 0x100).load(WWDT);
    let m0 = Asm::default().load(WWDT + 0xC).store(WWDT + 8, 0xAA);
    let mut r = recorded((m4, m0), None);
    let log = r.h().log.access.clone().unwrap();
    let has = |who: &str, what: &str| {
        let of = |t: &str| t.starts_with(&format!("wwdt {who} pc=0x")) && t.ends_with(what);
        log.iter().filter(|l| of(&l.1)).count()
    };
    for (who, what) in [
        ("m4", "addr=0x40080004 bytes=4 write=0xbb8"),
        ("m4", "addr=0x40080000 bytes=4 write=0x3"),
        ("m4", "addr=0x40080008 bytes=4 write=0xaa"),
        ("m4", "addr=0x40080008 bytes=4 write=0x55"),
        ("m4", "addr=0x40080018 bytes=4 write=0x100"),
        ("m4", "addr=0x40080000 bytes=4 read"),
        ("m0", "addr=0x4008000c bytes=4 read"),
        ("m0", "addr=0x40080008 bytes=4 write=0xaa"),
    ] {
        assert_eq!(has(who, what), 1, "{who} {what}: {log:#?}");
    }
    assert_eq!(log.iter().filter(|l| l.1.starts_with("wwdt")).count(), 8);
    let l = "reg=0x40080004:0xB71B00,reg=0x40080000:3,reg=0x40080008:0xAA,reg=0x40080008:0x55";
    let mut h = bare();
    let mut m = restarting("", "");
    m.loader = Some(LoaderModel::parse(l).unwrap());
    h.set_model(m, Some(program().hang().image(0x1000_0000)));
    h.start_by_loader();
    h.record(true, None);
    let mut r = Rig::of(h);
    r.run(5);
    assert_eq!(r.h().log.access, Some(vec![]));
}

// TRLC-LINKS: REQ-SIM-041
/// The way into the panel controller's bootloader shows in the access log: its two lines and its
/// UART, from either core and from the GPDMA. A normal start of the panel is no such entry.
#[test]
fn programming_the_panel_is_logged() {
    let [dir, set, clr] = gpio(7);
    let (isp, reset) = (1 << 15, 1 << 16);
    let lines = |a: Asm| {
        a.store(sfs("PF_1"), 4)
            .store(sfs("PE_15"), 4)
            .store(clr, isp | reset)
            .store(dir, isp | reset)
    };
    let uart = 0x4008_1000;
    let m4 = lines(program()).store(set, reset).store(uart, 0x3F);
    let m0 = Asm::default()
        .store(uart, 0x55)
        .load(uart)
        .load(uart + 0x14);
    let mut r = recorded((m4.dma(uart, 0x41), m0), None);
    let log = r.h().log.access.clone().unwrap();
    for (want, n) in [
        ("panel-reset m4 pc=0x100000", 4),
        ("panel-isp-line m4 pc=0x100000", 3),
        ("panel-isp-entry m4 pc=0x100000", 1),
        ("panel-uart m4 pc=0x100000", 1),
        ("panel-uart m0 pc=0x200000", 2),
        ("panel-uart dma addr=0x40081000 bytes=4 write", 1),
        ("panel-", 12),
    ] {
        let got = log.iter().filter(|l| l.1.starts_with(want)).count();
        assert_eq!(got, n, "{want}: {log:#?}");
    }
    assert_eq!(r.events().len(), 1, "no events: {:?}", r.events());

    let m4 = lines(program()).store(set, isp).store(set, reset);
    let mut r = recorded((m4, Asm::default()), None);
    let log = r.h().log.access.clone().unwrap();
    assert!(log
        .iter()
        .any(|l| l.1.contains("panel-reset") && l.1.contains("level=1")));
    assert!(!log.iter().any(|l| l.1.contains("entry")), "{log:#?}");
}

// TRLC-LINKS: REQ-SIM-110
/// Each write to a pin of unknown role, a SPIFI pin or GPIO0[11] is an event with the core, the
/// instruction and the time; writes to known pins are none.
#[test]
fn writes_to_doubtful_pins_are_events() {
    let [dir0, set0, _] = gpio(0);
    let m4 = program()
        .store(sfs("P2_7"), 0x50) // unknown
        .store(sfs("P3_3"), 3) // SPIFI_SCK
        .store(sfs("PF_9"), 4) // known
        .store(dir0, 1 << 11); // GPIO0[11] drives 0
    let m0 = Asm::default().store(0x400F_5000 + 4 * 11, 1); // W11: GPIO0[11] = 1
    let mut r = recorded((m4.dma(set0, 1 << 11), m0), Some(&["PF_9"]));
    for want in [
        "pin write: kind=unknown pin=P2_7 m4 pc=0x100000",
        "pin write: kind=spifi pin=P3_3 m4 pc=0x100000",
        "pin write: kind=gpio0-11 pin=P1_4 m4 pc=0x100000",
        "pin write: kind=gpio0-11 pin=P1_4 m0 pc=0x200000",
        "pin write: kind=gpio0-11 pin=P1_4 dma addr=0x400f6200 value=0x800",
        "addr=0x4008618c value=0x3 function=SPIFI_SCK level=-",
        "addr=0x400f6000 value=0x800 function=GPIO0[11] level=0",
        "addr=0x400f502c value=0x1 function=GPIO0[11] level=1",
    ] {
        assert_eq!(r.has(want), 1, "{want}: {:#?}", r.events());
    }
    assert_eq!(r.has("pin write"), 5);
    let log = &r.h().log;
    assert_eq!(log.pins.as_ref().unwrap().counts, [1, 1, 3]);
    assert!(log.events.iter().all(|e| e.0 < 5 * PS_PER_MS));
}

// TRLC-LINKS: REQ-SIM-110
/// A run that keeps to known pins, also with registers of a whole port, has no such event; nor
/// has a run without the option.
#[test]
fn a_clean_run_has_no_pin_events() {
    let [dir7, set7, clr7] = gpio(7);
    let bit = 1 << 23; // PF_9
    let clean = || {
        let a = program().store(sfs("PF_9"), 4).store(dir7, bit);
        a.store(set7, bit).store(clr7, bit).store(0x400F_611C, bit)
    };
    let mut r = recorded((clean(), Asm::default()), Some(&["PF_9"]));
    assert_eq!(r.has("pin write"), 0, "{:?}", r.events());
    assert_eq!(r.h().log.pins.as_ref().unwrap().counts, [0; 3]);
    let dirty = clean().store(sfs("P3_3"), 3);
    let mut r = recorded((dirty, Asm::default()), None);
    assert_eq!(r.has("pin write"), 0);
}

/// Carry out a card or core fault as [`crate::helix::HelixBoard::apply`] does.
// TRLC-LINKS: REQ-SIM-018
fn ask(r: &mut Rig, line: &str) {
    use crate::script::{Action, EmmcFault as F};
    let mut steps = crate::script::parse(&format!("0 {line}")).unwrap();
    let a = steps.remove(0).action;
    let h = r.h();
    let mut done = true;
    match &a {
        Action::Emmc(F::Sector(f)) => h.emmc.as_mut().unwrap().inject(*f).unwrap(),
        Action::Emmc(F::FailReads(on)) => h.emmc_faults.fail_reads = *on,
        Action::Emmc(F::FailsIn(m)) => h.emmc.as_mut().unwrap().set_failing_modes(*m),
        Action::Emmc(F::CutAfterWrites(n)) => {
            h.emmc_faults.cut_at = Some(h.emmc_blocks_written + n);
        }
        _ => done = h.inject_core_fault(false, CoreFault::Hang).is_ok(),
    }
    h.note_injection(&a, done);
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-118
/// Every fault that was asked for is accounted for: those that struck, those that struck less
/// often than asked, and those that never did.
#[test]
fn faults_that_never_strike_are_known() {
    let (mut r, t) = card_rig(&[]);
    for line in [
        "emmc fault read-crc any 3",
        "emmc fault write-crc 7",
        "emmc fault lost cmd13",
        "core m0 hang",
        "emmc cut-after-writes 9",
        "emmc fails-in hs",
        "emmc fail-reads on",
        "emmc fail-reads off",
    ] {
        ask(&mut r, line);
    }
    let read = |c: &mut dyn SdCard| {
        c.command(t, 17, 0);
        c.read_data(t, &mut [0; 512]).is_err()
    };
    r.card(|c| {
        assert!(read(c));
        assert_eq!(status(c, t), 0, "lost");
        assert!(read(c));
    });
    let count = |r: &mut Rig| {
        let all = r.h().outcomes().into_iter();
        all.map(|o| (o.what, o.struck, o.asked)).collect::<Vec<_>>()
    };
    assert_eq!(
        count(&mut r)[0],
        ("card fault read-crc at any lba".into(), 2, 3)
    );
    ask(&mut r, "emmc fail-reads on");
    r.card(|c| {
        assert!(read(c));
        assert!(read(c));
    });
    let want = [
        ("card fault read-crc at any lba", 3, 3),
        ("card fault write-crc at lba=0x7", 0, 1),
        ("card fault lost at cmd13", 1, 1),
        ("host Core(false, Hang)", 0, 1),
        ("card CutAfterWrites(9)", 0, 1),
        (
            "card FailsIn(BusModes { four_bits: false, eight_bits: false, high_speed: true })",
            0,
            1,
        ),
        ("card FailReads(true)", 0, 1),
        ("card FailReads(true)", 1, 1),
    ];
    let want = want.map(|(w, n, of)| (w.to_string(), n, of));
    assert_eq!(count(&mut r), want);
    assert_eq!(r.has("card fault: fail-reads"), 1);
}

// TRLC-LINKS: REQ-SIM-042
/// The machine state at the start of an image: two starts from power-on differ in nothing but
/// the head, the cycle counts and USB's 1 ms timer, a changed register shows up. Recording at an address.
#[test]
fn machine_state_at_a_start() {
    let m = HostModel {
        dump_starts: true,
        dump_pcs: vec![0x1000_0000 + 0x40],
        ..restarting("", "")
    };
    let mut r = Rig::new(program().hang(), m);
    r.run(3);
    r.h().power_cycle(0, false);
    r.run(3);
    r.h().chip.p.wwdt.force_wdtof(true);
    r.h().inject_core_fault(true, CoreFault::HardFault).unwrap();
    r.run(1);
    let d = std::mem::take(&mut r.h().dumps);
    assert_eq!(d.len(), 3);
    let body = |s: &str| -> Vec<String> {
        s.lines()
            .skip(2)
            // 0x4000_61A4: OTGSC has a 1 ms toggle
            .filter(|l| {
                !["cycles", "cyc", "last:", "instret", "0x400061a4"]
                    .iter()
                    .any(|k| l.contains(k))
            })
            .map(String::from)
            .collect()
    };
    let (a, b, c) = (body(&d[0].1), body(&d[1].1), body(&d[2].1));
    let diff: Vec<_> = a.iter().zip(&b).filter(|(x, y)| x != y).collect();
    assert!(diff.is_empty() && a.len() == b.len(), "{diff:#?}");
    assert!(a.contains(&"wwdt wdtof 0".to_string()));
    assert!(c.contains(&"wwdt wdtof 1".to_string()));
    assert!(d[2].1.starts_with("machine state: m4 at 0x10000040"));
}

// ---- the backup registers count the starts

mod counted {
    use super::*;
    const REGFILE: u32 = 0x4004_1000;
    const COUNTER: u32 = REGFILE;
    const NOTE: u32 = REGFILE + 4;
    const CORE_RST: u32 = 1;
    const WDEN: u32 = 1;

    /// Adds one to COUNTER, writes the word at NOTE there again from local SRAM, then writes `value` to `reg`.
    // TRLC-LINKS: REQ-SIM-016
    fn image((reg, value): (u32, u32)) -> LoadImage {
        let code: [u16; 14] = [
            0x4806, // ldr r0, =COUNTER
            0x6801, // ldr r1, [r0]
            0x3101, // adds r1, #1
            0x6001, // str r1, [r0]
            0x4A05, // ldr r2, =SRAM
            0x6813, // ldr r3, [r2]
            0x6043, // str r3, [r0, #4]
            0x6011, // str r1, [r2]
            0x4804, // ldr r0, =reg
            0x4905, // ldr r1, =value
            0x6001, // str r1, [r0]
            0xE7FE, // b .
            0xBF00, 0xBF00,
        ];
        let words = [COUNTER, 0x1008_1000, reg, value];
        let bytes = code.iter().flat_map(|h| h.to_le_bytes());
        LoadImage {
            segments: vec![Segment {
                addr: 0x1000_0000,
                data: bytes
                    .chain(words.iter().flat_map(|w| w.to_le_bytes()))
                    .collect(),
            }],
            entry: 0x1000_0001,
            sp: None,
        }
    }

    const CHIP: (u32, u32) = (0x4005_3100, CORE_RST);
    /// No reset by the program: the watchdog does it once, while the core sleeps.
    const NONE: (u32, u32) = (REGFILE + 8, 0);
    const WDRESET: u32 = 2;
    const CORE_ONLY: (u32, u32) = (0xE000_ED0C, 0x05FA_0004);

    /// Starts that ran, the word that the last one found in local SRAM, and the watchdog's mode register.
    // TRLC-LINKS: REQ-SIM-016
    fn run(reset: (u32, u32), left: u32, loses: &str) -> [u32; 4] {
        let m4 = Armv7mCore::new(crate::assemble::m4_config());
        let m0 = Armv7mCore::new(crate::assemble::m0_config());
        let chip = Lpc4350::new(ExtClocks::default());
        let mut h = HostChip::new(chip, (m4, m0), 1 << 20);
        let image = image(reset);
        h.set_model(
            HostModel {
                reset: Some(ResetModel::parse(left, loses, "").unwrap()),
                ..Default::default()
            },
            Some(image.clone()),
        );
        h.load_resident(&image, 0x1000_1000).unwrap();
        h.note_resident_start();
        h.poke(&[(0x1008_1000, 77), (WWDT, WDEN)]);
        if reset == NONE {
            let feed = [0xAA, 0x55].map(|v| (WWDT + 8, v));
            h.poke(&[(WWDT, WDEN | WDRESET), feed[0], feed[1]]);
        }
        let mut b = Board::new();
        let id = b.add(Box::new(h));
        b.run_until(200_000 * PS_PER_US);
        let h: &mut HostChip<Armv7mCore> = b.get_mut(id).unwrap();
        let is_stopped = h.s4 == CoreState::Stopped(CoreStop::ResetRequested);
        assert_eq!(is_stopped, reset != NONE);
        let mut word = |addr| {
            let a = Access::m4(h.chip.now());
            let bus = (&mut lpc43xx::chip::NoExt as &mut _, &mut h.mem as &mut _);
            h.chip.read(&a, (addr, 4), bus)
        };
        let words = [word(COUNTER), word(NOTE), word(WWDT) & WDEN];
        [words[0], words[1], words[2], h.restarts()]
    }

    /// The image starts as often as asked for; what is not lost is still there.
    #[test]
    // TRLC-LINKS: REQ-SIM-117
    fn the_image_starts_again() {
        assert_eq!(run(CHIP, 0, "")[..2], [1, 77]);
        assert_eq!(run(CHIP, 3, ""), [4, 3, 0, 3]);
    }

    /// What is lost is gone at every start.
    #[test]
    // TRLC-LINKS: REQ-SIM-117
    fn a_start_loses_what_the_reset_clears() {
        assert_eq!(run(CHIP, 3, "backup-registers")[..2], [1, 1]);
        assert_eq!(run(CHIP, 3, "local-sram")[..2], [4, 0xA5A5_A5A5]);
        assert_eq!(run(CHIP, 3, "local-sram,backup-registers")[0], 1);
    }

    /// A reset by the processor leaves the watchdog as it was; one of the whole chip stops it.
    #[test]
    // TRLC-LINKS: REQ-SIM-117
    fn only_a_reset_of_the_chip_stops_the_watchdog() {
        assert_eq!(run(CORE_ONLY, 1, "")[2..], [WDEN, 1]);
        assert_eq!(run(CHIP, 1, "")[2..], [0, 1]);
    }

    #[test]
    // TRLC-LINKS: REQ-SIM-117
    fn a_core_that_slept_starts_again() {
        assert_eq!(run(NONE, 5, ""), [2, 1, 0, 1]);
    }

    #[test]
    // TRLC-LINKS: REQ-SIM-117
    fn an_unknown_loss_is_an_error() {
        assert!(Loses::parse("watchdog-flag,ram").is_err());
        let all = Loses::parse("watchdog-flag,backup-registers,local-sram").unwrap();
        assert!(all.watchdog_flag && all.backup_registers && all.local_sram);
        assert_eq!(Loses::parse(""), Ok(Loses::default()));
    }
}
