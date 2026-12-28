// ENGMODEL-OWNER-UNIT: FU-CLI
//! The end of a run: output files (audio, MIDI, eMMC, traces, profiles, logs, snapshots, LCD)
//! and the run report on stderr (REQ-SIM-080).

use crate::run::{DspProf, HostProf, PcCounts, Session};
use crate::{save_sparse, screenshot, write_time_file, Host, R};
use board::audio::write_wav;
use board::helix::HelixBoard;
use sim_core::{Ps, PS_PER_S};
use std::io::Write;
use std::path::Path;

// ENGMODEL-LINKS: DO-UNIMPL-REPORT
// TRLC-LINKS: REQ-SIM-080
/// Run report lines: unmodelled or misused hardware the firmware touched (chip diagnostics),
/// bus faults, and board notes (shorts, unrouted ports).
pub(crate) fn diagnostics(hb: &HelixBoard) -> Vec<String> {
    let mut v = Vec::new();
    if let Some(h) = hb.board.get::<Host>(hb.ids.host) {
        for n in h.chip.diag().snapshot() {
            v.push(format!(
                "lpc43xx {:?} {} {}: {}",
                n.sev, n.at, n.block, n.msg
            ));
        }
        for f in &h.faults {
            v.push(format!("host bus fault {f:?}"));
        }
    }
    for n in hb.notes() {
        v.push(format!("board {} ps: {}", n.at, n.msg));
    }
    v
}

// TRLC-LINKS: REQ-SIM-080
/// Seconds with 6 decimals.
fn secs(t: Ps) -> String {
    format!("{:.6}", t as f64 / PS_PER_S as f64)
}

// TRLC-LINKS: REQ-SIM-080
/// Report line for firmware accesses to the host boot ROM, whose contents the simulator does
/// not have (they read as zeros, writes change nothing): a result that depends on them is not
/// evidence (REQ-SIM-080). Always printed, in a fixed form for tools:
/// `rom: host boot ROM (not modelled) reads=N writes=M first_read=F first_write=F last_read=F`,
/// where F is `-` or `SECONDS:MASTER:ADDRESS`.
pub(crate) fn rom_use_line(r: &board::host::RomUse) -> String {
    // TRLC-LINKS: REQ-SIM-080
    fn at<M: std::fmt::Debug>(f: Option<(Ps, M, u32)>) -> String {
        f.map_or("-".to_string(), |(t, m, a)| {
            format!("{:.6}:{m:?}:{a:#010x}", t as f64 / PS_PER_S as f64)
        })
    }
    format!(
        "rom: host boot ROM (not modelled) reads={} writes={} first_read={} first_write={} last_read={}",
        r.reads,
        r.writes,
        at(r.first_read),
        at(r.first_write),
        at(r.last_read)
    )
}

// TRLC-LINKS: REQ-SIM-080
/// Report lines for the boot-ROM reads by site, always printed after the `rom:` line, in order
/// of first use: one `rom_read: master=M pc=0xPC addr=0xCPU phys=0xROM count=N first=S last=S`
/// per (master, instruction address, core address, ROM address), pc 0 for an access not made
/// by an instruction (S in seconds), then `rom_sites=N end` so a cut-off report shows.
pub(crate) fn rom_site_lines(r: &board::host::RomUse) -> Vec<String> {
    let mut v: Vec<String> = r
        .sites
        .iter()
        .map(|x| {
            format!(
                "rom_read: master={:?} pc={:#010x} addr={:#010x} phys={:#010x} count={} first={} last={}",
                x.master,
                x.pc,
                x.addr,
                x.phys,
                x.count,
                secs(x.first),
                secs(x.last)
            )
        })
        .collect();
    v.push(format!("rom_sites={} end", r.sites.len()));
    v
}

/// What groups identity-device transactions into a site: (master and pc of the START,
/// command, address, length, outcome).
type IdentKey = (
    Option<(board::host::Master, u32)>,
    Option<u8>,
    Option<u8>,
    u32,
    board::ident::TxnOutcome,
);

/// A site: its key, count, first and last start.
type IdentSite = (IdentKey, u64, Ps, Ps);

// TRLC-LINKS: REQ-SIM-080
/// The transactions grouped by site, in order of first use; the START of each is attributed
/// to the last core write that drove the data line `sda` low before it.
fn ident_sites(
    d: &board::ident::IdentDevice,
    drivers: &[board::host::PinDriver],
    sda: Option<u16>,
) -> Vec<IdentSite> {
    let mut sites: Vec<IdentSite> = Vec::new();
    for t in &d.txns {
        let by = drivers
            .iter()
            .rev()
            .find(|p| Some(p.pin) == sda && p.at <= t.start && p.drive == Some(false))
            .and_then(|p| p.by);
        let k: IdentKey = (by, t.cmd, t.addr, t.len, t.outcome);
        match sites.iter_mut().find(|s| s.0 == k) {
            Some(s) => {
                s.1 += 1;
                s.3 = t.start;
            }
            None => sites.push((k, 1, t.start, t.start)),
        }
    }
    sites
}

// TRLC-LINKS: REQ-SIM-080
/// One `ident_site:` line.
fn ident_site_line(((by, cmd, addr, len, o), n, first, last): &IdentSite) -> String {
    let hex = |v: Option<u8>| v.map_or("-".to_string(), |b| format!("{b:#04x}"));
    let (m, pc) = by.map_or(("-".to_string(), "-".to_string()), |(m, pc)| {
        (format!("{m:?}"), format!("{pc:#010x}"))
    });
    format!(
        "ident_site: master={m} pc={pc} cmd={} addr={} len={len} outcome={} count={n} first={} last={}",
        hex(*cmd),
        hex(*addr),
        o.name(),
        secs(*first),
        secs(*last)
    )
}

// TRLC-LINKS: REQ-SIM-080
/// Report lines for the identity-device transactions by site, always printed after the
/// `ident:` line, in order of first use: one
/// `ident_site: master=M pc=0xPC cmd=0xCC addr=0xAA len=N outcome=O count=N first=S last=S` per
/// (master, pc, command byte, address byte, data bytes delivered, outcome), then
/// `ident_sites=N end`. master/pc: the core and instruction whose register write drove the
/// data line low for the START (`-` when none was found); cmd/addr `-` when the host sent
/// none. Counts transactions since power-on (kept in snapshots); `dropped=N` is added to
/// the closing line when more than the device keeps were made.
pub(crate) fn ident_site_lines(
    d: &board::ident::IdentDevice,
    drivers: &[board::host::PinDriver],
    sda: Option<u16>,
) -> Vec<String> {
    let sites = ident_sites(d, drivers, sda);
    let mut v: Vec<String> = sites.iter().map(ident_site_line).collect();
    if d.txns_dropped > 0 {
        v.push(format!(
            "ident_sites={} dropped={} end",
            sites.len(),
            d.txns_dropped
        ));
    } else {
        v.push(format!("ident_sites={} end", sites.len()));
    }
    v
}

// TRLC-LINKS: REQ-SIM-080
/// Report line for the identity device, always printed in a fixed form for tools:
/// `ident: reads=N unsupported=M first_unsupported=F`, F = `-` or `SECONDS:CMD:ADDR` (hex; ADDR
/// `ffff` when the command itself was refused). Any unsupported access means the firmware used
/// the device beyond the modelled start-up reads.
pub(crate) fn ident_line(s: &board::ident::IdentStats) -> String {
    let f = s.first_unsupported.map_or("-".to_string(), |(t, c, a)| {
        format!("{:.6}:{c:02x}:{a:04x}", t as f64 / PS_PER_S as f64)
    });
    format!(
        "ident: reads={} unsupported={} first_unsupported={f}",
        s.reads, s.unsupported
    )
}

/// An ELF32 little-endian file, read field by field (out of range reads are `None`).
struct Elf<'a>(&'a [u8]);

impl Elf<'_> {
    // TRLC-LINKS: REQ-SIM-034
    fn u16_(&self, o: usize) -> Option<u16> {
        self.0
            .get(o..o + 2)
            .map(|b| u16::from_le_bytes([b[0], b[1]]))
    }

    // TRLC-LINKS: REQ-SIM-034
    fn u32_(&self, o: usize) -> Option<u32> {
        self.0
            .get(o..o + 4)
            .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }

    // TRLC-LINKS: REQ-SIM-034
    /// The NUL-terminated name at `off` (empty past the end).
    fn name(&self, off: usize) -> String {
        let d = self.0;
        let n = &d[off.min(d.len())..];
        let n = &n[..n.iter().position(|&b| b == 0).unwrap_or(n.len())];
        String::from_utf8_lossy(n).into_owned()
    }

    // TRLC-LINKS: REQ-SIM-034
    /// The STT_FUNC symbols of the symbol table at file offset `off`, `size` bytes, names in
    /// the string table at `stroff`.
    fn symtab_functions(
        &self,
        (off, size, stroff): (usize, usize, usize),
        out: &mut Vec<(u32, u32, String)>,
    ) {
        for k in 0..size / 16 {
            let e = off + k * 16;
            let (Some(nm), Some(val), Some(sz)) =
                (self.u32_(e), self.u32_(e + 4), self.u32_(e + 8))
            else {
                break;
            };
            if self.0.get(e + 12).is_some_and(|i| i & 0xF == 2) {
                out.push((val & !1, sz, self.name(stroff + nm as usize)));
            }
        }
    }
}

// TRLC-LINKS: REQ-SIM-034
/// Function symbols (address without the Thumb bit, size, name) of an ELF32 little-endian
/// file, sorted by address (ELF symbol table, STT_FUNC).
pub(crate) fn elf_functions(d: &[u8]) -> Vec<(u32, u32, String)> {
    let elf = Elf(d);
    let mut out = Vec::new();
    if d.get(0..4) != Some(b"\x7fELF".as_slice()) {
        return out;
    }
    let (Some(shoff), Some(shentsize), Some(shnum)) =
        (elf.u32_(0x20), elf.u16_(0x2E), elf.u16_(0x30))
    else {
        return out;
    };
    let sh = |i: usize, f: usize| elf.u32_(shoff as usize + i * shentsize as usize + f);
    for i in (0..shnum as usize).filter(|&i| sh(i, 4) == Some(2)) {
        // SHT_SYMTAB
        let (Some(off), Some(size), Some(link)) = (sh(i, 0x10), sh(i, 0x14), sh(i, 0x18)) else {
            continue;
        };
        let stroff = sh(link as usize, 0x10).unwrap_or(0) as usize;
        elf.symtab_functions((off as usize, size as usize, stroff), &mut out);
    }
    out.sort();
    out
}

// TRLC-LINKS: REQ-SIM-034
/// The `--host-profile` report section of one core: instructions per function and per PC.
fn host_profile_core(
    core: &str,
    m: &std::collections::HashMap<u32, u64>,
    name: &dyn Fn(u32) -> String,
) -> String {
    let total: u64 = m.values().sum();
    let mut out = format!("== {core}: {total} instructions\n-- per function\n");
    let mut fun: std::collections::HashMap<String, u64> = Default::default();
    for (&pc, &n) in m.iter() {
        *fun.entry(name(pc)).or_default() += n;
    }
    let mut v: Vec<_> = fun.into_iter().collect();
    v.sort_by(|a, b| b.1.cmp(&a.1));
    for (n, c) in v.iter().take(40) {
        out.push_str(&format!(
            "  {c:>12} {:5.1}%  {n}\n",
            100.0 * *c as f64 / total.max(1) as f64
        ));
    }
    out.push_str("-- per PC\n");
    let mut v: Vec<_> = m.iter().collect();
    v.sort_by(|a, b| b.1.cmp(a.1));
    for (pc, c) in v.iter().take(40) {
        out.push_str(&format!("  {c:>12}  {pc:#010x}  {}\n", name(**pc)));
    }
    out
}

// TRLC-LINKS: REQ-SIM-034
/// The `--host-profile` report section of peripheral register reads.
fn host_profile_mmio(hb: &HelixBoard) -> String {
    let mut out = String::new();
    if let Some(h) = hb.board.get::<Host>(hb.ids.host) {
        let mut v: Vec<_> = h.mem.mmio_reads.iter().flatten().collect();
        v.sort_by(|a, b| b.1.cmp(a.1));
        out.push_str("== peripheral register reads (core, address)\n");
        for ((c, a), n) in v.iter().take(40) {
            out.push_str(&format!(
                "  {n:>12}  {}  {a:#010x}\n",
                if *c == 0 { "M4" } else { "M0" }
            ));
        }
    }
    out
}

// TRLC-LINKS: REQ-SIM-034
/// The `--host-profile` file.
fn write_host_profile(
    hb: &HelixBoard,
    hp: &HostProf,
    counts: &[PcCounts; 2],
) -> Result<(), String> {
    let syms = match &hp.elf {
        Some(e) => elf_functions(&std::fs::read(e).map_err(|x| format!("{}: {x}", e.display()))?),
        None => Vec::new(),
    };
    let name = |pc: u32| -> String {
        let pc = pc & !1;
        let i = syms.partition_point(|s| s.0 <= pc);
        match i.checked_sub(1).map(|i| &syms[i]) {
            Some((a, n, name)) if pc < a + n.max(&1) => name.clone(),
            _ => format!("{pc:#010x}"),
        }
    };
    let mut out = String::new();
    for (k, core) in ["M4", "M0"].iter().enumerate() {
        out.push_str(&host_profile_core(core, &counts[k].lock().unwrap(), &name));
    }
    out.push_str(&host_profile_mmio(hb));
    let f = &hp.file;
    std::fs::write(f, out).map_err(|e| format!("{}: {e}", f.display()))?;
    eprintln!("host profile written to {}", f.display());
    Ok(())
}

// TRLC-LINKS: REQ-SIM-034
/// The `--dsp-profile` report of one DSP.
fn dsp_profile_text(p: &DspProf) -> String {
    let Some(p) = &p.prof else {
        return "profile never started\n".into();
    };
    let p = p.lock().unwrap();
    let mut t = p.report(None, 40);
    let mut v: Vec<_> = p.per_pc.iter().collect();
    v.sort_by(|a, b| b.1.total.cmp(&a.1.total));
    t.push_str("\nhot PCs (cycles, instructions, branch, hazard, memory stalls):\n");
    for (pc, c) in v.into_iter().take(60) {
        t.push_str(&format!(
            "  {pc:#08x} {:>12} {:>11} {:>11} {:>10} {:>8}\n",
            c.total, c.insns, c.branch, c.hazard, c.mem
        ));
    }
    t
}

// TRLC-LINKS: REQ-SIM-031
/// REQ-SIM-031: did the host boot the stream given with --dsp*? (spec 03 §3.2 frames)
fn dsp_boot_line(d: usize, (p, bytes): &(std::path::PathBuf, Vec<u8>), got: &[u16]) -> String {
    let want = match board::dsp::boot_frames(bytes) {
        Err(e) => return format!("dsp{}: {}: not a boot stream ({e})", d + 1, p.display()),
        Ok(want) => want,
    };
    let n = want.len().min(got.len());
    match (0..n).find(|&k| want[k] != got[k]) {
        Some(k) => format!(
            "warning: dsp{}: --dsp given but the host booted a different stream (first difference at SPI frame {k} of {})",
            d + 1,
            want.len()
        ),
        None if got.len() < want.len() => format!(
            "dsp{}: the host sent {} of the {} boot frames of {} (no difference so far)",
            d + 1,
            got.len(),
            want.len(),
            p.display()
        ),
        None => format!("dsp{}: booted {} as given", d + 1, p.display()),
    }
}

// TRLC-LINKS: REQ-SIM-034
/// The `--trace-link` file: link-port words of both DSPs in time order.
fn link_trace_text(hb: &HelixBoard) -> (usize, String) {
    let mut all: Vec<(Ps, usize, u8, u32, bool)> = Vec::new();
    for d in 0..2 {
        if let Some(c) = hb.board.get::<board::dsp::DspChip>(hb.ids.dsp[d]) {
            all.extend(
                c.link_log
                    .iter()
                    .flatten()
                    .map(|&(t, lp, w, ok)| (t, d, lp, w, ok)),
            );
        }
    }
    all.sort_by_key(|e| (e.0, e.1));
    let mut out = String::new();
    for (t, d, lp, w, ok) in &all {
        out.push_str(&format!("{t} dsp{}.LP{lp} {w:08x} {}\n", d + 1, *ok as u8));
    }
    (all.len(), out)
}

// TRLC-LINKS: REQ-SIM-042
/// The `--trace-i2s0` file and its summary line.
fn write_i2s0_trace(hb: &HelixBoard, p: &Path) -> Result<(), String> {
    let Some(tap) = hb.board.get::<board::audio::DaiTap>(hb.ids.daitap) else {
        return Ok(());
    };
    let mut out = String::new();
    for (t, d2h, w) in tap.i2s0.trace.iter().flatten() {
        out.push_str(&format!("{t} {}", if *d2h { "d2h" } else { "h2d" }));
        for x in w {
            out.push_str(&format!(" {x:08x}"));
        }
        out.push('\n');
    }
    std::fs::write(p, out).map_err(|e| format!("{}: {e}", p.display()))?;
    eprintln!(
        "i2s0: {} DSP->host frames, {} host->DSP reads ({} found no host frame), DSP pins tx {:?} rx {:?}, logged to {}",
        tap.i2s0.frames,
        tap.i2s0.rx_reads,
        tap.i2s0.rx_empty,
        tap.i2s0.tx_pin,
        tap.i2s0.rx_pin,
        p.display()
    );
    Ok(())
}

// TRLC-LINKS: REQ-SIM-042
/// The `--trace-signals` file: in time order (stable: changes a chip made to a net at the same
/// instant keep their order); the record order follows the board's steps, which differ between
/// runs with different step lengths although the changes are the same.
fn write_signal_trace(hb: &HelixBoard, p: &Path) -> Result<(), String> {
    let mut f = std::io::BufWriter::new(std::fs::File::create(p).map_err(|e| e.to_string())?);
    let mut tr: Vec<&board::cosim::TraceEntry> = hb
        .board
        .fabric
        .trace
        .as_deref()
        .unwrap_or(&[])
        .iter()
        .collect();
    tr.sort_by(|a, b| (a.at, &a.net, &a.from).cmp(&(b.at, &b.net, &b.from)));
    for t in tr {
        let _ = writeln!(f, "{:>16} {:<18} {:<8} {}", t.at, t.net, t.from, t.what);
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-052
/// `FILE: frames from S s: N`, a line for each piece of a recording that has no pause in it. FILE holds the
/// frames of all pieces without the pauses, so that these lines alone tell when a frame was transmitted.
fn piece_lines(file: &str, pieces: &[board::audio::Piece]) -> Vec<String> {
    let line = |p: &board::audio::Piece| {
        let from = p.first as f64 / PS_PER_S as f64;
        format!("{file}: frames from {from:.6} s: {}", p.frames)
    };
    pieces.iter().map(line).collect()
}

// TRLC-LINKS: REQ-SIM-042
/// The `--emmc-trace` file: time, command, argument, data blocks, then the response (card
/// status for R1/R1b, `-` for none or R2) and a hash of the data moved (`-` for none).
fn write_emmc_trace(t: &[board::host::EmmcTraceEntry], p: &Path) -> Result<(), String> {
    let mut out = String::new();
    for e in t {
        let resp = e.resp.map_or("-".to_string(), |v| format!("{v:#010x}"));
        let hash = if e.blocks > 0 {
            format!("{:016x}", e.data_hash)
        } else {
            "-".to_string()
        };
        out.push_str(&format!(
            "{} CMD{} {:#010x} {} {resp} {hash}\n",
            e.at, e.cmd, e.arg, e.blocks
        ));
    }
    std::fs::write(p, out).map_err(|e| format!("{}: {e}", p.display()))?;
    eprintln!("emmc: {} commands traced to {}", t.len(), p.display());
    Ok(())
}

// TRLC-LINKS: REQ-SIM-080
/// One DSP's state for `-v`.
fn verbose_dsp(name: &str, d: &mut board::dsp::DspChip) {
    let log = d.take_log();
    eprintln!(
        "{}: pc {:#x}, stop {:?}, cycles {}, CCLK {} Hz, outputs {}, DAI {:?}, TWI events {}, log {}",
        name,
        d.sharc.core.pc,
        d.stop,
        d.sharc.side.cycles,
        d.sharc.side.clock.hz,
        d.outputs.len(),
        d.dai_use,
        d.twi.events.len(),
        log.len()
    );
    eprintln!("  core tiers: {:?}", d.sharc.stats);
    eprintln!(
        "  SPI: {} exchanges, {} late (max {} ps)",
        d.spi_frames, d.spi_late.0, d.spi_late.1
    );
    for o in d.outputs.iter().take(20) {
        eprintln!("  output {o:?}");
    }
    for l in log.iter().take(30) {
        eprintln!("  {l}");
    }
}

// TRLC-LINKS: REQ-SIM-080
/// DAI pins the DSPs used, for `-v`.
fn verbose_dai(hb: &HelixBoard) {
    let Some(tap) = hb.board.get::<board::audio::DaiTap>(hb.ids.daitap) else {
        return;
    };
    for (port, (bits, slots, v)) in &tap.tx {
        eprintln!(
            "dsp{} DAI{} TX: {} slots x {} bits, {} frames",
            port / 32,
            port % 32,
            slots,
            bits,
            v.len() / (*slots).max(1)
        );
    }
    for (port, n) in &tap.rx_frames {
        eprintln!("dsp{} DAI{} RX: {} frames", port / 32, port % 32, n);
    }
}

// TRLC-LINKS: REQ-SIM-080
/// `-v`: DAI use, DSP states, the run report (chip diagnostics, bus faults, board notes) and
/// speed statistics.
fn verbose_report(hb: &mut HelixBoard) {
    verbose_dai(hb);
    for id in hb.ids.dsp {
        let name = hb.board.name(id).to_string();
        if let Some(d) = hb.board.get_mut::<board::dsp::DspChip>(id) {
            verbose_dsp(&name, d);
        }
    }
    // run report: chip diagnostics, bus faults, board notes (REQ-SIM-080)
    for l in diagnostics(hb).iter().take(500) {
        eprintln!("{l}");
    }
    eprint!("{}", hb.board.speed_report());
    let st = &hb.board.fabric.stats;
    eprintln!(
        "signals {} (late {}, max late {} ps), sync calls {}, quanta {}",
        st.signals, st.late_signals, st.max_late, st.sync_calls, st.quanta
    );
}

// TRLC-LINKS: REQ-SIM-080
/// The `overrun:` entries: the margin of the "finishing its last step" rule: largest overrun
/// past the asked time per chip, against its allowance (one longest step,
/// board::core::MAX_ATOMIC_CYCLES).
fn overruns(hb: &HelixBoard) -> Vec<String> {
    hb.board
        .fabric
        .stats
        .overrun
        .iter()
        .enumerate()
        .filter(|(_, o)| o.0 > 0)
        .map(|(i, &(o, a))| {
            if a == 0 {
                // judged by the start of its last step: no allowance
                format!(
                    "{} {:.1} ns (exact: last step started in time)",
                    hb.board.name(i),
                    o as f64 / 1e3
                )
            } else {
                format!(
                    "{} {:.1} ns ({:.0} % of {:.1} ns)",
                    hb.board.name(i),
                    o as f64 / 1e3,
                    100.0 * o as f64 / a as f64,
                    a as f64 / 1e3
                )
            }
        })
        .collect()
}

// TRLC-LINKS: REQ-SIM-026, REQ-SIM-080
/// DSP loop-rule violations and `--exact` stops of both DSPs.
fn dsp_rule_stops(hb: &HelixBoard) -> (usize, Vec<String>) {
    let mut loops = 0;
    let mut strict_stops = Vec::new();
    let dsps = hb.ids.dsp.iter().filter_map(|&id| {
        let name = hb.board.name(id).to_string();
        hb.board.get::<board::dsp::DspChip>(id).map(|d| (name, d))
    });
    for (name, d) in dsps {
        loops += d.loop_violations();
        strict_stops.extend(d.strict_stop().map(|m| format!("{name}: {m}")));
    }
    (loops, strict_stops)
}

// TRLC-LINKS: REQ-SIM-026, REQ-SIM-027, REQ-SIM-080
/// Cross-chip timing fidelity: late synchronous calls and late signal deliveries.
fn timing_report(hb: &HelixBoard, verbose: bool) {
    let st = &hb.board.fabric.stats;
    let (n, max) = st
        .late_calls
        .values()
        .fold((0u64, 0), |(n, m), &(c, x)| (n + c, m.max(x)));
    let (loops, strict_stops) = dsp_rule_stops(hb);
    eprintln!(
        "timing: {} synchronous calls, {n} late (max {:.1} ns); {} signals, {} late (max {:.1} ns); late = more than {} ns; DSP loop-rule violations {loops}",
        st.sync_calls,
        max as f64 / 1e3,
        st.signals,
        st.late_signals,
        st.max_late as f64 / 1e3,
        board::cosim::LATE_CALL_PS / 1000
    );
    let ov = overruns(hb);
    if !ov.is_empty() {
        eprintln!(
            "overrun: largest run past the asked time (a core finishing its last step; more than one step would be late): {}",
            ov.join(", ")
        );
    }
    for m in &strict_stops {
        eprintln!("error: stopped on undefined hardware behaviour (--exact): {m}");
    }
    if hb.board.speculate.is_some() {
        eprintln!(
            "speculation: {} spans kept, {} run again at 100 ns ({:.1} s wall in snapshots)",
            st.spec_kept,
            st.spec_replayed,
            st.spec_snapshot_wall.as_secs_f64()
        );
    }
    late_report(hb, verbose);
}

// TRLC-LINKS: REQ-SIM-026, REQ-SIM-080
/// Warnings for calls that reached a chip after its own time; examples and late signals with
/// `-v`.
fn late_report(hb: &HelixBoard, verbose: bool) {
    let st = &hb.board.fabric.stats;
    for ((chip, kind), (n, max)) in &st.late_calls {
        eprintln!(
            "warning: {n} {kind} calls reached {chip} after its own time (max {:.1} ns late): cross-chip timing is not exact there",
            *max as f64 / 1e3
        );
    }
    if !verbose {
        return;
    }
    for e in &st.late_examples {
        eprintln!("  late: {e}");
    }
    if st.late_signals > 0 {
        eprintln!(
            "note: {} signals were delivered after the receiver's time (max {:.1} ns)",
            st.late_signals,
            st.max_late as f64 / 1e3
        );
    }
}

impl Session<'_> {
    // ENGMODEL-LINKS: STATE-RUN-ENDED, STATE-RUN-ENDED-HALTED, TR-SIM-RUN-END, EVT-RUN-ENDS
    // ENGMODEL-LINKS: FLOW-AUDIO-FILES, DO-AUDIO-FRAME
    // TRLC-LINKS: REQ-SIM-030, REQ-SIM-034, REQ-SIM-080
    /// The end of the run: the output files, then the report.
    pub(crate) fn finish(mut self) -> R {
        self.record();
        self.host_image.end(self.a.load_snapshot.is_some());
        self.write_audio()?;
        self.write_midi_emmc()?;
        crate::emmc_cut::finish_write_log(self.a.emmc_write_log.as_deref(), &mut self.hb)?;
        self.write_dai()?;
        if let Some(p) = &self.a.trace_i2s0 {
            write_i2s0_trace(&self.hb, p)?;
        }
        self.report_dsp_boot();
        self.write_probes()?;
        self.write_end_images()?;
        self.report_host_stop();
        if self.a.verbose {
            verbose_report(&mut self.hb);
        }
        self.host_report()?;
        timing_report(&self.hb, self.a.verbose);
        self.report_injections();
        if let Some(l) = crate::pins::writes_line(&self.hb) {
            eprintln!("{l}");
        }
        let pins_ok = self.pin_list.as_ref();
        let pins_ok = pins_ok.is_none_or(|l| crate::pins::check(&self.hb, l));
        if let Some(p) = &self.a.time_file {
            write_time_file(p, self.hb.now()).map_err(|e| format!("{}: {e}", p.display()))?;
        }
        self.misuse.close();
        eprintln!(
            "stopped at {:.6} s simulated",
            self.hb.now() as f64 / PS_PER_S as f64
        );
        // a run that failed by itself keeps its own status
        if !pins_ok && self.code == std::process::ExitCode::SUCCESS {
            return Ok(std::process::ExitCode::from(crate::pins::EXIT));
        }
        Ok(self.code)
    }

    // TRLC-LINKS: REQ-SIM-050
    /// `--audio-out` files.
    fn write_audio(&mut self) -> Result<(), String> {
        for (idx, file) in &self.audio.outs {
            let pcm = self.hb.dac().output_pcm(idx);
            write_wav(file, &pcm).map_err(|e| format!("{}: {e}", file.display()))?;
            eprintln!("{}: {} frames", file.display(), pcm.frames());
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-023
    /// `--midi-out`, `--emmc-out` and `--emmc-out-delta`.
    fn write_midi_emmc(&mut self) -> Result<(), String> {
        if let Some(p) = &self.a.midi_out {
            self.write_midi(p)?;
        }
        if let Some(p) = &self.a.emmc_out {
            match self.user_area().map(|st| save_sparse(st, p)) {
                Some(Ok(())) => {
                    eprintln!("{}: eMMC user area written", p.display());
                    crate::emmc_cut::out_line(p);
                }
                Some(Err(e)) => eprintln!("--emmc-out {}: {e}", p.display()),
                None => eprintln!("--emmc-out: no eMMC"),
            }
        }
        if let Some(p) = &self.a.emmc_out_delta {
            self.write_emmc_delta(p);
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-030
    /// `--midi-out`: a line per byte that the MIDI terminal received.
    fn write_midi(&self, p: &Path) -> Result<(), String> {
        let (hb, err) = (&self.hb, |e| format!("{}: {e}", p.display()));
        let t = hb.board.get::<board::parts::Terminal>(hb.ids.midi).unwrap();
        let mut f = std::io::BufWriter::new(std::fs::File::create(p).map_err(err)?);
        for (at, b) in &t.received {
            let _ = writeln!(f, "{:.9} {b:02x}", *at as f64 / PS_PER_S as f64);
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-030
    /// `--emmc-out-delta`: the user area as a delta against the `--emmc` file.
    fn write_emmc_delta(&mut self, p: &Path) {
        let (Some(base), Some(base_sha)) = (self.a.emmc.as_deref(), self.emmc_base_sha) else {
            return;
        };
        let saved = self
            .user_area()
            .map(|st| crate::emmc_delta::save_store(st, (base, base_sha), p));
        match saved {
            Some(Ok(h)) => {
                eprintln!("{}: eMMC user area written as a delta", p.display());
                eprintln!(
                    "emmc-out: {} sha256={}",
                    p.display(),
                    crate::emmc_cut::hex(&h)
                );
            }
            Some(Err(e)) => eprintln!("--emmc-out-delta {}: {e}", p.display()),
            None => eprintln!("--emmc-out-delta: no eMMC"),
        }
    }

    // TRLC-LINKS: REQ-SIM-030
    /// The user area of the eMMC, if the board has one.
    fn user_area(&mut self) -> Option<&mut devices::store::CowStore> {
        let host = self.hb.board.get_mut::<Host>(self.hb.ids.host)?;
        host.emmc.as_mut()?.store(devices::emmc::Partition::User)
    }

    // TRLC-LINKS: REQ-SIM-050
    /// `--dai-out` files.
    fn write_dai(&self) -> Result<(), String> {
        for (d, p, file) in &self.audio.dai_outs {
            let tap = self
                .hb
                .board
                .get::<board::audio::DaiTap>(self.hb.ids.daitap)
                .unwrap();
            let Some(pcm) = tap.pcm(*d, *p, 48_000) else {
                eprintln!("{file}: dsp{d} DAI{p} transmitted nothing");
                continue;
            };
            write_wav(Path::new(file), &pcm).map_err(|e| format!("{file}: {e}"))?;
            eprintln!(
                "{file}: dsp{d} DAI{p}, {} channels, {} frames",
                pcm.channels,
                pcm.frames()
            );
            for l in piece_lines(file, tap.pieces(*d, *p)) {
                eprintln!("{l}");
            }
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-031
    /// REQ-SIM-031: did the host boot the stream given with --dsp*?
    fn report_dsp_boot(&self) {
        for d in 0..2usize {
            let Some(file) = self.dsp_files[d + 1]
                .as_ref()
                .or(self.dsp_files[0].as_ref())
            else {
                continue;
            };
            if let Some(c) = self.hb.board.get::<board::dsp::DspChip>(self.hb.ids.dsp[d]) {
                eprintln!("{}", dsp_boot_line(d, file, &c.boot_rx));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-034
    /// `--trace-link`, `--host-profile`, `--dsp-profile` and `--spi-log` files.
    fn write_probes(&self) -> Result<(), String> {
        if let Some(f) = &self.a.trace_link {
            let (n, out) = link_trace_text(&self.hb);
            std::fs::write(f, out).map_err(|e| format!("{}: {e}", f.display()))?;
            eprintln!("link: {n} words logged to {}", f.display());
        }
        if let Some(hp) = &self.probes.host_prof {
            if let Some(counts) = &hp.counts {
                write_host_profile(&self.hb, hp, counts)?;
            }
        }
        for p in &self.probes.profiles {
            let f = &p.file;
            std::fs::write(f, dsp_profile_text(p)).map_err(|e| format!("{}: {e}", f.display()))?;
            eprintln!("dsp{}: profile written to {}", p.dsp + 1, f.display());
        }
        self.write_spi_logs()
    }

    // TRLC-LINKS: REQ-SIM-034
    /// `--spi-log` files.
    fn write_spi_logs(&self) -> Result<(), String> {
        for (d, p) in &self.probes.spi_logs {
            let Some(c) = self
                .hb
                .board
                .get::<board::dsp::DspChip>(self.hb.ids.dsp[*d])
            else {
                continue;
            };
            let mut out = String::new();
            for (t, mosi, miso) in &c.spi_log {
                out.push_str(&format!("{t} {mosi:04x} {miso:04x}\n"));
            }
            std::fs::write(p, out).map_err(|e| format!("{}: {e}", p.display()))?;
            eprintln!(
                "dsp{}: {} SPI exchanges logged to {}",
                d + 1,
                c.spi_log.len(),
                p.display()
            );
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-042, REQ-SIM-045
    /// End-of-run snapshots, `--lcd-png` and `--trace-signals`.
    fn write_end_images(&self) -> Result<(), String> {
        #[cfg(feature = "snapshot")]
        for (_, p) in self.probes.snap_saves.iter().filter(|s| s.0.is_none()) {
            crate::save_snapshot_file(&self.hb, p)?;
        }
        if let Some(p) = &self.a.lcd_png {
            if let Err(e) = screenshot(&self.hb, p) {
                eprintln!("--lcd-png: {e}");
            }
        }
        if let Some(p) = &self.a.trace_signals {
            write_signal_trace(&self.hb, p)?;
        }
        Ok(())
    }

    // ENGMODEL-LINKS: TR-SIM-RUN-CORE-STOP, STATE-RUN-ENDED-HALTED
    // TRLC-LINKS: REQ-SIM-030, REQ-SIM-080
    /// A stopped host core, and the host PCs with `-v`.
    fn report_host_stop(&self) {
        let Some(h) = self.hb.board.get::<Host>(self.hb.ids.host) else {
            return;
        };
        if let Some((core, why)) = h.stopped() {
            let pc = if core == "m4" {
                h.m4.cpu.pc()
            } else {
                h.m0.cpu.pc()
            };
            eprintln!("host {core} stopped: {why:?} at pc {pc:#010x}");
        }
        if self.a.verbose {
            eprintln!(
                "host pcs: m4 {:#010x} m0 {:#010x}",
                h.m4.cpu.pc(),
                h.m0.cpu.pc()
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-042, REQ-SIM-080
    /// eMMC writes, boot ROM and identity-device use, and the `--emmc-trace` file.
    fn host_report(&self) -> Result<(), String> {
        let hb = &self.hb;
        let Some(h) = hb.board.get::<Host>(hb.ids.host) else {
            return Ok(());
        };
        eprintln!("emmc: {} blocks written", h.emmc_blocks_written);
        for l in crate::emmc_read_error::report_lines(h) {
            eprintln!("{l}");
        }
        eprintln!("{}", rom_use_line(&h.mem.rom_use));
        for l in rom_site_lines(&h.mem.rom_use) {
            eprintln!("{l}");
        }
        if let Some(d) = hb.board.get::<board::ident::IdentDevice>(hb.ids.ident) {
            eprintln!("{}", ident_line(&d.stats));
            let sda = board::host::host_pin(board::ident::HOST_PINS[1]);
            for l in ident_site_lines(d, &h.pin_drivers, sda) {
                eprintln!("{l}");
            }
        }
        if let (Some(p), Some(t)) = (&self.a.emmc_trace, &h.emmc_faults.trace) {
            write_emmc_trace(t, p)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod piece_tests {
    use super::*;

    #[test]
    // TRLC-LINKS: REQ-SIM-052
    fn a_line_for_each_piece_of_a_recording() {
        let piece = |first, frames| board::audio::Piece {
            first,
            last: first,
            frames,
        };
        let pieces = [piece(PS_PER_S, 100), piece(5 * PS_PER_S / 2, 50)];
        assert_eq!(
            piece_lines("a.wav", &pieces),
            [
                "a.wav: frames from 1.000000 s: 100",
                "a.wav: frames from 2.500000 s: 50"
            ]
        );
    }
}
