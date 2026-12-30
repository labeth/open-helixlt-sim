// ENGMODEL-OWNER-UNIT: FU-CLI
//! Stepped co-simulation loop, LCD snapshots, and optional M4 trace window for `helixlt-sim stomp`.

use super::StompRunArgs;
use board::core::ArmCore;
use board::stomp::StompBoard;
use sim_core::{Ps, PS_PER_MS};
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

pub(super) struct RunOutcome {
    pub(super) console_buf: Vec<u8>,
    pub(super) trace_counts: Arc<Mutex<HashMap<u32, u64>>>,
    pub(super) trace_tail: Arc<Mutex<Vec<u32>>>,
    pub(super) elapsed: Duration,
}

struct TraceState {
    armed: bool,
    counts: Arc<Mutex<HashMap<u32, u64>>>,
    tail: Arc<Mutex<Vec<u32>>>,
}

impl TraceState {
    // TRLC-LINKS: REQ-SIM-121
    fn new() -> Self {
        TraceState {
            armed: false,
            counts: Arc::default(),
            tail: Arc::default(),
        }
    }

    // TRLC-LINKS: REQ-SIM-121
    fn install_callback(&mut self, sb: &mut StompBoard) {
        self.armed = true;
        let (cc, tt) = (self.counts.clone(), self.tail.clone());
        let Some(h) = sb.host_mut() else { return };
        h.m4.cpu
            .set_trace(Some(Box::new(move |r: &armv7m::TraceRec| {
                *cc.lock().unwrap().entry(r.pc).or_default() += 1;
                if r.pc >= 0x2800_0000 {
                    let mut v = tt.lock().unwrap();
                    if v.len() < 4000 && v.last().copied() != Some(r.pc) {
                        v.push(r.pc);
                    }
                }
            })));
    }

    // TRLC-LINKS: REQ-SIM-121
    fn check_start(&mut self, sb: &mut StompBoard, tf: Ps, next: Ps) -> Ps {
        if self.armed {
            return next;
        }
        if sb.now() < tf {
            return next.min(tf);
        }
        self.install_callback(sb);
        next
    }

    // TRLC-LINKS: REQ-SIM-121
    fn check_stop(&mut self, sb: &mut StompBoard, te: Ps, next: Ps) -> Ps {
        if !self.armed {
            return next;
        }
        if sb.now() < te {
            return next.min(te);
        }
        self.armed = false;
        if let Some(h) = sb.host_mut() {
            h.m4.cpu.set_trace(None);
        }
        next
    }

    // TRLC-LINKS: REQ-SIM-121
    fn step_window(&mut self, sb: &mut StompBoard, a: &StompRunArgs, mut next: Ps) -> Ps {
        if let Some(tf) = a.trace_from {
            next = self.check_start(sb, tf, next);
        }
        if let Some(te) = a.trace_to {
            next = self.check_stop(sb, te, next);
        }
        next
    }
}

struct MilestoneTracker {
    t0: Instant,
    last_spi: u64,
    reported_boot: bool,
}

impl MilestoneTracker {
    // TRLC-LINKS: REQ-SIM-121
    fn update(&mut self, sb: &StompBoard) {
        let dsp_spi = sb.dsp().spi_frames;
        if dsp_spi > 0 && self.last_spi == 0 {
            eprintln!(
                "stomp: [{:.3} ms, wall {:.2} s] first SPI frame reached DSP! (frames={dsp_spi})",
                sb.now() as f64 / PS_PER_MS as f64,
                self.t0.elapsed().as_secs_f64()
            );
        }
        if !self.reported_boot && dsp_spi > 0 && sb.dsp().per.cclk_hz() > 200_000_000 {
            self.reported_boot = true;
            eprintln!(
                "stomp: [{:.3} ms, wall {:.2} s] DSP PLL locked at {} MHz! (spi_frames={dsp_spi}, pc={:#x})",
                sb.now() as f64 / PS_PER_MS as f64,
                self.t0.elapsed().as_secs_f64(),
                sb.dsp().per.cclk_hz() / 1_000_000,
                sb.dsp().sharc.core.pc
            );
        }
        self.last_spi = dsp_spi;
    }
}

// TRLC-LINKS: REQ-SIM-121
fn capture_due_lcd(sb: &StompBoard, snaps: &[(Ps, PathBuf)], idx: &mut usize) {
    while *idx < snaps.len() && sb.now() >= snaps[*idx].0 {
        let (at, ref path) = snaps[*idx];
        if let Some((w, ht, px)) = sb.host().and_then(|h| h.screen()) {
            let _ = std::fs::write(path, devices::png::encode_rgb(w, ht, &px));
            eprintln!(
                "stomp: [{:.3} ms] snapshot LCD {}x{} -> {}",
                at as f64 / PS_PER_MS as f64,
                w,
                ht,
                path.display()
            );
        }
        *idx += 1;
    }
}

// TRLC-LINKS: REQ-SIM-121
fn host_stopped_now(sb: &StompBoard) -> bool {
    let Some((who, why)) = sb.host().and_then(|h| h.stopped()) else {
        return false;
    };
    eprintln!(
        "stomp: host stopped at {:.3} ms ({who}: {why:?}, exit={:?}, pc={:#010x})",
        sb.now() as f64 / PS_PER_MS as f64,
        sb.host().and_then(|h| h.exit_code),
        sb.host().map_or(0, |h| h.m4.pc()),
    );
    true
}

// TRLC-LINKS: REQ-SIM-121
pub(super) fn execute(
    sb: &mut StompBoard,
    a: &StompRunArgs,
    lcd_snaps: &[(Ps, PathBuf)],
) -> RunOutcome {
    let step = 50 * PS_PER_MS;
    let mut console_buf = Vec::new();
    let mut lcd_idx = 0usize;
    let mut milestones = MilestoneTracker {
        t0: Instant::now(),
        last_spi: 0,
        reported_boot: false,
    };
    let mut trace = TraceState::new();
    while sb.now() < a.time && !crate::STOP.load(std::sync::atomic::Ordering::SeqCst) {
        let next = trace.step_window(sb, a, (sb.now() + step).min(a.time));
        sb.run_until(next);
        capture_due_lcd(sb, lcd_snaps, &mut lcd_idx);
        if let Some(c) = sb.console_mut() {
            console_buf.extend_from_slice(&c.take_bytes());
        }
        milestones.update(sb);
        if host_stopped_now(sb) {
            break;
        }
    }
    RunOutcome {
        console_buf,
        trace_counts: trace.counts,
        trace_tail: trace.tail,
        elapsed: milestones.t0.elapsed(),
    }
}
