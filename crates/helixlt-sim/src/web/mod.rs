// ENGMODEL-OWNER-UNIT: FU-CLI
//! Web front end (`--web ADDR`, feature `web`): the simulator as a back end of the `webui`
//! crate's server and page (LCD, LED rings, drawn front panel, audio, MIDI, instrument).
//!
//! - Inputs from the page are `board::script` lines (`fs 3 press`, `switch 12 press`,
//!   `encoder 0 -1`, `pedal 7 0.5`, `toe press`, `touch 2 on`, `midi 90 3c 7f`), parsed by
//!   the script parser and applied at the current simulated time like `--inputs` and the
//!   `--window` keys (REQ-SIM-023). Other script actions (files, USB, faults) are refused.
//! - The LCD goes out as changed 32 x 16 tiles, run-length coded, at most ~30 frames per wall
//!   second per page; each page has its own sender thread, so a slow page never stalls the run.
//! - Audio: two slots of a DSP DAI pin (default DSP 2 P18 slots 6/7, the 1/4" main outputs,
//!   and P20 slots 0/1, phones: docs of the firmware's DSP I/O) as 16-bit PCM in 10 ms chunks.
//!   The page buffers them; underruns are shown, not stuttered.
//! - Instrument input: a plucked-string model played from the page (keys, mouse, Web MIDI),
//!   an uploaded WAV (parsed with `board::audio::parse_wav`, like `--audio-in`) and the
//!   microphone (`webui::guitar`), mixed into the guitar input as live sources of the DAI tap (DSP 1 P13 slots
//!   6/7 by default) or of the input converter (`--web-in guitar`), produced in simulated time.
//! - The run is held to real time (it never runs ahead of the wall clock unless the page turns
//!   that off); the page shows simulated against wall time.

use board::audio::{DaiTap, Source};
use board::helix::HelixBoard;
use board::script::Action;
use sim_core::{Ps, PS_PER_S};
use std::collections::VecDeque;
use std::time::{Duration, Instant};
use webui::{guitar, In, Server};

/// Where the page's audio comes from and where its instrument goes.
#[derive(Clone, Debug)]
pub struct Config {
    /// Main outputs: (dsp, pin, left slot, right slot).
    pub out: (u8, u8, usize, usize),
    /// Phones: (dsp, pin, left slot, right slot).
    pub phones: Option<(u8, u8, usize, usize)>,
    pub input: Input,
    /// Keep the recorded DAI frames (a `--dai-out` of the same pins needs them at the end).
    pub keep_tx: bool,
    /// The DSP models run (not `--no-dsp`).
    pub dsps: bool,
}

#[derive(Clone, Debug)]
pub enum Input {
    /// Slots of a DSP DAI pin (through the DAI tap).
    Dai { dsp: u8, pin: u8, slots: Vec<usize> },
    /// Channels of the input converter (`--audio-in` jacks).
    Adc(Vec<String>),
}

// TRLC-LINKS: REQ-SIM-023
/// `dspN:PIN:L,R` (slots) or `dspN:PIN:S[,S..]` for an input.
pub fn parse_pin_slots(s: &str) -> Result<(u8, u8, Vec<usize>), String> {
    let bad = || format!("{s}: dspN:PIN:SLOT[,SLOT]");
    let mut it = s.split(':');
    let d: u8 = it
        .next()
        .and_then(|x| x.strip_prefix("dsp"))
        .and_then(|x| x.parse().ok())
        .filter(|x| (1..=2).contains(x))
        .ok_or_else(bad)?;
    let p: u8 = it
        .next()
        .and_then(|x| x.trim_start_matches(['P', 'p']).parse().ok())
        .ok_or_else(bad)?;
    let slots = it
        .next()
        .ok_or_else(bad)?
        .split(',')
        .map(|x| x.parse::<usize>().map_err(|_| bad()))
        .collect::<Result<Vec<_>, _>>()?;
    Ok((d, p, slots))
}

// TRLC-LINKS: REQ-SIM-023
pub fn parse_out(s: &str) -> Result<(u8, u8, usize, usize), String> {
    let (d, p, sl) = parse_pin_slots(s)?;
    match sl[..] {
        [l, r] => Ok((d, p, l, r)),
        [m] => Ok((d, p, m, m)),
        _ => Err(format!("{s}: two slots L,R")),
    }
}

// TRLC-LINKS: REQ-SIM-023
pub fn parse_input(s: &str) -> Result<Input, String> {
    if s.starts_with("dsp") {
        let (dsp, pin, slots) = parse_pin_slots(s)?;
        return Ok(Input::Dai { dsp, pin, slots });
    }
    let jacks: Vec<String> = s
        .split(',')
        .flat_map(|j| {
            if j == "guitar" {
                vec!["guitar_lo".to_string(), "guitar_hi".to_string()]
            } else {
                vec![j.to_string()]
            }
        })
        .collect();
    Ok(Input::Adc(jacks))
}

// ENGMODEL-LINKS: IF-WEB-UI, FLOW-WEB-SESSION, DO-PAGE-INPUT
pub struct Web {
    pub server: Server,
    cfg: Config,
    guitar: guitar::Guitar,
    paused: bool,
    throttle: bool,
    /// Throttle reference: wall instant and simulated time it corresponds to.
    base: (Instant, Ps),
    started: (Instant, Ps),
    last_pub: Instant,
    /// (wall, sim) samples for the speed over the last second.
    speed: VecDeque<(Instant, Ps)>,
    out_next: [usize; 2],
    audio: webui::AudioOut,
    midi_seen: usize,
    console: Vec<u8>,
    in_level: f32,
    errors: VecDeque<String>,
    dsps: bool,
    /// LED ring duty over the last 20 ms of simulated time (the panel drives the rings with
    /// PWM, so a shorter window can catch a ring dark), and when the next window ends.
    leds: Vec<Vec<f64>>,
    next_leds: Ps,
    /// Per control (`fs 3`, `switch 12`, `toe`, `touch 2`): the simulated time before which its
    /// next edge may not happen, and edges waiting for it (time, script line).
    busy: std::collections::HashMap<String, Ps>,
    pending: Vec<(Ps, String)>,
}

/// Shortest press and shortest gap between presses in simulated time: a click lasts a few
/// simulated milliseconds when the simulation runs at a few percent of real time, shorter
/// than any debounce; edges are spread to at least these (the scenarios use 80 ms presses).
const MIN_HOLD: Ps = 80 * sim_core::PS_PER_MS;
const MIN_GAP: Ps = 40 * sim_core::PS_PER_MS;

// TRLC-LINKS: REQ-SIM-023
/// The control a press/release line acts on, and whether it presses: `fs 3 press` ->
/// ("fs 3", true). None for lines without edges (encoder, pedal, MIDI).
fn edge(line: &str) -> Option<(String, bool)> {
    let w: Vec<&str> = line.split_whitespace().collect();
    let (ctl, st) = match w[..] {
        ["toe", st] => ("toe".to_string(), st),
        [c @ ("fs" | "switch" | "touch"), n, st] => (format!("{c} {n}"), st),
        _ => return None,
    };
    match st {
        "press" | "on" => Some((ctl, true)),
        "release" | "off" => Some((ctl, false)),
        _ => None,
    }
}

impl Web {
    /// Bind and start serving; prints the URL.
    pub fn start(addr: &str, cfg: Config, hb: &HelixBoard) -> Result<Self, String> {
        let server = Server::start(addr)?;
        let now = Instant::now();
        let dsps = cfg.dsps && !hb.absent.iter().any(|n| n.starts_with("dsp"));
        Ok(Web {
            server,
            cfg,
            guitar: guitar::Guitar::default(),
            paused: false,
            throttle: true,
            base: (now, hb.now()),
            started: (now, hb.now()),
            last_pub: now - Duration::from_secs(1),
            speed: VecDeque::new(),
            out_next: [0, 0],
            audio: Default::default(),
            midi_seen: 0,
            console: Vec::new(),
            in_level: 0.0,
            errors: VecDeque::new(),
            dsps,
            leds: Vec::new(),
            next_leds: 0,
            busy: Default::default(),
            pending: Vec::new(),
        })
    }

    /// The page's URL.
    pub fn url(&self) -> String {
        self.server.url()
    }

    /// Console bytes (USART2) for the page's log.
    pub fn console(&mut self, b: &[u8]) {
        self.console.extend_from_slice(b);
    }

    // ENGMODEL-LINKS: STATE-RUN-WEB-PAUSED, TR-SIM-RUN-WEB-PAUSE, TR-SIM-RUN-WEB-CONTINUE
    // ENGMODEL-LINKS: TR-SIM-RUN-PAUSED-STOP, FLOW-WEB-SESSION, EVT-WEB-PAUSE
    // ENGMODEL-LINKS: EVT-WEB-CONTINUE, EVT-STOP-REQUEST
    // TRLC-LINKS: REQ-SIM-046
    /// Between main-loop steps: apply the page's inputs, feed the instrument input, collect
    /// audio and MIDI, publish the screen ~30 times per wall second, hold to real time.
    /// `chunk` is the simulated time of one main-loop step. `leds` reads the LED rings. While
    /// the page holds the run paused it waits a moment and returns: the main loop does not
    /// step the board while [`Web::paused`], and sees stop and checkpoint requests in between.
    pub fn pump(
        &mut self,
        hb: &mut HelixBoard,
        chunk: Ps,
        leds: &mut dyn FnMut(&mut HelixBoard) -> Vec<Vec<f64>>,
    ) {
        self.serve(hb, chunk, leds);
        if self.paused {
            std::thread::sleep(Duration::from_millis(15));
            self.base = (Instant::now(), hb.now());
            self.speed.clear();
        } else if self.throttle {
            self.hold_to_real_time(hb);
        }
    }

    // ENGMODEL-LINKS: STATE-RUN-WEB-PAUSED
    // TRLC-LINKS: REQ-SIM-046
    /// The page holds the run paused: simulated time must stand.
    pub fn paused(&self) -> bool {
        self.paused
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-046
    /// One exchange with the page at the current simulated time.
    fn serve(
        &mut self,
        hb: &mut HelixBoard,
        chunk: Ps,
        leds: &mut dyn FnMut(&mut HelixBoard) -> Vec<Vec<f64>>,
    ) {
        self.apply_inbox(hb);
        self.apply_pending(hb);
        self.feed_input(hb, chunk);
        self.collect_audio(hb);
        self.collect_midi(hb);
        if hb.now() >= self.next_leds {
            self.next_leds = hb.now() + 20 * sim_core::PS_PER_MS;
            let l = leds(hb);
            if !l.is_empty() {
                self.leds = l;
            }
        }
        if self.last_pub.elapsed() >= Duration::from_millis(33) {
            self.publish(hb);
        }
    }

    // TRLC-LINKS: REQ-SIM-046
    /// Real-time throttling: sleep while simulated time is ahead of the wall clock.
    fn hold_to_real_time(&mut self, hb: &HelixBoard) {
        let wall = self.base.0.elapsed();
        let sim = Duration::from_nanos((hb.now() - self.base.1) / 1000);
        if sim > wall + Duration::from_millis(2) {
            let ahead = sim - wall;
            std::thread::sleep(ahead.min(Duration::from_millis(50)));
        } else if wall > sim + Duration::from_millis(200) {
            // behind: do not catch up later in a burst
            self.base = (Instant::now(), hb.now());
        }
    }

    fn error(&mut self, e: String) {
        eprintln!("web: {e}");
        self.errors.push_back(e);
    }

    // TRLC-LINKS: REQ-SIM-023
    fn apply_inbox(&mut self, hb: &mut HelixBoard) {
        let msgs = self.server.take_inbox();
        for m in msgs {
            match m {
                In::Line(l) => self.lines(hb, &l),
                In::File(b) => self.audio_file(&b),
                In::Pcm(s) => {
                    eprintln!(
                        "web: audio file for the input (decoded by the page), {:.1} s",
                        s.len() as f64 / 48_000.0
                    );
                    self.guitar.set_file(s);
                }
                In::Mic(s) => self.guitar.push_mic(&s),
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// The lines of a text message from the page; errors go to the page.
    fn lines(&mut self, hb: &mut HelixBoard, text: &str) {
        for line in text.lines() {
            if let Err(e) = self.line(hb, line.trim()) {
                self.error(format!("{line}: {e}"));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-053
    /// An audio file from the page for the instrument input (WAV); one we cannot decode is
    /// refused, and the page decodes it itself and sends PCM instead.
    fn audio_file(&mut self, b: &[u8]) {
        match board::audio::parse_wav(b) {
            Ok(p) => {
                let m = guitar::mono_48k(p.rate, p.channels, &p.samples);
                eprintln!(
                    "web: audio file for the input, {:.1} s ({} Hz, {} ch)",
                    m.len() as f64 / 48_000.0,
                    p.rate,
                    p.channels
                );
                self.guitar.set_file(m);
            }
            Err(e) => self.server.refuse_file(&e),
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Edges whose time has come, in time order.
    fn apply_pending(&mut self, hb: &mut HelixBoard) {
        let now = hb.now();
        if !self.pending.iter().any(|(t, _)| *t <= now) {
            return;
        }
        self.pending.sort_by_key(|(t, _)| *t);
        let k = self.pending.partition_point(|(t, _)| *t <= now);
        let due: Vec<(Ps, String)> = self.pending.drain(..k).collect();
        for (_, l) in due {
            if let Err(e) = self.input(hb, &l) {
                self.error(format!("{l}: {e}"));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// An input line from the page: edges of a control are spread to MIN_HOLD/MIN_GAP of
    /// simulated time (later ones wait), everything else is applied now.
    fn schedule(
        &mut self,
        hb: &mut HelixBoard,
        line: &str,
        hold: Option<Ps>,
    ) -> Result<(), String> {
        let now = hb.now();
        let Some((ctl, press)) = edge(line) else {
            return self.input(hb, line);
        };
        let at = self.busy.get(&ctl).copied().unwrap_or(0).max(now);
        let min = if press { MIN_HOLD } else { MIN_GAP };
        self.busy.insert(ctl, at + hold.unwrap_or(0).max(min));
        if at <= now
            && !self
                .pending
                .iter()
                .any(|(_, l)| edge(l).map(|e| e.0) == edge(line).map(|e| e.0))
        {
            self.input(hb, line)
        } else {
            self.pending.push((at, line.to_string()));
            Ok(())
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// One line from the page: a `web` command, or an input (scheduled).
    fn line(&mut self, hb: &mut HelixBoard, line: &str) -> Result<(), String> {
        let w: Vec<&str> = line.split_whitespace().collect();
        match w.first() {
            None => Ok(()),
            Some(&"web") => self.web_command(hb, &w, line),
            Some(_) => self.schedule(hb, line, None),
        }
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
    /// `web pause|throttle on|off`, `web hold SECONDS CONTROL`, and the instrument commands.
    fn web_command(&mut self, hb: &mut HelixBoard, w: &[&str], line: &str) -> Result<(), String> {
        let on = matches!(w.get(2).copied(), Some("on" | "1" | "true"));
        match w.get(1).copied() {
            Some("pause") => self.paused = on,
            Some("throttle") => {
                self.throttle = on;
                self.base = (Instant::now(), hb.now());
            }
            Some("hold") => self.hold(hb, w, line)?,
            _ if webui::instrument_command(&mut self.guitar, line)? => {}
            _ => return Err("unknown web command".into()),
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-023
    /// `web hold SECONDS fs 12`: press, release that much simulated time later.
    fn hold(&mut self, hb: &mut HelixBoard, w: &[&str], line: &str) -> Result<(), String> {
        let secs: f32 = w
            .get(2)
            .and_then(|x| x.parse().ok())
            .ok_or(format!("number expected: {line}"))?;
        let secs = secs.clamp(0.0, 30.0);
        let ctl = w[3..].join(" ");
        let (on_w, off_w) = if ctl.starts_with("touch") {
            ("on", "off")
        } else {
            ("press", "release")
        };
        let hold = (secs as f64 * PS_PER_S as f64) as Ps;
        self.schedule(hb, &format!("{ctl} {on_w}"), Some(hold))?;
        self.schedule(hb, &format!("{ctl} {off_w}"), None)
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Apply one input line now.
    fn input(&mut self, hb: &mut HelixBoard, line: &str) -> Result<(), String> {
        let first = line.split_whitespace().next().unwrap_or("");
        // only the physical inputs of the unit: no files, USB or fault injection from a page
        const ALLOWED: &[&str] = &[
            "fs", "toe", "pedal", "switch", "encoder", "touch", "midi", "type",
        ];
        if !ALLOWED.contains(&first) {
            return Err("not an input action".into());
        }
        let steps = board::script::parse(&format!("0 {line}"))?;
        for s in steps {
            page_terminal_ok(&s.action)?;
            hb.apply(&s.action)?;
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Keep the live input queues a few steps ahead of the board (they drain one sample per
    /// frame the converter or DSP takes).
    fn feed_input(&mut self, hb: &mut HelixBoard, chunk: Ps) {
        let want = (chunk as u128 * 48_000 / PS_PER_S as u128) as usize * 2 + 96;
        let cfg = self.cfg.input.clone();
        let queues = match &cfg {
            Input::Dai { dsp, pin, slots } => dai_queues(hb, (*dsp, *pin), slots),
            Input::Adc(jacks) => adc_queues(hb, jacks),
        };
        let Some(mut queues) = queues else {
            return;
        };
        let Some(have) = queues.iter().map(|q| q.len()).min() else {
            return;
        };
        let peak = self.fill(&mut queues, want.saturating_sub(have));
        // nobody reads yet (DSPs absent or booting): keep it short
        for q in queues.iter_mut() {
            let excess = q.len().saturating_sub(4 * want);
            q.drain(..excess);
        }
        self.in_level = self.in_level.max(peak);
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
    /// Append `n` instrument samples to every queue; returns their peak magnitude.
    fn fill(&mut self, queues: &mut [&mut VecDeque<f32>], n: usize) -> f32 {
        let mut peak = 0f32;
        for _ in 0..n {
            let x = self.guitar.sample();
            peak = peak.max(x.abs());
            for q in queues.iter_mut() {
                q.push_back(x);
            }
        }
        peak
    }

    // TRLC-LINKS: REQ-SIM-053
    fn collect_audio(&mut self, hb: &mut HelixBoard) {
        let Some(tap) = hb.board.get_mut::<DaiTap>(hb.ids.daitap) else {
            return;
        };
        let pins = [Some(self.cfg.out), self.cfg.phones];
        // frames of each pin since the last call
        let mut got: [Vec<(f32, f32)>; 2] = [Vec::new(), Vec::new()];
        for (k, pin) in pins.iter().enumerate() {
            let Some((d, p, l, r)) = *pin else { continue };
            let port = DaiTap::port(d, p).index;
            let Some((_, n, v)) = tap.tx.get_mut(&port) else {
                continue;
            };
            let n = (*n).max(1);
            let mut i = self.out_next[k];
            while i + n <= v.len() {
                let f = &v[i..i + n];
                got[k].push((
                    f.get(l).copied().unwrap_or(0.0),
                    f.get(r).copied().unwrap_or(0.0),
                ));
                i += n;
            }
            if self.cfg.keep_tx {
                self.out_next[k] = i;
            } else {
                // nothing else reads them: do not let a long session grow the recording
                v.drain(..i);
                self.out_next[k] = 0;
            }
        }
        let frames = got[0].len();
        if frames == 0 {
            return;
        }
        for i in 0..frames {
            let phones = got[1].get(i).copied().unwrap_or((0.0, 0.0));
            self.audio.push(&self.server, got[0][i], phones);
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    fn collect_midi(&mut self, hb: &mut HelixBoard) {
        let Some(t) = hb.board.get::<board::parts::Terminal>(hb.ids.midi) else {
            return;
        };
        if t.received.len() <= self.midi_seen {
            return;
        }
        let bytes: Vec<u8> = t.received[self.midi_seen..]
            .iter()
            .map(|(_, b)| *b)
            .collect();
        self.midi_seen = t.received.len();
        self.server.midi_out(&bytes);
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Publish the screen, the status and new console output to the pages.
    fn publish(&mut self, hb: &mut HelixBoard) {
        self.last_pub = Instant::now();
        type Host = board::host::HostChip<board::core::Armv7mCore>;
        if let Some((w, h, px)) = hb.board.get::<Host>(hb.ids.host).and_then(|h| h.screen()) {
            self.server.frame(w as usize, h as usize, px);
        }
        let st = self.status(hb.now());
        self.server.status(&st);
        if !self.console.is_empty() {
            let text = String::from_utf8_lossy(&std::mem::take(&mut self.console)).into_owned();
            self.server.console(&text);
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Simulated seconds per wall second over the last ~1.5 s (-1 until 0.2 s are measured).
    fn speed_ratio(&mut self, sim: Ps) -> f64 {
        let now = Instant::now();
        self.speed.push_back((now, sim));
        while self.speed.len() > 2
            && now.duration_since(self.speed[0].0) > Duration::from_millis(1500)
        {
            self.speed.pop_front();
        }
        let (w0, s0) = self.speed[0];
        let dw = now.duration_since(w0).as_secs_f64();
        if dw > 0.2 {
            (sim - s0) as f64 / PS_PER_S as f64 / dw
        } else {
            -1.0
        }
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
    /// The status line for the pages at simulated time `sim` (takes the input peak and the
    /// errors collected since the last one).
    fn status(&mut self, sim: Ps) -> webui::Status {
        let ratio = self.speed_ratio(sim);
        let mode = if self.dsps {
            "exact simulator: our firmware on the chip models (full)"
        } else {
            "exact simulator: host + panel, no DSPs (UI-fast)"
        };
        webui::Status {
            kind: "sim",
            mode: mode.into(),
            time: sim as f64 / PS_PER_S as f64,
            wall: self.started.0.elapsed().as_secs_f64(),
            ratio,
            paused: self.paused,
            throttle: self.throttle,
            dsps: self.dsps,
            leds: self.leds.iter().map(|c| led_rgb(c)).collect(),
            level_in: std::mem::take(&mut self.in_level),
            level_out: self.audio.take_peak(),
            voices: self.guitar.voices(),
            file: self
                .guitar
                .file_state()
                .map(|(p, n)| (p as f64 / 48e3, n as f64 / 48e3)),
            mic: self.guitar.mic_on,
            errors: self.errors.drain(..).collect(),
            clients: self.server.clients(),
        }
    }
}

// TRLC-LINKS: REQ-SIM-023
/// Pages may type only to the MIDI and console terminals.
fn page_terminal_ok(a: &Action) -> Result<(), String> {
    match a {
        Action::Type { terminal, .. } if terminal != "midi" && terminal != "console" => {
            Err("terminal".into())
        }
        _ => Ok(()),
    }
}

// TRLC-LINKS: REQ-SIM-053
/// The live queue of a source, if it is one.
fn live_queue(src: &mut Source) -> Option<&mut VecDeque<f32>> {
    match src {
        Source::Live(q) => Some(q),
        _ => None,
    }
}

// TRLC-LINKS: REQ-SIM-053
/// The live sources (created where missing) of the given slots of a DSP DAI pin.
fn dai_queues<'a>(
    hb: &'a mut HelixBoard,
    (dsp, pin): (u8, u8),
    slots: &[usize],
) -> Option<Vec<&'a mut VecDeque<f32>>> {
    let tap = hb.board.get_mut::<DaiTap>(hb.ids.daitap)?;
    let port = DaiTap::port(dsp, pin).index;
    for s in slots {
        tap.sources
            .entry((port, *s))
            .or_insert(Source::Live(VecDeque::new()));
    }
    let ours = |p: &u32, s: &usize| *p == port && slots.contains(s);
    Some(
        tap.sources
            .iter_mut()
            .filter(|((p, s), _)| ours(p, s))
            .filter_map(|(_, src)| live_queue(src))
            .collect(),
    )
}

// TRLC-LINKS: REQ-SIM-053
/// The input converter's channels of the given jacks, switched to live sources.
fn adc_queues<'a>(hb: &'a mut HelixBoard, jacks: &[String]) -> Option<Vec<&'a mut VecDeque<f32>>> {
    let adc = hb.board.get_mut::<board::audio::Converter>(hb.ids.adc)?;
    let idx: Vec<usize> = jacks
        .iter()
        .filter_map(|j| adc.cfg.jacks.iter().position(|x| x == j))
        .collect();
    Some(
        adc.inputs
            .iter_mut()
            .enumerate()
            .filter(|(k, _)| idx.contains(k))
            .filter_map(|(_, src)| {
                if !matches!(src, Source::Live(_)) {
                    *src = Source::Live(VecDeque::new());
                }
                live_queue(src)
            })
            .collect(),
    )
}

// TRLC-LINKS: REQ-SIM-023
/// An LED's colour channels as 0-1 floats for the page.
fn led_rgb(c: &[f64]) -> [f32; 3] {
    let ch = |i: usize| c.get(i).copied().unwrap_or(0.0).clamp(0.0, 1.0) as f32;
    [ch(0), ch(1), ch(2)]
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-023
    /// A page's session against a board with every chip absent: inputs through the script
    /// path, refused actions, status and the instrument's live input queues.
    #[test]
    fn websocket_session_drives_the_board() {
        let mut hb = HelixBoard::new(
            board::helix::Parts::default(),
            board::wiring::BoardOptions::default(),
        );
        let cfg = Config {
            out: (2, 18, 6, 7),
            phones: None,
            input: Input::Dai {
                dsp: 1,
                pin: 13,
                slots: vec![6, 7],
            },
            keep_tx: false,
            dsps: true,
        };
        let mut web = Web::start("127.0.0.1:0", cfg, &hb).unwrap();
        let mut c = webui::client::Client::connect(web.server.addr).unwrap();
        assert!(c.text_with("\"hello\"", 1).is_some());
        for t in ["fs 1 press", "web note on 45 100", "screenshot /tmp/x.png"] {
            c.send_text(t).unwrap();
        }
        std::thread::sleep(Duration::from_millis(200));
        let mut leds = |_: &mut HelixBoard| vec![vec![0.0; 3]; 12];
        for k in 1..=60u64 {
            hb.board.run_until(k * sim_core::PS_PER_MS);
            web.pump(&mut hb, sim_core::PS_PER_MS, &mut leds);
        }
        web.last_pub = Instant::now() - Duration::from_secs(1);
        web.pump(&mut hb, sim_core::PS_PER_MS, &mut leds);
        let status = c.text_with("not an input action", 50).expect("status");
        assert!(status.contains("\"voices\":1"), "{status}");
        assert!(status.contains("\"kind\":\"sim\""), "{status}");
        // the footswitch press is held at least MIN_HOLD: a release now waits
        let until = web.busy["fs 1"];
        assert!((MIN_HOLD..=MIN_HOLD + 60 * sim_core::PS_PER_MS).contains(&until));
        let tap = hb.board.get::<DaiTap>(hb.ids.daitap).unwrap();
        let port = DaiTap::port(1, 13).index;
        for slot in [6, 7] {
            match tap.sources.get(&(port, slot)) {
                Some(Source::Live(q)) => assert!(!q.is_empty() && q.iter().any(|x| *x != 0.0)),
                _ => panic!("no live source on slot {slot}"),
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-046, REQ-SIM-034
    // ENGMODEL-LINKS: TR-SIM-RUN-WEB-PAUSE, TR-SIM-RUN-PAUSED-STOP
    /// While the page holds the run paused, a pump pass serves the page and returns without
    /// advancing simulated time, so the run loop sees a stop request or a checkpoint request
    /// in between (it does not step the board while `paused()`).
    #[test]
    fn paused_pump_returns_to_the_run_loop() {
        let mut hb = HelixBoard::new(
            board::helix::Parts::default(),
            board::wiring::BoardOptions::default(),
        );
        let cfg = Config {
            out: (2, 18, 6, 7),
            phones: None,
            input: Input::Adc(vec![]),
            keep_tx: false,
            dsps: false,
        };
        let mut web = Web::start("127.0.0.1:0", cfg, &hb).unwrap();
        let mut c = webui::client::Client::connect(web.server.addr).unwrap();
        c.send_text("web pause on").unwrap();
        let (tx, rx) = std::sync::mpsc::channel::<()>();
        // a pump that never returns would hang the test: end it instead
        std::thread::spawn(move || {
            if rx.recv_timeout(Duration::from_secs(20)).is_err() {
                eprintln!("paused pump did not return");
                std::process::abort();
            }
        });
        let mut leds = |_: &mut HelixBoard| Vec::new();
        let t0 = hb.now();
        let start = Instant::now();
        while !web.paused() && start.elapsed() < Duration::from_secs(10) {
            web.pump(&mut hb, sim_core::PS_PER_MS, &mut leds);
        }
        assert!(web.paused(), "the page paused the run");
        web.pump(&mut hb, sim_core::PS_PER_MS, &mut leds);
        let _ = tx.send(());
        assert_eq!(hb.now(), t0, "time stands while paused");
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn edges_of_controls() {
        assert_eq!(edge("fs 3 press"), Some(("fs 3".into(), true)));
        assert_eq!(edge("touch 2 off"), Some(("touch 2".into(), false)));
        assert_eq!(edge("toe release"), Some(("toe".into(), false)));
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn levels_are_not_edges() {
        assert_eq!(edge("encoder 0 -1"), None);
        assert_eq!(edge("pedal 7 0.5"), None);
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn pin_specs() {
        assert_eq!(parse_out("dsp2:P18:6,7").unwrap(), (2, 18, 6, 7));
        assert!(parse_out("dsp3:P18:6,7").is_err());
        assert!(matches!(parse_input("guitar").unwrap(), Input::Adc(j) if j.len() == 2));
        assert!(
            matches!(parse_input("dsp1:13:6,7").unwrap(), Input::Dai { dsp: 1, pin: 13, slots } if slots == [6, 7])
        );
    }
}
