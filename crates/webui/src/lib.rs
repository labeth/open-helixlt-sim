// ENGMODEL-OWNER-UNIT: FU-CLI
//! Web front end of the unit, shared by the simulator (`helixlt-sim run --web`, the exact mode)
//! and native front ends (the firmware's UX mode): a small HTTP + WebSocket server serving one
//! self-contained page (`index.html`, no external assets) with the LCD, the LED rings, a drawn
//! front panel, audio, MIDI and an instrument for the guitar input. No dependencies.
//!
//! Protocol (page <-> server, one WebSocket):
//! - page -> server, text: input lines in the `board::script` form (`fs 3 press`,
//!   `switch 12 release`, `encoder 0 -1`, `touch 2 on`, `toe press`, `pedal 7 0.5`,
//!   `midi 90 3c 7f`) and `web ...` commands (instrument, pause); [`parse_input`] reads the
//!   input lines for a back end that is not the simulator.
//! - page -> server, binary: first byte 1 = an audio file as uploaded, 2 = microphone samples
//!   (f32 LE, 48 kHz mono), 3 = an audio file decoded by the page (f32 LE, 48 kHz mono).
//! - server -> page: JSON text (`status`, `midi`, `console`, `wav-refused`), binary 1 = LCD
//!   tiles ([`tiles`]), 2 = audio (4 channels i16 LE: main L/R, phones L/R, [`AudioOut`]).
//!
//! Each page has its own sender thread, so a slow page never stalls the producer.

pub mod guitar;
pub mod ws;

use std::collections::VecDeque;
use std::io::Write;
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

const PAGE: &str = include_str!("index.html");
const TILE_W: usize = 32;
const TILE_H: usize = 16;
/// Audio chunk length in frames (10 ms at 48 kHz).
pub const CHUNK: usize = 480;

/// A message from a page.
#[derive(Debug)]
pub enum In {
    Line(String),
    /// An audio file as the page read it (any format; the back end may refuse it with
    /// [`Server::refuse_file`], then the page decodes it itself and sends [`In::Pcm`]).
    File(Vec<u8>),
    /// A decoded audio file, 48 kHz mono.
    Pcm(Vec<f32>),
    /// Microphone samples, 48 kHz mono, as they arrive in wall time.
    Mic(Vec<f32>),
}

#[derive(Clone, Debug)]
enum Out {
    Text(Arc<String>),
    Bin(Arc<Vec<u8>>),
}

type Frame = Arc<(usize, usize, Vec<u32>)>;

/// What the producer publishes for the pages.
#[derive(Debug, Default)]
struct Pub {
    frame: Option<Frame>,
    frame_gen: u64,
    status: Arc<String>,
    status_gen: u64,
    /// Ordered stream (audio chunks, MIDI out, console text): (sequence number, message).
    events: VecDeque<(u64, Out)>,
    seq: u64,
}

#[derive(Debug)]
struct Shared {
    pubs: Mutex<Pub>,
    cv: Condvar,
    inbox: Mutex<Vec<In>>,
    clients: AtomicU64,
    host: String,
}

/// The server: started once, then fed by the producer.
#[derive(Debug)]
pub struct Server {
    /// The address served.
    pub addr: SocketAddr,
    shared: Arc<Shared>,
}

impl Server {
    /// Bind and serve in background threads.
    pub fn start(addr: &str) -> Result<Self, String> {
        let l = TcpListener::bind(addr).map_err(|e| format!("web {addr}: {e}"))?;
        let local = l.local_addr().map_err(|e| e.to_string())?;
        if !local.ip().is_loopback() {
            eprintln!(
                "web: WARNING: listening on {local}, reachable from other machines (no authentication)"
            );
        }
        let shared = Arc::new(Shared {
            pubs: Mutex::new(Pub::default()),
            cv: Condvar::new(),
            inbox: Mutex::new(Vec::new()),
            clients: AtomicU64::new(0),
            host: local.to_string(),
        });
        let sh = shared.clone();
        std::thread::Builder::new()
            .name("web-accept".into())
            .spawn(move || {
                for c in l.incoming().flatten() {
                    let sh = sh.clone();
                    let _ = std::thread::Builder::new()
                        .name("web-conn".into())
                        .spawn(move || {
                            let _ = serve(c, sh);
                        });
                }
            })
            .map_err(|e| e.to_string())?;
        Ok(Server {
            addr: local,
            shared,
        })
    }

    /// The page's URL.
    pub fn url(&self) -> String {
        if self.addr.ip().is_unspecified() {
            format!("http://127.0.0.1:{}/", self.addr.port())
        } else {
            format!("http://{}/", self.addr)
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Pages connected now.
    pub fn clients(&self) -> u64 {
        self.shared.clients.load(Ordering::Relaxed)
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Everything the pages sent since the last call.
    pub fn take_inbox(&self) -> Vec<In> {
        std::mem::take(&mut *self.shared.inbox.lock().unwrap())
    }

    /// A new LCD frame (0x00RRGGBB pixels); each page gets the tiles that changed for it.
    pub fn frame(&self, w: usize, h: usize, px: Vec<u32>) {
        let mut p = self.shared.pubs.lock().unwrap();
        p.frame = Some(Arc::new((w, h, px)));
        p.frame_gen += 1;
        drop(p);
        self.shared.cv.notify_all();
    }

    /// The newest status. A page that falls behind gets only the latest one, except that a
    /// status with errors goes into the ordered stream: the next status does not replace it.
    /// The rest of a status is the present state, so only the level peaks of a replaced one
    /// are lost (a moment of the meters).
    pub fn status(&self, s: &Status) {
        let json = Arc::new(s.to_json());
        if !s.errors.is_empty() {
            return self.event(Out::Text(json));
        }
        let mut p = self.shared.pubs.lock().unwrap();
        p.status = json;
        p.status_gen += 1;
        drop(p);
        self.shared.cv.notify_all();
    }

    // TRLC-LINKS: REQ-SIM-053
    /// The unit's MIDI out bytes (DIN), shown and forwarded by the page.
    pub fn midi_out(&self, bytes: &[u8]) {
        if bytes.is_empty() {
            return;
        }
        let b: Vec<String> = bytes.iter().map(|x| x.to_string()).collect();
        self.event(Out::Text(Arc::new(format!(
            "{{\"t\":\"midi\",\"b\":[{}]}}",
            b.join(",")
        ))));
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Console text for the page's log.
    pub fn console(&self, text: &str) {
        if !text.is_empty() {
            self.event(Out::Text(Arc::new(format!(
                "{{\"t\":\"console\",\"s\":{}}}",
                json_str(text)
            ))));
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// The back end cannot read the uploaded file: the page decodes it and sends PCM.
    pub fn refuse_file(&self, why: &str) {
        self.event(Out::Text(Arc::new(format!(
            "{{\"t\":\"wav-refused\",\"e\":{}}}",
            json_str(why)
        ))));
    }

    // TRLC-LINKS: REQ-SIM-053
    fn audio_chunk(&self, b: Vec<u8>) {
        self.event(Out::Bin(Arc::new(b)));
    }

    // TRLC-LINKS: REQ-SIM-023
    fn event(&self, o: Out) {
        let mut p = self.shared.pubs.lock().unwrap();
        p.seq += 1;
        let s = p.seq;
        p.events.push_back((s, o));
        // about 3 s of audio for a page that fell behind; one that is further behind loses
        // the oldest events of every kind
        while p.events.len() > 400 {
            p.events.pop_front();
        }
        drop(p);
        self.shared.cv.notify_all();
    }
}

/// Collects output frames and sends them in [`CHUNK`]-frame messages.
#[derive(Debug, Default)]
pub struct AudioOut {
    buf: Vec<i16>,
    /// Peak since the last [`AudioOut::take_peak`].
    peak: f32,
}

impl AudioOut {
    // TRLC-LINKS: REQ-SIM-053
    /// One frame: main L/R, phones L/R.
    pub fn push(&mut self, s: &Server, main: (f32, f32), phones: (f32, f32)) {
        let q = |x: f32| (x.clamp(-1.0, 1.0) * 32767.0) as i16;
        self.peak = self.peak.max(main.0.abs()).max(main.1.abs());
        self.buf
            .extend([q(main.0), q(main.1), q(phones.0), q(phones.1)]);
        if self.buf.len() >= CHUNK * 4 {
            let mut b = Vec::with_capacity(2 + CHUNK * 8);
            b.extend_from_slice(&[2, 4]);
            for x in self.buf.drain(..CHUNK * 4) {
                b.extend_from_slice(&x.to_le_bytes());
            }
            s.audio_chunk(b);
        }
    }

    // TRLC-LINKS: REQ-SIM-053
    pub fn take_peak(&mut self) -> f32 {
        std::mem::take(&mut self.peak)
    }
}

/// The status line the page shows.
#[derive(Clone, Debug, Default)]
pub struct Status {
    /// `"sim"` (the simulator: speed, pause, real-time cap) or `"native"`.
    pub kind: &'static str,
    /// Shown in the header, e.g. "UX mode: native host UI + native DSP, not cycle-exact".
    pub mode: String,
    /// Time of the unit (simulated or native) and wall time, in seconds.
    pub time: f64,
    pub wall: f64,
    /// Unit seconds per wall second over the last ~1.5 s (negative: not known yet).
    pub ratio: f64,
    pub paused: bool,
    pub throttle: bool,
    /// The DSPs run (audio comes).
    pub dsps: bool,
    /// LED rings 0-11: channels c0 = blue, c1 = green, c2 = red, 0..1.
    pub leds: Vec<[f32; 3]>,
    pub level_in: f32,
    pub level_out: f32,
    pub voices: usize,
    /// Position and length of the input file, seconds.
    pub file: Option<(f64, f64)>,
    pub mic: bool,
    pub errors: Vec<String>,
    pub clients: u64,
}

impl Status {
    pub fn to_json(&self) -> String {
        let leds: Vec<String> = self
            .leds
            .iter()
            .map(|c| format!("[{:.3},{:.3},{:.3}]", c[0], c[1], c[2]))
            .collect();
        let errs: Vec<String> = self.errors.iter().map(|e| json_str(e)).collect();
        let file = match self.file {
            Some((p, n)) => format!("[{p:.2},{n:.2}]"),
            None => "null".into(),
        };
        format!(
            "{{\"t\":\"status\",\"kind\":{},\"mode\":{},\"sim\":{:.4},\"wall\":{:.3},\"ratio\":{:.4},\"paused\":{},\"throttle\":{},\"dsps\":{},\"leds\":[{}],\"in\":{:.3},\"out\":{:.3},\"voices\":{},\"file\":{},\"mic\":{},\"errors\":[{}],\"clients\":{}}}",
            json_str(self.kind),
            json_str(&self.mode),
            self.time,
            self.wall,
            self.ratio,
            self.paused,
            self.throttle,
            self.dsps,
            leds.join(","),
            self.level_in,
            self.level_out,
            self.voices,
            file,
            self.mic,
            errs.join(","),
            self.clients,
        )
    }
}

/// A unit input from a page line (for back ends other than the simulator, which parses the
/// same lines with its script parser). Indices as in `board::script`: footswitches 1-12,
/// panel switches 0-19, encoders 0-7, touch sensors 0-11, pedal ADC channels 2, 5, 7.
#[derive(Clone, Debug, PartialEq)]
pub enum Input {
    Footswitch { n: u8, pressed: bool },
    Toe { pressed: bool },
    Switch { index: u8, pressed: bool },
    Encoder { index: u8, detents: i32 },
    Touch { index: u8, on: bool },
    Pedal { channel: u8, position: f32 },
    Midi(Vec<u8>),
}

/// The words of an input line, for argument parsing with the line in error messages.
struct Args<'a> {
    w: &'a [&'a str],
    line: &'a str,
}

impl Args<'_> {
    // TRLC-LINKS: REQ-SIM-023
    /// Word `i` as an integer.
    fn num(&self, i: usize) -> Result<i64, String> {
        self.w
            .get(i)
            .and_then(|x| x.parse().ok())
            .ok_or(format!("{}: number expected", self.line))
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Word `i` as an index 0-255 (clamped).
    fn index(&self, i: usize) -> Result<u8, String> {
        Ok(self.num(i)?.clamp(0, 255) as u8)
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Word `i` as a press (`press`/`on`) or release (`release`/`off`).
    fn state(&self, i: usize) -> Result<bool, String> {
        match self.w.get(i).copied() {
            Some("press" | "on") => Ok(true),
            Some("release" | "off") => Ok(false),
            _ => Err(format!("{}: press/release expected", self.line)),
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    /// `fs N press|release`, N 1-12.
    fn footswitch(&self) -> Result<Input, String> {
        let n = self.num(1)?;
        if !(1..=12).contains(&n) {
            return Err(format!("{}: footswitch 1-12", self.line));
        }
        Ok(Input::Footswitch {
            n: n as u8,
            pressed: self.state(2)?,
        })
    }

    // TRLC-LINKS: REQ-SIM-023
    /// `switch I press|release` and `touch I on|off`.
    fn button(&self) -> Result<Input, String> {
        let index = self.index(1)?;
        let on = self.state(2)?;
        Ok(match self.w[0] {
            "switch" => Input::Switch { index, pressed: on },
            _ => Input::Touch { index, on },
        })
    }

    // TRLC-LINKS: REQ-SIM-023
    /// `pedal C POSITION`, channel 0-7, position 0-1 (clamped).
    fn pedal(&self) -> Result<Input, String> {
        Ok(Input::Pedal {
            channel: self.num(1)?.clamp(0, 7) as u8,
            position: self
                .w
                .get(2)
                .and_then(|x| x.parse::<f32>().ok())
                .ok_or(format!("{}: position", self.line))?
                .clamp(0.0, 1.0),
        })
    }

    // TRLC-LINKS: REQ-SIM-023
    /// `midi HH HH ...` (hex bytes).
    fn midi(&self) -> Result<Input, String> {
        self.w[1..]
            .iter()
            .map(|h| u8::from_str_radix(h, 16))
            .collect::<Result<Vec<u8>, _>>()
            .map(Input::Midi)
            .map_err(|_| format!("{}: hex bytes", self.line))
    }
}

// TRLC-LINKS: REQ-SIM-023
/// Parse one input line; `Err` for anything else (including `web` commands).
pub fn parse_input(line: &str) -> Result<Input, String> {
    let w: Vec<&str> = line.split_whitespace().collect();
    let a = Args { w: &w, line };
    match w.first().copied() {
        Some("fs") => a.footswitch(),
        Some("toe") => Ok(Input::Toe {
            pressed: a.state(1)?,
        }),
        Some("switch" | "touch") => a.button(),
        Some("encoder") => Ok(Input::Encoder {
            index: a.index(1)?,
            detents: a.num(2)?.clamp(-1000, 1000) as i32,
        }),
        Some("pedal") => a.pedal(),
        Some("midi") => a.midi(),
        _ => Err(format!("{line}: not an input")),
    }
}

// TRLC-LINKS: REQ-SIM-053
/// The instrument's `web` commands, shared by the back ends: returns true if `line` was one
/// (`web note on N V [DELAY_MS]`, `web note off N`, `web sustain on|off`, `web panic`,
/// `web gain G`, `web file-loop on|off`, `web file-stop`, `web mic on|off`).
pub fn instrument_command(g: &mut guitar::Guitar, line: &str) -> Result<bool, String> {
    let w: Vec<&str> = line.split_whitespace().collect();
    if w.first() != Some(&"web") {
        return Ok(false);
    }
    let on = matches!(w.get(2).copied(), Some("on" | "1" | "true"));
    match w.get(1).copied() {
        Some("note") => web_note(g, &w, line)?,
        Some(s @ ("sustain" | "file-loop" | "mic")) => web_switch(g, s, on),
        Some("panic") => g.all_off(),
        Some("gain") => g.gain = web_num(&w, 2, line)?.clamp(0.0, 8.0),
        Some("file-stop") => g.stop_file(),
        _ => return Ok(false),
    }
    Ok(true)
}

// TRLC-LINKS: REQ-SIM-053
/// Word `i` of a `web` command as a number.
fn web_num(w: &[&str], i: usize, line: &str) -> Result<f32, String> {
    w.get(i)
        .and_then(|x| x.parse().ok())
        .ok_or(format!("number expected: {line}"))
}

// TRLC-LINKS: REQ-SIM-053
/// `web note on N V [DELAY_MS]` (velocity 0 is a note off) and `web note off N`.
fn web_note(g: &mut guitar::Guitar, w: &[&str], line: &str) -> Result<(), String> {
    let n = web_num(w, 3, line)?.clamp(0.0, 127.0) as u8;
    let v = if w.get(2) == Some(&"on") {
        web_num(w, 4, line).unwrap_or(100.0).clamp(0.0, 127.0) as u8
    } else {
        0
    };
    if v == 0 {
        g.note_off(n)
    } else {
        g.note_on(n, v, web_num(w, 5, line).unwrap_or(0.0))
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-053
/// `web sustain|file-loop|mic on|off`.
fn web_switch(g: &mut guitar::Guitar, what: &str, on: bool) {
    match what {
        "sustain" => g.set_sustain(on),
        "file-loop" => g.file_loop = on,
        _ => g.mic_on = on,
    }
}

// TRLC-LINKS: REQ-SIM-023
/// `s` as a JSON string literal (RFC 8259 §7).
pub fn json_str(s: &str) -> String {
    let mut o = String::from("\"");
    for c in s.chars() {
        json_escape(&mut o, c);
    }
    o.push('"');
    o
}

// TRLC-LINKS: REQ-SIM-023
/// Append `c` to a JSON string literal, escaped where JSON requires it.
fn json_escape(o: &mut String, c: char) {
    match c {
        '"' => o.push_str("\\\""),
        '\\' => o.push_str("\\\\"),
        '\n' => o.push_str("\\n"),
        '\r' => o.push_str("\\r"),
        '\t' => o.push_str("\\t"),
        c if (c as u32) < 0x20 => o.push_str(&format!("\\u{:04x}", c as u32)),
        c => o.push(c),
    }
}

// TRLC-LINKS: REQ-SIM-023
/// Requests must name this server (a page of another site cannot reach it through DNS
/// rebinding) and, for the WebSocket, come from its own page.
fn same_site(req: &ws::Request, host: &str) -> bool {
    let port = host.rsplit(':').next().unwrap_or("");
    let local = [
        format!("localhost:{port}"),
        format!("127.0.0.1:{port}"),
        format!("[::1]:{port}"),
    ];
    let ok_host = |h: &str| h == host || local.iter().any(|l| l == h);
    let Some(h) = req.header("host") else {
        return false;
    };
    if !ok_host(h) {
        return false;
    }
    match req.header("origin") {
        None => true,
        Some(o) => o
            .strip_prefix("http://")
            .is_some_and(|rest| ok_host(rest.trim_end_matches('/'))),
    }
}

// TRLC-LINKS: REQ-SIM-023
fn serve(mut c: TcpStream, sh: Arc<Shared>) -> std::io::Result<()> {
    c.set_nodelay(true)?;
    let req = ws::read_request(&mut c)?;
    if !same_site(&req, &sh.host) {
        c.write_all(b"HTTP/1.1 403 Forbidden\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")?;
        return Ok(());
    }
    let path = req.path.split('?').next().unwrap_or("");
    let upgrade = req
        .header("upgrade")
        .is_some_and(|u| u.eq_ignore_ascii_case("websocket"));
    match (req.method.as_str(), path, upgrade) {
        ("GET", "/ws", true) => {
            let key = req.header("sec-websocket-key").unwrap_or("");
            write!(
                c,
                "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {}\r\n\r\n",
                ws::accept_key(key)
            )?;
            websocket(c, sh)
        }
        ("GET", "/" | "/index.html", false) => {
            write!(
                c,
                "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nContent-Length: {}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
                PAGE.len()
            )?;
            c.write_all(PAGE.as_bytes())
        }
        _ => {
            c.write_all(b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
        }
    }
}

// TRLC-LINKS: REQ-SIM-023
fn websocket(c: TcpStream, sh: Arc<Shared>) -> std::io::Result<()> {
    sh.clients.fetch_add(1, Ordering::Relaxed);
    let alive = Arc::new(AtomicBool::new(true));
    let w = Arc::new(Mutex::new(c.try_clone()?));
    let (sh2, alive2, w2) = (sh.clone(), alive.clone(), w.clone());
    let writer = std::thread::Builder::new()
        .name("web-send".into())
        .spawn(move || {
            let _ = sender(&sh2, &alive2, &w2);
            alive2.store(false, Ordering::Relaxed);
            let _ = w2.lock().unwrap().shutdown(std::net::Shutdown::Both);
        })?;
    let mut r = c;
    let res = receiver(&mut r, &sh, (&alive, &w));
    alive.store(false, Ordering::Relaxed);
    sh.cv.notify_all();
    let _ = writer.join();
    sh.clients.fetch_sub(1, Ordering::Relaxed);
    res
}

// TRLC-LINKS: REQ-SIM-023
/// Per page: take its messages into the inbox (text lines, file/mic/PCM uploads), answer
/// pings, until it closes or the sender stops (`alive`).
fn receiver(
    r: &mut TcpStream,
    sh: &Shared,
    (alive, w): (&AtomicBool, &Mutex<TcpStream>),
) -> std::io::Result<()> {
    while alive.load(Ordering::Relaxed) {
        match ws::read_message(r)? {
            ws::Message::Text(t) => sh.inbox.lock().unwrap().push(In::Line(t)),
            ws::Message::Binary(b) => sh.inbox.lock().unwrap().extend(upload(&b)),
            ws::Message::Ping(p) => w.lock().unwrap().write_all(&ws::frame(0xA, &p))?,
            ws::Message::Close => break,
        }
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-053
/// A binary message from the page: type byte 1 audio file, 2 microphone samples, 3 PCM
/// (f32 LE); None for an empty or unknown message.
fn upload(b: &[u8]) -> Option<In> {
    let (&kind, body) = b.split_first()?;
    let f32s = |b: &[u8]| -> Vec<f32> {
        b.chunks_exact(4)
            .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
            .collect()
    };
    match kind {
        1 => Some(In::File(body.to_vec())),
        2 => Some(In::Mic(f32s(body))),
        3 => Some(In::Pcm(f32s(body))),
        _ => None,
    }
}

/// What a page has seen of the published state: frame and status generations, event sequence.
struct Seen {
    fgen: u64,
    sgen: u64,
    seq: u64,
}

// TRLC-LINKS: REQ-SIM-023
/// Per page: send the newest status, the screen as changed tiles, and the event stream.
fn sender(sh: &Shared, alive: &AtomicBool, w: &Mutex<TcpStream>) -> std::io::Result<()> {
    let mut last_frame: Option<Frame> = None;
    // start with the events from now on (no stale audio)
    let mut seen = Seen {
        fgen: 0,
        sgen: 0,
        seq: sh.pubs.lock().unwrap().seq,
    };
    ws::send_text(
        &mut *w.lock().unwrap(),
        "{\"t\":\"hello\",\"w\":800,\"h\":480}",
    )?;
    while alive.load(Ordering::Relaxed) {
        let (frame, status, events) = next_updates(sh, alive, &mut seen);
        let mut out = w.lock().unwrap();
        send_events(&mut out, events)?;
        if let Some(s) = status {
            ws::send_text(&mut *out, &s)?;
        }
        if let Some(f) = frame {
            send_frame(&mut out, &f, last_frame.as_deref())?;
            last_frame = Some(f);
        }
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-023
/// Wait (up to 500 ms) for something the page has not seen, then take it: the new frame and
/// status, if any, and the events after `seen.seq`.
fn next_updates(
    sh: &Shared,
    alive: &AtomicBool,
    seen: &mut Seen,
) -> (Option<Frame>, Option<Arc<String>>, Vec<Out>) {
    let mut p = sh.pubs.lock().unwrap();
    while p.frame_gen == seen.fgen && p.status_gen == seen.sgen && p.seq == seen.seq {
        let (q, t) = sh.cv.wait_timeout(p, Duration::from_millis(500)).unwrap();
        p = q;
        if t.timed_out() || !alive.load(Ordering::Relaxed) {
            break;
        }
    }
    let frame = (p.frame_gen != seen.fgen)
        .then(|| p.frame.clone())
        .flatten();
    seen.fgen = p.frame_gen;
    let status = (p.status_gen != seen.sgen).then(|| p.status.clone());
    seen.sgen = p.status_gen;
    let ev: Vec<Out> = p
        .events
        .iter()
        .filter(|(s, _)| *s > seen.seq)
        .map(|(_, o)| o.clone())
        .collect();
    seen.seq = p.seq;
    (frame, status, ev)
}

// TRLC-LINKS: REQ-SIM-023
/// Send published events in order.
fn send_events(out: &mut TcpStream, events: Vec<Out>) -> std::io::Result<()> {
    for e in events {
        match e {
            Out::Text(t) => ws::send_text(out, &t)?,
            Out::Bin(b) => ws::send_binary(out, &b)?,
        }
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-023
/// Send the tiles of frame `f` that differ from `last` (nothing if none do).
fn send_frame(
    out: &mut TcpStream,
    f: &(usize, usize, Vec<u32>),
    last: Option<&(usize, usize, Vec<u32>)>,
) -> std::io::Result<()> {
    match tiles(last, f) {
        Some(msg) => ws::send_binary(out, &msg),
        None => Ok(()),
    }
}

// TRLC-LINKS: REQ-SIM-023
/// The tiles of `cur` that differ from `prev` (all of them for a first or resized frame):
/// `[1, w lo, w hi, h lo, h hi]`, then per tile `x/32, y/16` (u8 each), its byte length (u32
/// LE) and runs `count (u8, 1-255), r, g, b`, tile rows left to right. None if nothing changed.
pub fn tiles(
    prev: Option<&(usize, usize, Vec<u32>)>,
    cur: &(usize, usize, Vec<u32>),
) -> Option<Vec<u8>> {
    let (w, h) = (cur.0, cur.1);
    let prev = prev.filter(|p| p.0 == w && p.1 == h);
    let mut msg = vec![1, w as u8, (w >> 8) as u8, h as u8, (h >> 8) as u8];
    let mut any = false;
    let (tw, th) = (w.div_ceil(TILE_W), h.div_ceil(TILE_H));
    for (tx, ty) in (0..th).flat_map(|ty| (0..tw).map(move |tx| (tx, ty))) {
        let (x0, y0) = (tx * TILE_W, ty * TILE_H);
        let r = (x0..(x0 + TILE_W).min(w), y0..(y0 + TILE_H).min(h));
        if tile_changed(prev, cur, &r) {
            any = true;
            msg.extend_from_slice(&[tx as u8, ty as u8]);
            encode_tile(&mut msg, cur, r);
        }
    }
    any.then_some(msg)
}

// TRLC-LINKS: REQ-SIM-023
/// Whether the tile with columns `r.0` and rows `r.1` differs between `prev` (None: no
/// comparable previous frame) and `cur`.
fn tile_changed(
    prev: Option<&(usize, usize, Vec<u32>)>,
    cur: &(usize, usize, Vec<u32>),
    r: &(std::ops::Range<usize>, std::ops::Range<usize>),
) -> bool {
    let (w, xs) = (cur.0, &r.0);
    prev.is_none_or(|p| {
        r.1.clone().any(|y| {
            cur.2[y * w + xs.start..y * w + xs.end] != p.2[y * w + xs.start..y * w + xs.end]
        })
    })
}

// TRLC-LINKS: REQ-SIM-023
/// Append one tile (columns `r.0`, rows `r.1`) of `cur`: its byte length (u32 LE) and its
/// pixels as runs `count, r, g, b`, rows left to right.
fn encode_tile(
    msg: &mut Vec<u8>,
    cur: &(usize, usize, Vec<u32>),
    r: (std::ops::Range<usize>, std::ops::Range<usize>),
) {
    msg.extend_from_slice(&[0, 0, 0, 0]);
    let at = msg.len() - 4;
    let (w, xs) = (cur.0, r.0);
    let mut run: Option<(u32, u8)> = None;
    for &c in r.1.flat_map(|y| &cur.2[y * w + xs.start..y * w + xs.end]) {
        run = Some(match run {
            Some((rc, n)) if rc == c && n < 255 => (rc, n + 1),
            _ => {
                push_run(msg, run);
                (c, 1)
            }
        });
    }
    push_run(msg, run);
    let len = (msg.len() - at - 4) as u32;
    msg[at..at + 4].copy_from_slice(&len.to_le_bytes());
}

// TRLC-LINKS: REQ-SIM-023
/// Append a finished run `(colour, count)` as `count, r, g, b` (nothing for no run).
fn push_run(msg: &mut Vec<u8>, run: Option<(u32, u8)>) {
    if let Some((rc, n)) = run {
        msg.extend_from_slice(&[n, (rc >> 16) as u8, (rc >> 8) as u8, rc as u8]);
    }
}

/// Test support: a WebSocket client of a [`Server`] (used by this crate's and the back ends'
/// tests).
pub mod client {
    use std::io::{BufRead, BufReader, Read, Write};
    use std::net::{SocketAddr, TcpStream};

    /// How long [`Client::read`] waits: a message that never comes fails a test, it does not
    /// hang it. Long, as the tests also run on busy computers.
    pub const PATIENCE: std::time::Duration = std::time::Duration::from_secs(120);

    #[derive(Debug)]
    pub struct Client {
        w: TcpStream,
        r: BufReader<TcpStream>,
    }

    impl Client {
        // TRLC-LINKS: REQ-SIM-023
        pub fn connect(a: SocketAddr) -> std::io::Result<Self> {
            let mut w = TcpStream::connect(a)?;
            w.set_read_timeout(Some(PATIENCE))?;
            write!(
                w,
                "GET /ws HTTP/1.1\r\nHost: {a}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n"
            )?;
            let mut r = BufReader::new(w.try_clone()?);
            let mut line = String::new();
            r.read_line(&mut line)?;
            if !line.starts_with("HTTP/1.1 101") {
                return Err(std::io::Error::other(line));
            }
            while line != "\r\n" {
                line.clear();
                r.read_line(&mut line)?;
            }
            Ok(Client { w, r })
        }

        // TRLC-LINKS: REQ-SIM-023
        /// Next message: (opcode, payload).
        pub fn read(&mut self) -> std::io::Result<(u8, Vec<u8>)> {
            let mut h = [0u8; 2];
            self.r.read_exact(&mut h)?;
            let mut n = (h[1] & 127) as usize;
            if n == 126 {
                let mut e = [0u8; 2];
                self.r.read_exact(&mut e)?;
                n = u16::from_be_bytes(e) as usize;
            } else if n == 127 {
                let mut e = [0u8; 8];
                self.r.read_exact(&mut e)?;
                n = u64::from_be_bytes(e) as usize;
            }
            let mut p = vec![0u8; n];
            self.r.read_exact(&mut p)?;
            Ok((h[0] & 15, p))
        }

        // TRLC-LINKS: REQ-SIM-023
        /// Next text message containing `needle` (others skipped), within `max` messages; a
        /// failed read says on stderr what was awaited.
        pub fn text_with(&mut self, needle: &str, max: usize) -> Option<String> {
            (0..max)
                .map_while(|_| {
                    self.read()
                        .inspect_err(|e| eprintln!("waiting for a message with {needle}: {e}"))
                        .ok()
                })
                .filter(|(op, _)| *op == 1)
                .map(|(_, p)| String::from_utf8_lossy(&p).into_owned())
                .find(|t| t.contains(needle))
        }

        // TRLC-LINKS: REQ-SIM-023
        /// Send a masked frame (opcode 1 text, 2 binary).
        pub fn send(&mut self, op: u8, p: &[u8]) -> std::io::Result<()> {
            let m = [9u8, 8, 7, 6];
            let mut f = vec![0x80 | op];
            if p.len() < 126 {
                f.push(0x80 | p.len() as u8);
            } else {
                f.push(0x80 | 126);
                f.extend_from_slice(&(p.len() as u16).to_be_bytes());
            }
            f.extend_from_slice(&m);
            f.extend(p.iter().enumerate().map(|(i, b)| b ^ m[i & 3]));
            self.w.write_all(&f)
        }

        // TRLC-LINKS: REQ-SIM-023
        pub fn send_text(&mut self, t: &str) -> std::io::Result<()> {
            self.send(1, t.as_bytes())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Read;

    #[test]
    fn tiles_send_only_what_changed() {
        let a = (800usize, 480usize, vec![0x0010_2030u32; 800 * 480]);
        let full = tiles(None, &a).unwrap();
        // 25 x 30 tiles, each two runs of 255 + 2 (512 pixels), 4 bytes per run, 6 per header
        assert_eq!(full.len(), 5 + 750 * (6 + 3 * 4));
        assert!(tiles(Some(&a), &a).is_none());
        let mut b = a.clone();
        b.2[100 * 800 + 100] = 0x00FF_FFFF;
        let d = tiles(Some(&a), &b).unwrap();
        assert_eq!(&d[5..7], &[3, 6]);
        // runs of 132, 1, 255 and 124 pixels
        assert_eq!(d.len(), 5 + 6 + 4 * 4);
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn requests_from_other_sites_are_refused() {
        let req = |host: &str, origin: Option<&str>| {
            let mut h = vec![("host".to_string(), host.to_string())];
            if let Some(o) = origin {
                h.push(("origin".into(), o.into()));
            }
            ws::Request {
                method: "GET".into(),
                path: "/ws".into(),
                headers: h,
            }
        };
        let me = "127.0.0.1:8080";
        assert!(same_site(&req("127.0.0.1:8080", None), me));
        assert!(same_site(
            &req("localhost:8080", Some("http://localhost:8080")),
            me
        ));
        assert!(!same_site(&req("evil.example:8080", None), me));
        assert!(!same_site(
            &req("127.0.0.1:8080", Some("http://evil.example")),
            me
        ));
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn input_lines() {
        assert_eq!(
            parse_input("fs 3 press"),
            Ok(Input::Footswitch {
                n: 3,
                pressed: true
            })
        );
        assert!(parse_input("fs 13 press").is_err());
        assert_eq!(
            parse_input("encoder 7 -2"),
            Ok(Input::Encoder {
                index: 7,
                detents: -2
            })
        );
        assert_eq!(
            parse_input("pedal 7 0.25"),
            Ok(Input::Pedal {
                channel: 7,
                position: 0.25
            })
        );
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn midi_and_other_lines() {
        assert_eq!(
            parse_input("midi 90 3c 7f"),
            Ok(Input::Midi(vec![0x90, 0x3c, 0x7f]))
        );
        assert!(parse_input("screenshot x.png").is_err());
        assert_eq!(
            parse_input("switch 2 release"),
            Ok(Input::Switch {
                index: 2,
                pressed: false
            })
        );
        assert_eq!(
            parse_input("touch 300 on"),
            Ok(Input::Touch {
                index: 255,
                on: true
            })
        );
    }

    // TRLC-LINKS: REQ-SIM-053
    #[test]
    fn instrument_commands() {
        let mut g = guitar::Guitar::default();
        assert_eq!(instrument_command(&mut g, "web note on 45 90"), Ok(true));
        assert_eq!(g.voices(), 1);
        assert_eq!(instrument_command(&mut g, "web pause on"), Ok(false));
        assert_eq!(instrument_command(&mut g, "fs 1 press"), Ok(false));
    }

    // TRLC-LINKS: REQ-SIM-023
    /// A page that is slower than the producer still gets the errors of a status that newer
    /// ones have followed.
    #[test]
    fn errors_reach_a_page_that_falls_behind() {
        let s = Server::start("127.0.0.1:0").unwrap();
        let mut seen = Seen {
            fgen: 0,
            sgen: 0,
            seq: 0,
        };
        let errors = vec!["not an input action".to_string()];
        s.status(&Status {
            errors,
            ..Status::default()
        });
        s.status(&Status::default());
        let (_, status, events) = next_updates(&s.shared, &AtomicBool::new(true), &mut seen);
        assert!(status.is_some_and(|t| t.contains("\"errors\":[]")));
        assert!(matches!(
            events.as_slice(),
            [Out::Text(t)] if t.contains("not an input action")
        ));
    }

    #[test]
    fn page_status_and_inputs_over_a_socket() {
        let s = Server::start("127.0.0.1:0").unwrap();
        assert_eq!(s.url(), format!("http://{}/", s.addr));
        let get = |host: &str| {
            let mut c = TcpStream::connect(s.addr).unwrap();
            c.set_read_timeout(Some(client::PATIENCE)).unwrap();
            write!(c, "GET / HTTP/1.1\r\nHost: {host}\r\n\r\n").unwrap();
            let mut t = String::new();
            c.read_to_string(&mut t).expect("the answer to GET /");
            t
        };
        let page = get(&s.addr.to_string());
        assert!(page.starts_with("HTTP/1.1 200") && page.contains("id=\"lcd\""));
        assert!(get("attacker.example").starts_with("HTTP/1.1 403"));
        let mut c = client::Client::connect(s.addr).unwrap();
        assert!(c.text_with("\"hello\"", 1).is_some());
        c.send_text("fs 1 press").unwrap();
        c.send(2, &[3, 0, 0, 128, 63]).unwrap(); // PCM: one sample 1.0
        let mut got = Vec::new();
        for _ in 0..100 {
            got.extend(s.take_inbox());
            if got.len() >= 2 {
                break;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        assert!(matches!(&got[0], In::Line(l) if l == "fs 1 press"));
        assert!(matches!(&got[1], In::Pcm(p) if p == &[1.0]));
        let st = Status {
            kind: "native",
            mode: "UX".into(),
            leds: vec![[0.0, 1.0, 0.5]; 12],
            ..Default::default()
        };
        s.status(&st);
        let t = c.text_with("\"status\"", 10).unwrap();
        assert!(t.contains("\"kind\":\"native\"") && t.contains("[0.000,1.000,0.500]"));
        s.frame(800, 480, vec![0; 800 * 480]);
        let (op, p) = c.read().unwrap();
        assert_eq!((op, p[0]), (2, 1));
        let mut a = AudioOut::default();
        for _ in 0..CHUNK {
            a.push(&s, (0.5, -0.5), (0.0, 0.0));
        }
        let (op, p) = c.read().unwrap();
        assert_eq!((op, p[0], p.len()), (2, 2, 2 + CHUNK * 8));
        assert_eq!(i16::from_le_bytes([p[2], p[3]]), 16383);
    }
}
