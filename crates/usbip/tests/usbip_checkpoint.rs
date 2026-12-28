// ENGMODEL-OWNER-UNIT: FU-USBIP
//! Checkpoints of the USB/IP exporter: a state is only taken with no transfer in flight, a
//! restored exporter continues the session without a port reset or re-enumeration (the client
//! imports again), and a run continued from a checkpoint gives the same replies and host state
//! as an uninterrupted one.

use sim_core::{Ps, PS_PER_MS};
use std::net::SocketAddr;
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};
use usbip::client::{self, Client, Transfer};
use usbip::host::SLOT_PS;
use usbip::proto;
use usbip::server::{ExportConfig, Exporter, ExporterState, LOG_MAGIC};
use usbip::testdev::ModelDevice;
use usbip::trace::{BusEvent, TraceEvent, TraceSink};

fn ms(n: u64) -> Ps {
    n.saturating_mul(PS_PER_MS)
}

#[derive(Clone, Default)]
struct Events(Arc<Mutex<Vec<TraceEvent>>>);
impl TraceSink for Events {
    fn event(&mut self, ev: &TraceEvent) {
        self.0.lock().unwrap().push(ev.clone());
    }
}
impl Events {
    fn resets(&self) -> usize {
        self.0
            .lock()
            .unwrap()
            .iter()
            .filter(|e| {
                matches!(
                    e,
                    TraceEvent::Bus {
                        ev: BusEvent::ResetStart | BusEvent::Vbus(_),
                        ..
                    }
                )
            })
            .count()
    }
}

/// The state survives its file encoding unchanged (feature `snapshot`).
fn through_file(st: ExporterState) -> ExporterState {
    #[cfg(feature = "snapshot")]
    {
        let b = st.encode().unwrap();
        let back = ExporterState::decode(&b).unwrap();
        assert_eq!(back, st);
        assert!(ExporterState::decode(b.get(1..).unwrap()).is_err());
        back
    }
    #[cfg(not(feature = "snapshot"))]
    st
}

type Er = Result<(), String>;

fn er(x: std::io::Error) -> String {
    x.to_string()
}

/// Bulk OUT `msg` on EP 1 and read the echo on 0x81.
fn echo(c: &mut Client, msg: &[u8]) -> Er {
    let n = msg.len();
    if c.bulk_out(1, msg).map_err(er)?.actual as usize != n {
        return Err(format!("bulk out {n}"));
    }
    if c.bulk_in(0x81, 4096).map_err(er)?.data != msg {
        return Err(format!("echo of {n} bytes"));
    }
    Ok(())
}

/// Client before the checkpoint: one packet each way (both toggles DATA1 at the
/// checkpoint), then an IN that stays pending (nothing to echo) until the main thread has
/// checked the deferral; then unlink it.
fn before_checkpoint(
    c: &mut Client,
    to_main: &Sender<&str>,
    from_main: &Receiver<SocketAddr>,
) -> Er {
    let msg: Vec<u8> = (0..300u32).map(|i| i.to_le_bytes()[0] ^ 0x5A).collect();
    echo(c, &msg)?;
    let s = c.submit(pending_in()).map_err(er)?;
    to_main.send("pending").unwrap();
    from_main.recv().map_err(|_| "main gone".to_string())?;
    let u = c.unlink(s).map_err(er)?;
    let r = c.recv().map_err(er)?;
    if (r.cmd, r.seq, r.status) != (proto::RET_UNLINK, u, -proto::ECONNRESET) {
        return Err(format!("unlink reply {r:?}"));
    }
    to_main.send("quiet").unwrap();
    Ok(())
}

/// Client after the restore: the device is listed configured, echo works with the toggles
/// kept, and the configuration is still in effect (GET_CONFIGURATION).
fn after_restore(addr2: SocketAddr) -> Er {
    let l = client::devlist(addr2).map_err(er)?;
    if l.len() != 1 || l.first().map(|d| d.config_value) != Some(1) {
        return Err(format!("devlist after restore {l:?}"));
    }
    let mut c = Client::import(addr2, "1-1").map_err(er)?;
    for n in [1u32, 100, 513, 2000] {
        let msg: Vec<u8> = (0..n).map(|i| i.to_le_bytes()[0]).collect();
        echo(&mut c, &msg)?;
    }
    if c.control_in((0x80, 8, 0, 0).into(), 1).map_err(er)?.data != [1] {
        return Err("configuration after restore".into());
    }
    Ok(())
}

/// A bulk IN on EP 1 the device NAKs while it has nothing to echo.
fn pending_in() -> Transfer<'static> {
    Transfer {
        ep: 1,
        dir_in: true,
        length: 512,
        ..Transfer::default()
    }
}

/// The simulation side of the live test: the device, simulated time and a wall-time guard.
struct Bench {
    dev: ModelDevice,
    t: Ps,
    start: Instant,
    /// What the test waits for (named when the guard ends it).
    awaited: &'static str,
}

impl Bench {
    fn step(&mut self, e: &mut Exporter) {
        e.advance(self.t, &mut self.dev);
        self.t = self.t.saturating_add(SLOT_PS);
        thread::yield_now();
        let waited = self.start.elapsed().as_secs();
        assert!(waited < 30, "waiting for {}", self.awaited);
    }

    /// Step until the client sends `want`.
    fn until_client(&mut self, e: &mut Exporter, from_client: &Receiver<&str>, want: &'static str) {
        self.awaited = want;
        loop {
            self.step(e);
            if let Ok(m) = from_client.try_recv() {
                assert_eq!(m, want);
                return;
            }
        }
    }
}

/// The IN is in flight once the server has applied it; then no state can be taken.
fn check_deferral(b: &mut Bench, e: &mut Exporter) {
    b.awaited = "the pending IN";
    while e.quiescent() {
        b.step(e);
    }
    for _ in 0..50 {
        b.step(e);
        assert!(e.state().is_none(), "no state with an URB in flight");
    }
}

/// A new exporter restored from `st` holds time until the client has imported again (as the
/// run loop does).
fn restore_and_wait(
    b: &mut Bench,
    st: ExporterState,
    to_client: &Sender<SocketAddr>,
) -> (Exporter, Events) {
    let mut e2 = Exporter::bind("127.0.0.1:0", ExportConfig::default()).unwrap();
    let ev = Events::default();
    e2.host.set_trace(Some(Box::new(ev.clone())));
    e2.restore(st).unwrap();
    assert!(e2.ready() && e2.waiting_for_client());
    to_client.send(e2.local_addr().unwrap()).unwrap();
    let sofs = b.dev.sofs;
    while e2.waiting_for_client() {
        e2.poll_inputs(&mut b.dev);
        thread::sleep(Duration::from_millis(1));
        assert!(b.start.elapsed().as_secs() < 30, "no import");
    }
    assert_eq!(b.dev.sofs, sofs, "no bus time while waiting for the client");
    (e2, ev)
}

/// SET_ADDRESS / SET_CONFIGURATION packets the host sent.
fn readdressing(ev: &Events) -> Vec<[u8; 8]> {
    let evs = ev.0.lock().unwrap();
    evs.iter()
        .filter_map(|x| match x {
            TraceEvent::Data {
                data,
                from_host: true,
                ..
            } => data.as_slice().try_into().ok(),
            _ => None,
        })
        .filter(|s: &[u8; 8]| s.first() == Some(&0) && matches!(s.get(1), Some(5) | Some(9)))
        .collect()
}

// TRLC-LINKS: REQ-SIM-020, REQ-SIM-060, REQ-SIM-026, REQ-SIM-027, REQ-SIM-025
/// Live session over TCP: no state while a bulk IN is pending; after the client unlinks it the
/// state is taken; a new exporter restored from it holds time until the client imports again,
/// then bulk echo works on with the same toggles, without any port reset or SET_ADDRESS.
#[test]
fn checkpoint_waits_for_quiet_point_and_session_continues() {
    let mut e = Exporter::bind("127.0.0.1:0", ExportConfig::default()).unwrap();
    let addr = e.local_addr().unwrap();
    let mut b = Bench {
        dev: ModelDevice::new(),
        t: 0,
        start: Instant::now(),
        awaited: "",
    };
    while !e.ready() {
        e.advance(b.t, &mut b.dev);
        b.t = b.t.saturating_add(SLOT_PS);
    }
    let (to_main, from_client) = mpsc::channel::<&'static str>();
    let (to_client, from_main) = mpsc::channel::<SocketAddr>();
    let h = thread::spawn(move || -> Er {
        let mut c = Client::import(addr, "1-1").map_err(er)?;
        before_checkpoint(&mut c, &to_main, &from_main)?;
        // the simulator was "killed": import the restored one at its new address
        let addr2 = from_main.recv().map_err(|x| x.to_string())?;
        drop(c);
        after_restore(addr2)
    });
    b.until_client(&mut e, &from_client, "pending");
    check_deferral(&mut b, &mut e);
    to_client.send(addr).unwrap();
    b.until_client(&mut e, &from_client, "quiet");
    let st = e.state().expect("quiet after the unlink");
    assert!(st.had_client());
    let st = through_file(st);
    let config = b.dev.config;
    drop(e);

    let (mut e2, ev) = restore_and_wait(&mut b, st, &to_client);
    b.awaited = "the end of the client";
    while !h.is_finished() {
        b.step(&mut e2);
    }
    h.join().unwrap().unwrap();
    let resets = ev.resets();
    assert_eq!(resets, 0, "no VBUS change or port reset after the restore");
    let setups = readdressing(&ev);
    assert!(
        setups.is_empty(),
        "SET_ADDRESS/SET_CONFIGURATION after the restore: {setups:x?}"
    );
    assert_eq!(b.dev.config, config);
}

fn log_rec(log: &mut Vec<u8>, (at, kind, conn): (Ps, u8, u64), raw: &[u8]) {
    log.extend(at.to_le_bytes());
    log.push(kind);
    log.extend(conn.to_le_bytes());
    log.extend(u32::try_from(raw.len()).unwrap().to_le_bytes());
    log.extend_from_slice(raw);
}

/// CMD_SUBMIT bulk IN of `len` bytes on EP 1.
fn bulk_in(seq: u32, len: u32) -> Vec<u8> {
    proto::CmdSubmit {
        seq,
        devid: 0x1_0002,
        dir: proto::DIR_IN,
        ep: 1,
        length: len,
        ..Default::default()
    }
    .encode()
}

/// CMD_SUBMIT bulk OUT of `data` on EP 1.
fn bulk_out(seq: u32, data: &[u8]) -> Vec<u8> {
    proto::CmdSubmit {
        seq,
        devid: 0x1_0002,
        dir: proto::DIR_OUT,
        ep: 1,
        length: data.len() as u32,
        data,
        ..Default::default()
    }
    .encode()
}

/// One replayed run: advance slot by slot over `[from, to]`, returning the next time.
fn run((e, dev): (&mut Exporter, &mut ModelDevice), mut t: Ps, to: Ps) -> Ps {
    while t <= to {
        e.advance(t, dev);
        t = t.saturating_add(SLOT_PS);
    }
    t
}

type Recs = Vec<(Ps, u8, Vec<u8>)>;

/// The replayed session: inputs before and after the checkpoint time, and the four echoed
/// patterns.
struct Script {
    before: Recs,
    after: Recs,
    echoes: [Vec<u8>; 4],
}

fn pattern(n: u32, k: u8) -> Vec<u8> {
    (0..n).map(|i| i.to_le_bytes()[0] ^ k).collect()
}

fn script() -> Script {
    let echoes = [
        pattern(1000, 1),
        pattern(511, 2),
        pattern(300, 3),
        pattern(1537, 4),
    ];
    let desc = proto::CmdSubmit {
        seq: 4,
        devid: 0x1_0002,
        dir: proto::DIR_IN,
        length: 18,
        setup: [0x80, 6, 0, 1, 0, 0, 18, 0],
        ..Default::default()
    }
    .encode();
    let before = vec![
        (ms(400), 1, Vec::new()),
        // IN first: it waits (NAK) until the OUT arrives 1 ms later
        (ms(401), 2, bulk_in(1, 4096)),
        (ms(402), 2, bulk_out(2, &echoes[0])),
        (ms(450), 2, desc),
        (ms(500), 2, bulk_out(5, &echoes[1])),
        (ms(500), 2, bulk_in(6, 4096)),
    ];
    let after = vec![
        (ms(650), 2, bulk_out(7, &echoes[2])),
        (ms(651), 2, bulk_in(8, 4096)),
        (ms(700), 2, bulk_out(9, &echoes[3])),
        (ms(701), 2, bulk_in(10, 4096)),
    ];
    Script {
        before,
        after,
        echoes,
    }
}

/// A replay log of `recs` on connection `conn`.
fn log(conn: u64, recs: &[&Recs]) -> Vec<u8> {
    let mut l = LOG_MAGIC.to_vec();
    for r in recs.iter().flat_map(|r| r.iter()) {
        log_rec(&mut l, (r.0, r.1, conn), &r.2);
    }
    l
}

const CHECKPOINT_AT: Ps = 600 * PS_PER_MS;
const END: Ps = 800 * PS_PER_MS;

/// The run without a checkpoint; the IN waiting for data defers a checkpoint at 401 ms.
fn uninterrupted(sc: &Script) -> (Exporter, ModelDevice) {
    let mut ea =
        Exporter::replay(&log(1, &[&sc.before, &sc.after]), ExportConfig::default()).unwrap();
    let mut da = ModelDevice::new();
    let t = run((&mut ea, &mut da), 0, ms(401));
    assert!(ea.ready());
    assert!(
        ea.state().is_none() && !ea.quiescent(),
        "the IN waiting for data defers a checkpoint"
    );
    run((&mut ea, &mut da), t, END);
    assert!(ea.replay_done() && ea.quiescent());
    (ea, da)
}

/// Saved at T, continued by a restored exporter; the client imports again (conn 2) at T.
/// Returns the replies of both parts, the continuing exporter and the device.
fn resumed(sc: &Script) -> (Vec<u8>, Exporter, ModelDevice) {
    let mut eb = Exporter::replay(&log(1, &[&sc.before]), ExportConfig::default()).unwrap();
    let mut db = ModelDevice::new();
    let t = run((&mut eb, &mut db), 0, CHECKPOINT_AT);
    let st = through_file(eb.state().expect("quiet at T"));
    let mut out = eb.replay_output();
    drop(eb);
    let reopen = vec![(CHECKPOINT_AT, 1u8, Vec::new())];
    let mut ec = Exporter::replay(&log(2, &[&reopen, &sc.after]), ExportConfig::default()).unwrap();
    ec.restore(st).unwrap();
    while ec.waiting_for_client() {
        ec.poll_inputs(&mut db);
    }
    run((&mut ec, &mut db), t, END);
    assert!(ec.replay_done() && ec.quiescent());
    out.extend(ec.replay_output());
    (out, ec, db)
}

/// The data of the bulk IN replies (seqs 1, 6, 8, 10) in `out`.
fn echoed(out: &[u8]) -> Vec<Vec<u8>> {
    let mut r = out;
    let mut ins = Vec::new();
    while !r.is_empty() {
        let x = proto::read_ret(&mut r, |s| matches!(s, 1 | 4 | 6 | 8 | 10)).unwrap();
        if matches!(x.seq, 1 | 6 | 8 | 10) {
            ins.push(x.data);
        }
    }
    ins
}

// TRLC-LINKS: REQ-SIM-020, REQ-SIM-023, REQ-SIM-026
/// Replayed inputs (no sockets, so the times are exact): a run saved at T and continued by a
/// fresh exporter restored from the state (the client re-imports at T) gives byte-identical
/// replies and ends in the same host and device state as the run without the checkpoint.
#[test]
fn resumed_run_equals_uninterrupted() {
    let sc = script();
    let (ea, da) = uninterrupted(&sc);
    let out_a = ea.replay_output();
    let (out_b, ec, db) = resumed(&sc);
    assert!(!out_a.is_empty());
    assert!(out_a == out_b, "replies differ after the resume");
    assert_eq!(ea.host.state(), ec.host.state(), "host state");
    assert_eq!(
        (da.config, da.alt, da.sofs, da.frame),
        (db.config, db.alt, db.sofs, db.frame),
        "device state"
    );
    // the replies carry every echo
    let echoes = echoed(&out_a);
    assert_eq!(echoes, sc.echoes);
}
