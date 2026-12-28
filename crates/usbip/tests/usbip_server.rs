// ENGMODEL-OWNER-UNIT: FU-USBIP
//! USB/IP server end to end over TCP with the in-crate client, plus record/replay.

use sim_core::{Ps, PS_PER_MS};
use std::net::SocketAddr;
use std::sync::{Arc, Mutex};
use std::thread;
use usbip::client::{self, Client, Transfer};
use usbip::host::SLOT_PS;
use usbip::proto;
use usbip::server::{ExportConfig, Exporter};
use usbip::testdev::{self, ModelDevice};

struct SharedLog(Arc<Mutex<Vec<u8>>>);
impl std::io::Write for SharedLog {
    fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// Run the exporter until `done` (wall-clock guard 30 s); returns the final simulated time.
fn run((e, dev): (&mut Exporter, &mut ModelDevice), mut t: Ps, done: &dyn Fn() -> bool) -> Ps {
    let start = std::time::Instant::now();
    while !done() {
        e.advance(t, dev);
        t += SLOT_PS;
        if e.ready() {
            // Give the client thread a chance; simulated time does not depend on this.
            thread::yield_now();
        }
        assert!(start.elapsed().as_secs() < 30, "waiting for the client");
    }
    t
}

/// Advance until the server has enumerated and exported the device; returns the time.
fn export(e: &mut Exporter, dev: &mut ModelDevice) -> Ps {
    let mut t: Ps = 0;
    while !e.ready() {
        e.advance(t, dev);
        t += SLOT_PS;
        assert!(t < 1000 * PS_PER_MS);
    }
    t
}

/// Run `client` on its own thread while the exporter runs; its result.
fn with_client<T: Send + 'static>(
    (e, dev): (&mut Exporter, &mut ModelDevice),
    t: Ps,
    client: impl FnOnce() -> std::io::Result<T> + Send + 'static,
) -> T {
    let finished = Arc::new(Mutex::new(None));
    let f2 = finished.clone();
    let h = thread::spawn(move || {
        let r = client();
        *f2.lock().unwrap() = Some(r.map_err(|e| e.to_string()));
    });
    let fin = finished.clone();
    run((e, dev), t, &move || fin.lock().unwrap().is_some());
    h.join().unwrap();
    let r = finished.lock().unwrap().take().unwrap();
    r.unwrap()
}

/// The result of `f`, which blocks on the server's threads; fails when it takes too long.
fn within_30_s<T: Send + 'static>(awaited: &str, f: impl FnOnce() -> T + Send + 'static) -> T {
    let (tx, rx) = std::sync::mpsc::channel();
    thread::spawn(move || tx.send(f()));
    rx.recv_timeout(std::time::Duration::from_secs(30))
        .unwrap_or_else(|e| panic!("waiting for {awaited}: {e}"))
}

/// The device list: one high-speed device 1-1 with the test device's interfaces.
fn check_devlist(addr: SocketAddr) -> std::io::Result<()> {
    let l = client::devlist(addr)?;
    assert_eq!(l.len(), 1);
    let d = &l[0];
    assert_eq!(
        (d.vid, d.pid, d.speed, d.busid.as_str()),
        (0x1209, 1, proto::SPEED_HIGH, "1-1")
    );
    assert_eq!(
        d.interfaces,
        vec![(0xFF, 0, 0), (1, 1, 0x20), (1, 2, 0x20), (1, 3, 0)]
    );
    Ok(())
}

/// Descriptors, a local SET_ADDRESS, a class request and a stalled request.
fn check_control(c: &mut Client) -> std::io::Result<()> {
    let d = c.control_in((0x80, 6, 0x0100, 0).into(), 18)?;
    assert_eq!(
        (d.status, d.data.clone()),
        (0, testdev::device_descriptor())
    );
    let d = c.control_in((0x80, 6, 0x0200, 0).into(), 0xFFFF)?;
    assert_eq!(d.data, testdev::descriptors(true));
    // SET_ADDRESS is answered locally; the device keeps working.
    assert_eq!(c.control_out((0, 5, 9, 0).into(), &[])?.status, 0);
    let rate = c.control_in((0xA1, 1, 0x0100, 0x1001).into(), 4)?;
    assert_eq!(rate.data, 48_000u32.to_le_bytes());
    // Unknown request: protocol stall -> -EPIPE.
    let r = c.control_in((0x80, 6, 0x0900, 0).into(), 9)?;
    assert_eq!(r.status, -proto::EPIPE);
    Ok(())
}

/// The bulk IN pending with nothing to send.
fn pending_bulk_in(c: &mut Client) -> std::io::Result<u32> {
    c.submit(Transfer {
        ep: 1,
        dir_in: true,
        length: 512,
        ..Transfer::default()
    })
}

/// Bulk echo, then a pending IN unlinked: RET_UNLINK -ECONNRESET and no RET_SUBMIT.
fn check_bulk_and_unlink(c: &mut Client) -> std::io::Result<()> {
    let msg: Vec<u8> = (0..1000u32).map(|i| (i * 7) as u8).collect();
    assert_eq!(c.bulk_out(1, &msg)?.actual, 1000);
    let r = c.bulk_in(0x81, 4096)?;
    assert_eq!(r.data, msg);
    let s = pending_bulk_in(c)?;
    let u = c.unlink(s)?;
    let r = c.recv()?;
    assert_eq!(
        (r.cmd, r.seq, r.status),
        (proto::RET_UNLINK, u, -proto::ECONNRESET)
    );
    Ok(())
}

/// Port reset via the hub request; then the device answers again, still configured.
fn check_port_reset(c: &mut Client) -> std::io::Result<()> {
    let r = c.control_out((0x23, 3, 4, 1).into(), &[])?;
    assert_eq!(r.status, 0);
    let cfg = c.control_in((0x80, 8, 0, 0).into(), 1)?;
    assert_eq!(cfg.data, vec![1], "configuration restored");
    Ok(())
}

/// The whole client session of the end-to-end test.
fn session(addr: SocketAddr) -> std::io::Result<()> {
    check_devlist(addr)?;
    let mut c = Client::import(addr, "1-1")?;
    assert!(
        Client::import(addr, "1-1").is_err(),
        "second import refused"
    );
    check_control(&mut c)?;
    check_bulk_and_unlink(&mut c)?;
    check_port_reset(&mut c)
}

/// Replay a recorded input log without sockets until every input is applied and its
/// transfers are done (plus margin); the bytes sent.
fn replay(rec: &[u8]) -> Vec<u8> {
    let mut r = Exporter::replay(rec, ExportConfig::default()).unwrap();
    let mut d = ModelDevice::new();
    let mut t: Ps = 0;
    let mut tail = 0;
    while tail < 800 {
        r.advance(t, &mut d);
        t += SLOT_PS;
        if r.replay_done() && r.host.pending() == 0 {
            tail += 1;
        }
    }
    r.replay_output()
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-023, REQ-SIM-064
#[test]
fn devlist_import_control_bulk_unlink_and_replay() {
    let mut e = Exporter::bind("127.0.0.1:0", ExportConfig::default()).unwrap();
    let log = Arc::new(Mutex::new(Vec::new()));
    e.set_log(Box::new(SharedLog(log.clone()))).unwrap();
    let addr = e.local_addr().unwrap();
    let mut dev = ModelDevice::new();
    // Enumerate on the server side first.
    let t = export(&mut e, &mut dev);
    assert_eq!(
        dev.config, 1,
        "server configured the device like the usbip-host stub"
    );
    assert_eq!(e.session_closed(), None);
    with_client((&mut e, &mut dev), t, move || session(addr));
    assert!(e.applied > 5);

    // Replay the recorded inputs without sockets: same replies as the live run produced for
    // the URB traffic (the live client saw them; here compare a fresh replay twice).
    let rec = log.lock().unwrap().clone();
    let (a, b) = (replay(&rec), replay(&rec));
    assert!(!a.is_empty());
    assert_eq!(a, b);
    // The replay's first reply is the device descriptor's RET_SUBMIT.
    let r = proto::read_ret(&mut &a[..], |_| true).unwrap();
    assert_eq!(r.data, testdev::device_descriptor(), "first reply {r:?}");
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-060
/// The end of a session has the time of the log, live and in a replay; a client that comes
/// opens the next session, and a late close of the one before does not end it.
#[test]
fn a_session_ends_with_the_close_of_its_client() {
    let mut e = Exporter::bind("127.0.0.1:0", ExportConfig::default()).unwrap();
    let log = Arc::new(Mutex::new(Vec::new()));
    e.set_log(Box::new(SharedLog(log.clone()))).unwrap();
    let addr = e.local_addr().unwrap();
    let mut dev = ModelDevice::new();
    let mut t = export(&mut e, &mut dev);
    let c = within_30_s("the import", move || Client::import(addr, "1-1")).unwrap();
    let mut wait = |e: &mut Exporter, n| {
        for _ in 0..30_000 {
            e.advance(t, &mut dev);
            t += SLOT_PS;
            if e.applied >= n {
                return;
            }
            thread::sleep(std::time::Duration::from_millis(1));
        }
        panic!("no input came");
    };
    wait(&mut e, 1);
    assert_eq!(e.session_closed(), None, "open");
    drop(c);
    wait(&mut e, 2);
    let closed = e.session_closed().expect("closed");

    let rec = log.lock().unwrap().clone();
    let mut r = Exporter::replay(&rec, ExportConfig::default()).unwrap();
    let mut d = ModelDevice::new();
    let mut now = 0;
    while !r.replay_done() {
        now = r.next_event().unwrap().max(now);
        assert_eq!(r.session_closed(), None);
        r.advance(now, &mut d);
    }
    assert_eq!(r.session_closed(), Some(closed));

    let mut rec = usbip::server::LOG_MAGIC.to_vec();
    let mut record = |at: Ps, kind: u8, conn: u64| {
        rec.extend(at.to_le_bytes());
        rec.push(kind);
        rec.extend(conn.to_le_bytes());
        rec.extend(0u32.to_le_bytes());
    };
    let inputs = [(10, 1, 7), (20, 3, 7), (30, 1, 8), (40, 3, 7), (50, 3, 8)];
    for (at, kind, conn) in inputs {
        record(at * SLOT_PS, kind, conn);
    }
    let mut r = Exporter::replay(&rec, ExportConfig::default()).unwrap();
    let mut seen = Vec::new();
    for k in 0..60 {
        r.advance(k * SLOT_PS, &mut d);
        if seen.last() != Some(&r.session_closed()) {
            seen.push(r.session_closed());
        }
    }
    assert_eq!(seen, [None, Some(20 * SLOT_PS), None, Some(50 * SLOT_PS)]);
}

// TRLC-LINKS: REQ-SIM-060
#[test]
fn disconnect_closes_connection_and_reexports() {
    let mut e = Exporter::bind("127.0.0.1:0", ExportConfig::default()).unwrap();
    let addr = e.local_addr().unwrap();
    let mut dev = ModelDevice::new();
    let mut t = export(&mut e, &mut dev);
    let mut c = within_30_s("the import", move || Client::import(addr, "1-1")).unwrap();
    // Let the server pick up the import.
    for _ in 0..200 {
        e.advance(t, &mut dev);
        t += SLOT_PS;
        thread::sleep(std::time::Duration::from_millis(1));
        if e.applied > 0 {
            break;
        }
    }
    dev.connected = false;
    for _ in 0..16 {
        e.advance(t, &mut dev);
        t += SLOT_PS;
    }
    assert!(!e.ready());
    let last = within_30_s("the end of the connection", move || c.recv());
    assert!(last.is_err(), "connection closed by the server");
    dev.connected = true;
    while !e.ready() {
        e.advance(t, &mut dev);
        t += SLOT_PS;
    }
    let list = within_30_s("the device list", move || client::devlist(addr)).unwrap();
    assert_eq!(list.len(), 1);
}

// TRLC-LINKS: REQ-SIM-066
// ENGMODEL-LINKS: TR-USBIP-CLIENT-RESET, EVT-USBIP-PORT-RESET
/// A client's port reset ends its transfers in flight as a host controller's port reset does
/// (USB 2.0 §11.24.2.7.1.5 PORT_RESET and §7.1.7.5: the device returns to its Default state;
/// EHCI 1.0 §2.3.9: the port is disabled while it resets): the pending IN is answered with
/// -ESHUTDOWN, the status of a transfer on a disabled port, and does not complete later on
/// the re-enumerated device.
#[test]
fn port_reset_cancels_the_clients_transfers() {
    let mut e = Exporter::bind("127.0.0.1:0", ExportConfig::default()).unwrap();
    let addr = e.local_addr().unwrap();
    let mut dev = ModelDevice::new();
    let t = export(&mut e, &mut dev);
    let statuses = with_client((&mut e, &mut dev), t, move || {
        let mut c = Client::import(addr, "1-1")?;
        // a bulk IN the device NAKs (it has nothing to send)
        let s = pending_bulk_in(&mut c)?;
        let reset = c.control_out((0x23, 3, 4, 1).into(), &[])?;
        let pending = c.wait(s)?;
        // the device works again; the old IN is not in flight any more
        let u = c.unlink(s)?;
        let unlinked = c.wait(u)?;
        Ok((reset.status, pending.status, unlinked.status))
    });
    assert_eq!(statuses, (0, -proto::ESHUTDOWN, 0));
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// Injected port faults under the exporter: after a bus reset the device is enumerated again
/// and the client goes on; a full-speed host ends the connection and exports the device again
/// at full speed.
#[test]
fn injected_port_faults_reenumerate() {
    use usbip::host::PortFault;
    let mut e = Exporter::bind("127.0.0.1:0", ExportConfig::default()).unwrap();
    let addr = e.local_addr().unwrap();
    let mut dev = ModelDevice::new();
    let mut t = export(&mut e, &mut dev);
    for (f, speed) in [
        (PortFault::BusReset, proto::SPEED_HIGH),
        (PortFault::HighSpeed(false), proto::SPEED_FULL),
    ] {
        e.host.arm(t, f);
        e.advance(t, &mut dev);
        assert!(!e.ready());
        assert_eq!(e.take_port_events(), vec![(t, f, true)]);
        while !e.ready() {
            e.advance(t, &mut dev);
            t += SLOT_PS;
        }
        assert_eq!(client::devlist(addr).unwrap()[0].speed, speed);
    }
}
