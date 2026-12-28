// ENGMODEL-OWNER-UNIT: FU-USBIP
//! The test host against the chapter-9 model device: enumeration, class requests, bulk, iso,
//! suspend/resume, and the packet trace.

use sim_core::usb::{DataPid, Handshake, UsbSpeed};
use sim_core::PS_PER_MS;
use std::sync::{Arc, Mutex};
use usbip::host::{HostConfig, UrbStatus};
use usbip::testdev::{self, ModelDevice};
use usbip::testhost::{DeviceOnly, HostError, TestHost};
use usbip::trace::{MemTrace, TextTrace, TokenPid, TraceEvent, TraceSink};

fn host(hs: bool) -> TestHost<DeviceOnly<ModelDevice>> {
    TestHost::new(
        DeviceOnly(ModelDevice::new()),
        HostConfig {
            high_speed: hs,
            ..Default::default()
        },
    )
}

struct Shared(Arc<Mutex<MemTrace>>);
impl TraceSink for Shared {
    fn event(&mut self, ev: &TraceEvent) {
        self.0.lock().unwrap().event(ev)
    }
}

// TRLC-LINKS: REQ-SIM-062
#[test]
fn enumerates_at_high_and_full_speed() {
    for hs in [true, false] {
        let mut h = host(hs);
        let info = h.enumerate(5, 500 * PS_PER_MS).unwrap();
        let speed = if hs { UsbSpeed::High } else { UsbSpeed::Full };
        assert_eq!(info.speed, Some(speed));
        assert_eq!(info.device, testdev::device_descriptor());
        assert_eq!(info.config, testdev::descriptors(hs));
        assert_eq!(info.vid_pid(), (0x1209, 0x0001));
        let strings = (info.string(1), info.string(2));
        assert_eq!(strings.0.as_deref(), Some("open-helixlt"));
        assert_eq!(strings.1.as_deref(), Some("Test device"));
        assert_eq!(info.qualifier, Some(testdev::qualifier_descriptor()));
        let addr = h.host.address();
        assert_eq!(addr, 5);
        assert_eq!(h.sim.0.config, 0);
        h.set_configuration(1).unwrap();
        assert_eq!(h.sim.0.config, 1);
        let ep = h.host.endpoint(5, 0x81).unwrap();
        assert_eq!(ep.maxp, if hs { 512 } else { 64 });
        // Enumeration takes debounce 100 ms + reset 10 ms + recovery 10 ms + requests.
        assert!(
            h.now > 120 * PS_PER_MS && h.now < 200 * PS_PER_MS,
            "{}",
            h.now
        );
    }
}

// TRLC-LINKS: REQ-SIM-062
#[test]
fn uac2_clock_requests() {
    let mut h = host(true);
    h.enumerate(3, 500 * PS_PER_MS).unwrap();
    h.set_configuration(1).unwrap();
    assert_eq!(h.uac2_get_sample_rate(1, 0x10).unwrap(), 48_000);
    assert_eq!(
        h.uac2_get_sample_rate_range(1, 0x10).unwrap(),
        vec![(44_100, 44_100, 0), (48_000, 48_000, 0)]
    );
    assert!(h.uac2_clock_valid(1, 0x10).unwrap());
    h.uac2_set_sample_rate(1, 0x10, 44_100).unwrap();
    assert_eq!(h.uac2_get_sample_rate(1, 0x10).unwrap(), 44_100);
    assert_eq!(
        h.uac2_set_sample_rate(1, 0x10, 12_345),
        Err(HostError::Status(UrbStatus::Stall))
    );
    // After a protocol stall the next setup works (USB 2.0 §8.5.3.4).
    assert_eq!(h.uac2_get_sample_rate(1, 0x10).unwrap(), 44_100);
}

// TRLC-LINKS: REQ-SIM-062
#[test]
fn vendor_bulk_and_midi_echo() {
    for hs in [true, false] {
        let mut h = host(hs);
        h.enumerate(3, 500 * PS_PER_MS).unwrap();
        h.set_configuration(1).unwrap();
        let msg: Vec<u8> = (0..1500u32).map(|i| i as u8).collect();
        assert_eq!(h.vendor_exchange((0x01, 0x81), &msg, 4096).unwrap(), msg);
        // Exact multiple of maxp: the device needs the zero-length packet to see the end.
        let mp = if hs { 512 } else { 64 };
        let msg2 = vec![7u8; 2 * mp];
        let mut u = usbip::host::Urb::bulk_out(1, msg2.clone());
        u.zero_packet = true;
        assert_eq!(h.transfer(u).unwrap().status, UrbStatus::Ok);
        assert_eq!(h.bulk_in(0x81, 4096).unwrap(), msg2);
        let ev = [[0x09, 0x90, 60, 100], [0x08, 0x80, 60, 0]];
        h.midi_send(0x03, &ev).unwrap();
        assert_eq!(h.midi_recv(0x83, 16).unwrap(), ev.to_vec());
    }
}

// TRLC-LINKS: REQ-SIM-062
#[test]
fn iso_out_on_alt_setting() {
    let mut h = host(true);
    h.enumerate(3, 500 * PS_PER_MS).unwrap();
    h.set_configuration(1).unwrap();
    h.set_interface(2, 1).unwrap();
    assert_eq!(h.host.endpoint(3, 0x02).unwrap().maxp, 64);
    let pk: Vec<Vec<u8>> = (0..16).map(|i| vec![i as u8; 48]).collect();
    let c = h.iso_out(0x02, pk).unwrap();
    assert_eq!(c.iso.len(), 16);
    assert!(c
        .iso
        .iter()
        .all(|r| r.actual == 48 && r.status == UrbStatus::Ok));
    assert_eq!(h.sim.0.iso_bytes, 16 * 48);
    h.set_interface(2, 0).unwrap();
    assert!(h.host.endpoint(3, 0x02).is_none());
}

// TRLC-LINKS: REQ-SIM-062
#[test]
fn stall_and_clear_halt_reset_toggles() {
    let mut h = host(true);
    h.enumerate(3, 500 * PS_PER_MS).unwrap();
    h.set_configuration(1).unwrap();
    h.control_out((0x02, 3, 0, 0x81).into(), &[]).unwrap(); // SET_FEATURE(ENDPOINT_HALT)
    assert_eq!(
        h.bulk_in(0x81, 64),
        Err(HostError::Status(UrbStatus::Stall))
    );
    h.clear_halt(0x81).unwrap();
    h.bulk_out(1, b"hi").unwrap();
    assert_eq!(h.bulk_in(0x81, 64).unwrap(), b"hi");
}

// TRLC-LINKS: REQ-SIM-062
#[test]
fn nak_times_out_and_cancels() {
    let mut h = host(true);
    h.enumerate(3, 500 * PS_PER_MS).unwrap();
    h.set_configuration(1).unwrap();
    h.timeout = 5 * PS_PER_MS;
    assert!(matches!(
        h.bulk_in(0x81, 64),
        Err(HostError::Timeout { .. })
    ));
    assert_eq!(h.host.pending(), 0);
}

// TRLC-LINKS: REQ-SIM-062
#[test]
fn suspend_resume_remote_wakeup() {
    let mut h = host(true);
    h.enumerate(3, 500 * PS_PER_MS).unwrap();
    h.set_configuration(1).unwrap();
    h.control_out((0x00, 3, 1, 0).into(), &[]).unwrap(); // SET_FEATURE(DEVICE_REMOTE_WAKEUP)
    h.host.suspend();
    let sofs = h.sim.0.sofs;
    let t = h.now + 10 * PS_PER_MS;
    h.step_to(t);
    assert!(h.sim.0.sofs - sofs < 10, "SOFs stop");
    h.sim.0.wake_request = true;
    assert!(h.run_until(100 * PS_PER_MS, |s| s.host.enabled()));
    assert!(!h.sim.0.wake_request);
    h.bulk_out(1, b"x").unwrap();
}

// TRLC-LINKS: REQ-SIM-062, REQ-SIM-022
#[test]
fn trace_is_deterministic_and_well_formed() {
    let run = || {
        let mut h = host(true);
        let mem = Arc::new(Mutex::new(MemTrace {
            skip_sof: true,
            ..Default::default()
        }));
        h.host.set_trace(Some(Box::new(Shared(mem.clone()))));
        h.enumerate(3, 500 * PS_PER_MS).unwrap();
        let ev = mem.lock().unwrap().events.clone();
        ev
    };
    let a = run();
    let b = run();
    assert_eq!(a, b);
    // The first transaction after reset: SETUP to 0.0, DATA0 with GET_DESCRIPTOR, ACK.
    let i = a
        .iter()
        .position(|e| {
            matches!(
                e,
                TraceEvent::Token {
                    pid: TokenPid::Setup,
                    ..
                }
            )
        })
        .unwrap();
    assert!(matches!(&a[i], TraceEvent::Token { addr: 0, ep: 0, .. }));
    assert!(
        matches!(&a[i + 1], TraceEvent::Data { pid: DataPid::Data0, data, from_host: true, .. } if data[..2] == [0x80, 6])
    );
    assert!(matches!(
        &a[i + 2],
        TraceEvent::Handshake {
            hs: Handshake::Ack,
            from_host: false,
            ..
        }
    ));
    let mut text = TextTrace::new(Vec::new());
    for e in &a {
        text.event(e);
    }
    let s = String::from_utf8(text.into_inner()).unwrap();
    assert!(s.lines().any(|l| l.ends_with("SETUP 0.0")));
    assert!(
        s.lines().any(|l| l.contains("SETUP 3.0")),
        "after SET_ADDRESS"
    );
}

// TRLC-LINKS: REQ-SIM-062
#[test]
fn vendor_handler_ids_and_power_cut() {
    use usbip::testdev::VendorReply;
    let dev = ModelDevice::new()
        .with_ids(0x1234, 0x5678)
        .with_vendor(Box::new(|m: &[u8]| VendorReply {
            transfers: vec![m.iter().rev().copied().collect(), b"done".to_vec()],
            // A cut with replies queued.
            disconnect: m == b"cut",
        }));
    let mut h = TestHost::new(DeviceOnly(dev), HostConfig::default());
    let info = h.enumerate(4, 500 * PS_PER_MS).unwrap();
    assert_eq!(info.vid_pid(), (0x1234, 0x5678));
    h.set_configuration(1).unwrap();
    assert_eq!(h.vendor_exchange((1, 0x81), b"abc", 512).unwrap(), b"cba");
    assert_eq!(h.bulk_in(0x81, 512).unwrap(), b"done");
    // Cut in the middle of a 3-packet IN transfer.
    h.bulk_out(1, &vec![1u8; 1200]).unwrap();
    h.sim.0.disconnect_after_packets = Some(2);
    assert!(h.bulk_in(0x81, 4096).is_err());
    assert!(!h.host.enabled());
    h.sim.0.plug_back();
    h.enumerate(4, 500 * PS_PER_MS).unwrap();
    h.set_configuration(1).unwrap();
    // Data queued before the cut is gone after the reset (USB 2.0 §9.1.1.3).
    h.timeout = 5 * PS_PER_MS;
    assert!(matches!(
        h.bulk_in(0x81, 4096),
        Err(HostError::Timeout { .. })
    ));
    h.timeout = 1000 * PS_PER_MS;
    // Handler-requested disconnect with replies queued: they are lost too.
    h.set_configuration(1).unwrap();
    h.bulk_out(1, b"cut").unwrap();
    let t = h.now + PS_PER_MS;
    h.step_to(t);
    assert!(!h.host.enabled());
    h.sim.0.plug_back();
    h.enumerate(4, 500 * PS_PER_MS).unwrap();
    h.set_configuration(1).unwrap();
    h.timeout = 5 * PS_PER_MS;
    assert!(matches!(
        h.bulk_in(0x81, 4096),
        Err(HostError::Timeout { .. })
    ));
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-062
/// Port faults at a chosen time hit a transfer in flight; the port works again afterwards, at
/// the speed asked for; a fault without a device is reported as such.
#[test]
fn port_faults_in_the_middle_of_a_transfer() {
    use usbip::host::PortFault as F;
    let mut h = host(true);
    for (f, speed) in [
        (F::BusReset, UsbSpeed::High),
        (F::HighSpeed(false), UsbSpeed::Full),
        (F::Unplug, UsbSpeed::Full),
        (F::HighSpeed(true), UsbSpeed::High),
    ] {
        h.enumerate(3, 500 * PS_PER_MS).unwrap();
        h.set_configuration(1).unwrap();
        let at = h.now + 5 * PS_PER_MS;
        h.host.arm(at, f);
        // nothing to read: the transfer waits until the fault ends it
        let r = h.bulk_in(0x81, 64);
        assert_eq!(r, Err(HostError::Status(UrbStatus::Disconnected)), "{f:?}");
        assert!((at..at + PS_PER_MS).contains(&h.now), "{f:?}");
        assert_eq!(h.host.take_fired(), vec![(at, f, true)]);
        if f == F::Unplug {
            h.host.arm(h.now, F::BusReset);
            let t = h.now + PS_PER_MS;
            h.step_to(t);
            assert!(h.host.take_fired().iter().all(|x| !x.2));
            h.host.arm(h.now, F::Plug);
            h.step_to(t + PS_PER_MS);
            assert!(h.host.take_fired().iter().all(|x| x.2));
        }
        assert_eq!(h.wait_enabled(500 * PS_PER_MS).unwrap(), speed, "{f:?}");
    }
}
