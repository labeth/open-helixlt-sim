// ENGMODEL-OWNER-UNIT: FU-CLI
//! The scripted USB host (`usb` lines of `--inputs`, REQ-SIM-060/062) and `--usb-trace`.

use crate::{Host, Terminals};
use board::script;
use sim_core::{Ps, PS_PER_MS};
use std::path::Path;
use usbip::host::PortFault;

/// The board as the world of the scripted USB host (usbip's TestHost): a transfer may wait up
/// to its timeout (1 s simulated, minutes of wall time); the terminals are drained as it runs,
/// and after SIGINT/SIGTERM the board is not advanced any further (the wait ends at once and
/// the run stops normally).
pub(crate) struct UsbWorld<'a> {
    pub(crate) hb: &'a mut board::helix::HelixBoard,
    pub(crate) term: &'a mut Terminals,
    pub(crate) stop: &'a std::sync::atomic::AtomicBool,
}

impl usbip::testhost::SimTarget for UsbWorld<'_> {
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn run_to(&mut self, t: Ps) {
        if self.stop.load(std::sync::atomic::Ordering::SeqCst) {
            return;
        }
        self.hb.board.run_until(t);
        self.term.drain(self.hb);
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn with_port(&mut self, f: &mut dyn FnMut(&mut dyn sim_core::usb::UsbDevicePort)) {
        let id = self.hb.ids.host;
        self.hb.board.with_chip(id, |c, _| {
            if let Some(h) = c.as_any_mut().downcast_mut::<Host>() {
                h.with_usb0(|p| f(p));
            }
        });
    }
}

type Th<'a> = usbip::testhost::TestHost<UsbWorld<'a>>;
type Done = Result<String, String>;

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
fn herr(x: usbip::testhost::HostError) -> String {
    format!("{x:?}")
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// Append received data to a file of the script.
fn append(path: &str, d: &[u8]) -> Result<(), String> {
    use std::io::Write as _;
    let mut f = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(path)
        .map_err(|x| format!("{path}: {x}"))?;
    f.write_all(d).map_err(|x| format!("{path}: {x}"))
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// Run one scripted USB request on the persistent host port `host` (REQ-SIM-023: it starts at
/// the action's simulated time and takes the simulated time the transfers take).
pub(crate) fn usb_action(
    world: UsbWorld<'_>,
    host: &mut usbip::host::UsbHost,
    a: &script::UsbAction,
) -> Result<String, String> {
    let now = world.hb.now();
    let mut th = usbip::testhost::TestHost::new(world, usbip::host::HostConfig::default());
    std::mem::swap(&mut th.host, host);
    th.now = now;
    let r = usb_request(&mut th, a);
    std::mem::swap(&mut th.host, host);
    r
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-062
/// What a cable, reset or speed line does to the port, and how long after the line.
pub(crate) fn port_event(a: &script::UsbAction) -> Option<(PortFault, Ps)> {
    use board::script::{PortEvent as E, UsbAction as U};
    Some(match a {
        U::Unplug => (PortFault::Unplug, 0),
        U::Plug => (PortFault::Plug, 0),
        U::Port { event, delay } => {
            let f = match event {
                E::Unplug => PortFault::Unplug,
                E::Plug => PortFault::Plug,
                E::BusReset => PortFault::BusReset,
                E::HighSpeed(on) => PortFault::HighSpeed(*on),
            };
            (f, *delay)
        }
        _ => return None,
    })
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
fn usb_request(th: &mut Th<'_>, a: &script::UsbAction) -> Done {
    use board::script::UsbAction as U;
    match a {
        U::Enumerate { path } => usb_enumerate(th, path),
        U::SetConfig(_) | U::SetAlt { .. } | U::ControlIn { .. } | U::ControlOut { .. } => {
            usb_control(th, a)
        }
        U::BulkOut { .. } | U::BulkIn { .. } => usb_bulk(th, a),
        U::IsoOut { .. } | U::IsoIn { .. } => usb_iso(th, a),
        U::Unplug | U::Plug | U::Midi { .. } => usb_misc(th, a),
        U::Port { delay, .. } => {
            let now = th.now;
            if let Some((f, _)) = port_event(a) {
                th.host.arm(now + delay, f);
            }
            Ok(format!("{a:?}"))
        }
    }
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// `usb enumerate FILE`: the descriptors and strings go to FILE.
fn usb_enumerate(th: &mut Th<'_>, path: &str) -> Done {
    let i = th.enumerate(5, 2_000 * PS_PER_MS).map_err(herr)?;
    let (v, p) = i.vid_pid();
    let mut t = format!(
        "speed {:?} address {} vid {v:04x} pid {p:04x}\ndevice {}\nconfig {}\n",
        i.speed,
        i.address,
        hexs(&i.device),
        hexs(&i.config)
    );
    for (k, sd) in &i.strings {
        t += &format!("string {k}: {:?}\n", sd.as_deref().map(|b: &[u8]| utf16(b)));
    }
    std::fs::write(path, &t).map_err(|x| format!("{path}: {x}"))?;
    Ok(format!("enumerated {v:04x}:{p:04x} at {:?}", i.speed))
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// Standard and control requests.
fn usb_control(th: &mut Th<'_>, a: &script::UsbAction) -> Done {
    use board::script::UsbAction as U;
    Ok(match a {
        U::SetConfig(c) => {
            th.set_configuration(*c).map_err(herr)?;
            format!("configuration {c}")
        }
        U::SetAlt { iface, alt } => {
            th.set_interface(*iface, *alt).map_err(herr)?;
            format!("interface {iface} alt {alt}")
        }
        U::ControlIn {
            bm,
            req,
            value,
            index,
            len,
            path,
        } => {
            let d = th
                .control_in((*bm, *req, *value, *index).into(), *len)
                .map_err(herr)?;
            append(path, &d)?;
            format!("control in {} bytes", d.len())
        }
        U::ControlOut {
            bm,
            req,
            value,
            index,
            data,
        } => {
            th.control_out((*bm, *req, *value, *index).into(), data)
                .map_err(herr)?;
            format!("control out {} bytes", data.len())
        }
        _ => unreachable!("not a control request"),
    })
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// Bulk transfers.
fn usb_bulk(th: &mut Th<'_>, a: &script::UsbAction) -> Done {
    use board::script::UsbAction as U;
    Ok(match a {
        U::BulkOut { ep, data } => {
            format!("bulk out {} bytes", th.bulk_out(*ep, data).map_err(herr)?)
        }
        U::BulkIn {
            ep,
            len,
            path,
            past,
        } => {
            let mut read = || th.bulk_in(*ep, *len).map_err(herr);
            let d = match past {
                Some((start, others)) => read_past(read, (start, others))?,
                None => read()?,
            };
            append(path, &d)?;
            format!("bulk in {} bytes", d.len())
        }
        _ => unreachable!("not a bulk transfer"),
    })
}

/// The most transfers that one line reads past.
const MOST_PAST: usize = 100;

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// The first transfer that does not start with `start`; those before it go to the file `others`.
fn read_past(
    mut read: impl FnMut() -> Result<Vec<u8>, String>,
    (start, others): (&[u8], &str),
) -> Result<Vec<u8>, String> {
    for _ in 0..=MOST_PAST {
        let d = read()?;
        if !d.starts_with(start) {
            return Ok(d);
        }
        append(others, &d)?;
    }
    Err(format!("more than {MOST_PAST} transfers to read past"))
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// Isochronous transfers.
fn usb_iso(th: &mut Th<'_>, a: &script::UsbAction) -> Done {
    use board::script::UsbAction as U;
    Ok(match a {
        U::IsoOut { ep, packet, data } => {
            let packets: Vec<Vec<u8>> = data.chunks((*packet).max(1)).map(|c| c.to_vec()).collect();
            let n = packets.len();
            let c = th.iso_out(*ep, packets).map_err(herr)?;
            format!("iso out {n} packets, {} bytes accepted", c.actual)
        }
        U::IsoIn {
            ep,
            packet,
            count,
            path,
        } => {
            let c = th.iso_in(*ep, vec![*packet; *count]).map_err(herr)?;
            append(path, &c.data)?;
            format!("iso in {} bytes in {count} packets", c.data.len())
        }
        _ => unreachable!("not an isochronous transfer"),
    })
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
/// Cable and USB MIDI actions.
fn usb_misc(th: &mut Th<'_>, a: &script::UsbAction) -> Done {
    use board::script::UsbAction as U;
    Ok(match a {
        U::Unplug => {
            th.unplug();
            "unplugged".into()
        }
        U::Plug => {
            th.plug();
            "plugged".into()
        }
        U::Midi { ep, events } => {
            th.midi_send(*ep, events).map_err(herr)?;
            format!("{} MIDI events", events.len())
        }
        _ => unreachable!("not a cable or MIDI action"),
    })
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
fn hexs(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

// TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
fn utf16(d: &[u8]) -> String {
    let u: Vec<u16> = d
        .get(2..)
        .unwrap_or(&[])
        .chunks_exact(2)
        .map(|c| u16::from_le_bytes([c[0], c[1]]))
        .collect();
    String::from_utf16_lossy(&u)
}

// TRLC-LINKS: REQ-SIM-042
/// `--usb-trace FILE`: every packet on the cable with its simulated time, as text or (`.pcap`)
/// a Wireshark capture, for the USB/IP exporter's host or the scripted USB host.
pub(crate) fn usb_trace_to(h: &mut usbip::host::UsbHost, p: &Path) -> Result<(), String> {
    let f = std::io::BufWriter::new(
        std::fs::File::create(p).map_err(|x| format!("{}: {x}", p.display()))?,
    );
    if p.extension().is_some_and(|x| x == "pcap") {
        let mut t = usbip::trace::PcapTrace::new(f).map_err(|x| x.to_string())?;
        t.skip_sof = true;
        h.set_trace(Some(Box::new(t)));
    } else {
        let mut t = usbip::trace::TextTrace::new(f);
        t.skip_sof = true;
        h.set_trace(Some(Box::new(t)));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-062
    fn a_read_goes_past_what_nobody_asked_for() {
        let others = std::env::temp_dir().join(format!("sim-past-{}", std::process::id()));
        let to = others.display().to_string();
        let mut waiting = [vec![4, 1], vec![4, 2], vec![1, 3], vec![1, 4]].into_iter();
        let mut read = || waiting.next().ok_or(String::from("timeout"));
        assert_eq!(read_past(&mut read, (&[4], &to)), Ok(vec![1, 3]));
        assert_eq!(std::fs::read(&others).unwrap(), [4, 1, 4, 2]);
        std::fs::remove_file(&others).unwrap();
        assert_eq!(read_past(&mut read, (&[4], &to)), Ok(vec![1, 4]));
        assert_eq!(read_past(&mut read, (&[4], &to)), Err("timeout".into()));
        assert!(!others.exists());
        let endless = read_past(|| Ok(vec![4]), (&[4], &to));
        std::fs::remove_file(&others).unwrap();
        assert!(endless.unwrap_err().contains("more than 100"));
    }
}
