# usbip

Host end of the simulated USB cable, and the LPC43xx USB device controller notes.

## What is here

| module | what | source |
|---|---|---|
| `sim_core::usb` | `UsbDevicePort`: transaction-level cable (VBUS, pull-up, reset/chirp, SOF, suspend/resume, SETUP/OUT/PING/IN with handshakes and DATA PIDs) | USB 2.0 ch. 7, 8 |
| `host` | `UsbHost`: root port + scheduler in simulated time: debounce, reset, SOF per (micro)frame, control/bulk/interrupt/iso transactions, PING, high-bandwidth iso (MULT, MDATA), data toggles, endpoint table from snooped descriptors, suspend/resume/remote wakeup | USB 2.0 ch. 5, 7, 8, 9 |
| `testhost` | `TestHost<S: SimTarget>`: blocking helpers: `enumerate`, `control_in/out`, `bulk_*`, `interrupt_in`, `iso_*`, UAC2 clock (`uac2_get_sample_rate`, `..._range`, `uac2_set_sample_rate`, `uac2_clock_valid`), MIDI (`midi_send/recv`), `vendor_exchange` | UAC2 §5.2, USB MIDI 1.0 §4 |
| `proto`, `server`, `client` | USB/IP 0x0111: OP_REQ_DEVLIST/IMPORT, CMD_SUBMIT/UNLINK, RET_*; `Exporter` (poll API for the board loop, input log + `replay`), blocking `Client` | Linux `usbip_protocol.rst` |
| `trace` | packet trace: text lines, and pcap (ns) with `LINKTYPE_USB_2_0` (288), PID + CRC5/CRC16 as on the wire, opens in Wireshark | USB 2.0 §8.3; tcpdump link types |
| `testdev` | `ModelDevice`: our own chapter-9 device (1209:0001): vendor bulk echo, UAC2 clock + iso OUT, MIDI echo | USB 2.0 ch. 9, UAC2, MIDI 1.0 |

LPC43xx controller (`crates/lpc43xx/src/usb.rs`, rustdoc there): USB0/USB1 device mode, dQH/dTD
engine, prime/flush/stat/complete, setup tripwire and lockout, response matrices Tables
509-511, toggles, NYET/PING, ZLT, iso MULT/MultO + FRAME_N, bus reset + HS chirp (PFSC),
suspend/resume/FPR/PHCD, FRINDEX, ITC, OTGSC (debounce, 1 ms timer, ID), ULPI viewport,
clock/PHY preconditions (`UsbClocks`). Not modelled: host mode, test modes, ES = 1, SOF/VF
output, bus errors. Ambiguities: `docs/open-questions.md`.

## Use

Board loop (`UsbPortRef` from lpc43xx implements `UsbDevicePort`):

    let mut exp = usbip::server::Exporter::bind("127.0.0.1:3240", Default::default())?;
    // each quantum: if exp.next_event() <= now { exp.advance(now, &mut port) }

Kernel attach (tested with vhci-hcd: enumerates HS, snd-usb-audio + MIDI bind):

    cargo run -p usbip --example serve_model -- --pcap /tmp/t.pcap
    sudo usbip attach -r 127.0.0.1 -b 1-1     # ... sudo usbip detach -p 0

Determinism: PC inputs are applied at the simulated time of the `advance` call that picks them
up and can be logged (`set_log`); `Exporter::replay(log)` reproduces the run without sockets.

## Tests

`cargo test -p usbip`: unit tests (CRCs, pcap, descriptors, wire layouts), host vs model device
(HS/FS enumeration, UAC2, bulk + ZLP, MIDI, iso, stall/clear-halt, NAK timeout, suspend +
remote wakeup, deterministic trace), USB/IP over TCP (devlist, import, control, bulk, unlink,
port reset, disconnect + re-export, replay), and `lpc43xx_dcd`: the LPC43xx controller model
driven by a DCD written from UM10503 §24.10, enumerated at HS and FS with class, bulk, MIDI and
iso traffic. `cargo test -p lpc43xx usb`: 19 register-level controller tests.
