// ENGMODEL-OWNER-UNIT: FU-BOARD
//! Scripted inputs: a text file of time-stamped actions applied at simulated time
//! (REQ-SIM-023), so a run with a script is as reproducible as one without.
//!
//! One action per line, `#` starts a comment. Times: `1.5s`, `250ms`, `20us`, `100ns` or a bare
//! number of seconds; a leading `+` makes the time relative to the previous line.
//!
//! ```text
//! 0.5s   fs 3 press          # host-read footswitch 1-12 (spec 10 §3.4 index 31 + n)
//! +80ms  fs 3 release
//! 1s     toe press           # toe switch of the built-in pedal (index 44)
//! 1s     pedal 7 0.25        # host ADC0 channel 2/5/7 (spec 10 §3.1), position 0..1
//! 2s     switch 4 press      # panel switch 0-19 (spec 06 §5.1)
//! 2s     encoder 1 -3        # panel encoder 0-7, signed detents (spec 06 §5.3)
//! 2s     touch 5 on          # footswitch touch sensor 0-11 (spec 06 §5.2)
//! 3s     type console "help\r\n"   # bytes into a terminal: console, midi, linkctl
//! 3s     midi 90 3c 7f       # MIDI DIN bytes (hex)
//! 4s     screenshot shot.png # LCD frame to PNG
//! 4s     leds leds.json      # LED ring states (spec 06 §6) as JSON
//! 5s     usb enumerate dev.txt          # scripted USB host: reset, address, descriptors
//! +0     usb config 1
//! +0     usb bulk-out 0x01 0102ff       # hex or @file
//! +0     usb bulk-in 0x81 512 in.bin    # appended to the file
//! +0     usb bulk-in 0x81 512 in.bin past 4f480104 other.bin   # transfers that start with these
//!                                       # bytes go to the second file, up to the first other one
//! +0     usb midi 0x02 09903c7f         # USB-MIDI event packets
//! +0     usb ctrl-in 0x80 6 0x0100 0 18 desc.bin
//! +0     usb iso-out 0x01 144 @tone.wav     # packets of 144 bytes (wav -> 24-bit LE)
//! +0     usb iso-out 0x01 192 @tone.wav:32  # wav -> 32-bit LE, 24 bits left-justified
//! +0     usb iso-out 0x01 192 @frames.raw   # any other file: its bytes as they are
//! +0     usb iso-in 0x81 144 100 cap.raw    # 100 packets, appended
//! +0     usb unplug                     # cable off (VBUS, port); `usb plug` to attach again
//! 6s     midi-file flood.bin            # raw MIDI DIN bytes from a file at 31 250 baud
//! 6s     emmc fail-writes on            # block writes fail (data CRC); also fail-reads, off
//! 6s     emmc fault program 0x24000 2   # the next 2 writes of that sector: see [`EmmcFault`]
//! 6s     emmc cut-after-writes 40       # power cut when 40 more blocks have been written
//! 6s     emmc fault read-crc any:3      # the third block read from now on
//! 6s     emmc fault lost cmd13:2        # the second CMD13: answer|lost|status|stuck
//! 6s     emmc busy on                   # the card stays busy; `off` lets it go
//! 6s     emmc fails-in 8bit,hs          # bus modes that carry no data (4bit|8bit|hs|none)
//! 6s     core m0 hang                   # m4|m0 hang|hardfault|lockup
//! 6s     core m0 hang 1200us            # stops for that time, then goes on where it was
//! 6s     reset watchdog                 # watchdog|core|pin|sysreset (needs --chip-restarts)
//! 6s     loader check=crc,wdtof=clear    # another loader model from the next start on
//! 6s     powercycle 200ms keep-sram     # host chip, card and RAM off and on (both optional)
//! 6s     usb bus-reset in 3ms           # also `usb unplug in T`, `usb plug in T`,
//!                                       # `usb speed full|high [in T]`: the port, T later,
//!                                       # also while a transfer of a later line runs
//! 6s     usb disable-endpoint 0x81      # the device controller's enable bit goes off
//! 7s     powercut                       # power loss now: the run ends, the eMMC keeps
//!                                       # the blocks written (save it with --emmc-out)
//! 8s     stop
//! ```

use devices::emmc_fault::{BusModes, Fault, FaultKind, ANY_SECTOR, COMMAND_KINDS, SECTOR_KINDS};
use sim_core::Ps;

#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Action {
    HostSwitch {
        index: u32,
        closed: bool,
    },
    Pedal {
        channel: u8,
        position: f32,
    },
    PanelSwitch {
        index: u32,
        pressed: bool,
    },
    Encoder {
        index: u32,
        detents: i32,
    },
    Touch {
        index: u32,
        on: bool,
    },
    Type {
        terminal: String,
        bytes: Vec<u8>,
    },
    Screenshot {
        path: String,
    },
    /// Write the 12 LED ring states (spec 06 §6) as JSON.
    Leds {
        path: String,
    },
    /// A request of the scripted USB host (the CLI runs it on its test host).
    Usb(UsbAction),
    /// eMMC fault injection: `emmc fail-writes on|off`, `emmc fail-reads on|off`,
    /// `emmc cut-after-writes N` (power cut when N more blocks have been written).
    Emmc(EmmcFault),
    /// Resets, power cycles and core faults of the host.
    Host(HostAction),
    /// Power loss: the run stops; the eMMC keeps the blocks written so far (`--emmc-out`).
    PowerCut,
    Stop,
}

/// See [`Action::Emmc`].
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum EmmcFault {
    FailWrites(bool),
    FailReads(bool),
    CutAfterWrites(u64),
    /// `emmc fault KIND SECTOR|any[:N] [TIMES]`, `emmc fault busy SECTOR|any[:N] MILLISECONDS`: a
    /// fault of one sector or of any, from the N-th such access on. `emmc fault
    /// answer|lost|status|stuck cmdI[:N] [TIMES]`: of a command. The kinds: [`devices::emmc_fault`].
    Sector(Fault),
    /// `emmc busy on|off`: the card is busy for ever, or no longer.
    Busy(bool),
    /// `emmc fails-in none|4bit|8bit|hs[,...]`.
    FailsIn(BusModes),
}

/// See [`Action::Host`].
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum HostAction {
    /// A fault of the M4 (true) or the M0.
    Core(bool, crate::host::CoreFault),
    Reset(crate::host::ScriptedReset),
    PowerCycle {
        off: Ps,
        keep_sram: bool,
    },
    /// USB0 endpoint address (bit 7: IN).
    DisableEndpoint(u8),
    /// The loader model from the next start on.
    Loader(Box<crate::hostmodel::ScriptLoader>),
}

/// What happens to the USB host's port ([`UsbAction::Port`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum PortEvent {
    Unplug,
    Plug,
    BusReset,
    /// The host is a high-speed (true) or full-speed host from then on.
    HighSpeed(bool),
}

/// Scripted USB host requests (USB 2.0 ch. 9 standard requests, bulk/interrupt/MIDI data).
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum UsbAction {
    /// `event` after `delay`, whatever the port does then.
    Port {
        event: PortEvent,
        delay: Ps,
    },
    /// Detach the cable (VBUS off, port disconnected), e.g. in the middle of a transfer.
    Unplug,
    /// Attach it again (connect, debounce, reset; enumerate again with `usb enumerate`).
    Plug,
    /// Wait for the device, reset, address it and read its descriptors; write them to a file.
    Enumerate {
        path: String,
    },
    SetConfig(u8),
    SetAlt {
        iface: u8,
        alt: u8,
    },
    ControlIn {
        bm: u8,
        req: u8,
        value: u16,
        index: u16,
        len: u16,
        path: String,
    },
    ControlOut {
        bm: u8,
        req: u8,
        value: u16,
        index: u16,
        data: Vec<u8>,
    },
    BulkOut {
        ep: u8,
        data: Vec<u8>,
    },
    /// Read up to `len` bytes and append them to a file.
    BulkIn {
        ep: u8,
        len: usize,
        path: String,
        /// Transfers that start with these bytes go to that file, and the next one is read.
        past: Option<(Vec<u8>, String)>,
    },
    /// USB-MIDI event packets (4 bytes each) on an OUT endpoint.
    Midi {
        ep: u8,
        events: Vec<[u8; 4]>,
    },
    /// Isochronous OUT: `data` split into packets of `packet` bytes (a `.wav` file is sent as
    /// interleaved 24-bit little-endian samples).
    IsoOut {
        ep: u8,
        packet: usize,
        data: Vec<u8>,
    },
    /// Isochronous IN: `count` packets of up to `packet` bytes, appended to a file.
    IsoIn {
        ep: u8,
        packet: usize,
        count: usize,
        path: String,
    },
}

// TRLC-LINKS: REQ-SIM-023
fn hex_or_file(arg: &str, line: usize) -> Result<Vec<u8>, String> {
    if let Some(f) = arg.strip_prefix('@') {
        return std::fs::read(f).map_err(|e| format!("line {line}: {f}: {e}"));
    }
    let h: String = arg.chars().filter(|c| !c.is_whitespace()).collect();
    if !h.len().is_multiple_of(2) {
        return Err(format!("line {line}: odd hex"));
    }
    (0..h.len() / 2)
        .map(|i| {
            u8::from_str_radix(&h[2 * i..2 * i + 2], 16)
                .map_err(|_| format!("line {line}: bad hex"))
        })
        .collect()
}

// TRLC-LINKS: REQ-SIM-023
fn int(w: Option<&&str>, line: usize) -> Result<u32, String> {
    let s = w.ok_or(format!("line {line}: missing number"))?;
    let r = if let Some(h) = s.strip_prefix("0x") {
        u32::from_str_radix(h, 16)
    } else {
        s.parse()
    };
    r.map_err(|_| format!("line {line}: bad number '{s}'"))
}

// TRLC-LINKS: REQ-SIM-023
/// Word `i` of a line as a file name.
fn file_arg(w: &[&str], i: usize, line: usize) -> Result<String, String> {
    w.get(i)
        .map(|s| s.to_string())
        .ok_or(format!("line {line}: file"))
}

// TRLC-LINKS: REQ-SIM-023
fn parse_usb(w: &[&str], line: usize) -> Result<UsbAction, String> {
    match w.get(1).copied() {
        Some("enumerate" | "config" | "alt") => usb_setup(w, line),
        Some("ctrl-in" | "ctrl-out") => usb_control(w, line),
        Some("bulk-out" | "bulk-in" | "midi") => usb_bulk(w, line),
        Some("iso-out" | "iso-in") => usb_iso(w, line),
        Some("unplug" | "plug") if w.len() == 2 => Ok(usb_cable(w)),
        Some("unplug" | "plug" | "bus-reset" | "speed") => usb_port(w, line),
        o => Err(format!("line {line}: unknown usb action {o:?}")),
    }
}

// TRLC-LINKS: REQ-SIM-023
/// `usb unplug` / `usb plug`.
fn usb_cable(w: &[&str]) -> UsbAction {
    match w[1] {
        "unplug" => UsbAction::Unplug,
        _ => UsbAction::Plug,
    }
}

// TRLC-LINKS: REQ-SIM-023
/// `usb unplug|plug|bus-reset [in TIME]`, `usb speed full|high [in TIME]`.
fn usb_port(w: &[&str], line: usize) -> Result<UsbAction, String> {
    let (event, rest) = match w {
        [_, "speed", "full", rest @ ..] => (PortEvent::HighSpeed(false), rest),
        [_, "speed", "high", rest @ ..] => (PortEvent::HighSpeed(true), rest),
        [_, "bus-reset", rest @ ..] => (PortEvent::BusReset, rest),
        [_, "plug", rest @ ..] => (PortEvent::Plug, rest),
        [_, "unplug", rest @ ..] => (PortEvent::Unplug, rest),
        _ => return Err(format!("line {line}: usb speed full|high")),
    };
    let delay = match rest {
        [] => 0,
        ["in", t] => parse_time(t).map_err(|e| format!("line {line}: {e}"))?,
        _ => return Err(format!("line {line}: usb ... in TIME")),
    };
    Ok(UsbAction::Port { event, delay })
}

// TRLC-LINKS: REQ-SIM-023
/// `usb enumerate FILE`, `usb config N`, `usb alt IFACE ALT`.
fn usb_setup(w: &[&str], line: usize) -> Result<UsbAction, String> {
    Ok(match w[1] {
        "enumerate" => UsbAction::Enumerate {
            path: file_arg(w, 2, line)?,
        },
        "config" => UsbAction::SetConfig(int(w.get(2), line)? as u8),
        _ => UsbAction::SetAlt {
            iface: int(w.get(2), line)? as u8,
            alt: int(w.get(3), line)? as u8,
        },
    })
}

// TRLC-LINKS: REQ-SIM-023
/// `usb ctrl-in BM REQ VALUE INDEX LEN FILE`, `usb ctrl-out BM REQ VALUE INDEX DATA`.
fn usb_control(w: &[&str], line: usize) -> Result<UsbAction, String> {
    let bm = int(w.get(2), line)? as u8;
    let req = int(w.get(3), line)? as u8;
    let value = int(w.get(4), line)? as u16;
    let index = int(w.get(5), line)? as u16;
    Ok(match w[1] {
        "ctrl-in" => UsbAction::ControlIn {
            bm,
            req,
            value,
            index,
            len: int(w.get(6), line)? as u16,
            path: file_arg(w, 7, line)?,
        },
        _ => UsbAction::ControlOut {
            bm,
            req,
            value,
            index,
            data: hex_or_file(w.get(6).copied().unwrap_or(""), line)?,
        },
    })
}

// TRLC-LINKS: REQ-SIM-023
/// `usb bulk-out EP DATA`, `usb bulk-in EP LEN FILE`, `usb midi EP EVENTS...`.
fn usb_bulk(w: &[&str], line: usize) -> Result<UsbAction, String> {
    let ep = int(w.get(2), line)? as u8;
    Ok(match w[1] {
        "bulk-out" => UsbAction::BulkOut {
            ep,
            data: hex_or_file(w.get(3).copied().unwrap_or(""), line)?,
        },
        "bulk-in" => UsbAction::BulkIn {
            ep,
            len: int(w.get(3), line)? as usize,
            path: file_arg(w, 4, line)?,
            past: past(w, line)?,
        },
        _ => UsbAction::Midi {
            ep,
            events: midi_events(w, line)?,
        },
    })
}

// TRLC-LINKS: REQ-SIM-023
/// `past HEX FILE` at the end of `usb bulk-in`: the start of the transfers to read past, and their file.
fn past(w: &[&str], line: usize) -> Result<Option<(Vec<u8>, String)>, String> {
    match w.get(5..).unwrap_or(&[]) {
        [] => Ok(None),
        ["past", start, _] => Ok(Some((hex_or_file(start, line)?, file_arg(w, 7, line)?))),
        _ => Err(format!(
            "line {line}: usb bulk-in EP LEN FILE [past HEX FILE]"
        )),
    }
}

// TRLC-LINKS: REQ-SIM-023
/// The USB-MIDI event packets of `usb midi EP ...`: all words after the endpoint as one hex
/// string (or `@file`), 4 bytes per event.
fn midi_events(w: &[&str], line: usize) -> Result<Vec<[u8; 4]>, String> {
    let bytes = hex_or_file(&w.get(3..).unwrap_or(&[]).concat(), line)?;
    if !bytes.len().is_multiple_of(4) {
        return Err(format!("line {line}: USB-MIDI events are 4 bytes"));
    }
    Ok(bytes
        .chunks_exact(4)
        .map(|c| [c[0], c[1], c[2], c[3]])
        .collect())
}

// TRLC-LINKS: REQ-SIM-023
/// `usb iso-out EP PACKET DATA`, `usb iso-in EP PACKET COUNT FILE`.
fn usb_iso(w: &[&str], line: usize) -> Result<UsbAction, String> {
    if w[1] == "iso-in" {
        return Ok(UsbAction::IsoIn {
            ep: int(w.get(2), line)? as u8,
            packet: int(w.get(3), line)? as usize,
            count: int(w.get(4), line)? as usize,
            path: file_arg(w, 5, line)?,
        });
    }
    let data = iso_out_data(w.get(4).copied().unwrap_or(""), line)?;
    Ok(UsbAction::IsoOut {
        ep: int(w.get(2), line)? as u8,
        packet: int(w.get(3), line)? as usize,
        data,
    })
}

// TRLC-LINKS: REQ-SIM-023
/// The data of `usb iso-out`: `@f.wav` as 24-bit LE samples (3 bytes); `@f.wav:32` as 32-bit LE
/// subslots with the 24 valid bits left-justified (UAC2 4-byte subslots); other files and hex
/// as they are.
fn iso_out_data(arg: &str, line: usize) -> Result<Vec<u8>, String> {
    let wav = arg.strip_prefix('@').and_then(|f| {
        f.strip_suffix(":32")
            .filter(|g| g.ends_with(".wav"))
            .map(|g| (g, true))
            .or(f.ends_with(".wav").then_some((f, false)))
    });
    match wav {
        Some(target) => wav_bytes(target, line),
        None => hex_or_file(arg, line),
    }
}

// TRLC-LINKS: REQ-SIM-023
/// A wav file's samples as interleaved 24-bit (3-byte, or 4-byte left-justified when `wide`)
/// little-endian words.
fn wav_bytes((f, wide): (&str, bool), line: usize) -> Result<Vec<u8>, String> {
    let pcm = crate::audio::read_wav(std::path::Path::new(f))
        .map_err(|e| format!("line {line}: {f}: {e}"))?;
    Ok(pcm
        .samples
        .iter()
        .flat_map(|&x| {
            let v = (x.clamp(-1.0, 1.0) * 8_388_607.0).round() as i32;
            if wide {
                ((v << 8) as u32).to_le_bytes().to_vec()
            } else {
                vec![v as u8, (v >> 8) as u8, (v >> 16) as u8]
            }
        })
        .collect())
}

#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Step {
    pub at: Ps,
    pub line: usize,
    pub action: Action,
}

/// Time suffixes and their picoseconds, longest first so that `ms` is not read as `s`.
const TIME_UNITS: [(&str, f64); 5] = [
    ("ms", 1e9),
    ("us", 1e6),
    ("ns", 1e3),
    ("ps", 1.0),
    ("s", 1e12),
];

// TRLC-LINKS: REQ-SIM-023
pub fn parse_time(s: &str) -> Result<Ps, String> {
    let (num, mul) = TIME_UNITS
        .iter()
        .find_map(|&(u, m)| s.strip_suffix(u).map(|n| (n, m)))
        .unwrap_or((s, 1e12));
    let v: f64 = num.parse().map_err(|_| format!("bad time '{s}'"))?;
    if v.is_nan() || v < 0.0 {
        return Err(format!("negative time '{s}'"));
    }
    Ok((v * mul).round() as Ps)
}

// TRLC-LINKS: REQ-SIM-023
fn unescape(s: &str) -> Vec<u8> {
    let mut out = Vec::new();
    let mut it = s.bytes();
    while let Some(c) = it.next() {
        if c == b'\\' {
            out.extend(escaped(&mut it));
        } else {
            out.push(c);
        }
    }
    out
}

// TRLC-LINKS: REQ-SIM-023
/// The byte an escape stands for (`\n`, `\r`, `\t`, `\xHH`, else the character itself); none
/// for a backslash at the end.
fn escaped(it: &mut std::str::Bytes<'_>) -> Option<u8> {
    Some(match it.next()? {
        b'n' => b'\n',
        b'r' => b'\r',
        b't' => b'\t',
        b'x' => {
            let h: String = [it.next(), it.next()]
                .iter()
                .flatten()
                .map(|&b| b as char)
                .collect();
            u8::from_str_radix(&h, 16).unwrap_or(0)
        }
        o => o,
    })
}

// TRLC-LINKS: REQ-SIM-023
fn press(w: Option<&&str>, line: usize) -> Result<bool, String> {
    match w.copied() {
        Some("press" | "on" | "close" | "down") => Ok(true),
        Some("release" | "off" | "open" | "up") => Ok(false),
        o => Err(format!("line {line}: expected press/release, got {o:?}")),
    }
}

// TRLC-LINKS: REQ-SIM-023
fn num<T: std::str::FromStr>(w: Option<&&str>, line: usize, what: &str) -> Result<T, String> {
    w.and_then(|s| s.parse().ok())
        .ok_or_else(|| format!("line {line}: bad {what}"))
}

// TRLC-LINKS: REQ-SIM-023
pub fn parse(text: &str) -> Result<Vec<Step>, String> {
    let mut steps = Vec::new();
    let mut last: Ps = 0;
    for (i, raw) in text.lines().enumerate() {
        let line = i + 1;
        let code = strip_comment(raw);
        let code = code.trim();
        if code.is_empty() {
            continue;
        }
        let (t, rest) = code
            .split_once(char::is_whitespace)
            .ok_or(format!("line {line}: no action"))?;
        let at = step_time(t, last, line)?;
        last = at;
        let action = parse_action(rest.trim(), line)?;
        steps.push(Step { at, line, action });
    }
    Ok(steps)
}

// TRLC-LINKS: REQ-SIM-023
/// The line up to a `#` comment; a '#' inside a quoted string is data.
fn strip_comment(raw: &str) -> String {
    let mut code = String::new();
    let mut quoted = false;
    for c in raw.chars() {
        quoted ^= c == '"';
        if c == '#' && !quoted {
            break;
        }
        code.push(c);
    }
    code
}

// TRLC-LINKS: REQ-SIM-023
/// The time of a line: absolute, or relative to the previous line with a leading `+`; times
/// never go backwards.
fn step_time(t: &str, last: Ps, line: usize) -> Result<Ps, String> {
    let at = match t.strip_prefix('+') {
        Some(r) => last + parse_time(r)?,
        None => parse_time(t)?,
    };
    if at < last {
        return Err(format!("line {line}: time goes backwards"));
    }
    Ok(at)
}

// TRLC-LINKS: REQ-SIM-023
/// The action of a line (its words after the time; `rest` is them as one string).
fn parse_action(rest: &str, line: usize) -> Result<Action, String> {
    let w: Vec<&str> = rest.split_whitespace().collect();
    match w[0] {
        "fs" | "toe" | "switch" | "touch" => switch_action(&w, line),
        "pedal" | "encoder" => control_action(&w, line),
        "type" | "midi" | "midi-file" => byte_action(rest, &w, line),
        "screenshot" | "leds" => output_action(&w, line),
        "usb" if w.get(1) == Some(&"disable-endpoint") => {
            let ep = u8::try_from(int(w.get(2), line)?);
            let ep = ep.map_err(|_| format!("line {line}: endpoint address"))?;
            Ok(Action::Host(HostAction::DisableEndpoint(ep)))
        }
        "usb" => parse_usb(&w, line).map(Action::Usb),
        "core" | "reset" | "powercycle" | "loader" => host_action(&w, line).map(Action::Host),
        "stop" | "powercut" | "emmc" => run_action(&w, line),
        o => Err(format!("line {line}: unknown action '{o}'")),
    }
}

// TRLC-LINKS: REQ-SIM-023
/// `fs N STATE` (host-read footswitch 1-12 = index 31 + N), `toe STATE` (index 44),
/// `switch N STATE` (panel switch), `touch N STATE` (footswitch touch sensor).
fn switch_action(w: &[&str], line: usize) -> Result<Action, String> {
    Ok(match w[0] {
        "fs" => {
            let n: u32 = num(w.get(1), line, "footswitch")?;
            if !(1..=12).contains(&n) {
                return Err(format!("line {line}: footswitch 1-12"));
            }
            Action::HostSwitch {
                index: 31 + n,
                closed: press(w.get(2), line)?,
            }
        }
        "toe" => Action::HostSwitch {
            index: 44,
            closed: press(w.get(1), line)?,
        },
        "switch" => Action::PanelSwitch {
            index: num(w.get(1), line, "switch")?,
            pressed: press(w.get(2), line)?,
        },
        _ => Action::Touch {
            index: num(w.get(1), line, "sensor")?,
            on: press(w.get(2), line)?,
        },
    })
}

// TRLC-LINKS: REQ-SIM-023
/// `pedal CHANNEL POSITION`, `encoder N DETENTS`.
fn control_action(w: &[&str], line: usize) -> Result<Action, String> {
    Ok(match w[0] {
        "pedal" => Action::Pedal {
            channel: num(w.get(1), line, "ADC channel")?,
            position: num(w.get(2), line, "position")?,
        },
        _ => Action::Encoder {
            index: num(w.get(1), line, "encoder")?,
            detents: num(w.get(2), line, "detents")?,
        },
    })
}

// TRLC-LINKS: REQ-SIM-023
/// Bytes into a terminal: `type TERMINAL "text"`, `midi HEX...`, `midi-file FILE`.
fn byte_action(rest: &str, w: &[&str], line: usize) -> Result<Action, String> {
    match w[0] {
        "type" => type_action(rest, w, line),
        "midi" => {
            let bytes: Result<Vec<u8>, _> =
                w[1..].iter().map(|h| u8::from_str_radix(h, 16)).collect();
            Ok(Action::Type {
                terminal: "midi".into(),
                bytes: bytes.map_err(|_| format!("line {line}: hex bytes"))?,
            })
        }
        _ => {
            let f = w.get(1).ok_or(format!("line {line}: file"))?;
            Ok(Action::Type {
                terminal: "midi".into(),
                bytes: std::fs::read(f).map_err(|e| format!("line {line}: {f}: {e}"))?,
            })
        }
    }
}

// TRLC-LINKS: REQ-SIM-023
/// `type TERMINAL "text"`: the text between the first and the last quote, unescaped.
fn type_action(rest: &str, w: &[&str], line: usize) -> Result<Action, String> {
    let term = w
        .get(1)
        .ok_or(format!("line {line}: terminal"))?
        .to_string();
    let q = rest.find('"').ok_or(format!("line {line}: quoted text"))?;
    let e = rest
        .rfind('"')
        .filter(|&e| e > q)
        .ok_or(format!("line {line}: unterminated text"))?;
    Ok(Action::Type {
        terminal: term,
        bytes: unescape(&rest[q + 1..e]),
    })
}

// TRLC-LINKS: REQ-SIM-023
/// `screenshot FILE`, `leds FILE`.
fn output_action(w: &[&str], line: usize) -> Result<Action, String> {
    let path = file_arg(w, 1, line)?;
    Ok(match w[0] {
        "screenshot" => Action::Screenshot { path },
        _ => Action::Leds { path },
    })
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-030
/// `stop`, `powercut`, `emmc FAULT ...`.
fn run_action(w: &[&str], line: usize) -> Result<Action, String> {
    match w[0] {
        "stop" => Ok(Action::Stop),
        "powercut" => Ok(Action::PowerCut),
        _ => emmc_fault(w, line).map(Action::Emmc),
    }
}

// TRLC-LINKS: REQ-SIM-023
/// `core m4|m0 FAULT`, `core m4|m0 hang TIME`, `reset KIND`, `powercycle [TIME] [keep-sram]`,
/// `loader KEYS`.
fn host_action(w: &[&str], line: usize) -> Result<HostAction, String> {
    use crate::host::CoreFault;
    let bad = |s: &str| format!("line {line}: {s}");
    match w {
        ["core", core @ ("m4" | "m0"), fault] => {
            let f = core_fault(fault).ok_or_else(|| bad("hang|hardfault|lockup"))?;
            Ok(HostAction::Core(*core == "m4", f))
        }
        ["core", core @ ("m4" | "m0"), "hang", time] => {
            let t = parse_time(time).map_err(|e| bad(&e))?;
            Ok(HostAction::Core(*core == "m4", CoreFault::HangFor(t)))
        }
        ["core", ..] => Err(bad("core m4|m0 hang [TIME]|hardfault|lockup")),
        ["reset", kind] => scripted_reset(kind)
            .map(HostAction::Reset)
            .ok_or_else(|| bad("reset watchdog|core|pin|sysreset")),
        ["loader", keys] => crate::hostmodel::ScriptLoader::parse(keys)
            .map(|l| HostAction::Loader(Box::new(l)))
            .map_err(|e| bad(&format!("loader: {e}"))),
        ["loader", ..] => Err(bad("loader KEY=VALUE[,KEY=VALUE...]")),
        ["powercycle", rest @ ..] => {
            let (time, keep_sram) = match rest {
                [t @ .., "keep-sram"] => (t, true),
                t => (t, false),
            };
            let off = match time {
                [] => 0,
                [t] => parse_time(t).map_err(|e| bad(&e))?,
                _ => return Err(bad("powercycle [TIME] [keep-sram]")),
            };
            Ok(HostAction::PowerCycle { off, keep_sram })
        }
        _ => Err(bad("reset watchdog|core|pin|sysreset")),
    }
}

// TRLC-LINKS: REQ-SIM-023
fn core_fault(s: &str) -> Option<crate::host::CoreFault> {
    use crate::host::CoreFault as F;
    match s {
        "hang" => Some(F::Hang),
        "hardfault" => Some(F::HardFault),
        "lockup" => Some(F::Lockup),
        _ => None,
    }
}

// TRLC-LINKS: REQ-SIM-023
fn scripted_reset(s: &str) -> Option<crate::host::ScriptedReset> {
    use crate::host::ScriptedReset as R;
    match s {
        "watchdog" => Some(R::Watchdog),
        "core" => Some(R::Core),
        "pin" => Some(R::Pin),
        "sysreset" => Some(R::SysReset),
        _ => None,
    }
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-030
/// `emmc fail-writes on|off`, `emmc fail-reads on|off`, `emmc fault ...`, `emmc cut-after-writes N`.
fn emmc_fault(w: &[&str], line: usize) -> Result<EmmcFault, String> {
    match w.get(1).copied() {
        Some("fail-writes") => on_off(w.get(2), line).map(EmmcFault::FailWrites),
        Some("fail-reads") => on_off(w.get(2), line).map(EmmcFault::FailReads),
        Some("busy") => on_off(w.get(2), line).map(EmmcFault::Busy),
        Some("fails-in") => BusModes::parse(w.get(2).copied().unwrap_or_default())
            .map(EmmcFault::FailsIn)
            .map_err(|e| format!("line {line}: {e}")),
        Some("fault") => sector_fault(w, line).map(EmmcFault::Sector),
        Some("cut-after-writes") => Ok(EmmcFault::CutAfterWrites(int(w.get(2), line)? as u64)),
        _ => Err(format!(
            "line {line}: emmc fail-writes|fail-reads|fault|cut-after-writes"
        )),
    }
}

// TRLC-LINKS: REQ-SIM-118
/// `emmc fault KIND WHERE [TIMES]`, `emmc fault busy WHERE MILLISECONDS`; WHERE is a sector,
/// `any` or `cmdI`, and `:N` for the N-th such access from now on.
fn sector_fault(w: &[&str], line: usize) -> Result<Fault, String> {
    let place = w.get(3).copied().unwrap_or_default();
    let (place, nth) = place.split_once(':').unwrap_or((place, "1"));
    let nth = nth.parse::<u32>().ok().filter(|&n| n > 0);
    let after = nth.ok_or_else(|| format!("line {line}: :N counts from 1"))? - 1;
    let command = place.strip_prefix("cmd").map(|i| int(Some(&i), line));
    let sector = match place {
        "any" => ANY_SECTOR,
        _ if command.is_some() => ANY_SECTOR,
        p => u64::from(int(Some(&p), line)?),
    };
    let kind = match command {
        Some(i) => command_kind(w, (i?, line))?,
        None => fault_kind(w, line)?,
    };
    let is_counted = !matches!(kind, FaultKind::Busy(_)) && w.len() > 4;
    let times = if is_counted { int(w.get(4), line)? } else { 1 };
    Ok(Fault {
        kind,
        sector,
        times,
        after,
    })
}

// TRLC-LINKS: REQ-SIM-118
/// The KIND of `emmc fault` for command `index`.
fn command_kind(w: &[&str], (index, line): (u32, usize)) -> Result<FaultKind, String> {
    let index = u8::try_from(index).map_err(|_| format!("line {line}: no such command"))?;
    let name = w.get(2).copied().unwrap_or_default();
    let known = COMMAND_KINDS.iter().find(|(n, _)| *n == name);
    let &(_, c) = known.ok_or_else(|| format!("line {line}: answer|lost|status|stuck cmdI"))?;
    c.fits(index).map_err(|e| format!("line {line}: {e}"))?;
    Ok(FaultKind::Command(index, c))
}

// TRLC-LINKS: REQ-SIM-118
/// The KIND of `emmc fault`, for `busy` with its time.
fn fault_kind(w: &[&str], line: usize) -> Result<FaultKind, String> {
    let name = w.get(2).copied().unwrap_or_default();
    if name == "busy" {
        let ms = int(w.get(4), line)?;
        return Ok(FaultKind::Busy(u64::from(ms) * sim_core::PS_PER_MS));
    }
    let known = SECTOR_KINDS
        .iter()
        .find(|(n, _)| *n == name)
        .map(|&(_, k)| k);
    known.ok_or_else(|| {
        let names: Vec<_> = SECTOR_KINDS.iter().map(|k| k.0).collect();
        format!("line {line}: {}|busy", names.join("|"))
    })
}

// TRLC-LINKS: REQ-SIM-023, REQ-SIM-030
fn on_off(w: Option<&&str>, line: usize) -> Result<bool, String> {
    match w.copied() {
        Some("on") => Ok(true),
        Some("off") => Ok(false),
        _ => Err(format!("line {line}: on|off")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A few lines of the module doc's example, parsed.
    fn doc_steps() -> Vec<Step> {
        parse(
            "0.5s fs 3 press\n+80ms fs 3 release # c\n1s toe press\n1s pedal 7 0.25\n\
             3s type console \"a#b\\r\\n\"\n3s midi 90 3c 7f\n5s stop\n",
        )
        .unwrap()
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn a_bulk_in_can_read_past_some_transfers() {
        let of = |text: &str| parse(text).map(|s| s[0].action.clone());
        let read = |past| {
            Ok(Action::Usb(UsbAction::BulkIn {
                ep: 0x85,
                len: 512,
                path: "a.bin".into(),
                past,
            }))
        };
        let line = "1s usb bulk-in 0x85 512 a.bin";
        assert_eq!(of(line), read(None));
        let past = Some((vec![0x4f, 0x48], "b.bin".into()));
        assert_eq!(of(&format!("{line} past 4f48 b.bin")), read(past));
        let wrong = ["past 4f48", "4f48 b.bin", "past xx b.bin", "past 4f b c"];
        assert!(wrong.iter().all(|w| of(&format!("{line} {w}")).is_err()));
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn parses_doc_switches_and_times() {
        let s = doc_steps();
        assert_eq!(
            s[0],
            Step {
                at: 500_000_000_000,
                line: 1,
                action: Action::HostSwitch {
                    index: 34,
                    closed: true
                }
            }
        );
        assert_eq!(s[1].at, 580_000_000_000);
        assert_eq!(
            s[2].action,
            Action::HostSwitch {
                index: 44,
                closed: true
            }
        );
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn parses_doc_terminal_bytes() {
        let s = doc_steps();
        assert_eq!(
            s[4].action,
            Action::Type {
                terminal: "console".into(),
                bytes: b"a#b\r\n".to_vec()
            }
        );
        assert_eq!(
            s[5].action,
            Action::Type {
                terminal: "midi".into(),
                bytes: vec![0x90, 0x3c, 0x7f]
            }
        );
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn rejects_backwards_time_and_bad_footswitch() {
        assert!(parse("2s fs 1 press\n1s stop").is_err());
        assert!(parse("1s fs 13 press").is_err());
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn parses_usb_bulk_and_midi() {
        let u = parse("1s usb bulk-out 0x01 0102ff\n+0 usb midi 2 09903c7f 08803c00").unwrap();
        assert_eq!(
            u[0].action,
            Action::Usb(UsbAction::BulkOut {
                ep: 1,
                data: vec![1, 2, 0xff]
            })
        );
        assert_eq!(
            u[1].action,
            Action::Usb(UsbAction::Midi {
                ep: 2,
                events: vec![[9, 0x90, 0x3c, 0x7f], [8, 0x80, 0x3c, 0]]
            })
        );
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn times() {
        assert_eq!(parse_time("20us").unwrap(), 20_000_000);
        assert_eq!(parse_time("2").unwrap(), 2_000_000_000_000);
        assert!(parse_time("-1s").is_err());
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-030
    #[test]
    fn fault_actions_parse() {
        let dir = std::env::temp_dir().join(format!("helixlt-midi-{}", std::process::id()));
        std::fs::write(&dir, [0x90u8, 0x40, 0x7f]).unwrap();
        let text = format!(
            "1ms emmc fail-writes on\n2ms emmc fail-reads off\n3ms emmc cut-after-writes 7\n4ms usb unplug\n5ms usb plug\n6ms midi-file {}\n7ms powercut\n",
            dir.display()
        );
        let s = parse(&text).unwrap();
        std::fs::remove_file(&dir).ok();
        let a: Vec<Action> = s.into_iter().map(|s| s.action).collect();
        assert_eq!(
            a,
            vec![
                Action::Emmc(EmmcFault::FailWrites(true)),
                Action::Emmc(EmmcFault::FailReads(false)),
                Action::Emmc(EmmcFault::CutAfterWrites(7)),
                Action::Usb(UsbAction::Unplug),
                Action::Usb(UsbAction::Plug),
                Action::Type {
                    terminal: "midi".into(),
                    bytes: vec![0x90, 0x40, 0x7f]
                },
                Action::PowerCut,
            ]
        );
    }

    // TRLC-LINKS: REQ-SIM-023, REQ-SIM-118
    #[test]
    fn sector_faults_parse() {
        let one = |l: &str| parse(&format!("1s emmc fault {l}\n")).map(|mut s| s.remove(0).action);
        for (l, kind, times) in [
            ("read-crc 0x10", FaultKind::ReadCrc, 1),
            ("write-crc 16 2", FaultKind::WriteCrc, 2),
            ("program 16 3", FaultKind::Program, 3),
            ("answer 16", FaultKind::Answer, 1),
            ("busy 16 5", FaultKind::Busy(5 * sim_core::PS_PER_MS), 1),
        ] {
            let f = Fault {
                kind,
                sector: 16,
                times,
                after: 0,
            };
            assert_eq!(one(l), Ok(Action::Emmc(EmmcFault::Sector(f))));
        }
        let any = Fault {
            kind: FaultKind::Silent,
            sector: ANY_SECTOR,
            times: 9,
            after: 0,
        };
        assert_eq!(
            one("silent any 9"),
            Ok(Action::Emmc(EmmcFault::Sector(any)))
        );
        for l in ["", "melt 1", "program", "busy 16", "program 1 x"] {
            assert!(one(l).is_err(), "{l}");
        }
    }

    // TRLC-LINKS: REQ-SIM-118
    #[test]
    fn faults_by_count_and_by_command() {
        use devices::emmc_fault::CommandFault as C;
        let one = |l: &str| parse(&format!("1s emmc fault {l}\n")).map(|mut s| s.remove(0).action);
        for (l, kind, times, after) in [
            ("read-crc any:1", FaultKind::ReadCrc, 1, 0),
            ("stuck-write any:3", FaultKind::StuckWrite, 1, 2),
            (
                "busy any:2 5",
                FaultKind::Busy(5 * sim_core::PS_PER_MS),
                1,
                1,
            ),
            ("lost cmd13:2 4", FaultKind::Command(13, C::Lost), 4, 1),
            ("answer cmd6", FaultKind::Command(6, C::Answer), 1, 0),
        ] {
            let f = Fault {
                kind,
                sector: ANY_SECTOR,
                times,
                after,
            };
            assert_eq!(one(l), Ok(Action::Emmc(EmmcFault::Sector(f))), "{l}");
        }
        for l in [
            "read-crc any:0",
            "read-crc cmd17",
            "lost 5",
            "status cmd1",
            "lost cmd64",
            "lost cmd",
        ] {
            assert!(one(l).is_err(), "{l}");
        }
    }

    // TRLC-LINKS: REQ-SIM-023
    #[test]
    fn host_and_port_actions_parse() {
        use crate::host::{CoreFault, ScriptedReset};
        let one = |s: &str| parse(&format!("1ms {s}")).map(|v| v[0].action.clone());
        let ms = sim_core::PS_PER_MS;
        let port = |event, delay| Action::Usb(UsbAction::Port { event, delay });
        let cycle = |off, keep_sram| Action::Host(HostAction::PowerCycle { off, keep_sram });
        let host = |a| Action::Host(a);
        for (text, want) in [
            (
                "core m0 hang",
                host(HostAction::Core(false, CoreFault::Hang)),
            ),
            (
                "core m4 hang 1200us",
                host(HostAction::Core(true, CoreFault::HangFor(1200 * ms / 1000))),
            ),
            ("reset pin", host(HostAction::Reset(ScriptedReset::Pin))),
            (
                "loader check=crc,wdtof=clear",
                host(HostAction::Loader(Box::new(
                    crate::hostmodel::ScriptLoader::parse("check=crc,wdtof=clear").unwrap(),
                ))),
            ),
            ("powercycle", cycle(0, false)),
            ("powercycle keep-sram", cycle(0, true)),
            ("powercycle 5ms keep-sram", cycle(5 * ms, true)),
            (
                "usb disable-endpoint 0x81",
                host(HostAction::DisableEndpoint(0x81)),
            ),
            ("usb bus-reset", port(PortEvent::BusReset, 0)),
            ("usb unplug in 2ms", port(PortEvent::Unplug, 2 * ms)),
            (
                "usb speed full in 1ms",
                port(PortEvent::HighSpeed(false), ms),
            ),
            ("emmc busy on", Action::Emmc(EmmcFault::Busy(true))),
        ] {
            assert_eq!(one(text), Ok(want), "{text}");
        }
        for bad in [
            "core m1 hang",
            "core m4",
            "core m4 hang soon",
            "core m4 lockup 1ms",
            "reset",
            "reset x",
            "powercycle 1ms 2ms",
            "loader",
            "loader check=maybe",
            "usb speed",
            "usb unplug 5ms",
            "usb disable-endpoint",
            "emmc busy",
            "emmc fails-in 2bit",
        ] {
            assert!(one(bad).is_err(), "{bad}");
        }
    }
}
