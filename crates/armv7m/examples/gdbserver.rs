// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Run a raw Thumb image on a flat-memory core and serve GDB on a TCP port:
//!   cargo run -p armv7m --example gdbserver -- image.bin [load_addr=0] [port=3333] [m4f|m3|m0]
//! The image starts with a vector table (initial SP, reset vector). Then:
//!   gdb-multiarch -ex 'target remote :3333'
use armv7m::gdb::{stop_for, Action, CpuTarget, GdbStub, Stop};
use armv7m::{Config, Cpu, FlatBus, StopReason};
use std::net::TcpListener;

type Stub = GdbStub<std::net::TcpStream>;

// TRLC-LINKS: REQ-SIM-043
fn main() -> std::io::Result<()> {
    let a: Vec<String> = std::env::args().collect();
    let (mut cpu, mut bus) = machine(&a)?;
    let port = a.get(3).map(|s| s.parse().unwrap()).unwrap_or(3333u16);
    let l = TcpListener::bind(("127.0.0.1", port))?;
    eprintln!("gdbserver: listening on 127.0.0.1:{port}");
    let (s, _) = l.accept()?;
    s.set_nodelay(true)?;
    s.set_nonblocking(true)?;
    let mut stub = GdbStub::new(s);
    let mut mode = Action::None;
    while stub.connected {
        let act = stub.poll(&mut CpuTarget {
            cpu: &mut cpu,
            bus: &mut bus,
        })?;
        let Some(m) = next_mode(&mut stub, act, mode)? else {
            break;
        };
        mode = advance(&mut stub, (&mut cpu, &mut bus), m)?;
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-043
/// The core (from the arguments: image, load address, core type) reset from the image.
fn machine(a: &[String]) -> std::io::Result<(Cpu, FlatBus)> {
    let img = std::fs::read(&a[1])?;
    let base = a
        .get(2)
        .map(|s| u32::from_str_radix(s.trim_start_matches("0x"), 16).unwrap())
        .unwrap_or(0);
    let cfg = match a.get(4).map(|s| s.as_str()) {
        Some("m0") => Config::cortex_m0(32),
        Some("m3") => Config::cortex_m3(64, 3),
        _ => Config::cortex_m4f(64, 3),
    };
    let mut bus = FlatBus::new(base, 0x10_0000.max(img.len()));
    bus.load(base, &img);
    let mut cpu = Cpu::new(Config {
        reset_vtor: base,
        ..cfg
    });
    cpu.reset(&mut bus);
    cpu.debug_halt_on_bkpt = true;
    Ok((cpu, bus))
}

// TRLC-LINKS: REQ-SIM-043
/// The run mode after the debugger's request `act` (None: the session ends).
fn next_mode(stub: &mut Stub, act: Action, mode: Action) -> std::io::Result<Option<Action>> {
    Ok(match act {
        Action::Continue | Action::Step => Some(act),
        Action::Halt => {
            stub.report_stop(Stop::Interrupt)?;
            Some(Action::None)
        }
        Action::Detach | Action::Kill => None,
        Action::None => Some(mode),
    })
}

// TRLC-LINKS: REQ-SIM-043
/// Run the core one step or one slice in `mode`, reporting a stop; returns the mode after.
fn advance(
    stub: &mut Stub,
    (cpu, bus): (&mut Cpu, &mut FlatBus),
    mode: Action,
) -> std::io::Result<Action> {
    match mode {
        Action::Step => {
            let r = cpu.step_instruction(bus);
            stub.report_stop(stop_for(r).unwrap_or(Stop::Step))?;
            Ok(Action::None)
        }
        Action::Continue => {
            cpu.step(bus, 100_000);
            let r = cpu.stop_reason();
            let stop = match stop_for(r) {
                Some(st) => st,
                None if r == StopReason::Budget => return Ok(mode),
                None => Stop::Fault,
            };
            stub.report_stop(stop)?;
            Ok(Action::None)
        }
        _ => {
            std::thread::sleep(std::time::Duration::from_millis(2));
            Ok(mode)
        }
    }
}
