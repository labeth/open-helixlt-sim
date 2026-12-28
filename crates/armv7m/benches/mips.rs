// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! Throughput benchmark: `cargo bench -p armv7m`. Prints million instructions per second
//! for an ALU/load/store/branch loop on a flat zero-wait-state bus.
use armv7m::{Config, Cpu, FlatBus};
use std::time::Instant;

/// ldr r4, =0x10000 ; movs r0, #0 ; movs r1, #0 ; outer: ldr r2, =1000 ; inner: ldr r3, [r4] ;
/// adds r3, r3, r1 ; str r3, [r4, #4] ; add.w r1, r1, r3, lsl #2 ; eor r0, r0, r1 ;
/// ubfx r5, r0, #3, #5 ; subs r2, #1 ; bne inner ; b outer
const BENCH: &[u8] = &[
    0x07, 0x4c, 0x00, 0x20, 0x00, 0x21, 0x07, 0x4a, 0x23, 0x68, 0x5b, 0x18, 0x63, 0x60, 0x01, 0xeb,
    0x83, 0x01, 0x80, 0xea, 0x01, 0x00, 0xc0, 0xf3, 0xc4, 0x05, 0x01, 0x3a, 0xf4, 0xd1, 0xf2, 0xe7,
    0x00, 0x00, 0x01, 0x00, 0xe8, 0x03, 0x00, 0x00,
];

/// loop: subs r2, #1 ; bne loop
const LOOP2: &[u8] = &[0x01, 0x3a, 0xfd, 0xd1];
/// loop: 6 x adds r0, r0, r1 ; subs r2, #1 ; bne loop
const ALU8: &[u8] = &[
    0x40, 0x18, 0x40, 0x18, 0x40, 0x18, 0x40, 0x18, 0x40, 0x18, 0x40, 0x18, 0x01, 0x3a, 0xf7, 0xd1,
];
/// loop: 6 x ldr r3, [r4] ; subs r2, #1 ; bne loop
const LD8: &[u8] = &[
    0x23, 0x68, 0x23, 0x68, 0x23, 0x68, 0x23, 0x68, 0x23, 0x68, 0x23, 0x68, 0x01, 0x3a, 0xf7, 0xd1,
];

/// loop: bl f ; subs r2,#1 ; bne loop ; b . ; f: adds r0,r0,r1 ; ldr r3,[r4] ;
/// adds r0,r0,r3 ; push {r4,lr} ; pop {r4,pc}   (calls and returns: several blocks)
const CALL: &[u8] = &[
    0x00, 0xf0, 0x03, 0xf8, 0x01, 0x3a, 0xfb, 0xd1, 0xfe, 0xe7, 0x40, 0x18, 0x23, 0x68, 0xc0, 0x18,
    0x10, 0xb5, 0x10, 0xbd,
];

fn run(cfg: Config, label: &str) {
    if let Ok(which) = std::env::var("ARMBENCH") {
        let p: &[u8] = match which.as_str() {
            "ld" => LD8,
            "alu" => ALU8,
            "loop2" => LOOP2,
            "call" => CALL,
            _ => BENCH,
        };
        run_prog(cfg, &which, p);
        std::process::exit(0);
    }
    run_prog(cfg.clone(), label, BENCH);
    if std::env::args().any(|a| a == "--all") {
        run_prog(cfg.clone(), &format!("{label} b."), &[0xfe, 0xe7]);
        run_prog(
            cfg.clone(),
            &format!("{label} nop"),
            &[
                0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf,
                0xf6, 0xe7,
            ],
        );
        run_prog(cfg.clone(), &format!("{label} loop2"), LOOP2);
        run_prog(cfg.clone(), &format!("{label} alu8"), ALU8);
        run_prog(cfg.clone(), &format!("{label} ld8"), LD8);
        run_prog(cfg, &format!("{label} call"), CALL);
    }
}

fn run_prog(cfg: Config, label: &str, prog: &[u8]) {
    let mut bus = FlatBus::new(0, 0x2_0000);
    bus.write32(0, 0x1_8000);
    bus.write32(4, 0x201);
    bus.load(0x200, prog);
    let mut cpu = Cpu::new(cfg);
    cpu.reset(&mut bus);
    cpu.set_reg(2, u32::MAX);
    cpu.set_reg(4, 0x1_0000);
    cpu.step(&mut bus, 1_000_000);
    let i0 = cpu.st.instret;
    let hc = HostCounters::new();
    let h0 = hc.as_ref().map(|h| h.read());
    let t = Instant::now();
    let c0 = thread_cpu_ns();
    let cycles = cpu.step(&mut bus, 300_000_000);
    let wall = t.elapsed().as_secs_f64();
    // CPU time of this thread (the machine may be shared): /proc/thread-self/schedstat
    let dt = c0
        .and_then(|c0| thread_cpu_ns().map(|c1| (c1 - c0) as f64 / 1e9))
        .unwrap_or(wall);
    let n = cpu.st.instret - i0;
    eprintln!(
        "  decodes {} jit functions {}",
        cpu.decodes,
        cpu.jit_functions()
    );
    if let (Some(h), Some((i0h, c0h))) = (hc.as_ref(), h0) {
        let (i1, c1) = h.read();
        println!(
            "{label}: {:.1} host instructions and {:.1} host cycles per emulated instruction (IPC {:.2})",
            (i1 - i0h) as f64 / n as f64,
            (c1 - c0h) as f64 / n as f64,
            (i1 - i0h) as f64 / (c1 - c0h) as f64
        );
    }
    println!(
        "{label}: {:.1} MIPS ({n} instructions, {cycles} cycles, {:.2} s, CPI {:.2})",
        n as f64 / dt / 1e6,
        dt,
        cycles as f64 / n as f64
    );
}

/// Host instructions and cycles retired in user mode by this thread (perf_event_open; works with
/// perf_event_paranoid <= 2). A load-independent measure of interpreter cost.
struct HostCounters {
    fds: [i32; 2],
}
impl HostCounters {
    fn new() -> Option<Self> {
        let mut fds = [-1; 2];
        for (i, cfg) in [1u64 /* INSTRUCTIONS */, 0 /* CPU_CYCLES */]
            .iter()
            .enumerate()
        {
            let mut attr = [0u64; 16]; // struct perf_event_attr (zeroed, 128 bytes)
            attr[0] = (size_of_val(&attr) as u64) << 32; // type 0 = HARDWARE, size
            attr[1] = *cfg;
            attr[4] = 1 | 2; // read_format: TOTAL_TIME_ENABLED | TOTAL_TIME_RUNNING (multiplexing)
                             // flags: disabled=0, exclude_kernel (bit 5), exclude_hv (bit 6)
            attr[5] = (1 << 5) | (1 << 6);
            // SAFETY: perf_event_open with a valid, fully initialised attr buffer; no memory is
            // retained by the kernel after the call.
            let fd =
                unsafe { libc::syscall(libc::SYS_perf_event_open, attr.as_ptr(), 0, -1, -1, 0) }
                    as i32;
            if fd < 0 {
                return None;
            }
            fds[i] = fd;
        }
        Some(HostCounters { fds })
    }
    fn read(&self) -> (u64, u64) {
        let mut v = [0u64; 2];
        for (i, fd) in self.fds.iter().enumerate() {
            let mut x = [0u64; 3];
            // SAFETY: `x` is a writable 24-byte buffer for the duration of the call.
            unsafe { libc::read(*fd, x.as_mut_ptr().cast::<libc::c_void>(), 24) };
            // scale by enabled/running when the PMU multiplexes counters
            v[i] = if x[2] == 0 {
                0
            } else {
                (x[0] as u128 * x[1] as u128 / x[2] as u128) as u64
            };
        }
        (v[0], v[1])
    }
}

fn thread_cpu_ns() -> Option<u64> {
    std::fs::read_to_string("/proc/thread-self/schedstat")
        .ok()?
        .split_whitespace()
        .next()?
        .parse()
        .ok()
}

fn main() {
    run(Config::cortex_m3(41, 5), "cortex-m3");
    run(Config::cortex_m4f(53, 3), "cortex-m4f");
    run(Config::cortex_m3(41, 5), "cortex-m3");
}
