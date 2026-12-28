// ENGMODEL-OWNER-UNIT: FU-CLI
//! Output held back while the board runs a speculative span (`board::cosim::SpanIo`): the chip
//! models print diagnostics straight to stderr from inside their `run`, so while a span may still
//! be discarded, file descriptor 2 points to an unlinked temporary file. A kept span's bytes are
//! then written to the real stderr, a discarded span's are dropped (its run again prints them
//! once). Everything else the CLI sends out (console, USB/IP, files) goes through board state
//! between `run_until` calls and needs no holding back. A panic inside a span first puts the real
//! stderr back and writes what was held, so the panic message is never lost.

#[cfg(unix)]
mod imp {
    use std::fs::{File, OpenOptions};
    use std::io::{Read, Seek, SeekFrom, Write};
    use std::mem::ManuallyDrop;
    use std::os::fd::{AsRawFd, FromRawFd};
    use std::sync::atomic::{AtomicI32, Ordering};

    extern "C" {
        fn dup(fd: i32) -> i32;
        fn dup2(old: i32, new: i32) -> i32;
    }

    /// The real stderr (a duplicate of the original fd 2) while it is held back, else -1.
    static HELD: AtomicI32 = AtomicI32::new(-1);
    /// The holding file's descriptor, for the panic hook.
    static BUF: AtomicI32 = AtomicI32::new(-1);

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
    /// Put the real stderr back on fd 2; write the held bytes to it if `keep`; empty the file.
    fn release(keep: bool) {
        let saved = HELD.swap(-1, Ordering::SeqCst);
        let buf = BUF.load(Ordering::SeqCst);
        if saved < 0 || buf < 0 {
            return;
        }
        // SAFETY: `saved` is a descriptor this process duplicated and keeps open (HoldStderr
        // owns the holding file, HELD names `saved` only while it is open).
        unsafe {
            dup2(saved, 2);
        }
        // SAFETY: `buf` is the holding file's descriptor, open for the life of HoldStderr;
        // ManuallyDrop keeps this temporary File from closing it.
        let mut f = ManuallyDrop::new(unsafe { File::from_raw_fd(buf) });
        if keep {
            let mut held = Vec::new();
            if f.seek(SeekFrom::Start(0)).is_ok() && f.read_to_end(&mut held).is_ok() {
                let _ = std::io::stderr().write_all(&held);
            }
        }
        let _ = f.set_len(0);
        let _ = f.seek(SeekFrom::Start(0));
    }

    pub struct HoldStderr {
        _buf: File,
        saved: i32,
    }

    impl HoldStderr {
        // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
        pub fn new() -> Option<Self> {
            let p = std::env::temp_dir().join(format!(
                "helixlt-sim-stderr-{}-{:p}",
                std::process::id(),
                &HELD
            ));
            let buf = OpenOptions::new()
                .read(true)
                .write(true)
                .create_new(true)
                .open(&p)
                .ok()?;
            let _ = std::fs::remove_file(&p);
            // SAFETY: dup of the process's own stderr; the result is checked.
            let saved = unsafe { dup(2) };
            if saved < 0 {
                return None;
            }
            BUF.store(buf.as_raw_fd(), Ordering::SeqCst);
            let prev = std::panic::take_hook();
            std::panic::set_hook(Box::new(move |info| {
                release(true);
                prev(info)
            }));
            Some(HoldStderr { _buf: buf, saved })
        }
    }

    impl board::cosim::SpanIo for HoldStderr {
        // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
        fn begin(&mut self) {
            if HELD.load(Ordering::SeqCst) >= 0 {
                return;
            }
            // SAFETY: both descriptors are open (see `release`).
            unsafe {
                dup2(BUF.load(Ordering::SeqCst), 2);
            }
            HELD.store(self.saved, Ordering::SeqCst);
        }
        // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
        fn commit(&mut self) {
            release(true);
        }
        // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
        fn abort(&mut self) {
            release(false);
        }
    }

    impl Drop for HoldStderr {
        // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
        fn drop(&mut self) {
            release(true);
        }
    }
}

// TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
/// A holder for the board's speculative spans, or None where the platform has none (the CLI
/// then runs without speculation).
pub fn hold_stderr() -> Option<Box<dyn board::cosim::SpanIo>> {
    #[cfg(unix)]
    {
        imp::HoldStderr::new().map(|h| Box::new(h) as Box<dyn board::cosim::SpanIo>)
    }
    #[cfg(not(unix))]
    {
        None
    }
}
