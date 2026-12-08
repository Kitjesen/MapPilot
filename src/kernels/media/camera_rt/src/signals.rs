//! Async-signal-safe `SIGINT`/`SIGTERM` shutdown flag shared by camera runtime binaries.

use std::sync::atomic::{AtomicBool, Ordering};

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

pub fn stop_requested() -> bool {
    STOP_REQUESTED.load(Ordering::Relaxed)
}

pub fn request_stop() {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
}

#[cfg(unix)]
extern "C" fn handle_stop(_sig: libc::c_int) {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
}

/// Install `SIGINT` and `SIGTERM` handlers without `SA_RESTART` so blocking `poll`/`read`
/// syscalls wake immediately with `EINTR` on shutdown.
#[cfg(unix)]
pub fn install_stop_handlers() {
    STOP_REQUESTED.store(false, Ordering::SeqCst);
    unsafe {
        let mut act: libc::sigaction = std::mem::zeroed();
        act.sa_sigaction = handle_stop as *const () as usize;
        libc::sigemptyset(&mut act.sa_mask);
        act.sa_flags = 0;
        libc::sigaction(libc::SIGINT, &act, std::ptr::null_mut());
        libc::sigaction(libc::SIGTERM, &act, std::ptr::null_mut());
    }
}

#[cfg(not(unix))]
pub fn install_stop_handlers() {
    STOP_REQUESTED.store(false, Ordering::SeqCst);
}
