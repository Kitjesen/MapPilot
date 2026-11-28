//! Cross-platform OS runtime helpers for simulation adapter binaries:
//! - Process stop signal handling (`SIGINT`/`SIGTERM` on Unix, `SetConsoleCtrlHandler` on Windows)
//! - Host boot-time monotonic clock (`CLOCK_BOOTTIME` on Linux, `QueryPerformanceCounter` on Windows)
//! - Non-blocking stdin pipe reader (`poll` on Unix, `PeekNamedPipe` on Windows)

use std::sync::atomic::{AtomicBool, Ordering};

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

pub fn stop_requested() -> bool {
    STOP_REQUESTED.load(Ordering::SeqCst)
}

pub fn reset_stop_requested() {
    STOP_REQUESTED.store(false, Ordering::SeqCst);
}

pub fn request_stop() {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
}

#[cfg(unix)]
extern "C" fn handle_unix_signal(_sig: libc::c_int) {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
}

#[cfg(unix)]
pub fn install_stop_signal_handlers() {
    unsafe {
        libc::signal(libc::SIGINT, handle_unix_signal as *const () as usize);
        libc::signal(libc::SIGTERM, handle_unix_signal as *const () as usize);
    }
}

#[cfg(windows)]
extern "system" fn handle_windows_ctrl(_ctrl_type: u32) -> i32 {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
    1
}

#[cfg(windows)]
pub fn install_stop_signal_handlers() {
    #[link(name = "kernel32")]
    extern "system" {
        fn SetConsoleCtrlHandler(
            handler_routine: Option<extern "system" fn(u32) -> i32>,
            add: i32,
        ) -> i32;
    }
    unsafe {
        let _ = SetConsoleCtrlHandler(Some(handle_windows_ctrl), 1);
    }
}

#[cfg(target_os = "linux")]
pub fn boot_time_ns() -> Result<u64, String> {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    let rc = unsafe { libc::clock_gettime(libc::CLOCK_BOOTTIME, &mut ts) };
    if rc != 0 || ts.tv_sec < 0 || ts.tv_nsec < 0 {
        return Err("clock_gettime(CLOCK_BOOTTIME) failed".to_owned());
    }
    Ok((ts.tv_sec as u64) * 1_000_000_000 + (ts.tv_nsec as u64))
}

#[cfg(all(unix, not(target_os = "linux")))]
pub fn boot_time_ns() -> Result<u64, String> {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    let rc = unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
    if rc != 0 || ts.tv_sec < 0 || ts.tv_nsec < 0 {
        return Err("clock_gettime(CLOCK_MONOTONIC) failed".to_owned());
    }
    Ok((ts.tv_sec as u64) * 1_000_000_000 + (ts.tv_nsec as u64))
}

#[cfg(windows)]
pub fn boot_time_ns() -> Result<u64, String> {
    #[link(name = "kernel32")]
    extern "system" {
        fn QueryPerformanceCounter(lp_performance_count: *mut i64) -> i32;
        fn QueryPerformanceFrequency(lp_frequency: *mut i64) -> i32;
    }
    let mut counter: i64 = 0;
    let mut freq: i64 = 0;
    let ok_c = unsafe { QueryPerformanceCounter(&mut counter) };
    let ok_f = unsafe { QueryPerformanceFrequency(&mut freq) };
    if ok_c == 0 || ok_f == 0 || counter <= 0 || freq <= 0 {
        return Err("QueryPerformanceCounter failed".to_owned());
    }
    let ticks = counter as u64;
    let ticks_per_sec = freq as u64;
    let seconds = ticks / ticks_per_sec;
    let remainder = ticks % ticks_per_sec;
    if seconds > u64::MAX / 1_000_000_000 {
        return Err("host boot clock overflow".to_owned());
    }
    Ok(seconds * 1_000_000_000 + ((remainder as u128) * 1_000_000_000 / (ticks_per_sec as u128)) as u64)
}

pub fn bridge_now_ns() -> Result<i64, String> {
    let value = boot_time_ns()?;
    if value > i64::MAX as u64 {
        return Err("host boot clock exceeds signed nanoseconds".to_owned());
    }
    Ok(value as i64)
}

#[derive(Debug)]
pub struct StdinPipePoller {
    #[cfg(windows)]
    handle: *mut std::ffi::c_void,
}

#[cfg(unix)]
impl StdinPipePoller {
    pub fn new() -> Result<Self, String> {
        Ok(Self {})
    }

    /// Reads any immediately available bytes from stdin without blocking.
    /// Returns `Ok((bytes, eof))`.
    pub fn read_available(&mut self) -> Result<(Vec<u8>, bool), String> {
        let mut out = Vec::new();
        let mut buf = [0u8; 1024];
        loop {
            let mut pfd = libc::pollfd {
                fd: libc::STDIN_FILENO,
                events: libc::POLLIN | libc::POLLHUP,
                revents: 0,
            };
            let ready = unsafe { libc::poll(&mut pfd, 1, 0) };
            if ready < 0 {
                let err = std::io::Error::last_os_error();
                if err.kind() == std::io::ErrorKind::Interrupted {
                    continue;
                }
                return Err("poll(controller stdin) failed".to_owned());
            }
            if ready == 0 {
                return Ok((out, false));
            }
            if (pfd.revents & (libc::POLLERR | libc::POLLNVAL)) != 0 {
                return Err("controller stdin pipe failed".to_owned());
            }
            let n = unsafe {
                libc::read(
                    libc::STDIN_FILENO,
                    buf.as_mut_ptr().cast::<libc::c_void>(),
                    buf.len(),
                )
            };
            if n < 0 {
                let err = std::io::Error::last_os_error();
                if err.kind() == std::io::ErrorKind::Interrupted {
                    continue;
                }
                return Err("read(controller stdin) failed".to_owned());
            }
            if n == 0 {
                return Ok((out, true));
            }
            out.extend_from_slice(&buf[..n as usize]);
        }
    }
}

#[cfg(windows)]
impl StdinPipePoller {
    pub fn new() -> Result<Self, String> {
        const STD_INPUT_HANDLE: u32 = (-10i32) as u32;
        const FILE_TYPE_PIPE: u32 = 0x0003;
        #[link(name = "kernel32")]
        extern "system" {
            fn GetStdHandle(n_std_handle: u32) -> *mut std::ffi::c_void;
            fn GetFileType(h_file: *mut std::ffi::c_void) -> u32;
        }
        let handle = unsafe { GetStdHandle(STD_INPUT_HANDLE) };
        let invalid = (-1isize) as *mut std::ffi::c_void;
        if handle.is_null() || handle == invalid || unsafe { GetFileType(handle) } != FILE_TYPE_PIPE
        {
            return Err("controller stdin must be an inherited pipe".to_owned());
        }
        Ok(Self { handle })
    }

    pub fn read_available(&mut self) -> Result<(Vec<u8>, bool), String> {
        const ERROR_BROKEN_PIPE: i32 = 109;
        #[link(name = "kernel32")]
        extern "system" {
            fn PeekNamedPipe(
                h_named_pipe: *mut std::ffi::c_void,
                lp_buffer: *mut std::ffi::c_void,
                n_buffer_size: u32,
                lp_bytes_read: *mut u32,
                lp_total_bytes_avail: *mut u32,
                lp_bytes_left_this_message: *mut u32,
            ) -> i32;
            fn ReadFile(
                h_file: *mut std::ffi::c_void,
                lp_buffer: *mut std::ffi::c_void,
                n_number_of_bytes_to_read: u32,
                lp_number_of_bytes_read: *mut u32,
                lp_overlapped: *mut std::ffi::c_void,
            ) -> i32;
        }
        let mut out = Vec::new();
        let mut buf = [0u8; 1024];
        loop {
            let mut available: u32 = 0;
            let ok = unsafe {
                PeekNamedPipe(
                    self.handle,
                    std::ptr::null_mut(),
                    0,
                    std::ptr::null_mut(),
                    &mut available,
                    std::ptr::null_mut(),
                )
            };
            if ok == 0 {
                let err = std::io::Error::last_os_error().raw_os_error().unwrap_or(0);
                if err == ERROR_BROKEN_PIPE {
                    return Ok((out, true));
                }
                return Err("PeekNamedPipe(controller stdin) failed".to_owned());
            }
            if available == 0 {
                return Ok((out, false));
            }
            let req = available.min(buf.len() as u32);
            let mut read_count: u32 = 0;
            let ok = unsafe {
                ReadFile(
                    self.handle,
                    buf.as_mut_ptr().cast::<std::ffi::c_void>(),
                    req,
                    &mut read_count,
                    std::ptr::null_mut(),
                )
            };
            if ok == 0 {
                let err = std::io::Error::last_os_error().raw_os_error().unwrap_or(0);
                if err == ERROR_BROKEN_PIPE {
                    return Ok((out, true));
                }
                return Err("ReadFile(controller stdin) failed".to_owned());
            }
            if read_count == 0 {
                return Ok((out, true));
            }
            out.extend_from_slice(&buf[..read_count as usize]);
        }
    }
}
