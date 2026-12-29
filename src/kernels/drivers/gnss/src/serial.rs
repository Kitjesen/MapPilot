//! Zero-dependency POSIX termios serial reader for WTRTK-980 GNSS receivers.

#[cfg(target_os = "linux")]
mod linux {
    use std::collections::BTreeSet;
    use std::ffi::{c_int, c_ulong};
    use std::fs::{self, File, OpenOptions};
    use std::io::{ErrorKind, Read, Write};
    use std::os::unix::fs::OpenOptionsExt;
    use std::os::unix::io::AsRawFd;
    use std::path::Path;
    use std::time::Instant;

    const O_NOCTTY: i32 = 0x100;
    const O_NONBLOCK: i32 = 0x800;

    // Linux asm-generic/termbits.h constants (identical on x86_64 and aarch64).
    const B9600: u32 = 0x000d;
    const B19200: u32 = 0x000e;
    const B38400: u32 = 0x000f;
    const B57600: u32 = 0x1001;
    const B115200: u32 = 0x1002;
    const B230400: u32 = 0x1003;
    const B460800: u32 = 0x1004;
    const B921600: u32 = 0x1007;

    const CLOCAL: u32 = 0x0800;
    const CREAD: u32 = 0x0080;
    const PARENB: u32 = 0x0100;
    const CSTOPB: u32 = 0x0040;
    const CSIZE: u32 = 0x0030;
    const CS8: u32 = 0x0030;
    const CRTSCTS: u32 = 0x8000_0000;

    const VTIME: usize = 5;
    const VMIN: usize = 6;
    const TCSANOW: c_int = 0;
    const TCIOFLUSH: c_int = 2;

    const POLLIN: i16 = 0x0001;
    const POLLERR: i16 = 0x0008;
    const POLLHUP: i16 = 0x0010;
    const POLLNVAL: i16 = 0x0020;

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct Termios {
        c_iflag: u32,
        c_oflag: u32,
        c_cflag: u32,
        c_lflag: u32,
        c_line: u8,
        c_cc: [u8; 32],
        c_ispeed: u32,
        c_ospeed: u32,
    }

    const _: () = assert!(std::mem::size_of::<Termios>() == 60);

    #[repr(C)]
    struct PollFd {
        fd: c_int,
        events: i16,
        revents: i16,
    }

    extern "C" {
        fn tcgetattr(fd: c_int, termios_p: *mut Termios) -> c_int;
        fn tcsetattr(fd: c_int, optional_actions: c_int, termios_p: *const Termios) -> c_int;
        fn tcflush(fd: c_int, queue_selector: c_int) -> c_int;
        fn cfmakeraw(termios_p: *mut Termios);
        fn cfsetispeed(termios_p: *mut Termios, speed: u32) -> c_int;
        fn cfsetospeed(termios_p: *mut Termios, speed: u32) -> c_int;
        fn poll(fds: *mut PollFd, nfds: c_ulong, timeout: c_int) -> c_int;
    }

    fn baud_to_speed(baud: i32) -> Result<u32, String> {
        match baud {
            9600 => Ok(B9600),
            19200 => Ok(B19200),
            38400 => Ok(B38400),
            57600 => Ok(B57600),
            115200 => Ok(B115200),
            230400 => Ok(B230400),
            460800 => Ok(B460800),
            921600 => Ok(B921600),
            other => Err(format!("unsupported GNSS baud rate: {other}")),
        }
    }

    fn canonical_or_self(path: &str) -> String {
        fs::canonicalize(path)
            .map(|p| p.to_string_lossy().into_owned())
            .unwrap_or_else(|_| path.to_owned())
    }

    pub fn list_serial_devices() -> Vec<String> {
        let Ok(entries) = fs::read_dir("/dev") else {
            return Vec::new();
        };
        let mut seen = BTreeSet::new();
        let mut devices = Vec::new();
        for entry in entries.flatten() {
            let name = entry.file_name();
            let name = name.to_string_lossy();
            if !name.starts_with("ttyUSB") && !name.starts_with("ttyACM") {
                continue;
            }
            let path = format!("/dev/{name}");
            let real = canonical_or_self(&path);
            if seen.insert(real) {
                devices.push(path);
            }
        }
        devices.sort();
        devices
    }

    pub fn find_wtrtk980_device(preferred: &str, baud: i32, timeout_ms: i32) -> String {
        let mut candidates = Vec::new();
        if !preferred.is_empty() && preferred != "auto" && Path::new(preferred).exists() {
            candidates.push(preferred.to_owned());
        }
        if Path::new("/dev/rtk").exists() {
            candidates.push("/dev/rtk".to_owned());
        }
        if Path::new("/dev/wtrtk980").exists() {
            candidates.push("/dev/wtrtk980".to_owned());
        }
        candidates.extend(list_serial_devices());

        let mut seen = BTreeSet::new();
        for candidate in candidates {
            let real = canonical_or_self(&candidate);
            if !seen.insert(real) {
                continue;
            }
            let mut reader = SerialReader::new(candidate.clone(), baud, timeout_ms);
            if reader.open().is_err() {
                continue;
            }
            for _ in 0..4 {
                let Ok(Some(line)) = reader.read_line() else {
                    continue;
                };
                if line.starts_with("$GNGGA")
                    || line.starts_with("$GPGGA")
                    || line.starts_with("$GNRMC")
                    || line.starts_with("$GPRMC")
                    || line.starts_with("#UNIHEADINGA")
                    || line.starts_with("#BASEINFOA")
                {
                    return candidate;
                }
            }
        }
        String::new()
    }

    /// Cloneable writer handle sharing the open serial fd so an NTRIP thread can feed RTCM3.
    pub struct SerialWriter {
        file: File,
        device: String,
    }

    impl SerialWriter {
        pub fn write_all_bytes(&mut self, data: &[u8]) -> Result<(), String> {
            self.file
                .write_all(data)
                .map_err(|e| format!("serial write failed on {}: {e}", self.device))
        }
    }

    pub struct SerialReader {
        device: String,
        baud: i32,
        timeout_ms: i32,
        file: Option<File>,
    }

    impl SerialReader {
        pub fn new(device: String, baud: i32, timeout_ms: i32) -> Self {
            Self {
                device,
                baud,
                timeout_ms,
                file: None,
            }
        }

        pub fn device(&self) -> &str {
            &self.device
        }

        pub fn is_open(&self) -> bool {
            self.file.is_some()
        }

        pub fn close(&mut self) {
            self.file = None;
        }

        pub fn write_all_bytes(&mut self, data: &[u8]) -> Result<(), String> {
            self.open()?;
            let file = self.file.as_mut().expect("file open after open()");
            file.write_all(data)
                .map_err(|e| format!("serial write failed on {}: {e}", self.device))
        }

        pub fn try_clone_writer(&self) -> Result<SerialWriter, String> {
            let file = self
                .file
                .as_ref()
                .ok_or_else(|| format!("serial port not open: {}", self.device))?;
            let cloned = file
                .try_clone()
                .map_err(|e| format!("serial fd clone failed on {}: {e}", self.device))?;
            Ok(SerialWriter {
                file: cloned,
                device: self.device.clone(),
            })
        }

        pub fn open(&mut self) -> Result<(), String> {
            if self.is_open() {
                return Ok(());
            }
            if self.device.is_empty() || self.device == "auto" {
                self.device = find_wtrtk980_device("/dev/wtrtk980", self.baud, self.timeout_ms);
                if self.device.is_empty() {
                    return Err("WTRTK-980 GNSS device not found".to_owned());
                }
            }
            let file = OpenOptions::new()
                .read(true)
                .write(true)
                .custom_flags(O_NOCTTY | O_NONBLOCK)
                .open(&self.device)
                .map_err(|e| format!("failed to open {}: {e}", self.device))?;
            self.configure_port(file.as_raw_fd())?;
            self.file = Some(file);
            Ok(())
        }

        fn configure_port(&self, fd: c_int) -> Result<(), String> {
            let mut tty = Termios {
                c_iflag: 0,
                c_oflag: 0,
                c_cflag: 0,
                c_lflag: 0,
                c_line: 0,
                c_cc: [0; 32],
                c_ispeed: 0,
                c_ospeed: 0,
            };
            // SAFETY: `fd` is an open file descriptor and `tty` is valid writable memory.
            if unsafe { tcgetattr(fd, &mut tty) } != 0 {
                return Err(format!("tcgetattr failed for {}", self.device));
            }
            let speed = baud_to_speed(self.baud)?;
            // SAFETY: `tty` is an initialized Termios struct.
            unsafe {
                cfmakeraw(&mut tty);
                cfsetispeed(&mut tty, speed);
                cfsetospeed(&mut tty, speed);
            }
            tty.c_cflag |= CLOCAL | CREAD;
            tty.c_cflag &= !PARENB;
            tty.c_cflag &= !CSTOPB;
            tty.c_cflag &= !CSIZE;
            tty.c_cflag |= CS8;
            tty.c_cflag &= !CRTSCTS;
            tty.c_cc[VMIN] = 0;
            tty.c_cc[VTIME] = 0;
            // SAFETY: `fd` is open and `tty` is valid.
            if unsafe { tcsetattr(fd, TCSANOW, &tty) } != 0 {
                return Err(format!("tcsetattr failed for {}", self.device));
            }
            // SAFETY: `fd` is open.
            unsafe {
                tcflush(fd, TCIOFLUSH);
            }
            Ok(())
        }

        pub fn read_line(&mut self) -> Result<Option<String>, String> {
            self.open()?;
            let file = self.file.as_mut().expect("file open after open()");
            let fd = file.as_raw_fd();
            let mut buf = Vec::with_capacity(128);
            let start = Instant::now();

            loop {
                let elapsed_ms = start.elapsed().as_millis();
                let remaining = (self.timeout_ms as i128) - (elapsed_ms as i128);
                if remaining <= 0 {
                    return Ok(None);
                }
                let poll_timeout = remaining.min(i32::MAX as i128) as c_int;
                let mut pfd = PollFd {
                    fd,
                    events: POLLIN,
                    revents: 0,
                };
                // SAFETY: `pfd` points to one valid PollFd entry.
                let ret = unsafe { poll(&mut pfd, 1, poll_timeout) };
                if ret < 0 {
                    let err = std::io::Error::last_os_error();
                    if err.kind() == ErrorKind::Interrupted {
                        continue;
                    }
                    self.file = None;
                    return Err(format!("serial poll failed on {}: {err}", self.device));
                }
                if ret == 0 {
                    return Ok(None);
                }
                if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0
                    && (pfd.revents & POLLIN) == 0
                {
                    self.file = None;
                    return Err(format!("serial device disconnected: {}", self.device));
                }

                let mut byte = [0u8; 1];
                match file.read(&mut byte) {
                    Ok(0) => {
                        self.file = None;
                        return Err(format!("serial device EOF: {}", self.device));
                    }
                    Ok(_) => {
                        let c = byte[0];
                        if c == b'\n' {
                            while matches!(buf.last(), Some(b'\r' | b'\n')) {
                                buf.pop();
                            }
                            if buf.is_empty() {
                                return Ok(None);
                            }
                            return Ok(Some(String::from_utf8_lossy(&buf).into_owned()));
                        }
                        buf.push(c);
                    }
                    Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::Interrupted) => {
                        continue;
                    }
                    Err(e) => return Err(format!("serial read failed on {}: {e}", self.device)),
                }
            }
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use std::ffi::{c_char, CStr};
        use std::io::Write;
        use std::os::unix::io::FromRawFd;

        extern "C" {
            fn posix_openpt(flags: c_int) -> c_int;
            fn grantpt(fd: c_int) -> c_int;
            fn unlockpt(fd: c_int) -> c_int;
            fn ptsname(fd: c_int) -> *const c_char;
        }

        fn open_test_pty() -> (File, String) {
            let master_fd = unsafe { posix_openpt(0x2 | O_NOCTTY) };
            assert!(master_fd >= 0, "posix_openpt failed");
            assert_eq!(unsafe { grantpt(master_fd) }, 0, "grantpt failed");
            assert_eq!(unsafe { unlockpt(master_fd) }, 0, "unlockpt failed");
            let name_ptr = unsafe { ptsname(master_fd) };
            assert!(!name_ptr.is_null(), "ptsname failed");
            let slave_path = unsafe { CStr::from_ptr(name_ptr) }
                .to_string_lossy()
                .into_owned();
            let master = unsafe { File::from_raw_fd(master_fd) };
            (master, slave_path)
        }

        // Opens a Linux PTY with raw termios, reads CRLF NMEA lines, and times out cleanly.
        #[test]
        fn pty_read_lines() {
            let (mut master, slave_path) = open_test_pty();
            let mut reader = SerialReader::new(slave_path.clone(), 115200, 200);
            reader.open().unwrap();
            assert!(reader.is_open());
            assert_eq!(reader.device(), slave_path);

            let sentence = "$GNGGA,123519,4807.038,N,01131.000,E,4,12,0.7,545.4,M,46.9,M,,*47";
            writeln!(master, "{sentence}\r").unwrap();
            master.flush().unwrap();

            let line = reader.read_line().unwrap();
            assert_eq!(line.as_deref(), Some(sentence));

            // Empty CRLF line returns None.
            write!(master, "\r\n").unwrap();
            master.flush().unwrap();
            assert_eq!(reader.read_line().unwrap(), None);

            // No data returns None after timeout.
            assert_eq!(reader.read_line().unwrap(), None);

            reader.close();
            assert!(!reader.is_open());
        }

        // Proves WTRTK-980 probe matches a PTY emitting NMEA banners.
        #[test]
        fn pty_find_device() {
            use std::sync::atomic::{AtomicBool, Ordering};
            use std::sync::Arc;
            use std::thread;
            use std::time::Duration;

            let (mut master, slave_path) = open_test_pty();
            let stop = Arc::new(AtomicBool::new(false));
            let stop_w = Arc::clone(&stop);
            let writer = thread::spawn(move || {
                while !stop_w.load(Ordering::Relaxed) {
                    let _ = write!(
                        master,
                        "$GNRMC,123520,A,4807.038,N,01131.000,E,0.0,0.0,081126,,,\r\n"
                    );
                    let _ = master.flush();
                    thread::sleep(Duration::from_millis(20));
                }
            });

            let found = find_wtrtk980_device(&slave_path, 115200, 500);
            stop.store(true, Ordering::Relaxed);
            writer.join().unwrap();
            assert_eq!(found, slave_path);
        }

        // Rejects unsupported baud rates before keeping the device open.
        #[test]
        fn reject_invalid_baud() {
            let (_master, slave_path) = open_test_pty();
            let mut reader = SerialReader::new(slave_path, 12345, 50);
            let err = reader.open().unwrap_err();
            assert!(err.contains("unsupported GNSS baud rate"));
        }
    }
}

#[cfg(not(target_os = "linux"))]
mod stub {
    pub fn list_serial_devices() -> Vec<String> {
        Vec::new()
    }

    pub fn find_wtrtk980_device(_preferred: &str, _baud: i32, _timeout_ms: i32) -> String {
        String::new()
    }

    pub struct SerialWriter;

    impl SerialWriter {
        pub fn write_all_bytes(&mut self, _data: &[u8]) -> Result<(), String> {
            Err("GNSS serial writer is only supported on Linux POSIX targets".to_owned())
        }
    }

    pub struct SerialReader {
        device: String,
    }

    impl SerialReader {
        pub fn new(device: String, _baud: i32, _timeout_ms: i32) -> Self {
            Self { device }
        }

        pub fn device(&self) -> &str {
            &self.device
        }

        pub fn is_open(&self) -> bool {
            false
        }

        pub fn close(&mut self) {}

        pub fn open(&mut self) -> Result<(), String> {
            Err("WTRTK-980 serial reader is only supported on Linux POSIX targets".to_owned())
        }

        pub fn write_all_bytes(&mut self, _data: &[u8]) -> Result<(), String> {
            Err("WTRTK-980 serial writer is only supported on Linux POSIX targets".to_owned())
        }

        pub fn try_clone_writer(&self) -> Result<SerialWriter, String> {
            Err("WTRTK-980 serial writer is only supported on Linux POSIX targets".to_owned())
        }

        pub fn read_line(&mut self) -> Result<Option<String>, String> {
            Err("WTRTK-980 serial reader is only supported on Linux POSIX targets".to_owned())
        }
    }
}

/// Recommended Unicore UM982 startup commands enabling fixed-baseline dual-antenna heading + GST.
pub const UM982_INIT_COMMANDS: &[&str] = &[
    "CONFIG HEADING FIXLENGTH\r\n",
    "GPGGA COM1 0.1\r\n",
    "GPGST COM1 0.1\r\n",
    "UNIHEADINGA COM1 0.1\r\n",
];

#[cfg(target_os = "linux")]
pub use linux::{find_wtrtk980_device, list_serial_devices, SerialReader, SerialWriter};

#[cfg(not(target_os = "linux"))]
pub use stub::{find_wtrtk980_device, list_serial_devices, SerialReader, SerialWriter};
