//! Isolated OS primitives for `local_endpoint_server` (Unix and Windows).

#[cfg(unix)]
use std::fs::File;
use std::fs::OpenOptions;
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::Path;
use std::time::Instant;

pub const MAX_PROTECTED_SECRET_BYTES: usize = 4096;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FileIdentity {
    pub first: u64,
    pub second: u64,
    pub valid: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OsEndpointError {
    Timeout(String),
    Other(String),
}

#[cfg(unix)]
mod imp {
    use super::*;
    use std::os::unix::fs::{MetadataExt, OpenOptionsExt};
    use std::os::unix::io::AsRawFd;

    pub fn secure_random(size: usize) -> Result<Vec<u8>, OsEndpointError> {
        let mut file = File::open("/dev/urandom")
            .map_err(|_| OsEndpointError::Other("secure random generation failed".to_owned()))?;
        let mut out = vec![0u8; size];
        file.read_exact(&mut out)
            .map_err(|_| OsEndpointError::Other("secure random generation failed".to_owned()))?;
        Ok(out)
    }

    pub fn protect_secret(secret: &[u8]) -> Result<Vec<u8>, OsEndpointError> {
        Ok(secret.to_vec())
    }

    pub fn unprotect_secret(stored: &[u8]) -> Result<Vec<u8>, OsEndpointError> {
        Ok(stored.to_vec())
    }

    pub fn write_exclusive_file(
        path: &Path,
        bytes: &[u8],
        private_file: bool,
    ) -> Result<(), OsEndpointError> {
        let mode: u32 = if private_file { 0o600 } else { 0o644 };
        let mut file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .mode(mode)
            .custom_flags(libc::O_NOFOLLOW)
            .open(path)
            .map_err(|_| {
                OsEndpointError::Other("temporary endpoint file cannot be created".to_owned())
            })?;
        let rc = unsafe { libc::fchmod(file.as_raw_fd(), mode as libc::mode_t) };
        if rc != 0 {
            return Err(OsEndpointError::Other(
                "temporary endpoint file mode cannot be set".to_owned(),
            ));
        }
        file.write_all(bytes).map_err(|_| {
            OsEndpointError::Other("temporary endpoint file cannot be written".to_owned())
        })?;
        file.sync_all().map_err(|_| {
            OsEndpointError::Other("temporary endpoint file cannot be flushed".to_owned())
        })?;
        Ok(())
    }

    pub fn read_trusted_file(
        path: &Path,
        maximum: usize,
    ) -> Result<(FileIdentity, Vec<u8>), OsEndpointError> {
        let mut file = OpenOptions::new()
            .read(true)
            .custom_flags(libc::O_NOFOLLOW)
            .open(path)
            .map_err(|_| {
                OsEndpointError::Other("published endpoint file cannot be opened".to_owned())
            })?;
        let meta = file.metadata().map_err(|_| {
            OsEndpointError::Other("published endpoint file identity is invalid".to_owned())
        })?;
        if !meta.is_file() {
            return Err(OsEndpointError::Other(
                "published endpoint file identity is invalid".to_owned(),
            ));
        }
        if meta.len() > maximum as u64 {
            return Err(OsEndpointError::Other(
                "published endpoint file size is invalid".to_owned(),
            ));
        }
        let identity = FileIdentity {
            first: meta.dev(),
            second: meta.ino(),
            valid: true,
        };
        let mut bytes = Vec::with_capacity(meta.len() as usize);
        let mut limited = (&mut file).take((maximum as u64) + 1);
        limited.read_to_end(&mut bytes).map_err(|_| {
            OsEndpointError::Other("published endpoint file cannot be read".to_owned())
        })?;
        if bytes.len() > maximum {
            return Err(OsEndpointError::Other(
                "published endpoint file size is invalid".to_owned(),
            ));
        }
        Ok((identity, bytes))
    }

    fn wait_fd(fd: libc::c_int, writable: bool, deadline: Instant) -> Result<(), OsEndpointError> {
        loop {
            let now = Instant::now();
            if now >= deadline {
                return Err(OsEndpointError::Timeout(
                    "local endpoint operation timed out".to_owned(),
                ));
            }
            let remaining = deadline.saturating_duration_since(now);
            let timeout_ms = remaining
                .as_millis()
                .max(1)
                .min(libc::c_int::MAX as u128) as libc::c_int;
            let mut pfd = libc::pollfd {
                fd,
                events: if writable { libc::POLLOUT } else { libc::POLLIN },
                revents: 0,
            };
            let rc = unsafe { libc::poll(&mut pfd, 1, timeout_ms) };
            if rc > 0 {
                return Ok(());
            }
            if rc == 0 {
                if Instant::now() >= deadline {
                    return Err(OsEndpointError::Timeout(
                        "local endpoint operation timed out".to_owned(),
                    ));
                }
                continue;
            }
            let err = std::io::Error::last_os_error();
            if err.kind() == std::io::ErrorKind::Interrupted {
                continue;
            }
            return Err(OsEndpointError::Other(
                "waiting for local endpoint socket failed".to_owned(),
            ));
        }
    }

    pub fn wait_listener_readable(
        listener: &TcpListener,
        deadline: Instant,
    ) -> Result<(), OsEndpointError> {
        wait_fd(listener.as_raw_fd(), false, deadline)
    }

    pub fn wait_stream_ready(
        stream: &TcpStream,
        writable: bool,
        deadline: Instant,
    ) -> Result<(), OsEndpointError> {
        wait_fd(stream.as_raw_fd(), writable, deadline)
    }

    pub fn send_nonblocking(stream: &TcpStream, data: &[u8]) -> std::io::Result<usize> {
        let rc = unsafe {
            libc::send(
                stream.as_raw_fd(),
                data.as_ptr().cast::<libc::c_void>(),
                data.len(),
                libc::MSG_NOSIGNAL,
            )
        };
        if rc < 0 {
            Err(std::io::Error::last_os_error())
        } else {
            Ok(rc as usize)
        }
    }
}

#[cfg(windows)]
mod imp {
    use super::*;
    use std::os::windows::fs::OpenOptionsExt;
    use std::os::windows::io::{AsRawHandle, AsRawSocket};
    use std::ptr::null_mut;

    const BCRYPT_USE_SYSTEM_PREFERRED_RNG: u32 = 0x0000_0002;
    const CRYPTPROTECT_UI_FORBIDDEN: u32 = 0x0000_0001;
    const FILE_ATTRIBUTE_DIRECTORY: u32 = 0x0000_0010;
    const FILE_ATTRIBUTE_TEMPORARY: u32 = 0x0000_0100;
    const FILE_ATTRIBUTE_REPARSE_POINT: u32 = 0x0000_0400;
    const FILE_FLAG_OPEN_REPARSE_POINT: u32 = 0x0020_0000;
    const FILE_SHARE_READ: u32 = 0x0000_0001;
    const FILE_SHARE_WRITE: u32 = 0x0000_0002;
    const FILE_SHARE_DELETE: u32 = 0x0000_0004;

    #[repr(C)]
    struct DataBlob {
        cb_data: u32,
        pb_data: *mut u8,
    }

    #[repr(C)]
    struct FileTime {
        dw_low_date_time: u32,
        dw_high_date_time: u32,
    }

    #[repr(C)]
    struct ByHandleFileInformation {
        dw_file_attributes: u32,
        ft_creation_time: FileTime,
        ft_last_access_time: FileTime,
        ft_last_write_time: FileTime,
        dw_volume_serial_number: u32,
        n_file_size_high: u32,
        n_file_size_low: u32,
        n_number_of_links: u32,
        n_file_index_high: u32,
        n_file_index_low: u32,
    }

    #[repr(C)]
    struct FdSet {
        fd_count: u32,
        fd_array: [usize; 64],
    }

    #[repr(C)]
    struct TimeVal {
        tv_sec: i32,
        tv_usec: i32,
    }

    #[link(name = "bcrypt")]
    extern "system" {
        fn BCryptGenRandom(
            h_algorithm: *mut std::ffi::c_void,
            pb_buffer: *mut u8,
            cb_buffer: u32,
            dw_flags: u32,
        ) -> i32;
    }

    #[link(name = "crypt32")]
    extern "system" {
        fn CryptProtectData(
            p_data_in: *mut DataBlob,
            sz_data_descr: *const u16,
            p_optional_entropy: *mut DataBlob,
            pv_reserved: *mut std::ffi::c_void,
            p_prompt_struct: *mut std::ffi::c_void,
            dw_flags: u32,
            p_data_out: *mut DataBlob,
        ) -> i32;

        fn CryptUnprotectData(
            p_data_in: *mut DataBlob,
            ppsz_data_descr: *mut *mut u16,
            p_optional_entropy: *mut DataBlob,
            pv_reserved: *mut std::ffi::c_void,
            p_prompt_struct: *mut std::ffi::c_void,
            dw_flags: u32,
            p_data_out: *mut DataBlob,
        ) -> i32;
    }

    #[link(name = "kernel32")]
    extern "system" {
        fn LocalFree(h_mem: *mut std::ffi::c_void) -> *mut std::ffi::c_void;
        fn GetFileInformationByHandle(
            h_file: *mut std::ffi::c_void,
            lp_file_information: *mut ByHandleFileInformation,
        ) -> i32;
    }

    #[link(name = "ws2_32")]
    extern "system" {
        fn select(
            nfds: i32,
            readfds: *mut FdSet,
            writefds: *mut FdSet,
            exceptfds: *mut FdSet,
            timeout: *const TimeVal,
        ) -> i32;
        fn WSAGetLastError() -> i32;
    }

    const WSAEINTR: i32 = 10004;

    pub fn secure_random(size: usize) -> Result<Vec<u8>, OsEndpointError> {
        if size > u32::MAX as usize {
            return Err(OsEndpointError::Other(
                "secure random generation failed".to_owned(),
            ));
        }
        let mut out = vec![0u8; size];
        let status = unsafe {
            BCryptGenRandom(
                null_mut(),
                out.as_mut_ptr(),
                size as u32,
                BCRYPT_USE_SYSTEM_PREFERRED_RNG,
            )
        };
        if status != 0 {
            return Err(OsEndpointError::Other(
                "secure random generation failed".to_owned(),
            ));
        }
        Ok(out)
    }

    pub fn protect_secret(secret: &[u8]) -> Result<Vec<u8>, OsEndpointError> {
        if secret.len() > u32::MAX as usize {
            return Err(OsEndpointError::Other(
                "local endpoint secret is too large".to_owned(),
            ));
        }
        let mut input_buf = secret.to_vec();
        let mut input = DataBlob {
            cb_data: input_buf.len() as u32,
            pb_data: input_buf.as_mut_ptr(),
        };
        let mut output = DataBlob {
            cb_data: 0,
            pb_data: null_mut(),
        };
        let desc: Vec<u16> = "LingTu local runtime secret\0".encode_utf16().collect();
        let ok = unsafe {
            CryptProtectData(
                &mut input,
                desc.as_ptr(),
                null_mut(),
                null_mut(),
                null_mut(),
                CRYPTPROTECT_UI_FORBIDDEN,
                &mut output,
            )
        };
        if ok == 0 {
            return Err(OsEndpointError::Other(
                "local endpoint secret protection failed".to_owned(),
            ));
        }
        let result = if output.cb_data == 0
            || output.cb_data as usize > MAX_PROTECTED_SECRET_BYTES
            || output.pb_data.is_null()
        {
            Err(OsEndpointError::Other(
                "protected local endpoint secret size is invalid".to_owned(),
            ))
        } else {
            let slice =
                unsafe { std::slice::from_raw_parts(output.pb_data, output.cb_data as usize) };
            Ok(slice.to_vec())
        };
        if !output.pb_data.is_null() {
            unsafe {
                let _ = LocalFree(output.pb_data.cast());
            }
        }
        result
    }

    pub fn unprotect_secret(stored: &[u8]) -> Result<Vec<u8>, OsEndpointError> {
        if stored.len() > u32::MAX as usize {
            return Err(OsEndpointError::Other(
                "protected secret is too large".to_owned(),
            ));
        }
        let mut input_buf = stored.to_vec();
        let mut input = DataBlob {
            cb_data: input_buf.len() as u32,
            pb_data: input_buf.as_mut_ptr(),
        };
        let mut output = DataBlob {
            cb_data: 0,
            pb_data: null_mut(),
        };
        let ok = unsafe {
            CryptUnprotectData(
                &mut input,
                null_mut(),
                null_mut(),
                null_mut(),
                null_mut(),
                CRYPTPROTECT_UI_FORBIDDEN,
                &mut output,
            )
        };
        if ok == 0 {
            return Err(OsEndpointError::Other(
                "local endpoint secret unprotection failed".to_owned(),
            ));
        }
        let result = if output.pb_data.is_null() {
            Err(OsEndpointError::Other(
                "unprotected secret pointer is null".to_owned(),
            ))
        } else {
            let slice =
                unsafe { std::slice::from_raw_parts(output.pb_data, output.cb_data as usize) };
            Ok(slice.to_vec())
        };
        if !output.pb_data.is_null() {
            unsafe {
                let _ = LocalFree(output.pb_data.cast());
            }
        }
        result
    }

    pub fn write_exclusive_file(
        path: &Path,
        bytes: &[u8],
        _private_file: bool,
    ) -> Result<(), OsEndpointError> {
        let mut file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .share_mode(0)
            .attributes(FILE_ATTRIBUTE_TEMPORARY)
            .open(path)
            .map_err(|_| {
                OsEndpointError::Other("temporary endpoint file cannot be created".to_owned())
            })?;
        file.write_all(bytes).map_err(|_| {
            OsEndpointError::Other("temporary endpoint file cannot be written".to_owned())
        })?;
        file.sync_all().map_err(|_| {
            OsEndpointError::Other("temporary endpoint file cannot be flushed".to_owned())
        })?;
        Ok(())
    }

    pub fn read_trusted_file(
        path: &Path,
        maximum: usize,
    ) -> Result<(FileIdentity, Vec<u8>), OsEndpointError> {
        let mut file = OpenOptions::new()
            .read(true)
            .share_mode(FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE)
            .custom_flags(FILE_FLAG_OPEN_REPARSE_POINT)
            .open(path)
            .map_err(|_| {
                OsEndpointError::Other("published endpoint file cannot be opened".to_owned())
            })?;
        let mut info = ByHandleFileInformation {
            dw_file_attributes: 0,
            ft_creation_time: FileTime {
                dw_low_date_time: 0,
                dw_high_date_time: 0,
            },
            ft_last_access_time: FileTime {
                dw_low_date_time: 0,
                dw_high_date_time: 0,
            },
            ft_last_write_time: FileTime {
                dw_low_date_time: 0,
                dw_high_date_time: 0,
            },
            dw_volume_serial_number: 0,
            n_file_size_high: 0,
            n_file_size_low: 0,
            n_number_of_links: 0,
            n_file_index_high: 0,
            n_file_index_low: 0,
        };
        let ok = unsafe { GetFileInformationByHandle(file.as_raw_handle(), &mut info) };
        if ok == 0
            || (info.dw_file_attributes & (FILE_ATTRIBUTE_DIRECTORY | FILE_ATTRIBUTE_REPARSE_POINT))
                != 0
        {
            return Err(OsEndpointError::Other(
                "published endpoint file identity is invalid".to_owned(),
            ));
        }
        let file_size = ((info.n_file_size_high as u64) << 32) | (info.n_file_size_low as u64);
        if file_size > maximum as u64 {
            return Err(OsEndpointError::Other(
                "published endpoint file size is invalid".to_owned(),
            ));
        }
        let identity = FileIdentity {
            first: info.dw_volume_serial_number as u64,
            second: ((info.n_file_index_high as u64) << 32) | (info.n_file_index_low as u64),
            valid: true,
        };
        let mut bytes = Vec::with_capacity(file_size as usize);
        let mut limited = (&mut file).take((maximum as u64) + 1);
        limited.read_to_end(&mut bytes).map_err(|_| {
            OsEndpointError::Other("published endpoint file cannot be read".to_owned())
        })?;
        if bytes.len() > maximum {
            return Err(OsEndpointError::Other(
                "published endpoint file size is invalid".to_owned(),
            ));
        }
        Ok((identity, bytes))
    }

    fn wait_socket(sock: usize, writable: bool, deadline: Instant) -> Result<(), OsEndpointError> {
        loop {
            let now = Instant::now();
            if now >= deadline {
                return Err(OsEndpointError::Timeout(
                    "local endpoint operation timed out".to_owned(),
                ));
            }
            let remaining = deadline.saturating_duration_since(now);
            let total_us = remaining.as_micros().max(1);
            let tv = TimeVal {
                tv_sec: (total_us / 1_000_000).min(i32::MAX as u128) as i32,
                tv_usec: (total_us % 1_000_000) as i32,
            };
            let mut set = FdSet {
                fd_count: 1,
                fd_array: [0usize; 64],
            };
            set.fd_array[0] = sock;
            let rc = unsafe {
                if writable {
                    select(0, null_mut(), &mut set, null_mut(), &tv)
                } else {
                    select(0, &mut set, null_mut(), null_mut(), &tv)
                }
            };
            if rc > 0 {
                return Ok(());
            }
            if rc == 0 {
                return Err(OsEndpointError::Timeout(
                    "local endpoint operation timed out".to_owned(),
                ));
            }
            if unsafe { WSAGetLastError() } == WSAEINTR {
                continue;
            }
            return Err(OsEndpointError::Other(
                "waiting for local endpoint socket failed".to_owned(),
            ));
        }
    }

    pub fn wait_listener_readable(
        listener: &TcpListener,
        deadline: Instant,
    ) -> Result<(), OsEndpointError> {
        wait_socket(listener.as_raw_socket() as usize, false, deadline)
    }

    pub fn wait_stream_ready(
        stream: &TcpStream,
        writable: bool,
        deadline: Instant,
    ) -> Result<(), OsEndpointError> {
        wait_socket(stream.as_raw_socket() as usize, writable, deadline)
    }

    pub fn send_nonblocking(mut stream: &TcpStream, data: &[u8]) -> std::io::Result<usize> {
        stream.write(data)
    }
}

pub use imp::{
    protect_secret, read_trusted_file, secure_random, send_nonblocking, unprotect_secret,
    wait_listener_readable, wait_stream_ready, write_exclusive_file,
};
