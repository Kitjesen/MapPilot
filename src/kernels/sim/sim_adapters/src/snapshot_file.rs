//! Atomic snapshot replacement with bounded retries matching `src/native/snapshot_file.hpp`.

use std::path::Path;
use std::thread;
use std::time::Duration;

const MAX_ATTEMPTS: usize = 20;

#[cfg(windows)]
fn move_file_replace(temporary: &Path, target: &Path) -> Result<(), std::io::Error> {
    use std::os::windows::ffi::OsStrExt;
    const MOVEFILE_REPLACE_EXISTING: u32 = 0x1;
    const MOVEFILE_WRITE_THROUGH: u32 = 0x8;

    #[link(name = "kernel32")]
    extern "system" {
        fn MoveFileExW(lp_existing_file_name: *const u16, lp_new_file_name: *const u16, dw_flags: u32) -> i32;
    }

    let src: Vec<u16> = temporary
        .as_os_str()
        .encode_wide()
        .chain(std::iter::once(0))
        .collect();
    let dst: Vec<u16> = target
        .as_os_str()
        .encode_wide()
        .chain(std::iter::once(0))
        .collect();
    let ok = unsafe {
        MoveFileExW(
            src.as_ptr(),
            dst.as_ptr(),
            MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH,
        )
    };
    if ok != 0 {
        Ok(())
    } else {
        Err(std::io::Error::last_os_error())
    }
}

#[cfg(not(windows))]
fn move_file_replace(temporary: &Path, target: &Path) -> Result<(), std::io::Error> {
    std::fs::rename(temporary, target)
}

pub fn replace_snapshot_file(temporary: &Path, target: &Path) -> Result<(), std::io::Error> {
    let mut last_err = None;
    for attempt in 0..MAX_ATTEMPTS {
        match move_file_replace(temporary, target) {
            Ok(()) => return Ok(()),
            Err(err) => {
                last_err = Some(err);
                if attempt + 1 < MAX_ATTEMPTS {
                    thread::sleep(Duration::from_millis(5));
                }
            }
        }
    }
    Err(last_err.unwrap_or_else(|| std::io::Error::other("snapshot replacement failed")))
}
