#[cfg(windows)]
mod imp {
    use super::super::{KeyBits, KeySource, SHUTDOWN_DONE, STOP_REQUESTED};
    use std::ffi::c_void;
    use std::sync::atomic::Ordering;
    use std::thread;
    use std::time::{Duration, Instant};

    type Hwnd = *mut c_void;
    type Handle = *mut c_void;
    type Bool = i32;
    type Dword = u32;
    type CtrlHandler = extern "system" fn(Dword) -> Bool;

    const STD_INPUT_HANDLE: i32 = -10;
    const ENABLE_QUICK_EDIT_MODE: Dword = 0x0040;
    const ENABLE_EXTENDED_FLAGS: Dword = 0x0080;
    const CTRL_CLOSE_EVENT: Dword = 2;
    const CTRL_LOGOFF_EVENT: Dword = 5;
    const CTRL_SHUTDOWN_EVENT: Dword = 6;
    const VK_SHIFT: i32 = 0x10;

    #[link(name = "kernel32")]
    extern "system" {
        fn GetConsoleWindow() -> Hwnd;
        fn GetStdHandle(std_handle: i32) -> Handle;
        fn GetConsoleMode(handle: Handle, mode: *mut Dword) -> Bool;
        fn SetConsoleMode(handle: Handle, mode: Dword) -> Bool;
        fn SetConsoleTitleW(title: *const u16) -> Bool;
        fn SetConsoleCtrlHandler(handler: Option<CtrlHandler>, add: Bool) -> Bool;
    }

    #[link(name = "user32")]
    extern "system" {
        fn IsWindowVisible(hwnd: Hwnd) -> Bool;
        fn GetForegroundWindow() -> Hwnd;
        fn GetAsyncKeyState(vkey: i32) -> i16;
    }

    #[link(name = "winmm")]
    extern "system" {
        fn timeBeginPeriod(period_ms: u32) -> u32;
        fn timeEndPeriod(period_ms: u32) -> u32;
    }

    extern "system" fn ctrl_handler(ctrl_type: Dword) -> Bool {
        STOP_REQUESTED.store(true, Ordering::SeqCst);
        // On CTRL_CLOSE_EVENT, Windows kills the process immediately once this
        // handler returns; wait briefly so main() can complete HOLD+RELEASE.
        if matches!(
            ctrl_type,
            CTRL_CLOSE_EVENT | CTRL_LOGOFF_EVENT | CTRL_SHUTDOWN_EVENT
        ) {
            let deadline = Instant::now() + Duration::from_millis(1500);
            while !SHUTDOWN_DONE.load(Ordering::Acquire) && Instant::now() < deadline {
                thread::sleep(Duration::from_millis(10));
            }
        }
        1
    }

    pub struct HighResTimerGuard {
        active: bool,
    }

    impl HighResTimerGuard {
        pub fn enable_1ms() -> Self {
            let ok = unsafe { timeBeginPeriod(1) == 0 };
            Self { active: ok }
        }
    }

    impl Drop for HighResTimerGuard {
        fn drop(&mut self) {
            if self.active {
                unsafe {
                    let _ = timeEndPeriod(1);
                }
            }
        }
    }

    pub struct ConsoleKeys {
        hwnd: Hwnd,
        input_handle: Handle,
        original_mode: Option<Dword>,
    }

    impl ConsoleKeys {
        pub fn open() -> Result<Self, String> {
            let hwnd = unsafe { GetConsoleWindow() };
            if hwnd.is_null() || unsafe { IsWindowVisible(hwnd) == 0 } {
                return Err(
                    "A dedicated classic conhost window is required; Windows Terminal's hidden \
                     pseudoconsole is not accepted. Launch via scripts/operator-wasd.ps1 or conhost.exe."
                        .to_owned(),
                );
            }
            let input_handle = unsafe { GetStdHandle(STD_INPUT_HANDLE) };
            let mut mode: Dword = 0;
            if unsafe { GetConsoleMode(input_handle, &mut mode) == 0 } {
                return Err("GetConsoleMode failed on console input handle".to_owned());
            }
            let updated = (mode | ENABLE_EXTENDED_FLAGS) & !ENABLE_QUICK_EDIT_MODE;
            if unsafe { SetConsoleMode(input_handle, updated) == 0 } {
                return Err("SetConsoleMode failed while disabling QuickEdit".to_owned());
            }
            let title: Vec<u16> = "LingTu - Native Zenoh WASD Teleop\0"
                .encode_utf16()
                .collect();
            unsafe {
                let _ = SetConsoleTitleW(title.as_ptr());
                let _ = SetConsoleCtrlHandler(Some(ctrl_handler), 1);
            }
            Ok(Self {
                hwnd,
                input_handle,
                original_mode: Some(mode),
            })
        }
    }

    impl Drop for ConsoleKeys {
        fn drop(&mut self) {
            if let Some(orig) = self.original_mode.take() {
                unsafe {
                    let _ = SetConsoleMode(self.input_handle, orig | ENABLE_EXTENDED_FLAGS);
                }
            }
        }
    }

    impl KeySource for ConsoleKeys {
        fn snapshot(&mut self) -> (bool, KeyBits) {
            let focused = unsafe { GetForegroundWindow() == self.hwnd };
            if !focused {
                return (false, KeyBits::default());
            }
            let down = |vk: i32| -> bool { (unsafe { GetAsyncKeyState(vk) } as u16 & 0x8000) != 0 };
            let mut bits = 0u16;
            if down(b'W' as i32) {
                bits |= KeyBits::W;
            }
            if down(b'S' as i32) {
                bits |= KeyBits::S;
            }
            if down(b'A' as i32) {
                bits |= KeyBits::A;
            }
            if down(b'D' as i32) {
                bits |= KeyBits::D;
            }
            if down(b'Q' as i32) {
                bits |= KeyBits::Q;
            }
            if down(b'E' as i32) {
                bits |= KeyBits::E;
            }
            if down(0x20) {
                bits |= KeyBits::SPACE;
            }
            if down(0x1B) {
                bits |= KeyBits::ESC;
            }
            if down(VK_SHIFT) {
                bits |= KeyBits::SHIFT;
            }
            if down(b'1' as i32) {
                bits |= KeyBits::GEAR1;
            }
            if down(b'2' as i32) {
                bits |= KeyBits::GEAR2;
            }
            if down(b'3' as i32) {
                bits |= KeyBits::GEAR3;
            }
            (true, KeyBits(bits))
        }
    }
}
#[cfg(not(windows))]
mod imp {
    use super::super::{KeyBits, KeySource};

    pub struct HighResTimerGuard;
    impl HighResTimerGuard {
        pub fn enable_1ms() -> Self {
            Self
        }
    }

    pub struct ConsoleKeys;
    impl ConsoleKeys {
        pub fn open() -> Result<Self, String> {
            Err("lingtu_operator_keyboard requires Windows and a classic conhost window".to_owned())
        }
    }

    impl KeySource for ConsoleKeys {
        fn snapshot(&mut self) -> (bool, KeyBits) {
            (false, KeyBits::default())
        }
    }
}
pub(super) use imp::*;
