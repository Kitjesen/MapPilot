//! Pure-Rust str0m + Zenoh WebRTC supervisor (`lingtu_camera_webrtc`).
//!
//! Supervises `lingtu_whep` + `lingtu_video_enc` with clean signal propagation,
//! parent-death guard (`PR_SET_PDEATHSIG`), and bounded optional restart backoff.

use std::env;
use std::process::ExitCode;

use lingtu_camera_rt::signals::install_stop_handlers;
use lingtu_camera_rt::supervisor::{parse_supervisor_args, USAGE_TEXT};

#[cfg(unix)]
mod runtime {
    use std::env;
    use std::ffi::CString;
    use std::os::unix::ffi::OsStrExt;
    use std::os::unix::process::{CommandExt, ExitStatusExt};
    use std::path::{Path, PathBuf};
    use std::process::{Child, Command, ExitStatus};
    use std::thread;
    use std::time::{Duration, Instant};

    use lingtu_camera_rt::signals::stop_requested;
    use lingtu_camera_rt::supervisor::{
        build_enc_args, build_whep_args, resolve_executable, RestartPolicy, SupervisorOptions,
    };

    fn self_dir() -> PathBuf {
        env::current_exe()
            .ok()
            .and_then(|p| p.parent().map(Path::to_path_buf))
            .unwrap_or_else(|| env::current_dir().unwrap_or_else(|_| PathBuf::from(".")))
    }

    fn is_executable(path: &Path) -> bool {
        let Ok(c_path) = CString::new(path.as_os_str().as_bytes()) else {
            return false;
        };
        unsafe { libc::access(c_path.as_ptr(), libc::X_OK) == 0 }
    }

    fn spawn_child(executable: &Path, args: &[String]) -> Result<Child, String> {
        let mut cmd = Command::new(executable);
        cmd.args(args);
        unsafe {
            cmd.pre_exec(|| {
                #[cfg(target_os = "linux")]
                {
                    libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM);
                }
                if libc::getppid() == 1 {
                    libc::_exit(1);
                }
                Ok(())
            });
        }
        cmd.spawn()
            .map_err(|e| format!("spawn({}) failed: {e}", executable.display()))
    }

    fn send_signal(child: &Option<Child>, sig: libc::c_int) {
        if let Some(ref c) = child {
            unsafe {
                libc::kill(c.id() as libc::pid_t, sig);
            }
        }
    }

    fn wait_or_kill_children(
        whep: &mut Option<Child>,
        enc: &mut Option<Child>,
        grace_ms: u64,
    ) {
        send_signal(enc, libc::SIGTERM);
        send_signal(whep, libc::SIGTERM);

        let deadline = Instant::now() + Duration::from_millis(grace_ms);
        while (whep.is_some() || enc.is_some()) && Instant::now() < deadline {
            if let Some(ref mut c) = whep {
                if !matches!(c.try_wait(), Ok(None)) {
                    *whep = None;
                }
            }
            if let Some(ref mut c) = enc {
                if !matches!(c.try_wait(), Ok(None)) {
                    *enc = None;
                }
            }
            if whep.is_some() || enc.is_some() {
                thread::sleep(Duration::from_millis(20));
            }
        }

        send_signal(enc, libc::SIGKILL);
        send_signal(whep, libc::SIGKILL);
        if let Some(mut c) = whep.take() {
            let _ = c.wait();
        }
        if let Some(mut c) = enc.take() {
            let _ = c.wait();
        }
    }

    fn exit_reason(status: ExitStatus) -> String {
        if let Some(code) = status.code() {
            return format!("exit code {code}");
        }
        if let Some(sig) = status.signal() {
            return format!("signal {sig}");
        }
        "unknown status".to_owned()
    }

    fn sleep_interruptible(duration: Duration) {
        let deadline = Instant::now() + duration;
        while !stop_requested() && Instant::now() < deadline {
            let rem = deadline.saturating_duration_since(Instant::now());
            thread::sleep(rem.min(Duration::from_millis(50)));
        }
    }

    pub fn run(opt: SupervisorOptions) -> Result<(), String> {
        let exe_dir = self_dir();
        let whep_exe = resolve_executable(&opt.whep_bin, &exe_dir, "lingtu_whep", is_executable);
        let enc_exe = resolve_executable(&opt.enc_bin, &exe_dir, "lingtu_video_enc", is_executable);
        let whep_args = build_whep_args(&opt);
        let enc_args = build_enc_args(&opt);

        let mut policy = RestartPolicy::new(
            opt.max_restarts,
            Duration::from_millis(500),
            Duration::from_secs(10),
            Duration::from_secs(30),
            Instant::now(),
        );

        let mut whep: Option<Child> = None;
        let mut enc: Option<Child> = None;

        loop {
            eprintln!(
                "lingtu_camera_webrtc: launching whep={} enc={} listen={} encoder={}",
                whep_exe.display(),
                enc_exe.display(),
                opt.listen,
                opt.encoder
            );

            whep = match spawn_child(&whep_exe, &whep_args) {
                Ok(c) => Some(c),
                Err(err) => {
                    wait_or_kill_children(&mut whep, &mut enc, 2000);
                    return Err(err);
                }
            };
            enc = match spawn_child(&enc_exe, &enc_args) {
                Ok(c) => Some(c),
                Err(err) => {
                    wait_or_kill_children(&mut whep, &mut enc, 2000);
                    return Err(err);
                }
            };
            policy.mark_started(Instant::now());

            let mut crashed: Option<(&'static str, ExitStatus)> = None;
            while !stop_requested() {
                if let Some(ref mut c) = whep {
                    if let Ok(Some(st)) = c.try_wait() {
                        whep = None;
                        crashed = Some(("lingtu_whep", st));
                        break;
                    }
                }
                if let Some(ref mut c) = enc {
                    if let Ok(Some(st)) = c.try_wait() {
                        enc = None;
                        crashed = Some(("lingtu_video_enc", st));
                        break;
                    }
                }
                thread::sleep(Duration::from_millis(50));
            }

            if stop_requested() {
                wait_or_kill_children(&mut whep, &mut enc, 3000);
                return Ok(());
            }

            if let Some((who, st)) = crashed {
                eprintln!(
                    "lingtu_camera_webrtc: {who} exited unexpectedly ({})",
                    exit_reason(st)
                );
                wait_or_kill_children(&mut whep, &mut enc, 2000);
                match policy.on_failure(Instant::now()) {
                    Some(delay) => {
                        eprintln!(
                            "lingtu_camera_webrtc: restarting children in {}ms (attempt {}/{})",
                            delay.as_millis(),
                            policy.failures(),
                            policy.max_restarts
                        );
                        sleep_interruptible(delay);
                        if stop_requested() {
                            return Ok(());
                        }
                    }
                    None => {
                        return Err(format!("{who} exited unexpectedly ({})", exit_reason(st)));
                    }
                }
            }
        }
    }
}

#[cfg(not(unix))]
mod runtime {
    use lingtu_camera_rt::supervisor::SupervisorOptions;

    pub fn run(_opt: SupervisorOptions) -> Result<(), String> {
        Err("lingtu_camera_webrtc supervisor requires Linux/Unix".to_owned())
    }
}

fn main() -> ExitCode {
    install_stop_handlers();
    let args: Vec<String> = env::args().skip(1).collect();
    let opt = match parse_supervisor_args(&args, |name| env::var(name).ok()) {
        Ok(Some(opt)) => opt,
        Ok(None) => {
            print!("{USAGE_TEXT}");
            return ExitCode::SUCCESS;
        }
        Err(err) => {
            eprintln!("lingtu_camera_webrtc error: {err}");
            return ExitCode::from(1);
        }
    };
    if let Err(err) = runtime::run(opt) {
        eprintln!("lingtu_camera_webrtc error: {err}");
        return ExitCode::from(1);
    }
    ExitCode::SUCCESS
}
