//! Pure-Rust recording session supervisor (`lingtu_recorder`), replacing C++
//! `src/native/recording/src/lingtu_recorder_main.cpp` (1,583 lines).
//!
//! Wraps `lingtu_recording_core_rs::{recording_manager, recording_catalog, recording_core}`
//! directly in-process with zero FFI and cross-platform `std::process::Command` child control.

use std::env;
use std::fs::{self, File, OpenOptions};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, ExitCode, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_recording_cli::events::{EventLevel, RecordingEvent};
use lingtu_recording_cli::incident::{export_incident, now_ns, IncidentWindow};
use lingtu_recording_cli::segments::list_segments;
use lingtu_recording_cli::{json_escape, unix_secs_to_utc};
use lingtu_recording_core_rs::camera_recording::{
    validate_depth_codec, DEFAULT_DEPTH_CODEC, DEFAULT_DEPTH_SHM,
};
use lingtu_recording_core_rs::path_util::{generic_string, make_absolute, weakly_canonical, RecError, RecResult};
use lingtu_recording_core_rs::recording_catalog::{
    inspect_recording_catalog, read_recording_manifest, recording_state_is_active,
    recording_state_is_terminal, RecordingCatalogSnapshot,
};
use lingtu_recording_core_rs::recording_core::{
    dds_recording_plan, is_sensor_replay_topic, recording_executable_path, resolve_recording_idl,
    RECORDING_PRESETS,
};
use lingtu_recording_core_rs::recording_manager::{
    recording_state_name, DefaultStorageProbe, RecordingChildSpec, RecordingContext,
    RecordingManager, RecordingProcess, RecordingProcessFactory, RecordingProcessSnapshot,
    RecordingProcessSpec, RecordingSpec, RecordingState, DEFAULT_STORAGE_PROBE_INTERVAL_MS,
};
use lingtu_zenoh_bus::generated::topics;

#[path = "lingtu_camera_player.rs"]
#[allow(dead_code)]
mod camera_player_bin;
#[path = "lingtu_camera_recorder.rs"]
#[allow(dead_code)]
mod camera_recorder_bin;
#[path = "lingtu_dds_observer.rs"]
#[allow(dead_code)]
mod dds_observer_bin;
#[path = "lingtu_dds_player.rs"]
#[allow(dead_code)]
mod dds_player_bin;
#[path = "lingtu_dds_recorder.rs"]
#[allow(dead_code)]
mod dds_recorder_bin;

const DEFAULT_MIN_FREE_BYTES: u64 = 1024 * 1024 * 1024;
const MAX_CATALOG_SESSIONS: usize = 2048;
const MAX_CATALOG_FILES: usize = 16_384;
const MANAGER_STOP_SENTINEL: &str = ".stop_request";

static SIGNAL_STOP: AtomicBool = AtomicBool::new(false);

#[cfg(unix)]
extern "C" fn handle_signal(_sig: libc::c_int) {
    SIGNAL_STOP.store(true, Ordering::SeqCst);
}

#[cfg(unix)]
fn install_signal_handlers() {
    unsafe {
        libc::signal(libc::SIGINT, handle_signal as *const () as usize);
        libc::signal(libc::SIGTERM, handle_signal as *const () as usize);
    }
}

#[cfg(not(unix))]
fn install_signal_handlers() {}

#[cfg(windows)]
fn clear_stdio_inheritance() {
    const STD_INPUT_HANDLE: u32 = (-10i32) as u32;
    const STD_OUTPUT_HANDLE: u32 = (-11i32) as u32;
    const STD_ERROR_HANDLE: u32 = (-12i32) as u32;
    const HANDLE_FLAG_INHERIT: u32 = 0x0000_0001;
    extern "system" {
        fn GetStdHandle(nStdHandle: u32) -> *mut std::ffi::c_void;
        fn SetHandleInformation(hObject: *mut std::ffi::c_void, dwMask: u32, dwFlags: u32) -> i32;
    }
    unsafe {
        for which in [STD_INPUT_HANDLE, STD_OUTPUT_HANDLE, STD_ERROR_HANDLE] {
            let h = GetStdHandle(which);
            if !h.is_null() && h as isize != -1 {
                SetHandleInformation(h, HANDLE_FLAG_INHERIT, 0);
            }
        }
    }
}

#[cfg(not(windows))]
fn clear_stdio_inheritance() {}

fn print_help() {
    println!(
        "\
usage: lingtu_recorder <command> [options]

Pure-Rust recording session supervisor.

commands:
  topics --json                       List recordable Zenoh topics and presets
  record --output-dir DIR [options]   Run foreground recording session
  start --root DIR [options]          Start detached session under root
  status (--root DIR | SESSION_DIR)   Inspect recording status JSON
  list --root DIR [--limit N]         List sessions under root
  manifest --root DIR --session-id ID Read one session manifest
  remove --root DIR --session-id ID   Remove a non-active session
  stop (--root DIR | SESSION_DIR)     Stop an active session gracefully
  mark --root DIR --kind K [--note T] [--before S] [--after S]
                                      Save an incident window from the active blackbox
  blackbox --root DIR                 Retained blackbox window and recent events"
    );
}

fn env_or(name: &str, fallback: &str) -> String {
    env::var(name)
        .ok()
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| fallback.to_owned())
}

fn host_name() -> String {
    env::var("HOSTNAME")
        .or_else(|_| env::var("COMPUTERNAME"))
        .ok()
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "lingtu".to_owned())
}

fn parse_u64(val: &str, opt: &str, max: u64) -> Result<u64, String> {
    let n: u64 = val
        .parse()
        .map_err(|_| format!("{opt} requires an unsigned integer"))?;
    if n > max {
        return Err(format!("{opt} exceeds maximum ({max})"));
    }
    Ok(n)
}

fn parse_nonneg_f64(val: &str, opt: &str, allow_zero: bool) -> Result<f64, String> {
    let v: f64 = val
        .parse()
        .map_err(|_| format!("{opt} requires a finite number"))?;
    if !v.is_finite() || v < 0.0 || (!allow_zero && v == 0.0) {
        return Err(format!("{opt} is out of range"));
    }
    Ok(v)
}

fn parse_gib(val: &str, opt: &str) -> Result<u64, String> {
    let gib = parse_nonneg_f64(val, opt, true)?;
    let bytes = (gib * 1024.0 * 1024.0 * 1024.0).round();
    if !bytes.is_finite() || bytes < 0.0 || bytes >= (u64::MAX as f64) {
        return Err(format!("{opt} is too large"));
    }
    Ok(bytes as u64)
}

fn safe_session_prefix(s: &str) -> bool {
    !s.is_empty()
        && s.len() <= 40
        && s.bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_'))
}

fn safe_session_id(s: &str) -> bool {
    !s.is_empty()
        && s.len() <= 128
        && s.as_bytes()[0].is_ascii_alphanumeric()
        && s.bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.'))
}

fn sibling_executable(self_exe: &Path, name: &str) -> PathBuf {
    let dir = self_exe.parent().unwrap_or_else(|| Path::new("."));
    #[cfg(windows)]
    {
        dir.join(format!("{name}.exe"))
    }
    #[cfg(not(windows))]
    {
        dir.join(name)
    }
}

fn resolve_default_idl(self_exe: &Path) -> PathBuf {
    let fallback = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../../message/idl/messages.idl");
    resolve_recording_idl(self_exe, &fallback).unwrap_or(fallback)
}

fn generated_session_id(prefix: &str) -> String {
    let dur = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default();
    let secs = dur.as_secs();
    let (year, month, day, hour, min, sec) = unix_secs_to_utc(secs);
    let nanos_low = (dur.as_nanos() as u64) & 0xffff_ffff;
    format!(
        "{prefix}_{year:04}{month:02}{day:02}T{hour:02}{min:02}{sec:02}Z_{}_{nanos_low:x}",
        std::process::id()
    )
}

// ---------------------------------------------------------------------------
// Cross-platform child process runner implementing RecordingProcessFactory
// ---------------------------------------------------------------------------

struct StdRecordingProcess {
    child: Child,
    pid: i64,
    stop_file: PathBuf,
    exited: Option<i32>,
}

impl StdRecordingProcess {
    fn poll_exit(&mut self) -> RecResult<()> {
        if self.exited.is_some() {
            return Ok(());
        }
        match self.child.try_wait() {
            Ok(Some(status)) => {
                self.exited = Some(status.code().unwrap_or(1));
                Ok(())
            }
            Ok(None) => Ok(()),
            Err(e) => Err(RecError::runtime(format!(
                "failed to poll child process {}: {e}",
                self.pid
            ))),
        }
    }
}

impl RecordingProcess for StdRecordingProcess {
    fn snapshot(&mut self) -> RecResult<RecordingProcessSnapshot> {
        self.poll_exit()?;
        Ok(RecordingProcessSnapshot {
            process_id: self.pid,
            running: self.exited.is_none(),
            exit_code: self.exited,
        })
    }

    fn request_stop(&mut self) -> RecResult<()> {
        self.poll_exit()?;
        if self.exited.is_some() {
            return Ok(());
        }
        let _ = fs::write(&self.stop_file, b"stop\n");
        #[cfg(unix)]
        unsafe {
            let _ = libc::kill(self.pid as libc::pid_t, libc::SIGTERM);
        }
        Ok(())
    }

    fn wait(&mut self, timeout: Duration) -> RecResult<i32> {
        let deadline = Instant::now() + timeout;
        loop {
            self.poll_exit()?;
            if let Some(code) = self.exited {
                return Ok(code);
            }
            if Instant::now() >= deadline {
                let _ = self.child.kill();
                let status = self.child.wait().map_err(|e| {
                    RecError::runtime(format!("failed to wait on killed child: {e}"))
                })?;
                let code = status.code().unwrap_or(137);
                self.exited = Some(code);
                return Ok(code);
            }
            thread::sleep(Duration::from_millis(20));
        }
    }
}

struct StdProcessFactory;

impl RecordingProcessFactory for StdProcessFactory {
    fn start(&mut self, spec: &RecordingProcessSpec) -> RecResult<Box<dyn RecordingProcess>> {
        if spec.argv.is_empty() {
            return Err(RecError::invalid_arg("child argv must not be empty"));
        }
        if let Some(parent) = spec.stdout_log.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let stdout = File::create(&spec.stdout_log).map_err(|e| {
            RecError::runtime(format!(
                "failed to open child stdout log {}: {e}",
                spec.stdout_log.display()
            ))
        })?;
        let stderr = File::create(&spec.stderr_log).map_err(|e| {
            RecError::runtime(format!(
                "failed to open child stderr log {}: {e}",
                spec.stderr_log.display()
            ))
        })?;
        let stop_file = spec
            .working_directory
            .join(format!(".stop_{}", spec.name));
        let _ = fs::remove_file(&stop_file);

        let child = Command::new(&spec.argv[0])
            .args(&spec.argv[1..])
            .current_dir(&spec.working_directory)
            .env("LINGTU_RECORDER_STOP_FILE", &stop_file)
            .env(
                "LINGTU_RECORDER_ROTATE_FILE",
                spec.working_directory.join(format!(".rotate_{}", spec.name)),
            )
            .stdin(Stdio::null())
            .stdout(Stdio::from(stdout))
            .stderr(Stdio::from(stderr))
            .spawn()
            .map_err(|e| {
                RecError::runtime(format!(
                    "failed to spawn child {} ({}): {e}",
                    spec.name, spec.argv[0]
                ))
            })?;
        let pid = child.id() as i64;
        Ok(Box::new(StdRecordingProcess {
            child,
            pid,
            stop_file,
            exited: None,
        }))
    }
}

// ---------------------------------------------------------------------------
// Root control lock (OS advisory lock; auto-released on crash/SIGKILL)
// ---------------------------------------------------------------------------

struct RootControlLock {
    _file: File,
}

impl RootControlLock {
    fn acquire(root: &Path) -> Result<Self, (String, String)> {
        fs::create_dir_all(root).map_err(|e| {
            (
                "recording_catalog_unreadable".into(),
                format!("recording root cannot be created: {e}"),
            )
        })?;
        let meta = fs::symlink_metadata(root).map_err(|_| {
            (
                "recording_catalog_unsafe".into(),
                "recording root is not a safe directory".into(),
            )
        })?;
        if meta.file_type().is_symlink() || !meta.is_dir() {
            return Err((
                "recording_catalog_unsafe".into(),
                "recording root is not a safe directory".into(),
            ));
        }
        let lock_path = root.join(".control.lock");
        let mut opts = OpenOptions::new();
        opts.read(true).write(true).create(true);
        #[cfg(unix)]
        {
            use std::os::unix::fs::OpenOptionsExt;
            opts.mode(0o600);
        }
        let file = opts.open(&lock_path).map_err(|e| {
            (
                "recording_catalog_unreadable".into(),
                format!("recording control lock cannot be opened: {e}"),
            )
        })?;
        file.try_lock().map_err(|_| {
            (
                "recording_control_busy".into(),
                "recording control lock cannot be acquired".into(),
            )
        })?;
        Ok(Self { _file: file })
    }
}

// ---------------------------------------------------------------------------
// CLI options & handlers
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, PartialEq, Eq)]
enum Selection {
    Auto,
    On,
    Off,
}

struct RecordCliOptions {
    output_dir: PathBuf,
    session_id: String,
    product: String,
    product_session_id: String,
    robot_id: String,
    task_id: String,
    seconds: f64,
    stop_grace_ms: u64,
    min_free_bytes: u64,
    dds: Selection,
    camera: bool,
    dds_domain: u32,
    dds_topics: Vec<String>,
    dds_preset: String,
    dds_queue_mib: u64,
    dds_chunk_mib: u64,
    dds_idl: Option<PathBuf>,
    dds_recorder: Option<PathBuf>,
    camera_recorder: Option<PathBuf>,
    color_shm: String,
    depth_camera: bool,
    depth_shm: String,
    camera_depth_codec: String,
    camera_segment_seconds: f64,
    camera_fps: f64,
    camera_ffmpeg: String,
    camera_codec: String,
    dds_segment_seconds: f64,
    dds_retain_mib: u64,
    incident_root: Option<PathBuf>,
    incident_before_s: u64,
    incident_after_s: u64,
    dry_run: bool,
}

fn parse_selection(val: &str, opt: &str, allow_auto: bool) -> Result<Selection, String> {
    match val {
        "auto" if allow_auto => Ok(Selection::Auto),
        "on" => Ok(Selection::On),
        "off" => Ok(Selection::Off),
        _ => Err(format!(
            "{opt} requires {}",
            if allow_auto {
                "auto, on, or off"
            } else {
                "on or off"
            }
        )),
    }
}

fn parse_record_options(args: &[String]) -> Result<RecordCliOptions, String> {
    let mut opts = RecordCliOptions {
        output_dir: PathBuf::new(),
        session_id: String::new(),
        product: env_or("LINGTU_PRODUCT", "manual"),
        product_session_id: env_or("LINGTU_PRODUCT_SESSION_ID", ""),
        robot_id: env_or("LINGTU_ROBOT_ID", &host_name()),
        task_id: String::new(),
        seconds: 0.0,
        stop_grace_ms: 5000,
        min_free_bytes: DEFAULT_MIN_FREE_BYTES,
        dds: Selection::Auto,
        camera: false,
        dds_domain: 0,
        dds_topics: Vec::new(),
        dds_preset: "generic-sensors-v1".into(),
        dds_queue_mib: 256,
        dds_chunk_mib: 4,
        dds_idl: None,
        dds_recorder: None,
        camera_recorder: None,
        color_shm: "/lingtu_cam_color_v1".into(),
        depth_camera: true,
        depth_shm: DEFAULT_DEPTH_SHM.into(),
        camera_depth_codec: DEFAULT_DEPTH_CODEC.into(),
        camera_segment_seconds: 300.0,
        camera_fps: 30.0,
        camera_ffmpeg: "ffmpeg".into(),
        camera_codec: "libx264".into(),
        dds_segment_seconds: 0.0,
        dds_retain_mib: 0,
        incident_root: None,
        incident_before_s: 120,
        incident_after_s: 20,
        dry_run: false,
    };

    let mut i = 0usize;
    while i < args.len() {
        let a = args[i].as_str();
        let next = |idx: &mut usize| -> Result<String, String> {
            *idx += 1;
            args.get(*idx)
                .cloned()
                .ok_or_else(|| format!("{a} requires a value"))
        };
        match a {
            "--output-dir" => opts.output_dir = PathBuf::from(next(&mut i)?),
            "--session-id" => opts.session_id = next(&mut i)?,
            "--product" => opts.product = next(&mut i)?,
            "--product-session-id" => opts.product_session_id = next(&mut i)?,
            "--robot-id" => opts.robot_id = next(&mut i)?,
            "--inspection-task-id" => opts.task_id = next(&mut i)?,
            "--seconds" => opts.seconds = parse_nonneg_f64(&next(&mut i)?, a, true)?,
            "--stop-grace-ms" => opts.stop_grace_ms = parse_u64(&next(&mut i)?, a, 300_000)?,
            "--min-free-gib" => opts.min_free_bytes = parse_gib(&next(&mut i)?, a)?,
            "--dds" => opts.dds = parse_selection(&next(&mut i)?, a, true)?,
            "--camera" => opts.camera = parse_selection(&next(&mut i)?, a, false)? == Selection::On,
            "--dds-domain" => opts.dds_domain = parse_u64(&next(&mut i)?, a, 232)? as u32,
            "--dds-topic" => opts.dds_topics.push(next(&mut i)?),
            "--dds-preset" => opts.dds_preset = next(&mut i)?,
            "--dds-queue-mib" => {
                let v = parse_u64(&next(&mut i)?, a, 16_384)?;
                if v == 0 {
                    return Err("--dds-queue-mib must be positive".into());
                }
                opts.dds_queue_mib = v;
            }
            "--dds-chunk-mib" => {
                let v = parse_u64(&next(&mut i)?, a, 16_384)?;
                if v == 0 {
                    return Err("--dds-chunk-mib must be positive".into());
                }
                opts.dds_chunk_mib = v;
            }
            "--dds-idl" => opts.dds_idl = Some(PathBuf::from(next(&mut i)?)),
            "--dds-recorder" => opts.dds_recorder = Some(PathBuf::from(next(&mut i)?)),
            "--camera-recorder" => opts.camera_recorder = Some(PathBuf::from(next(&mut i)?)),
            "--camera-color-shm" => opts.color_shm = next(&mut i)?,
            "--camera-depth-shm" => opts.depth_shm = next(&mut i)?,
            "--camera-depth-codec" => opts.camera_depth_codec = next(&mut i)?,
            "--no-depth-camera" => opts.depth_camera = false,
            "--camera-segment-seconds" => {
                opts.camera_segment_seconds = parse_nonneg_f64(&next(&mut i)?, a, false)?;
            }
            "--camera-fps" => opts.camera_fps = parse_nonneg_f64(&next(&mut i)?, a, false)?,
            "--camera-ffmpeg" => opts.camera_ffmpeg = next(&mut i)?,
            "--camera-codec" => opts.camera_codec = next(&mut i)?,
            "--dds-segment-seconds" => {
                opts.dds_segment_seconds = parse_nonneg_f64(&next(&mut i)?, a, false)?.max(1.0);
            }
            "--dds-retain-gib" => opts.dds_retain_mib = parse_gib(&next(&mut i)?, a)? / (1024 * 1024),
            "--incident-root" => opts.incident_root = Some(PathBuf::from(next(&mut i)?)),
            "--incident-before" => opts.incident_before_s = parse_u64(&next(&mut i)?, a, 3600)?,
            "--incident-after" => opts.incident_after_s = parse_u64(&next(&mut i)?, a, 600)?,
            "--dry-run" => opts.dry_run = true,
            other => return Err(format!("unknown record option: {other}")),
        }
        i += 1;
    }

    if opts.output_dir.as_os_str().is_empty() {
        return Err("--output-dir is required".into());
    }
    opts.output_dir = make_absolute(&opts.output_dir).map_err(|e| e.to_string())?;
    if opts.session_id.is_empty() {
        opts.session_id = opts
            .output_dir
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_owned();
    }
    if opts.session_id.is_empty() {
        return Err("--session-id is required when output has no directory name".into());
    }
    if !opts.task_id.is_empty() {
        if opts.dds_preset != "inspection-evidence-v1" {
            return Err("--inspection-task-id requires --dds-preset inspection-evidence-v1".into());
        }
        if opts.product != "inspection" {
            return Err("--inspection-task-id requires --product inspection".into());
        }
        if opts.product_session_id.is_empty() {
            return Err("--inspection-task-id requires --product-session-id".into());
        }
    }
    if opts.incident_root.is_some() && opts.dds_segment_seconds == 0.0 {
        return Err("--incident-root requires --dds-segment-seconds".into());
    }
    if opts.depth_camera {
        validate_depth_codec(&opts.camera_depth_codec).map_err(|e| e.message().to_owned())?;
    }
    if let Some(root) = &opts.incident_root {
        opts.incident_root = Some(make_absolute(root).map_err(|e| e.to_string())?);
    }
    Ok(opts)
}

fn build_spec(opts: &RecordCliOptions, self_exe: &Path) -> Result<RecordingSpec, String> {
    #[cfg(windows)]
    if opts.camera {
        return Err(
            "native camera recording requires Linux POSIX shared memory; use --camera off on Windows"
                .into(),
        );
    }
    build_spec_plan(opts, self_exe)
}

fn build_spec_plan(opts: &RecordCliOptions, self_exe: &Path) -> Result<RecordingSpec, String> {

    let dds_enabled = matches!(opts.dds, Selection::Auto | Selection::On);
    if !dds_enabled && !opts.camera {
        return Err("at least one of DDS or camera recording must be enabled".into());
    }
    if !opts.task_id.is_empty() && !dds_enabled {
        return Err("--inspection-task-id requires DDS recording".into());
    }

    let mut children = Vec::new();
    if dds_enabled {
        let plan = dds_recording_plan(&opts.dds_preset, &opts.dds_topics)
            .map_err(|e| e.message().to_owned())?;
        let selected_topics = plan.selected_topics;
        let mut required_topics = plan.required_topics;
        if !opts.task_id.is_empty() {
            for t in [
                "/nav/inspection/task/event",
                "/nav/cmd_vel",
                "/driver/control_state",
            ] {
                if !selected_topics.iter().any(|s| s == t) {
                    return Err(format!(
                        "task-bound inspection recording requires selected topic {t}"
                    ));
                }
                if !required_topics.iter().any(|s| s == t) {
                    required_topics.push(t.to_owned());
                }
            }
        }
        let exe = match &opts.dds_recorder {
            Some(p) => make_absolute(p).map_err(|e| e.to_string())?,
            None => sibling_executable(self_exe, "lingtu_dds_recorder"),
        };
        let idl_path = match &opts.dds_idl {
            Some(p) => make_absolute(p).map_err(|e| e.to_string())?,
            None => resolve_default_idl(self_exe),
        };
        let segmented = opts.dds_segment_seconds > 0.0;
        let output = if segmented { "dds/segments" } else { "dds/sensors.mcap" };
        let mut argv = vec![
            exe.to_string_lossy().into_owned(),
            "--output".into(),
            output.into(),
            "--domain".into(),
            opts.dds_domain.to_string(),
            "--queue-mib".into(),
            opts.dds_queue_mib.to_string(),
            "--chunk-mib".into(),
            opts.dds_chunk_mib.to_string(),
            "--idl".into(),
            idl_path.to_string_lossy().into_owned(),
            "--events".into(),
            "events.jsonl".into(),
        ];
        if segmented {
            argv.extend([
                "--segment-seconds".into(),
                opts.dds_segment_seconds.to_string(),
                "--retain-mib".into(),
                opts.dds_retain_mib.to_string(),
            ]);
        }
        for req in &required_topics {
            argv.push("--require-topic".into());
            argv.push(req.clone());
        }
        if !opts.task_id.is_empty() {
            argv.push("--inspection-task-id".into());
            argv.push(opts.task_id.clone());
        }
        argv.extend(selected_topics.iter().cloned());
        children.push(RecordingChildSpec {
            name: "dds".into(),
            argv,
            required: true,
            // Segments are declared when the session stops.
            artifacts: if segmented { Vec::new() } else { vec![PathBuf::from("dds/sensors.mcap")] },
            selected_topics,
            required_topics,
        });
    }

    if opts.camera {
        let exe = match &opts.camera_recorder {
            Some(p) => make_absolute(p).map_err(|e| e.to_string())?,
            None => sibling_executable(self_exe, "lingtu_camera_recorder"),
        };
        children.push(RecordingChildSpec {
            name: "camera_color".into(),
            argv: vec![
                exe.to_string_lossy().into_owned(),
                "--output-dir".into(),
                ".".into(),
                "--color-shm".into(),
                opts.color_shm.clone(),
                "--segment-seconds".into(),
                opts.camera_segment_seconds.to_string(),
                "--fps".into(),
                opts.camera_fps.to_string(),
                "--ffmpeg".into(),
                opts.camera_ffmpeg.clone(),
                "--codec".into(),
                opts.camera_codec.clone(),
            ],
            required: true,
            artifacts: vec![PathBuf::from("camera_color.mcap")],
            selected_topics: Vec::new(),
            required_topics: Vec::new(),
        });
        if opts.depth_camera {
            validate_depth_codec(&opts.camera_depth_codec).map_err(|e| e.message().to_owned())?;
            children.push(RecordingChildSpec {
                name: "camera_depth".into(),
                argv: vec![
                    exe.to_string_lossy().into_owned(),
                    "--output-dir".into(),
                    ".".into(),
                    "--stream".into(),
                    "depth".into(),
                    "--depth-shm".into(),
                    opts.depth_shm.clone(),
                    "--segment-seconds".into(),
                    opts.camera_segment_seconds.to_string(),
                    "--fps".into(),
                    opts.camera_fps.to_string(),
                    "--ffmpeg".into(),
                    opts.camera_ffmpeg.clone(),
                    "--codec".into(),
                    opts.camera_depth_codec.clone(),
                ],
                // Depth SHM may be absent on RGB-only setups; do not abort color/DDS recording.
                required: false,
                artifacts: vec![PathBuf::from("camera_depth.mcap")],
                selected_topics: Vec::new(),
                required_topics: Vec::new(),
            });
        }
    }

    Ok(RecordingSpec {
        session_directory: opts.output_dir.clone(),
        session_id: opts.session_id.clone(),
        context: RecordingContext {
            product: opts.product.clone(),
            product_session_id: opts.product_session_id.clone(),
            robot_id: opts.robot_id.clone(),
            task_id: opts.task_id.clone(),
        },
        minimum_free_bytes: opts.min_free_bytes,
        children,
    })
}

fn cmd_topics(args: &[String]) -> Result<ExitCode, String> {
    if args.len() != 1 || args[0] != "--json" {
        return Err("topics requires --json".into());
    }
    let defaults = dds_recording_plan("generic-sensors-v1", &[])
        .map_err(|e| e.message().to_owned())?;
    let mut out = String::with_capacity(4096);
    out.push_str(r#"{"control_version":1,"version":1,"ok":true,"topics":["#);
    for (idx, c) in topics::ALL_TOPICS.iter().enumerate() {
        if idx > 0 {
            out.push(',');
        }
        let group = if c.topic.starts_with("/driver/") || c.topic.starts_with("/robot/") {
            "robot"
        } else if c.topic.starts_with("/slam/")
            || c.topic.starts_with("/gnss/")
            || c.topic == "/tf"
            || c.topic == "/tf_static"
        {
            "localization"
        } else if c.topic.starts_with("/nav/inspection/") {
            "inspection"
        } else if c.topic.starts_with("/nav/") {
            "navigation"
        } else {
            "sensors"
        };
        let replayable = is_sensor_replay_topic(c.wire_key);
        let default_sel = defaults.selected_topics.iter().any(|t| t == c.topic);
        out.push_str(&format!(
            "{{\"topic\":{},\"type_name\":{},\"group\":{},\"label\":{},\"replayable\":{},\"default_selected\":{}}}",
            json_escape(c.topic),
            json_escape(c.idl_type),
            json_escape(group),
            json_escape(c.topic),
            if replayable { "true" } else { "false" },
            if default_sel { "true" } else { "false" },
        ));
    }
    out.push_str(r#"],"presets":["#);
    for (idx, preset) in RECORDING_PRESETS.iter().enumerate() {
        if idx > 0 {
            out.push(',');
        }
        let plan = dds_recording_plan(preset, &[]).map_err(|e| e.message().to_owned())?;
        let sel: Vec<String> = plan.selected_topics.iter().map(|t| json_escape(t)).collect();
        let req: Vec<String> = plan.required_topics.iter().map(|t| json_escape(t)).collect();
        out.push_str(&format!(
            "{{\"name\":{},\"selected_topics\":[{}],\"required_topics\":[{}]}}",
            json_escape(preset),
            sel.join(","),
            req.join(","),
        ));
    }
    out.push_str("]}");
    println!("{out}");
    Ok(ExitCode::SUCCESS)
}

fn cmd_record(args: &[String], self_exe: &Path) -> Result<ExitCode, String> {
    let opts = parse_record_options(args)?;
    let spec = build_spec(&opts, self_exe)?;
    if opts.dry_run {
        println!("session_id={}", spec.session_id);
        println!("output={}", spec.session_directory.display());
        println!("product={}", spec.context.product);
        println!("minimum_free_bytes={}", spec.minimum_free_bytes);
        for child in &spec.children {
            print!("child={}", child.name);
            for arg in &child.argv {
                print!(" {}", json_escape(arg));
            }
            println!();
        }
        return Ok(ExitCode::SUCCESS);
    }

    install_signal_handlers();
    let stop_sentinel = spec.session_directory.join(MANAGER_STOP_SENTINEL);
    let _ = fs::remove_file(&stop_sentinel);

    let mut manager = RecordingManager::new(
        StdProcessFactory,
        DefaultStorageProbe,
        DEFAULT_STORAGE_PROBE_INTERVAL_MS as i64,
    )
    .map_err(|e| e.message().to_owned())?;
    let started = manager.start(&spec).map_err(|e| e.message().to_owned())?;
    println!(
        "session={} state={} manifest={}",
        started.session_id,
        recording_state_name(started.state),
        started.session_directory.join("session.json").display()
    );

    let deadline = if opts.seconds > 0.0 {
        Some(Instant::now() + Duration::from_secs_f64(opts.seconds))
    } else {
        None
    };
    let mut incidents = opts.incident_root.as_ref().map(|root| IncidentWatch {
        root: root.clone(),
        session_dir: spec.session_directory.clone(),
        session_id: spec.session_id.clone(),
        context: spec.context.clone(),
        before_ns: opts.incident_before_s * 1_000_000_000,
        after_ns: opts.incident_after_s * 1_000_000_000,
        offset: 0,
        events_inode: None,
        covered_until: 0,
        pending: Vec::new(),
        workers: Vec::new(),
    });

    while !SIGNAL_STOP.load(Ordering::Relaxed) && !stop_sentinel.exists() {
        if let Some(dl) = deadline {
            if Instant::now() >= dl {
                break;
            }
        }
        let cur = manager.status().map_err(|e| e.message().to_owned())?;
        if cur.state == RecordingState::Failed {
            if let Some(watch) = incidents {
                watch.finish();
            }
            eprintln!("lingtu_recorder: {}", cur.error);
            return Ok(ExitCode::from(4));
        }
        if let Some(watch) = incidents.as_mut() {
            watch.poll();
        }
        thread::sleep(Duration::from_millis(80));
    }

    let completed = manager
        .stop(opts.stop_grace_ms as i64)
        .map_err(|e| e.message().to_owned())?;
    if let Some(watch) = incidents {
        watch.finish();
    }
    let _ = fs::remove_file(&stop_sentinel);
    println!(
        "session={} state={}",
        completed.session_id,
        recording_state_name(completed.state)
    );
    if completed.state != RecordingState::Completed {
        eprintln!("lingtu_recorder: {}", completed.error);
        return Ok(ExitCode::from(4));
    }
    Ok(ExitCode::SUCCESS)
}

// ---------------------------------------------------------------------------
// Blackbox incidents
// ---------------------------------------------------------------------------

/// Follows the worker's `events.jsonl` and saves a window around each
/// incident once its post-trigger part has been recorded. Incidents inside a
/// window that is already being saved join that window.
struct IncidentWatch {
    root: PathBuf,
    session_dir: PathBuf,
    session_id: String,
    context: RecordingContext,
    before_ns: u64,
    after_ns: u64,
    offset: u64,
    events_inode: Option<u64>,
    covered_until: u64,
    pending: Vec<RecordingEvent>,
    workers: Vec<thread::JoinHandle<()>>,
}

impl IncidentWatch {
    fn window(&self, event: &RecordingEvent) -> (u64, u64) {
        let pick = |secs: u32, fallback: u64| if secs > 0 { u64::from(secs) * 1_000_000_000 } else { fallback };
        (
            event.t_ns.saturating_sub(pick(event.before_s, self.before_ns)),
            event.t_ns.saturating_add(pick(event.after_s, self.after_ns)),
        )
    }

    fn reap_finished_workers(&mut self) {
        let mut idx = 0usize;
        while idx < self.workers.len() {
            if self.workers[idx].is_finished() {
                let handle = self.workers.swap_remove(idx);
                let _ = handle.join();
            } else {
                idx += 1;
            }
        }
    }

    fn poll(&mut self) {
        self.reap_finished_workers();
        for event in self.read_new_events() {
            if event.level != EventLevel::Incident || event.t_ns <= self.covered_until {
                continue;
            }
            self.covered_until = self.window(&event).1;
            self.pending.push(event);
        }
        let now = now_ns();
        let pending = std::mem::take(&mut self.pending);
        let (due, waiting): (Vec<_>, Vec<_>) = pending.into_iter().partition(|e| now >= self.window(e).1);
        self.pending = waiting;
        for event in due {
            let job = self.job(event);
            self.workers.push(thread::spawn(move || job.run(true)));
        }
    }

    /// The worker has stopped and committed its last segment; save what is left.
    fn finish(mut self) {
        for event in self.read_new_events() {
            if event.level != EventLevel::Incident || event.t_ns <= self.covered_until {
                continue;
            }
            self.covered_until = self.window(&event).1;
            self.pending.push(event);
        }
        for event in std::mem::take(&mut self.pending) {
            self.job(event).run(false);
        }
        for worker in self.workers {
            let _ = worker.join();
        }
    }

    fn job(&self, event: RecordingEvent) -> IncidentJob {
        let (from_ns, to_ns) = self.window(&event);
        IncidentJob {
            root: self.root.clone(),
            source: self.session_dir.clone(),
            source_session_id: self.session_id.clone(),
            context: self.context.clone(),
            event,
            from_ns,
            to_ns,
        }
    }

    fn read_new_events(&mut self) -> Vec<RecordingEvent> {
        use std::io::{Read, Seek, SeekFrom};
        let events_path = self.session_dir.join("events.jsonl");
        let Ok(mut file) = File::open(&events_path) else {
            return Vec::new();
        };
        let meta = file.metadata().ok();
        let file_len = meta.as_ref().map_or(0, |m| m.len());
        #[cfg(unix)]
        let cur_inode = {
            use std::os::unix::fs::MetadataExt;
            meta.as_ref().map(|m| m.ino())
        };
        #[cfg(not(unix))]
        let cur_inode: Option<u64> = None;

        let rotated = file_len < self.offset
            || (cur_inode.is_some()
                && self.events_inode.is_some()
                && cur_inode != self.events_inode);
        let mut out = Vec::new();
        if rotated {
            // Drain any unread tail from `events.jsonl.prev` before resetting offset to the new file.
            let prev_path = self.session_dir.join("events.jsonl.prev");
            if let Ok(mut prev) = File::open(&prev_path) {
                let prev_len = prev.metadata().ok().map_or(0, |m| m.len());
                if prev_len > self.offset && prev.seek(SeekFrom::Start(self.offset)).is_ok() {
                    let mut prev_text = String::new();
                    if prev.read_to_string(&mut prev_text).is_ok() {
                        if let Some(end) = prev_text.rfind('\n') {
                            out.extend(
                                prev_text[..end]
                                    .lines()
                                    .filter_map(RecordingEvent::parse_line),
                            );
                        }
                    }
                }
            }
            self.offset = 0;
        }
        self.events_inode = cur_inode;

        let mut text = String::new();
        if file.seek(SeekFrom::Start(self.offset)).is_err() || file.read_to_string(&mut text).is_err() {
            return out;
        }
        // Consume complete lines only; a partially appended line is read next poll.
        let Some(end) = text.rfind('\n') else { return out };
        self.offset += end as u64 + 1;
        out.extend(text[..end].lines().filter_map(RecordingEvent::parse_line));
        out
    }
}

struct IncidentJob {
    root: PathBuf,
    source: PathBuf,
    source_session_id: String,
    context: RecordingContext,
    event: RecordingEvent,
    from_ns: u64,
    to_ns: u64,
}

impl IncidentJob {
    fn run(self, rotate: bool) {
        if rotate {
            // Ask the worker to commit its open segment so the window is readable.
            let request = self.source.join(".rotate_dds");
            if fs::write(&request, b"rotate\n").is_ok() {
                let deadline = Instant::now() + Duration::from_secs(10);
                while request.exists() && Instant::now() < deadline {
                    thread::sleep(Duration::from_millis(50));
                }
            }
        }
        let window = IncidentWindow {
            source: &self.source,
            source_session_id: &self.source_session_id,
            context: self.context.clone(),
            event: &self.event,
            from_ns: self.from_ns,
            to_ns: self.to_ns,
        };
        match export_incident(&self.root, &window, 4 * 1024 * 1024) {
            Ok(saved) => println!(
                "incident={} kind={} messages={} events={}",
                saved.session_id, self.event.kind, saved.messages, saved.events
            ),
            Err(e) => eprintln!("lingtu_recorder: incident {} not saved: {e}", self.event.kind),
        }
    }
}

fn safe_event_kind(kind: &str) -> bool {
    !kind.is_empty() && kind.len() <= 32 && kind.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
}

fn active_session(root: &Path) -> Result<PathBuf, (String, String)> {
    let catalog = inspect_recording_catalog(root, MAX_CATALOG_SESSIONS, MAX_CATALOG_FILES)
        .map_err(|e| (e.catalog_code().unwrap_or("recording_catalog_unreadable").into(), e.message().to_owned()))?;
    match catalog.selected {
        Some(sel) if recording_state_is_active(&sel.state) => Ok(sel.session_directory),
        _ => Err(("blackbox_inactive".into(), "blackbox is not recording".into())),
    }
}

fn cmd_mark(args: &[String]) -> Result<ExitCode, (String, String)> {
    let invalid = |m: String| ("invalid_arg".to_owned(), m);
    let mut root = PathBuf::new();
    let mut event = RecordingEvent::parse_line(
        "{\"t_ns\":0,\"kind\":\"manual\",\"level\":\"incident\",\"topic\":\"/operator\",\"detail\":\"\"}",
    )
    .expect("static event line");
    let mut i = 0usize;
    while i < args.len() {
        let a = args[i].as_str();
        let value = args.get(i + 1).cloned().ok_or_else(|| invalid(format!("{a} requires a value")))?;
        match a {
            "--root" => root = PathBuf::from(value),
            "--kind" => event.kind = value,
            "--note" => event.detail = value,
            "--before" => event.before_s = parse_u64(&value, a, 3600).map_err(invalid)? as u32,
            "--after" => event.after_s = parse_u64(&value, a, 600).map_err(invalid)? as u32,
            other => return Err(invalid(format!("unknown mark option: {other}"))),
        }
        i += 2;
    }
    if root.as_os_str().is_empty() || !safe_event_kind(&event.kind) {
        return Err(invalid("mark requires --root and a [a-z0-9_] --kind".into()));
    }
    let session_dir = active_session(&root)?;
    event.t_ns = now_ns();
    let mut file = OpenOptions::new()
        .create(true)
        .append(true)
        .open(session_dir.join("events.jsonl"))
        .map_err(|e| ("blackbox_mark_failed".to_owned(), e.to_string()))?;
    use std::io::Write as _;
    file.write_all(event.to_json_line().as_bytes())
        .map_err(|e| ("blackbox_mark_failed".to_owned(), e.to_string()))?;
    println!(
        "{{\"control_version\":1,\"ok\":true,\"t_ns\":{},\"kind\":{}}}",
        event.t_ns,
        json_escape(&event.kind)
    );
    Ok(ExitCode::SUCCESS)
}

fn cmd_blackbox(args: &[String]) -> Result<ExitCode, (String, String)> {
    let (root, _, _, _) = parse_root_and_optional(args, "blackbox").map_err(|e| ("invalid_arg".to_owned(), e))?;
    let catalog = inspect_recording_catalog(&root, MAX_CATALOG_SESSIONS, MAX_CATALOG_FILES)
        .map_err(|e| (e.catalog_code().unwrap_or("recording_catalog_unreadable").into(), e.message().to_owned()))?;
    let active = catalog.selected.filter(|s| recording_state_is_active(&s.state));
    let (state, session_json, segments, events) = match &active {
        Some(sel) => {
            let segments = list_segments(&sel.session_directory.join("dds").join("segments"));
            let text = fs::read_to_string(sel.session_directory.join("events.jsonl")).unwrap_or_default();
            let lines: Vec<&str> = text.lines().filter(|l| RecordingEvent::parse_line(l).is_some()).collect();
            let recent = lines[lines.len().saturating_sub(20)..].join(",");
            (sel.state.as_str(), json_escape(&sel.session_id), segments, recent)
        }
        None => ("idle", "null".to_owned(), Vec::new(), String::new()),
    };
    let window_start = segments.first().map_or("null".to_owned(), |s| s.start_ns.to_string());
    println!(
        "{{\"control_version\":1,\"ok\":true,\"state\":{},\"session_id\":{},\"segments\":{},\"bytes\":{},\"window_start_ns\":{},\"now_ns\":{},\"disk_free\":{},\"disk_total\":{},\"events\":[{}]}}",
        json_escape(state),
        session_json,
        segments.len(),
        segments.iter().map(|s| s.bytes).sum::<u64>(),
        window_start,
        now_ns(),
        catalog.disk_free_bytes,
        catalog.disk_total_bytes,
        events,
    );
    Ok(ExitCode::SUCCESS)
}

fn control_failure(code: &str, message: &str) -> ExitCode {
    if code == "invalid_arg" {
        eprintln!("lingtu_recorder: {message}");
        ExitCode::from(2)
    } else {
        print_control_error(code, message);
        ExitCode::from(4)
    }
}

fn print_control_error(code: &str, message: &str) {
    println!(
        "{{\"control_version\":1,\"ok\":false,\"error\":{{\"code\":{},\"message\":{}}}}}",
        json_escape(code),
        json_escape(message)
    );
}

fn print_catalog_status(catalog: &RecordingCatalogSnapshot) -> ExitCode {
    let mut healthy = true;
    let mut error = String::new();
    let state = match &catalog.selected {
        Some(sel) => {
            if sel.state == "failed" {
                healthy = false;
                if sel.manifest_json.contains("\"error\":\"recording_storage_low") {
                    error = "recording_storage_low".into();
                } else {
                    error = "recording session failed".into();
                }
            }
            sel.state.as_str()
        }
        None => "idle",
    };

    let session_json = catalog
        .selected
        .as_ref()
        .map(|s| s.manifest_json.trim())
        .unwrap_or("null");
    let err_json = if error.is_empty() {
        "null".to_owned()
    } else {
        json_escape(&error)
    };
    println!(
        "{{\"control_version\":1,\"ok\":true,\"healthy\":{},\"state\":{},\"root\":{},\"session\":{},\"size_bytes\":{},\"size_truncated\":{},\"disk_free\":{},\"disk_total\":{},\"error\":{}}}",
        if healthy { "true" } else { "false" },
        json_escape(state),
        json_escape(&generic_string(&catalog.root)),
        session_json,
        catalog.selected_size_bytes,
        if catalog.selected_size_truncated { "true" } else { "false" },
        catalog.disk_free_bytes,
        catalog.disk_total_bytes,
        err_json,
    );
    if healthy {
        ExitCode::SUCCESS
    } else {
        ExitCode::from(4)
    }
}

fn validated_session_path(root: &Path, session_id: &str) -> Result<PathBuf, (String, String)> {
    if !safe_session_id(session_id) {
        return Err((
            "recording_session_invalid".into(),
            "recording session id must use letters, digits, '.', '-' or '_'".into(),
        ));
    }
    let norm_root = weakly_canonical(root).map_err(|_| {
        (
            "recording_catalog_unreadable".into(),
            "recording root cannot be normalized".into(),
        )
    })?;
    let candidate = weakly_canonical(&root.join(session_id)).map_err(|_| {
        (
            "recording_session_invalid".into(),
            "recording session cannot be normalized".into(),
        )
    })?;
    if candidate.parent() != Some(norm_root.as_path()) {
        return Err((
            "recording_session_invalid".into(),
            "recording session is outside the recording root".into(),
        ));
    }
    Ok(candidate)
}

fn cmd_start(args: &[String], self_exe: &Path) -> Result<ExitCode, (String, String)> {
    let mut root = PathBuf::new();
    let mut prefix = "rec".to_owned();
    let mut startup_timeout_ms: u64 = 10_000;
    let mut record_args = Vec::new();
    let mut i = 0usize;
    while i < args.len() {
        let a = args[i].as_str();
        let next = |idx: &mut usize| -> Result<String, (String, String)> {
            *idx += 1;
            args.get(*idx)
                .cloned()
                .ok_or_else(|| ("invalid_arg".into(), format!("{a} requires a value")))
        };
        match a {
            "--root" => root = PathBuf::from(next(&mut i)?),
            "--prefix" => prefix = next(&mut i)?,
            "--startup-timeout-ms" => {
                startup_timeout_ms = parse_u64(&next(&mut i)?, a, 60_000)
                    .map_err(|e| ("invalid_arg".into(), e))?;
            }
            "--output-dir" | "--session-id" | "--dry-run" => {
                return Err(("invalid_arg".into(), format!("start owns {a}")));
            }
            other => record_args.push(other.to_owned()),
        }
        i += 1;
    }
    if root.as_os_str().is_empty() {
        return Err(("invalid_arg".into(), "start requires --root RECORDING_ROOT".into()));
    }
    if !safe_session_prefix(&prefix) {
        return Err((
            "invalid_arg".into(),
            "--prefix must use 1-40 ASCII letters, digits, '-' or '_'".into(),
        ));
    }
    root = make_absolute(&root).map_err(|e| ("recording_catalog_unreadable".into(), e.to_string()))?;
    let _lock = RootControlLock::acquire(&root)?;

    let existing = inspect_recording_catalog(&root, MAX_CATALOG_SESSIONS, MAX_CATALOG_FILES)
        .map_err(|e| (e.catalog_code().unwrap_or("recording_catalog_unreadable").into(), e.message().to_owned()))?;
    if let Some(ref sel) = existing.selected {
        if recording_state_is_active(&sel.state) {
            return Err((
                "recording_in_progress".into(),
                "recording catalog already contains an active session".into(),
            ));
        }
    }

    let session_id = generated_session_id(&prefix);
    let session_dir = root.join(&session_id);
    let mut cmd_args = vec![
        "record".to_owned(),
        "--output-dir".to_owned(),
        session_dir.to_string_lossy().into_owned(),
        "--session-id".to_owned(),
        session_id.clone(),
    ];
    cmd_args.extend(record_args);
    // Validate record options before spawning.
    let parsed = parse_record_options(&cmd_args[1..]).map_err(|e| ("invalid_arg".into(), e))?;
    let _ = build_spec(&parsed, self_exe).map_err(|e| ("invalid_arg".into(), e))?;

    let tmp_log = root.join(format!(".{session_id}.manager.log"));
    let log_file = File::create(&tmp_log).map_err(|e| {
        (
            "native_recorder_start_failed".into(),
            format!("manager log cannot be created: {e}"),
        )
    })?;
    let log_err = log_file.try_clone().map_err(|e| {
        (
            "native_recorder_start_failed".into(),
            format!("manager log clone failed: {e}"),
        )
    })?;
    clear_stdio_inheritance();
    let mut cmd = Command::new(self_exe);
    cmd.args(&cmd_args)
        .stdin(Stdio::null())
        .stdout(Stdio::from(log_file))
        .stderr(Stdio::from(log_err));
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NEW_PROCESS_GROUP: u32 = 0x0000_0200;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        cmd.creation_flags(CREATE_NEW_PROCESS_GROUP | CREATE_NO_WINDOW);
    }
    let mut child = cmd
        .spawn()
        .map_err(|e| {
            (
                "native_recorder_start_failed".into(),
                format!("recording manager cannot be spawned: {e}"),
            )
        })?;
    let child_pid = child.id() as i64;
    let deadline = Instant::now() + Duration::from_millis(startup_timeout_ms.max(100));
    let mut log_promoted = false;

    while Instant::now() < deadline {
        if !log_promoted && session_dir.join("logs").is_dir() {
            if fs::rename(&tmp_log, session_dir.join("logs").join("manager.log")).is_ok() {
                log_promoted = true;
            }
        }
        if let Ok(catalog) = inspect_recording_catalog(&root, MAX_CATALOG_SESSIONS, MAX_CATALOG_FILES) {
            if let Some(ref sel) = catalog.selected {
                if sel.session_id == session_id {
                    if sel.manager_process_id != child_pid {
                        let _ = child.kill();
                        return Err((
                            "native_recorder_start_failed".into(),
                            "recording manager identity changed during startup".into(),
                        ));
                    }
                    if sel.state == "recording" || recording_state_is_terminal(&sel.state) {
                        return Ok(print_catalog_status(&catalog));
                    }
                }
            }
        }
        if let Ok(Some(_)) = child.try_wait() {
            return Err((
                "native_recorder_start_failed".into(),
                "recording manager exited before publishing an active session".into(),
            ));
        }
        thread::sleep(Duration::from_millis(40));
    }
    let _ = child.kill();
    Err((
        "native_recorder_start_timeout".into(),
        "recording manager did not become ready before timeout".into(),
    ))
}

#[cfg(unix)]
fn pid_is_lingtu_recorder(pid: i64, manifest_boot_id: &str) -> bool {
    if pid <= 1 {
        return false;
    }
    if !manifest_boot_id.is_empty() {
        let cur = lingtu_recording_core_rs::recording_catalog::host_boot_id();
        if !cur.is_empty() && cur != manifest_boot_id {
            return false;
        }
    }
    #[cfg(target_os = "linux")]
    {
        let Ok(raw) = fs::read(format!("/proc/{pid}/cmdline")) else {
            return false;
        };
        let cmdline = String::from_utf8_lossy(&raw);
        cmdline.contains("lingtu_recorder")
    }
    #[cfg(not(target_os = "linux"))]
    {
        true
    }
}

fn cmd_stop_session(session_dir: &Path, timeout_ms: u64, print_manifest: bool) -> Result<ExitCode, String> {
    let mut snap = read_recording_manifest(session_dir).map_err(|e| e.message().to_owned())?;
    if snap.state == "completed" {
        if print_manifest {
            print!("{}", snap.manifest_json);
        }
        return Ok(ExitCode::SUCCESS);
    }
    if snap.state == "failed" {
        if print_manifest {
            print!("{}", snap.manifest_json);
        }
        eprintln!("lingtu_recorder: recording session has already failed");
        return Ok(ExitCode::from(4));
    }
    if !recording_state_is_active(&snap.state) {
        return Err(format!("recording manifest has an unknown state: {}", snap.state));
    }

    let _ = fs::write(session_dir.join(MANAGER_STOP_SENTINEL), b"stop\n");
    #[cfg(unix)]
    if snap.manager_process_id > 0 && pid_is_lingtu_recorder(snap.manager_process_id, &snap.manager_boot_id) {
        unsafe {
            let _ = libc::kill(snap.manager_process_id as libc::pid_t, libc::SIGTERM);
        }
    }

    let deadline = Instant::now() + Duration::from_millis(timeout_ms);
    loop {
        snap = read_recording_manifest(session_dir).map_err(|e| e.message().to_owned())?;
        if snap.state == "completed" {
            if print_manifest {
                print!("{}", snap.manifest_json);
            }
            return Ok(ExitCode::SUCCESS);
        }
        if snap.state == "failed" {
            if print_manifest {
                print!("{}", snap.manifest_json);
            }
            eprintln!("lingtu_recorder: recording session failed while stopping");
            return Ok(ExitCode::from(4));
        }
        if Instant::now() >= deadline {
            eprintln!("lingtu_recorder: timed out waiting for the recording session to stop");
            return Ok(ExitCode::from(5));
        }
        thread::sleep(Duration::from_millis(50));
    }
}

fn parse_root_and_optional(
    args: &[String],
    cmd: &str,
) -> Result<(PathBuf, Option<String>, u64, usize), String> {
    let mut root = PathBuf::new();
    let mut session_id = None;
    let mut timeout_ms = 10_000u64;
    let mut limit = 50usize;
    let mut i = 0usize;
    while i < args.len() {
        let a = args[i].as_str();
        let next = |idx: &mut usize| -> Result<String, String> {
            *idx += 1;
            args.get(*idx)
                .cloned()
                .ok_or_else(|| format!("{a} requires a value"))
        };
        match a {
            "--root" => root = PathBuf::from(next(&mut i)?),
            "--session-id" | "--expected-session-id" => session_id = Some(next(&mut i)?),
            "--timeout-ms" => timeout_ms = parse_u64(&next(&mut i)?, a, 300_000)?,
            "--limit" => {
                let v = parse_u64(&next(&mut i)?, a, 256)?;
                if v == 0 {
                    return Err("--limit must be positive".into());
                }
                limit = v as usize;
            }
            other => return Err(format!("unknown {cmd} option: {other}")),
        }
        i += 1;
    }
    if root.as_os_str().is_empty() {
        return Err(format!("{cmd} requires --root RECORDING_ROOT"));
    }
    root = make_absolute(&root).map_err(|e| e.to_string())?;
    Ok((root, session_id, timeout_ms, limit))
}

fn main() -> ExitCode {
    let raw_args: Vec<String> = env::args().collect();
    if let Some(stem) = raw_args
        .first()
        .and_then(|a| Path::new(a).file_stem())
        .and_then(|s| s.to_str())
    {
        match stem {
            "lingtu_dds_recorder" => return dds_recorder_bin::run_cli(),
            "lingtu_dds_player" => return dds_player_bin::run_player_cli(false),
            "ltplay" => return dds_player_bin::run_player_cli(true),
            "lingtu_dds_observer" => return dds_observer_bin::run_cli(),
            "lingtu_camera_recorder" => return camera_recorder_bin::run_cli(),
            "lingtu_camera_player" => return camera_player_bin::run_cli(),
            _ => {}
        }
    }
    if raw_args.len() < 2 || raw_args[1] == "-h" || raw_args[1] == "--help" {
        print_help();
        return if raw_args.len() < 2 {
            ExitCode::from(2)
        } else {
            ExitCode::SUCCESS
        };
    }
    let self_exe = recording_executable_path(Path::new(&raw_args[0]))
        .unwrap_or_else(|_| PathBuf::from(&raw_args[0]));
    let cmd = raw_args[1].as_str();
    let rest = &raw_args[2..];

    match cmd {
        "topics" => match cmd_topics(rest) {
            Ok(code) => code,
            Err(e) => {
                eprintln!("lingtu_recorder: {e}");
                ExitCode::from(2)
            }
        },
        "record" => match cmd_record(rest, &self_exe) {
            Ok(code) => code,
            Err(e) => {
                eprintln!("lingtu_recorder: {e}");
                ExitCode::from(2)
            }
        },
        "start" => match cmd_start(rest, &self_exe) {
            Ok(code) => code,
            Err((code, msg)) => control_failure(&code, &msg),
        },
        "mark" => match cmd_mark(rest) {
            Ok(code) => code,
            Err((code, msg)) => control_failure(&code, &msg),
        },
        "blackbox" => match cmd_blackbox(rest) {
            Ok(code) => code,
            Err((code, msg)) => control_failure(&code, &msg),
        },
        "status" => {
            if rest.first().map(String::as_str) == Some("--root") {
                let (root, _, _, _) = match parse_root_and_optional(rest, "status") {
                    Ok(v) => v,
                    Err(e) => {
                        eprintln!("lingtu_recorder: {e}");
                        return ExitCode::from(2);
                    }
                };
                match inspect_recording_catalog(&root, MAX_CATALOG_SESSIONS, MAX_CATALOG_FILES) {
                    Ok(cat) => print_catalog_status(&cat),
                    Err(e) => {
                        print_control_error(
                            e.catalog_code().unwrap_or("recording_catalog_unreadable"),
                            e.message(),
                        );
                        ExitCode::from(4)
                    }
                }
            } else if rest.len() == 1 {
                match read_recording_manifest(Path::new(&rest[0])) {
                    Ok(snap) => {
                        print!("{}", snap.manifest_json);
                        if snap.state == "failed" {
                            ExitCode::from(4)
                        } else {
                            ExitCode::SUCCESS
                        }
                    }
                    Err(e) => {
                        eprintln!("lingtu_recorder: {}", e.message());
                        ExitCode::from(3)
                    }
                }
            } else {
                eprintln!("lingtu_recorder: status requires --root DIR or one session directory");
                ExitCode::from(2)
            }
        }
        "list" => {
            let (root, _, _, limit) = match parse_root_and_optional(rest, "list") {
                Ok(v) => v,
                Err(e) => {
                    eprintln!("lingtu_recorder: {e}");
                    return ExitCode::from(2);
                }
            };
            match inspect_recording_catalog(&root, MAX_CATALOG_SESSIONS, MAX_CATALOG_FILES) {
                Ok(cat) => {
                    let count = limit.min(cat.sessions.len());
                    let mut items = Vec::with_capacity(count);
                    for s in &cat.sessions[..count] {
                        items.push(format!(
                            "{{\"session_id\":{},\"state\":{},\"manager_pid\":{},\"session_directory\":{}}}",
                            json_escape(&s.session_id),
                            json_escape(&s.state),
                            s.manager_process_id,
                            json_escape(&generic_string(&s.session_directory)),
                        ));
                    }
                    println!(
                        "{{\"control_version\":1,\"ok\":true,\"root\":{},\"sessions\":[{}],\"truncated\":{},\"disk_free\":{},\"disk_total\":{}}}",
                        json_escape(&generic_string(&cat.root)),
                        items.join(","),
                        if cat.sessions.len() > count { "true" } else { "false" },
                        cat.disk_free_bytes,
                        cat.disk_total_bytes,
                    );
                    ExitCode::SUCCESS
                }
                Err(e) => {
                    print_control_error(
                        e.catalog_code().unwrap_or("recording_catalog_unreadable"),
                        e.message(),
                    );
                    ExitCode::from(4)
                }
            }
        }
        "manifest" => {
            let (root, session_id, _, _) = match parse_root_and_optional(rest, "manifest") {
                Ok(v) => v,
                Err(e) => {
                    eprintln!("lingtu_recorder: {e}");
                    return ExitCode::from(2);
                }
            };
            let Some(sid) = session_id else {
                eprintln!("lingtu_recorder: manifest requires --session-id ID");
                return ExitCode::from(2);
            };
            match (|| -> Result<String, (String, String)> {
                let dir = validated_session_path(&root, &sid)?;
                let snap = read_recording_manifest(&dir).map_err(|e| {
                    (
                        e.catalog_code().unwrap_or("recording_not_found").into(),
                        e.message().to_owned(),
                    )
                })?;
                Ok(snap.manifest_json)
            })() {
                Ok(manifest_json) => {
                    println!(
                        "{{\"control_version\":1,\"ok\":true,\"session\":{}}}",
                        manifest_json.trim()
                    );
                    ExitCode::SUCCESS
                }
                Err((code, msg)) => {
                    print_control_error(&code, &msg);
                    ExitCode::from(4)
                }
            }
        }
        "remove" => {
            let (root, session_id, _, _) = match parse_root_and_optional(rest, "remove") {
                Ok(v) => v,
                Err(e) => {
                    eprintln!("lingtu_recorder: {e}");
                    return ExitCode::from(2);
                }
            };
            let Some(sid) = session_id else {
                eprintln!("lingtu_recorder: remove requires --session-id ID");
                return ExitCode::from(2);
            };
            let res: Result<(), (String, String)> = (|| {
                let _lock = RootControlLock::acquire(&root)?;
                let cat = inspect_recording_catalog(&root, MAX_CATALOG_SESSIONS, MAX_CATALOG_FILES)
                    .map_err(|e| (e.catalog_code().unwrap_or("recording_catalog_unreadable").into(), e.message().to_owned()))?;
                let found = cat
                    .sessions
                    .iter()
                    .find(|s| s.session_id == sid)
                    .ok_or_else(|| ("recording_not_found".into(), "recording session was not found".into()))?;
                if recording_state_is_active(&found.state) {
                    return Err((
                        "recording_in_progress".into(),
                        "an active recording session cannot be removed".into(),
                    ));
                }
                let dir = validated_session_path(&root, &sid)?;
                fs::remove_dir_all(&dir).map_err(|e| {
                    (
                        "recording_remove_failed".into(),
                        format!("recording session could not be removed: {e}"),
                    )
                })?;
                Ok(())
            })();
            match res {
                Ok(()) => {
                    println!(
                        "{{\"control_version\":1,\"ok\":true,\"session_id\":{}}}",
                        json_escape(&sid)
                    );
                    ExitCode::SUCCESS
                }
                Err((code, msg)) => {
                    print_control_error(&code, &msg);
                    ExitCode::from(4)
                }
            }
        }
        "stop" => {
            if rest.first().map(String::as_str) == Some("--root") {
                let (root, expected, timeout_ms, _) = match parse_root_and_optional(rest, "stop") {
                    Ok(v) => v,
                    Err(e) => {
                        eprintln!("lingtu_recorder: {e}");
                        return ExitCode::from(2);
                    }
                };
                let res: Result<ExitCode, (String, String)> = (|| {
                    let _lock = RootControlLock::acquire(&root)?;
                    let cat =
                        inspect_recording_catalog(&root, MAX_CATALOG_SESSIONS, MAX_CATALOG_FILES)
                            .map_err(|e| (e.catalog_code().unwrap_or("recording_catalog_unreadable").into(), e.message().to_owned()))?;
                    if let Some(ref exp) = expected {
                        let Some(ref sel) = cat.selected else {
                            return Err((
                                "recording_session_mismatch".into(),
                                "selected recording session does not match --expected-session-id"
                                    .into(),
                            ));
                        };
                        if sel.session_id != *exp {
                            return Err((
                                "recording_session_mismatch".into(),
                                "selected recording session does not match --expected-session-id"
                                    .into(),
                            ));
                        }
                        if matches!(sel.state.as_str(), "completed" | "failed") {
                            return Ok(print_catalog_status(&cat));
                        }
                    }
                    let Some(ref sel) = cat.selected else {
                        return Err((
                            "not_recording".into(),
                            "recording catalog has no active session".into(),
                        ));
                    };
                    if !recording_state_is_active(&sel.state) {
                        return Err((
                            "not_recording".into(),
                            "recording catalog has no active session".into(),
                        ));
                    }
                    let stop_code = cmd_stop_session(&sel.session_directory, timeout_ms, false)
                        .map_err(|e| ("recording_stop_failed".into(), e))?;
                    let updated =
                        inspect_recording_catalog(&root, MAX_CATALOG_SESSIONS, MAX_CATALOG_FILES)
                            .map_err(|e| (e.catalog_code().unwrap_or("recording_catalog_unreadable").into(), e.message().to_owned()))?;
                    let status_code = print_catalog_status(&updated);
                    Ok(if stop_code != ExitCode::SUCCESS {
                        stop_code
                    } else {
                        status_code
                    })
                })();
                match res {
                    Ok(code) => code,
                    Err((code, msg)) => {
                        print_control_error(&code, &msg);
                        ExitCode::from(4)
                    }
                }
            } else if !rest.is_empty() {
                let dir = PathBuf::from(&rest[0]);
                let mut timeout_ms = 10_000u64;
                if rest.len() == 3 && rest[1] == "--timeout-ms" {
                    timeout_ms = match parse_u64(&rest[2], "--timeout-ms", 300_000) {
                        Ok(v) => v,
                        Err(e) => {
                            eprintln!("lingtu_recorder: {e}");
                            return ExitCode::from(2);
                        }
                    };
                }
                match cmd_stop_session(&dir, timeout_ms, true) {
                    Ok(code) => code,
                    Err(e) => {
                        eprintln!("lingtu_recorder: {e}");
                        ExitCode::from(3)
                    }
                }
            } else {
                eprintln!("lingtu_recorder: stop requires --root DIR or one session directory");
                ExitCode::from(2)
            }
        }
        other => {
            eprintln!("lingtu_recorder: unknown command: {other}");
            ExitCode::from(2)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Stale .control.lock left by crash/power loss must not deadlock; active lock still blocks peers.
    #[test]
    fn root_lock_recovers_stale_file_and_blocks_peer() {
        let dir = std::env::temp_dir().join(format!(
            "lt-rec-lock-{}-{}",
            std::process::id(),
            now_ns()
        ));
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join(".control.lock"), b"stale").unwrap();

        let lock1 = RootControlLock::acquire(&dir).expect("stale lock file must be acquirable");
        let err = RootControlLock::acquire(&dir)
            .err()
            .expect("concurrent lock must fail");
        assert_eq!(err.0, "recording_control_busy");
        drop(lock1);

        let lock2 = RootControlLock::acquire(&dir).expect("lock must be acquirable after release");
        drop(lock2);
        let _ = fs::remove_dir_all(&dir);
    }

    // Completed incident export worker handles are reaped during polling to prevent handle leaks.
    #[test]
    fn incident_watch_reaps_finished_workers() {
        let mut watch = IncidentWatch {
            root: PathBuf::new(),
            session_dir: PathBuf::new(),
            session_id: String::new(),
            context: RecordingContext::default(),
            before_ns: 0,
            after_ns: 0,
            offset: 0,
            events_inode: None,
            covered_until: 0,
            pending: Vec::new(),
            workers: vec![thread::spawn(|| {}), thread::spawn(|| {})],
        };
        let deadline = Instant::now() + Duration::from_secs(2);
        while !watch.workers.is_empty() && Instant::now() < deadline {
            watch.reap_finished_workers();
            thread::sleep(Duration::from_millis(5));
        }
        assert!(watch.workers.is_empty());
    }

    // Worker plan includes both camera_color and optional lossless camera_depth when camera is enabled.
    #[test]
    fn worker_plan_builds_color_and_depth() {
        let to_args = |s: &[&str]| s.iter().map(|v| (*v).to_owned()).collect::<Vec<_>>();
        let self_exe = Path::new("/opt/lingtu/bin/lingtu_recorder");

        let opts = parse_record_options(&to_args(&[
            "--output-dir",
            "/tmp/rec-depth-plan",
            "--dds",
            "on",
            "--camera",
            "on",
        ]))
        .unwrap();
        let spec = build_spec_plan(&opts, self_exe).unwrap();
        let names: Vec<&str> = spec.children.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(names, vec!["dds", "camera_color", "camera_depth"]);

        let color = &spec.children[1];
        assert!(color.required);
        assert_eq!(color.artifacts, vec![PathBuf::from("camera_color.mcap")]);

        let depth = &spec.children[2];
        assert!(!depth.required);
        assert_eq!(depth.artifacts, vec![PathBuf::from("camera_depth.mcap")]);
        let has_pair = |k: &str, v: &str| depth.argv.windows(2).any(|w| w[0] == k && w[1] == v);
        assert!(has_pair("--stream", "depth"), "argv={:?}", depth.argv);
        assert!(has_pair("--depth-shm", "/lingtu_camera_depth"), "argv={:?}", depth.argv);
        assert!(has_pair("--codec", "ffv1"), "argv={:?}", depth.argv);

        // Custom depth SHM and codec override propagate cleanly.
        let custom = parse_record_options(&to_args(&[
            "--output-dir",
            "/tmp/rec-depth-custom",
            "--dds",
            "off",
            "--camera",
            "on",
            "--camera-depth-shm",
            "/lingtu_cam_depth_v1",
            "--camera-depth-codec",
            "png",
        ]))
        .unwrap();
        let custom_spec = build_spec_plan(&custom, self_exe).unwrap();
        let cdepth = custom_spec
            .children
            .iter()
            .find(|c| c.name == "camera_depth")
            .unwrap();
        assert!(cdepth
            .argv
            .windows(2)
            .any(|w| w[0] == "--depth-shm" && w[1] == "/lingtu_cam_depth_v1"));
        assert!(cdepth
            .argv
            .windows(2)
            .any(|w| w[0] == "--codec" && w[1] == "png"));

        // --no-depth-camera omits camera_depth while keeping camera_color.
        let no_depth = parse_record_options(&to_args(&[
            "--output-dir",
            "/tmp/rec-no-depth",
            "--dds",
            "on",
            "--camera",
            "on",
            "--no-depth-camera",
        ]))
        .unwrap();
        let no_depth_spec = build_spec_plan(&no_depth, self_exe).unwrap();
        let no_depth_names: Vec<&str> = no_depth_spec
            .children
            .iter()
            .map(|c| c.name.as_str())
            .collect();
        assert_eq!(no_depth_names, vec!["dds", "camera_color"]);

        // Lossy depth codec is rejected during CLI parsing.
        let bad = parse_record_options(&to_args(&[
            "--output-dir",
            "/tmp/rec-lossy-depth",
            "--camera",
            "on",
            "--camera-depth-codec",
            "libx264",
        ]));
        assert!(bad.is_err());
    }
}
