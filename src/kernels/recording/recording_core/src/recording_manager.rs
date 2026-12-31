//! Recording session manager: lifecycle state machine, durable manifest JSON, and child coordination.

use std::collections::BTreeSet;
use std::fs::{self, File, OpenOptions};
use std::io::Write;
use std::path::{Component, Path, PathBuf};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::camera_recording::{read_camera_segment_index, resolve_camera_segment_path};
use crate::path_util::{
    durable_sync_directory, generic_string, lexically_relative, replace_file_durable,
    weakly_canonical, RecError, RecResult,
};
use crate::platform::disk_space;
use crate::recording_catalog::{host_boot_id, MANAGER_LOCK_FILE};

pub const DEFAULT_STORAGE_PROBE_INTERVAL_MS: u64 = 1000;
const RUNTIME_FAILURE_GRACE_PERIOD: Duration = Duration::from_secs(2);

#[repr(i32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RecordingState {
    Idle = 0,
    Preparing = 1,
    Recording = 2,
    Stopping = 3,
    Completed = 4,
    Failed = 5,
}

pub fn recording_state_name(state: RecordingState) -> &'static str {
    match state {
        RecordingState::Idle => "idle",
        RecordingState::Preparing => "preparing",
        RecordingState::Recording => "recording",
        RecordingState::Stopping => "stopping",
        RecordingState::Completed => "completed",
        RecordingState::Failed => "failed",
    }
}

pub fn recording_state_from_i32(value: i32) -> RecordingState {
    match value {
        0 => RecordingState::Idle,
        1 => RecordingState::Preparing,
        2 => RecordingState::Recording,
        3 => RecordingState::Stopping,
        4 => RecordingState::Completed,
        _ => RecordingState::Failed,
    }
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RecordingChildSpec {
    pub name: String,
    pub argv: Vec<String>,
    pub required: bool,
    pub artifacts: Vec<PathBuf>,
    pub selected_topics: Vec<String>,
    pub required_topics: Vec<String>,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RecordingContext {
    pub product: String,
    pub product_session_id: String,
    pub robot_id: String,
    pub task_id: String,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RecordingSpec {
    pub session_directory: PathBuf,
    pub session_id: String,
    pub context: RecordingContext,
    pub minimum_free_bytes: u64,
    pub children: Vec<RecordingChildSpec>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RecordingProcessSnapshot {
    pub process_id: i64,
    pub running: bool,
    pub exit_code: Option<i32>,
}

impl Default for RecordingProcessSnapshot {
    fn default() -> Self {
        Self {
            process_id: -1,
            running: false,
            exit_code: None,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RecordingProcessSpec {
    pub name: String,
    pub argv: Vec<String>,
    pub working_directory: PathBuf,
    pub stdout_log: PathBuf,
    pub stderr_log: PathBuf,
}

pub trait RecordingProcess {
    fn snapshot(&mut self) -> RecResult<RecordingProcessSnapshot>;
    fn request_stop(&mut self) -> RecResult<()>;
    fn wait(&mut self, timeout: Duration) -> RecResult<i32>;
}

pub trait RecordingProcessFactory {
    fn start(&mut self, spec: &RecordingProcessSpec) -> RecResult<Box<dyn RecordingProcess>>;
}

pub trait RecordingStorageProbe {
    fn available_bytes(&mut self, directory: &Path) -> RecResult<u64>;
}

pub struct DefaultStorageProbe;

impl RecordingStorageProbe for DefaultStorageProbe {
    fn available_bytes(&mut self, directory: &Path) -> RecResult<u64> {
        disk_space(directory).map(|s| s.available_bytes).map_err(|e| {
            RecError::runtime(format!(
                "failed to query recording storage for {}: {e}",
                directory.display()
            ))
        })
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RecordingChildStatus {
    pub name: String,
    pub required: bool,
    pub process_id: i64,
    pub running: bool,
    pub exit_code: Option<i32>,
    pub argv: Vec<String>,
    pub stdout_log: PathBuf,
    pub stderr_log: PathBuf,
    pub artifacts: Vec<PathBuf>,
    pub selected_topics: Vec<String>,
    pub required_topics: Vec<String>,
}

/// Why an incident session exists and which blackbox window it copied.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RecordingIncident {
    pub kind: String,
    pub detail: String,
    pub trigger_unix_ns: u64,
    pub window_start_unix_ns: u64,
    pub window_end_unix_ns: u64,
    pub source_session_id: String,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RecordingStatus {
    pub session_id: String,
    pub session_directory: PathBuf,
    pub context: RecordingContext,
    pub manager_process_id: i64,
    pub manager_boot_id: String,
    pub state: RecordingState,
    pub created_at_unix_ns: u64,
    pub started_at_unix_ns: u64,
    pub ended_at_unix_ns: u64,
    pub minimum_free_bytes: u64,
    pub available_bytes_at_start: u64,
    pub children: Vec<RecordingChildStatus>,
    pub error: String,
    pub incident: Option<RecordingIncident>,
}

impl Default for RecordingStatus {
    fn default() -> Self {
        Self {
            session_id: String::new(),
            session_directory: PathBuf::new(),
            context: RecordingContext::default(),
            manager_process_id: -1,
            manager_boot_id: String::new(),
            state: RecordingState::Idle,
            created_at_unix_ns: 0,
            started_at_unix_ns: 0,
            ended_at_unix_ns: 0,
            minimum_free_bytes: 0,
            available_bytes_at_start: 0,
            children: Vec::new(),
            error: String::new(),
            incident: None,
        }
    }
}

fn unix_time_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos().min(u64::MAX as u128) as u64)
        .unwrap_or(0)
}

fn safe_name(value: &str) -> bool {
    if value.is_empty() || value.len() > 128 || value == "." || value == ".." {
        return false;
    }
    value
        .bytes()
        .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.'))
}

fn valid_product_session_id(value: &str) -> bool {
    if value.is_empty() || value.len() > 63 {
        return false;
    }
    let first = value.as_bytes()[0];
    first.is_ascii_alphanumeric()
        && value
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.'))
}

fn is_relative_artifact_path(path: &Path) -> bool {
    if path.as_os_str().is_empty() || path.is_absolute() || path.has_root() {
        return false;
    }
    for comp in path.components() {
        if matches!(
            comp,
            Component::ParentDir | Component::Prefix(_) | Component::RootDir
        ) {
            return false;
        }
    }
    true
}

pub fn validate_spec(spec: &RecordingSpec) -> RecResult<()> {
    if spec.session_directory.as_os_str().is_empty() {
        return Err(RecError::invalid_arg(
            "recording session directory must not be empty",
        ));
    }
    if !safe_name(&spec.session_id) {
        return Err(RecError::invalid_arg(
            "recording session id must use [A-Za-z0-9._-]",
        ));
    }
    if spec.children.is_empty() {
        return Err(RecError::invalid_arg(
            "recording session must contain at least one recorder",
        ));
    }
    let valid_ctx = |v: &str| v.len() <= 256 && !v.as_bytes().contains(&0);
    if !valid_ctx(&spec.context.product)
        || (!spec.context.product_session_id.is_empty()
            && !valid_product_session_id(&spec.context.product_session_id))
        || !valid_ctx(&spec.context.robot_id)
        || !valid_ctx(&spec.context.task_id)
    {
        return Err(RecError::invalid_arg(
            "recording context values are invalid",
        ));
    }

    let mut names = BTreeSet::new();
    for child in &spec.children {
        if !safe_name(&child.name) || !names.insert(child.name.as_str()) {
            return Err(RecError::invalid_arg(
                "recording child names must be unique safe identifiers",
            ));
        }
        if child.argv.is_empty() || child.argv[0].is_empty() {
            return Err(RecError::invalid_arg(
                "recording child argv must contain an executable",
            ));
        }
        for arg in &child.argv {
            if arg.as_bytes().contains(&0) {
                return Err(RecError::invalid_arg(
                    "recording child argv contains a NUL byte",
                ));
            }
        }
        for artifact in &child.artifacts {
            if !is_relative_artifact_path(artifact) {
                return Err(RecError::invalid_arg(
                    "recording artifact paths must stay inside the session",
                ));
            }
        }
        let mut selected = BTreeSet::new();
        for topic in &child.selected_topics {
            if topic.is_empty()
                || topic.len() > 512
                || topic.as_bytes().contains(&0)
                || !selected.insert(topic.as_str())
            {
                return Err(RecError::invalid_arg(
                    "selected recording topics must be unique non-empty names",
                ));
            }
        }
        let mut required = BTreeSet::new();
        for topic in &child.required_topics {
            if !required.insert(topic.as_str()) || !selected.contains(topic.as_str()) {
                return Err(RecError::invalid_arg(
                    "required recording topics must be unique members of selected_topics",
                ));
            }
        }
    }
    Ok(())
}

fn push_json_string(out: &mut String, value: &str) {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    out.push('"');
    for ch in value.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\u{0008}' => out.push_str("\\b"),
            '\u{000C}' => out.push_str("\\f"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let byte = c as u8;
                out.push_str("\\u00");
                out.push(HEX[(byte >> 4) as usize] as char);
                out.push(HEX[(byte & 0x0F) as usize] as char);
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

pub fn format_manifest_json(status: &RecordingStatus) -> String {
    let mut out = String::with_capacity(512);
    out.push_str("{\"version\":1,\"session_id\":");
    push_json_string(&mut out, &status.session_id);
    out.push_str(",\"state\":");
    push_json_string(&mut out, recording_state_name(status.state));
    out.push_str(",\"session_directory\":");
    push_json_string(&mut out, &generic_string(&status.session_directory));
    out.push_str(",\"context\":{\"product\":");
    push_json_string(&mut out, &status.context.product);
    out.push_str(",\"product_session_id\":");
    push_json_string(&mut out, &status.context.product_session_id);
    out.push_str(",\"robot_id\":");
    push_json_string(&mut out, &status.context.robot_id);
    out.push_str(",\"task_id\":");
    push_json_string(&mut out, &status.context.task_id);
    out.push_str("},\"storage\":{\"minimum_free_bytes\":");
    out.push_str(&status.minimum_free_bytes.to_string());
    out.push_str(",\"available_bytes_at_start\":");
    out.push_str(&status.available_bytes_at_start.to_string());
    out.push_str("},\"manager_pid\":");
    out.push_str(&status.manager_process_id.to_string());
    if !status.manager_boot_id.is_empty() {
        out.push_str(",\"manager_boot_id\":");
        push_json_string(&mut out, &status.manager_boot_id);
    }
    out.push_str(",\"created_at_unix_ns\":");
    out.push_str(&status.created_at_unix_ns.to_string());
    out.push_str(",\"started_at_unix_ns\":");
    if status.started_at_unix_ns == 0 {
        out.push_str("null");
    } else {
        out.push_str(&status.started_at_unix_ns.to_string());
    }
    out.push_str(",\"ended_at_unix_ns\":");
    if status.ended_at_unix_ns == 0 {
        out.push_str("null");
    } else {
        out.push_str(&status.ended_at_unix_ns.to_string());
    }
    out.push_str(",\"error\":");
    if status.error.is_empty() {
        out.push_str("null");
    } else {
        push_json_string(&mut out, &status.error);
    }
    if let Some(incident) = &status.incident {
        out.push_str(",\"incident\":{\"kind\":");
        push_json_string(&mut out, &incident.kind);
        out.push_str(",\"detail\":");
        push_json_string(&mut out, &incident.detail);
        out.push_str(&format!(
            ",\"trigger_unix_ns\":{},\"window_start_unix_ns\":{},\"window_end_unix_ns\":{},\"source_session_id\":",
            incident.trigger_unix_ns, incident.window_start_unix_ns, incident.window_end_unix_ns
        ));
        push_json_string(&mut out, &incident.source_session_id);
        out.push('}');
    }
    out.push_str(",\"children\":[");
    for (index, child) in status.children.iter().enumerate() {
        if index != 0 {
            out.push(',');
        }
        out.push_str("{\"name\":");
        push_json_string(&mut out, &child.name);
        out.push_str(",\"required\":");
        out.push_str(if child.required { "true" } else { "false" });
        out.push_str(",\"pid\":");
        out.push_str(&child.process_id.to_string());
        out.push_str(",\"state\":");
        push_json_string(&mut out, if child.running { "running" } else { "exited" });
        out.push_str(",\"exit_code\":");
        match child.exit_code {
            Some(code) => out.push_str(&code.to_string()),
            None => out.push_str("null"),
        }
        out.push_str(",\"argv\":[");
        for (i, arg) in child.argv.iter().enumerate() {
            if i != 0 {
                out.push(',');
            }
            push_json_string(&mut out, arg);
        }
        out.push_str("],\"stdout_log\":");
        push_json_string(&mut out, &generic_string(&child.stdout_log));
        out.push_str(",\"stderr_log\":");
        push_json_string(&mut out, &generic_string(&child.stderr_log));
        out.push_str(",\"artifacts\":[");
        for (i, art) in child.artifacts.iter().enumerate() {
            if i != 0 {
                out.push(',');
            }
            push_json_string(&mut out, &generic_string(art));
        }
        out.push_str("],\"selected_topics\":[");
        for (i, topic) in child.selected_topics.iter().enumerate() {
            if i != 0 {
                out.push(',');
            }
            push_json_string(&mut out, topic);
        }
        out.push_str("],\"required_topics\":[");
        for (i, topic) in child.required_topics.iter().enumerate() {
            if i != 0 {
                out.push(',');
            }
            push_json_string(&mut out, topic);
        }
        out.push_str("]}");
    }
    out.push_str("]}\n");
    out
}

fn is_regular_file(path: &Path) -> bool {
    fs::metadata(path).map(|m| m.is_file()).unwrap_or(false)
}

/// Rotated segments and detected events are only known once the worker stops.
fn declare_dds_outputs(session_dir: &Path, artifacts: &mut Vec<PathBuf>) {
    let segments = Path::new("dds").join("segments");
    if let Ok(entries) = fs::read_dir(session_dir.join(&segments)) {
        let mut names: Vec<String> = entries
            .filter_map(|e| e.ok()?.file_name().into_string().ok())
            .filter(|name| name.ends_with(".mcap"))
            .collect();
        names.sort();
        artifacts.extend(names.into_iter().map(|name| segments.join(name)));
    }
    let events = PathBuf::from("events.jsonl");
    let has_events = fs::metadata(session_dir.join(&events)).map(|m| m.len() > 0).unwrap_or(false);
    if has_events && !artifacts.contains(&events) {
        artifacts.push(events);
    }
}

pub fn write_manifest(status: &mut RecordingStatus) -> RecResult<()> {
    if matches!(
        status.state,
        RecordingState::Completed | RecordingState::Failed
    ) {
        for child in &mut status.children {
            if status.state == RecordingState::Failed {
                for artifact in &mut child.artifacts {
                    let final_artifact = status.session_directory.join(&*artifact);
                    let mut partial_os = artifact.as_os_str().to_os_string();
                    partial_os.push(".tmp");
                    let partial = PathBuf::from(partial_os);
                    if !is_regular_file(&final_artifact)
                        && is_regular_file(&status.session_directory.join(&partial))
                    {
                        *artifact = partial;
                    }
                }
                child
                    .artifacts
                    .retain(|art| is_regular_file(&status.session_directory.join(art)));
            }
            let logs = [child.stdout_log.clone(), child.stderr_log.clone()];
            for log in logs {
                if !log.as_os_str().is_empty()
                    && is_regular_file(&status.session_directory.join(&log))
                    && !child.artifacts.iter().any(|a| a == &log)
                {
                    child.artifacts.push(log);
                }
            }
        }
    }

    let final_path = status.session_directory.join("session.json");
    let temporary_path = status.session_directory.join("session.json.tmp");
    let content = format_manifest_json(status);

    let mut file = File::create(&temporary_path).map_err(|e| {
        RecError::runtime(format!(
            "failed to open recording manifest temporary file: {e}"
        ))
    })?;
    file.write_all(content.as_bytes())
        .map_err(|_| RecError::runtime("failed to write recording manifest"))?;
    file.flush()
        .map_err(|_| RecError::runtime("failed to flush recording manifest"))?;
    file.sync_data()
        .map_err(|_| RecError::runtime("failed to sync recording manifest"))?;
    drop(file);

    replace_file_durable(&temporary_path, &final_path)
        .map_err(|e| RecError::runtime(format!("failed to promote recording manifest: {e}")))?;
    Ok(())
}

pub struct RecordingManager<F: RecordingProcessFactory, P: RecordingStorageProbe> {
    process_factory: F,
    storage_probe: P,
    storage_probe_interval: Duration,
    next_storage_probe_at: Instant,
    storage_directory: PathBuf,
    current: RecordingStatus,
    processes: Vec<Box<dyn RecordingProcess>>,
    session_lock: Option<File>,
}

impl<F: RecordingProcessFactory, P: RecordingStorageProbe> RecordingManager<F, P> {
    pub fn new(
        process_factory: F,
        storage_probe: P,
        storage_probe_interval_ms: i64,
    ) -> RecResult<Self> {
        if storage_probe_interval_ms < 0 {
            return Err(RecError::invalid_arg(
                "recording storage probe interval must not be negative",
            ));
        }
        Ok(Self {
            process_factory,
            storage_probe,
            storage_probe_interval: Duration::from_millis(storage_probe_interval_ms as u64),
            next_storage_probe_at: Instant::now(),
            storage_directory: PathBuf::new(),
            current: RecordingStatus::default(),
            processes: Vec::new(),
            session_lock: None,
        })
    }

    pub fn start(&mut self, spec: &RecordingSpec) -> RecResult<RecordingStatus> {
        if self.current.state != RecordingState::Idle {
            return Err(RecError::logic("recording manager already owns a session"));
        }
        validate_spec(spec)?;
        if spec.session_directory.exists() {
            return Err(RecError::runtime(format!(
                "recording session directory already exists: {}",
                spec.session_directory.display()
            )));
        }

        let parent = spec
            .session_directory
            .parent()
            .unwrap_or(Path::new(""))
            .to_path_buf();
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(&parent).map_err(|e| {
                RecError::runtime(format!("failed to create recording parent directory: {e}"))
            })?;
        }
        let storage_dir = if parent.as_os_str().is_empty() {
            PathBuf::from(".")
        } else {
            parent.clone()
        };
        let available_bytes = self.storage_probe.available_bytes(&storage_dir)?;
        if available_bytes < spec.minimum_free_bytes {
            return Err(RecError::runtime(format!(
                "insufficient recording storage: required={} available={}",
                spec.minimum_free_bytes, available_bytes
            )));
        }

        fs::create_dir(&spec.session_directory)
            .map_err(|_| RecError::runtime("failed to create recording session directory"))?;
        fs::create_dir(spec.session_directory.join("logs"))
            .map_err(|e| RecError::runtime(format!("failed to create logs directory: {e}")))?;
        durable_sync_directory(&spec.session_directory).map_err(|e| {
            RecError::runtime(format!("failed to sync recording directory: {e}"))
        })?;
        durable_sync_directory(&parent).map_err(|e| {
            RecError::runtime(format!("failed to sync recording directory: {e}"))
        })?;

        let lock_path = spec.session_directory.join(MANAGER_LOCK_FILE);
        let lock_file = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .open(&lock_path)
            .map_err(|e| RecError::runtime(format!("failed to create session lock: {e}")))?;
        lock_file
            .try_lock()
            .map_err(|e| RecError::runtime(format!("failed to lock recording session: {e}")))?;
        self.session_lock = Some(lock_file);

        self.current.session_id = spec.session_id.clone();
        self.storage_directory = storage_dir;
        self.current.session_directory = spec.session_directory.clone();
        self.current.context = spec.context.clone();
        self.current.manager_process_id = std::process::id() as i64;
        self.current.manager_boot_id = host_boot_id();
        self.current.minimum_free_bytes = spec.minimum_free_bytes;
        self.current.available_bytes_at_start = available_bytes;
        self.current.state = RecordingState::Preparing;
        self.current.created_at_unix_ns = unix_time_ns();
        self.current.children.reserve(spec.children.len());
        write_manifest(&mut self.current)?;

        let spawn_result = (|| -> RecResult<()> {
            for child_spec in &spec.children {
                let stdout_relative =
                    PathBuf::from("logs").join(format!("{}.stdout.log", child_spec.name));
                let stderr_relative =
                    PathBuf::from("logs").join(format!("{}.stderr.log", child_spec.name));
                let proc_spec = RecordingProcessSpec {
                    name: child_spec.name.clone(),
                    argv: child_spec.argv.clone(),
                    working_directory: spec.session_directory.clone(),
                    stdout_log: spec.session_directory.join(&stdout_relative),
                    stderr_log: spec.session_directory.join(&stderr_relative),
                };
                let mut process = self.process_factory.start(&proc_spec)?;
                let snap = process.snapshot()?;
                if child_spec.required && !snap.running {
                    return Err(RecError::runtime(format!(
                        "recording child did not remain running: {}",
                        child_spec.name
                    )));
                }
                self.current.children.push(RecordingChildStatus {
                    name: child_spec.name.clone(),
                    required: child_spec.required,
                    process_id: snap.process_id,
                    running: snap.running,
                    exit_code: snap.exit_code,
                    argv: child_spec.argv.clone(),
                    stdout_log: stdout_relative,
                    stderr_log: stderr_relative,
                    artifacts: child_spec.artifacts.clone(),
                    selected_topics: child_spec.selected_topics.clone(),
                    required_topics: child_spec.required_topics.clone(),
                });
                self.processes.push(process);
            }
            self.current.started_at_unix_ns = unix_time_ns();
            self.current.state = RecordingState::Recording;
            self.next_storage_probe_at = Instant::now() + self.storage_probe_interval;
            write_manifest(&mut self.current)?;
            Ok(())
        })();

        match spawn_result {
            Ok(()) => Ok(self.current.clone()),
            Err(err) => {
                self.fail_started_children(err.message());
                Err(err)
            }
        }
    }

    pub fn status(&mut self) -> RecResult<RecordingStatus> {
        let mut failed_required_child: Option<usize> = None;
        let mut changed = false;
        for index in 0..self.processes.len() {
            let snap = self.processes[index].snapshot()?;
            let child = &mut self.current.children[index];
            changed = changed
                || child.process_id != snap.process_id
                || child.running != snap.running
                || child.exit_code != snap.exit_code;
            child.process_id = snap.process_id;
            child.running = snap.running;
            child.exit_code = snap.exit_code;
            if self.current.state == RecordingState::Recording && child.required && !snap.running {
                failed_required_child = Some(index);
                break;
            }
        }

        if let Some(failed_idx) = failed_required_child {
            self.fail_unexpected_exit(failed_idx)?;
        } else if let Some(storage_failure) = self.runtime_storage_failure() {
            return self.stop_with_failure(RUNTIME_FAILURE_GRACE_PERIOD, storage_failure);
        } else if changed {
            write_manifest(&mut self.current)?;
        }
        Ok(self.current.clone())
    }

    pub fn stop(&mut self, grace_period_ms: i64) -> RecResult<RecordingStatus> {
        if grace_period_ms < 0 {
            return Err(RecError::invalid_arg(
                "recording stop grace period must not be negative",
            ));
        }
        self.stop_with_failure(
            Duration::from_millis(grace_period_ms as u64),
            String::new(),
        )
    }

    fn stop_with_failure(
        &mut self,
        grace_period: Duration,
        terminal_failure: String,
    ) -> RecResult<RecordingStatus> {
        if matches!(
            self.current.state,
            RecordingState::Idle | RecordingState::Completed | RecordingState::Failed
        ) {
            return Ok(self.current.clone());
        }

        self.current.state = RecordingState::Stopping;
        write_manifest(&mut self.current)?;

        let preserve_terminal_failure = !terminal_failure.is_empty();
        let mut required_failed = preserve_terminal_failure;
        let mut error = terminal_failure;

        for index in (0..self.processes.len()).rev() {
            if let Err(stop_err) = self.processes[index].request_stop() {
                if self.current.children[index].required {
                    required_failed = true;
                    if error.is_empty() {
                        error = format!(
                            "failed to stop required recorder {}: {}",
                            self.current.children[index].name,
                            stop_err.message()
                        );
                    }
                }
            }
        }

        let deadline = Instant::now() + grace_period;
        for index in 0..self.processes.len() {
            let now = Instant::now();
            let remaining = deadline.saturating_duration_since(now);
            match self.processes[index].wait(remaining) {
                Ok(exit_code) => {
                    self.current.children[index].running = false;
                    self.current.children[index].exit_code = Some(exit_code);
                    if self.current.children[index].required && exit_code != 0 {
                        required_failed = true;
                        if !preserve_terminal_failure || error.is_empty() {
                            error = format!(
                                "required recorder exited with code {}: {}",
                                exit_code, self.current.children[index].name
                            );
                        }
                    }
                }
                Err(wait_err) => {
                    self.current.children[index].running = false;
                    required_failed = required_failed || self.current.children[index].required;
                    if error.is_empty() {
                        error = wait_err.message().to_string();
                    }
                }
            }
        }

        let session_dir = self.current.session_directory.clone();
        let canonical_session_dir =
            weakly_canonical(&session_dir).unwrap_or_else(|_| session_dir.clone());

        for child in &mut self.current.children {
            if child.name == "dds" {
                declare_dds_outputs(&session_dir, &mut child.artifacts);
            }
            if matches!(child.name.as_str(), "camera_color" | "camera_depth") {
                let camera_index = session_dir.join(format!("{}.mcap", child.name));
                if is_regular_file(&camera_index) {
                    let expand_res = (|| -> RecResult<()> {
                        for segment in read_camera_segment_index(&camera_index)? {
                            let path =
                                resolve_camera_segment_path(&camera_index, &segment.relative_path)?;
                            let relative = lexically_relative(&path, &canonical_session_dir);
                            if !is_relative_artifact_path(&relative) {
                                return Err(RecError::runtime(
                                    "camera segment is outside its recording session",
                                ));
                            }
                            if !child.artifacts.iter().any(|a| a == &relative) {
                                child.artifacts.push(relative);
                            }
                        }
                        Ok(())
                    })();
                    if let Err(index_err) = expand_res {
                        required_failed = required_failed || child.required;
                        if error.is_empty() {
                            error = index_err.message().to_string();
                        }
                    }
                }
            }

            if !child.required {
                child
                    .artifacts
                    .retain(|art| is_regular_file(&session_dir.join(art)));
                continue;
            }
            for artifact in &child.artifacts {
                let artifact_path = session_dir.join(artifact);
                match fs::symlink_metadata(&artifact_path) {
                    Ok(meta) if meta.file_type().is_file() => {
                        if meta.len() == 0 {
                            required_failed = true;
                            if !preserve_terminal_failure || error.is_empty() {
                                error = format!(
                                    "required recording artifact is empty: {}",
                                    generic_string(artifact)
                                );
                            }
                        }
                    }
                    _ => {
                        required_failed = true;
                        if !preserve_terminal_failure || error.is_empty() {
                            error = format!(
                                "required recording artifact is missing or not a regular file: {}",
                                generic_string(artifact)
                            );
                        }
                    }
                }
            }
        }

        self.current.ended_at_unix_ns = unix_time_ns();
        self.current.error = error;
        self.current.state = if required_failed {
            RecordingState::Failed
        } else {
            RecordingState::Completed
        };
        write_manifest(&mut self.current)?;
        self.session_lock = None;
        let _ = fs::remove_file(session_dir.join(MANAGER_LOCK_FILE));
        Ok(self.current.clone())
    }

    fn runtime_storage_failure(&mut self) -> Option<String> {
        if self.current.state != RecordingState::Recording || self.current.minimum_free_bytes == 0 {
            return None;
        }
        let now = Instant::now();
        if now < self.next_storage_probe_at {
            return None;
        }
        self.next_storage_probe_at = now + self.storage_probe_interval;
        let available_bytes = match self.storage_probe.available_bytes(&self.storage_directory) {
            Ok(bytes) => bytes,
            Err(_) => return Some("recording_storage_status_unavailable".to_string()),
        };
        if available_bytes >= self.current.minimum_free_bytes {
            return None;
        }
        Some(format!(
            "recording_storage_low: minimum_free_bytes={} available_bytes={}",
            self.current.minimum_free_bytes, available_bytes
        ))
    }

    fn fail_unexpected_exit(&mut self, failed_index: usize) -> RecResult<()> {
        let failed_name = self.current.children[failed_index].name.clone();
        let failed_code = self.current.children[failed_index].exit_code;

        for index in 0..self.processes.len() {
            if index == failed_index {
                continue;
            }
            let snap = self.processes[index].snapshot()?;
            let child = &mut self.current.children[index];
            child.process_id = snap.process_id;
            child.running = snap.running;
            child.exit_code = snap.exit_code;
            if snap.running {
                self.processes[index].request_stop()?;
            }
        }
        for index in 0..self.processes.len() {
            if index == failed_index || !self.current.children[index].running {
                continue;
            }
            if let Ok(code) = self.processes[index].wait(Duration::from_secs(2)) {
                self.current.children[index].exit_code = Some(code);
            }
            self.current.children[index].running = false;
        }

        self.current.state = RecordingState::Failed;
        self.current.ended_at_unix_ns = unix_time_ns();
        self.current.error = match failed_code {
            Some(code) => format!(
                "required recorder exited unexpectedly: {failed_name} (exit code {code})"
            ),
            None => format!("required recorder exited unexpectedly: {failed_name}"),
        };
        write_manifest(&mut self.current)
    }

    fn fail_started_children(&mut self, message: &str) {
        for process in self.processes.iter_mut().rev() {
            let _ = process.request_stop();
        }
        for index in 0..self.processes.len() {
            if let Ok(exit_code) = self.processes[index].wait(Duration::from_secs(2)) {
                self.current.children[index].running = false;
                self.current.children[index].exit_code = Some(exit_code);
                continue;
            }
            if let Ok(snap) = self.processes[index].snapshot() {
                self.current.children[index].process_id = snap.process_id;
                self.current.children[index].running = snap.running;
                if snap.exit_code.is_some() {
                    self.current.children[index].exit_code = snap.exit_code;
                }
            }
        }
        self.current.state = RecordingState::Failed;
        self.current.ended_at_unix_ns = unix_time_ns();
        self.current.error = message.to_string();
        let _ = write_manifest(&mut self.current);
    }
}

impl<F: RecordingProcessFactory, P: RecordingStorageProbe> Drop for RecordingManager<F, P> {
    fn drop(&mut self) {
        if matches!(
            self.current.state,
            RecordingState::Recording | RecordingState::Preparing | RecordingState::Stopping
        ) {
            let _ = self.stop_with_failure(Duration::from_secs(2), String::new());
        }
    }
}
