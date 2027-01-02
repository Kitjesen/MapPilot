//! Bounded message queue, DDS recording plans, replay safety allowlist, and IDL path resolution.

use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::sync::{Condvar, Mutex};

use crate::path_util::{lexically_normal, make_absolute, weakly_canonical, RecError, RecResult};

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RecordedMessage {
    pub wire_topic: String,
    pub log_time_ns: u64,
    pub publish_time_ns: u64,
    pub sequence: u32,
    pub payload: Vec<u8>,
}

/// Stateless byte-budget admission helper shared by Rust and C++ `BoundedMessageQueue`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct QueueAccounting {
    pub capacity_bytes: usize,
    pub queued_bytes: usize,
    pub high_watermark_bytes: usize,
    pub dropped_messages: u64,
    pub closed: bool,
}

impl QueueAccounting {
    pub fn new(capacity_bytes: usize) -> RecResult<Self> {
        if capacity_bytes == 0 {
            return Err(RecError::invalid_arg(
                "recording queue capacity must be positive",
            ));
        }
        Ok(Self {
            capacity_bytes,
            queued_bytes: 0,
            high_watermark_bytes: 0,
            dropped_messages: 0,
            closed: false,
        })
    }

    pub fn try_admit(&mut self, payload_bytes: usize) -> bool {
        if self.closed
            || payload_bytes > self.capacity_bytes
            || self.queued_bytes > self.capacity_bytes - payload_bytes
        {
            self.dropped_messages += 1;
            return false;
        }
        self.queued_bytes += payload_bytes;
        if self.queued_bytes > self.high_watermark_bytes {
            self.high_watermark_bytes = self.queued_bytes;
        }
        true
    }

    pub fn release(&mut self, payload_bytes: usize) {
        self.queued_bytes = self.queued_bytes.saturating_sub(payload_bytes);
    }
}

struct QueueState {
    accounting: QueueAccounting,
    messages: VecDeque<RecordedMessage>,
}

/// Thread-safe byte-bounded FIFO message queue with drop and high-watermark accounting.
pub struct BoundedMessageQueue {
    state: Mutex<QueueState>,
    ready: Condvar,
}

impl BoundedMessageQueue {
    pub fn new(capacity_bytes: usize) -> RecResult<Self> {
        let accounting = QueueAccounting::new(capacity_bytes)?;
        Ok(Self {
            state: Mutex::new(QueueState {
                accounting,
                messages: VecDeque::new(),
            }),
            ready: Condvar::new(),
        })
    }

    pub fn try_push(&self, message: RecordedMessage) -> bool {
        let mut guard = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if !guard.accounting.try_admit(message.payload.len()) {
            return false;
        }
        guard.messages.push_back(message);
        self.ready.notify_one();
        true
    }

    pub fn pop(&self) -> Option<RecordedMessage> {
        let mut guard = self.state.lock().unwrap_or_else(|e| e.into_inner());
        while !guard.accounting.closed && guard.messages.is_empty() {
            guard = self.ready.wait(guard).unwrap_or_else(|e| e.into_inner());
        }
        let msg = guard.messages.pop_front()?;
        guard.accounting.release(msg.payload.len());
        Some(msg)
    }

    pub fn close(&self) {
        let mut guard = self.state.lock().unwrap_or_else(|e| e.into_inner());
        guard.accounting.closed = true;
        self.ready.notify_all();
    }

    pub fn dropped_messages(&self) -> u64 {
        self.state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .accounting
            .dropped_messages
    }

    pub fn high_watermark_bytes(&self) -> usize {
        self.state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .accounting
            .high_watermark_bytes
    }

    pub fn queued_bytes(&self) -> usize {
        self.state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .accounting
            .queued_bytes
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DdsRecordingPlan {
    pub selected_topics: Vec<String>,
    pub required_topics: Vec<String>,
}

pub const RECORDING_PRESETS: &[&str] = &["generic-sensors-v1", "inspection-evidence-v1", "nav-debug-v1"];

const NAV_DEBUG_TOPICS: &[&str] = &[
    "/imu/raw",
    "/lidar/raw_frame",
    "/tf",
    "/tf_static",
    "/gnss/fix",
    "/gnss/odom",
    "/gnss/heading",
    "/gnss/status",
    "/driver/odometry",
    "/driver/control_state",
    "/robot/joint_states",
    "/slam/odometry",
    "/slam/registered_cloud",
    "/slam/localization_health",
    "/slam/localization_quality",
    "/slam/map_event",
    "/slam/relocalization/request",
    "/slam/relocalization/response",
    "/maps/state",
    "/nav/state",
    "/nav/goal/status",
    "/nav/command/request",
    "/nav/command/ack",
    "/nav/plan/request",
    "/nav/plan/result",
    "/nav/way_point",
    "/nav/global_path",
    "/nav/local_path",
    "/nav/cmd_vel",
    "/nav/operator_motion/status",
    "/nav/geofence/alert",
];

pub fn dds_recording_plan(preset: &str, explicit_topics: &[String]) -> RecResult<DdsRecordingPlan> {
    let mut plan = match preset {
        "inspection-evidence-v1" => DdsRecordingPlan {
            selected_topics: vec![
                "/imu/raw".into(),
                "/driver/odometry".into(),
                "/driver/control_state".into(),
                "/slam/odometry".into(),
                "/slam/registered_cloud".into(),
                "/nav/goal/status".into(),
                "/nav/state".into(),
                "/nav/operator_motion/status".into(),
                "/nav/global_path".into(),
                "/nav/local_path".into(),
                "/nav/cmd_vel".into(),
                "/nav/inspection/task/event".into(),
                "/nav/inspection/evidence/result".into(),
            ],
            required_topics: vec![
                "/slam/odometry".into(),
                "/driver/control_state".into(),
                "/nav/state".into(),
                "/nav/inspection/task/event".into(),
            ],
        },
        "generic-sensors-v1" => DdsRecordingPlan {
            selected_topics: vec![
                "/imu/raw".into(),
                "/lidar/raw_frame".into(),
                "/slam/odometry".into(),
                "/slam/registered_cloud".into(),
                "/gnss/fix".into(),
                "/gnss/odom".into(),
                "/gnss/heading".into(),
                "/gnss/status".into(),
            ],
            required_topics: vec!["/imu/raw".into(), "/lidar/raw_frame".into()],
        },
        // Raw estimator inputs plus the planner/driver facts needed to explain
        // a stop or failure. Nothing is required: the always-on recorder must
        // keep running while parts of the stack are down.
        "nav-debug-v1" => DdsRecordingPlan {
            selected_topics: NAV_DEBUG_TOPICS.iter().map(|t| (*t).into()).collect(),
            required_topics: Vec::new(),
        },
        _ => {
            return Err(RecError::invalid_arg(format!(
                "unknown native DDS recording preset: {preset}"
            )));
        }
    };

    if explicit_topics.is_empty() {
        return Ok(plan);
    }

    plan.selected_topics = explicit_topics.to_vec();
    if preset != "inspection-evidence-v1" {
        plan.required_topics
            .retain(|topic| explicit_topics.iter().any(|t| t == topic));
    }
    Ok(plan)
}

pub fn recording_executable_path(invocation: &Path) -> RecResult<PathBuf> {
    if let Ok(exe) = std::env::current_exe() {
        if let Ok(canon) = std::fs::canonicalize(&exe) {
            return Ok(crate::path_util::strip_windows_verbatim(canon));
        }
        return Ok(exe);
    }
    let abs = make_absolute(invocation).map_err(|e| {
        RecError::runtime(format!("failed to resolve recording executable path: {e}"))
    })?;
    Ok(weakly_canonical(&abs).unwrap_or_else(|_| lexically_normal(&abs)))
}

pub fn resolve_recording_idl(
    executable_path: &Path,
    compile_time_fallback: &Path,
) -> RecResult<PathBuf> {
    let mut candidates: Vec<PathBuf> = Vec::new();
    if let Ok(idl) = std::env::var("LINGTU_RECORDING_IDL") {
        if !idl.is_empty() {
            candidates.push(PathBuf::from(idl));
        }
    }
    if let Ok(repo) = std::env::var("LINGTU_REPO") {
        if !repo.is_empty() {
            candidates.push(
                PathBuf::from(repo)
                    .join("src")
                    .join("message")
                    .join("idl")
                    .join("messages.idl"),
            );
        }
    }
    if let Some(parent) = executable_path.parent() {
        candidates.push(
            parent
                .join("..")
                .join("..")
                .join("src")
                .join("message")
                .join("idl")
                .join("messages.idl"),
        );
    }
    candidates.push(compile_time_fallback.to_path_buf());

    let mut checked = String::new();
    for candidate in candidates {
        if candidate.as_os_str().is_empty() {
            continue;
        }
        let Ok(abs) = make_absolute(&candidate) else {
            continue;
        };
        let normalized = lexically_normal(&abs);
        if !checked.is_empty() {
            checked.push_str(", ");
        }
        checked.push_str(&normalized.to_string_lossy());
        let is_file = std::fs::metadata(&normalized)
            .map(|m| m.is_file())
            .unwrap_or(false);
        if !is_file {
            continue;
        }
        return Ok(weakly_canonical(&normalized).unwrap_or(normalized));
    }
    Err(RecError::runtime(format!(
        "could not resolve LingTu recording IDL; checked: {checked}"
    )))
}

fn canonical_topic(topic: &str) -> String {
    let stripped = if let Some(rest) = topic.strip_prefix("rt/") {
        format!("/{rest}")
    } else if topic.is_empty() || !topic.starts_with('/') {
        format!("/{topic}")
    } else {
        topic.to_string()
    };
    // Map compact Zenoh wire keys back to canonical logical topics.
    match stripped.as_str() {
        "/camera/depth" => "/camera/depth/image_raw".to_string(),
        "/camera/info" => "/camera/color/camera_info".to_string(),
        _ => stripped,
    }
}

const ALLOWED_SENSOR_REPLAY_TOPICS: &[&str] = &[
    "/tf",
    "/tf_static",
    "/lidar/raw_frame",
    "/imu/raw",
    "/driver/odometry",
    "/slam/odom_prior",
    "/slam/odometry",
    "/slam/state_at_scan",
    "/slam/registered_cloud",
    "/slam/map_observation",
    "/slam/map_cloud",
    "/gnss/fix",
    "/gnss/odom",
    "/gnss/heading",
    "/gnss/status",
    "/robot/joint_states",
    "/camera/depth/image_raw",
    "/camera/color/camera_info",
];

pub fn is_sensor_replay_topic(topic: &str) -> bool {
    let normalized = canonical_topic(topic);
    ALLOWED_SENSOR_REPLAY_TOPICS.contains(&normalized.as_str())
}

pub fn validate_replay_domain(domain_id: i32, allow_live_domain: bool) -> String {
    if !(0..=232).contains(&domain_id) {
        return "DDS replay domain must be between 0 and 232".to_string();
    }
    if domain_id == 0 && !allow_live_domain {
        return "DDS domain 0 is a live field domain; pass --allow-live-domain explicitly"
            .to_string();
    }
    String::new()
}

pub fn replay_offset_ns(
    base_log_time_ns: u64,
    message_log_time_ns: u64,
    rate: f64,
) -> RecResult<u64> {
    if !rate.is_finite() || rate <= 0.0 {
        return Err(RecError::invalid_arg(
            "replay rate must be finite and positive",
        ));
    }
    if message_log_time_ns <= base_log_time_ns {
        return Ok(0);
    }
    let delta = message_log_time_ns - base_log_time_ns;
    if rate == 1.0 {
        return Ok(delta);
    }
    let scaled = (delta as f64) / rate;
    if scaled >= (u64::MAX as f64) {
        return Ok(u64::MAX);
    }
    Ok(scaled as u64)
}
