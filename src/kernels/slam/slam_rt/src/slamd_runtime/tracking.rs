//! Atomic snapshot writers, track-seed persistence, async map tracking, and relocalization responses.

use std::fs::{self, File};
use std::io::Write as IoWrite;
use std::path::Path;
use std::sync::atomic::Ordering;
use std::thread;
use std::time::Duration;

use lingtu_zenoh_bus::generated::messages as msg;
use serde_json::Value;

use crate::json_escape::json_escape;
use crate::types::{PointXyzit, Pose3d, SlamOutputs, SlamState};

use super::dds_convert::to_dds_pose;
use super::status_json::{pose_json, RuntimeMapTrackingStatus};
use super::{product_session_id, runtime_instance_id, snapshot_timestamp_ns, ATOMIC_FILE_SEQ};

// ============================================================================
// Atomic File & Binary Cloud Snapshot Writers
// ============================================================================

pub fn write_bytes_atomic(path: &Path, bytes: &[u8], label: &str) -> bool {
    if path.as_os_str().is_empty() {
        return false;
    }
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            if let Err(err) = fs::create_dir_all(parent) {
                eprintln!("{label} mkdir failed: {}: {err}", parent.display());
                return false;
            }
        }
    }
    let seq = ATOMIC_FILE_SEQ.fetch_add(1, Ordering::Relaxed);
    let tmp_name = format!(
        "{}.tmp.{}.{}",
        path.file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("snapshot"),
        std::process::id(),
        seq
    );
    let tmp_path = path.with_file_name(tmp_name);
    let write_res = (|| -> std::io::Result<()> {
        let mut f = File::create(&tmp_path)?;
        f.write_all(bytes)?;
        f.flush()?;
        Ok(())
    })();
    if let Err(err) = write_res {
        eprintln!("{label} write failed: {}: {err}", tmp_path.display());
        let _ = fs::remove_file(&tmp_path);
        return false;
    }
    for attempt in 0..10 {
        match fs::rename(&tmp_path, path) {
            Ok(()) => return true,
            Err(err) => {
                #[cfg(windows)]
                {
                    let _ = fs::remove_file(path);
                    if fs::rename(&tmp_path, path).is_ok() {
                        return true;
                    }
                    if attempt < 9 {
                        thread::sleep(Duration::from_millis(5));
                        continue;
                    }
                }
                #[cfg(not(windows))]
                let _ = attempt;
                eprintln!(
                    "{label} replace failed: {} -> {}: {err}",
                    tmp_path.display(),
                    path.display()
                );
                let _ = fs::remove_file(&tmp_path);
                return false;
            }
        }
    }
    let _ = fs::remove_file(&tmp_path);
    false
}

pub fn write_text_atomic(path: &str, text: &str) -> bool {
    if path.is_empty() {
        return false;
    }
    let mut buf = Vec::with_capacity(text.len() + 1);
    buf.extend_from_slice(text.as_bytes());
    buf.push(b'\n');
    write_bytes_atomic(Path::new(path), &buf, "status_json")
}

pub fn write_cloud_snapshot_atomic(
    path: &Path,
    stamp_s: f64,
    frame_id: &str,
    points: &[PointXyzit],
) -> bool {
    const COLS: u32 = 4;
    let n = points.len() as u32;
    let frame_bytes = frame_id.as_bytes();
    let mut payload = Vec::with_capacity(12 + 8 + frame_bytes.len() + (n as usize) * 16);
    payload.extend_from_slice(&n.to_le_bytes());
    payload.extend_from_slice(&COLS.to_le_bytes());
    payload.extend_from_slice(&stamp_s.to_le_bytes());
    payload.extend_from_slice(&(frame_bytes.len() as u32).to_le_bytes());
    payload.extend_from_slice(frame_bytes);
    for p in points {
        payload.extend_from_slice(&p.x.to_le_bytes());
        payload.extend_from_slice(&p.y.to_le_bytes());
        payload.extend_from_slice(&p.z.to_le_bytes());
        payload.extend_from_slice(&p.intensity.to_le_bytes());
    }
    write_bytes_atomic(path, &payload, "cloud_snapshot")
}

// ============================================================================
// Track Seed Persistence
// ============================================================================

pub fn load_track_seed(path: &str, map_path: &str) -> Option<Pose3d> {
    if path.is_empty() || map_path.is_empty() {
        return None;
    }
    let raw = fs::read_to_string(path).ok()?;
    let doc: Value = serde_json::from_str(&raw).ok()?;
    if doc.get("map_path")?.as_str()? != map_path {
        return None;
    }
    let pose_obj = doc.get("pose").unwrap_or(&doc);
    let x = pose_obj.get("x")?.as_f64()?;
    let y = pose_obj.get("y")?.as_f64()?;
    let z = pose_obj.get("z")?.as_f64()?;
    let qx = pose_obj.get("qx")?.as_f64()?;
    let qy = pose_obj.get("qy")?.as_f64()?;
    let qz = pose_obj.get("qz")?.as_f64()?;
    let qw = pose_obj.get("qw")?.as_f64()?;
    let quat_norm = (qx.hypot(qy)).hypot(qz.hypot(qw));
    if !x.is_finite()
        || !y.is_finite()
        || !z.is_finite()
        || !quat_norm.is_finite()
        || quat_norm <= 1.0e-12
    {
        return None;
    }
    let yaw = (2.0 * (qw * qz + qx * qy)).atan2(quat_norm * quat_norm - 2.0 * (qy * qy + qz * qz));
    Some(Pose3d {
        x,
        y,
        z,
        qx: 0.0,
        qy: 0.0,
        qz: (0.5 * yaw).sin(),
        qw: (0.5 * yaw).cos(),
    })
}

#[derive(Clone, Debug)]
pub(super) struct MapTrackingState {
    pub(super) enabled: bool,
    pub(super) path: String,
    pub(super) seed: Option<Pose3d>,
    pub(super) seed_explicit: bool,
    pub(super) failures: i32,
    pub(super) attempts: u64,
    pub(super) successes: u64,
    pub(super) rejections: u64,
    pub(super) waits: u64,
    pub(super) last_success_s: f64,
    pub(super) last_attempt_s: f64,
    pub(super) last_scan_s: f64,
}

impl MapTrackingState {
    pub(super) fn new(
        enabled: bool,
        map_path: String,
        explicit_pose: Option<Pose3d>,
        seed_file: &str,
    ) -> Self {
        let seed = explicit_pose.or_else(|| load_track_seed(seed_file, &map_path));
        Self {
            enabled,
            path: map_path,
            seed,
            seed_explicit: explicit_pose.is_some(),
            failures: 0,
            attempts: 0,
            successes: 0,
            rejections: 0,
            waits: 0,
            last_success_s: -1.0,
            last_attempt_s: -1.0,
            last_scan_s: -1.0,
        }
    }

    pub(super) fn reset_counters(&mut self) {
        self.failures = 0;
        self.successes = 0;
        self.last_success_s = -1.0;
        self.last_attempt_s = -1.0;
        self.last_scan_s = -1.0;
    }

    pub(super) fn attempt_due(&self, now_s: f64, period_s: f64) -> bool {
        self.enabled && (self.last_attempt_s < 0.0 || now_s - self.last_attempt_s >= period_s)
    }

    pub(super) fn reset_for_mode(
        &mut self,
        enabled: bool,
        map_path: &str,
        explicit_pose: Option<Pose3d>,
        seed_file: &str,
    ) {
        self.enabled = enabled;
        self.path = if enabled {
            map_path.to_owned()
        } else {
            String::new()
        };
        self.seed = if enabled {
            explicit_pose.or_else(|| {
                (!self.path.is_empty())
                    .then(|| load_track_seed(seed_file, &self.path))
                    .flatten()
            })
        } else {
            None
        };
        self.seed_explicit = enabled && explicit_pose.is_some();
        self.reset_counters();
    }

    pub(super) fn reset_for_track_request(
        &mut self,
        requested_map_path: &str,
        explicit_pose: Option<Pose3d>,
        seed_file: &str,
    ) {
        let target_map = if requested_map_path.is_empty() {
            self.path.as_str()
        } else {
            requested_map_path
        };
        let (seed, seed_explicit) = if explicit_pose.is_some() {
            (explicit_pose, true)
        } else if !target_map.is_empty() && target_map == self.path && self.seed.is_some() {
            (self.seed, self.seed_explicit)
        } else {
            (load_track_seed(seed_file, target_map), false)
        };
        self.enabled = true;
        self.seed = seed;
        self.seed_explicit = seed_explicit;
        if !requested_map_path.is_empty() {
            self.path = requested_map_path.to_owned();
        }
        self.reset_counters();
    }

    pub(super) fn set_loaded_map(&mut self, map_path: &str, seed_file: &str) {
        self.path = map_path.to_owned();
        self.seed = load_track_seed(seed_file, map_path);
        self.seed_explicit = false;
    }

    pub(super) fn status(&self, now_s: f64, period_s: f64, async_in_flight: bool) -> RuntimeMapTrackingStatus {
        RuntimeMapTrackingStatus {
            enabled: self.enabled,
            period_s,
            consecutive_failures: self.failures,
            attempts: self.attempts,
            successes: self.successes,
            rejections: self.rejections,
            waits: self.waits,
            last_success_age_s: if self.last_success_s > 0.0 {
                (now_s - self.last_success_s).max(0.0)
            } else {
                -1.0
            },
            async_in_flight,
        }
    }
}

pub fn save_track_seed(path: &str, map_path: &str, pose: Option<Pose3d>) {
    let Some(p) = pose else {
        return;
    };
    if path.is_empty() {
        return;
    }
    let body = format!(
        "{{\"schema_version\":\"lingtu.slam.track_seed.v1\",\"map_path\":\"{}\",\"pose\":{}}}",
        json_escape(map_path),
        pose_json(&p)
    );
    let _ = write_text_atomic(path, &body);
}

// ============================================================================
// RPC Helpers & Action Normalization
// ============================================================================

pub fn normalized_relocalization_action(action: &str) -> String {
    match action {
        "load-map" => "load_map".to_owned(),
        "relocalize" | "relocalize-saved-map" | "relocalize_saved_map" => {
            "seeded_relocalize".to_owned()
        }
        "global-relocalize" => "global_relocalize".to_owned(),
        "status" | "query-status" => "query_status".to_owned(),
        "track-against-map" => "track_against_map".to_owned(),
        "pause-mapping"
        | "resume-mapping"
        | "restore-mapping"
        | "start-mapping"
        | "start-localization"
        | "start-odometry" => action.replace('-', "_"),
        other => other.to_owned(),
    }
}

pub(super) fn is_track_against_map_input_wait(message: &str) -> bool {
    matches!(
        message,
        "registered_cloud_unavailable"
            | "registered_cloud_stale"
            | "waiting_for_scan"
            | "waiting_for_odometry"
            | "odometry_unavailable"
            | "waiting_for_elevator_exit"
            | "async_relocalization_transport_changed"
    )
}

pub(super) fn snapshot_ack(
    request: &msg::SlamMapSnapshotRequest,
    success: bool,
    message: &str,
    out: &SlamOutputs,
) -> msg::SlamMapSnapshotAck {
    let runtime_session = product_session_id();
    let product_session_id = if runtime_session.is_empty() {
        request.product_session_id.clone()
    } else {
        runtime_session
    };
    let saved_cloud = out
        .saved_map_cloud_map
        .as_deref()
        .or(out.map_cloud_map.as_deref());
    let point_count = if out.saved_map_points > 0 {
        out.saved_map_points as u64
    } else if let Some(cloud) = saved_cloud {
        cloud.points.len() as u64
    } else {
        0
    };
    let frame_id = saved_cloud
        .filter(|c| !c.frame_id.is_empty())
        .map_or_else(|| "map".to_owned(), |c| c.frame_id.clone());
    let captured_stamp_s = saved_cloud.map_or(out.stamp_s, |c| c.stamp_s);
    let observation_sequence = if success && out.saved_map_observation_sequence > 0 {
        out.saved_map_observation_sequence
    } else {
        out.observation_sequence
    };
    let captured_at_ns = snapshot_timestamp_ns(captured_stamp_s).max(0) as u64;
    let healthy = out.alive
        && out.source_epoch > 0
        && observation_sequence > 0
        && point_count > 0
        && (out.state == SlamState::Mapping
            || out.state == SlamState::Tracking
            || (out.state == SlamState::Degraded
                && out.reason == "mapping_keyframe_capacity_reached"));
    let health_message = if healthy {
        "SLAM state is healthy".to_owned()
    } else if out.reason.is_empty() {
        "SLAM snapshot identity or health is incomplete".to_owned()
    } else {
        out.reason.clone()
    };

    msg::SlamMapSnapshotAck {
        request_id: request.request_id.clone(),
        map_id: request.map_id.clone(),
        success,
        message: message.to_owned(),
        output_path: request.output_path.clone(),
        runtime_instance_id: runtime_instance_id().to_owned(),
        product_session_id,
        reset_epoch: out.source_epoch,
        observation_sequence,
        captured_at_ns,
        frame_id,
        point_count,
        state: out.state.as_str().to_owned(),
        healthy,
        health_message,
    }
}

pub(super) struct PendingMapSnapshot {
    pub(super) request_id: String,
    pub(super) map_id: String,
    pub(super) product_session_id: String,
    pub(super) output_path: String,
    pub(super) source_epoch: u64,
    pub(super) observation_sequence: u64,
    pub(super) stamp_s: f64,
    pub(super) state: SlamState,
    pub(super) reason: String,
}

pub(super) struct PendingMapLoad {
    pub(super) request: msg::RelocalizationRequest,
    pub(super) action: String,
}

impl PendingMapLoad {
    pub(super) fn owns(&self, request_id: &str) -> bool {
        !request_id.is_empty() && self.request.request_id == request_id
    }
}

/// Bounded reply cache so 200 ms client retries on Zenoh never re-execute a completed command.
#[derive(Default)]
pub(super) struct RecentRelocResponses {
    entries: std::collections::VecDeque<(String, msg::RelocalizationResponse)>,
}

impl RecentRelocResponses {
    const CAPACITY: usize = 32;

    pub(super) fn get(&self, request_id: &str) -> Option<&msg::RelocalizationResponse> {
        if request_id.is_empty() {
            return None;
        }
        self.entries
            .iter()
            .rev()
            .find(|(id, _)| id == request_id)
            .map(|(_, resp)| resp)
    }

    pub(super) fn record(&mut self, resp: &msg::RelocalizationResponse) {
        if resp.request_id.is_empty() {
            return;
        }
        if let Some((_, existing)) = self
            .entries
            .iter_mut()
            .find(|(id, _)| id == &resp.request_id)
        {
            *existing = resp.clone();
            return;
        }
        if self.entries.len() >= Self::CAPACITY {
            self.entries.pop_front();
        }
        self.entries.push_back((resp.request_id.clone(), resp.clone()));
    }
}

pub(super) fn finish_pending_snapshot(
    pending: PendingMapSnapshot,
    ok: bool,
    message: &str,
    out: &SlamOutputs,
) -> msg::SlamMapSnapshotAck {
    let mut captured = out.clone();
    captured.source_epoch = pending.source_epoch;
    captured.observation_sequence = pending.observation_sequence;
    captured.stamp_s = pending.stamp_s;
    captured.state = pending.state;
    captured.reason = pending.reason;
    let req = msg::SlamMapSnapshotRequest {
        request_id: pending.request_id,
        map_id: pending.map_id,
        product_session_id: pending.product_session_id,
        output_path: pending.output_path,
        ..msg::SlamMapSnapshotRequest::default()
    };
    snapshot_ack(&req, ok, message, &captured)
}

pub(super) fn relocalization_response(
    request: &msg::RelocalizationRequest,
    success: bool,
    message: &str,
    out: &SlamOutputs,
    track_against_map_supported: bool,
    track_against_map_enabled: bool,
    track_against_map_failures: i32,
) -> msg::RelocalizationResponse {
    let action = normalized_relocalization_action(&request.action);
    let mut engine = if !request.engine.is_empty() {
        request.engine.clone()
    } else if action == "global_relocalize" {
        "bbs3d_gicp".to_owned()
    } else if action == "seeded_relocalize" {
        "seeded_gicp".to_owned()
    } else {
        "auto".to_owned()
    };
    if success && (action == "global_relocalize" || action == "seeded_relocalize") {
        engine = if out.relocalization_engine.is_empty() {
            "unknown".to_owned()
        } else {
            out.relocalization_engine.clone()
        };
    }
    let has_map_body = out.relocalization_map_body.is_some();
    let map_body = out
        .relocalization_map_body
        .as_ref()
        .map_or_else(msg::Pose::default, to_dds_pose);
    let has_map_odom = out.map_odom_tf.is_some();
    let map_odom = out
        .map_odom_tf
        .as_ref()
        .map_or_else(msg::Pose::default, |tf| to_dds_pose(&tf.pose));

    msg::RelocalizationResponse {
        request_id: request.request_id.clone(),
        action,
        engine,
        success,
        message: message.to_owned(),
        quality: out.relocalization_quality,
        map_loaded: out.map_loaded,
        has_map_body,
        map_body,
        has_map_odom,
        map_odom,
        state: out.state.as_str().to_owned(),
        refine_backend: out.relocalization_refine_backend.clone(),
        refine_iterations: out.relocalization_refine_iterations,
        refine_inliers: out.relocalization_refine_inliers,
        refine_input_points: out.relocalization_refine_input_points,
        refine_evaluated_points: out.relocalization_refine_evaluated_points,
        refine_support_ratio: out.relocalization_refine_support_ratio,
        refine_overlap_inlier_ratio: out.relocalization_refine_overlap_inlier_ratio,
        refine_converged: out.relocalization_refine_converged,
        refine_pos_cov_trace: out.relocalization_refine_pos_cov_trace,
        track_against_map_supported,
        track_against_map_enabled,
        track_against_map_failures,
    }
}
