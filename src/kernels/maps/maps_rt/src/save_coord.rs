//! Pure-Rust SaveMap coordinator (`rt/slam/map_command` <-> `rt/slam/map_event`)
//! and atomic map-commit pipeline using `lingtu_map_core_rs::{pcd, dufo, grids}`.

use std::collections::HashMap;
use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};

use lingtu_map_core_rs::common::{fast_map_with_capacity, FastHashMap, LtMapPointXyz};
use lingtu_map_core_rs::dufo::clean_static_map_with_cancel;
use lingtu_map_core_rs::dufo::{clean_static_map, CleanStaticOptions, ExternalGlassPlane};
use lingtu_map_core_rs::glass_barriers::{
    write_glass_barriers_atomic, GlassBarrierKind, GlassBarrierRecord, GLASS_BARRIERS_FILENAME,
};
use lingtu_map_core_rs::grids::{
    compute_esdf_2d_from_occupancy, fuse_traversability_2d_in_place, occupancy_to_cost_2d,
    write_esdf_npz_file, write_occupancy_npz_file, write_traversability_npz_file, LtMapGridMeta,
    LtMapTraversabilityParams,
};
use lingtu_map_core_rs::map_audit::{
    audit_and_repair_xyz, serialize_map_audit_json, write_map_audit_atomic, SceneType,
    MAP_AUDIT_FILENAME,
};
use lingtu_map_core_rs::map_polish::{fill_floor_pinholes_xyz, prune_isolated_speckles_xyz};
use lingtu_map_core_rs::pcd::{
    load_pcd_file, load_pcd_sampled_file, read_pcd_declared_point_count, validate_pcd_file,
    write_binary_xyz_pcd_file,
};
use lingtu_map_core_rs::pose_corridor::prune_floating_corridor_ghosts_xyz;
use lingtu_map_core_rs::spatial_chunks::{
    build_spatial_chunk_plan, clamp_chunk_size, DEFAULT_CHUNK_SIZE_M,
    DEFAULT_MIN_POINTS_FOR_CHUNKING,
};
use lingtu_map_core_rs::terrain_semantics::{
    write_terrain_semantics_atomic, TerrainSemanticsGrid, TERRAIN_SEMANTICS_FILENAME,
};
use lingtu_map_opt_core::cloud_io::{read_poses, sorted_point_cloud_files};
use lingtu_map_opt_core::constraints::read_constraints;
use lingtu_map_opt_core::loop_icp::LtMapOptLoopOptions;
use lingtu_map_opt_core::map as opt_map;
use lingtu_map_opt_core::pipeline::{
    assemble_pose_graph_constraints, level_keyframes_if_tilted,
    level_map_bundle_in_place_if_tilted_with_cancel, pgo_with_options_report, FloorLevelSummary,
};
use lingtu_zenoh_bus::generated::messages as msg;
use serde_json::{json, Value};

use crate::capture_bundle::{stage_capture_bundle_artifacts, CaptureBundleSnapshot};
use crate::store::{
    atomic_commit_dir, copy_capture_dir_for_work, copy_preserved_annotations, create_staging_dir,
    move_or_copy_dir, move_or_copy_file, verify_staged_map_artifacts, write_text_atomic, MapLock,
    MapStore,
};

pub const PREVIEW_MAX_POINTS: usize = 150_000;
pub const DEFAULT_SNAPSHOT_TIMEOUT_MS: u64 = 300_000;
pub const DEFAULT_SAVE_MAX_XY_M: f32 = 60.0;
pub const DEFAULT_SAVE_Z_BELOW_M: f32 = 10.0;
pub const DEFAULT_SAVE_Z_ABOVE_M: f32 = 20.0;
const SNAPSHOT_RETRY_INTERVAL_MS: u64 = 2_000;
const SNAPSHOT_RETRY_WINDOW_MS: u64 = 10_000;

static SAVE_JOB_SEQ: AtomicU64 = AtomicU64::new(1);

fn now_unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

#[derive(Clone, Debug)]
pub struct SaveCoordinatorConfig {
    pub product: String,
    pub product_session_id: String,
    pub save_patches: bool,
    pub snapshot_timeout_ms: u64,
}

impl Default for SaveCoordinatorConfig {
    fn default() -> Self {
        Self {
            product: "persistent".into(),
            product_session_id: "persistent".into(),
            save_patches: true,
            snapshot_timeout_ms: DEFAULT_SNAPSHOT_TIMEOUT_MS,
        }
    }
}

#[derive(Clone, Debug)]
pub struct SaveJob {
    pub job_id: String,
    pub request_id: String,
    pub source_job_id: String,
    pub map_id: String,
    pub product_session_id: String,
    pub state: String,
    pub phase: String,
    pub progress: f64,
    pub source_saved: bool,
    pub reason_code: String,
    pub message: String,
    pub capture_dir: PathBuf,
    pub output_path: PathBuf,
    pub auto_process: bool,
    pub scene_type: SceneType,
    pub created_at_ms: u64,
    pub updated_at_ms: u64,
    pub completed_at_ms: u64,
    pub frame_id: String,
    pub point_count: u64,
    pub content_epoch: i64,
    pub source_report: Option<Value>,
}

impl SaveJob {
    pub fn to_status_json(&self) -> Value {
        let mut obj = json!({
            "job_id": self.job_id,
            "operation_id": self.job_id,
            "request_id": self.request_id,
            "map_id": self.map_id,
            "product_session_id": self.product_session_id,
            "state": self.state,
            "phase": self.phase,
            "progress": self.progress,
            "source_saved": self.source_saved,
            "reason_code": self.reason_code,
            "message": self.message,
            "capture_dir": self.capture_dir.to_string_lossy(),
            "auto_process": self.auto_process,
            "scene_type": self.scene_type.as_str(),
            "created_at_ms": self.created_at_ms,
            "updated_at_ms": self.updated_at_ms,
            "created_at_ns": self.created_at_ms.saturating_mul(1_000_000),
            "updated_at_ns": self.updated_at_ms.saturating_mul(1_000_000),
            "frame_id": self.frame_id,
            "point_count": self.point_count,
            "content_epoch": self.content_epoch,
        });
        if self.completed_at_ms > 0 {
            obj["completed_at_ms"] = json!(self.completed_at_ms);
            obj["completed_at_ns"] = json!(self.completed_at_ms.saturating_mul(1_000_000));
        }
        if !self.source_job_id.is_empty() {
            obj["source_job_id"] = Value::String(self.source_job_id.clone());
        }
        if let Some(ref report) = self.source_report {
            obj["source_report"] = report.clone();
        }
        obj
    }
}

#[derive(Clone, Debug)]
pub struct SaveCommitWork {
    pub job_id: String,
    pub store: MapStore,
    pub map_id: String,
    pub capture_dir: PathBuf,
    pub src_pcd: PathBuf,
    pub frame_id: String,
    pub force_reoptimize: bool,
    pub clone_from_dir: Option<PathBuf>,
    pub cancel: Arc<AtomicBool>,
    pub terrain_semantics: Option<TerrainSemanticsGrid>,
    pub external_glass_planes: Vec<ExternalGlassPlane>,
    pub scene_type: SceneType,
    pub capture_bundle: Option<CaptureBundleSnapshot>,
}

/// Session-scoped deduplicated accumulator for online confirmed RGB-D glass planes
/// published by `navd` on `rt/nav/glass_planes`.
#[derive(Clone, Debug, Default)]
pub struct SessionGlassPlanes {
    planes: Vec<ExternalGlassPlane>,
}

const MAX_SESSION_GLASS_PLANES: usize = 64;

impl SessionGlassPlanes {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn clear(&mut self) {
        self.planes.clear();
    }

    pub fn snapshot(&self) -> Vec<ExternalGlassPlane> {
        self.planes.clone()
    }

    pub fn ingest_json(&mut self, bytes: &[u8]) -> usize {
        let parsed = parse_glass_planes_json(bytes);
        let mut added = 0usize;
        for plane in parsed {
            if self.upsert(plane) {
                added += 1;
            }
        }
        added
    }

    fn upsert(&mut self, cand: ExternalGlassPlane) -> bool {
        let dx = cand.p1[0] - cand.p0[0];
        let dy = cand.p1[1] - cand.p0[1];
        let len = dx.hypot(dy);
        if !(0.45..=20.0).contains(&len) || !(0.10..=3.5).contains(&(cand.z_max - cand.z_min)) {
            return false;
        }
        let (tx, ty) = (dx / len, dy / len);
        let (nx, ny) = (ty, -tx);
        for existing in &mut self.planes {
            let edx = existing.p1[0] - existing.p0[0];
            let edy = existing.p1[1] - existing.p0[1];
            let elen = edx.hypot(edy);
            if elen < 1e-6 {
                continue;
            }
            let (etx, ety) = (edx / elen, edy / elen);
            if (tx * etx + ty * ety).abs() < 0.985 {
                continue;
            }
            let mid = [0.5 * (cand.p0[0] + cand.p1[0]), 0.5 * (cand.p0[1] + cand.p1[1])];
            let emid = [
                0.5 * (existing.p0[0] + existing.p1[0]),
                0.5 * (existing.p0[1] + existing.p1[1]),
            ];
            let dist = ((mid[0] - emid[0]) * nx + (mid[1] - emid[1]) * ny).abs();
            if dist > 0.15 {
                continue;
            }
            let s0 = (cand.p0[0] - existing.p0[0]) * etx + (cand.p0[1] - existing.p0[1]) * ety;
            let s1 = (cand.p1[0] - existing.p0[0]) * etx + (cand.p1[1] - existing.p0[1]) * ety;
            let c_lo = s0.min(s1);
            let c_hi = s0.max(s1);
            if c_hi < -0.25 || c_lo > elen + 0.25 {
                continue;
            }
            if cand.z_max < existing.z_min - 0.30 || cand.z_min > existing.z_max + 0.30 {
                continue;
            }
            let lo = c_lo.min(0.0);
            let hi = c_hi.max(elen);
            let base = existing.p0;
            existing.p0 = [base[0] + lo * etx, base[1] + lo * ety];
            existing.p1 = [base[0] + hi * etx, base[1] + hi * ety];
            existing.z_min = existing.z_min.min(cand.z_min);
            existing.z_max = existing.z_max.max(cand.z_max);
            existing.is_door |= cand.is_door;
            return false;
        }
        if self.planes.len() >= MAX_SESSION_GLASS_PLANES {
            return false;
        }
        self.planes.push(cand);
        true
    }
}

pub fn parse_glass_planes_json(bytes: &[u8]) -> Vec<ExternalGlassPlane> {
    let Ok(val) = serde_json::from_slice::<Value>(bytes) else {
        return Vec::new();
    };
    let Some(arr) = val.get("planes").and_then(Value::as_array) else {
        return Vec::new();
    };
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        let Some(p0) = item.get("p0").and_then(Value::as_array) else {
            continue;
        };
        let Some(p1) = item.get("p1").and_then(Value::as_array) else {
            continue;
        };
        if p0.len() < 2 || p1.len() < 2 {
            continue;
        }
        let (Some(x0), Some(y0), Some(x1), Some(y1), Some(z_min), Some(z_max)) = (
            p0[0].as_f64(),
            p0[1].as_f64(),
            p1[0].as_f64(),
            p1[1].as_f64(),
            item.get("z_min").and_then(Value::as_f64),
            item.get("z_max").and_then(Value::as_f64),
        ) else {
            continue;
        };
        if [x0, y0, x1, y1, z_min, z_max].iter().all(|v| v.is_finite()) && z_max > z_min {
            let is_door = item
                .get("kind")
                .and_then(Value::as_str)
                .map(|k| k.trim().to_ascii_lowercase())
                .is_some_and(|k| matches!(k.as_str(), "door" | "glass_door" | "sliding_glass_door"));
            out.push(ExternalGlassPlane {
                p0: [x0, y0],
                p1: [x1, y1],
                z_min,
                z_max,
                is_door,
            });
        }
    }
    out
}

#[derive(Clone, Debug)]
pub struct SaveCommitSummary {
    pub content_epoch: i64,
    pub point_count: u64,
    pub source_report: Value,
}

pub fn run_commit_work(work: &SaveCommitWork) -> Result<SaveCommitSummary, String> {
    run_commit_work_with_progress(work, |_, _, _| {})
}

pub fn run_commit_work_with_progress<F>(
    work: &SaveCommitWork,
    mut on_phase: F,
) -> Result<SaveCommitSummary, String>
where
    F: FnMut(&str, f64, &str),
{
    if work.cancel.load(Ordering::SeqCst) {
        return Err("cancelled".into());
    }
    if let Some(ref source_dir) = work.clone_from_dir {
        on_phase("OPTIMIZE_SOURCE", 0.12, "cloning archived scan capture");
        if let Err(e) = copy_capture_dir_for_work(source_dir, &work.capture_dir) {
            let _ = fs::remove_dir_all(&work.capture_dir);
            return Err(format!("failed to clone capture dir: {e}"));
        }
        if work.cancel.load(Ordering::SeqCst) {
            let _ = fs::remove_dir_all(&work.capture_dir);
            return Err("cancelled".into());
        }
    }
    commit_captured_map_impl(
        &work.store,
        &work.map_id,
        &work.capture_dir,
        &work.src_pcd,
        &work.frame_id,
        work.force_reoptimize,
        Some(work.cancel.as_ref()),
        work.terrain_semantics.as_ref(),
        &work.external_glass_planes,
        work.scene_type,
        work.capture_bundle.as_ref(),
        DynamicFilterPolicy::from_env(),
        on_phase,
    )
}

struct PendingCapture {
    job_id: String,
    map_id: String,
    output_path: PathBuf,
    requested_at_ms: u64,
    last_sent_at_ms: u64,
    retry_count: u32,
    receipt_confirmed: bool,
    request: msg::SlamMapSnapshotRequest,
}

fn capture_dir_has_progress(output_path: &Path) -> bool {
    let Some(dir) = output_path.parent() else {
        return false;
    };
    fs::read_dir(dir)
        .ok()
        .is_some_and(|mut it| it.next().is_some())
}

pub struct SaveCoordinator {
    store: MapStore,
    config: SaveCoordinatorConfig,
    jobs: HashMap<String, SaveJob>,
    job_order: Vec<String>,
    request_to_job: HashMap<String, String>,
    pending_captures: HashMap<String, PendingCapture>,
    outbound_requests: Vec<msg::SlamMapSnapshotRequest>,
    pending_commits: Vec<SaveCommitWork>,
    job_cancels: HashMap<String, Arc<AtomicBool>>,
    next_capture_attempt: u64,
}

impl SaveCoordinator {
    pub fn new(store: MapStore, config: SaveCoordinatorConfig) -> Self {
        Self {
            store,
            config,
            jobs: HashMap::new(),
            job_order: Vec::new(),
            request_to_job: HashMap::new(),
            pending_captures: HashMap::new(),
            outbound_requests: Vec::new(),
            pending_commits: Vec::new(),
            job_cancels: HashMap::new(),
            next_capture_attempt: 0,
        }
    }

    pub fn fail_outbound_request(&mut self, request_id: &str, message: &str) {
        let Some(pending) = self.pending_captures.remove(request_id) else {
            return;
        };
        let now = now_unix_ms();
        if let Some(job) = self.jobs.get_mut(&pending.job_id) {
            if job.state == "WAITING_SNAPSHOT" {
                job.state = "FAILED".into();
                job.reason_code = "snapshot_dispatch_failed".into();
                job.message = if message.trim().is_empty() {
                    "failed to publish SLAM snapshot request".into()
                } else {
                    message.to_owned()
                };
                job.updated_at_ms = now;
                job.completed_at_ms = now;
            }
        }
    }

    pub fn expire_timed_out_snapshots(&mut self) -> usize {
        self.expire_timed_out_snapshots_at(now_unix_ms())
    }

    pub fn retry_pending_snapshots(&mut self) -> usize {
        self.retry_pending_snapshots_at(now_unix_ms())
    }

    /// Re-publishes unacknowledged snapshot requests every 2 s up to 10 s while in
    /// `WAITING_SNAPSHOT` before any ACK or capture-dir write progress is observed.
    pub fn retry_pending_snapshots_at(&mut self, now_ms: u64) -> usize {
        let mut retried = 0usize;
        for pending in self.pending_captures.values_mut() {
            if pending.receipt_confirmed {
                continue;
            }
            let Some(job) = self.jobs.get(&pending.job_id) else {
                continue;
            };
            if job.state != "WAITING_SNAPSHOT" {
                continue;
            }
            if capture_dir_has_progress(&pending.output_path) {
                pending.receipt_confirmed = true;
                continue;
            }
            let elapsed = now_ms.saturating_sub(pending.requested_at_ms);
            if elapsed <= SNAPSHOT_RETRY_WINDOW_MS
                && now_ms.saturating_sub(pending.last_sent_at_ms) >= SNAPSHOT_RETRY_INTERVAL_MS
            {
                pending.last_sent_at_ms = now_ms;
                pending.retry_count += 1;
                self.outbound_requests.push(pending.request.clone());
                retried += 1;
            }
        }
        retried
    }

    pub fn expire_timed_out_snapshots_at(&mut self, now_ms: u64) -> usize {
        let timeout_ms = self.config.snapshot_timeout_ms;
        if timeout_ms == 0 {
            return 0;
        }
        let expired_ids: Vec<String> = self
            .pending_captures
            .iter()
            .filter_map(|(req_id, pending)| {
                (now_ms.saturating_sub(pending.requested_at_ms) >= timeout_ms)
                    .then(|| req_id.clone())
            })
            .collect();
        if expired_ids.is_empty() {
            return 0;
        }
        let timeout_s = (timeout_ms / 1000).max(1);
        let mut transitioned = 0usize;
        for req_id in expired_ids {
            let Some(pending) = self.pending_captures.remove(&req_id) else {
                continue;
            };
            if let Some(job) = self.jobs.get_mut(&pending.job_id) {
                if job.state == "WAITING_SNAPSHOT" {
                    job.state = "FAILED".into();
                    job.reason_code = "snapshot_timeout".into();
                    job.message = format!("SLAM snapshot timed out after {timeout_s}s");
                    job.updated_at_ms = now_ms;
                    job.completed_at_ms = now_ms;
                    transitioned += 1;
                }
            }
        }
        transitioned
    }

    pub fn drain_outbound_requests(&mut self) -> Vec<msg::SlamMapSnapshotRequest> {
        std::mem::take(&mut self.outbound_requests)
    }

    pub fn enqueue_commit_work(&mut self, work: SaveCommitWork) {
        self.pending_commits.push(work);
    }

    pub fn drain_pending_commits(&mut self) -> Vec<SaveCommitWork> {
        std::mem::take(&mut self.pending_commits)
    }

    fn session_allowed(&self) -> bool {
        !self.config.product_session_id.is_empty()
            && matches!(
                self.config.product.as_str(),
                "" | "map" | "teleop_avoid" | "explore" | "persistent"
            )
    }

    pub fn save_map_json(
        &mut self,
        request_id: &str,
        map_id: &str,
        auto_process: bool,
    ) -> String {
        self.save_map_json_with_scene(request_id, map_id, auto_process, SceneType::Indoor)
    }

    pub fn save_map_json_with_scene(
        &mut self,
        request_id: &str,
        map_id: &str,
        auto_process: bool,
        scene_type: SceneType,
    ) -> String {
        if !self.session_allowed() {
            return save_failure(
                "save_map",
                "map_product_required",
                "SaveMap requires a mapping-capable session",
            );
        }
        if request_id.trim().is_empty() {
            return save_failure("save_map", "invalid_request", "request_id is required");
        }
        let clean_map_id = match MapStore::normalize_map_id(map_id) {
            Ok(id) => id,
            Err(e) => return save_failure("save_map", "invalid_map_name", &e),
        };
        if let Some(existing_id) = self.request_to_job.get(request_id) {
            if let Some(job) = self.jobs.get(existing_id) {
                return json!({
                    "action": "save_map",
                    "accepted": true,
                    "success": true,
                    "status": job.to_status_json(),
                })
                .to_string();
            }
        }

        let seq = SAVE_JOB_SEQ.fetch_add(1, Ordering::Relaxed);
        let now = now_unix_ms();
        let job_id = format!("save-{now}-{seq}");
        let capture_dir = self
            .store
            .root_dir()
            .join(".save_jobs")
            .join(&job_id)
            .join("capture");
        if let Err(e) = fs::create_dir_all(&capture_dir) {
            return save_failure(
                "save_map",
                "capture_dir_failed",
                &format!("failed to create capture dir: {e}"),
            );
        }
        let output_path = capture_dir.join("map.pcd");
        let job = SaveJob {
            job_id: job_id.clone(),
            request_id: request_id.to_owned(),
            source_job_id: String::new(),
            map_id: clean_map_id.clone(),
            product_session_id: self.config.product_session_id.clone(),
            state: "WAITING_SNAPSHOT".into(),
            phase: "CAPTURE".into(),
            progress: 0.08,
            source_saved: false,
            reason_code: String::new(),
            message: "waiting for SLAM snapshot".into(),
            capture_dir,
            output_path: output_path.clone(),
            auto_process,
            scene_type,
            created_at_ms: now,
            updated_at_ms: now,
            completed_at_ms: 0,
            frame_id: "map".into(),
            point_count: 0,
            content_epoch: 0,
            source_report: None,
        };
        let status = job.to_status_json();
        self.jobs.insert(job_id.clone(), job);
        self.job_order.push(job_id.clone());
        self.request_to_job
            .insert(request_id.to_owned(), job_id.clone());
        self.enqueue_snapshot_request(&job_id, &clean_map_id, &output_path, now);

        json!({
            "action": "save_map",
            "accepted": true,
            "success": true,
            "status": status,
        })
        .to_string()
    }

    fn enqueue_snapshot_request(
        &mut self,
        job_id: &str,
        map_id: &str,
        output_path: &Path,
        requested_at_ms: u64,
    ) {
        self.pending_captures
            .retain(|_, pending| pending.job_id != job_id);
        self.next_capture_attempt += 1;
        let capture_req_id = format!("{job_id}-capture-{}", self.next_capture_attempt);
        let req = msg::SlamMapSnapshotRequest {
            request_id: capture_req_id.clone(),
            map_id: map_id.to_owned(),
            product_session_id: self.config.product_session_id.clone(),
            output_path: output_path.to_string_lossy().into_owned(),
            save_patches: self.config.save_patches,
        };
        self.pending_captures.insert(
            capture_req_id,
            PendingCapture {
                job_id: job_id.to_owned(),
                map_id: map_id.to_owned(),
                output_path: output_path.to_path_buf(),
                requested_at_ms,
                last_sent_at_ms: requested_at_ms,
                retry_count: 0,
                receipt_confirmed: false,
                request: req.clone(),
            },
        );
        self.outbound_requests.push(req);
    }

    fn apply_snapshot_ack(&mut self, ack: &msg::SlamMapSnapshotAck) -> Option<String> {
        let now = now_unix_ms();
        if !ack.success && ack.message == "map_snapshot_in_progress" {
            if let Some(pending) = self.pending_captures.get_mut(&ack.request_id) {
                if pending.retry_count > 0 {
                    // Retry reached slamd while our initial snapshot is already in flight:
                    // treat as receipt confirmation and keep waiting for the completion ACK.
                    pending.receipt_confirmed = true;
                    if let Some(job) = self.jobs.get_mut(&pending.job_id) {
                        if job.state == "WAITING_SNAPSHOT" {
                            job.message = "SLAM snapshot in progress".into();
                            job.updated_at_ms = now;
                        }
                    }
                    return None;
                }
            }
        }
        let pending = self.pending_captures.remove(&ack.request_id)?;
        let job = self.jobs.get_mut(&pending.job_id)?;
        if job.state != "WAITING_SNAPSHOT" {
            return None;
        }
        if !ack.success {
            let reason = if !ack.message.is_empty() {
                ack.message.clone()
            } else if !ack.health_message.is_empty() {
                ack.health_message.clone()
            } else {
                "SLAM rejected the map snapshot request".into()
            };
            job.state = "FAILED".into();
            job.reason_code = "slam_snapshot_failed".into();
            job.message = reason;
            job.updated_at_ms = now;
            job.completed_at_ms = now;
            return None;
        }
        let ack_path = PathBuf::from(&ack.output_path);
        if ack.map_id != pending.map_id
            || ack_path != pending.output_path
            || ack.product_session_id != self.config.product_session_id
        {
            job.state = "FAILED".into();
            job.reason_code = "snapshot_ack_identity_mismatch".into();
            job.message =
                "SLAM snapshot acknowledgement does not match the requested map, path, or session"
                    .into();
            job.updated_at_ms = now;
            job.completed_at_ms = now;
            return None;
        }

        job.frame_id = if ack.frame_id.is_empty() {
            "map".into()
        } else {
            ack.frame_id.clone()
        };
        job.point_count = ack.point_count;
        job.source_saved = true;
        let should_process = job.auto_process;
        job.state = if should_process {
            "QUEUED".into()
        } else {
            "CAPTURED".into()
        };
        job.phase = if should_process {
            "VALIDATE".into()
        } else {
            "CAPTURE".into()
        };
        job.progress = 0.20;
        job.message = if should_process {
            "snapshot captured".into()
        } else {
            "source saved; ready for processing".into()
        };
        job.updated_at_ms = now;
        should_process.then(|| job.job_id.clone())
    }

    pub fn handle_snapshot_ack_async(
        &mut self,
        ack: &msg::SlamMapSnapshotAck,
    ) -> Option<SaveCommitWork> {
        let job_id = self.apply_snapshot_ack(ack)?;
        match self.begin_commit_job(&job_id) {
            Ok(work) => work,
            Err((code, msg)) => {
                let now = now_unix_ms();
                if let Some(job) = self.jobs.get_mut(&job_id) {
                    job.state = "FAILED".into();
                    job.reason_code = code;
                    job.message = msg;
                    job.updated_at_ms = now;
                    job.completed_at_ms = now;
                }
                None
            }
        }
    }

    fn has_running_job_for_map(&self, map_id: &str, exclude_job_id: &str) -> bool {
        self.jobs
            .iter()
            .any(|(id, j)| id != exclude_job_id && j.map_id == map_id && j.state == "RUNNING")
    }

    pub fn process_save_map_json(&mut self, job_id: &str) -> String {
        match self.process_job_internal(job_id) {
            Ok(status) => json!({
                "action": "process_save_map",
                "accepted": true,
                "success": true,
                "status": status,
            })
            .to_string(),
            Err((code, msg)) => save_failure("process_save_map", &code, &msg),
        }
    }

    /// Transitions a captured job into `RUNNING` and returns commit work for a background thread.
    pub fn start_process_save_map_async(&mut self, job_id: &str) -> (String, Option<SaveCommitWork>) {
        match self.begin_commit_job(job_id) {
            Ok(work) => {
                let status = self.jobs[job_id].to_status_json();
                (
                    json!({
                        "action": "process_save_map",
                        "accepted": true,
                        "success": true,
                        "status": status,
                    })
                    .to_string(),
                    work,
                )
            }
            Err((code, msg)) => (save_failure("process_save_map", &code, &msg), None),
        }
    }

    fn prepare_reoptimize_job(
        &mut self,
        job_id: &str,
        request_id: &str,
    ) -> Result<Result<(Value, SaveCommitWork), String>, String> {
        let req_id = request_id.trim();
        if req_id.is_empty()
            || !req_id
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-'))
        {
            return Err(save_failure(
                "reoptimize_save_map",
                "invalid_request",
                "request_id must contain only letters, digits, '_' or '-'",
            ));
        }
        if let Some(existing_id) = self.request_to_job.get(req_id) {
            if let Some(job) = self.jobs.get(existing_id) {
                if job.source_job_id != job_id {
                    return Err(save_failure(
                        "reoptimize_save_map",
                        "idempotency_conflict",
                        "request_id already belongs to a different SaveMap request",
                    ));
                }
                return Ok(Err(json!({
                    "action": "reoptimize_save_map",
                    "accepted": true,
                    "success": true,
                    "replayed": true,
                    "status": job.to_status_json(),
                })
                .to_string()));
            }
        }
        let Some(source) = self.jobs.get(job_id).cloned() else {
            return Err(save_failure(
                "reoptimize_save_map",
                "job_not_found",
                &format!("save job not found: {job_id}"),
            ));
        };
        if !matches!(
            source.state.as_str(),
            "SUCCEEDED" | "FAILED" | "CANCELLED" | "CAPTURED"
        ) {
            return Err(save_failure(
                "reoptimize_save_map",
                "job_not_ready",
                "wait for the current map save to finish",
            ));
        }
        if !source.source_saved {
            return Err(save_failure(
                "reoptimize_save_map",
                "source_not_acknowledged",
                "the archived map source has no acknowledged snapshot",
            ));
        }
        if !source.output_path.is_file() {
            return Err(save_failure(
                "reoptimize_save_map",
                "source_not_saved",
                "the archived map source is unavailable",
            ));
        }
        if !source.capture_dir.join("poses.txt").is_file()
            || !source.capture_dir.join("patches").is_dir()
        {
            return Err(save_failure(
                "reoptimize_save_map",
                "patch_bundle_incomplete",
                "reoptimization requires saved poses and scan patches",
            ));
        }
        if self.has_running_job_for_map(&source.map_id, "") {
            return Err(save_failure(
                "reoptimize_save_map",
                "map_write_in_progress",
                &format!("map write in progress: {}", source.map_id),
            ));
        }
        let new_capture_dir = self
            .store
            .root_dir()
            .join(".save_jobs")
            .join(req_id)
            .join("capture");
        let new_output_path = new_capture_dir.join("map.pcd");
        let now = now_unix_ms();
        let job = SaveJob {
            job_id: req_id.to_owned(),
            request_id: req_id.to_owned(),
            source_job_id: job_id.to_owned(),
            map_id: source.map_id.clone(),
            product_session_id: source.product_session_id.clone(),
            state: "QUEUED".into(),
            phase: "OPTIMIZE_SOURCE".into(),
            progress: 0.10,
            source_saved: true,
            reason_code: String::new(),
            message: "reoptimization queued".into(),
            capture_dir: new_capture_dir,
            output_path: new_output_path,
            auto_process: true,
            scene_type: source.scene_type,
            created_at_ms: now,
            updated_at_ms: now,
            completed_at_ms: 0,
            frame_id: source.frame_id.clone(),
            point_count: source.point_count,
            content_epoch: 0,
            source_report: None,
        };
        self.jobs.insert(req_id.to_owned(), job);
        self.job_order.push(req_id.to_owned());
        self.request_to_job
            .insert(req_id.to_owned(), req_id.to_owned());
        let mut work = match self.begin_commit_job(req_id) {
            Ok(Some(w)) => w,
            Ok(None) => {
                self.jobs.remove(req_id);
                self.job_order.retain(|id| id != req_id);
                self.request_to_job.remove(req_id);
                return Err(save_failure(
                    "reoptimize_save_map",
                    "invalid_job_state",
                    "reoptimization job could not start",
                ));
            }
            Err((code, msg)) => {
                self.jobs.remove(req_id);
                self.job_order.retain(|id| id != req_id);
                self.request_to_job.remove(req_id);
                return Err(save_failure("reoptimize_save_map", &code, &msg));
            }
        };
        work.clone_from_dir = Some(source.capture_dir);
        if let Some(j) = self.jobs.get_mut(req_id) {
            j.phase = "OPTIMIZE_SOURCE".into();
            j.progress = 0.10;
            j.message = "reoptimization queued".into();
        }
        let status = self.jobs[req_id].to_status_json();
        Ok(Ok((status, work)))
    }

    pub fn reoptimize_save_map_json(&mut self, job_id: &str, request_id: &str) -> String {
        let work = match self.prepare_reoptimize_job(job_id, request_id) {
            Ok(Ok((_, work))) => work,
            Ok(Err(replayed)) => return replayed,
            Err(failure) => return failure,
        };
        let commit_res = run_commit_work(&work);
        match self.finish_commit_job(&work.job_id, commit_res) {
            Ok(status) => json!({
                "action": "reoptimize_save_map",
                "accepted": true,
                "success": true,
                "replayed": false,
                "status": status,
            })
            .to_string(),
            Err((code, msg)) => save_failure("reoptimize_save_map", &code, &msg),
        }
    }

    /// Registers a reoptimization job without holding the lock across capture cloning or commit.
    pub fn start_reoptimize_save_map_async(
        &mut self,
        job_id: &str,
        request_id: &str,
    ) -> (String, Option<SaveCommitWork>) {
        match self.prepare_reoptimize_job(job_id, request_id) {
            Ok(Ok((status, work))) => (
                json!({
                    "action": "reoptimize_save_map",
                    "accepted": true,
                    "success": true,
                    "replayed": false,
                    "status": status,
                })
                .to_string(),
                Some(work),
            ),
            Ok(Err(replayed)) => (replayed, None),
            Err(failure) => (failure, None),
        }
    }

    pub fn begin_commit_job(
        &mut self,
        job_id: &str,
    ) -> Result<Option<SaveCommitWork>, (String, String)> {
        let target_map_id = {
            let job = self
                .jobs
                .get(job_id)
                .ok_or_else(|| ("job_not_found".into(), format!("save job not found: {job_id}")))?;
            if job.state == "SUCCEEDED" {
                return Ok(None);
            }
            if !matches!(job.state.as_str(), "QUEUED" | "CAPTURED" | "FAILED") {
                return Err((
                    "invalid_job_state".into(),
                    format!("save job {job_id} is in state {}", job.state),
                ));
            }
            if job.state == "FAILED" && !job.source_saved {
                return Err((
                    "source_not_acknowledged".into(),
                    format!("save job {job_id} has no acknowledged snapshot source"),
                ));
            }
            job.map_id.clone()
        };
        if self.has_running_job_for_map(&target_map_id, job_id) {
            return Err((
                "map_write_in_progress".into(),
                format!("map write in progress: {target_map_id}"),
            ));
        }
        let job = self.jobs.get_mut(job_id).unwrap();
        job.state = "RUNNING".into();
        job.phase = "VALIDATE".into();
        job.progress = 0.20;
        job.reason_code.clear();
        job.completed_at_ms = 0;
        job.source_report = None;
        job.message = "validating captured point cloud".into();
        job.updated_at_ms = now_unix_ms();
        let cancel = Arc::new(AtomicBool::new(false));
        self.job_cancels.insert(job_id.to_owned(), Arc::clone(&cancel));
        Ok(Some(SaveCommitWork {
            job_id: job_id.to_owned(),
            store: self.store.clone(),
            map_id: job.map_id.clone(),
            capture_dir: job.capture_dir.clone(),
            src_pcd: job.output_path.clone(),
            frame_id: job.frame_id.clone(),
            force_reoptimize: !job.source_job_id.is_empty(),
            clone_from_dir: None,
            cancel,
            terrain_semantics: None,
            external_glass_planes: Vec::new(),
            scene_type: job.scene_type,
            capture_bundle: None,
        }))
    }

    pub fn update_job_phase(&mut self, job_id: &str, phase: &str, progress: f64, message: &str) {
        let Some(job) = self.jobs.get_mut(job_id) else {
            return;
        };
        if job.state != "RUNNING" {
            return;
        }
        job.phase = phase.to_owned();
        if progress.is_finite() {
            job.progress = progress.clamp(0.0, 1.0);
        }
        job.message = message.to_owned();
        job.updated_at_ms = now_unix_ms();
    }

    pub fn finish_commit_job(
        &mut self,
        job_id: &str,
        commit_res: Result<SaveCommitSummary, String>,
    ) -> Result<Value, (String, String)> {
        let now = now_unix_ms();
        let cancelled_flag = self
            .job_cancels
            .remove(job_id)
            .is_some_and(|flag| flag.load(Ordering::SeqCst));
        let Some(job) = self.jobs.get_mut(job_id) else {
            return Err(("job_not_found".into(), format!("save job not found: {job_id}")));
        };
        if job.state == "CANCELLED" || (cancelled_flag && commit_res.is_err()) {
            job.state = "CANCELLED".into();
            job.reason_code = "cancelled".into();
            job.message = "cancelled".into();
            job.updated_at_ms = now;
            job.completed_at_ms = now;
            return Err(("cancelled".into(), "cancelled".into()));
        }
        let result = match commit_res {
            Ok(summary) => {
                job.state = "SUCCEEDED".into();
                job.phase = "DONE".into();
                job.progress = 1.0;
                job.reason_code.clear();
                job.message = "saved".into();
                job.content_epoch = summary.content_epoch;
                job.point_count = summary.point_count;
                job.source_report = Some(summary.source_report);
                job.updated_at_ms = now;
                job.completed_at_ms = now;
                Ok(job.to_status_json())
            }
            Err(err) => {
                job.state = "FAILED".into();
                job.reason_code = "save_commit_failed".into();
                job.message = err.clone();
                job.updated_at_ms = now;
                job.completed_at_ms = now;
                Err(("save_commit_failed".into(), err))
            }
        };
        self.prune_old_save_job_captures(2);
        result
    }

    fn prune_old_save_job_captures(&mut self, keep_terminal: usize) {
        // Never delete a source job's capture directory while an active reoptimize job clones it.
        let pinned_sources: std::collections::HashSet<String> = self
            .jobs
            .values()
            .filter(|j| {
                matches!(j.state.as_str(), "WAITING_SNAPSHOT" | "QUEUED" | "RUNNING")
                    && !j.source_job_id.is_empty()
            })
            .map(|j| j.source_job_id.clone())
            .collect();

        // Keep retryable FAILED captures (source_saved == true) intact until they exceed
        // a dedicated retry cap, and clear `source_saved` whenever a capture directory is pruned.
        let mut non_retryable: Vec<(u64, String, PathBuf)> = self
            .jobs
            .values()
            .filter(|j| {
                !pinned_sources.contains(&j.job_id)
                    && (matches!(j.state.as_str(), "SUCCEEDED" | "CANCELLED")
                        || (j.state == "FAILED" && !j.source_saved))
            })
            .map(|j| {
                (
                    j.completed_at_ms.max(j.updated_at_ms),
                    j.job_id.clone(),
                    j.capture_dir.clone(),
                )
            })
            .collect();
        non_retryable.sort_by(|a, b| b.0.cmp(&a.0));

        let mut retryable_failed: Vec<(u64, String, PathBuf)> = self
            .jobs
            .values()
            .filter(|j| {
                !pinned_sources.contains(&j.job_id) && j.state == "FAILED" && j.source_saved
            })
            .map(|j| {
                (
                    j.completed_at_ms.max(j.updated_at_ms),
                    j.job_id.clone(),
                    j.capture_dir.clone(),
                )
            })
            .collect();
        retryable_failed.sort_by(|a, b| b.0.cmp(&a.0));

        let to_prune = non_retryable
            .into_iter()
            .skip(keep_terminal)
            .chain(retryable_failed.into_iter().skip(keep_terminal.max(2)));
        for (_, job_id, capture_dir) in to_prune {
            if let Some(job_dir) = capture_dir.parent() {
                if job_dir
                    .parent()
                    .and_then(|p| p.file_name())
                    .and_then(|n| n.to_str())
                    == Some(".save_jobs")
                {
                    let _ = fs::remove_dir_all(job_dir);
                }
            }
            if let Some(job) = self.jobs.get_mut(&job_id) {
                job.source_saved = false;
            }
        }
    }

    fn process_job_internal(&mut self, job_id: &str) -> Result<Value, (String, String)> {
        let Some(work) = self.begin_commit_job(job_id)? else {
            return Ok(self.jobs[job_id].to_status_json());
        };
        let commit_res = run_commit_work(&work);
        self.finish_commit_job(job_id, commit_res)
    }

    pub fn cancel_save_map_json(&mut self, job_id: &str) -> String {
        self.pending_captures
            .retain(|_, pending| pending.job_id != job_id);
        if let Some(flag) = self.job_cancels.get(job_id) {
            flag.store(true, Ordering::SeqCst);
        }
        let Some(job) = self.jobs.get_mut(job_id) else {
            return save_failure(
                "cancel_save_map",
                "job_not_found",
                &format!("save job not found: {job_id}"),
            );
        };
        let now = now_unix_ms();
        if matches!(job.state.as_str(), "WAITING_SNAPSHOT" | "QUEUED") {
            self.job_cancels.remove(job_id);
            job.state = "CANCELLED".into();
            job.reason_code = "cancelled".into();
            job.message = "cancelled".into();
            job.updated_at_ms = now;
            job.completed_at_ms = now;
        } else if job.state == "RUNNING" {
            job.phase = "CANCEL".into();
            job.message = "cancelling".into();
            job.updated_at_ms = now;
        }
        json!({
            "action": "cancel_save_map",
            "accepted": true,
            "success": true,
            "status": job.to_status_json(),
        })
        .to_string()
    }

    pub fn retry_save_map_json(&mut self, job_id: &str) -> String {
        let (reply, work) = self.start_retry_save_map_async(job_id);
        let Some(work) = work else {
            return reply;
        };
        let commit_res = run_commit_work(&work);
        match self.finish_commit_job(&work.job_id, commit_res) {
            Ok(status) => json!({
                "action": "process_save_map",
                "accepted": true,
                "success": true,
                "status": status,
            })
            .to_string(),
            Err((code, msg)) => save_failure("process_save_map", &code, &msg),
        }
    }

    /// Retries a save job asynchronously: reuses cached capture PCD only when acknowledged or archived.
    pub fn start_retry_save_map_async(&mut self, job_id: &str) -> (String, Option<SaveCommitWork>) {
        let Some((state, map_id, output_path, can_reuse_source)) = self.jobs.get(job_id).map(|j| {
            (
                j.state.clone(),
                j.map_id.clone(),
                j.output_path.clone(),
                j.source_saved && j.output_path.is_file(),
            )
        }) else {
            return (
                save_failure(
                    "retry_save_map",
                    "job_not_found",
                    &format!("save job not found: {job_id}"),
                ),
                None,
            );
        };
        if state == "RUNNING" {
            return (
                save_failure(
                    "retry_save_map",
                    "invalid_job_state",
                    &format!("save job {job_id} is already running"),
                ),
                None,
            );
        }
        if can_reuse_source {
            if let Some(j) = self.jobs.get_mut(job_id) {
                j.state = "QUEUED".into();
                j.phase = "VALIDATE".into();
                j.progress = 0.20;
                j.completed_at_ms = 0;
                j.updated_at_ms = now_unix_ms();
            }
            return match self.begin_commit_job(job_id) {
                Ok(work) => {
                    let status = self.jobs[job_id].to_status_json();
                    (
                        json!({
                            "action": "retry_save_map",
                            "accepted": true,
                            "success": true,
                            "status": status,
                        })
                        .to_string(),
                        work,
                    )
                }
                Err((code, msg)) => (save_failure("retry_save_map", &code, &msg), None),
            };
        }
        if !self.session_allowed() {
            return (
                save_failure(
                    "retry_save_map",
                    "map_product_required",
                    "Capturing a new snapshot requires a mapping-capable session",
                ),
                None,
            );
        }
        let now = now_unix_ms();
        if let Some(j) = self.jobs.get_mut(job_id) {
            j.state = "WAITING_SNAPSHOT".into();
            j.phase = "CAPTURE".into();
            j.progress = 0.08;
            j.source_saved = false;
            j.reason_code.clear();
            j.completed_at_ms = 0;
            j.message = "retrying SLAM snapshot".into();
            j.updated_at_ms = now;
        }
        self.enqueue_snapshot_request(job_id, &map_id, &output_path, now);
        let status = self.jobs.get(job_id).unwrap().to_status_json();
        (
            json!({
                "action": "retry_save_map",
                "accepted": true,
                "success": true,
                "status": status,
            })
            .to_string(),
            None,
        )
    }

    pub fn get_status_json(&self, job_id: &str) -> String {
        let Some(job) = self.jobs.get(job_id) else {
            return save_failure(
                "get_save_map_status",
                "job_not_found",
                &format!("save job not found: {job_id}"),
            );
        };
        json!({
            "action": "get_save_map_status",
            "success": true,
            "status": job.to_status_json(),
        })
        .to_string()
    }

    pub fn list_jobs_json(&self, action: &str, limit: usize) -> String {
        let mut items = Vec::new();
        for id in self.job_order.iter().rev().take(limit.max(1)) {
            if let Some(job) = self.jobs.get(id) {
                items.push(job.to_status_json());
            }
        }
        json!({
            "action": action,
            "success": true,
            "jobs": items,
            "operations": items,
        })
        .to_string()
    }
}

fn save_failure(action: &str, reason: &str, message: &str) -> String {
    json!({
        "action": action,
        "accepted": false,
        "success": false,
        "reason_code": reason,
        "message": message,
    })
    .to_string()
}

struct PgoOutcome {
    source_dir: PathBuf,
    performed: bool,
    code: String,
    pose_count: usize,
    sequential_count: usize,
    loop_count: usize,
    floor_leveling: Option<FloorLevelSummary>,
}

impl PgoOutcome {
    fn skipped(source_dir: &Path, code: &str, pose_count: usize) -> Self {
        Self {
            source_dir: source_dir.to_path_buf(),
            performed: false,
            code: code.to_owned(),
            pose_count,
            sequential_count: 0,
            loop_count: 0,
            floor_leveling: None,
        }
    }
}

fn write_pgo_skip_report(
    dir: &Path,
    code: &str,
    message: &str,
    pose_count: usize,
    sequential_count: usize,
    loop_count: usize,
) -> Result<(), String> {
    let report = json!({
        "schema": "lingtu.map_optimization.v1",
        "success": true,
        "performed": false,
        "code": code,
        "message": message,
        "pose_count": pose_count,
        "factor_count": sequential_count + loop_count,
        "sequential_count": sequential_count,
        "loop_count": loop_count,
    });
    write_text_atomic(&dir.join("map_optimization.json"), &format!("{report}\n"))
}

fn write_synthetic_manifest(dir: &Path, patch_count: usize) -> Result<(), String> {
    let last_seq = patch_count.saturating_sub(1);
    let body = format!(
        "LINGTU_PATCH_BUNDLE_V1\ncomplete 1\ndropped_count 0\nfirst_sequence 0\nlast_sequence {last_seq}\npatch_count {patch_count}\n"
    );
    write_text_atomic(&dir.join("patch_bundle.manifest"), &body)
}

fn is_empty_poses_file(path: &Path) -> Result<bool, String> {
    let text = fs::read_to_string(path).map_err(|e| format!("failed to read poses.txt: {e}"))?;
    Ok(text.lines().all(|line| {
        let content = match line.find('#') {
            Some(pos) => &line[..pos],
            None => line,
        };
        content.trim().is_empty()
    }))
}

fn map_opt_worker_threads(default_min: usize, default_max: usize) -> usize {
    let hw = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(default_min)
        .max(1);
    std::env::var("LINGTU_MAP_OPT_THREADS")
        .ok()
        .and_then(|v| v.trim().parse::<usize>().ok())
        .filter(|&v| v > 0)
        .or_else(|| {
            std::env::var("LINGTU_MAP_THREADS")
                .ok()
                .and_then(|v| v.trim().parse::<usize>().ok())
                .filter(|&v| v > 0)
        })
        .map(|v| v.clamp(1, hw))
        .unwrap_or_else(|| hw.clamp(default_min, default_max))
}

fn try_hba_refine_online_snapshot(
    source_work: &Path,
    optimized_work: &Path,
    existing_report: &Value,
    loop_count: usize,
    allow_floor_leveling: bool,
    cancel: Option<&AtomicBool>,
) -> Option<PgoOutcome> {
    let patches_dir = source_work.join("patches");
    let poses_path = source_work.join("poses.txt");
    let mut keyframes = read_poses(&poses_path).ok()?;
    if keyframes.len() < 24 {
        return None;
    }
    if keyframes.iter().any(|kf| {
        !lingtu_map_opt_core::cloud_io::is_valid_patch_basename(&kf.patch_name)
            || !patches_dir.join(&kf.patch_name).is_file()
    }) {
        return None;
    }

    // Level tilted multi-floor indoor slabs in memory BEFORE HBA so BA tightens horizontal
    // floor planes once instead of forcing a second HBA + map.pcd write in Step 1b.
    let mut floor_leveled_in_mem: Option<FloorLevelSummary> = None;
    if allow_floor_leveling && save_env_bool("LINGTU_SAVE_AUTO_LEVEL_FLOORS", true) {
        if let Some((leveled_kfs, summary)) = level_keyframes_if_tilted(&keyframes, 1.2) {
            keyframes = leveled_kfs;
            floor_leveled_in_mem = Some(summary);
        }
    }

    let n = keyframes.len();
    let workers = map_opt_worker_threads(1, 8).min(n.max(1));
    let loaded: Vec<Result<Vec<lingtu_map_opt_core::LtMapOptPoint>, String>> = if workers <= 1 {
        keyframes
            .iter()
            .map(|kf| {
                lingtu_map_opt_core::cloud_io::read_point_cloud(&patches_dir.join(&kf.patch_name))
            })
            .collect()
    } else {
        let chunk = n.div_ceil(workers);
        let patches_ref = &patches_dir;
        std::thread::scope(|s| {
            let handles: Vec<_> = keyframes
                .chunks(chunk)
                .map(|slice| {
                    s.spawn(move || {
                        slice
                            .iter()
                            .map(|kf| {
                                lingtu_map_opt_core::cloud_io::read_point_cloud(
                                    &patches_ref.join(&kf.patch_name),
                                )
                            })
                            .collect::<Vec<_>>()
                    })
                })
                .collect();
            handles
                .into_iter()
                .flat_map(|h| h.join().unwrap())
                .collect()
        })
    };
    let mut clouds_local = Vec::with_capacity(n);
    for res in loaded {
        clouds_local.push(res.ok()?);
    }

    let mut hba_cfg = lingtu_map_opt_core::HbaConfig::default();
    if floor_leveled_in_mem.is_some() && hba_cfg.ba.gravity_prior_sigma_rad > 0.0 {
        hba_cfg.ba.gravity_prior_sigma_rad = hba_cfg.ba.gravity_prior_sigma_rad.min(0.008);
    }
    let (ba_kfs, ba_rep) =
        lingtu_map_opt_core::run_hba_with_cancel(&keyframes, &clouds_local, &hba_cfg, cancel)
            .ok()?;
    if lingtu_map_opt_core::hba_passes_safety_gate(&keyframes, &ba_kfs, &[], &ba_rep).is_err() {
        return None;
    }

    if optimized_work.exists() {
        let _ = fs::remove_dir_all(optimized_work);
    }
    let stage_res: Result<(), String> = (|| {
        let opt_patches = optimized_work.join("patches");
        fs::create_dir_all(&opt_patches)
            .map_err(|e| format!("failed to create optimized patches dir: {e}"))?;
        let pairs: Vec<(
            &[lingtu_map_opt_core::LtMapOptPoint],
            lingtu_map_opt_core::LtMapOptPose,
        )> = clouds_local
            .iter()
            .zip(ba_kfs.iter())
            .map(|(pts, kf)| (pts.as_slice(), kf.pose))
            .collect();
        lingtu_map_opt_core::cloud_io::write_transformed_clouds_pcd(
            &optimized_work.join("map.pcd"),
            &pairs,
        )?;
        lingtu_map_opt_core::cloud_io::write_poses(&optimized_work.join("poses.txt"), &ba_kfs)?;
        for kf in &ba_kfs {
            let src = patches_dir.join(&kf.patch_name);
            let dst = opt_patches.join(&kf.patch_name);
            fs::hard_link(&src, &dst)
                .or_else(|_| fs::copy(&src, &dst).map(|_| ()))
                .map_err(|e| format!("failed to stage patch {}: {e}", kf.patch_name))?;
        }
        for name in [
            "patch_bundle.manifest",
            "poses.raw.txt",
            "trajectory.raw.txt",
            "scan_origin.txt",
        ] {
            let src = source_work.join(name);
            if src.is_file() {
                let dst = optimized_work.join(name);
                fs::hard_link(&src, &dst)
                    .or_else(|_| fs::copy(&src, &dst).map(|_| ()))
                    .map_err(|e| format!("failed to stage {name}: {e}"))?;
            }
        }
        let mut report_val = existing_report.clone();
        report_val["hba"] = json!({
            "performed": true,
            "converged": ba_rep.converged,
            "iterations": ba_rep.iterations,
            "voxel_count": ba_rep.voxel_count,
            "ground_voxel_count": ba_rep.ground_voxel_count,
            "initial_plane_cost": ba_rep.initial_plane_cost,
            "final_plane_cost": ba_rep.final_plane_cost,
            "mean_plane_rmse_before_m": ba_rep.mean_plane_rmse_before_m,
            "mean_plane_rmse_after_m": ba_rep.mean_plane_rmse_after_m,
        });
        write_text_atomic(
            &optimized_work.join("map_optimization.json"),
            &format!("{report_val}\n"),
        )?;
        Ok(())
    })();
    if stage_res.is_err() {
        let _ = fs::remove_dir_all(optimized_work);
        return None;
    }

    Some(PgoOutcome {
        source_dir: optimized_work.to_path_buf(),
        performed: true,
        code: "online_graph_snapshot".into(),
        pose_count: ba_kfs.len(),
        sequential_count: ba_kfs.len().saturating_sub(1),
        loop_count,
        floor_leveling: floor_leveled_in_mem,
    })
}

fn run_pgo_stage(
    source_work: &Path,
    optimized_work: &Path,
    force_reoptimize: bool,
    allow_floor_leveling: bool,
    cancel: Option<&AtomicBool>,
) -> Result<PgoOutcome, String> {
    let patches_dir = source_work.join("patches");
    let poses_path = source_work.join("poses.txt");
    if !patches_dir.is_dir() || !poses_path.is_file() {
        if force_reoptimize {
            return Err("reoptimization requires saved poses and scan patches".into());
        }
        return Ok(PgoOutcome::skipped(source_work, "no_patch_bundle", 0));
    }

    let report_path = source_work.join("map_optimization.json");
    let existing_report = if report_path.is_file() {
        let raw = fs::read_to_string(&report_path)
            .map_err(|e| format!("failed to read map_optimization.json: {e}"))?;
        let val: Value = serde_json::from_str(&raw)
            .map_err(|e| format!("corrupt map_optimization.json: {e}"))?;
        if !val.is_object() {
            return Err("corrupt map_optimization.json: expected JSON object".into());
        }
        Some(val)
    } else {
        None
    };

    let constraints_path = source_work.join("pose_graph.constraints");
    let has_explicit_constraints = !force_reoptimize && constraints_path.is_file();
    let manifest_path = source_work.join("patch_bundle.manifest");
    let gnss_priors_path = source_work.join(lingtu_map_opt_core::GNSS_PRIORS_FILENAME);
    let has_gnss_priors = gnss_priors_path.is_file()
        && lingtu_map_opt_core::read_gnss_priors_txt(&gnss_priors_path)
            .is_ok_and(|priors| priors.len() >= 2);

    if let Some(ref rep) = existing_report {
        let backend = rep.get("backend").and_then(Value::as_str);
        let success = rep.get("success").and_then(Value::as_bool) == Some(true);
        let performed = rep.get("performed").and_then(Value::as_bool) == Some(true);
        let code = rep.get("code").and_then(Value::as_str);
        if backend == Some("lio_sam_isam2") && !force_reoptimize {
            if has_explicit_constraints || !success {
                return Err(
                    "online LIO-SAM snapshot is invalid or conflicts with offline constraints"
                        .into(),
                );
            }
            let mut bundle_complete = true;
            if manifest_path.exists() {
                let m = opt_map::read_patch_bundle_manifest(&manifest_path)
                    .map_err(|c| format!("invalid patch_bundle.manifest: {c}"))?;
                if !m.complete || m.dropped_count != 0 {
                    // Large runs (>3,000 keyframes / >600 m) stride-subsample retained patches;
                    // preserve the already-optimized online map/poses instead of failing SaveMap.
                    bundle_complete = false;
                } else if let Some(rep_poses) = rep.get("pose_count").and_then(Value::as_u64) {
                    if rep_poses as usize != m.patch_count {
                        bundle_complete = false;
                    }
                }
            }
            let pose_count = rep.get("pose_count").and_then(Value::as_u64).unwrap_or(0) as usize;
            let loop_count = rep.get("loop_count").and_then(Value::as_u64).unwrap_or(0) as usize;
            return Ok(PgoOutcome {
                source_dir: source_work.to_path_buf(),
                performed: false,
                code: if bundle_complete {
                    "online_isam2_preserved".into()
                } else {
                    "online_isam2_preserved_subsampled".into()
                },
                pose_count,
                sequential_count: 0,
                loop_count,
                floor_leveling: None,
            });
        }
        if backend == Some("online_pgo")
            && performed
            && success
            && !force_reoptimize
            && !has_explicit_constraints
        {
            let pose_count = rep.get("pose_count").and_then(Value::as_u64).unwrap_or(0) as usize;
            let loop_count = rep.get("loop_count").and_then(Value::as_u64).unwrap_or(0) as usize;
            let graph_error = rep.get("graph_error").and_then(Value::as_f64).unwrap_or(0.0);
            let max_healthy_error = (pose_count as f64 * 2.0).max(50.0);
            let healthy_online =
                graph_error.is_finite() && graph_error >= 0.0 && graph_error <= max_healthy_error;
            let mut bundle_complete = true;
            if manifest_path.exists() {
                let m = opt_map::read_patch_bundle_manifest(&manifest_path)
                    .map_err(|c| format!("invalid patch_bundle.manifest: {c}"))?;
                if !m.complete || m.dropped_count != 0 {
                    bundle_complete = false;
                } else if let Some(rep_poses) = rep.get("pose_count").and_then(Value::as_u64) {
                    if rep_poses as usize != m.patch_count {
                        bundle_complete = false;
                    }
                }
            }
            // Never short-circuit complete outdoor RTK bundles: fall through to offline
            // 6-DoF GNSS-gravity PGO + HBA + georef.json refinement.
            if healthy_online && !(has_gnss_priors && bundle_complete) {
                let has_georef = source_work
                    .join(lingtu_map_opt_core::GEOREF_FILENAME)
                    .is_file();
                if bundle_complete
                    && !has_georef
                    && save_env_bool("LINGTU_SAVE_ENABLE_HBA", true)
                {
                    if let Some(hba_outcome) = try_hba_refine_online_snapshot(
                        source_work,
                        optimized_work,
                        rep,
                        loop_count,
                        allow_floor_leveling,
                        cancel,
                    ) {
                        return Ok(hba_outcome);
                    }
                }
                return Ok(PgoOutcome {
                    source_dir: source_work.to_path_buf(),
                    performed: true,
                    code: if bundle_complete {
                        "online_graph_snapshot".into()
                    } else {
                        "online_graph_snapshot_subsampled".into()
                    },
                    pose_count,
                    sequential_count: pose_count.saturating_sub(1),
                    loop_count,
                    floor_leveling: None,
                });
            }
            // When falling through to offline PGO (exploded online graph_error or outdoor GNSS
            // bundle), reset poses.txt from raw continuous LIO inside the disposable work copy so
            // offline loop + GNSS PGO never double-counts online PGO warps.
            let raw_poses_path = source_work.join("poses.raw.txt");
            if raw_poses_path.is_file() {
                let same_len = read_poses(&raw_poses_path)
                    .ok()
                    .zip(read_poses(&poses_path).ok())
                    .is_some_and(|(raw, cur)| raw.len() == cur.len() && !raw.is_empty());
                if same_len || !healthy_online {
                    let _ = fs::copy(&raw_poses_path, &poses_path);
                }
            }
        }
        if success && performed && code == Some("optimized") && !force_reoptimize && !has_explicit_constraints {
            let pose_count = rep.get("pose_count").and_then(Value::as_u64).unwrap_or(0) as usize;
            return Ok(PgoOutcome::skipped(source_work, "already_optimized", pose_count));
        }
    }

    if manifest_path.exists() {
        let m = opt_map::read_patch_bundle_manifest(&manifest_path)
            .map_err(|c| format!("corrupt patch_bundle.manifest: {c}"))?;
        if !m.complete || m.dropped_count != 0 {
            if force_reoptimize || has_explicit_constraints {
                return Err("patch_bundle_incomplete: PGO requires a complete patch bundle".into());
            }
            write_pgo_skip_report(
                source_work,
                "patch_bundle_incomplete",
                "automatic pose graph optimization requires a complete patch bundle",
                m.patch_count,
                0,
                0,
            )?;
            return Ok(PgoOutcome::skipped(
                source_work,
                "patch_bundle_incomplete",
                m.patch_count,
            ));
        }
    }

    let patches = sorted_point_cloud_files(&patches_dir);
    if has_explicit_constraints {
        let constraints = read_constraints(&constraints_path)
            .map_err(|e| format!("invalid pose_graph.constraints: {e}"))?;
        if constraints.is_empty() {
            return Err("pose_graph.constraints contains no graph factors".into());
        }
        let keyframes = read_poses(&poses_path).map_err(|e| format!("invalid poses.txt: {e}"))?;
        if patches.len() != keyframes.len() {
            return Err(format!(
                "patch/pose count mismatch: {} patches vs {} poses",
                patches.len(),
                keyframes.len()
            ));
        }
        if !manifest_path.exists() {
            write_synthetic_manifest(source_work, keyframes.len())?;
        }
        let mut sequential_count = 0usize;
        let mut loop_count = 0usize;
        for edge in &constraints {
            if edge.to_index == edge.from_index + 1 {
                sequential_count += 1;
            } else {
                loop_count += 1;
            }
        }
        let map_files = opt_map::files(source_work, Some(optimized_work));
        let (res, floor_leveling) =
            pgo_with_options_report(&map_files, constraints, allow_floor_leveling, cancel);
        if !res.ok || !res.changed {
            return Err(format!("PGO optimization failed ({}): {}", res.code, res.message));
        }
        if !optimized_work.join("map.pcd").is_file() || !optimized_work.join("poses.txt").is_file() {
            return Err("PGO did not produce map.pcd and poses.txt".into());
        }
        return Ok(PgoOutcome {
            source_dir: optimized_work.to_path_buf(),
            performed: true,
            code: res.code,
            pose_count: res.pose_count,
            sequential_count,
            loop_count,
            floor_leveling,
        });
    }

    if patches.is_empty() && is_empty_poses_file(&poses_path)? {
        if force_reoptimize {
            return Err("reoptimization requires at least two keyframes".into());
        }
        write_pgo_skip_report(
            source_work,
            "insufficient_keyframes",
            "automatic PGO requires at least two keyframes",
            0,
            0,
            0,
        )?;
        return Ok(PgoOutcome::skipped(source_work, "insufficient_keyframes", 0));
    }

    let keyframes = read_poses(&poses_path).map_err(|e| format!("invalid poses.txt: {e}"))?;
    if patches.len() != keyframes.len() {
        return Err(format!(
            "patch/pose count mismatch: {} patches vs {} poses",
            patches.len(),
            keyframes.len()
        ));
    }
    if keyframes.len() < 2 {
        if force_reoptimize {
            return Err("reoptimization requires at least two keyframes".into());
        }
        write_pgo_skip_report(
            source_work,
            "insufficient_keyframes",
            "automatic PGO requires at least two keyframes",
            keyframes.len(),
            0,
            0,
        )?;
        return Ok(PgoOutcome::skipped(
            source_work,
            "insufficient_keyframes",
            keyframes.len(),
        ));
    }

    let map_files = opt_map::files(source_work, Some(optimized_work));
    let assembly = assemble_pose_graph_constraints(&map_files, &LtMapOptLoopOptions::default());
    if !assembly.ready && !(has_gnss_priors && keyframes.len() >= 2) {
        if assembly.evidence_insufficient && !force_reoptimize {
            write_pgo_skip_report(
                source_work,
                &assembly.code,
                &assembly.message,
                assembly.pose_count,
                assembly.sequential_count,
                assembly.loop_count,
            )?;
            return Ok(PgoOutcome {
                source_dir: source_work.to_path_buf(),
                performed: false,
                code: assembly.code,
                pose_count: assembly.pose_count,
                sequential_count: assembly.sequential_count,
                loop_count: assembly.loop_count,
                floor_leveling: None,
            });
        }
        return Err(format!(
            "PGO constraint assembly failed ({}): {}",
            assembly.code, assembly.message
        ));
    }

    let pgo_constraints = if assembly.ready {
        assembly.constraints
    } else {
        // Open-loop outdoor map with RTK priors: prefer pure continuous LTLIO odometry
        // (`poses.raw.txt`) over `poses.txt` so unverified online loop warps do not corrupt
        // sequential edges.
        let raw_poses_path = source_work.join("poses.raw.txt");
        let odom_kfs = if raw_poses_path.is_file() {
            lingtu_map_opt_core::cloud_io::read_poses(&raw_poses_path)
                .ok()
                .filter(|raw| raw.len() == keyframes.len())
        } else {
            None
        };
        let chain = odom_kfs.as_deref().unwrap_or(&keyframes);
        let mut seq_edges = Vec::with_capacity(chain.len().saturating_sub(1));
        for i in 0..chain.len().saturating_sub(1) {
            let rel = lingtu_map_opt_core::se3::between_poses(chain[i].pose, chain[i + 1].pose);
            let mut info = [0.0_f64; 21];
            // Calibrated LTLIO sequential odometry information (sigma_rot ~= 0.18 deg/kf,
            // sigma_trans ~= 2.5 cm/kf) so GNSS priors cannot hinge-bend yaw at tunnel portals.
            info[0] = 100_000.0;
            info[6] = 100_000.0;
            info[11] = 100_000.0;
            info[15] = 1_600.0;
            info[18] = 1_600.0;
            info[20] = 1_600.0;
            seq_edges.push(lingtu_map_opt_core::LtMapOptEdge {
                from_index: i,
                to_index: i + 1,
                pose_from_to: rel,
                information_upper: info,
                ..Default::default()
            });
        }
        seq_edges
    };

    // `optimize_map` requires `patch_bundle.manifest`; synthesize one only inside the isolated work copy
    // when the capture omitted it (explicitly incomplete manifests were already honored above).
    if !manifest_path.exists() {
        write_synthetic_manifest(source_work, keyframes.len())?;
    }
    let (res, floor_leveling) =
        pgo_with_options_report(&map_files, pgo_constraints, allow_floor_leveling, cancel);
    if !res.ok || !res.changed {
        return Err(format!("PGO optimization failed ({}): {}", res.code, res.message));
    }
    if !optimized_work.join("map.pcd").is_file() || !optimized_work.join("poses.txt").is_file() {
        return Err("PGO did not produce map.pcd and poses.txt".into());
    }
    Ok(PgoOutcome {
        source_dir: optimized_work.to_path_buf(),
        performed: true,
        code: res.code,
        pose_count: res.pose_count,
        sequential_count: assembly.sequential_count,
        loop_count: assembly.loop_count,
        floor_leveling,
    })
}

fn keep_raw_clean_backup() -> bool {
    std::env::var("LINGTU_KEEP_RAW_CLEAN_BACKUP")
        .ok()
        .is_some_and(|v| matches!(v.trim().to_ascii_lowercase().as_str(), "1" | "true" | "yes"))
}

fn copy_saved_aux_artifacts(
    processed_dir: &Path,
    source_work: &Path,
    staging_dir: &Path,
    pgo_performed: bool,
    keep_clean_backup: bool,
) -> Result<(), String> {
    // Both `processed_dir` and `source_work` live inside the disposable `work_guard` directory,
    // so same-FS rename avoids re-copying multi-hundred-MB backups and patch bundles.
    for name in [
        "poses.txt",
        "poses.raw.txt",
        "trajectory.raw.txt",
        "patch_bundle.manifest",
        "scan_origin.txt",
        "map_optimization.json",
    ] {
        let src = processed_dir.join(name);
        if src.is_file() {
            move_or_copy_file(&src, &staging_dir.join(name))?;
        }
    }

    if keep_clean_backup {
        let removed_pcd = processed_dir.join("map.removed.pcd");
        if removed_pcd.is_file() {
            move_or_copy_file(&removed_pcd, &staging_dir.join("map.removed.pcd"))?;
        }
        let before_clean = processed_dir.join("map.before_clean.pcd");
        let preclean_fallback = processed_dir.join("map.pcd.preclean");
        if before_clean.is_file() {
            move_or_copy_file(&before_clean, &staging_dir.join("map.before_clean.pcd"))?;
        } else if preclean_fallback.is_file() {
            move_or_copy_file(&preclean_fallback, &staging_dir.join("map.before_clean.pcd"))?;
        }
    }

    let patches_src = processed_dir.join("patches");
    if patches_src.is_dir() {
        move_or_copy_dir(&patches_src, &staging_dir.join("patches"))?;
    }

    for name in [
        "keyframes.timestamps.txt",
        "sam_loops.json",
        "mapping_state.yaml",
        "semantic_map.bin",
        "georef.json",
        "gnss_priors.txt",
        TERRAIN_SEMANTICS_FILENAME,
    ] {
        let dst = staging_dir.join(name);
        if dst.exists() {
            continue;
        }
        let primary = processed_dir.join(name);
        let fallback = source_work.join(name);
        if primary.is_file() {
            move_or_copy_file(&primary, &dst)?;
        } else if fallback.is_file() {
            move_or_copy_file(&fallback, &dst)?;
        }
    }

    if !pgo_performed {
        let traj = processed_dir.join("trajectory.txt");
        if traj.is_file() {
            move_or_copy_file(&traj, &staging_dir.join("trajectory.txt"))?;
        }
    } else {
        write_trajectory_from_poses(staging_dir)?;
    }
    Ok(())
}

/// Estimates canonical Manhattan display yaw (`[-45, +45]` deg), robust inner
/// 2%–98% XYZ bounds (excluding outdoor window-leak outliers), and median
/// flat-floor pose tilt for saved-map viewer framing and QA diagnostics.
fn estimate_map_orientation_json(pts: &[LtMapPointXyz], poses_path: &Path) -> Value {
    let n = pts.len();
    if n == 0 {
        return json!({
            "display_yaw_deg": 0.0,
            "robust_bounds_min": [0.0, 0.0, 0.0],
            "robust_bounds_max": [0.0, 0.0, 0.0],
        });
    }
    let step = (n / 60_000).max(1);
    let cap = (n + step - 1) / step;
    let mut xs = Vec::with_capacity(cap);
    let mut ys = Vec::with_capacity(cap);
    let mut zs = Vec::with_capacity(cap);
    for p in pts.iter().step_by(step) {
        if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
            xs.push(p.x);
            ys.push(p.y);
            zs.push(p.z);
        }
    }
    if xs.is_empty() {
        return json!({
            "display_yaw_deg": 0.0,
            "robust_bounds_min": [0.0, 0.0, 0.0],
            "robust_bounds_max": [0.0, 0.0, 0.0],
        });
    }
    xs.sort_by(|a, b| a.total_cmp(b));
    ys.sort_by(|a, b| a.total_cmp(b));
    zs.sort_by(|a, b| a.total_cmp(b));
    let m = xs.len();
    let i_lo = ((m as f64) * 0.02) as usize;
    let i_hi = (((m as f64) * 0.98) as usize).min(m - 1);
    let x_lo = xs[i_lo];
    let x_hi = xs[i_hi];
    let y_lo = ys[i_lo];
    let y_hi = ys[i_hi];
    let z_lo = zs[i_lo];
    let z_hi = zs[i_hi];

    // Single-pass 0.5 m cell 2D covariance accumulator inside robust XY bounds.
    let mut cells: FastHashMap<(i32, i32), (u32, f64, f64, f64, f64, f64)> =
        fast_map_with_capacity(8192);
    let wall_step = (n / 250_000).max(1);
    for p in pts.iter().step_by(wall_step) {
        if !p.x.is_finite() || !p.y.is_finite() {
            continue;
        }
        if p.x < x_lo || p.x > x_hi || p.y < y_lo || p.y > y_hi {
            continue;
        }
        let gx = (p.x * 2.0).floor() as i32;
        let gy = (p.y * 2.0).floor() as i32;
        let x = p.x as f64;
        let y = p.y as f64;
        let e = cells.entry((gx, gy)).or_insert((0, 0.0, 0.0, 0.0, 0.0, 0.0));
        e.0 += 1;
        e.1 += x;
        e.2 += y;
        e.3 += x * x;
        e.4 += y * y;
        e.5 += x * y;
    }

    let mut hist = [0.0_f64; 180];
    let mut hist_sum = 0.0_f64;
    for &(cnt, sx, sy, sxx, syy, sxy) in cells.values() {
        if cnt < 12 {
            continue;
        }
        let c = cnt as f64;
        let mx = sx / c;
        let my = sy / c;
        let cxx = (sxx / c - mx * mx).max(0.0);
        let cyy = (syy / c - my * my).max(0.0);
        let cxy = sxy / c - mx * my;
        let tr = cxx + cyy;
        let det = ((cxx - cyy) * (cxx - cyy) + 4.0 * cxy * cxy).max(0.0).sqrt();
        let l1 = 0.5 * (tr + det);
        let l2 = 0.5 * (tr - det);
        if l1 > 6.0 * l2.max(1e-6) {
            let ang_deg = (0.5 * (2.0 * cxy).atan2(cxx - cyy)).to_degrees().rem_euclid(90.0);
            let bin = ((ang_deg * 2.0).round() as usize) % 180;
            hist[bin] += c;
            hist_sum += c;
        }
    }

    let display_yaw_deg = if hist_sum > 0.0 {
        let mut best_bin = 0usize;
        let mut best_val = -1.0_f64;
        let weights = [1.0, 2.0, 3.0, 2.0, 1.0];
        for b in 0..180 {
            let mut sm = 0.0;
            for (k, &w) in weights.iter().enumerate() {
                let idx = (b + 180 + k - 2) % 180;
                sm += hist[idx] * w;
            }
            if sm > best_val {
                best_val = sm;
                best_bin = b;
            }
        }
        let wall_deg = (best_bin as f64) * 0.5;
        let rot = if wall_deg <= 45.0 { -wall_deg } else { 90.0 - wall_deg };
        (rot * 100.0).round() / 100.0
    } else {
        0.0
    };

    let round2 = |v: f32| ((v as f64) * 100.0).round() / 100.0;
    let mut out = json!({
        "display_yaw_deg": display_yaw_deg,
        "robust_bounds_min": [round2(x_lo), round2(y_lo), round2(z_lo)],
        "robust_bounds_max": [round2(x_hi), round2(y_hi), round2(z_hi)],
    });

    if poses_path.is_file() {
        if let Ok(kfs) = read_poses(poses_path) {
            if kfs.len() >= 5 {
                let mut tilts = Vec::with_capacity(kfs.len());
                for i in 0..kfs.len() {
                    let lo = i.saturating_sub(2);
                    let hi = (i + 2).min(kfs.len() - 1);
                    let ds = (kfs[hi].pose.x - kfs[lo].pose.x)
                        .hypot(kfs[hi].pose.y - kfs[lo].pose.y)
                        .max(0.25);
                    if (kfs[hi].pose.z - kfs[lo].pose.z).abs() / ds > 0.08 {
                        continue;
                    }
                    let p = kfs[i].pose;
                    let uz = (1.0 - 2.0 * (p.qx * p.qx + p.qy * p.qy)).clamp(-1.0, 1.0);
                    tilts.push(uz.acos().to_degrees());
                }
                if !tilts.is_empty() {
                    tilts.sort_by(|a, b| a.total_cmp(b));
                    let med = tilts[tilts.len() / 2];
                    out["median_flat_tilt_deg"] = json!((med * 100.0).round() / 100.0);
                }
            }
        }
    }
    out
}

fn write_trajectory_from_poses(dir: &Path) -> Result<(), String> {
    let poses_path = dir.join("poses.txt");
    let ts_path = dir.join("keyframes.timestamps.txt");
    if !poses_path.is_file() || !ts_path.is_file() {
        return Ok(());
    }
    let ts_raw = fs::read_to_string(&ts_path)
        .map_err(|e| format!("failed to read keyframes.timestamps.txt: {e}"))?;
    let mut stamps = HashMap::new();
    for line in ts_raw.lines() {
        let mut parts = line.split_whitespace();
        if let (Some(name), Some(stamp_tok)) = (parts.next(), parts.next()) {
            if let Ok(ts) = stamp_tok.parse::<f64>() {
                if ts.is_finite() {
                    stamps.insert(name.to_owned(), ts);
                }
            }
        }
    }
    let keyframes = read_poses(&poses_path).map_err(|e| format!("invalid poses.txt: {e}"))?;
    let mut out = String::new();
    for kf in keyframes {
        let Some(&ts) = stamps.get(&kf.patch_name) else {
            continue;
        };
        let p = kf.pose;
        out.push_str(&format!(
            "{ts:.9} {:.9} {:.9} {:.9} {:.9} {:.9} {:.9} {:.9}\n",
            p.x, p.y, p.z, p.qx, p.qy, p.qz, p.qw
        ));
    }
    if !out.is_empty() {
        write_text_atomic(&dir.join("trajectory.txt"), &out)?;
    }
    Ok(())
}

fn save_env_f32(name: &str, default: f32) -> f32 {
    std::env::var(name)
        .ok()
        .and_then(|v| v.trim().parse::<f32>().ok())
        .filter(|v| v.is_finite())
        .unwrap_or(default)
}

fn parse_env_bool(val: Option<&str>, default: bool) -> bool {
    match val {
        Some(v) => match v.trim().to_ascii_lowercase().as_str() {
            "1" | "true" | "yes" | "on" => true,
            "0" | "false" | "no" | "off" => false,
            _ => default,
        },
        None => default,
    }
}

fn save_env_bool(name: &str, default: bool) -> bool {
    parse_env_bool(std::env::var(name).ok().as_deref(), default)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct DynamicFilterPolicy {
    enabled: bool,
    required: bool,
}

impl Default for DynamicFilterPolicy {
    fn default() -> Self {
        Self {
            enabled: true,
            required: true,
        }
    }
}

impl DynamicFilterPolicy {
    fn from_env_values(enabled: Option<&str>, required: Option<&str>) -> Self {
        Self {
            enabled: parse_env_bool(enabled, true),
            required: parse_env_bool(required, true),
        }
    }

    fn from_env() -> Self {
        Self::from_env_values(
            std::env::var("LINGTU_SAVE_DYNAMIC_FILTER").ok().as_deref(),
            std::env::var("LINGTU_SAVE_DYNAMIC_FILTER_REQUIRED")
                .ok()
                .as_deref(),
        )
    }
}

fn load_trajectory_xyz(dir: &Path) -> Vec<[f64; 3]> {
    let poses_path = dir.join("poses.txt");
    if let Ok(kfs) = read_poses(&poses_path) {
        if kfs.len() >= 2 {
            return kfs
                .iter()
                .map(|kf| [kf.pose.x, kf.pose.y, kf.pose.z])
                .collect();
        }
    }
    let traj_path = dir.join("trajectory.txt");
    let Ok(text) = fs::read_to_string(&traj_path) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for line in text.lines() {
        let mut it = line.split_whitespace();
        let _ts = it.next();
        let (Some(xs), Some(ys), Some(zs)) = (it.next(), it.next(), it.next()) else {
            continue;
        };
        if let (Ok(x), Ok(y), Ok(z)) = (xs.parse::<f64>(), ys.parse::<f64>(), zs.parse::<f64>()) {
            if x.is_finite() && y.is_finite() && z.is_finite() {
                out.push([x, y, z]);
            }
        }
    }
    out
}

/// Drops points outside the XY/Z envelope around spatially decimated poses.
/// Axes with threshold <= 0.0 are disabled; missing poses or empty results keep input.
#[cfg(test)]
fn prune_points_to_trajectory_envelope(
    pts: &[LtMapPointXyz],
    poses_path: &Path,
    max_xy_m: f32,
    z_below_m: f32,
    z_above_m: f32,
) -> (Vec<LtMapPointXyz>, usize) {
    let mut out = pts.to_vec();
    let removed = prune_points_to_trajectory_envelope_in_place(
        &mut out,
        poses_path,
        max_xy_m,
        z_below_m,
        z_above_m,
    );
    (out, removed)
}

/// In-place trajectory envelope filter avoiding full-cloud copies on large maps.
pub(crate) fn prune_points_to_trajectory_envelope_in_place(
    pts: &mut Vec<LtMapPointXyz>,
    poses_path: &Path,
    max_xy_m: f32,
    z_below_m: f32,
    z_above_m: f32,
) -> usize {
    let use_xy = max_xy_m > 0.0 && max_xy_m.is_finite();
    let use_z_lo = z_below_m > 0.0 && z_below_m.is_finite();
    let use_z_hi = z_above_m > 0.0 && z_above_m.is_finite();
    if pts.is_empty() || (!use_xy && !use_z_lo && !use_z_hi) {
        return 0;
    }
    let Ok(keyframes) = read_poses(poses_path) else {
        return 0;
    };
    if keyframes.is_empty() {
        return 0;
    }
    let mut anchors: Vec<[f32; 3]> = Vec::with_capacity(keyframes.len());
    let last_idx = keyframes.len() - 1;
    for (idx, kf) in keyframes.iter().enumerate() {
        let p = [kf.pose.x as f32, kf.pose.y as f32, kf.pose.z as f32];
        let keep = idx == 0
            || idx == last_idx
            || anchors.last().is_some_and(|prev| {
                let dx = p[0] - prev[0];
                let dy = p[1] - prev[1];
                let dz = p[2] - prev[2];
                dx * dx + dy * dy + dz * dz >= 1.0
            });
        if keep {
            anchors.push(p);
        }
    }
    let max_xy_sq = max_xy_m * max_xy_m;
    // Build an O(1)-lookup 2D spatial grid CSR over trajectory anchors (`cell = max_xy_m`)
    // so each point only tests anchors in its 3x3 cell neighborhood instead of all M anchors.
    // Prefer a flat Vec<(u32, u32)> lookup table whenever the bounding box fits in <= 65_536 cells
    // (256x256 or equivalent corridor), checking the center cell (0, 0) before the 8 neighbors.
    const FLAT_MAX_CELLS: usize = 65_536;
    const NBR_OFFSETS: [(i32, i32); 9] = [
        (0, 0),
        (-1, 0),
        (1, 0),
        (0, -1),
        (0, 1),
        (-1, -1),
        (1, -1),
        (-1, 1),
        (1, 1),
    ];
    enum AnchorLookup {
        None,
        Flat {
            min_gx: i64,
            max_gx: i64,
            min_gy: i64,
            max_gy: i64,
            width: usize,
            cells: Vec<(u32, u32)>,
        },
        Sparse {
            min_gx: i64,
            max_gx: i64,
            min_gy: i64,
            max_gy: i64,
            ranges: FastHashMap<(i32, i32), (u32, u32)>,
        },
    }

    let inv_cell = if use_xy { 1.0_f32 / max_xy_m.max(1.0) } else { 0.0 };
    let mut grid_anchors: Vec<[f32; 3]> = Vec::new();
    let mut lookup = AnchorLookup::None;
    let mut z_bands: Vec<(f32, f32)> = Vec::new();
    let (mut min_az, mut max_az) = (f32::INFINITY, f32::NEG_INFINITY);
    if use_xy && anchors.len() > 16 {
        let mut keyed: Vec<((i32, i32), [f32; 3])> = anchors
            .iter()
            .map(|&p| (((p[0] * inv_cell).floor() as i32, (p[1] * inv_cell).floor() as i32), p))
            .collect();
        keyed.sort_unstable_by_key(|k| k.0);
        grid_anchors.reserve(keyed.len());
        let mut min_gx = i64::MAX;
        let mut max_gx = i64::MIN;
        let mut min_gy = i64::MAX;
        let mut max_gy = i64::MIN;
        for &((gx, gy), _) in &keyed {
            let (gx64, gy64) = (gx as i64, gy as i64);
            if gx64 < min_gx { min_gx = gx64; }
            if gx64 > max_gx { max_gx = gx64; }
            if gy64 < min_gy { min_gy = gy64; }
            if gy64 > max_gy { max_gy = gy64; }
        }
        let gw = (max_gx - min_gx + 1) as usize;
        let gh = (max_gy - min_gy + 1) as usize;
        let flat_len = gw.checked_mul(gh).filter(|&n| n <= FLAT_MAX_CELLS);
        let mut flat_cells = flat_len.map(|total| vec![(0u32, 0u32); total]);
        let mut sparse_ranges = flat_len
            .is_none()
            .then(|| fast_map_with_capacity::<(i32, i32), (u32, u32)>(keyed.len()));
        let mut i = 0usize;
        while i < keyed.len() {
            let key = keyed[i].0;
            let start = grid_anchors.len() as u32;
            while i < keyed.len() && keyed[i].0 == key {
                grid_anchors.push(keyed[i].1);
                i += 1;
            }
            let range = (start, grid_anchors.len() as u32);
            if let Some(ref mut cells) = flat_cells {
                let idx = ((key.1 as i64 - min_gy) as usize) * gw + ((key.0 as i64 - min_gx) as usize);
                cells[idx] = range;
            } else if let Some(ref mut ranges) = sparse_ranges {
                ranges.insert(key, range);
            }
        }
        lookup = if let Some(cells) = flat_cells {
            AnchorLookup::Flat { min_gx, max_gx, min_gy, max_gy, width: gw, cells }
        } else {
            AnchorLookup::Sparse {
                min_gx,
                max_gx,
                min_gy,
                max_gy,
                ranges: sparse_ranges.unwrap(),
            }
        };
    } else if !use_xy {
        if use_z_lo && use_z_hi {
            // Merge anchor Z intervals so multi-floor envelopes preserve disconnected gaps.
            let mut zs: Vec<f32> = anchors
                .iter()
                .map(|p| p[2])
                .filter(|z| z.is_finite())
                .collect();
            zs.sort_unstable_by(f32::total_cmp);
            for az in zs {
                let lo = az - z_below_m;
                let hi = az + z_above_m;
                if let Some(last) = z_bands.last_mut() {
                    if lo <= last.1 {
                        last.1 = last.1.max(hi);
                        continue;
                    }
                }
                z_bands.push((lo, hi));
            }
        } else {
            for p in &anchors {
                if p[2].is_finite() {
                    min_az = min_az.min(p[2]);
                    max_az = max_az.max(p[2]);
                }
            }
        }
    }
    let z_lo_bound = min_az - z_below_m;
    let z_hi_bound = max_az + z_above_m;

    let in_z_bands = |z: f32| -> bool {
        if z_bands.len() <= 8 {
            for &(lo, hi) in &z_bands {
                if z < lo {
                    return false;
                }
                if z <= hi {
                    return true;
                }
            }
            false
        } else {
            let idx = z_bands.partition_point(|&(_, hi)| hi < z);
            idx < z_bands.len() && z >= z_bands[idx].0
        }
    };

    let matches_anchors = |pt: &LtMapPointXyz, slice: &[[f32; 3]]| -> bool {
        for pose in slice {
            let ddx = pt.x - pose[0];
            let ddy = pt.y - pose[1];
            if ddx * ddx + ddy * ddy > max_xy_sq {
                continue;
            }
            if use_z_lo && pt.z < pose[2] - z_below_m {
                continue;
            }
            if use_z_hi && pt.z > pose[2] + z_above_m {
                continue;
            }
            return true;
        }
        false
    };

    let check_grid = |pt: &LtMapPointXyz,
                      min_gx: i64,
                      max_gx: i64,
                      min_gy: i64,
                      max_gy: i64,
                      get_range: &dyn Fn(i64, i64) -> Option<(u32, u32)>|
     -> bool {
        let gx_f = (pt.x * inv_cell).floor() as f64;
        let gy_f = (pt.y * inv_cell).floor() as f64;
        if gx_f < (min_gx - 1) as f64
            || gx_f > (max_gx + 1) as f64
            || gy_f < (min_gy - 1) as f64
            || gy_f > (max_gy + 1) as f64
        {
            return false;
        }
        let (gx, gy) = (gx_f as i64, gy_f as i64);
        for &(dx, dy) in &NBR_OFFSETS {
            let (nx, ny) = (gx + dx as i64, gy + dy as i64);
            if nx >= min_gx && nx <= max_gx && ny >= min_gy && ny <= max_gy {
                if let Some((s, e)) = get_range(nx, ny) {
                    if s < e && matches_anchors(pt, &grid_anchors[s as usize..e as usize]) {
                        return true;
                    }
                }
            }
        }
        false
    };

    // Compacts `slice` in place; if zero points pass, writes nothing so the caller's
    // original input stays intact when every point is outside the envelope.
    let compact_chunk = |slice: &mut [LtMapPointXyz]| -> usize {
        let mut w = 0usize;
        for r in 0..slice.len() {
            let pt = slice[r];
            if !(pt.x.is_finite() && pt.y.is_finite() && pt.z.is_finite()) {
                continue;
            }
            let inside = if !use_xy {
                if use_z_lo && use_z_hi {
                    in_z_bands(pt.z)
                } else if use_z_lo {
                    pt.z >= z_lo_bound
                } else {
                    pt.z <= z_hi_bound
                }
            } else {
                match &lookup {
                    AnchorLookup::Flat {
                        min_gx,
                        max_gx,
                        min_gy,
                        max_gy,
                        width,
                        cells,
                    } => check_grid(&pt, *min_gx, *max_gx, *min_gy, *max_gy, &|nx, ny| {
                        Some(cells[((ny - *min_gy) as usize) * *width + ((nx - *min_gx) as usize)])
                    }),
                    AnchorLookup::Sparse {
                        min_gx,
                        max_gx,
                        min_gy,
                        max_gy,
                        ranges,
                    } => check_grid(&pt, *min_gx, *max_gx, *min_gy, *max_gy, &|nx, ny| {
                        ranges.get(&(nx as i32, ny as i32)).copied()
                    }),
                    AnchorLookup::None => matches_anchors(&pt, &anchors),
                }
            };
            if inside {
                if w != r {
                    slice[w] = pt;
                }
                w += 1;
            }
        }
        w
    };
    let orig_len = pts.len();
    let workers = if orig_len >= 100_000 {
        map_opt_worker_threads(2, 8)
    } else {
        1
    };
    let total_kept = if workers > 1 {
        let chunk_len = orig_len.div_ceil(workers);
        let mut spans: Vec<(usize, usize)> = Vec::with_capacity(workers);
        let counts: Vec<usize> = std::thread::scope(|s| {
            let mut handles = Vec::with_capacity(workers);
            let mut rest = pts.as_mut_slice();
            let mut offset = 0usize;
            while !rest.is_empty() {
                let take = chunk_len.min(rest.len());
                let (head, tail) = rest.split_at_mut(take);
                spans.push((offset, take));
                handles.push(s.spawn(|| compact_chunk(head)));
                offset += take;
                rest = tail;
            }
            handles
                .into_iter()
                .map(|h| h.join().unwrap_or(0))
                .collect()
        });
        let total: usize = counts.iter().sum();
        if total == 0 {
            return 0;
        }
        if total < orig_len {
            let mut dst = 0usize;
            for (&(start, _), &kept_w) in spans.iter().zip(counts.iter()) {
                if kept_w > 0 && start != dst {
                    pts.copy_within(start..start + kept_w, dst);
                }
                dst += kept_w;
            }
            pts.truncate(dst);
        }
        total
    } else {
        let kept_w = compact_chunk(pts.as_mut_slice());
        if kept_w == 0 {
            return 0;
        }
        pts.truncate(kept_w);
        kept_w
    };
    orig_len - total_kept
}

fn resolve_toponav_prebuild_binary() -> Result<Option<PathBuf>, &'static str> {
    if let Ok(raw) = std::env::var("LINGTU_TOPO_PREBUILD_BIN") {
        let trimmed = raw.trim();
        if matches!(
            trimmed.to_ascii_lowercase().as_str(),
            "0" | "off" | "false" | "none" | "disabled"
        ) {
            return Err("disabled");
        }
        if !trimmed.is_empty() {
            let p = PathBuf::from(trimmed);
            return if p.is_file() {
                Ok(Some(p))
            } else {
                Err("configured_binary_missing")
            };
        }
    }
    let bin_name = format!("toponav3d_headless{}", std::env::consts::EXE_SUFFIX);
    if let Ok(exe) = std::env::current_exe() {
        if let Some(dir) = exe.parent() {
            let direct = dir.join(&bin_name);
            if direct.is_file() {
                return Ok(Some(direct));
            }
            if let Some(parent) = dir.parent() {
                let sibling = parent.join(&bin_name);
                if sibling.is_file() {
                    return Ok(Some(sibling));
                }
                let nav_ep = parent.join("nav_endpoint").join(&bin_name);
                if nav_ep.is_file() {
                    return Ok(Some(nav_ep));
                }
            }
        }
    }
    Ok(None)
}

/// Invoke sibling `toponav3d_headless --prebuild` on the staged `map.pcd` (+ sibling
/// `poses.txt`) to populate `staging_dir/.nav/` before atomic commit. Keeps `maps_rt`
/// acyclic (no crate dependency on `nav/`) and fails soft so map saving never blocks if
/// the optional planner binary is unavailable.
fn prebuild_toponav_cache(
    staging_dir: &Path,
    map_id: &str,
    frame_id: &str,
    is_cancelled: &dyn Fn() -> bool,
) -> Value {
    use std::io::Read as _;
    use std::process::{Command, Stdio};
    use std::time::{Duration, Instant};

    const PREBUILD_TIMEOUT_S: u64 = 120;
    let map_pcd = staging_dir.join("map.pcd");
    if !map_pcd.is_file() {
        return json!({ "performed": false, "skipped_reason": "missing_map_pcd" });
    }
    let bin = match resolve_toponav_prebuild_binary() {
        Ok(Some(path)) => path,
        Ok(None) => PathBuf::from(format!(
            "toponav3d_headless{}",
            std::env::consts::EXE_SUFFIX
        )),
        Err(reason) => return json!({ "performed": false, "skipped_reason": reason }),
    };

    let cache_dir = staging_dir.join(".nav");
    let mut cmd = Command::new(&bin);
    cmd.arg("--prebuild")
        .arg(&map_pcd)
        .arg("--cache-dir")
        .arg(&cache_dir)
        .arg("--map-id")
        .arg(map_id)
        .arg("--frame-id")
        .arg(frame_id)
        .arg("--force")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    if std::env::var("LINGTU_TOPO_THREADS")
        .ok()
        .is_none_or(|v| v.trim().is_empty())
    {
        cmd.env("LINGTU_TOPO_THREADS", map_opt_worker_threads(2, 4).to_string());
    }
    let mut child = match cmd.spawn() {
        Ok(c) => c,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            return json!({ "performed": false, "skipped_reason": "binary_not_found" });
        }
        Err(e) => {
            return json!({ "performed": false, "error": format!("spawn failed: {e}") });
        }
    };

    let deadline = Instant::now() + Duration::from_secs(PREBUILD_TIMEOUT_S);
    let status = loop {
        if is_cancelled() {
            let _ = child.kill();
            let _ = child.wait();
            let _ = fs::remove_dir_all(&cache_dir);
            return json!({ "performed": false, "skipped_reason": "cancelled" });
        }
        match child.try_wait() {
            Ok(Some(st)) => break st,
            Ok(None) => {
                if Instant::now() >= deadline {
                    let _ = child.kill();
                    let _ = child.wait();
                    let _ = fs::remove_dir_all(&cache_dir);
                    return json!({ "performed": false, "error": "prebuild_timeout" });
                }
                std::thread::sleep(Duration::from_millis(50));
            }
            Err(e) => {
                let _ = child.kill();
                let _ = child.wait();
                return json!({ "performed": false, "error": format!("wait failed: {e}") });
            }
        }
    };

    let mut stdout = String::new();
    if let Some(mut out) = child.stdout.take() {
        let _ = out.read_to_string(&mut stdout);
    }
    let mut stderr = String::new();
    if let Some(mut err) = child.stderr.take() {
        let _ = err.read_to_string(&mut stderr);
    }
    if !status.success() {
        let _ = fs::remove_dir_all(&cache_dir);
        let detail = if !stdout.trim().is_empty() {
            stdout.trim().to_owned()
        } else {
            stderr.trim().to_owned()
        };
        return json!({
            "performed": false,
            "exit_code": status.code(),
            "error": detail,
        });
    }
    if let Ok(parsed) = serde_json::from_str::<Value>(stdout.trim()) {
        if parsed.get("ok").and_then(Value::as_bool).unwrap_or(false) {
            return json!({
                "performed": true,
                "resolution_m": parsed.get("resolution_m"),
                "occupied_cells": parsed.get("occupied_cells"),
                "observed_surfaces": parsed.get("observed_surfaces"),
                "inferred_surfaces": parsed.get("inferred_surfaces"),
                "nodes": parsed.get("nodes"),
                "edges": parsed.get("edges"),
                "trajectory_poses": parsed.get("trajectory_poses"),
                "elapsed_ms": parsed.get("elapsed_ms"),
            });
        }
    }
    json!({
        "performed": false,
        "error": format!("unexpected prebuild output: {}", stdout.trim()),
    })
}

/// Atomically commits a captured `map.pcd` using an isolated work copy (running `lingtu_map_opt_core`
/// PGO loop-closure optimization before pure-Rust DUFOMap dynamic cleanup when `patches/` + `poses.txt`
/// exist) and a crash-safe staged directory swap into `<root>/<map_id>`.
pub fn commit_captured_map(
    store: &MapStore,
    map_id: &str,
    capture_dir: &Path,
    src_pcd: &Path,
    frame_id: &str,
) -> Result<(i64, u64), String> {
    let summary = commit_captured_map_with_cancel_and_semantics(
        store,
        map_id,
        capture_dir,
        src_pcd,
        frame_id,
        false,
        None,
        None,
        DynamicFilterPolicy::from_env(),
        |_, _, _| {},
    )?;
    Ok((summary.content_epoch, summary.point_count))
}

#[allow(clippy::too_many_arguments)]
fn commit_captured_map_with_cancel_and_semantics<F>(
    store: &MapStore,
    map_id: &str,
    capture_dir: &Path,
    src_pcd: &Path,
    frame_id: &str,
    force_reoptimize: bool,
    cancel: Option<&AtomicBool>,
    terrain_semantics: Option<&TerrainSemanticsGrid>,
    dynamic_filter_policy: DynamicFilterPolicy,
    on_phase: F,
) -> Result<SaveCommitSummary, String>
where
    F: FnMut(&str, f64, &str),
{
    commit_captured_map_impl(
        store,
        map_id,
        capture_dir,
        src_pcd,
        frame_id,
        force_reoptimize,
        cancel,
        terrain_semantics,
        &[],
        SceneType::Indoor,
        None,
        dynamic_filter_policy,
        on_phase,
    )
}

#[allow(clippy::too_many_arguments)]
fn commit_captured_map_impl<F>(
    store: &MapStore,
    map_id: &str,
    capture_dir: &Path,
    src_pcd: &Path,
    frame_id: &str,
    force_reoptimize: bool,
    cancel: Option<&AtomicBool>,
    terrain_semantics: Option<&TerrainSemanticsGrid>,
    external_glass_planes: &[ExternalGlassPlane],
    scene_type: SceneType,
    capture_bundle: Option<&CaptureBundleSnapshot>,
    dynamic_filter_policy: DynamicFilterPolicy,
    mut on_phase: F,
) -> Result<SaveCommitSummary, String>
where
    F: FnMut(&str, f64, &str),
{
    let is_cancelled = || cancel.is_some_and(|c| c.load(Ordering::SeqCst));
    if is_cancelled() {
        return Err("cancelled".into());
    }
    on_phase("VALIDATE", 0.22, "validating captured point cloud");
    let id = MapStore::normalize_map_id(map_id)?;
    let frame = if frame_id.trim().is_empty() {
        "map"
    } else {
        frame_id.trim()
    };
    // Fail fast before heavy staging if the target map is already active; MapLock is
    // acquired only for the brief final verify+swap so long saves never block reads.
    if store.read_active_map_id_strict()? == id {
        return Err(format!("active map conflict: {id}"));
    }
    validate_pcd_file(src_pcd).map_err(|e| format!("invalid captured map.pcd: {}", e.message))?;

    let target_dir = store.map_path(&id)?;

    // Work on an isolated copy inside store root so retries/reoptimize preserve the raw capture
    // and any failure/panic leaves zero stray directories behind.
    let work_guard = create_staging_dir(store.root_dir(), "save_work", &id)?;
    let source_work = work_guard.path().join("source");
    let optimized_work = work_guard.path().join("optimized");
    if capture_dir.is_dir() {
        copy_capture_dir_for_work(capture_dir, &source_work)?;
    } else {
        fs::create_dir_all(&source_work)
            .map_err(|e| format!("failed to create work source dir: {e}"))?;
    }
    let work_pcd = source_work.join("map.pcd");
    let same_as_capture_pcd = fs::canonicalize(src_pcd)
        .ok()
        .zip(fs::canonicalize(capture_dir.join("map.pcd")).ok())
        .is_some_and(|(a, b)| a == b);
    if !same_as_capture_pcd || !work_pcd.is_file() {
        // Unlink first so copying over a hard-linked work_pcd never truncates capture_dir/map.pcd.
        match fs::remove_file(&work_pcd) {
            Ok(()) => {}
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
            Err(e) => return Err(format!("failed to unlink work map.pcd: {e}")),
        }
        fs::copy(src_pcd, &work_pcd)
            .map_err(|e| format!("failed to copy captured map.pcd to work dir: {e}"))?;
    }

    if is_cancelled() {
        return Err("cancelled".into());
    }
    // 1. Auto/explicit PGO loop-closure optimization BEFORE DUFO dynamic pruning.
    on_phase("OPTIMIZE_SOURCE", 0.35, "optimizing pose graph");
    let allow_floor_leveling =
        scene_type != SceneType::Outdoor && save_env_bool("LINGTU_SAVE_AUTO_LEVEL_FLOORS", true);
    let pgo_outcome = run_pgo_stage(
        &source_work,
        &optimized_work,
        force_reoptimize,
        allow_floor_leveling,
        cancel,
    )?;
    let processed_dir = pgo_outcome.source_dir.as_path();
    if is_cancelled() {
        return Err("cancelled".into());
    }

    // 1b. Automatic 6-DoF floor leveling when a 2D floor segment exceeds 1.2 deg pitch drift
    // (e.g. switchback stair descent with no cross-floor loop closure), before DUFO and 2D grids.
    // Never flatten outdoor or RTK/georeferenced maps with real terrain slopes.
    let mut floor_leveled = false;
    let is_outdoor_or_georef = scene_type == SceneType::Outdoor
        || processed_dir.join("gnss_priors.txt").is_file()
        || processed_dir.join("georef.json").is_file()
        || source_work.join("gnss_priors.txt").is_file()
        || source_work.join("georef.json").is_file();
    let floor_leveling = if let Some(sum) = pgo_outcome.floor_leveling {
        floor_leveled = true;
        let r2 = |v: f64| (v * 100.0).round() / 100.0;
        json!({
            "performed": true,
            "before_max_tilt_deg": r2(sum.before_max_tilt_deg),
            "after_max_tilt_deg": r2(sum.after_max_tilt_deg),
            "priors": sum.priors,
            "revisits": sum.revisits,
            "iterations": sum.iterations,
        })
    } else if is_outdoor_or_georef {
        json!({ "performed": false, "skipped": "outdoor_or_georef" })
    } else if save_env_bool("LINGTU_SAVE_AUTO_LEVEL_FLOORS", true) {
        match level_map_bundle_in_place_if_tilted_with_cancel(processed_dir, 1.2, cancel) {
            Ok(Some(sum)) => {
                floor_leveled = true;
                let r2 = |v: f64| (v * 100.0).round() / 100.0;
                json!({
                    "performed": true,
                    "before_max_tilt_deg": r2(sum.before_max_tilt_deg),
                    "after_max_tilt_deg": r2(sum.after_max_tilt_deg),
                    "priors": sum.priors,
                    "revisits": sum.revisits,
                    "iterations": sum.iterations,
                })
            }
            Ok(None) => json!({ "performed": false }),
            Err(err) => {
                eprintln!("save_coord: auto floor leveling skipped for map '{id}': {err}");
                json!({ "performed": false, "error": err })
            }
        }
    } else {
        json!({ "performed": false, "disabled": true })
    };
    if is_cancelled() {
        return Err("cancelled".into());
    }

    // 2. DUFOMap dynamic-point pruning against PGO-corrected poses and patches.
    on_phase("PROCESS_SOURCE", 0.55, "cleaning dynamic points");
    let has_patch_bundle =
        processed_dir.join("patches").is_dir() && processed_dir.join("poses.txt").is_file();
    let mut dufo_applied = false;
    let mut dufo_success = true;
    let mut dufo_removed = 0u64;
    let mut under_floor_removed = 0u64;
    let mut under_floor_evaluated = false;
    let mut under_floor_skip_reason: Option<String> = None;
    let mut vertical_glass_removed = 0u64;
    let mut vertical_glass_restored = 0u64;
    let mut vertical_glass_barrier_added = 0u64;
    let mut vertical_glass_evaluated = false;
    let mut vertical_glass_planes_found = 0usize;
    let mut vertical_glass_candidates = 0u64;
    let mut vertical_glass_skip_reason: Option<String> = None;
    let mut discovered_glass_barriers: Vec<GlassBarrierRecord> = Vec::new();
    let mut pose_corridor_removed = 0u64;
    let mut pose_corridor_floating_removed = 0u64;
    let remove_pose_corridor = save_env_bool("LINGTU_SAVE_REMOVE_POSE_CORRIDOR", true);
    let mut dufo_code = if !has_patch_bundle {
        "no_patch_bundle"
    } else if !dynamic_filter_policy.enabled {
        "disabled"
    } else {
        "skipped"
    };
    let keep_clean_backup = keep_raw_clean_backup();
    let mut dufo_kept_xyz: Option<Vec<LtMapPointXyz>> = None;
    if has_patch_bundle && dynamic_filter_policy.enabled {
        let mut opts = CleanStaticOptions::default();
        opts.map_dir = processed_dir.to_path_buf();
        opts.apply_to_map = true;
        opts.overwrite = true;
        opts.collect_kept_xyz = true;
        opts.skip_clean_pcd_write = true;
        opts.skip_removed_and_backup_write = !keep_clean_backup;
        opts.remove_under_floor = save_env_bool("LINGTU_SAVE_REMOVE_UNDER_FLOOR", true);
        opts.remove_pose_corridor = remove_pose_corridor;
        opts.remove_vertical_glass = save_env_bool("LINGTU_SAVE_REMOVE_VERTICAL_GLASS", false);
        // Keep map.pcd pure static geometry by default; confirmed glass walls/doors persist
        // into semantic `glass.json` so openable doors never weld shut into map.pcd.
        opts.fill_vertical_glass_barrier =
            opts.remove_vertical_glass && save_env_bool("LINGTU_SAVE_FILL_GLASS_BARRIER", false);
        opts.external_glass_planes = external_glass_planes.to_vec();
        let clean_res = match cancel {
            Some(flag) => clean_static_map_with_cancel(&opts, Some(flag)),
            None => clean_static_map(&opts),
        };
        if clean_res.reason_code == "cancelled" || is_cancelled() {
            return Err("cancelled".into());
        }
        if clean_res.stats.success != 0
            && clean_res.stats.applied != 0
            && clean_res.kept_points_xyz.is_some()
        {
            dufo_applied = true;
            dufo_removed = clean_res.stats.removed_points;
            dufo_kept_xyz = clean_res.kept_points_xyz;
            under_floor_removed = clean_res.under_floor.removed;
            under_floor_evaluated = clean_res.under_floor.evaluated;
            pose_corridor_removed = clean_res.pose_corridor.removed;
            pose_corridor_floating_removed = clean_res.pose_corridor.floating_removed;
            if !clean_res.under_floor.skip_reason.is_empty() {
                if clean_res.under_floor.skip_reason != "disabled" {
                    eprintln!(
                        "save_coord: under_floor skipped for map '{id}': {} (frames={}, floor_frames={})",
                        clean_res.under_floor.skip_reason,
                        clean_res.under_floor.frames,
                        clean_res.under_floor.floor_frames,
                    );
                }
                under_floor_skip_reason = Some(clean_res.under_floor.skip_reason);
            }
            vertical_glass_removed = clean_res.vertical_glass.removed;
            discovered_glass_barriers = clean_res.glass_barriers;
            vertical_glass_restored = clean_res.vertical_glass.restored;
            vertical_glass_barrier_added = clean_res.vertical_glass.barrier_added;
            vertical_glass_evaluated = clean_res.vertical_glass.evaluated;
            vertical_glass_planes_found = clean_res.vertical_glass.planes_found;
            vertical_glass_candidates = clean_res.vertical_glass.candidates;
            if !clean_res.vertical_glass.skip_reason.is_empty() {
                if clean_res.vertical_glass.skip_reason != "disabled" {
                    eprintln!(
                        "save_coord: vertical_glass skipped for map '{id}': {} (frames={}, planes={})",
                        clean_res.vertical_glass.skip_reason,
                        clean_res.vertical_glass.frames,
                        clean_res.vertical_glass.planes_found,
                    );
                }
                vertical_glass_skip_reason = Some(clean_res.vertical_glass.skip_reason);
            } else if vertical_glass_removed > 0 {
                eprintln!(
                    "save_coord: vertical_glass removed {} pts across {} planes for map '{id}'",
                    vertical_glass_removed,
                    vertical_glass_planes_found,
                );
            }
            dufo_code = "cleaned";
        } else {
            dufo_success = false;
            dufo_code = "dynamic_filter_failed";
            let reason = if !clean_res.reason_code.trim().is_empty() {
                clean_res.reason_code.as_str()
            } else if clean_res.stats.success == 0 {
                "unknown"
            } else if clean_res.stats.applied == 0 {
                "not_applied"
            } else {
                "missing_kept_output"
            };
            let detail = if !clean_res.message.trim().is_empty() {
                clean_res.message.as_str()
            } else {
                "dynamic filter did not produce cleaned output"
            };
            eprintln!(
                "save_coord: dynamic clean failed for map '{id}' ({reason}): {detail}",
            );
            // Fail closed before staging when dynamic cleaning is required so an uncleaned map
            // cannot overwrite a previously committed map or report a false SaveMap success.
            if dynamic_filter_policy.required {
                return Err(format!(
                    "required dynamic filter failed for map '{id}' ({reason}): {detail}"
                ));
            }
        }
    }

    if is_cancelled() {
        return Err("cancelled".into());
    }
    on_phase("BUILD_ARTIFACTS", 0.72, "building navigation maps");
    let mut pts = match dufo_kept_xyz {
        Some(kept) => kept,
        None => {
            let processed_pcd = processed_dir.join("map.pcd");
            load_pcd_file(&processed_pcd)
                .map_err(|e| format!("failed to read processed map.pcd: {}", e.message))?
        }
    };
    let env_max_xy_m = save_env_f32("LINGTU_MAP_SAVE_MAX_XY_M", DEFAULT_SAVE_MAX_XY_M);
    let env_z_below_m = save_env_f32("LINGTU_MAP_SAVE_Z_BELOW_M", DEFAULT_SAVE_Z_BELOW_M);
    let env_z_above_m = save_env_f32("LINGTU_MAP_SAVE_Z_ABOVE_M", DEFAULT_SAVE_Z_ABOVE_M);
    let env_enabled = env_max_xy_m > 0.0 || env_z_below_m > 0.0 || env_z_above_m > 0.0;
    let pts_before_prune = pts.len();
    let env_removed = prune_points_to_trajectory_envelope_in_place(
        &mut pts,
        &processed_dir.join("poses.txt"),
        env_max_xy_m,
        env_z_below_m,
        env_z_above_m,
    );
    // Patchless / non-DUFO saves still prune floating operator ghosts over the walked trajectory
    // so committed `map.pcd` never retains mid-air human silhouettes along the corridor.
    let traj_xyz = load_trajectory_xyz(processed_dir);
    if !dufo_applied && remove_pose_corridor && dynamic_filter_policy.enabled && traj_xyz.len() >= 2
    {
        let fg_stats = prune_floating_corridor_ghosts_xyz(&mut pts, &traj_xyz, 0.0);
        pose_corridor_removed = fg_stats.removed;
        pose_corridor_floating_removed = fg_stats.floating_removed;
    }
    let clean_speckles = save_env_bool("LINGTU_SAVE_CLEAN_SPECKLES", true);
    let fill_pinholes = save_env_bool("LINGTU_SAVE_FILL_FLOOR_PINHOLES", true);
    let speckle_removed = if clean_speckles && dynamic_filter_policy.enabled {
        prune_isolated_speckles_xyz(&mut pts).removed
    } else {
        0
    };
    let floor_pinholes_filled = if fill_pinholes && traj_xyz.len() >= 2 {
        fill_floor_pinholes_xyz(&mut pts, &traj_xyz).points_added
    } else {
        0
    };
    let mut audit_report = audit_and_repair_xyz(&mut pts, &traj_xyz);
    let point_count = pts.len() as u64;
    if point_count == 0 {
        return Err("committed map.pcd has zero finite points".into());
    }
    let envelope_prune = json!({
        "enabled": env_enabled,
        "max_xy_m": env_max_xy_m,
        "z_below_m": env_z_below_m,
        "z_above_m": env_z_above_m,
        "before": pts_before_prune as u64,
        "after": point_count,
        "removed": env_removed as u64,
    });

    // 3. Stage ALL artifacts into a sibling directory on the same filesystem.
    let staging = create_staging_dir(store.root_dir(), "save_staging", &id)?;
    let staging_dir = staging.path().to_path_buf();

    on_phase("BUILD_ARTIFACTS", 0.82, "writing map, chunks, and 2D navigation grids");
    write_map_pcd_with_preview(&staging_dir, &pts)?;
    let map_pcd_staged = staging_dir.join("map.pcd");
    if is_cancelled() {
        return Err("cancelled".into());
    }
    // Run chunk prewarm BEFORE 2D grid build so chunk tile buffers drop before ESDF/grid buffers allocate.
    if let Err(e) = prewarm_spatial_chunks_with_cancel(&map_pcd_staged, &pts, cancel) {
        if e == "cancelled" || is_cancelled() {
            return Err("cancelled".into());
        }
        eprintln!("save_coord: prewarm_spatial_chunks failed for map '{id}': {e}");
    }
    if is_cancelled() {
        return Err("cancelled".into());
    }
    let occ_res = match cancel {
        Some(flag) => build_2d_artifacts_with_cancel(&staging_dir, &pts, Some(flag)),
        None => build_2d_artifacts(&staging_dir, &pts),
    };
    let (occ_ok, occ_err) = match occ_res {
        Ok(_) => (true, None),
        Err(e) if e == "cancelled" => return Err(e),
        Err(e) => {
            eprintln!("save_coord: build_2d_artifacts failed for map '{id}': {e}");
            (false, Some(e))
        }
    };
    copy_saved_aux_artifacts(
        processed_dir,
        &source_work,
        &staging_dir,
        pgo_outcome.performed || floor_leveled,
        keep_clean_backup,
    )?;
    let capture_summary = stage_capture_bundle_artifacts(
        &staging_dir,
        &source_work,
        scene_type,
        capture_bundle,
    )?;
    let has_valid_gnss = capture_summary.has_georef || capture_summary.gnss_samples > 0;
    audit_report.apply_scene_context(scene_type, has_valid_gnss);
    let audit_json_val: Value =
        serde_json::from_str(&serialize_map_audit_json(&audit_report)).unwrap_or_else(|_| json!({}));
    let capture_json_val = capture_summary.to_metadata_json(scene_type);

    let mut artifacts = json!({
        "map_pcd": {
            "path": "map.pcd",
            "frame_id": frame,
            "data_source": "mapd_rust",
            "source_profile": "save_map",
            "point_count": point_count,
        }
    });
    if occ_ok {
        artifacts["occupancy_grid"] = json!({
            "path": "occupancy.npz",
            "frame_id": frame,
            "data_source": "mapd_rust",
            "source_profile": "save_map",
        });
        artifacts["esdf"] = json!({
            "path": "esdf.npz",
            "frame_id": frame,
            "data_source": "mapd_rust",
            "source_profile": "save_map",
        });
        artifacts["traversability"] = json!({
            "path": "traversability.npz",
            "frame_id": frame,
            "data_source": "mapd_rust",
            "source_profile": "save_map",
        });
    }
    let orientation = estimate_map_orientation_json(&pts, &staging_dir.join("poses.txt"));
    drop(pts);
    on_phase("PREBUILD", 0.88, "prebuilding 3D navigation cache");
    let toponav_prebuild = prebuild_toponav_cache(&staging_dir, &id, &frame, &is_cancelled);
    if is_cancelled() {
        return Err("cancelled".into());
    }
    if toponav_prebuild
        .get("performed")
        .and_then(Value::as_bool)
        .unwrap_or(false)
    {
        artifacts["toponav_cache"] = json!({
            "path": ".nav",
            "frame_id": frame,
            "data_source": "toponav3d_headless",
            "source_profile": "save_map",
            "resolution_m": toponav_prebuild.get("resolution_m"),
            "nodes": toponav_prebuild.get("nodes"),
            "edges": toponav_prebuild.get("edges"),
            "trajectory_poses": toponav_prebuild.get("trajectory_poses"),
        });
    }
    let mut metadata = json!({
        "schema_version": "lingtu.saved_map_artifacts.v1",
        "map_name": id,
        "frame_id": frame,
        "scene_type": scene_type.as_str(),
        "data_source": "mapd_rust",
        "source_profile": "save_map",
        "created_at": now_unix_ms().to_string(),
        "point_count": point_count,
        "capture": capture_json_val.clone(),
        "orientation": orientation,
        "floor_leveling": floor_leveling,
        "toponav_prebuild": toponav_prebuild.clone(),
        "pgo": {
            "performed": pgo_outcome.performed,
            "code": pgo_outcome.code,
            "pose_count": pgo_outcome.pose_count,
            "sequential_count": pgo_outcome.sequential_count,
            "loop_count": pgo_outcome.loop_count,
        },
        "dynamic_clean": {
            "applied": dufo_applied,
            "removed_points": dufo_removed,
            "under_floor_removed_points": under_floor_removed,
            "under_floor_evaluated": under_floor_evaluated,
            "under_floor_skip_reason": under_floor_skip_reason.as_deref(),
            "pose_corridor_removed_points": pose_corridor_removed,
            "pose_corridor_floating_removed_points": pose_corridor_floating_removed,
            "speckle_removed_points": speckle_removed,
            "floor_pinholes_filled_points": floor_pinholes_filled,
            "vertical_glass_removed_points": vertical_glass_removed,
            "vertical_glass_restored_points": vertical_glass_restored,
            "vertical_glass_barrier_added_points": vertical_glass_barrier_added,
            "vertical_glass_evaluated": vertical_glass_evaluated,
            "vertical_glass_planes_found": vertical_glass_planes_found,
            "vertical_glass_candidates": vertical_glass_candidates,
            "vertical_glass_skip_reason": vertical_glass_skip_reason.as_deref(),
        },
        "envelope_prune": envelope_prune.clone(),
        "audit": audit_json_val.clone(),
        "artifacts": artifacts,
    });
    if let Some(ref err) = occ_err {
        metadata["grid_build_error"] = json!(err);
    }
    let opt_report_staged = staging_dir.join("map_optimization.json");
    let hba_metrics = if opt_report_staged.is_file() {
        fs::read_to_string(&opt_report_staged)
            .ok()
            .and_then(|raw| serde_json::from_str::<Value>(&raw).ok())
            .and_then(|val| val.get("hba").filter(|v| v.is_object()).cloned())
    } else {
        None
    };
    if let Some(ref hba) = hba_metrics {
        metadata["hba"] = hba.clone();
    }
    let georef_staged = staging_dir.join("georef.json");
    if georef_staged.is_file() {
        if let Ok(georef) = lingtu_map_opt_core::read_georef_json(&georef_staged) {
            metadata["georef"] = json!({
                "path": "georef.json",
                "datum": georef.datum,
                "origin_lat_deg": georef.origin_lat_deg,
                "origin_lon_deg": georef.origin_lon_deg,
                "origin_alt_m": georef.origin_alt_m,
                "yaw_enu_to_map_rad": georef.yaw_enu_to_map_rad,
                "rms_m": georef.rms_m,
                "sample_count": georef.sample_count,
                "locked": georef.locked,
            });
        }
    }

    // 4. Acquire per-map write lock only for final annotation preservation, verification, and swap.
    on_phase("VERIFY", 0.92, "verifying map artifacts");
    let Some(_lock) = MapLock::try_acquire(store.root_dir(), &id, "save-map-commit") else {
        return Err(format!("map write in progress: {id}"));
    };
    if store.read_active_map_id_strict()? == id {
        return Err(format!("active map conflict: {id}"));
    }
    copy_preserved_annotations(&target_dir, &staging_dir)?;
    if let Some(grid) = terrain_semantics {
        if !grid.is_empty() {
            write_terrain_semantics_atomic(&staging_dir.join(TERRAIN_SEMANTICS_FILENAME), grid)?;
        }
    }
    if discovered_glass_barriers.is_empty() && !external_glass_planes.is_empty() {
        for (idx, ext) in external_glass_planes.iter().enumerate() {
            discovered_glass_barriers.push(GlassBarrierRecord {
                id: format!("glass_{idx}"),
                kind: if ext.is_door {
                    GlassBarrierKind::Door
                } else {
                    GlassBarrierKind::Wall
                },
                p0: ext.p0,
                p1: ext.p1,
                z_min: ext.z_min,
                z_max: ext.z_max,
                source: "rgbd".to_owned(),
            });
        }
    }
    if !discovered_glass_barriers.is_empty() {
        write_glass_barriers_atomic(
            &staging_dir.join(GLASS_BARRIERS_FILENAME),
            &discovered_glass_barriers,
            frame,
        )?;
    }
    let epoch = store.allocate_content_epoch()?;
    write_map_audit_atomic(&staging_dir.join(MAP_AUDIT_FILENAME), &audit_report)
        .map_err(|e| format!("failed to write {MAP_AUDIT_FILENAME}: {}", e.message))?;
    write_text_atomic(&staging_dir.join(".content_epoch"), &format!("{epoch}\n"))?;
    write_text_atomic(&staging_dir.join("metadata.json"), &metadata.to_string())?;
    verify_staged_map_artifacts(&staging_dir)?;
    if is_cancelled() {
        return Err("cancelled".into());
    }
    on_phase("COMMIT", 0.96, "committing map");
    atomic_commit_dir(store.root_dir(), &id, staging, &target_dir, true)?;

    let mut source_report = json!({
        "optimization": {
            "performed": pgo_outcome.performed,
            "success": true,
            "code": pgo_outcome.code,
            "pose_count": pgo_outcome.pose_count,
            "loop_count": pgo_outcome.loop_count,
        },
        "dynamic_filter": {
            "performed": dufo_applied,
            "success": dufo_success,
            "code": dufo_code,
            "removed_points": dufo_removed,
            "under_floor_removed_points": under_floor_removed,
            "under_floor_evaluated": under_floor_evaluated,
            "under_floor_skip_reason": under_floor_skip_reason.as_deref(),
            "pose_corridor_removed_points": pose_corridor_removed,
            "pose_corridor_floating_removed_points": pose_corridor_floating_removed,
            "speckle_removed_points": speckle_removed,
            "floor_pinholes_filled_points": floor_pinholes_filled,
            "vertical_glass_removed_points": vertical_glass_removed,
            "vertical_glass_restored_points": vertical_glass_restored,
            "vertical_glass_barrier_added_points": vertical_glass_barrier_added,
            "vertical_glass_evaluated": vertical_glass_evaluated,
            "vertical_glass_planes_found": vertical_glass_planes_found,
            "vertical_glass_candidates": vertical_glass_candidates,
            "vertical_glass_skip_reason": vertical_glass_skip_reason.as_deref(),
        },
        "envelope_prune": envelope_prune,
        "toponav_prebuild": toponav_prebuild,
        "scene_type": scene_type.as_str(),
        "capture": capture_json_val,
        "audit": audit_json_val,
    });
    if let Some(err) = occ_err {
        source_report["grid_build_error"] = json!(err);
    }
    if let Some(hba) = hba_metrics {
        source_report["hba"] = hba;
    }
    Ok(SaveCommitSummary {
        content_epoch: epoch,
        point_count,
        source_report,
    })
}

/// Builds 2D occupancy (`occupancy.npz`), `esdf.npz`, and `traversability.npz`
/// from 3D points using `lingtu_map_core_rs::grids`.
pub fn build_2d_artifacts(
    map_dir: &Path,
    pts: &[lingtu_map_core_rs::common::LtMapPointXyz],
) -> Result<LtMapGridMeta, String> {
    build_2d_artifacts_with_cancel(map_dir, pts, None)
}

pub fn build_2d_artifacts_with_cancel(
    map_dir: &Path,
    pts: &[lingtu_map_core_rs::common::LtMapPointXyz],
    cancel: Option<&AtomicBool>,
) -> Result<LtMapGridMeta, String> {
    let is_cancelled = || cancel.is_some_and(|c| c.load(Ordering::Relaxed));
    if is_cancelled() {
        return Err("cancelled".into());
    }
    if pts.is_empty() {
        return Err("cannot build 2D grids from empty point cloud".into());
    }
    let resolution = 0.1_f64;
    let pool_workers = || map_opt_worker_threads(2, 8);
    let bbox_chunk = |chunk: &[LtMapPointXyz]| {
        let (mut lx0, mut ly0) = (f64::INFINITY, f64::INFINITY);
        let (mut lx1, mut ly1) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
        for p in chunk {
            let (x, y) = (p.x as f64, p.y as f64);
            if x.is_finite() && y.is_finite() {
                lx0 = lx0.min(x);
                ly0 = ly0.min(y);
                lx1 = lx1.max(x);
                ly1 = ly1.max(y);
            }
        }
        (lx0, ly0, lx1, ly1)
    };
    let (min_x, min_y, max_x, max_y) = if pts.len() >= 262_144 {
        let chunk_sz = pts.len().div_ceil(pool_workers());
        std::thread::scope(|s| {
            let handles: Vec<_> = pts
                .chunks(chunk_sz)
                .map(|chunk| s.spawn(move || bbox_chunk(chunk)))
                .collect();
            handles.into_iter().fold(
                (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
                |acc, h| {
                    let b = h.join().unwrap();
                    (acc.0.min(b.0), acc.1.min(b.1), acc.2.max(b.2), acc.3.max(b.3))
                },
            )
        })
    } else {
        bbox_chunk(pts)
    };
    if !min_x.is_finite() {
        return Err("no finite XY points".into());
    }
    let pad = 0.5_f64;
    let origin_x = (min_x - pad).floor();
    let origin_y = (min_y - pad).floor();
    // Auto-coarsen resolution above 409.6 m span so >400 m maps never silently clip edges.
    let max_span = (max_x + pad - origin_x).max(max_y + pad - origin_y).max(0.1);
    let resolution = if max_span > 4096.0 * resolution {
        ((max_span / 4096.0) * 20.0).ceil() / 20.0
    } else {
        resolution
    };
    if is_cancelled() {
        return Err("cancelled".into());
    }
    let inv_res = 1.0 / resolution;
    let cols = (((max_x + pad - origin_x) * inv_res).ceil() as i32).clamp(1, 4096);
    let rows = (((max_y + pad - origin_y) * inv_res).ceil() as i32).clamp(1, 4096);
    let n = (rows as usize) * (cols as usize);
    // Keep physical tile width <= 1.0 m even when >409.6 m maps coarsen resolution.
    let tile_cells: i32 = ((1.0 / resolution + 1e-9).floor() as i32).max(1);
    let tile_cells_u = tile_cells as usize;
    let tile_cols = ((cols + tile_cells - 1) / tile_cells).max(1) as usize;
    let tile_rows = ((rows + tile_cells - 1) / tile_cells).max(1) as usize;
    enum CellMinZ {
        Plain(Vec<f32>),
        Atomic(Vec<std::sync::atomic::AtomicU32>),
    }
    impl CellMinZ {
        #[inline(always)]
        fn get(&self, idx: usize) -> f32 {
            match self {
                Self::Plain(v) => v[idx],
                Self::Atomic(v) => f32::from_bits(v[idx].load(Ordering::Relaxed)),
            }
        }
    }

    let cols_u = cols as usize;
    let rows_u = rows as usize;
    let point_cell = |p: &LtMapPointXyz| -> Option<(usize, usize)> {
        if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
            return None;
        }
        let col = (((p.x as f64) - origin_x) * inv_res).floor() as i32;
        let row = (((p.y as f64) - origin_y) * inv_res).floor() as i32;
        if col < 0 || col >= cols || row < 0 || row >= rows {
            return None;
        }
        let idx = (row as usize) * cols_u + (col as usize);
        let tidx = (row / tile_cells) as usize * tile_cols + (col / tile_cells) as usize;
        Some((idx, tidx))
    };

    let cell_min_z = if pts.len() >= 131_072 {
        use std::sync::atomic::{AtomicU32, Ordering as AtomicOrd};
        let inf_bits = f32::INFINITY.to_bits();
        let atomic_min_f32 = |slot: &AtomicU32, val: f32| {
            let mut cur = slot.load(AtomicOrd::Relaxed);
            while val < f32::from_bits(cur) {
                match slot.compare_exchange_weak(
                    cur,
                    val.to_bits(),
                    AtomicOrd::Relaxed,
                    AtomicOrd::Relaxed,
                ) {
                    Ok(_) => break,
                    Err(actual) => cur = actual,
                }
            }
        };
        let cmin_a: Vec<AtomicU32> = (0..n).map(|_| AtomicU32::new(inf_bits)).collect();
        let cmin_ref = &cmin_a;
        let chunk_sz = pts.len().div_ceil(pool_workers());
        std::thread::scope(|s| {
            for chunk in pts.chunks(chunk_sz) {
                s.spawn(move || {
                    for p in chunk {
                        let Some((idx, _)) = point_cell(p) else {
                            continue;
                        };
                        atomic_min_f32(&cmin_ref[idx], p.z);
                    }
                });
            }
        });
        CellMinZ::Atomic(cmin_a)
    } else {
        let mut cmin = vec![f32::INFINITY; n];
        for p in pts {
            let Some((idx, _)) = point_cell(p) else {
                continue;
            };
            cmin[idx] = cmin[idx].min(p.z);
        }
        CellMinZ::Plain(cmin)
    };
    if is_cancelled() {
        return Err("cancelled".into());
    }

    // Use a low quantile (5th percentile / 3rd-lowest cell) per tile instead of raw single-point
    // min so one stray below-ground outlier cannot turn an entire 1 m^2 floor tile into a wall.
    let tile_total = tile_rows * tile_cols;
    let cmin_ref = &cell_min_z;
    let compute_tile_row_band = |tr0: usize, out_band: &mut [f32]| -> f32 {
        let mut buf = [0.0_f32; 128];
        let mut lgmin = f32::INFINITY;
        let band_rows = out_band.len() / tile_cols;
        for dtr in 0..band_rows {
            let tr = tr0 + dtr;
            let r0 = tr * tile_cells_u;
            let r1 = (r0 + tile_cells_u).min(rows_u);
            let out_row = &mut out_band[dtr * tile_cols..(dtr + 1) * tile_cols];
            for tc in 0..tile_cols {
                let c0 = tc * tile_cells_u;
                let c1 = (c0 + tile_cells_u).min(cols_u);
                let mut cnt = 0usize;
                for r in r0..r1 {
                    let base = r * cols_u;
                    for c in c0..c1 {
                        let cz = cmin_ref.get(base + c);
                        if cz.is_finite() {
                            buf[cnt] = cz;
                            cnt += 1;
                        }
                    }
                }
                if cnt == 0 {
                    out_row[tc] = f32::INFINITY;
                } else {
                    let rank = if cnt >= 5 {
                        (cnt / 20).max(2).min(cnt - 1)
                    } else if cnt >= 3 {
                        1
                    } else {
                        0
                    };
                    buf[..cnt].select_nth_unstable_by(rank, f32::total_cmp);
                    let qz = buf[rank];
                    out_row[tc] = qz;
                    lgmin = lgmin.min(qz);
                }
            }
        }
        lgmin
    };
    let mut tile_min_z = vec![f32::INFINITY; tile_total];
    let global_min_z = if tile_total >= 4096 && tile_rows >= 8 {
        let workers = pool_workers().min(tile_rows);
        let tr_per = tile_rows.div_ceil(workers);
        std::thread::scope(|s| {
            let handles: Vec<_> = tile_min_z
                .chunks_mut(tr_per * tile_cols)
                .enumerate()
                .map(|(bi, band)| s.spawn(move || compute_tile_row_band(bi * tr_per, band)))
                .collect();
            handles
                .into_iter()
                .fold(f32::INFINITY, |acc, h| acc.min(h.join().unwrap()))
        })
    } else {
        compute_tile_row_band(0, &mut tile_min_z)
    };

    // Detect obstacle-only tile components (including multi-tile flat tabletops/platforms):
    // group 4-connected tiles whose elevation difference is <= 0.55 m (or bridged by
    // intermediate surface cells for continuous stairs/ramps). Any isolated elevated
    // component whose perimeter drops sharply (0.55..1.80 m) to lower ground marks ALL
    // of its tiles (perimeter and interior) as obstacle-only against that lower floor.
    let tile_has_bridge = |nr: usize, nc: usize, z_lo: f32, z_hi: f32| -> bool {
        let r0 = nr * tile_cells_u;
        let r1 = (r0 + tile_cells_u).min(rows_u);
        let c0 = nc * tile_cells_u;
        let c1 = (c0 + tile_cells_u).min(cols_u);
        for r in r0..r1 {
            let base = r * cols_u;
            for c in c0..c1 {
                let cz = cell_min_z.get(base + c);
                if cz.is_finite() && cz > z_lo && cz < z_hi {
                    return true;
                }
            }
        }
        false
    };

    let tiles_elevation_connected = |ar: usize, ac: usize, br: usize, bc: usize| -> bool {
        let za = tile_min_z[ar * tile_cols + ac];
        let zb = tile_min_z[br * tile_cols + bc];
        let diff = (za - zb).abs();
        if diff <= 0.55 {
            return true;
        }
        if diff < 1.8 {
            let (lr, lc, z_lo, z_hi) = if za < zb {
                (ar, ac, za, zb)
            } else {
                (br, bc, zb, za)
            };
            return tile_has_bridge(lr, lc, z_lo + 0.15, z_hi - 0.15);
        }
        false
    };

    let mut tile_ground_z = tile_min_z.clone();
    let mut tile_has_ground = vec![false; tile_total];
    let mut tile_comp = vec![0u32; tile_total];
    let mut next_comp = 1u32;
    let mut comp_tiles = Vec::new();
    for start_r in 0..tile_rows {
        for start_c in 0..tile_cols {
            let start = start_r * tile_cols + start_c;
            if tile_comp[start] != 0 || !tile_min_z[start].is_finite() {
                continue;
            }
            let cid = next_comp;
            next_comp += 1;
            comp_tiles.clear();
            tile_comp[start] = cid;
            comp_tiles.push(start);
            let mut head = 0usize;
            while head < comp_tiles.len() {
                let u = comp_tiles[head];
                head += 1;
                let ur = u / tile_cols;
                let uc = u - ur * tile_cols;
                for (dr, dc) in [(-1i32, 0i32), (1, 0), (0, -1), (0, 1)] {
                    let vr = ur as i32 + dr;
                    let vc = uc as i32 + dc;
                    if vr < 0 || vr >= tile_rows as i32 || vc < 0 || vc >= tile_cols as i32 {
                        continue;
                    }
                    let vr_u = vr as usize;
                    let vc_u = vc as usize;
                    let v = vr_u * tile_cols + vc_u;
                    if tile_comp[v] != 0 || !tile_min_z[v].is_finite() {
                        continue;
                    }
                    if tiles_elevation_connected(ur, uc, vr_u, vc_u) {
                        tile_comp[v] = cid;
                        comp_tiles.push(v);
                    }
                }
            }

            let mut comp_min_z = f32::INFINITY;
            let mut sharp_lower_floor = f32::INFINITY;
            let mut sharp_drop_edges = 0usize;
            let mut tall_drop_edges = 0usize;
            let mut higher_edges = 0usize;
            let mut void_edges = 0usize;
            for &u in &comp_tiles {
                let zu = tile_min_z[u];
                if zu < comp_min_z {
                    comp_min_z = zu;
                }
                let ur = u / tile_cols;
                let uc = u - ur * tile_cols;
                for (dr, dc) in [(-1i32, 0i32), (1, 0), (0, -1), (0, 1)] {
                    let vr = ur as i32 + dr;
                    let vc = uc as i32 + dc;
                    if vr < 0 || vr >= tile_rows as i32 || vc < 0 || vc >= tile_cols as i32 {
                        void_edges += 1;
                        continue;
                    }
                    let v = (vr as usize) * tile_cols + (vc as usize);
                    if tile_comp[v] == cid {
                        continue;
                    }
                    let zv = tile_min_z[v];
                    if !zv.is_finite() {
                        void_edges += 1;
                        continue;
                    }
                    let step = zu - zv;
                    if step > 0.55 && step < 1.8 {
                        sharp_drop_edges += 1;
                        if zv < sharp_lower_floor {
                            sharp_lower_floor = zv;
                        }
                    } else if step >= 1.8 {
                        tall_drop_edges += 1;
                    } else if step < -0.55 {
                        higher_edges += 1;
                    }
                }
            }

            if sharp_drop_edges > 0 && tall_drop_edges == 0 && sharp_drop_edges >= void_edges {
                for &u in &comp_tiles {
                    tile_ground_z[u] = sharp_lower_floor;
                    tile_has_ground[u] = false;
                }
            } else if sharp_drop_edges == 0 && tall_drop_edges == 0 && higher_edges == 0 {
                // Isolated component with no finite neighbors: preserve upper floors (>= 1.8 m)
                // and map-level terrain, suppressing floating returns 0.55..1.8 m above map floor.
                let above_map_floor = comp_min_z - global_min_z;
                if above_map_floor > 0.55 && above_map_floor < 1.8 {
                    for &u in &comp_tiles {
                        tile_ground_z[u] = global_min_z;
                        tile_has_ground[u] = false;
                    }
                } else {
                    for &u in &comp_tiles {
                        tile_has_ground[u] = true;
                    }
                }
            } else {
                for &u in &comp_tiles {
                    tile_has_ground[u] = true;
                }
            }
        }
    }

    // Grow connected ground cells via 4-connected BFS (<= 0.25 m step, matching the
    // 0.25 m occupancy threshold) from floor-level cells in ground-supported tiles.
    // Mark initial ground cells in parallel and enqueue ONLY frontier cells bordering an
    // unmarked finite neighbor (cutting queue size by ~50-100x on large outdoor grids).
    let mut cell_is_ground = vec![false; n];
    let bfs_workers = if n >= 262_144 && rows_u >= 64 {
        pool_workers()
    } else {
        1
    };
    let cmin_ref = &cell_min_z;
    let thg_ref = tile_has_ground.as_slice();
    let tmin_ref = tile_min_z.as_slice();
    let mark_band = |r0: usize, band: &mut [bool]| {
        let r_cnt = band.len() / cols_u;
        for dr in 0..r_cnt {
            let r = r0 + dr;
            let tr = r / tile_cells_u;
            let gbase = r * cols_u;
            let lbase = dr * cols_u;
            for c in 0..cols_u {
                let cz = cmin_ref.get(gbase + c);
                if !cz.is_finite() {
                    continue;
                }
                let tidx = tr * tile_cols + (c / tile_cells_u);
                if thg_ref[tidx] && (cz - tmin_ref[tidx]).abs() <= 0.25 {
                    band[lbase + c] = true;
                }
            }
        }
    };
    if bfs_workers > 1 {
        let rows_per = rows_u.div_ceil(bfs_workers);
        std::thread::scope(|s| {
            for (bi, band) in cell_is_ground.chunks_mut(rows_per * cols_u).enumerate() {
                s.spawn(move || mark_band(bi * rows_per, band));
            }
        });
    } else {
        mark_band(0, &mut cell_is_ground);
    }

    let g_ref = cell_is_ground.as_slice();
    let collect_frontier = |r0: usize, r1: usize| -> Vec<u32> {
        let step_ok = |nidx: usize, zc: f32| {
            !g_ref[nidx] && {
                let nz = cmin_ref.get(nidx);
                nz.is_finite() && (nz - zc).abs() <= 0.25
            }
        };
        let mut local = Vec::new();
        for r in r0..r1 {
            let rbase = r * cols_u;
            for c in 0..cols_u {
                let idx = rbase + c;
                if !g_ref[idx] {
                    continue;
                }
                let zc = cmin_ref.get(idx);
                if (r > 0 && step_ok(idx - cols_u, zc))
                    || (r + 1 < rows_u && step_ok(idx + cols_u, zc))
                    || (c > 0 && step_ok(idx - 1, zc))
                    || (c + 1 < cols_u && step_ok(idx + 1, zc))
                {
                    local.push(idx as u32);
                }
            }
        }
        local
    };
    let mut bfs: Vec<u32> = if bfs_workers > 1 {
        let rows_per = rows_u.div_ceil(bfs_workers);
        let parts: Vec<Vec<u32>> = std::thread::scope(|s| {
            let handles: Vec<_> = (0..bfs_workers)
                .filter_map(|bi| {
                    let r0 = bi * rows_per;
                    (r0 < rows_u).then(|| {
                        let r1 = (r0 + rows_per).min(rows_u);
                        s.spawn(move || collect_frontier(r0, r1))
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });
        let mut merged = Vec::with_capacity(parts.iter().map(Vec::len).sum());
        for p in parts {
            merged.extend_from_slice(&p);
        }
        merged
    } else {
        collect_frontier(0, rows_u)
    };
    let mut head = 0usize;
    while head < bfs.len() {
        let idx = bfs[head] as usize;
        head += 1;
        let r = idx / cols_u;
        let c = idx - r * cols_u;
        let z_cur = cell_min_z.get(idx);
        let mut try_push = |nidx: usize| {
            if !cell_is_ground[nidx] {
                let nz = cell_min_z.get(nidx);
                if nz.is_finite() && (nz - z_cur).abs() <= 0.25 {
                    cell_is_ground[nidx] = true;
                    bfs.push(nidx as u32);
                }
            }
        };
        if r > 0 {
            try_push(idx - cols_u);
        }
        if r + 1 < rows_u {
            try_push(idx + cols_u);
        }
        if c > 0 {
            try_push(idx - 1);
        }
        if c + 1 < cols_u {
            try_push(idx + 1);
        }
    }

    if is_cancelled() {
        return Err("cancelled".into());
    }
    let ground_ref = &cell_is_ground;
    let tgz_ref = &tile_ground_z;
    let classify_point = |p: &LtMapPointXyz| -> Option<(usize, i8)> {
        let (idx, tidx) = point_cell(p)?;
        let ground_z = if ground_ref[idx] {
            cmin_ref.get(idx)
        } else {
            tgz_ref[tidx]
        };
        if !ground_z.is_finite() {
            return None;
        }
        let dz = p.z - ground_z;
        if dz > 0.25 && dz < 1.8 {
            Some((idx, 100))
        } else if ground_ref[idx] && dz <= 0.25 {
            Some((idx, 0))
        } else {
            None
        }
    };
    let grid = if pts.len() >= 131_072 {
        use std::sync::atomic::{AtomicI8, Ordering as AtomicOrd};
        let lg_a: Vec<AtomicI8> = (0..n).map(|_| AtomicI8::new(-1)).collect();
        let lg_ref = &lg_a;
        let chunk_sz = pts.len().div_ceil(pool_workers());
        std::thread::scope(|s| {
            for chunk in pts.chunks(chunk_sz) {
                s.spawn(move || {
                    for p in chunk {
                        let Some((idx, val)) = classify_point(p) else {
                            continue;
                        };
                        if val == 100 {
                            if lg_ref[idx].load(AtomicOrd::Relaxed) != 100 {
                                lg_ref[idx].store(100, AtomicOrd::Relaxed);
                            }
                        } else if lg_ref[idx].load(AtomicOrd::Relaxed) < 0 {
                            let _ = lg_ref[idx].compare_exchange(
                                -1,
                                0,
                                AtomicOrd::Relaxed,
                                AtomicOrd::Relaxed,
                            );
                        }
                    }
                });
            }
        });
        lg_a.into_iter().map(AtomicI8::into_inner).collect()
    } else {
        let mut lg = vec![-1i8; n];
        for p in pts {
            let Some((idx, val)) = classify_point(p) else {
                continue;
            };
            if val == 100 || lg[idx] < 0 {
                lg[idx] = val;
            }
        }
        lg
    };
    drop(cell_min_z);
    drop(cell_is_ground);
    drop(tile_ground_z);
    drop(tile_min_z);
    drop(tile_has_ground);
    drop(tile_comp);
    if is_cancelled() {
        return Err("cancelled".into());
    }
    let meta = LtMapGridMeta {
        rows,
        cols,
        resolution,
        origin_x,
        origin_y,
    };

    // Stream occupancy.npz concurrently with ESDF + traversability computation and streaming writes.
    let grid_ref = &grid;
    let (occ_res, esdf_trav_res) = std::thread::scope(|s| {
        let occ_h = s.spawn(move || -> Result<(), String> {
            write_file_atomic(&map_dir.join("occupancy.npz"), |tmp| {
                write_occupancy_npz_file(tmp, grid_ref, &meta).map_err(|e| e.message)
            })
        });
        let et_res = (|| -> Result<(), String> {
            let (dist, gx, gy) =
                compute_esdf_2d_from_occupancy(grid_ref, rows, cols, resolution, 50)
                    .map_err(|e| e.message)?;
            let (r_esdf, r_trav) = std::thread::scope(|inner| {
                let d_ref = &dist;
                let gx_ref = &gx;
                let gy_ref = &gy;
                let h1 = inner.spawn(move || -> Result<(), String> {
                    write_file_atomic(&map_dir.join("esdf.npz"), |tmp| {
                        write_esdf_npz_file(tmp, d_ref, gx_ref, gy_ref, &meta)
                            .map_err(|e| e.message)
                    })
                });
                let h2 = inner.spawn(move || -> Result<(), String> {
                    let mut trav = occupancy_to_cost_2d(grid_ref);
                    fuse_traversability_2d_in_place(
                        &mut trav,
                        None,
                        Some(d_ref),
                        None,
                        &LtMapTraversabilityParams::default(),
                    )
                    .map_err(|e| e.message)?;
                    write_file_atomic(&map_dir.join("traversability.npz"), |tmp| {
                        write_traversability_npz_file(tmp, &trav, &meta).map_err(|e| e.message)
                    })
                });
                (h1.join().unwrap(), h2.join().unwrap())
            });
            r_esdf?;
            r_trav
        })();
        (occ_h.join().unwrap(), et_res)
    });
    occ_res?;
    esdf_trav_res?;
    Ok(meta)
}

fn sample_preview_points(points: &[LtMapPointXyz]) -> Vec<LtMapPointXyz> {
    let total = points.len() as u64;
    let mut preview = Vec::with_capacity(PREVIEW_MAX_POINTS);
    for i in 0..PREVIEW_MAX_POINTS {
        let idx = ((i as u64 * total) / (PREVIEW_MAX_POINTS as u64)) as usize;
        preview.push(points[idx]);
    }
    preview
}

fn sibling_tmp_path(target: &Path) -> PathBuf {
    let seq = SAVE_JOB_SEQ.fetch_add(1, Ordering::Relaxed);
    let mut os = target.as_os_str().to_os_string();
    os.push(format!(".tmp-{}-{seq}", std::process::id()));
    PathBuf::from(os)
}

fn write_file_atomic(
    target: &Path,
    write_fn: impl FnOnce(&Path) -> Result<(), String>,
) -> Result<(), String> {
    let tmp = sibling_tmp_path(target);
    if let Err(e) = write_fn(&tmp) {
        let _ = fs::remove_file(&tmp);
        return Err(e);
    }
    if let Err(e) = fs::OpenOptions::new()
        .write(true)
        .open(&tmp)
        .or_else(|_| File::open(&tmp))
        .and_then(|f| f.sync_data())
    {
        let _ = fs::remove_file(&tmp);
        return Err(format!("failed to sync {}: {e}", tmp.display()));
    }
    replace_file_atomic(&tmp, target)?;
    if let Some(parent) = target.parent() {
        if !parent.as_os_str().is_empty() {
            if let Ok(dir) = File::open(parent) {
                let _ = dir.sync_all();
            }
        }
    }
    Ok(())
}

fn replace_file_atomic(tmp_path: &Path, final_path: &Path) -> Result<(), String> {
    if fs::rename(tmp_path, final_path).is_ok() {
        return Ok(());
    }
    #[cfg(windows)]
    {
        let _ = fs::remove_file(final_path);
        if fs::rename(tmp_path, final_path).is_ok() {
            return Ok(());
        }
    }
    let _ = fs::remove_file(tmp_path);
    Err(format!(
        "failed to rename {} -> {}",
        tmp_path.display(),
        final_path.display()
    ))
}

fn write_preview_pcd(map_dir: &Path, points: &[LtMapPointXyz]) -> Result<(), String> {
    let preview_path = map_dir.join("preview.pcd");
    if points.len() <= PREVIEW_MAX_POINTS {
        let _ = fs::remove_file(&preview_path);
        return Ok(());
    }
    let preview = sample_preview_points(points);
    write_binary_xyz_pcd_file(&preview_path, &preview)
        .map_err(|e| format!("failed to write preview.pcd: {}", e.message))
}

/// Writes `map.pcd` as binary XYZ and maintains `preview.pcd` (uniformly sampled to
/// `PREVIEW_MAX_POINTS` when larger, removed when <= threshold).
pub fn write_map_pcd_with_preview(
    map_dir: &Path,
    points: &[LtMapPointXyz],
) -> Result<(), String> {
    let map_pcd = map_dir.join("map.pcd");
    let (pcd_res, prev_res) = std::thread::scope(|s| {
        let prev_h = s.spawn(|| write_preview_pcd(map_dir, points));
        let pcd_r = write_binary_xyz_pcd_file(&map_pcd, points)
            .map_err(|e| format!("failed to write binary map.pcd: {}", e.message));
        (
            pcd_r,
            prev_h
                .join()
                .unwrap_or_else(|_| Err("preview writer panicked".into())),
        )
    });
    pcd_res?;
    prev_res
}

/// Atomically writes `map.pcd` and `preview.pcd` via sibling temp files + rename so live
/// map directories are never truncated in place on write error or crash.
pub fn write_map_pcd_with_preview_atomic(
    map_dir: &Path,
    points: &[LtMapPointXyz],
) -> Result<(), String> {
    let stage_pcd = |target: &Path, pts: &[LtMapPointXyz], label: &str| -> Result<PathBuf, String> {
        let tmp = sibling_tmp_path(target);
        if let Err(e) = write_binary_xyz_pcd_file(&tmp, pts) {
            let _ = fs::remove_file(&tmp);
            return Err(format!("failed to write {label}: {}", e.message));
        }
        if let Ok(file) = File::open(&tmp) {
            let _ = file.sync_data();
        }
        Ok(tmp)
    };
    let map_pcd = map_dir.join("map.pcd");
    let preview_pcd = map_dir.join("preview.pcd");
    let tmp_pcd = stage_pcd(&map_pcd, points, "binary map.pcd")?;
    let tmp_preview = if points.len() > PREVIEW_MAX_POINTS {
        let preview = sample_preview_points(points);
        match stage_pcd(&preview_pcd, &preview, "preview.pcd") {
            Ok(p) => Some(p),
            Err(e) => {
                let _ = fs::remove_file(&tmp_pcd);
                return Err(e);
            }
        }
    } else {
        None
    };

    if let Err(e) = replace_file_atomic(&tmp_pcd, &map_pcd) {
        if let Some(ref p) = tmp_preview {
            let _ = fs::remove_file(p);
        }
        return Err(e);
    }
    if let Some(p) = tmp_preview {
        replace_file_atomic(&p, &preview_pcd)?;
    } else if let Err(e) = fs::remove_file(&preview_pcd) {
        if e.kind() != std::io::ErrorKind::NotFound {
            return Err(format!("failed to remove stale preview.pcd: {e}"));
        }
    }
    Ok(())
}

/// Ensures legacy or copied large maps have a downsampled `preview.pcd` beside
/// `map.pcd` so the Web UI never downloads tens of megabytes for initial display.
pub fn ensure_preview_pcd(map_dir: &Path) -> Result<bool, String> {
    let map_pcd = map_dir.join("map.pcd");
    if !map_pcd.is_file() {
        return Ok(false);
    }
    let preview_path = map_dir.join("preview.pcd");
    if let (Ok(map_meta), Ok(prev_meta)) = (fs::metadata(&map_pcd), fs::metadata(&preview_path)) {
        if prev_meta.len() > 0 {
            if let (Ok(map_m), Ok(prev_m)) = (map_meta.modified(), prev_meta.modified()) {
                if prev_m >= map_m {
                    return Ok(false);
                }
            }
        }
    }
    let count = read_pcd_declared_point_count(&map_pcd).unwrap_or(0) as usize;
    if count <= PREVIEW_MAX_POINTS {
        return Ok(false);
    }
    let sampled = load_pcd_sampled_file(&map_pcd, PREVIEW_MAX_POINTS as u64)
        .map_err(|e| format!("failed to sample map.pcd for preview: {}", e.message))?;
    if sampled.points.is_empty() {
        return Ok(false);
    }
    let tmp_path = sibling_tmp_path(&preview_path);
    write_binary_xyz_pcd_file(&tmp_path, &sampled.points)
        .map_err(|e| format!("failed to write preview.pcd temp: {}", e.message))?;
    replace_file_atomic(&tmp_path, &preview_path)?;
    Ok(true)
}

fn file_stamp(path: &Path) -> Result<(u64, i64), String> {
    let meta = fs::metadata(path).map_err(|e| format!("failed to stat {}: {e}", path.display()))?;
    let size = meta.len();
    let modified = meta
        .modified()
        .map_err(|e| format!("failed to read mtime {}: {e}", path.display()))?;
    let mtime_ns = match modified.duration_since(UNIX_EPOCH) {
        Ok(dur) => dur.as_nanos().min(i64::MAX as u128) as i64,
        Err(err) => -(err.duration().as_nanos().min(i64::MAX as u128) as i64),
    };
    Ok((size, mtime_ns))
}

fn write_bytes_atomic(final_path: &Path, bytes: &[u8]) -> Result<(), String> {
    let mut tmp_os = final_path.as_os_str().to_os_string();
    tmp_os.push(".tmp");
    let tmp_path = PathBuf::from(tmp_os);
    {
        let mut file = File::create(&tmp_path)
            .map_err(|e| format!("failed to create {}: {e}", tmp_path.display()))?;
        file.write_all(bytes)
            .and_then(|_| file.flush())
            .map_err(|e| format!("failed to write {}: {e}", tmp_path.display()))?;
    }
    replace_file_atomic(&tmp_path, final_path)
}

fn default_chunk_options() -> (f32, usize) {
    let chunk_size_m = std::env::var("LINGTU_SLAM_CHUNK_SIZE_M")
        .ok()
        .and_then(|v| v.parse::<f32>().ok())
        .map(clamp_chunk_size)
        .unwrap_or(DEFAULT_CHUNK_SIZE_M);
    let min_points = std::env::var("LINGTU_SLAM_CHUNK_MIN_POINTS")
        .ok()
        .and_then(|v| v.parse::<usize>().ok())
        .unwrap_or(DEFAULT_MIN_POINTS_FOR_CHUNKING);
    (chunk_size_m, min_points)
}

/// Pre-warms `.chunks/` (`LTCHNK01` v1) beside `pcd_path` using env/default chunking thresholds.
/// Removes any stale `.chunks/` directory when `points` falls below threshold.
pub fn prewarm_spatial_chunks(
    pcd_path: &Path,
    points: &[LtMapPointXyz],
) -> Result<bool, String> {
    prewarm_spatial_chunks_with_cancel(pcd_path, points, None)
}

/// Pre-warms `.chunks/` (`LTCHNK01` v1) beside `pcd_path`, aborting early when `cancel` is set.
pub fn prewarm_spatial_chunks_with_cancel(
    pcd_path: &Path,
    points: &[LtMapPointXyz],
    cancel: Option<&AtomicBool>,
) -> Result<bool, String> {
    let (chunk_size_m, min_points) = default_chunk_options();
    prewarm_spatial_chunks_inner(pcd_path, points, chunk_size_m, min_points, cancel)
}

/// Pre-warms `.chunks/` (`LTCHNK01` v1) beside `pcd_path` with explicit chunking options.
pub fn prewarm_spatial_chunks_with_options(
    pcd_path: &Path,
    points: &[LtMapPointXyz],
    chunk_size_m: f32,
    min_points_for_chunking: usize,
) -> Result<bool, String> {
    prewarm_spatial_chunks_inner(pcd_path, points, chunk_size_m, min_points_for_chunking, None)
}

fn prewarm_spatial_chunks_inner(
    pcd_path: &Path,
    points: &[LtMapPointXyz],
    chunk_size_m: f32,
    min_points_for_chunking: usize,
    cancel: Option<&AtomicBool>,
) -> Result<bool, String> {
    let is_cancelled = || cancel.is_some_and(|c| c.load(Ordering::Relaxed));
    if is_cancelled() {
        return Err("cancelled".into());
    }
    let (pcd_size_bytes, pcd_mtime_ns) = file_stamp(pcd_path)?;
    let plan = build_spatial_chunk_plan(
        points,
        chunk_size_m,
        min_points_for_chunking,
        pcd_size_bytes,
        pcd_mtime_ns,
    );
    if is_cancelled() {
        return Err("cancelled".into());
    }
    let chunks_dir = pcd_path
        .parent()
        .unwrap_or_else(|| Path::new("."))
        .join(".chunks");
    if !plan.should_write {
        let _ = fs::remove_dir_all(&chunks_dir);
        return Ok(false);
    }
    let _ = fs::remove_dir_all(&chunks_dir);
    fs::create_dir_all(&chunks_dir)
        .map_err(|e| format!("failed to create .chunks dir: {e}"))?;

    let workers = map_opt_worker_threads(1, 8).min(plan.tiles.len());
    if plan.tiles.len() >= 4 && workers > 1 {
        let chunk_len = plan.tiles.len().div_ceil(workers);
        let first_err: std::sync::Mutex<Option<String>> = std::sync::Mutex::new(None);
        std::thread::scope(|s| {
            let chunks_ref = &chunks_dir;
            let err_ref = &first_err;
            for slice in plan.tiles.chunks(chunk_len) {
                s.spawn(move || {
                    for tile in slice {
                        if is_cancelled() {
                            if let Ok(mut g) = err_ref.lock() {
                                if g.is_none() {
                                    *g = Some("cancelled".into());
                                }
                            }
                            return;
                        }
                        if err_ref.lock().map(|g| g.is_some()).unwrap_or(true) {
                            return;
                        }
                        let tile_path = chunks_ref.join(format!("c_{}_{}.bin", tile.cx, tile.cy));
                        if let Err(e) = write_bytes_atomic(&tile_path, &tile.payload_bytes) {
                            if let Ok(mut g) = err_ref.lock() {
                                if g.is_none() {
                                    *g = Some(e);
                                }
                            }
                            return;
                        }
                    }
                });
            }
        });
        if let Some(e) = first_err.into_inner().ok().flatten() {
            let _ = fs::remove_dir_all(&chunks_dir);
            return Err(e);
        }
    } else {
        for tile in &plan.tiles {
            if is_cancelled() {
                let _ = fs::remove_dir_all(&chunks_dir);
                return Err("cancelled".into());
            }
            let tile_path = chunks_dir.join(format!("c_{}_{}.bin", tile.cx, tile.cy));
            if let Err(e) = write_bytes_atomic(&tile_path, &tile.payload_bytes) {
                let _ = fs::remove_dir_all(&chunks_dir);
                return Err(e);
            }
        }
    }
    if is_cancelled() {
        let _ = fs::remove_dir_all(&chunks_dir);
        return Err("cancelled".into());
    }
    if let Err(e) = write_bytes_atomic(&chunks_dir.join("manifest.bin"), &plan.manifest_bytes) {
        let _ = fs::remove_dir_all(&chunks_dir);
        return Err(e);
    }
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_map_core_rs::pcd::read_pcd_declared_point_count;
    use lingtu_map_core_rs::spatial_chunks::{MANIFEST_MAGIC, MANIFEST_VERSION};
    use lingtu_map_opt_core::cloud_io::{
        read_poses, write_pcd_binary, write_poses, write_transformed_map_pcd, Keyframe,
    };
    use lingtu_map_opt_core::se3::{LtMapOptPoint, LtMapOptPose};

    static SAVE_TEST_SEQ: AtomicU64 = AtomicU64::new(1);

    fn temp_root(tag: &str) -> PathBuf {
        let seq = SAVE_TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "lingtu_maps_save_{tag}_{}_{}_{seq}",
            std::process::id(),
            now_unix_ms()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create test root");
        dir
    }

    fn assert_no_temp_dirs(root: &Path) {
        let leftovers: Vec<String> = fs::read_dir(root)
            .expect("read store root")
            .flatten()
            .filter_map(|e| e.file_name().into_string().ok())
            .filter(|n| {
                n.starts_with(".save_staging_")
                    || n.starts_with(".save_backup_")
                    || n.starts_with(".save_work_")
            })
            .collect();
        assert!(
            leftovers.is_empty(),
            "leftover temp directories in {}: {:?}",
            root.display(),
            leftovers
        );
    }

    fn seed_existing_map(store: &MapStore, map_id: &str) -> PathBuf {
        let dir = store.map_path(map_id).unwrap();
        fs::create_dir_all(&dir).unwrap();
        let seed_pts = vec![
            LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 1.0, y: 0.0, z: 0.5 },
            LtMapPointXyz { x: 0.0, y: 1.0, z: 0.5 },
        ];
        write_binary_xyz_pcd_file(&dir.join("map.pcd"), &seed_pts).unwrap();
        fs::write(dir.join(".content_epoch"), "42\n").unwrap();
        fs::write(
            dir.join("metadata.json"),
            r#"{"frame_id":"map","data_source":"seed","source_profile":"seed"}"#,
        )
        .unwrap();
        fs::write(
            dir.join("no_go.json"),
            r#"{"schema":"lingtu.no_go.v1","regions":[{"id":"z1","min":[0,0,0],"max":[1,1,1],"label":"Keep","kind":"no_go"}]}"#,
        )
        .unwrap();
        fs::write(dir.join("pois.tsv"), "dock\tmap\t1\t2\t0\t1\t0.5\t{}\n").unwrap();
        fs::write(dir.join("stairs.json"), r#"{"stairs":[{"id":"s1"}]}"#).unwrap();
        fs::write(dir.join("semantic_map.bin"), b"SEMANTIC_PAYLOAD_V1").unwrap();
        dir
    }

    fn dense_scene_patch(body_x: f64, amplitude: f32, phase: f32, with_ghost: bool) -> Vec<LtMapOptPoint> {
        let mut pts = Vec::with_capacity(47 * 47 * 3 + 21 * 21 + 4);
        let bx = body_x as f32;
        for a in -23..=23 {
            for b in -23..=23 {
                let u = (a as f32) * 0.105;
                let v = (b as f32) * 0.105;
                let noise = amplitude * (0.7 * u + 0.3 * v + phase).sin();
                pts.push(LtMapOptPoint {
                    x: u - bx,
                    y: v,
                    z: noise,
                    intensity: 1.0,
                });
                pts.push(LtMapOptPoint {
                    x: u - bx,
                    y: -2.2 + noise,
                    z: v,
                    intensity: 1.0,
                });
                pts.push(LtMapOptPoint {
                    x: 2.4 + noise - bx,
                    y: u,
                    z: v,
                    intensity: 1.0,
                });
            }
        }
        // Dense 0.05m wall patch at world x = 2.4 so DUFO rays clear the ghost voxel cleanly.
        for iy in -10..=10 {
            for iz in -10..=10 {
                pts.push(LtMapOptPoint {
                    x: 2.4 - bx,
                    y: (iy as f32) * 0.05,
                    z: (iz as f32) * 0.05,
                    intensity: 1.0,
                });
            }
        }
        if with_ghost {
            pts.push(LtMapOptPoint {
                x: 1.225 - bx,
                y: 0.025,
                z: 0.025,
                intensity: 1.0,
            });
        }
        pts
    }

    fn small_scene_patch(body_x: f64, phase: f32) -> Vec<LtMapOptPoint> {
        let mut pts = Vec::with_capacity(11 * 11 * 3);
        let bx = body_x as f32;
        for a in -5..=5 {
            for b in -5..=5 {
                let u = (a as f32) * 0.3;
                let v = (b as f32) * 0.3;
                let noise = 0.005 * (0.7 * u + 0.3 * v + phase).sin();
                pts.push(LtMapOptPoint { x: u - bx, y: v, z: noise, intensity: 1.0 });
                pts.push(LtMapOptPoint { x: u - bx, y: -2.2 + noise, z: v, intensity: 1.0 });
                pts.push(LtMapOptPoint { x: 2.4 + noise - bx, y: u, z: v, intensity: 1.0 });
            }
        }
        pts
    }

    // Verifies atomic overwrite preserves annotations and failed commits leave existing map untouched.
    #[test]
    fn atomic_overwrite_and_rollback() {
        let tmp = temp_root("atomic_rollback");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let existing_dir = seed_existing_map(&store, "site_a");

        let orig_pcd = fs::read(existing_dir.join("map.pcd")).unwrap();
        let orig_epoch = fs::read_to_string(existing_dir.join(".content_epoch")).unwrap();
        let orig_nogo = fs::read_to_string(existing_dir.join("no_go.json")).unwrap();
        let orig_pois = fs::read_to_string(existing_dir.join("pois.tsv")).unwrap();
        let orig_stairs = fs::read_to_string(existing_dir.join("stairs.json")).unwrap();
        let orig_sem = fs::read(existing_dir.join("semantic_map.bin")).unwrap();

        let check_untouched = || {
            assert_eq!(fs::read(existing_dir.join("map.pcd")).unwrap(), orig_pcd);
            assert_eq!(fs::read_to_string(existing_dir.join(".content_epoch")).unwrap(), orig_epoch);
            assert_eq!(fs::read_to_string(existing_dir.join("no_go.json")).unwrap(), orig_nogo);
            assert_eq!(fs::read_to_string(existing_dir.join("pois.tsv")).unwrap(), orig_pois);
            assert_eq!(fs::read_to_string(existing_dir.join("stairs.json")).unwrap(), orig_stairs);
            assert_eq!(fs::read(existing_dir.join("semantic_map.bin")).unwrap(), orig_sem);
            assert_no_temp_dirs(store.root_dir());
        };

        // 1. Corrupt source PCD fails without modifying existing map.
        let bad_cap = tmp.join("cap_bad");
        fs::create_dir_all(&bad_cap).unwrap();
        fs::write(bad_cap.join("map.pcd"), b"not a valid pcd").unwrap();
        assert!(commit_captured_map(&store, "site_a", &bad_cap, &bad_cap.join("map.pcd"), "map").is_err());
        check_untouched();

        // 2. Empty (0-point) PCD fails mid-pipeline without modifying existing map.
        let empty_cap = tmp.join("cap_empty");
        fs::create_dir_all(&empty_cap).unwrap();
        write_binary_xyz_pcd_file(&empty_cap.join("map.pcd"), &[]).unwrap();
        assert!(commit_captured_map(&store, "site_a", &empty_cap, &empty_cap.join("map.pcd"), "map").is_err());
        check_untouched();

        // 3. Corrupt poses.txt fails PGO cleanly without modifying existing map.
        let corrupt_cap = tmp.join("cap_corrupt_poses");
        fs::create_dir_all(corrupt_cap.join("patches")).unwrap();
        write_binary_xyz_pcd_file(
            &corrupt_cap.join("map.pcd"),
            &[LtMapPointXyz { x: 1.0, y: 2.0, z: 0.0 }],
        )
        .unwrap();
        write_pcd_binary(&corrupt_cap.join("patches").join("0.pcd"), &small_scene_patch(0.0, 0.0)).unwrap();
        fs::write(corrupt_cap.join("poses.txt"), "0.pcd nan 0 0 1 0 0 0\n").unwrap();
        assert!(commit_captured_map(&store, "site_a", &corrupt_cap, &corrupt_cap.join("map.pcd"), "map").is_err());
        check_untouched();

        // 4. Direct atomic_commit_dir failure restores backup cleanly when staging rename fails.
        let missing_staging = crate::store::TempDirGuard::new(store.root_dir().join(".save_staging_nonexistent"));
        assert!(atomic_commit_dir(store.root_dir(), "site_a", missing_staging, &existing_dir, true).is_err());
        check_untouched();

        // 5. Valid overwrite commits new map and preserves all existing user annotations.
        let good_cap = tmp.join("cap_good");
        fs::create_dir_all(&good_cap).unwrap();
        let new_pts: Vec<LtMapPointXyz> = (0..64)
            .map(|i| LtMapPointXyz {
                x: (i % 8) as f32 * 0.2,
                y: (i / 8) as f32 * 0.2,
                z: if i % 5 == 0 { 0.6 } else { 0.0 },
            })
            .collect();
        write_binary_xyz_pcd_file(&good_cap.join("map.pcd"), &new_pts).unwrap();
        let (new_epoch, new_count) =
            commit_captured_map(&store, "site_a", &good_cap, &good_cap.join("map.pcd"), "map")
                .expect("valid overwrite commit");
        assert!(new_epoch > 42);
        assert_eq!(new_count, new_pts.len() as u64);
        assert_eq!(fs::read_to_string(existing_dir.join("no_go.json")).unwrap(), orig_nogo);
        assert_eq!(fs::read_to_string(existing_dir.join("pois.tsv")).unwrap(), orig_pois);
        assert_eq!(fs::read_to_string(existing_dir.join("stairs.json")).unwrap(), orig_stairs);
        assert_eq!(fs::read(existing_dir.join("semantic_map.bin")).unwrap(), orig_sem);
        assert!(existing_dir.join("occupancy.npz").is_file());
        assert!(existing_dir.join("esdf.npz").is_file());
        assert!(existing_dir.join("traversability.npz").is_file());
        assert_no_temp_dirs(store.root_dir());

        let _ = fs::remove_dir_all(&tmp);
    }

    // End-to-end SaveMap commit with closed-loop patches/ + poses.txt verifying PGO, DUFO clean,
    // >150k preview.pcd, .chunks/, 2D grids, metadata, content_epoch, and zero leftover temp dirs.
    #[test]
    fn commit_pgo_dufo_and_artifacts() {
        let tmp = temp_root("pgo_dufo_e2e");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let capture_dir = tmp.join("capture");
        let patches_dir = capture_dir.join("patches");
        fs::create_dir_all(&patches_dir).unwrap();

        let mut positions = Vec::new();
        for x in 0..=12 {
            positions.push(x as f64);
        }
        for x in (0..=11).rev() {
            positions.push(x as f64);
        }
        let mut poses_txt = String::new();
        let mut ts_txt = String::new();
        for (idx, &pos) in positions.iter().enumerate() {
            let name = format!("{idx}.pcd");
            let est_x = pos + 0.005 * (idx as f64);
            poses_txt.push_str(&format!("{name} {est_x} 0 0 1 0 0 0\n"));
            ts_txt.push_str(&format!("{name} {:.9}\n", 1000.0 + idx as f64));
            let patch = dense_scene_patch(pos, 0.006, (idx as f32) * 0.37, idx == 0);
            write_pcd_binary(&patches_dir.join(&name), &patch).unwrap();
        }
        fs::write(capture_dir.join("poses.txt"), &poses_txt).unwrap();
        fs::write(capture_dir.join("keyframes.timestamps.txt"), &ts_txt).unwrap();
        fs::write(capture_dir.join("scan_origin.txt"), "lidar_origin_in_patch 0 0 0\n").unwrap();
        write_pcd_binary(
            &capture_dir.join("map.pcd"),
            &dense_scene_patch(0.0, 0.0, 0.0, true),
        )
        .unwrap();

        let (epoch, committed_pts) = commit_captured_map(
            &store,
            "loop_site",
            &capture_dir,
            &capture_dir.join("map.pcd"),
            "map",
        )
        .expect("commit closed-loop capture");
        assert!(epoch > 0);
        assert!(
            committed_pts > PREVIEW_MAX_POINTS as u64,
            "expected >150k committed points, got {committed_pts}"
        );

        let map_dir = store.map_path("loop_site").unwrap();
        // Raw capture directory must remain pristine.
        assert_eq!(fs::read_to_string(capture_dir.join("poses.txt")).unwrap(), poses_txt);

        // PGO executed and reduced drift on the closed trajectory.
        let opt_report: Value = serde_json::from_str(
            &fs::read_to_string(map_dir.join("map_optimization.json")).unwrap(),
        )
        .unwrap();
        assert_eq!(opt_report["success"], true);
        assert_eq!(opt_report["performed"], true);
        assert_eq!(opt_report["code"], "optimized");
        assert_eq!(opt_report["converged"], true);
        let raw_kfs = read_poses(&capture_dir.join("poses.txt")).unwrap();
        let opt_kfs = read_poses(&map_dir.join("poses.txt")).unwrap();
        assert_eq!(opt_kfs.len(), raw_kfs.len());
        let raw_end_err = raw_kfs.last().unwrap().pose.x.abs();
        let opt_end_err = opt_kfs.last().unwrap().pose.x.abs();
        assert!(
            opt_end_err < raw_end_err,
            "expected PGO to reduce loop drift: raw={raw_end_err}, opt={opt_end_err}"
        );

        // DUFO dynamic cleaning ran after PGO and omitted duplicate backup/removed PCDs by default.
        assert!(!map_dir.join("map.before_clean.pcd").exists());
        assert!(!map_dir.join("map.removed.pcd").exists());

        // Core, preview, spatial chunks, 2D grids, metadata, and epoch all exist & match.
        let pcd_path = map_dir.join("map.pcd");
        assert!(pcd_path.is_file());
        assert!(map_dir.join("preview.pcd").is_file());
        assert_eq!(
            read_pcd_declared_point_count(&map_dir.join("preview.pcd")).unwrap(),
            PREVIEW_MAX_POINTS as u64
        );
        let manifest_bytes = fs::read(map_dir.join(".chunks").join("manifest.bin")).unwrap();
        assert!(manifest_bytes.len() >= 72);
        assert_eq!(&manifest_bytes[0..8], &MANIFEST_MAGIC);
        assert_eq!(u32::from_le_bytes(manifest_bytes[8..12].try_into().unwrap()), MANIFEST_VERSION);
        let stored_size = u64::from_le_bytes(manifest_bytes[16..24].try_into().unwrap());
        let stored_pts = u64::from_le_bytes(manifest_bytes[32..40].try_into().unwrap());
        assert_eq!(stored_size, fs::metadata(&pcd_path).unwrap().len());
        assert_eq!(stored_pts, committed_pts);

        for name in [
            "occupancy.npz",
            "esdf.npz",
            "traversability.npz",
            "trajectory.txt",
            "metadata.json",
            ".content_epoch",
        ] {
            let p = map_dir.join(name);
            assert!(
                fs::metadata(&p).map(|m| m.is_file() && m.len() > 0).unwrap_or(false),
                "missing or empty artifact: {name}"
            );
        }
        let meta: Value =
            serde_json::from_str(&fs::read_to_string(map_dir.join("metadata.json")).unwrap())
                .unwrap();
        assert_eq!(meta["frame_id"], "map");
        assert_eq!(meta["pgo"]["performed"], true);
        assert_eq!(meta["dynamic_clean"]["applied"], true);
        assert!(meta["dynamic_clean"]["removed_points"].as_u64().unwrap() >= 1);
        assert_eq!(
            fs::read_to_string(map_dir.join(".content_epoch")).unwrap().trim(),
            epoch.to_string()
        );
        assert_no_temp_dirs(store.root_dir());

        let _ = fs::remove_dir_all(&tmp);
    }

    // Required dynamic filter failure on a scan bundle aborts before staging, surfaces the
    // DUFO reason/message, marks the SaveCoordinator job FAILED, and leaves existing maps intact.
    #[test]
    fn required_dufo_fails_closed() {
        let tmp = temp_root("dufo_req_fail");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let existing_dir = seed_existing_map(&store, "site_a");

        let orig_pcd = fs::read(existing_dir.join("map.pcd")).unwrap();
        let orig_epoch = fs::read_to_string(existing_dir.join(".content_epoch")).unwrap();
        let orig_meta = fs::read_to_string(existing_dir.join("metadata.json")).unwrap();
        let orig_nogo = fs::read_to_string(existing_dir.join("no_go.json")).unwrap();

        let assert_preserved = || {
            assert_eq!(fs::read(existing_dir.join("map.pcd")).unwrap(), orig_pcd);
            assert_eq!(
                fs::read_to_string(existing_dir.join(".content_epoch")).unwrap(),
                orig_epoch
            );
            assert_eq!(
                fs::read_to_string(existing_dir.join("metadata.json")).unwrap(),
                orig_meta
            );
            assert_eq!(
                fs::read_to_string(existing_dir.join("no_go.json")).unwrap(),
                orig_nogo
            );
            assert_no_temp_dirs(store.root_dir());
        };

        // 1. Scan bundle missing scan_origin.txt triggers DUFO missing_sensor_origin failure.
        let missing_origin_cap = tmp.join("cap_missing_origin");
        fs::create_dir_all(missing_origin_cap.join("patches")).unwrap();
        let patch0 = small_scene_patch(0.0, 0.0);
        write_pcd_binary(&missing_origin_cap.join("map.pcd"), &patch0).unwrap();
        write_pcd_binary(&missing_origin_cap.join("patches").join("0.pcd"), &patch0).unwrap();
        fs::write(missing_origin_cap.join("poses.txt"), "0.pcd 0 0 0 1 0 0 0\n").unwrap();

        let mut phases = Vec::new();
        let err = commit_captured_map_with_cancel_and_semantics(
            &store,
            "site_a",
            &missing_origin_cap,
            &missing_origin_cap.join("map.pcd"),
            "map",
            false,
            None,
            None,
            DynamicFilterPolicy {
                enabled: true,
                required: true,
            },
            |phase, _, _| phases.push(phase.to_owned()),
        )
        .unwrap_err();
        assert!(
            err.contains("missing_sensor_origin") && err.contains("scan_origin.txt"),
            "expected actionable DUFO reason & message, got: {err}"
        );
        assert!(
            !phases.iter().any(|p| matches!(p.as_str(), "BUILD_ARTIFACTS" | "VERIFY" | "COMMIT")),
            "must fail before staging/commit, saw phases: {phases:?}"
        );
        assert_preserved();

        // 2. Scan bundle with valid scan_origin.txt but corrupt patch PCD also fails closed.
        let corrupt_patch_cap = tmp.join("cap_corrupt_patch");
        fs::create_dir_all(corrupt_patch_cap.join("patches")).unwrap();
        write_pcd_binary(&corrupt_patch_cap.join("map.pcd"), &patch0).unwrap();
        fs::write(corrupt_patch_cap.join("patches").join("0.pcd"), b"CORRUPT_PATCH").unwrap();
        fs::write(corrupt_patch_cap.join("poses.txt"), "0.pcd 0 0 0 1 0 0 0\n").unwrap();
        fs::write(
            corrupt_patch_cap.join("scan_origin.txt"),
            "lidar_origin_in_patch 0 0 0\n",
        )
        .unwrap();

        let corrupt_err = commit_captured_map_with_cancel_and_semantics(
            &store,
            "site_a",
            &corrupt_patch_cap,
            &corrupt_patch_cap.join("map.pcd"),
            "map",
            false,
            None,
            None,
            DynamicFilterPolicy {
                enabled: true,
                required: true,
            },
            |_, _, _| {},
        )
        .unwrap_err();
        assert!(
            corrupt_err.contains("required dynamic filter failed")
                && corrupt_err.contains("exception"),
            "unexpected corrupt-patch error: {corrupt_err}"
        );
        assert_preserved();

        // 3. SaveCoordinator propagates the required-filter error as FAILED instead of SUCCEEDED.
        let mut sc = SaveCoordinator::new(store.clone(), SaveCoordinatorConfig::default());
        let saved: Value =
            serde_json::from_str(&sc.save_map_json("req-dufo-req", "site_a", true)).unwrap();
        let job_id = saved["status"]["job_id"].as_str().unwrap().to_owned();
        let req = sc.drain_outbound_requests().pop().unwrap();
        let cap_pcd = PathBuf::from(&req.output_path);
        let cap_dir = cap_pcd.parent().unwrap();
        fs::create_dir_all(cap_dir.join("patches")).unwrap();
        write_pcd_binary(&cap_pcd, &patch0).unwrap();
        write_pcd_binary(&cap_dir.join("patches").join("0.pcd"), &patch0).unwrap();
        fs::write(cap_dir.join("poses.txt"), "0.pcd 0 0 0 1 0 0 0\n").unwrap();
        let work = sc
            .handle_snapshot_ack_async(&msg::SlamMapSnapshotAck {
                request_id: req.request_id,
                map_id: req.map_id,
                product_session_id: req.product_session_id,
                output_path: req.output_path,
                success: true,
                frame_id: "map".into(),
                point_count: patch0.len() as u64,
                ..Default::default()
            })
            .expect("commit work");
        let commit_res = commit_captured_map_with_cancel_and_semantics(
            &work.store,
            &work.map_id,
            &work.capture_dir,
            &work.src_pcd,
            &work.frame_id,
            work.force_reoptimize,
            Some(work.cancel.as_ref()),
            work.terrain_semantics.as_ref(),
            DynamicFilterPolicy {
                enabled: true,
                required: true,
            },
            |_, _, _| {},
        );
        assert!(sc.finish_commit_job(&job_id, commit_res).is_err());
        let st: Value = serde_json::from_str(&sc.get_status_json(&job_id)).unwrap();
        assert_eq!(st["status"]["state"], "FAILED");
        assert_eq!(st["status"]["reason_code"], "save_commit_failed");
        assert!(st["status"]["message"]
            .as_str()
            .unwrap_or("")
            .contains("missing_sensor_origin"));
        assert_preserved();

        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn save_commit_prebuilds_toponav_cache() {
        let tmp = std::env::temp_dir().join(format!(
            "lingtu_save_prebuild_{}_{}",
            std::process::id(),
            now_unix_ms()
        ));
        let _ = fs::remove_dir_all(&tmp);
        fs::create_dir_all(&tmp).unwrap();
        let store = MapStore::new(&tmp).unwrap();
        let cap = tmp.join("cap");
        fs::create_dir_all(&cap).unwrap();
        let mut pts = Vec::new();
        for ix in 0..20 {
            for iy in 0..20 {
                pts.push(LtMapPointXyz {
                    x: ix as f32 * 0.10,
                    y: iy as f32 * 0.10,
                    z: 0.0,
                });
            }
        }
        write_binary_xyz_pcd_file(&cap.join("map.pcd"), &pts).unwrap();
        fs::write(&cap.join("poses.txt"), "0.pcd 0.5 0.5 0.40 1 0 0 0\n1.pcd 1.2 0.5 0.40 1 0 0 0\n")
            .unwrap();

        let summary = commit_captured_map_with_cancel_and_semantics(
            &store,
            "prebuild_site",
            &cap,
            &cap.join("map.pcd"),
            "map",
            false,
            None,
            None,
            DynamicFilterPolicy::default(),
            |_, _, _| {},
        )
        .expect("commit succeeds");

        let map_dir = store.root_dir().join("prebuild_site");
        let meta_text = fs::read_to_string(map_dir.join("metadata.json"))
            .expect("metadata written");
        let meta: Value = serde_json::from_str(&meta_text).expect("valid metadata json");
        assert!(meta.get("toponav_prebuild").is_some(), "metadata records toponav_prebuild");
        assert!(
            summary.source_report.get("toponav_prebuild").is_some(),
            "source_report records toponav_prebuild"
        );
        // When toponav3d_headless is built in the cargo target dir, `.nav/profile-*.bin`
        // is compiled and committed atomically alongside `map.pcd`.
        if resolve_toponav_prebuild_binary().ok().flatten().is_some() {
            assert_eq!(meta["toponav_prebuild"]["performed"], json!(true));
            let nav_dir = map_dir.join(".nav");
            let has_bin = fs::read_dir(&nav_dir)
                .ok()
                .into_iter()
                .flatten()
                .filter_map(Result::ok)
                .any(|e| {
                    e.file_name()
                        .to_str()
                        .is_some_and(|n| n.starts_with("profile-") && n.ends_with(".bin"))
                });
            assert!(has_bin, "expected prebuilt .nav/profile-*.bin in committed map dir");
        }
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn session_glass_planes_parse_dedup_and_clear() {
        let mut acc = SessionGlassPlanes::new();
        let payload1 = br#"{"schema":"glass_planes_v1","planes":[{"p0":[3.0,-1.0],"p1":[3.0,1.0],"z_min":0.2,"z_max":1.4}]}"#;
        let payload2 = br#"{"schema":"glass_planes_v1","planes":[{"p0":[3.04,0.8],"p1":[3.04,2.2],"z_min":0.15,"z_max":1.5},{"p0":[-2.0,4.0],"p1":[1.0,4.0],"z_min":0.2,"z_max":1.6}]}"#;
        assert_eq!(acc.ingest_json(payload1), 1);
        assert_eq!(acc.ingest_json(payload2), 1);
        let snap = acc.snapshot();
        assert_eq!(snap.len(), 2);
        // First plane extended collinearly from y=-1.0..1.0 to y=-1.0..2.2.
        assert!((snap[0].p0[1] - (-1.0)).abs() < 1e-6);
        assert!((snap[0].p1[1] - 2.2).abs() < 1e-6);
        assert!((snap[0].z_min - 0.15).abs() < 1e-6);
        assert!((snap[0].z_max - 1.5).abs() < 1e-6);
        acc.clear();
        assert!(acc.snapshot().is_empty());
    }

    #[test]
    fn save_commit_persists_glass_barriers() {
        let tmp = temp_root("glass_commit");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let cap_dir = tmp.join("cap");
        fs::create_dir_all(&cap_dir).unwrap();
        let src_pcd = cap_dir.join("map.pcd");
        write_binary_xyz_pcd_file(
            &src_pcd,
            &[
                LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
                LtMapPointXyz { x: 1.0, y: 0.0, z: 0.0 },
                LtMapPointXyz { x: 1.0, y: 1.0, z: 0.0 },
            ],
        )
        .unwrap();
        let work = SaveCommitWork {
            job_id: "job-glass".into(),
            store: store.clone(),
            map_id: "office_glass".into(),
            capture_dir: cap_dir,
            src_pcd,
            frame_id: "map".into(),
            force_reoptimize: false,
            clone_from_dir: None,
            cancel: Arc::new(AtomicBool::new(false)),
            terrain_semantics: None,
            external_glass_planes: vec![
                ExternalGlassPlane {
                    p0: [2.0, -1.0],
                    p1: [2.0, 1.5],
                    z_min: 0.15,
                    z_max: 1.45,
                    is_door: false,
                },
                ExternalGlassPlane {
                    p0: [3.5, -0.5],
                    p1: [3.5, 0.5],
                    z_min: 0.15,
                    z_max: 1.60,
                    is_door: true,
                },
            ],
            scene_type: SceneType::Indoor,
            capture_bundle: None,
        };
        let summary = run_commit_work(&work).expect("commit with glass planes");
        assert!(summary.point_count >= 3);
        let glass_path = store
            .root_dir()
            .join("office_glass")
            .join(GLASS_BARRIERS_FILENAME);
        let loaded = lingtu_map_core_rs::glass_barriers::read_glass_barriers_file(&glass_path, "map")
            .expect("read glass.json")
            .expect("glass.json exists");
        assert_eq!(loaded.len(), 2);
        assert_eq!(loaded[0].kind, GlassBarrierKind::Wall);
        assert_eq!(loaded[1].kind, GlassBarrierKind::Door);
        assert_eq!(loaded[0].source, "rgbd");
        let _ = fs::remove_dir_all(&tmp);
    }

    // SaveMap commit audits the saved cloud, excises detached ghosts, and writes map_audit.json atomically.
    #[test]
    fn save_commit_audits_and_repairs_ghosts() {
        let tmp = temp_root("audit_commit");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let cap_dir = tmp.join("cap");
        fs::create_dir_all(&cap_dir).unwrap();

        let mut pts = Vec::new();
        for ix in 0..=50 {
            for iy in 0..=30 {
                pts.push(LtMapPointXyz {
                    x: ix as f32 * 0.10,
                    y: iy as f32 * 0.10,
                    z: 0.0,
                });
            }
        }
        for iz in 0..=22 {
            let z = iz as f32 * 0.10;
            for ix in 0..=50 {
                pts.push(LtMapPointXyz { x: ix as f32 * 0.10, y: 0.0, z });
                pts.push(LtMapPointXyz { x: ix as f32 * 0.10, y: 3.0, z });
            }
        }
        let clean_len = pts.len() as u64;
        // Inject a detached floating torso ghost suspended 0.65..1.45 m above the floor.
        for dx in -1..=1 {
            for dy in -1..=1 {
                for iz in 0..=8 {
                    pts.push(LtMapPointXyz {
                        x: 2.5 + dx as f32 * 0.08,
                        y: 1.5 + dy as f32 * 0.08,
                        z: 0.65 + iz as f32 * 0.10,
                    });
                }
            }
        }

        let src_pcd = cap_dir.join("map.pcd");
        write_binary_xyz_pcd_file(&src_pcd, &pts).unwrap();
        let work = SaveCommitWork {
            job_id: "job-audit".into(),
            store: store.clone(),
            map_id: "audited_hall".into(),
            capture_dir: cap_dir,
            src_pcd,
            frame_id: "map".into(),
            force_reoptimize: false,
            clone_from_dir: None,
            cancel: Arc::new(AtomicBool::new(false)),
            terrain_semantics: None,
            external_glass_planes: Vec::new(),
            scene_type: SceneType::Indoor,
            capture_bundle: None,
        };

        let summary = run_commit_work(&work).expect("commit audited map");
        assert_eq!(
            summary.point_count, clean_len,
            "audit={}",
            summary.source_report["audit"]
        );

        let audit_path = store
            .root_dir()
            .join("audited_hall")
            .join(MAP_AUDIT_FILENAME);
        let audit_raw = fs::read_to_string(&audit_path).expect("read map_audit.json");
        let audit: Value = serde_json::from_str(&audit_raw).expect("parse map_audit.json");
        assert_eq!(audit["schema_version"], "lingtu.map.audit.v1");
        assert_eq!(audit["status"], "repaired");
        assert_eq!(audit["label"], "已自动修复");
        assert_eq!(audit["repaired"], true);
        assert_eq!(audit["rolled_back"], false);
        assert!(audit["removed_ghost_pts"].as_u64().unwrap() > 0);
        assert!(audit["walkable_retention"].as_f64().unwrap() >= 0.98);
        assert_eq!(summary.source_report["audit"]["status"], "repaired");
        let _ = fs::remove_dir_all(&tmp);
    }

    // End-to-end outdoor SaveCommitWork stages calibration.json, trajectory_tum.txt (xyzw),
    // gnss.csv, RFC 7946 trajectory.geojson, georef.json, gnss_priors.txt, and SLERP-realigned depth/.
    #[test]
    fn save_commit_full_outdoor_capture_bundle() {
        use crate::capture_bundle::{
            encode_gray16_png, read_depth_index_csv, write_depth_index_csv_atomic,
            CameraIntrinsics, CaptureBundleSnapshot, DepthKeyframeEntry, GnssSample,
            CALIBRATION_FILENAME, CALIBRATION_SCHEMA_VERSION, DEPTH_DIRNAME, DEPTH_INDEX_FILENAME,
            GEOREF_FILENAME, GNSS_CSV_FILENAME, GNSS_CSV_HEADER_BASE, GNSS_PRIORS_FILENAME,
            TRAJECTORY_GEOJSON_FILENAME, TRAJECTORY_TUM_FILENAME,
        };

        let tmp = temp_root("outdoor_bundle");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let cap_dir = tmp.join("cap");
        let depth_dir = cap_dir.join(DEPTH_DIRNAME);
        fs::create_dir_all(&depth_dir).unwrap();

        let mut pts = Vec::new();
        for ix in 0..=40 {
            for iy in 0..=30 {
                pts.push(LtMapPointXyz {
                    x: ix as f32 * 0.10,
                    y: iy as f32 * 0.10,
                    z: 0.0,
                });
            }
        }
        let src_pcd = cap_dir.join("map.pcd");
        write_binary_xyz_pcd_file(&src_pcd, &pts).unwrap();

        // Poses in legacy LingTu wxyz format (rotates 0 -> 90 deg yaw over t=100..102 s).
        let ang90 = std::f64::consts::FRAC_PI_2;
        let qw1 = (ang90 * 0.5).cos();
        let qz1 = (ang90 * 0.5).sin();
        fs::write(
            cap_dir.join("poses.txt"),
            format!(
                "0.pcd 0.0 0.0 0.4 1.0 0.0 0.0 0.0\n\
                 1.pcd 4.0 2.0 0.6 {qw1:.12} 0.0 0.0 {qz1:.12}\n"
            ),
        )
        .unwrap();
        fs::write(
            cap_dir.join("keyframes.timestamps.txt"),
            "0.pcd 100.000000000\n1.pcd 102.000000000\n",
        )
        .unwrap();
        fs::write(
            cap_dir.join(GEOREF_FILENAME),
            r#"{"origin_lat": 31.2304, "origin_lon": 121.4737, "origin_alt": 12.0}"#,
        )
        .unwrap();
        fs::write(cap_dir.join(GNSS_PRIORS_FILENAME), "0 0.0 0.0 0.0 0.05\n").unwrap();

        // Seed 16-bit depth PNG and pre-PGO index.csv at midpoint t=101.0s.
        let png_bytes = encode_gray16_png(4, 4, &[1200u16; 16]);
        fs::write(depth_dir.join("000000.png"), &png_bytes).unwrap();
        write_depth_index_csv_atomic(
            &depth_dir.join(DEPTH_INDEX_FILENAME),
            &[DepthKeyframeEntry {
                kf_id: 0,
                timestamp_s: 101.0,
                depth_file: "000000.png".into(),
                tx: 0.1,
                ty: 0.1,
                tz: 0.1,
                qx: 0.0,
                qy: 0.0,
                qz: 0.0,
                qw: 1.0,
                valid_ratio: 1.0,
            }],
        )
        .unwrap();

        let snapshot = CaptureBundleSnapshot {
            gnss_samples: vec![
                GnssSample {
                    timestamp_s: 100.0,
                    lat_deg: 31.2304,
                    lon_deg: 121.4737,
                    alt_m: 12.5,
                    fix_type: 4,
                    num_sat: 24,
                    num_sat_used: 18,
                    hdop: 0.6,
                    rtcm_age_s: 0.4,
                    cov_xx: 0.01,
                    cov_yy: 0.01,
                    cov_zz: 0.03,
                    yaw_enu_rad: None,
                    yaw_std_rad: None,
                },
                GnssSample {
                    timestamp_s: 102.0,
                    lat_deg: 31.2306,
                    lon_deg: 121.4740,
                    alt_m: 12.8,
                    fix_type: 4,
                    num_sat: 24,
                    num_sat_used: 18,
                    hdop: 0.6,
                    rtcm_age_s: 0.5,
                    cov_xx: 0.01,
                    cov_yy: 0.01,
                    cov_zz: 0.03,
                    yaw_enu_rad: None,
                    yaw_std_rad: None,
                },
            ],
            camera_intrinsics: Some(CameraIntrinsics {
                width: 640,
                height: 480,
                fx: 612.0,
                fy: 613.0,
                cx: 321.0,
                cy: 239.0,
                depth_scale_m: 0.001,
                distortion_model: "plumb_bob".into(),
                distortion: [0.01, -0.02, 0.0, 0.0, 0.0],
                source: "camera_info".into(),
            }),
            depth_source_dir: Some(depth_dir),
        };

        let work = SaveCommitWork {
            job_id: "job-outdoor-full".into(),
            store: store.clone(),
            map_id: "campus_quad".into(),
            capture_dir: cap_dir,
            src_pcd,
            frame_id: "map".into(),
            force_reoptimize: false,
            clone_from_dir: None,
            cancel: Arc::new(AtomicBool::new(false)),
            terrain_semantics: None,
            external_glass_planes: Vec::new(),
            scene_type: SceneType::Outdoor,
            capture_bundle: Some(snapshot),
        };

        let summary = run_commit_work(&work).expect("commit outdoor bundle");
        assert!(summary.point_count >= 1000);
        let map_dir = store.map_path("campus_quad").unwrap();

        // 1. calibration.json
        let cal: Value =
            serde_json::from_str(&fs::read_to_string(map_dir.join(CALIBRATION_FILENAME)).unwrap())
                .unwrap();
        assert_eq!(cal["schema_version"], CALIBRATION_SCHEMA_VERSION);
        assert_eq!(cal["scene_type"], "outdoor");
        assert_eq!(cal["camera_intrinsics"]["fx"], 612.0);
        assert_eq!(cal["camera_intrinsics"]["source"], "camera_info");

        // 2. trajectory_tum.txt (wxyz -> xyzw)
        let tum = fs::read_to_string(map_dir.join(TRAJECTORY_TUM_FILENAME)).unwrap();
        let tum_lines: Vec<&str> = tum.lines().collect();
        assert_eq!(tum_lines[0], "# timestamp tx ty tz qx qy qz qw");
        let row1: Vec<f64> = tum_lines[2]
            .split_whitespace()
            .map(|s| s.parse::<f64>().unwrap())
            .collect();
        assert!((row1[6] - qz1).abs() < 1e-6);
        assert!((row1[7] - qw1).abs() < 1e-6);

        // 3. gnss.csv + RFC 7946 trajectory.geojson + georef.json + gnss_priors.txt
        let csv = fs::read_to_string(map_dir.join(GNSS_CSV_FILENAME)).unwrap();
        assert_eq!(csv.lines().next().unwrap(), GNSS_CSV_HEADER_BASE);
        assert_eq!(csv.lines().count(), 3);
        let geo: Value = serde_json::from_str(
            &fs::read_to_string(map_dir.join(TRAJECTORY_GEOJSON_FILENAME)).unwrap(),
        )
        .unwrap();
        assert_eq!(geo["type"], "FeatureCollection");
        assert_eq!(geo["features"][0]["geometry"]["type"], "LineString");
        assert_eq!(geo["features"][0]["geometry"]["coordinates"][0][0], 121.4737);
        assert!(map_dir.join(GEOREF_FILENAME).is_file());
        assert!(map_dir.join(GNSS_PRIORS_FILENAME).is_file());

        // 4. depth/000000.png + SLERP-realigned depth/index.csv at midpoint t=101.0s
        assert!(map_dir.join(DEPTH_DIRNAME).join("000000.png").is_file());
        let aligned =
            read_depth_index_csv(&map_dir.join(DEPTH_DIRNAME).join(DEPTH_INDEX_FILENAME)).unwrap();
        assert_eq!(aligned.len(), 1);
        assert!((aligned[0].tx - 2.0).abs() < 1e-6);
        assert!((aligned[0].ty - 1.0).abs() < 1e-6);
        assert!((aligned[0].tz - 0.5).abs() < 1e-6);
        assert!((aligned[0].qz - (std::f64::consts::FRAC_PI_4 * 0.5).sin()).abs() < 1e-6);
        assert!((aligned[0].qw - (std::f64::consts::FRAC_PI_4 * 0.5).cos()).abs() < 1e-6);

        // 5. metadata.json capture block & map_audit.json pass
        let meta: Value =
            serde_json::from_str(&fs::read_to_string(map_dir.join("metadata.json")).unwrap())
                .unwrap();
        assert_eq!(meta["scene_type"], "outdoor");
        assert_eq!(meta["capture"]["scene_type"], "outdoor");
        assert_eq!(meta["capture"]["depth_frames"], 1);
        assert_eq!(meta["capture"]["gnss_samples"], 2);
        assert_eq!(meta["capture"]["has_calibration"], true);
        assert_eq!(meta["capture"]["has_trajectory_tum"], true);
        assert_eq!(meta["capture"]["has_geojson"], true);
        assert_eq!(meta["capture"]["has_georef"], true);

        let audit: Value =
            serde_json::from_str(&fs::read_to_string(map_dir.join(MAP_AUDIT_FILENAME)).unwrap())
                .unwrap();
        assert_eq!(audit["scene_type"], "outdoor");
        assert_eq!(audit["status"], "pass");
        assert_eq!(audit["label"], "建图合格");

        let _ = fs::remove_dir_all(&tmp);
    }

    // Outdoor SaveCommitWork without GNSS/georef warns "缺少定位"; indoor without GNSS stays "建图合格".
    #[test]
    fn save_commit_outdoor_missing_gnss_warns_indoor_passes() {
        let tmp = temp_root("outdoor_missing_gnss");
        let store = MapStore::new(tmp.join("store")).unwrap();

        let mut pts = Vec::new();
        for ix in 0..=40 {
            for iy in 0..=30 {
                pts.push(LtMapPointXyz {
                    x: ix as f32 * 0.10,
                    y: iy as f32 * 0.10,
                    z: 0.0,
                });
            }
        }

        for (map_id, scene_type, expected_status, expected_label) in [
            ("outdoor_no_gps", SceneType::Outdoor, "warn", "缺少定位"),
            ("indoor_no_gps", SceneType::Indoor, "pass", "建图合格"),
        ] {
            let cap_dir = tmp.join(format!("cap_{map_id}"));
            fs::create_dir_all(&cap_dir).unwrap();
            let src_pcd = cap_dir.join("map.pcd");
            write_binary_xyz_pcd_file(&src_pcd, &pts).unwrap();

            let work = SaveCommitWork {
                job_id: format!("job-{map_id}"),
                store: store.clone(),
                map_id: map_id.into(),
                capture_dir: cap_dir,
                src_pcd,
                frame_id: "map".into(),
                force_reoptimize: false,
                clone_from_dir: None,
                cancel: Arc::new(AtomicBool::new(false)),
                terrain_semantics: None,
                external_glass_planes: Vec::new(),
                scene_type,
                capture_bundle: None,
            };
            let _ = run_commit_work(&work).expect("commit map");
            let map_dir = store.map_path(map_id).unwrap();
            let audit: Value = serde_json::from_str(
                &fs::read_to_string(map_dir.join(MAP_AUDIT_FILENAME)).unwrap(),
            )
            .unwrap();
            assert_eq!(audit["scene_type"], scene_type.as_str());
            assert_eq!(audit["status"], expected_status, "audit={audit}");
            assert_eq!(audit["label"], expected_label, "audit={audit}");
            assert!(map_dir.join("calibration.json").is_file());
        }

        let _ = fs::remove_dir_all(&tmp);
    }

    // Verifies non-fatal PGO skips for online ISAM2, <2 patches, no-loop open trajectory, and incomplete manifest.
    #[test]
    fn pgo_skip_policies() {
        let tmp = temp_root("pgo_skips");
        let store = MapStore::new(tmp.join("store")).unwrap();

        // 1. Online LIO-SAM ISAM2 marker skips redundant PGO and preserves report.
        let isam_cap = tmp.join("cap_isam");
        fs::create_dir_all(isam_cap.join("patches")).unwrap();
        let patch0 = small_scene_patch(0.0, 0.0);
        write_pcd_binary(&isam_cap.join("map.pcd"), &patch0).unwrap();
        write_pcd_binary(&isam_cap.join("patches").join("0.pcd"), &patch0).unwrap();
        fs::write(isam_cap.join("poses.txt"), "0.pcd 0 0 0 1 0 0 0\n").unwrap();
        fs::write(isam_cap.join("scan_origin.txt"), "lidar_origin_in_patch 0 0 0\n").unwrap();
        fs::write(
            isam_cap.join("patch_bundle.manifest"),
            "LINGTU_PATCH_BUNDLE_V1\ncomplete 1\ndropped_count 0\nfirst_sequence 0\nlast_sequence 0\npatch_count 1\n",
        )
        .unwrap();
        let online_rep = r#"{"schema":"lingtu.map_optimization.v1","backend":"lio_sam_isam2","success":true,"performed":true,"code":"online_graph_snapshot","pose_count":1,"loop_count":1}"#;
        fs::write(isam_cap.join("map_optimization.json"), online_rep).unwrap();
        commit_captured_map(&store, "isam_map", &isam_cap, &isam_cap.join("map.pcd"), "map")
            .expect("online ISAM2 commit");
        let kept_rep: Value = serde_json::from_str(
            &fs::read_to_string(store.map_path("isam_map").unwrap().join("map_optimization.json"))
                .unwrap(),
        )
        .unwrap();
        assert_eq!(kept_rep["backend"], "lio_sam_isam2");

        // Conflicting explicit constraints alongside online ISAM2 fails cleanly.
        fs::write(isam_cap.join("pose_graph.constraints"), "LINGTU_PGO_CONSTRAINTS_V1\n").unwrap();
        assert!(commit_captured_map(&store, "isam_conflict", &isam_cap, &isam_cap.join("map.pcd"), "map").is_err());

        // 2. Single patch (<2) skips PGO cleanly.
        let one_cap = tmp.join("cap_one");
        fs::create_dir_all(one_cap.join("patches")).unwrap();
        write_pcd_binary(&one_cap.join("map.pcd"), &patch0).unwrap();
        write_pcd_binary(&one_cap.join("patches").join("0.pcd"), &patch0).unwrap();
        fs::write(one_cap.join("poses.txt"), "0.pcd 0 0 0 1 0 0 0\n").unwrap();
        fs::write(one_cap.join("scan_origin.txt"), "lidar_origin_in_patch 0 0 0\n").unwrap();
        commit_captured_map(&store, "one_patch", &one_cap, &one_cap.join("map.pcd"), "map")
            .expect("single patch commit");
        let one_rep: Value = serde_json::from_str(
            &fs::read_to_string(store.map_path("one_patch").unwrap().join("map_optimization.json"))
                .unwrap(),
        )
        .unwrap();
        assert_eq!(one_rep["performed"], false);
        assert_eq!(one_rep["code"], "insufficient_keyframes");

        // 3. Open trajectory with no loop constraints skips PGO cleanly.
        let open_cap = tmp.join("cap_open");
        fs::create_dir_all(open_cap.join("patches")).unwrap();
        write_pcd_binary(&open_cap.join("map.pcd"), &patch0).unwrap();
        let mut open_poses = String::new();
        for idx in 0..3 {
            let x = idx as f64;
            let name = format!("{idx}.pcd");
            open_poses.push_str(&format!("{name} {x} 0 0 1 0 0 0\n"));
            write_pcd_binary(
                &open_cap.join("patches").join(&name),
                &small_scene_patch(x, idx as f32 * 0.2),
            )
            .unwrap();
        }
        fs::write(open_cap.join("poses.txt"), open_poses).unwrap();
        fs::write(open_cap.join("scan_origin.txt"), "lidar_origin_in_patch 0 0 0\n").unwrap();
        commit_captured_map(&store, "open_traj", &open_cap, &open_cap.join("map.pcd"), "map")
            .expect("open trajectory commit");
        let open_rep: Value = serde_json::from_str(
            &fs::read_to_string(store.map_path("open_traj").unwrap().join("map_optimization.json"))
                .unwrap(),
        )
        .unwrap();
        assert_eq!(open_rep["performed"], false);
        assert!(
            matches!(
                open_rep["code"].as_str(),
                Some("no_verified_loops" | "sequential_chain_incomplete")
            ),
            "unexpected skip code: {open_rep}"
        );

        // 4. Incomplete patch_bundle.manifest skips PGO cleanly.
        let trunc_cap = tmp.join("cap_trunc");
        fs::create_dir_all(trunc_cap.join("patches")).unwrap();
        write_pcd_binary(&trunc_cap.join("map.pcd"), &patch0).unwrap();
        write_pcd_binary(&trunc_cap.join("patches").join("0.pcd"), &patch0).unwrap();
        write_pcd_binary(&trunc_cap.join("patches").join("1.pcd"), &small_scene_patch(1.0, 0.2)).unwrap();
        fs::write(
            trunc_cap.join("poses.txt"),
            "0.pcd 0 0 0 1 0 0 0\n1.pcd 1 0 0 1 0 0 0\n",
        )
        .unwrap();
        fs::write(trunc_cap.join("scan_origin.txt"), "lidar_origin_in_patch 0 0 0\n").unwrap();
        fs::write(
            trunc_cap.join("patch_bundle.manifest"),
            "LINGTU_PATCH_BUNDLE_V1\ncomplete 0\ndropped_count 2\nfirst_sequence 2\nlast_sequence 3\npatch_count 2\n",
        )
        .unwrap();
        commit_captured_map(&store, "trunc_map", &trunc_cap, &trunc_cap.join("map.pcd"), "map")
            .expect("truncated manifest commit");
        let trunc_rep: Value = serde_json::from_str(
            &fs::read_to_string(store.map_path("trunc_map").unwrap().join("map_optimization.json"))
                .unwrap(),
        )
        .unwrap();
        assert_eq!(trunc_rep["performed"], false);
        assert_eq!(trunc_rep["code"], "patch_bundle_incomplete");
        assert_no_temp_dirs(store.root_dir());

        let _ = fs::remove_dir_all(&tmp);
    }

    // Ensures async SaveMap snapshot handling unlocks SaveCoordinator during map commit.
    #[test]
    fn async_ack_commit_round_trip() {
        let tmp = temp_root("async_ack_commit");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let mut sc = SaveCoordinator::new(store.clone(), SaveCoordinatorConfig::default());
        let saved: Value =
            serde_json::from_str(&sc.save_map_json("req-async-1", "park", true)).unwrap();
        assert_eq!(saved["accepted"], true);
        let job_id = saved["status"]["job_id"].as_str().unwrap().to_owned();
        let req = sc.drain_outbound_requests().pop().unwrap();
        let cap = PathBuf::from(&req.output_path);
        fs::create_dir_all(cap.parent().unwrap()).unwrap();
        write_pcd_binary(&cap, &small_scene_patch(0.0, 0.0)).unwrap();
        let ack = msg::SlamMapSnapshotAck {
            request_id: req.request_id,
            map_id: req.map_id,
            success: true,
            output_path: req.output_path,
            product_session_id: req.product_session_id,
            point_count: 1,
            ..Default::default()
        };
        let work = sc.handle_snapshot_ack_async(&ack).expect("commit work");
        let st_running: Value = serde_json::from_str(&sc.get_status_json(&job_id)).unwrap();
        assert_eq!(st_running["status"]["state"], "RUNNING");
        assert_eq!(st_running["status"]["phase"], "VALIDATE");
        assert_eq!(st_running["status"]["source_saved"], true);
        let mut phases = Vec::new();
        let res = run_commit_work_with_progress(&work, |phase, progress, msg| {
            phases.push(phase.to_owned());
            sc.update_job_phase(&work.job_id, phase, progress, msg);
        });
        assert_eq!(
            phases,
            vec![
                "VALIDATE",
                "OPTIMIZE_SOURCE",
                "PROCESS_SOURCE",
                "BUILD_ARTIFACTS",
                "BUILD_ARTIFACTS",
                "PREBUILD",
                "VERIFY",
                "COMMIT",
            ]
        );
        sc.finish_commit_job(&job_id, res).expect("finish commit");
        let st_done: Value = serde_json::from_str(&sc.get_status_json(&job_id)).unwrap();
        assert_eq!(st_done["status"]["state"], "SUCCEEDED");
        assert_eq!(st_done["status"]["phase"], "DONE");
        assert_eq!(st_done["status"]["progress"], 1.0);
        assert!(st_done["status"]["completed_at_ns"].as_u64().unwrap_or(0) > 0);
        assert!(st_done["status"]["source_report"]["optimization"].is_object());
        assert!(st_done["status"]["source_report"]["dynamic_filter"].is_object());
        let _ = fs::remove_dir_all(&tmp);
    }

    // End-to-end commit_captured_map_inner test: verifies under_floor removes injected
    // mirror ghosts while keeping real floor, walls, and pit/overhang returns, and records
    // exact counts without skipping in metadata.json and source_report.
    #[test]
    fn commit_under_floor_e2e() {
        let tmp = temp_root("under_floor_e2e");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let capture_dir = tmp.join("capture");
        let patches_dir = capture_dir.join("patches");
        fs::create_dir_all(&patches_dir).unwrap();

        let sensor_origin = [0.24_f64, 0.0, 0.55];
        let in_pit = |x: f64, y: f64| x > 2.0 && x < 4.5 && y > 0.7 && y < 2.5;
        let in_pit_inner = |x: f64, y: f64| x > 2.25 && x < 4.25 && y > 0.95 && y < 2.25;

        let mut keyframes = Vec::new();
        let mut expected_ghosts = 0usize;
        let mut expected_pit = 0usize;
        let mut expected_walls = 0usize;
        let mut expected_floor = 0usize;

        for idx in 0..7usize {
            let rx = (idx as f64) * 0.5;
            let sx = rx + sensor_origin[0];
            let sz = sensor_origin[2];
            let mut body_pts = Vec::new();

            // 1. Real floor (z = 0) with an open pit cut-out on +y.
            let mut ix = -20i32;
            while ix <= 40 {
                let wx = rx + (ix as f64) * 0.09;
                let mut iy = -46i32;
                while iy <= 34 {
                    let wy = (iy as f64) * 0.09;
                    if !in_pit(wx, wy) {
                        body_pts.push(LtMapOptPoint {
                            x: (wx - rx) as f32,
                            y: wy as f32,
                            z: 0.0,
                            intensity: 10.0,
                        });
                        expected_floor += 1;
                    }
                    iy += 1;
                }
                ix += 1;
            }

            // 2. Real static wall at x = -1.8, z in [0.3, 1.5].
            for wy_i in -10..=10 {
                for wz_i in 0..=6 {
                    body_pts.push(LtMapOptPoint {
                        x: (-1.8 - rx) as f32,
                        y: (wy_i as f32) * 0.2,
                        z: 0.3 + (wz_i as f32) * 0.2,
                        intensity: 20.0,
                    });
                    expected_walls += 1;
                }
            }

            // 3. Real below-floor pit + under-overhang returns visible through the pit opening.
            for px_i in 0..=14 {
                let px = 2.2 + (px_i as f64) * 0.15;
                for py_i in 0..=8 {
                    let py = 1.6 + (py_i as f64) * 0.15; // reaches y = 2.8 (under floor overhang)
                    let pz = -0.55;
                    let cross = |z_plane: f64| {
                        let t = (sz - z_plane) / (sz - pz);
                        (sx + t * (px - sx), t * py)
                    };
                    let (f0x, f0y) = cross(0.0);
                    let (f1x, f1y) = cross(-0.10);
                    if in_pit_inner(f0x, f0y) && in_pit_inner(f1x, f1y) {
                        body_pts.push(LtMapOptPoint {
                            x: (px - rx) as f32,
                            y: py as f32,
                            z: pz as f32,
                            intensity: 15.0,
                        });
                        expected_pit += 1;
                    }
                }
            }

            // 4. Injected mirror ghosts (both grazing -10 deg and steep -22 deg) behind solid -y floor.
            for (el_deg, horiz_dist) in [(10.0_f64, 5.2_f64), (22.0_f64, 2.5_f64)] {
                let slope = el_deg.to_radians().tan();
                for az_deg in [-80.0_f64, -90.0, -100.0] {
                    let az = az_deg.to_radians();
                    let gx = sx + horiz_dist * az.cos();
                    let gy = horiz_dist * az.sin();
                    let gz = sz - horiz_dist * slope;
                    body_pts.push(LtMapOptPoint {
                        x: (gx - rx) as f32,
                        y: gy as f32,
                        z: gz as f32,
                        intensity: 30.0,
                    });
                    expected_ghosts += 1;
                }
            }

            let patch_name = format!("patch_{idx:06}.pcd");
            write_pcd_binary(&patches_dir.join(&patch_name), &body_pts).unwrap();
            keyframes.push(Keyframe {
                patch_name,
                pose: LtMapOptPose {
                    x: rx,
                    ..LtMapOptPose::identity()
                },
            });
        }

        assert!(expected_ghosts == 42);
        assert!(expected_pit >= 50, "expected >= 50 real pit/overhang points, got {expected_pit}");

        write_poses(&capture_dir.join("poses.txt"), &keyframes).unwrap();
        write_transformed_map_pcd(&capture_dir.join("map.pcd"), &patches_dir, &keyframes).unwrap();
        write_synthetic_manifest(&capture_dir, keyframes.len()).unwrap();
        fs::write(
            capture_dir.join("scan_origin.txt"),
            format!(
                "lidar_origin_in_patch {} {} {}\n",
                sensor_origin[0], sensor_origin[1], sensor_origin[2]
            ),
        )
        .unwrap();

        let summary = commit_captured_map_with_cancel_and_semantics(
            &store,
            "hall_e2e",
            &capture_dir,
            &capture_dir.join("map.pcd"),
            "map",
            false,
            None,
            None,
            DynamicFilterPolicy::default(),
            |_, _, _| {},
        )
        .expect("commit under_floor e2e bundle");

        let df = &summary.source_report["dynamic_filter"];
        assert_eq!(df["performed"], true);
        assert_eq!(df["success"], true);
        assert_eq!(df["under_floor_evaluated"], true);
        assert!(
            df["under_floor_skip_reason"].is_null(),
            "unexpected skip_reason in source_report: {df}"
        );
        assert_eq!(df["under_floor_removed_points"], expected_ghosts as u64);
        assert_eq!(df["vertical_glass_evaluated"], false);
        assert_eq!(df["vertical_glass_skip_reason"], "disabled");
        assert_eq!(df["vertical_glass_removed_points"], 0);

        let map_dir = store.map_path("hall_e2e").unwrap();
        let meta: Value =
            serde_json::from_str(&fs::read_to_string(map_dir.join("metadata.json")).unwrap())
                .unwrap();
        let dc = &meta["dynamic_clean"];
        assert_eq!(dc["applied"], true);
        assert_eq!(dc["under_floor_evaluated"], true);
        assert!(
            dc["under_floor_skip_reason"].is_null(),
            "unexpected skip_reason in metadata.json: {dc}"
        );
        assert_eq!(dc["under_floor_removed_points"], expected_ghosts as u64);
        assert_eq!(dc["vertical_glass_evaluated"], false);
        assert_eq!(dc["vertical_glass_skip_reason"], "disabled");
        assert_eq!(dc["vertical_glass_removed_points"], 0);

        let cleaned = load_pcd_file(&map_dir.join("map.pcd")).unwrap();
        let remaining_ghosts = cleaned
            .iter()
            .filter(|p| p.y < -0.5 && p.z < -0.25)
            .count();
        let kept_pit = cleaned.iter().filter(|p| p.y > 0.7 && p.z < -0.4).count();
        let kept_walls = cleaned.iter().filter(|p| p.z >= 0.25).count();
        let kept_floor = cleaned.iter().filter(|p| p.z.abs() < 0.05).count();
        assert_eq!(remaining_ghosts, 0, "mirror ghosts leaked into published map.pcd");
        assert_eq!(kept_pit, expected_pit, "real below-floor pit/overhang points were clipped");
        assert_eq!(kept_walls, expected_walls, "real wall points were clipped");
        assert_eq!(kept_floor, expected_floor, "real floor points were clipped");
        assert!(!map_dir.join("map.before_clean.pcd").exists());
        assert!(!map_dir.join("map.removed.pcd").exists());
        assert!(df["removed_points"].as_u64().unwrap() >= expected_ghosts as u64);
        assert_no_temp_dirs(store.root_dir());
        let _ = fs::remove_dir_all(&tmp);
    }

    // Verifies map/patch mismatch surfaces under_floor_skip_reason in metadata and source_report.
    #[test]
    fn under_floor_skip_reported() {
        let tmp = temp_root("under_floor_skip");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let capture_dir = tmp.join("capture");
        let patches_dir = capture_dir.join("patches");
        fs::create_dir_all(&patches_dir).unwrap();

        let patch0 = small_scene_patch(0.0, 0.0);
        write_pcd_binary(&patches_dir.join("0.pcd"), &patch0).unwrap();
        let mut diverged_map = patch0.clone();
        diverged_map.push(LtMapOptPoint {
            x: 10.0,
            y: 10.0,
            z: 0.5,
            intensity: 1.0,
        });
        write_pcd_binary(&capture_dir.join("map.pcd"), &diverged_map).unwrap();
        fs::write(capture_dir.join("poses.txt"), "0.pcd 0 0 0 1 0 0 0\n").unwrap();
        fs::write(
            capture_dir.join("scan_origin.txt"),
            "lidar_origin_in_patch 0 0 0.55\n",
        )
        .unwrap();

        let summary = commit_captured_map_with_cancel_and_semantics(
            &store,
            "skip_site",
            &capture_dir,
            &capture_dir.join("map.pcd"),
            "map",
            false,
            None,
            None,
            DynamicFilterPolicy::default(),
            |_, _, _| {},
        )
        .expect("commit diverged bundle");

        let df = &summary.source_report["dynamic_filter"];
        assert_eq!(df["performed"], true);
        assert_eq!(df["under_floor_evaluated"], false);
        assert_eq!(df["under_floor_skip_reason"], "map_patch_mismatch");
        assert_eq!(df["under_floor_removed_points"], 0);

        let map_dir = store.map_path("skip_site").unwrap();
        let meta: Value =
            serde_json::from_str(&fs::read_to_string(map_dir.join("metadata.json")).unwrap())
                .unwrap();
        let dc = &meta["dynamic_clean"];
        assert_eq!(dc["applied"], true);
        assert_eq!(dc["under_floor_evaluated"], false);
        assert_eq!(dc["under_floor_skip_reason"], "map_patch_mismatch");
        assert_eq!(dc["under_floor_removed_points"], 0);
        assert_no_temp_dirs(store.root_dir());
        let _ = fs::remove_dir_all(&tmp);
    }

    // Large legacy map without preview.pcd gets backfilled once and skipped on repeat calls.
    #[test]
    fn ensure_preview_pcd_backfills_once() {
        let tmp = std::env::temp_dir().join(format!(
            "lingtu_ensure_preview_{}_{}",
            std::process::id(),
            SAVE_JOB_SEQ.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = fs::remove_dir_all(&tmp);
        fs::create_dir_all(&tmp).unwrap();

        let count = PREVIEW_MAX_POINTS + 500;
        let pts: Vec<LtMapPointXyz> = (0..count)
            .map(|i| LtMapPointXyz {
                x: (i % 400) as f32 * 0.05,
                y: (i / 400) as f32 * 0.05,
                z: 0.1,
            })
            .collect();
        write_binary_xyz_pcd_file(&tmp.join("map.pcd"), &pts).unwrap();
        assert!(!tmp.join("preview.pcd").exists());

        assert_eq!(ensure_preview_pcd(&tmp).unwrap(), true);
        assert!(tmp.join("preview.pcd").is_file());
        let preview_count = read_pcd_declared_point_count(&tmp.join("preview.pcd")).unwrap() as usize;
        assert!(preview_count > 0 && preview_count <= PREVIEW_MAX_POINTS && preview_count < count);
        // Second call sees fresh preview.pcd and skips work.
        assert_eq!(ensure_preview_pcd(&tmp).unwrap(), false);
        let _ = fs::remove_dir_all(&tmp);
    }

    // Cancelling a running SaveMap commit keeps state RUNNING until finish_commit_job and
    // preserves any existing map on disk; dispatch failure fails WAITING_SNAPSHOT immediately.
    #[test]
    fn cancel_running_preserves_target_and_dispatch_fail_marks_failed() {
        let tmp = temp_root("cancel_and_dispatch_fail");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let existing_dir = tmp.join("store").join("site");
        fs::create_dir_all(&existing_dir).unwrap();
        let sentinel = [LtMapPointXyz { x: 9.0, y: 8.0, z: 7.0 }];
        write_binary_xyz_pcd_file(&existing_dir.join("map.pcd"), &sentinel).unwrap();

        let mut coord = SaveCoordinator::new(store.clone(), SaveCoordinatorConfig::default());

        // 1. Outbound snapshot publish failure fails the WAITING_SNAPSHOT job cleanly.
        let r1: Value =
            serde_json::from_str(&coord.save_map_json("req-fail", "site", true)).unwrap();
        let j1 = r1["status"]["job_id"].as_str().unwrap().to_owned();
        let outbound = coord.drain_outbound_requests();
        assert_eq!(outbound.len(), 1);
        coord.fail_outbound_request(&outbound[0].request_id, "zenoh publish down");
        let s1: Value = serde_json::from_str(&coord.get_status_json(&j1)).unwrap();
        assert_eq!(s1["status"]["state"], "FAILED");
        assert_eq!(s1["status"]["reason_code"], "snapshot_dispatch_failed");

        // 2. Cancelling while RUNNING keeps job RUNNING until finish_commit_job, then transitions
        //    to CANCELLED without overwriting existing map on disk.
        let r2: Value =
            serde_json::from_str(&coord.save_map_json("req-cancel", "site", true)).unwrap();
        let j2 = r2["status"]["job_id"].as_str().unwrap().to_owned();
        let outbound2 = coord.drain_outbound_requests();
        let capture_pcd = PathBuf::from(r2["status"]["capture_dir"].as_str().unwrap()).join("map.pcd");
        write_binary_xyz_pcd_file(
            &capture_pcd,
            &[LtMapPointXyz { x: 1.0, y: 2.0, z: 0.5 }],
        )
        .unwrap();
        let work = coord
            .handle_snapshot_ack_async(&msg::SlamMapSnapshotAck {
                request_id: outbound2[0].request_id.clone(),
                map_id: "site".into(),
                product_session_id: "persistent".into(),
                output_path: capture_pcd.to_string_lossy().into_owned(),
                success: true,
                frame_id: "map".into(),
                point_count: 1,
                ..Default::default()
            })
            .expect("SaveCommitWork");

        let cancel_resp: Value = serde_json::from_str(&coord.cancel_save_map_json(&j2)).unwrap();
        assert_eq!(cancel_resp["accepted"], true);
        assert_eq!(cancel_resp["status"]["state"], "RUNNING");
        assert_eq!(cancel_resp["status"]["message"], "cancelling");
        assert!(work.cancel.load(Ordering::SeqCst));

        let res = run_commit_work(&work);
        assert!(res.is_err());
        let fin = coord.finish_commit_job(&j2, res);
        assert!(fin.is_err());
        let s2: Value = serde_json::from_str(&coord.get_status_json(&j2)).unwrap();
        assert_eq!(s2["status"]["state"], "CANCELLED");

        let loaded = load_pcd_file(&existing_dir.join("map.pcd")).unwrap();
        assert_eq!(loaded.len(), 1);
        assert!((loaded[0].x - 9.0).abs() < 1e-5);
        let _ = fs::remove_dir_all(&tmp);
    }

    // Expired WAITING_SNAPSHOT jobs fail with snapshot_timeout and ignore late ACKs.
    #[test]
    fn snapshot_timeout_fails_orphaned_job_and_ignores_late_ack() {
        let tmp = temp_root("snapshot_timeout");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let mut coord = SaveCoordinator::new(
            store,
            SaveCoordinatorConfig {
                snapshot_timeout_ms: 5_000,
                ..SaveCoordinatorConfig::default()
            },
        );

        let resp: Value =
            serde_json::from_str(&coord.save_map_json("req-timeout", "site", true)).unwrap();
        let job_id = resp["status"]["job_id"].as_str().unwrap().to_owned();
        let outbound = coord.drain_outbound_requests();
        assert_eq!(outbound.len(), 1);

        let initial: Value = serde_json::from_str(&coord.get_status_json(&job_id)).unwrap();
        let created_at_ms = initial["status"]["created_at_ms"].as_u64().unwrap();
        assert_eq!(initial["status"]["state"], "WAITING_SNAPSHOT");

        assert_eq!(coord.expire_timed_out_snapshots_at(created_at_ms + 4_999), 0);
        let before: Value = serde_json::from_str(&coord.get_status_json(&job_id)).unwrap();
        assert_eq!(before["status"]["state"], "WAITING_SNAPSHOT");

        assert_eq!(coord.expire_timed_out_snapshots_at(created_at_ms + 5_000), 1);
        let timed_out: Value = serde_json::from_str(&coord.get_status_json(&job_id)).unwrap();
        assert_eq!(timed_out["status"]["state"], "FAILED");
        assert_eq!(timed_out["status"]["reason_code"], "snapshot_timeout");

        let capture_pcd = PathBuf::from(resp["status"]["capture_dir"].as_str().unwrap()).join("map.pcd");
        write_binary_xyz_pcd_file(
            &capture_pcd,
            &[LtMapPointXyz { x: 1.0, y: 2.0, z: 0.5 }],
        )
        .unwrap();
        let late = coord.handle_snapshot_ack_async(&msg::SlamMapSnapshotAck {
            request_id: outbound[0].request_id.clone(),
            map_id: "site".into(),
            product_session_id: "persistent".into(),
            output_path: capture_pcd.to_string_lossy().into_owned(),
            success: true,
            frame_id: "map".into(),
            point_count: 1,
            ..Default::default()
        });
        assert!(late.is_none());
        let after: Value = serde_json::from_str(&coord.get_status_json(&job_id)).unwrap();
        assert_eq!(after["status"]["state"], "FAILED");
        assert_eq!(after["status"]["reason_code"], "snapshot_timeout");
        let _ = fs::remove_dir_all(&tmp);
    }

    // Verifies 2D grid builder keeps stairs/ramps free while marking sharp tabletops occupied.
    #[test]
    fn build_2d_stairs_free_and_tabletop_occupied() {
        let tmp = temp_root("stairs_and_table");
        let mut pts = Vec::new();
        // Flat floor across x in [0, 4], y in [0, 2] with both:
        // - a tile-aligned tabletop at x in [2.0, 3.0), y in [0.0, 1.0)
        // - a mid-tile tabletop at x in [0.2, 0.8), y in [0.2, 0.8) surrounded by floor in tile (0,0)
        for ix in 0..40 {
            for iy in 0..20 {
                let x = ix as f32 * 0.1;
                let y = iy as f32 * 0.1;
                let on_aligned_table = (2.0..3.0).contains(&x) && (0.0..1.0).contains(&y);
                let on_mid_tile_table = (0.2..0.8).contains(&x) && (0.2..0.8).contains(&y);
                if on_aligned_table || on_mid_tile_table {
                    pts.push(LtMapPointXyz { x, y, z: 0.8 });
                } else {
                    pts.push(LtMapPointXyz { x, y, z: 0.0 });
                }
            }
        }
        // Continuous 35-deg staircase along x in [4.0, 7.0], y in [0.0, 1.0].
        for ix in 40..70 {
            for iy in 0..10 {
                let x = ix as f32 * 0.1;
                let y = iy as f32 * 0.1;
                let z = (x - 4.0) * 0.70;
                pts.push(LtMapPointXyz { x, y, z });
            }
        }
        let meta = build_2d_artifacts(&tmp, &pts).expect("build 2d artifacts");
        let occ = lingtu_map_core_rs::grids::decode_occupancy_npz(
            &fs::read(tmp.join("occupancy.npz")).unwrap(),
        )
        .unwrap();
        let cell_at = |x: f64, y: f64| -> i8 {
            let col = ((x - meta.origin_x) / meta.resolution).floor() as usize;
            let row = ((y - meta.origin_y) / meta.resolution).floor() as usize;
            occ.grid[row * (meta.cols as usize) + col]
        };
        assert_eq!(cell_at(2.5, 0.5), 100, "tile-aligned tabletop must be occupied");
        assert_eq!(cell_at(0.5, 0.5), 100, "mid-tile tabletop interior must be occupied");
        assert_eq!(cell_at(0.05, 0.05), 0, "floor bordering mid-tile tabletop stays free");
        assert_eq!(cell_at(5.5, 0.5), 0, "stair tread must stay free, not wall");
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn build_2d_parallel_matches_scalar() {
        let tmp = temp_root("build_2d_parallel");
        fs::create_dir_all(&tmp).unwrap();
        let mut pts = Vec::with_capacity(262_200);
        // Floor tile (0..4, 0..4), tabletop obstacle at (1..2, 1..2, z=1.0), plus non-finite noise.
        for i in 0..262_144usize {
            let x = (i % 40) as f32 * 0.1;
            let y = ((i / 40) % 40) as f32 * 0.1;
            let z = if x >= 2.0 && x < 3.0 && y >= 2.0 && y < 3.0 {
                1.0
            } else {
                0.0
            };
            pts.push(LtMapPointXyz { x, y, z });
        }
        pts.push(LtMapPointXyz { x: f32::NAN, y: 0.0, z: 0.0 });
        pts.push(LtMapPointXyz { x: 0.5, y: 0.5, z: f32::INFINITY });
        pts.push(LtMapPointXyz { x: 1.5, y: 1.5, z: 0.8 });

        let meta = build_2d_artifacts(&tmp, &pts).expect("parallel build 2d artifacts");
        let occ_dec =
            lingtu_map_core_rs::grids::decode_occupancy_npz(&fs::read(tmp.join("occupancy.npz")).unwrap())
                .unwrap();
        assert_eq!(occ_dec.meta, meta);
        let cell_at = |x: f64, y: f64| -> i8 {
            let col = ((x - meta.origin_x) / meta.resolution).floor() as usize;
            let row = ((y - meta.origin_y) / meta.resolution).floor() as usize;
            occ_dec.grid[row * (meta.cols as usize) + col]
        };
        assert_eq!(cell_at(0.55, 0.55), 0, "floor cell stays free");
        assert_eq!(cell_at(1.55, 1.55), 100, "obstacle above floor must be occupied");
        assert_eq!(cell_at(2.55, 2.55), 100, "tile-aligned tabletop must be occupied");
        let esdf_entries = lingtu_map_core_rs::grids::read_stored_npz(
            &fs::read(tmp.join("esdf.npz")).unwrap(),
        )
        .unwrap();
        for key in ["distance.npy", "grad_x.npy", "grad_y.npy", "resolution.npy", "origin.npy"] {
            assert!(esdf_entries.contains_key(key), "missing {key}");
        }
        let trav_entries = lingtu_map_core_rs::grids::read_stored_npz(
            &fs::read(tmp.join("traversability.npz")).unwrap(),
        )
        .unwrap();
        assert!(trav_entries.contains_key("cost.npy"));
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn save_commit_work_persists_terrain_semantics_atomically() {
        use lingtu_map_core_rs::terrain_semantics::{read_terrain_semantics, TerrainSample};

        let tmp = temp_root("terrain_sem_commit");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let capture_dir = tmp.join("capture");
        fs::create_dir_all(&capture_dir).unwrap();
        let src_pcd = capture_dir.join("map.pcd");
        let pts = vec![
            LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 1.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 2.0, y: 0.0, z: 0.0 },
        ];
        write_binary_xyz_pcd_file(&src_pcd, &pts).unwrap();

        let mut grid = TerrainSemanticsGrid::new(0.15, 0.35, 10_000);
        grid.ingest_samples(&[TerrainSample {
            x: 1.0,
            y: 0.0,
            z: 0.0,
            risk: 230,
            steppable: 15,
            preferred: 0,
            weight: 100,
        }]);

        let work = SaveCommitWork {
            job_id: "job_tsem".into(),
            store: store.clone(),
            map_id: "tsem_site".into(),
            capture_dir,
            src_pcd,
            frame_id: "map".into(),
            force_reoptimize: false,
            clone_from_dir: None,
            cancel: Arc::new(AtomicBool::new(false)),
            terrain_semantics: Some(grid),
            external_glass_planes: Vec::new(),
            scene_type: SceneType::Indoor,
            capture_bundle: None,
        };
        let summary = run_commit_work(&work).expect("commit work with terrain semantics");
        assert!(summary.content_epoch > 0);
        let map_dir = store.map_path("tsem_site").unwrap();
        let loaded = read_terrain_semantics(&map_dir.join(TERRAIN_SEMANTICS_FILENAME)).unwrap();
        let cell = loaded.query_ground(1.0, 0.0, 0.0, 0.2, 32).unwrap();
        assert_eq!(cell.risk, 230);
        assert_no_temp_dirs(store.root_dir());
        let _ = fs::remove_dir_all(&tmp);
    }

    // Preserves performed online_pgo snapshots and falls through when performed is false.
    #[test]
    fn online_pgo_snapshot_policy() {
        let tmp = temp_root("online_pgo_policy");
        let patch0 = small_scene_patch(0.0, 0.0);

        let src_ok = tmp.join("src_ok");
        let opt_ok = tmp.join("opt_ok");
        fs::create_dir_all(src_ok.join("patches")).unwrap();
        let mut ok_poses = String::new();
        for idx in 0..3 {
            let name = format!("{idx}.pcd");
            ok_poses.push_str(&format!("{name} {idx} 0 0 1 0 0 0\n"));
            write_pcd_binary(
                &src_ok.join("patches").join(&name),
                &small_scene_patch(idx as f64, idx as f32 * 0.2),
            )
            .unwrap();
        }
        fs::write(src_ok.join("poses.txt"), &ok_poses).unwrap();
        write_synthetic_manifest(&src_ok, 3).unwrap();
        fs::write(
            src_ok.join("map_optimization.json"),
            r#"{"schema":"lingtu.map_optimization.v1","backend":"online_pgo","success":true,"performed":true,"code":"online_graph_snapshot","pose_count":3,"loop_count":2}"#,
        )
        .unwrap();

        let kept = run_pgo_stage(&src_ok, &opt_ok, false, true, None)
            .expect("preserve online_pgo snapshot");
        assert_eq!(kept.source_dir, src_ok);
        assert!(kept.performed);
        assert_eq!(kept.code, "online_graph_snapshot");
        assert_eq!(kept.pose_count, 3);
        assert_eq!(kept.sequential_count, 2);
        assert_eq!(kept.loop_count, 2);

        // Subsampled manifest on a performed online_pgo snapshot preserves the online
        // result for normal SaveMap (>600 m runs) while still rejecting force_reoptimize.
        fs::write(
            src_ok.join("patch_bundle.manifest"),
            "LINGTU_PATCH_BUNDLE_V1\ncomplete 0\ndropped_count 1\nfirst_sequence 0\nlast_sequence 2\npatch_count 3\n",
        )
        .unwrap();
        let sub = run_pgo_stage(&src_ok, &opt_ok, false, true, None)
            .expect("preserve subsampled online_pgo");
        assert_eq!(sub.code, "online_graph_snapshot_subsampled");
        assert!(sub.performed);
        assert!(run_pgo_stage(&src_ok, &opt_ok, true, true, None).is_err());

        // performed: false (online_no_loops) falls through cleanly to offline PGO.
        let src_no = tmp.join("src_no");
        let opt_no = tmp.join("opt_no");
        fs::create_dir_all(src_no.join("patches")).unwrap();
        write_pcd_binary(&src_no.join("map.pcd"), &patch0).unwrap();
        write_pcd_binary(&src_no.join("patches").join("0.pcd"), &patch0).unwrap();
        write_pcd_binary(&src_no.join("patches").join("1.pcd"), &small_scene_patch(1.0, 0.2))
            .unwrap();
        fs::write(
            src_no.join("poses.txt"),
            "0.pcd 0 0 0 1 0 0 0\n1.pcd 1 0 0 1 0 0 0\n",
        )
        .unwrap();
        write_synthetic_manifest(&src_no, 2).unwrap();
        fs::write(
            src_no.join("map_optimization.json"),
            r#"{"schema":"lingtu.map_optimization.v1","backend":"online_pgo","success":true,"performed":false,"code":"online_no_loops","pose_count":2,"loop_count":0}"#,
        )
        .unwrap();

        let fallback = run_pgo_stage(&src_no, &opt_no, false, true, None)
            .expect("online_no_loops fallthrough");
        assert!(!fallback.performed);
        assert_ne!(fallback.code, "online_graph_snapshot");
        assert!(
            matches!(
                fallback.code.as_str(),
                "no_verified_loops" | "sequential_chain_incomplete"
            ),
            "unexpected offline fallback code: {}",
            fallback.code
        );

        // Poisoned online_pgo snapshot (exploded graph_error from false loops) must not be
        // rubber-stamped; SaveMap resets poses.txt from poses.raw.txt and runs offline PGO.
        let src_bad = tmp.join("src_bad");
        let opt_bad = tmp.join("opt_bad");
        fs::create_dir_all(src_bad.join("patches")).unwrap();
        write_pcd_binary(&src_bad.join("map.pcd"), &patch0).unwrap();
        write_pcd_binary(&src_bad.join("patches").join("0.pcd"), &patch0).unwrap();
        write_pcd_binary(&src_bad.join("patches").join("1.pcd"), &small_scene_patch(1.0, 0.2))
            .unwrap();
        fs::write(
            src_bad.join("poses.txt"),
            "0.pcd 0 0 0 1 0 0 0\n1.pcd 9.5 0 -3.2 1 0 0 0\n",
        )
        .unwrap();
        let raw_poses_str = "0.pcd 0 0 0 1 0 0 0\n1.pcd 1 0 0 1 0 0 0\n";
        fs::write(src_bad.join("poses.raw.txt"), raw_poses_str).unwrap();
        write_synthetic_manifest(&src_bad, 2).unwrap();
        fs::write(
            src_bad.join("map_optimization.json"),
            r#"{"schema":"lingtu.map_optimization.v1","backend":"online_pgo","success":true,"performed":true,"code":"online_graph_snapshot","pose_count":2,"loop_count":41,"graph_error":1861.44}"#,
        )
        .unwrap();
        let bad = run_pgo_stage(&src_bad, &opt_bad, false, true, None)
            .expect("poisoned online_pgo fallback");
        assert_ne!(bad.code, "online_graph_snapshot");
        assert_eq!(
            fs::read_to_string(src_bad.join("poses.txt")).unwrap(),
            raw_poses_str,
            "poisoned online_pgo snapshot must restore poses.txt from poses.raw.txt"
        );
        let _ = fs::remove_dir_all(&tmp);
    }

    // Complete online_pgo bundle with >=2 GNSS priors must NOT take the online_graph_snapshot
    // fast-path and must run offline GNSS-gravity PGO + georef refinement instead.
    #[test]
    fn online_pgo_with_gnss_runs_offline_pgo() {
        let tmp = temp_root("online_pgo_gnss");
        let src = tmp.join("src");
        let opt = tmp.join("opt");
        fs::create_dir_all(src.join("patches")).unwrap();

        let n = 6usize;
        let mut poses_txt = String::new();
        let mut priors = Vec::with_capacity(n);
        for idx in 0..n {
            let name = format!("{idx}.pcd");
            let true_x = idx as f64;
            let est_x = true_x + 0.02 * (idx as f64);
            let est_y = 0.01 * (idx as f64);
            poses_txt.push_str(&format!("{name} {est_x} {est_y} 0 1 0 0 0\n"));
            write_pcd_binary(
                &src.join("patches").join(&name),
                &small_scene_patch(true_x, idx as f32 * 0.2),
            )
            .unwrap();
            priors.push(lingtu_map_opt_core::GnssKeyframePrior {
                node_index: idx,
                enu_xyz: [true_x, 0.0, 0.0],
                pos_info: [400.0, 400.0, 100.0],
                has_yaw: true,
                yaw_enu_rad: 0.0,
                yaw_info: 1000.0,
                fix_type: 4,
            });
        }
        write_pcd_binary(&src.join("map.pcd"), &small_scene_patch(0.0, 0.0)).unwrap();
        fs::write(src.join("poses.txt"), &poses_txt).unwrap();
        fs::write(src.join("poses.raw.txt"), &poses_txt).unwrap();
        write_synthetic_manifest(&src, n).unwrap();
        lingtu_map_opt_core::write_gnss_priors_txt(
            &src.join(lingtu_map_opt_core::GNSS_PRIORS_FILENAME),
            &priors,
        )
        .unwrap();
        lingtu_map_opt_core::write_georef_json(
            &src.join(lingtu_map_opt_core::GEOREF_FILENAME),
            &lingtu_map_opt_core::MapGeoRef {
                origin_lat_deg: 31.23,
                origin_lon_deg: 121.47,
                origin_alt_m: 10.0,
                source: "dual_rtk".into(),
                ..Default::default()
            },
        )
        .unwrap();
        fs::write(
            src.join("map_optimization.json"),
            r#"{"schema":"lingtu.map_optimization.v1","backend":"online_pgo","success":true,"performed":true,"code":"online_graph_snapshot","pose_count":6,"loop_count":2,"graph_error":0.5}"#,
        )
        .unwrap();

        let out = run_pgo_stage(&src, &opt, false, false, None)
            .expect("online_pgo with GNSS priors must run offline PGO");
        assert!(out.performed);
        assert_eq!(out.code, "optimized");
        assert_ne!(out.code, "online_graph_snapshot");
        assert_eq!(out.source_dir, opt);
        assert!(opt.join(lingtu_map_opt_core::GEOREF_FILENAME).is_file());
        let rep: Value = serde_json::from_str(
            &fs::read_to_string(opt.join("map_optimization.json")).unwrap(),
        )
        .unwrap();
        assert_eq!(rep["backend"], "gtsam_gravity_lm");
        assert_eq!(rep["code"], "optimized");
        let _ = fs::remove_dir_all(&tmp);
    }

    // 24-keyframe indoor online_pgo snapshot runs try_hba_refine_online_snapshot and emits
    // map_optimization.json["hba"]["performed"] == true.
    #[test]
    fn online_pgo_indoor_runs_hba() {
        let tmp = temp_root("online_pgo_hba");
        let src = tmp.join("src");
        let opt = tmp.join("opt");
        fs::create_dir_all(src.join("patches")).unwrap();

        let n = 24usize;
        let mut poses_txt = String::new();
        for idx in 0..n {
            let name = format!("{idx}.pcd");
            let true_x = if idx < 12 {
                (idx as f64) * 0.15
            } else {
                (n - 1 - idx) as f64 * 0.15
            };
            let est_x = true_x + 0.002 * (idx as f64);
            let est_z = 0.0015 * (idx as f64);
            poses_txt.push_str(&format!("{name} {est_x} 0 {est_z} 1 0 0 0\n"));
            write_pcd_binary(
                &src.join("patches").join(&name),
                &small_scene_patch(true_x, idx as f32 * 0.17),
            )
            .unwrap();
        }
        write_pcd_binary(&src.join("map.pcd"), &small_scene_patch(0.0, 0.0)).unwrap();
        fs::write(src.join("poses.txt"), &poses_txt).unwrap();
        write_synthetic_manifest(&src, n).unwrap();
        fs::write(
            src.join("map_optimization.json"),
            r#"{"schema":"lingtu.map_optimization.v1","backend":"online_pgo","success":true,"performed":true,"code":"online_graph_snapshot","pose_count":24,"loop_count":3,"graph_error":0.2}"#,
        )
        .unwrap();

        let out = run_pgo_stage(&src, &opt, false, true, None)
            .expect("24-keyframe indoor online_pgo should run HBA");
        assert!(out.performed);
        assert_eq!(out.code, "online_graph_snapshot");
        assert_eq!(out.source_dir, opt);
        let rep: Value = serde_json::from_str(
            &fs::read_to_string(opt.join("map_optimization.json")).unwrap(),
        )
        .unwrap();
        assert_eq!(rep["hba"]["performed"], true, "rep={rep}");
        assert_eq!(rep["hba"]["converged"], true, "rep={rep}");
        assert!(rep["hba"]["voxel_count"].as_u64().unwrap_or(0) > 0, "rep={rep}");
        let _ = fs::remove_dir_all(&tmp);
    }

    // Verifies trajectory-envelope pruning drops far XY/Z points, preserves decimated endpoints,
    // handles missing poses / disabled axes / all-dropped safely, and shrinks 2D grid bounds.
    #[test]
    fn envelope_prune_filters_and_shrinks_grid() {
        let tmp = temp_root("envelope_prune");
        let poses_path = tmp.join("poses.txt");
        fs::write(
            &poses_path,
            concat!(
                "0.pcd 0 0 0 1 0 0 0\n",
                "1.pcd 0.5 0 0 1 0 0 0\n",
                "2.pcd 2.0 0 0 1 0 0 0\n",
                "3.pcd 2.4 0 0 1 0 0 0\n",
            ),
        )
        .unwrap();
        let pts = vec![
            LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 1.0, y: 1.0, z: 1.5 },
            // 59.8 m from last pose (2.4, 0, 0), 60.2 m from (2.0, 0, 0): proves last pose kept.
            LtMapPointXyz { x: 62.2, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 80.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 1.0, y: 0.0, z: 22.0 },
            LtMapPointXyz { x: 1.0, y: 0.0, z: -12.0 },
        ];
        let (pruned, removed) = prune_points_to_trajectory_envelope(
            &pts,
            &poses_path,
            DEFAULT_SAVE_MAX_XY_M,
            DEFAULT_SAVE_Z_BELOW_M,
            DEFAULT_SAVE_Z_ABOVE_M,
        );
        assert_eq!(removed, 3);
        assert_eq!(pruned.len(), 3);
        assert!(pruned.iter().any(|p| (p.x - 62.2).abs() < 1e-4));

        let raw_dir = tmp.join("grid_raw");
        let pruned_dir = tmp.join("grid_pruned");
        fs::create_dir_all(&raw_dir).unwrap();
        fs::create_dir_all(&pruned_dir).unwrap();
        let raw_meta = build_2d_artifacts(&raw_dir, &pts).expect("raw 2d grid");
        let pruned_meta = build_2d_artifacts(&pruned_dir, &pruned).expect("pruned 2d grid");
        assert!(
            pruned_meta.cols < raw_meta.cols,
            "expected pruned cols {} < raw cols {}",
            pruned_meta.cols,
            raw_meta.cols
        );

        let (miss_pts, miss_rm) = prune_points_to_trajectory_envelope(
            &pts,
            &tmp.join("missing.txt"),
            DEFAULT_SAVE_MAX_XY_M,
            DEFAULT_SAVE_Z_BELOW_M,
            DEFAULT_SAVE_Z_ABOVE_M,
        );
        assert_eq!(miss_rm, 0);
        assert_eq!(miss_pts.len(), pts.len());

        let (off_pts, off_rm) =
            prune_points_to_trajectory_envelope(&pts, &poses_path, 0.0, 0.0, -1.0);
        assert_eq!(off_rm, 0);
        assert_eq!(off_pts.len(), pts.len());

        let far_only = vec![LtMapPointXyz { x: 80.0, y: 80.0, z: 30.0 }];
        let (all_drop_pts, all_drop_rm) = prune_points_to_trajectory_envelope(
            &far_only,
            &poses_path,
            DEFAULT_SAVE_MAX_XY_M,
            DEFAULT_SAVE_Z_BELOW_M,
            DEFAULT_SAVE_Z_ABOVE_M,
        );
        assert_eq!(all_drop_rm, 0);
        assert_eq!(all_drop_pts.len(), 1);

        let store = MapStore::new(tmp.join("store")).unwrap();
        let cap_dir = tmp.join("cap");
        fs::create_dir_all(&cap_dir).unwrap();
        write_binary_xyz_pcd_file(&cap_dir.join("map.pcd"), &pruned).unwrap();
        let summary = commit_captured_map_with_cancel_and_semantics(
            &store,
            "env_meta_site",
            &cap_dir,
            &cap_dir.join("map.pcd"),
            "map",
            false,
            None,
            None,
            DynamicFilterPolicy::default(),
            |_, _, _| {},
        )
        .expect("commit with envelope_prune metadata");
        let map_dir = store.map_path("env_meta_site").unwrap();
        let meta: Value =
            serde_json::from_str(&fs::read_to_string(map_dir.join("metadata.json")).unwrap())
                .unwrap();
        for doc in [&summary.source_report["envelope_prune"], &meta["envelope_prune"]] {
            assert_eq!(doc["enabled"], true);
            assert_eq!(doc["before"], pruned.len() as u64);
            assert_eq!(doc["after"], pruned.len() as u64);
            assert_eq!(doc["removed"], 0);
            assert!(doc["max_xy_m"].is_number());
            assert!(doc["z_below_m"].is_number());
            assert!(doc["z_above_m"].is_number());
        }
        assert_no_temp_dirs(store.root_dir());
        let _ = fs::remove_dir_all(&tmp);
    }

    // Committing an external src_pcd != capture_dir/map.pcd must not truncate capture_dir/map.pcd
    // even when copy_capture_dir_for_work hard-linked capture_dir/map.pcd into source_work.
    #[test]
    fn copy_src_pcd_preserves_capture_pcd() {
        let tmp = temp_root("hardlink_src_pcd");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let capture_dir = tmp.join("capture");
        fs::create_dir_all(&capture_dir).unwrap();

        let capture_pts = vec![
            LtMapPointXyz { x: 1.0, y: 1.0, z: 0.0 },
            LtMapPointXyz { x: 2.0, y: 2.0, z: 0.0 },
            LtMapPointXyz { x: 3.0, y: 3.0, z: 0.0 },
        ];
        let external_pts = vec![LtMapPointXyz { x: 9.5, y: -4.5, z: 0.25 }];
        let capture_pcd = capture_dir.join("map.pcd");
        let external_pcd = tmp.join("external_override.pcd");
        write_binary_xyz_pcd_file(&capture_pcd, &capture_pts).unwrap();
        write_binary_xyz_pcd_file(&external_pcd, &external_pts).unwrap();
        let orig_capture_bytes = fs::read(&capture_pcd).unwrap();

        let (_epoch, count) =
            commit_captured_map(&store, "ext_site", &capture_dir, &external_pcd, "map")
                .expect("commit with external src_pcd");
        assert_eq!(count, 1);
        assert_eq!(
            fs::read(&capture_pcd).unwrap(),
            orig_capture_bytes,
            "capture_dir/map.pcd must never be truncated by hard-linked overwrite"
        );
        let committed = load_pcd_file(&store.map_path("ext_site").unwrap().join("map.pcd")).unwrap();
        assert_eq!(committed.len(), 1);
        assert!((committed[0].x - 9.5).abs() < 1e-4);
        let _ = fs::remove_dir_all(&tmp);
    }

    // Verifies commit_captured_map does not hold MapLock during staging phases, enforces it on
    // commit, and SaveCoordinator rejects overlapping commits for the same map_id.
    #[test]
    fn save_commit_lock_only_on_commit() {
        let tmp = temp_root("commit_lock_scope");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let cap = tmp.join("capture");
        fs::create_dir_all(&cap).unwrap();
        let pts = vec![
            LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 1.0, y: 0.0, z: 0.0 },
        ];
        write_binary_xyz_pcd_file(&cap.join("map.pcd"), &pts).unwrap();

        let mut staging_lock_available = false;
        let mut commit_lock_held = false;
        let root_ref = store.root_dir().to_path_buf();
        commit_captured_map_with_cancel_and_semantics(
            &store,
            "lock_site",
            &cap,
            &cap.join("map.pcd"),
            "map",
            false,
            None,
            None,
            DynamicFilterPolicy::default(),
            |phase, _, _| {
                if phase == "BUILD_ARTIFACTS" {
                    if let Some(_probe) = MapLock::try_acquire(&root_ref, "lock_site", "probe") {
                        staging_lock_available = true;
                    }
                } else if phase == "COMMIT" {
                    commit_lock_held =
                        MapLock::try_acquire(&root_ref, "lock_site", "probe").is_none();
                }
            },
        )
        .expect("commit should succeed");
        assert!(staging_lock_available, "MapLock must NOT be held during BUILD_ARTIFACTS");
        assert!(commit_lock_held, "MapLock MUST be held during COMMIT");

        // Holding MapLock blocks commit cleanly with map write in progress.
        let _held = MapLock::try_acquire(store.root_dir(), "lock_site", "writer").unwrap();
        let err = commit_captured_map(&store, "lock_site", &cap, &cap.join("map.pcd"), "map")
            .unwrap_err();
        assert!(err.contains("map write in progress"), "unexpected err: {err}");
        drop(_held);

        // SaveCoordinator rejects two simultaneous RUNNING commits for the same map_id.
        let mut sc = SaveCoordinator::new(store.clone(), SaveCoordinatorConfig::default());
        let r1: Value =
            serde_json::from_str(&sc.save_map_json("req-dup-1", "dup_site", false)).unwrap();
        let j1 = r1["status"]["job_id"].as_str().unwrap().to_owned();
        let req1 = sc.drain_outbound_requests().pop().unwrap();
        write_binary_xyz_pcd_file(Path::new(&req1.output_path), &pts).unwrap();
        sc.handle_snapshot_ack_async(&msg::SlamMapSnapshotAck {
            request_id: req1.request_id,
            map_id: req1.map_id,
            product_session_id: req1.product_session_id,
            output_path: req1.output_path,
            success: true,
            point_count: 2,
            ..Default::default()
        });
        let r2: Value =
            serde_json::from_str(&sc.save_map_json("req-dup-2", "dup_site", false)).unwrap();
        let j2 = r2["status"]["job_id"].as_str().unwrap().to_owned();
        let req2 = sc.drain_outbound_requests().pop().unwrap();
        write_binary_xyz_pcd_file(Path::new(&req2.output_path), &pts).unwrap();
        sc.handle_snapshot_ack_async(&msg::SlamMapSnapshotAck {
            request_id: req2.request_id,
            map_id: req2.map_id,
            product_session_id: req2.product_session_id,
            output_path: req2.output_path,
            success: true,
            point_count: 2,
            ..Default::default()
        });

        let (_resp1, w1) = sc.start_process_save_map_async(&j1);
        assert!(w1.is_some());
        let (resp2_raw, w2) = sc.start_process_save_map_async(&j2);
        let resp2: Value = serde_json::from_str(&resp2_raw).unwrap();
        assert!(w2.is_none());
        assert_eq!(resp2["success"], false);
        assert_eq!(resp2["reason_code"], "map_write_in_progress");

        let _ = fs::remove_dir_all(&tmp);
    }

    // Verifies a 3.5 m x 3.5 m flat tabletop at z = 0.75 m is occupied across its ENTIRE
    // surface (including interior tiles), while a ramp to an upper floor stays free.
    #[test]
    fn build_2d_wide_tabletop_and_ramp() {
        let tmp = temp_root("wide_tabletop_ramp");
        let mut pts = Vec::new();
        // Flat room floor across x in [0.0, 9.0), y in [0.0, 7.0) at z = 0.0, with a
        // 3.5 m x 3.5 m flat table at x in [1.5, 5.0), y in [1.5, 5.0), z = 0.75 m.
        for ix in 0..90 {
            for iy in 0..70 {
                let x = ix as f32 * 0.1;
                let y = iy as f32 * 0.1;
                let on_table = (1.5..5.0).contains(&x) && (1.5..5.0).contains(&y);
                pts.push(LtMapPointXyz {
                    x,
                    y,
                    z: if on_table { 0.75 } else { 0.0 },
                });
            }
        }
        // Continuous ramp along x in [9.0, 12.0), y in [1.0, 3.0) rising to an upper floor
        // landing at x in [12.0, 15.0), y in [1.0, 3.0), z = 1.2 m.
        for ix in 90..150 {
            for iy in 10..30 {
                let x = ix as f32 * 0.1;
                let y = iy as f32 * 0.1;
                let z = if x < 12.0 {
                    ((x - 9.0) / 3.0) * 1.2
                } else {
                    1.2
                };
                pts.push(LtMapPointXyz { x, y, z });
            }
        }

        let meta = build_2d_artifacts(&tmp, &pts).expect("build 2d wide tabletop");
        let occ = lingtu_map_core_rs::grids::decode_occupancy_npz(
            &fs::read(tmp.join("occupancy.npz")).unwrap(),
        )
        .unwrap();
        let cell_at = |x: f64, y: f64| -> i8 {
            let col = ((x - meta.origin_x) / meta.resolution).floor() as usize;
            let row = ((y - meta.origin_y) / meta.resolution).floor() as usize;
            occ.grid[row * (meta.cols as usize) + col]
        };

        // Entire 3.5 m x 3.5 m tabletop — perimeter AND dead-center interior — must be occupied (100).
        for &(tx, ty) in &[(1.7, 1.7), (3.25, 3.25), (3.5, 3.5), (4.7, 4.7)] {
            assert_eq!(
                cell_at(tx, ty),
                100,
                "tabletop point ({tx}, {ty}) must be occupied (100), not free"
            );
        }
        // Surrounding floor, ramp midpoint, and ramp-connected upper floor must stay free (0).
        assert_eq!(cell_at(0.5, 0.5), 0, "lower floor stays free");
        assert_eq!(cell_at(10.5, 2.0), 0, "ramp midpoint stays free");
        assert_eq!(cell_at(13.5, 2.0), 0, "ramp-connected upper floor stays free");

        let _ = fs::remove_dir_all(&tmp);
    }

    // Verifies flat CSR anchor grid and sparse HashMap fallback match brute-force envelope checks.
    #[test]
    fn envelope_prune_flat_grid_and_fallback_parity() {
        let tmp = temp_root("envelope_flat_grid");
        let max_xy = 5.0_f32;
        let z_lo = 2.0_f32;
        let z_hi = 3.0_f32;

        // 1. > 16 anchors inside a 256x256 cell bbox (exercises flat Vec<(u32, u32)> lookup).
        let flat_poses_path = tmp.join("flat_poses.txt");
        let mut flat_poses = String::new();
        let mut flat_anchors = Vec::new();
        for i in 0..40 {
            let x = (i as f32) * 3.0;
            let y = ((i % 7) as f32) * 4.0;
            let z = (i % 5) as f32 * 0.5;
            flat_poses.push_str(&format!("{i}.pcd {x} {y} {z} 1 0 0 0\n"));
            flat_anchors.push([x, y, z]);
        }
        fs::write(&flat_poses_path, &flat_poses).unwrap();

        let mut pts = Vec::new();
        for gx in -2..=45 {
            for gy in -2..=12 {
                pts.push(LtMapPointXyz {
                    x: gx as f32 * 2.7,
                    y: gy as f32 * 2.7,
                    z: 1.0,
                });
            }
        }
        // Include extreme finite outlier and non-finite point to verify overflow-free rejection.
        pts.push(LtMapPointXyz { x: 1.0e20, y: -1.0e20, z: 0.0 });
        pts.push(LtMapPointXyz { x: f32::NAN, y: 0.0, z: 0.0 });

        let brute = |anchors: &[[f32; 3]], cloud: &[LtMapPointXyz]| -> Vec<LtMapPointXyz> {
            cloud
                .iter()
                .copied()
                .filter(|pt| {
                    pt.x.is_finite()
                        && pt.y.is_finite()
                        && pt.z.is_finite()
                        && anchors.iter().any(|p| {
                            let dx = pt.x - p[0];
                            let dy = pt.y - p[1];
                            dx * dx + dy * dy <= max_xy * max_xy
                                && pt.z >= p[2] - z_lo
                                && pt.z <= p[2] + z_hi
                        })
                })
                .collect()
        };

        let (kept_flat, rm_flat) =
            prune_points_to_trajectory_envelope(&pts, &flat_poses_path, max_xy, z_lo, z_hi);
        let expected_flat = brute(&flat_anchors, &pts);
        assert_eq!(kept_flat, expected_flat);
        assert_eq!(rm_flat, pts.len() - expected_flat.len());

        // 2. > 65_536 cell bbox exercises sparse FastHashMap fallback cleanly.
        let sparse_poses_path = tmp.join("sparse_poses.txt");
        let mut sparse_poses = String::new();
        let mut sparse_anchors = Vec::new();
        for i in 0..20 {
            let x = (i as f32) * 100.0;
            let y = (i as f32) * 100.0;
            sparse_poses.push_str(&format!("{i}.pcd {x} {y} 0 1 0 0 0\n"));
            sparse_anchors.push([x, y, 0.0]);
        }
        fs::write(&sparse_poses_path, &sparse_poses).unwrap();
        let sparse_pts = vec![
            LtMapPointXyz { x: 0.5, y: 0.5, z: 0.0 },
            LtMapPointXyz { x: 504.0, y: 502.0, z: 0.0 },
            LtMapPointXyz { x: 250.0, y: 250.0, z: 0.0 },
            LtMapPointXyz { x: 1.0e20, y: 1.0e20, z: 0.0 },
        ];
        let (kept_sparse, _) = prune_points_to_trajectory_envelope(
            &sparse_pts,
            &sparse_poses_path,
            max_xy,
            z_lo,
            z_hi,
        );
        assert_eq!(kept_sparse, brute(&sparse_anchors, &sparse_pts));

        let _ = fs::remove_dir_all(&tmp);
    }

    // Verifies build_2d_artifacts overwrites existing artifacts atomically with zero
    // leftover temp files, valid decoded contents, and cleans up temp files on failure.
    #[test]
    fn build_2d_leaves_no_temp_files() {
        let tmp = temp_root("build_2d_atomic");
        for name in ["occupancy.npz", "esdf.npz", "traversability.npz"] {
            fs::write(tmp.join(name), b"STALE_PREEXISTING_PAYLOAD").unwrap();
        }

        let mut pts = Vec::new();
        for ix in 0..20 {
            for iy in 0..20 {
                let x = ix as f32 * 0.1;
                let y = iy as f32 * 0.1;
                pts.push(LtMapPointXyz { x, y, z: 0.0 });
            }
        }
        pts.push(LtMapPointXyz { x: 1.0, y: 1.0, z: 0.8 });

        let meta = build_2d_artifacts(&tmp, &pts).expect("atomic overwrite of 2d artifacts");

        let assert_no_tmp = || {
            let leftovers: Vec<String> = fs::read_dir(&tmp)
                .unwrap()
                .flatten()
                .filter_map(|e| e.file_name().into_string().ok())
                .filter(|n| n.contains(".tmp"))
                .collect();
            assert!(leftovers.is_empty(), "leftover temp files: {:?}", leftovers);
        };
        assert_no_tmp();

        let occ = lingtu_map_core_rs::grids::decode_occupancy_npz(
            &fs::read(tmp.join("occupancy.npz")).unwrap(),
        )
        .unwrap();
        assert_eq!(occ.meta, meta);
        assert_eq!(occ.grid.len(), (meta.rows * meta.cols) as usize);
        assert!(!tmp.join("map.pgm").exists());
        assert!(!tmp.join("map.yaml").exists());

        let esdf = lingtu_map_core_rs::grids::read_stored_npz(
            &fs::read(tmp.join("esdf.npz")).unwrap(),
        )
        .unwrap();
        for key in ["distance.npy", "grad_x.npy", "grad_y.npy", "resolution.npy", "origin.npy"] {
            assert!(esdf.contains_key(key), "missing {key}");
        }

        let trav = lingtu_map_core_rs::grids::read_stored_npz(
            &fs::read(tmp.join("traversability.npz")).unwrap(),
        )
        .unwrap();
        assert!(trav.contains_key("cost.npy"));

        // Simulated mid-write error leaves the live file intact and removes its sibling temp file.
        let err = write_file_atomic(&tmp.join("occupancy.npz"), |p| {
            fs::write(p, b"TRUNCATED").map_err(|e| e.to_string())?;
            Err("simulated write error".into())
        });
        assert!(err.is_err());
        assert_no_tmp();
        let occ_after = lingtu_map_core_rs::grids::decode_occupancy_npz(
            &fs::read(tmp.join("occupancy.npz")).unwrap(),
        )
        .unwrap();
        assert_eq!(occ_after.meta, meta);

        let _ = fs::remove_dir_all(&tmp);
    }

    // Verifies Z-only envelope pruning (max_xy_m = 0) preserves disconnected multi-floor
    // bands, drops points in inter-floor gaps, and keeps one-sided Z bounds exact.
    #[test]
    fn envelope_prune_z_only_multifloor() {
        let tmp = temp_root("envelope_z_only");
        let poses_path = tmp.join("poses.txt");
        fs::write(
            &poses_path,
            concat!(
                "0.pcd 0 0 0 1 0 0 0\n",
                "1.pcd 2 0 0 1 0 0 0\n",
                "2.pcd 0 0 10 1 0 0 0\n",
                "3.pcd 2 0 10 1 0 0 0\n",
            ),
        )
        .unwrap();

        let pts = vec![
            // Floor 1 band [-1.0, 2.0] (far XY verifies max_xy_m = 0 disables XY check).
            LtMapPointXyz { x: 100.0, y: -50.0, z: -1.0 },
            LtMapPointXyz { x: 50.0, y: 50.0, z: 0.0 },
            LtMapPointXyz { x: 0.0, y: 0.0, z: 2.0 },
            // Disconnected inter-floor gap (2.0, 9.0): must be dropped.
            LtMapPointXyz { x: 0.0, y: 0.0, z: 2.1 },
            LtMapPointXyz { x: 0.0, y: 0.0, z: 5.0 },
            LtMapPointXyz { x: 0.0, y: 0.0, z: 8.9 },
            // Floor 2 band [9.0, 12.0].
            LtMapPointXyz { x: -80.0, y: 40.0, z: 9.0 },
            LtMapPointXyz { x: 1.0, y: 1.0, z: 10.0 },
            LtMapPointXyz { x: 1.0, y: 1.0, z: 12.0 },
            // Outside overall range.
            LtMapPointXyz { x: 0.0, y: 0.0, z: -1.5 },
            LtMapPointXyz { x: 0.0, y: 0.0, z: 12.5 },
        ];

        let (kept, removed) =
            prune_points_to_trajectory_envelope(&pts, &poses_path, 0.0, 1.0, 2.0);
        assert_eq!(removed, 5);
        let kept_z: Vec<f32> = kept.iter().map(|p| p.z).collect();
        assert_eq!(kept_z, vec![-1.0, 0.0, 2.0, 9.0, 10.0, 12.0]);

        // One-sided upper bound only (!use_z_lo): keeps z <= max_az + 2.0 = 12.0.
        let (hi_kept, hi_rm) =
            prune_points_to_trajectory_envelope(&pts, &poses_path, 0.0, 0.0, 2.0);
        assert_eq!(hi_rm, 1);
        assert!(hi_kept.iter().all(|p| p.z <= 12.0));
        assert!(hi_kept.iter().any(|p| (p.z - 5.0).abs() < 1e-4));

        // One-sided lower bound only (!use_z_hi): keeps z >= min_az - 1.0 = -1.0.
        let (lo_kept, lo_rm) =
            prune_points_to_trajectory_envelope(&pts, &poses_path, 0.0, 1.0, 0.0);
        assert_eq!(lo_rm, 1);
        assert!(lo_kept.iter().all(|p| p.z >= -1.0));
        assert!(lo_kept.iter().any(|p| (p.z - 5.0).abs() < 1e-4));

        // >8 disconnected floors exercises the binary-search path cleanly.
        let tower_poses = tmp.join("tower_poses.txt");
        let mut tower_txt = String::new();
        for f in 0..12 {
            tower_txt.push_str(&format!("{f}.pcd 0 0 {} 1 0 0 0\n", f * 10));
        }
        fs::write(&tower_poses, &tower_txt).unwrap();
        let tower_pts = vec![
            LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 0.0, y: 0.0, z: 5.0 },
            LtMapPointXyz { x: 0.0, y: 0.0, z: 50.0 },
            LtMapPointXyz { x: 0.0, y: 0.0, z: 55.0 },
            LtMapPointXyz { x: 0.0, y: 0.0, z: 112.0 },
            LtMapPointXyz { x: 0.0, y: 0.0, z: 115.0 },
        ];
        let (tower_kept, tower_rm) =
            prune_points_to_trajectory_envelope(&tower_pts, &tower_poses, 0.0, 1.0, 2.0);
        assert_eq!(tower_rm, 3);
        let tower_z: Vec<f32> = tower_kept.iter().map(|p| p.z).collect();
        assert_eq!(tower_z, vec![0.0, 50.0, 112.0]);

        let _ = fs::remove_dir_all(&tmp);
    }

    // Re-publishes snapshot request every 2 s up to 10 s, treats retry in-progress ACK as
    // receipt confirmation, and still fails when the initial attempt hits an unrelated snapshot.
    #[test]
    fn snapshot_retry_and_receipt_ack() {
        let tmp = temp_root("snapshot_retry");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let mut coord = SaveCoordinator::new(store, SaveCoordinatorConfig::default());

        let r1: Value =
            serde_json::from_str(&coord.save_map_json("req-r1", "site_a", true)).unwrap();
        let j1 = r1["status"]["job_id"].as_str().unwrap().to_owned();
        let t0 = r1["status"]["created_at_ms"].as_u64().unwrap();
        let first = coord.drain_outbound_requests();
        assert_eq!(first.len(), 1);

        // No retry before 2 s; retry fires at 2 s and 4 s.
        assert_eq!(coord.retry_pending_snapshots_at(t0 + 1_999), 0);
        assert_eq!(coord.retry_pending_snapshots_at(t0 + 2_000), 1);
        assert_eq!(coord.drain_outbound_requests()[0].request_id, first[0].request_id);
        assert_eq!(coord.retry_pending_snapshots_at(t0 + 4_000), 1);
        assert_eq!(coord.drain_outbound_requests().len(), 1);

        // Retry in-progress ACK confirms receipt without failing job and stops further retries.
        assert!(coord
            .handle_snapshot_ack_async(&msg::SlamMapSnapshotAck {
                request_id: first[0].request_id.clone(),
                map_id: "site_a".into(),
                product_session_id: "persistent".into(),
                success: false,
                message: "map_snapshot_in_progress".into(),
                ..Default::default()
            })
            .is_none());
        let st: Value = serde_json::from_str(&coord.get_status_json(&j1)).unwrap();
        assert_eq!(st["status"]["state"], "WAITING_SNAPSHOT");
        assert_eq!(coord.retry_pending_snapshots_at(t0 + 6_000), 0);

        // Completion ACK still succeeds after receipt confirmation.
        let cap_pcd = PathBuf::from(&first[0].output_path);
        write_binary_xyz_pcd_file(&cap_pcd, &[LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 }]).unwrap();
        assert!(coord
            .handle_snapshot_ack_async(&msg::SlamMapSnapshotAck {
                request_id: first[0].request_id.clone(),
                map_id: "site_a".into(),
                product_session_id: "persistent".into(),
                output_path: first[0].output_path.clone(),
                success: true,
                frame_id: "map".into(),
                point_count: 1,
                ..Default::default()
            })
            .is_some());

        // First-attempt in-progress rejection (retry_count == 0) still fails cleanly.
        let r2: Value =
            serde_json::from_str(&coord.save_map_json("req-r2", "site_b", true)).unwrap();
        let j2 = r2["status"]["job_id"].as_str().unwrap().to_owned();
        let req2 = coord.drain_outbound_requests().pop().unwrap();
        assert!(coord
            .handle_snapshot_ack_async(&msg::SlamMapSnapshotAck {
                request_id: req2.request_id,
                map_id: "site_b".into(),
                product_session_id: "persistent".into(),
                success: false,
                message: "map_snapshot_in_progress".into(),
                ..Default::default()
            })
            .is_none());
        let st2: Value = serde_json::from_str(&coord.get_status_json(&j2)).unwrap();
        assert_eq!(st2["status"]["state"], "FAILED");

        // Retries stop past the 10 s window.
        let r3: Value =
            serde_json::from_str(&coord.save_map_json("req-r3", "site_c", true)).unwrap();
        let t3 = r3["status"]["created_at_ms"].as_u64().unwrap();
        let _ = coord.drain_outbound_requests();
        assert_eq!(coord.retry_pending_snapshots_at(t3 + 10_001), 0);

        let _ = fs::remove_dir_all(&tmp);
    }

    // Single stray low outlier does not poison a 1 m^2 floor tile, and >409 m maps
    // scale tile width down with coarsened resolution.
    #[test]
    fn build_2d_outlier_and_large_span() {
        let tmp = temp_root("build_2d_outlier_span");
        let mut pts = Vec::new();
        for ix in 0..30 {
            for iy in 0..30 {
                pts.push(LtMapPointXyz {
                    x: ix as f32 * 0.1,
                    y: iy as f32 * 0.1,
                    z: 0.0,
                });
            }
        }
        // Inject one deep multipath outlier at (1.5, 1.5, -2.0).
        pts.push(LtMapPointXyz { x: 1.5, y: 1.5, z: -2.0 });

        let meta = build_2d_artifacts(&tmp, &pts).expect("build 2d with outlier");
        let occ = lingtu_map_core_rs::grids::decode_occupancy_npz(
            &fs::read(tmp.join("occupancy.npz")).unwrap(),
        )
        .unwrap();
        let cell_at = |x: f64, y: f64| -> i8 {
            let col = ((x - meta.origin_x) / meta.resolution).floor() as usize;
            let row = ((y - meta.origin_y) / meta.resolution).floor() as usize;
            occ.grid[row * (meta.cols as usize) + col]
        };
        // Floor cells sharing the same 1 m^2 tile as the outlier must stay free (0), not wall (100).
        assert_eq!(cell_at(1.25, 1.25), 0);
        assert_eq!(cell_at(1.75, 1.75), 0);

        // >409.6 m span coarsens resolution (0.15 m) while keeping gentle 12-deg slope free.
        let large_dir = tmp.join("large");
        fs::create_dir_all(&large_dir).unwrap();
        let mut slope_pts = vec![
            LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 500.0, y: 0.0, z: 0.0 },
        ];
        for ix in 0..40 {
            for iy in 0..20 {
                let x = 10.0 + ix as f32 * 0.15;
                let y = 10.0 + iy as f32 * 0.15;
                slope_pts.push(LtMapPointXyz { x, y, z: (x - 10.0) * 0.21 });
            }
        }
        let lmeta = build_2d_artifacts(&large_dir, &slope_pts).expect("build large 2d");
        assert!(lmeta.resolution > 0.1);
        let locc = lingtu_map_core_rs::grids::decode_occupancy_npz(
            &fs::read(large_dir.join("occupancy.npz")).unwrap(),
        )
        .unwrap();
        let lcol = ((13.0 - lmeta.origin_x) / lmeta.resolution).floor() as usize;
        let lrow = ((11.5 - lmeta.origin_y) / lmeta.resolution).floor() as usize;
        assert_eq!(locc.grid[lrow * (lmeta.cols as usize) + lcol], 0);

        let _ = fs::remove_dir_all(&tmp);
    }

    // Cancel flag aborts build_2d_artifacts_with_cancel and prewarm_spatial_chunks_with_cancel.
    #[test]
    fn cancel_aborts_2d_and_chunks() {
        let tmp = temp_root("cancel_2d_chunks");
        let pts = vec![
            LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 1.0, y: 1.0, z: 0.5 },
        ];
        let pcd = tmp.join("map.pcd");
        write_binary_xyz_pcd_file(&pcd, &pts).unwrap();
        let cancel = AtomicBool::new(true);

        assert_eq!(
            build_2d_artifacts_with_cancel(&tmp, &pts, Some(&cancel)).unwrap_err(),
            "cancelled"
        );
        assert!(!tmp.join("occupancy.npz").exists());

        assert_eq!(
            prewarm_spatial_chunks_with_cancel(&pcd, &pts, Some(&cancel)).unwrap_err(),
            "cancelled"
        );
        assert!(!tmp.join(".chunks").exists());

        let _ = fs::remove_dir_all(&tmp);
    }

    // Auxiliary staging skips map.before_clean.pcd/map.removed.pcd by default and keeps on opt-in.
    #[test]
    fn clean_backup_opt_in() {
        let tmp = temp_root("clean_backup_opt");
        let proc_dir = tmp.join("proc");
        let src_dir = tmp.join("src");
        let stage_off = tmp.join("stage_off");
        let stage_on = tmp.join("stage_on");
        for d in [&proc_dir, &src_dir, &stage_off, &stage_on] {
            fs::create_dir_all(d).unwrap();
        }
        fs::write(proc_dir.join("poses.txt"), "0.pcd 0 0 0 1 0 0 0\n").unwrap();
        fs::write(proc_dir.join("map.before_clean.pcd"), b"RAW").unwrap();
        fs::write(proc_dir.join("map.removed.pcd"), b"REM").unwrap();

        copy_saved_aux_artifacts(&proc_dir, &src_dir, &stage_off, false, false).unwrap();
        assert!(stage_off.join("poses.txt").is_file());
        assert!(!stage_off.join("map.before_clean.pcd").exists());
        assert!(!stage_off.join("map.removed.pcd").exists());

        fs::write(proc_dir.join("poses.txt"), "0.pcd 0 0 0 1 0 0 0\n").unwrap();
        copy_saved_aux_artifacts(&proc_dir, &src_dir, &stage_on, false, true).unwrap();
        assert!(stage_on.join("map.before_clean.pcd").is_file());
        assert!(stage_on.join("map.removed.pcd").is_file());

        let _ = fs::remove_dir_all(&tmp);
    }

    // Env boolean parser honors explicit truthy/falsy toggles and falls back to default.
    #[test]
    fn parse_save_env_bool_cases() {
        assert!(!parse_env_bool(None, false));
        assert!(parse_env_bool(None, true));
        for truthy in ["1", "true", "TRUE", "yes", " on "] {
            assert!(parse_env_bool(Some(truthy), false), "truthy={truthy}");
        }
        for falsy in ["0", "false", "FALSE", "no", " off "] {
            assert!(!parse_env_bool(Some(falsy), true), "falsy={falsy}");
        }
        assert!(parse_env_bool(Some("invalid"), true));
        assert!(!parse_env_bool(Some(""), false));

        assert_eq!(
            DynamicFilterPolicy::from_env_values(None, None),
            DynamicFilterPolicy {
                enabled: true,
                required: true,
            }
        );
        assert_eq!(
            DynamicFilterPolicy::from_env_values(Some("1"), Some("0")),
            DynamicFilterPolicy {
                enabled: true,
                required: false,
            }
        );
        assert_eq!(
            DynamicFilterPolicy::from_env_values(Some("0"), Some("1")),
            DynamicFilterPolicy {
                enabled: false,
                required: true,
            }
        );
        assert_eq!(
            DynamicFilterPolicy::from_env_values(Some("bad"), Some("bad")),
            DynamicFilterPolicy {
                enabled: true,
                required: true,
            }
        );
    }

    // Best-effort mode (required = false), disabled mode, and pure PCD captures without a scan
    // bundle continue to commit cleanly.
    #[test]
    fn optional_dufo_and_pcd() {
        let tmp = temp_root("dufo_fallback_pcd");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let patch0 = small_scene_patch(0.0, 0.0);

        // 1. Failing scan bundle commits best-effort when dynamic_filter_required = false.
        let bundle_cap = tmp.join("cap_bundle");
        fs::create_dir_all(bundle_cap.join("patches")).unwrap();
        write_pcd_binary(&bundle_cap.join("map.pcd"), &patch0).unwrap();
        write_pcd_binary(&bundle_cap.join("patches").join("0.pcd"), &patch0).unwrap();
        fs::write(bundle_cap.join("poses.txt"), "0.pcd 0 0 0 1 0 0 0\n").unwrap();

        let fallback = commit_captured_map_with_cancel_and_semantics(
            &store,
            "fallback_site",
            &bundle_cap,
            &bundle_cap.join("map.pcd"),
            "map",
            false,
            None,
            None,
            DynamicFilterPolicy {
                enabled: true,
                required: false,
            },
            |_, _, _| {},
        )
        .expect("best-effort fallback should commit");
        assert_eq!(fallback.point_count, patch0.len() as u64);
        assert_eq!(fallback.source_report["dynamic_filter"]["performed"], false);
        assert_eq!(fallback.source_report["dynamic_filter"]["success"], false);
        assert_eq!(
            fallback.source_report["dynamic_filter"]["code"],
            "dynamic_filter_failed"
        );
        let fallback_meta: Value = serde_json::from_str(
            &fs::read_to_string(store.map_path("fallback_site").unwrap().join("metadata.json"))
                .unwrap(),
        )
        .unwrap();
        assert_eq!(fallback_meta["dynamic_clean"]["applied"], false);

        // 2. Pure PCD capture without patches/poses succeeds even when dynamic_filter_required = true.
        let pcd_only_cap = tmp.join("cap_pcd_only");
        fs::create_dir_all(&pcd_only_cap).unwrap();
        let pure_pts = vec![
            LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 1.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 0.0, y: 1.0, z: 0.5 },
        ];
        write_binary_xyz_pcd_file(&pcd_only_cap.join("map.pcd"), &pure_pts).unwrap();

        let pcd_summary = commit_captured_map_with_cancel_and_semantics(
            &store,
            "pcd_only_site",
            &pcd_only_cap,
            &pcd_only_cap.join("map.pcd"),
            "map",
            false,
            None,
            None,
            DynamicFilterPolicy {
                enabled: true,
                required: true,
            },
            |_, _, _| {},
        )
        .expect("pure PCD capture without scan bundle should succeed");
        assert_eq!(pcd_summary.point_count, pure_pts.len() as u64);
        assert_eq!(pcd_summary.source_report["dynamic_filter"]["performed"], false);
        assert_eq!(pcd_summary.source_report["dynamic_filter"]["success"], true);
        assert_eq!(
            pcd_summary.source_report["dynamic_filter"]["code"],
            "no_patch_bundle"
        );

        // 3. Explicitly disabled dynamic_filter skips DUFO even when required = true.
        let disabled = commit_captured_map_with_cancel_and_semantics(
            &store,
            "disabled_site",
            &bundle_cap,
            &bundle_cap.join("map.pcd"),
            "map",
            false,
            None,
            None,
            DynamicFilterPolicy {
                enabled: false,
                required: true,
            },
            |_, _, _| {},
        )
        .expect("disabled dynamic_filter should commit");
        assert_eq!(disabled.source_report["dynamic_filter"]["performed"], false);
        assert_eq!(disabled.source_report["dynamic_filter"]["success"], true);
        assert_eq!(disabled.source_report["dynamic_filter"]["code"], "disabled");
        assert_no_temp_dirs(store.root_dir());

        let _ = fs::remove_dir_all(&tmp);
    }

    // F-07: unacknowledged FAILED jobs with a stray PCD must reject process and re-capture on retry.
    #[test]
    fn reject_unacked_process_retry() {
        let tmp = temp_root("unacked_retry");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let mut coord = SaveCoordinator::new(
            store,
            SaveCoordinatorConfig {
                snapshot_timeout_ms: 1_000,
                ..SaveCoordinatorConfig::default()
            },
        );
        let resp: Value =
            serde_json::from_str(&coord.save_map_json("req-unack", "site", false)).unwrap();
        let job_id = resp["status"]["job_id"].as_str().unwrap().to_owned();
        let created_at = resp["status"]["created_at_ms"].as_u64().unwrap();
        let _ = coord.drain_outbound_requests();
        assert_eq!(coord.expire_timed_out_snapshots_at(created_at + 1_000), 1);

        let pcd = PathBuf::from(resp["status"]["capture_dir"].as_str().unwrap()).join("map.pcd");
        write_binary_xyz_pcd_file(&pcd, &[LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 }]).unwrap();

        let proc_sync: Value = serde_json::from_str(&coord.process_save_map_json(&job_id)).unwrap();
        assert_eq!(proc_sync["success"], false);
        assert_eq!(proc_sync["reason_code"], "source_not_acknowledged");

        let (proc_async_s, work) = coord.start_process_save_map_async(&job_id);
        let proc_async: Value = serde_json::from_str(&proc_async_s).unwrap();
        assert!(work.is_none());
        assert_eq!(proc_async["reason_code"], "source_not_acknowledged");

        let (retry_s, retry_work) = coord.start_retry_save_map_async(&job_id);
        let retry_async: Value = serde_json::from_str(&retry_s).unwrap();
        assert!(retry_work.is_none());
        assert_eq!(retry_async["status"]["state"], "WAITING_SNAPSHOT");
        assert_eq!(retry_async["status"]["source_saved"], false);
        assert_eq!(coord.drain_outbound_requests().len(), 1);

        let retry_sync: Value = serde_json::from_str(&coord.retry_save_map_json(&job_id)).unwrap();
        assert_eq!(retry_sync["status"]["state"], "WAITING_SNAPSHOT");
        assert_eq!(retry_sync["status"]["source_saved"], false);
        let _ = fs::remove_dir_all(&tmp);
    }

    // F-07: acknowledged FAILED commit jobs reuse the verified PCD without re-capturing.
    #[test]
    fn reuse_acked_failed_commit() {
        let tmp = temp_root("acked_retry");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let mut coord = SaveCoordinator::new(store, SaveCoordinatorConfig::default());
        let resp: Value =
            serde_json::from_str(&coord.save_map_json("req-ack", "site", false)).unwrap();
        let job_id = resp["status"]["job_id"].as_str().unwrap().to_owned();
        let req = coord.drain_outbound_requests().pop().unwrap();
        let pcd = PathBuf::from(resp["status"]["capture_dir"].as_str().unwrap()).join("map.pcd");
        fs::write(&pcd, b"not a valid pcd").unwrap();

        let _ = coord.handle_snapshot_ack_async(&msg::SlamMapSnapshotAck {
            request_id: req.request_id,
            map_id: "site".into(),
            product_session_id: "persistent".into(),
            output_path: pcd.to_string_lossy().into_owned(),
            success: true,
            frame_id: "map".into(),
            point_count: 1,
            ..Default::default()
        });
        let failed: Value = serde_json::from_str(&coord.process_save_map_json(&job_id)).unwrap();
        assert_eq!(failed["success"], false);
        assert_eq!(coord.jobs[&job_id].state, "FAILED");
        assert!(coord.jobs[&job_id].source_saved);

        write_binary_xyz_pcd_file(
            &pcd,
            &[
                LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
                LtMapPointXyz { x: 0.5, y: 0.0, z: 0.0 },
            ],
        )
        .unwrap();
        let (retry_s, work) = coord.start_retry_save_map_async(&job_id);
        let retry_j: Value = serde_json::from_str(&retry_s).unwrap();
        assert_eq!(retry_j["success"], true);
        assert!(work.is_some());
        assert!(coord.drain_outbound_requests().is_empty());
        let _ = fs::remove_dir_all(&tmp);
    }

    // R-05: unacked FAILED/CANCELLED jobs with full bundles cannot be reoptimized.
    #[test]
    fn reject_unacked_reopt_bundle() {
        let tmp = temp_root("unacked_reopt");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let mut coord = SaveCoordinator::new(
            store,
            SaveCoordinatorConfig {
                snapshot_timeout_ms: 1_000,
                ..SaveCoordinatorConfig::default()
            },
        );
        for (req_id, state) in [("req-fail", "FAILED"), ("req-cancel", "CANCELLED")] {
            let resp: Value =
                serde_json::from_str(&coord.save_map_json(req_id, "site", false)).unwrap();
            let job_id = resp["status"]["job_id"].as_str().unwrap().to_owned();
            let _ = coord.drain_outbound_requests();
            let cap = PathBuf::from(resp["status"]["capture_dir"].as_str().unwrap());
            fs::create_dir_all(cap.join("patches")).unwrap();
            write_binary_xyz_pcd_file(
                &cap.join("map.pcd"),
                &[LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 }],
            )
            .unwrap();
            fs::write(cap.join("poses.txt"), "0 0 0 0 0 0 0 1\n").unwrap();
            let j = coord.jobs.get_mut(&job_id).unwrap();
            j.state = state.into();
            j.source_saved = false;

            let before_n = coord.jobs.len();
            let reopt_req = format!("reopt-{req_id}");
            let (out_s, work) = coord.start_reoptimize_save_map_async(&job_id, &reopt_req);
            let out: Value = serde_json::from_str(&out_s).unwrap();
            assert!(work.is_none());
            assert_eq!(out["success"], false);
            assert_eq!(out["reason_code"], "source_not_acknowledged");
            assert_eq!(coord.jobs.len(), before_n);
            assert!(!coord.request_to_job.contains_key(&reopt_req));
        }
        let _ = fs::remove_dir_all(&tmp);
    }

    // R-05: acked FAILED job (downstream error) with full bundle remains reoptimizable.
    #[test]
    fn reopt_acked_failed_ok() {
        let tmp = temp_root("acked_reopt");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let mut coord = SaveCoordinator::new(store, SaveCoordinatorConfig::default());
        let resp: Value =
            serde_json::from_str(&coord.save_map_json("req-src", "site", false)).unwrap();
        let job_id = resp["status"]["job_id"].as_str().unwrap().to_owned();
        let req = coord.drain_outbound_requests().pop().unwrap();
        let cap = PathBuf::from(resp["status"]["capture_dir"].as_str().unwrap());
        fs::create_dir_all(cap.join("patches")).unwrap();
        let pcd = cap.join("map.pcd");
        write_binary_xyz_pcd_file(&pcd, &[LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 }]).unwrap();
        fs::write(cap.join("poses.txt"), "0 0 0 0 0 0 0 1\n").unwrap();
        let _ = coord.handle_snapshot_ack_async(&msg::SlamMapSnapshotAck {
            request_id: req.request_id,
            map_id: "site".into(),
            product_session_id: "persistent".into(),
            output_path: pcd.to_string_lossy().into_owned(),
            success: true,
            frame_id: "map".into(),
            point_count: 1,
            ..Default::default()
        });
        coord.jobs.get_mut(&job_id).unwrap().state = "FAILED".into();
        let (out_s, work) = coord.start_reoptimize_save_map_async(&job_id, "reopt-ok");
        let out: Value = serde_json::from_str(&out_s).unwrap();
        assert_eq!(out["success"], true);
        assert!(work.is_some());
        let _ = fs::remove_dir_all(&tmp);
    }

    // M-02: non-empty source_job_id does not bypass source_saved on process or retry.
    #[test]
    fn reject_unacked_source_job_id() {
        let tmp = temp_root("unacked_src_id");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let mut coord = SaveCoordinator::new(store, SaveCoordinatorConfig::default());
        let resp: Value =
            serde_json::from_str(&coord.save_map_json("req-sid", "site", false)).unwrap();
        let job_id = resp["status"]["job_id"].as_str().unwrap().to_owned();
        let _ = coord.drain_outbound_requests();
        let pcd = PathBuf::from(resp["status"]["capture_dir"].as_str().unwrap()).join("map.pcd");
        write_binary_xyz_pcd_file(&pcd, &[LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 }]).unwrap();
        let j = coord.jobs.get_mut(&job_id).unwrap();
        j.state = "FAILED".into();
        j.source_saved = false;
        j.source_job_id = "archived-parent".into();

        let proc_j: Value = serde_json::from_str(&coord.process_save_map_json(&job_id)).unwrap();
        assert_eq!(proc_j["success"], false);
        assert_eq!(proc_j["reason_code"], "source_not_acknowledged");

        let (retry_s, work) = coord.start_retry_save_map_async(&job_id);
        let retry_j: Value = serde_json::from_str(&retry_s).unwrap();
        assert!(work.is_none());
        assert_eq!(retry_j["status"]["state"], "WAITING_SNAPSHOT");
        assert_eq!(retry_j["status"]["source_saved"], false);
        assert_eq!(coord.drain_outbound_requests().len(), 1);
        let _ = fs::remove_dir_all(&tmp);
    }

    // Rectangular walls rotated -26.5 deg plus far outdoor outliers yield display_yaw_deg
    // near +26.5 deg and exclude far outliers from robust_bounds_max.
    #[test]
    fn orientation_estimates_rotated_walls() {
        let theta = (-26.5_f32).to_radians();
        let (s, c) = theta.sin_cos();
        let mut pts = Vec::new();
        for k in 0..400 {
            let t = -10.0 + (k as f32) * 0.05;
            for iz in 0..6 {
                let z = 0.2 + (iz as f32) * 0.25;
                for &(lx, ly) in &[(t, -4.0), (t, 4.0), (-10.0, t * 0.4), (10.0, t * 0.4)] {
                    pts.push(LtMapPointXyz {
                        x: lx * c - ly * s,
                        y: lx * s + ly * c,
                        z,
                    });
                }
            }
        }
        // Far outdoor window-leak outliers (< 1% of total points).
        for k in 0..30 {
            pts.push(LtMapPointXyz {
                x: 80.0 + k as f32 * 0.2,
                y: -60.0,
                z: 1.0,
            });
        }
        let meta = estimate_map_orientation_json(&pts, Path::new("nonexistent_poses.txt"));
        let yaw = meta["display_yaw_deg"].as_f64().unwrap();
        let max_x = meta["robust_bounds_max"][0].as_f64().unwrap();
        assert!(
            (yaw - 26.5).abs() <= 1.0,
            "expected display_yaw_deg near +26.5 deg, got {yaw}"
        );
        assert!(
            max_x < 20.0,
            "expected robust_bounds_max[0] to exclude 80 m outdoor outliers, got {max_x}"
        );
    }

    // Adversarial: 45 deg circular-histogram seam, circular/isotropic clouds, NaN/Inf points,
    // and corrupt poses must never panic or emit non-finite orientation metadata.
    #[test]
    fn stress_orientation_edge_cases() {
        // 1. Exact +44.5 deg / -44.5 deg seam wrap-around.
        for &angle_deg in &[44.5_f32, -44.5_f32, 0.0_f32] {
            let (s, c) = angle_deg.to_radians().sin_cos();
            let mut pts = Vec::new();
            for k in 0..300 {
                let t = -8.0 + (k as f32) * 0.055;
                for iz in 0..4 {
                    let z = 0.2 + iz as f32 * 0.3;
                    for &(lx, ly) in &[(t, -3.0), (t, 3.0), (-8.0, t * 0.35), (8.0, t * 0.35)] {
                        pts.push(LtMapPointXyz { x: lx * c - ly * s, y: lx * s + ly * c, z });
                    }
                }
            }
            let meta = estimate_map_orientation_json(&pts, Path::new("missing.txt"));
            let yaw = meta["display_yaw_deg"].as_f64().unwrap();
            assert!(yaw.is_finite() && (-45.0..=45.0).contains(&yaw), "angle={angle_deg} yaw={yaw}");
            let mut err = (yaw + angle_deg as f64).rem_euclid(90.0);
            if err > 45.0 {
                err -= 90.0;
            }
            assert!(err.abs() <= 1.5, "angle={angle_deg}: yaw={yaw}, err={err}");
        }

        // 2. Empty, single-point, and all-NaN/Inf clouds.
        for cloud in [
            vec![],
            vec![LtMapPointXyz { x: 1.0, y: 2.0, z: 3.0 }],
            vec![
                LtMapPointXyz { x: f32::NAN, y: 0.0, z: 0.0 },
                LtMapPointXyz { x: f32::INFINITY, y: -f32::INFINITY, z: 1.0 },
            ],
        ] {
            let meta = estimate_map_orientation_json(&cloud, Path::new("missing.txt"));
            assert!(meta["display_yaw_deg"].as_f64().unwrap().is_finite());
        }

        // 3. Circular rotunda (no orthogonal walls) must stay finite in [-45, 45].
        let mut ring = Vec::new();
        for k in 0..720 {
            let a = (k as f32) * std::f32::consts::TAU / 720.0;
            for iz in 0..5 {
                ring.push(LtMapPointXyz {
                    x: 8.0 * a.cos(),
                    y: 8.0 * a.sin(),
                    z: iz as f32 * 0.4,
                });
            }
        }
        let meta = estimate_map_orientation_json(&ring, Path::new("missing.txt"));
        let yaw = meta["display_yaw_deg"].as_f64().unwrap();
        assert!(yaw.is_finite() && (-45.0..=45.0).contains(&yaw));
    }

    // End-to-end SaveMap commit auto-levels a 2-floor map whose 1F tilted 3.2 deg after stairs,
    // updates committed poses.txt/map.pcd, and records floor_leveling in metadata.json.
    #[test]
    fn commit_levels_tilted_multifloor_e2e() {
        use lingtu_map_opt_core::se3::{compose_pose, pose_with_rpy, LtMapOptPose};

        let tmp = temp_root("auto_level_e2e");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let cap = tmp.join("capture");
        let patches = cap.join("patches");
        fs::create_dir_all(&patches).unwrap();

        let mut poses = Vec::new();
        let mut cur = LtMapOptPose::identity();
        let dirs = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)];
        // 2F 16x16 m loop (64 frames), flat.
        for &(dx, dy) in &dirs {
            for _ in 0..16 {
                cur = compose_pose(cur, LtMapOptPose { x: dx, y: dy, z: 0.0, ..Default::default() });
                poses.push(cur);
            }
        }
        // Stairs descending 4 m with +3.2 deg pitch drift.
        for _ in 0..10 {
            let rel = pose_with_rpy(
                LtMapOptPose { x: 0.5, y: 0.0, z: -0.4, ..Default::default() },
                0.0,
                0.32_f64.to_radians(),
                0.0,
            );
            cur = compose_pose(cur, rel);
            poses.push(cur);
        }
        let f1_start = poses.len();
        // 1F 16x16 m loop (64 frames), tilted 3.2 deg.
        for &(dx, dy) in &dirs {
            for _ in 0..16 {
                cur = compose_pose(cur, LtMapOptPose { x: dx, y: dy, z: 0.0, ..Default::default() });
                poses.push(cur);
            }
        }

        // Write valid body-frame patch PCDs, poses.txt, and initial map.pcd.
        let patch_pts: Vec<LtMapPointXyz> = (-3..=3)
            .flat_map(|ix| {
                (-3..=3).map(move |iy| LtMapPointXyz {
                    x: ix as f32 * 0.25,
                    y: iy as f32 * 0.25,
                    z: -0.39,
                })
            })
            .collect();
        let mut poses_txt = String::new();
        let mut all_world = Vec::new();
        for (i, p) in poses.iter().enumerate() {
            let name = format!("patch_{i:06}.pcd");
            write_binary_xyz_pcd_file(&patches.join(&name), &patch_pts).unwrap();
            poses_txt.push_str(&format!(
                "{name} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6}\n",
                p.x, p.y, p.z, p.qw, p.qx, p.qy, p.qz
            ));
            for pt in &patch_pts {
                all_world.push(LtMapPointXyz {
                    x: pt.x + p.x as f32,
                    y: pt.y + p.y as f32,
                    z: pt.z + p.z as f32,
                });
            }
        }
        fs::write(cap.join("poses.txt"), &poses_txt).unwrap();
        let src_pcd = cap.join("map.pcd");
        write_binary_xyz_pcd_file(&src_pcd, &all_world).unwrap();

        let mut policy = DynamicFilterPolicy::default();
        policy.enabled = false;
        let _summary = commit_captured_map_with_cancel_and_semantics(
            &store,
            "tilted_site",
            &cap,
            &src_pcd,
            "map",
            false,
            None,
            None,
            policy,
            |_, _, _| {},
        )
        .expect("commit tilted map");

        let committed_dir = store.map_path("tilted_site").unwrap();
        let meta: Value = serde_json::from_str(
            &fs::read_to_string(committed_dir.join("metadata.json")).unwrap(),
        )
        .unwrap();
        assert_eq!(meta["floor_leveling"]["performed"], true, "meta={meta}");
        assert!(meta["floor_leveling"]["before_max_tilt_deg"].as_f64().unwrap() > 2.8);
        assert!(meta["floor_leveling"]["after_max_tilt_deg"].as_f64().unwrap() < 0.3);

        let committed_kfs = read_poses(&committed_dir.join("poses.txt")).unwrap();
        let f1_zspan = committed_kfs[f1_start..]
            .iter()
            .map(|k| k.pose.z)
            .fold(f64::NEG_INFINITY, f64::max)
            - committed_kfs[f1_start..]
                .iter()
                .map(|k| k.pose.z)
                .fold(f64::INFINITY, f64::min);
        assert!(
            f1_zspan < 0.15,
            "expected committed 1F Z span <0.15 m after SaveMap auto-level, got {f1_zspan:.3} m"
        );
        let _ = fs::remove_dir_all(&tmp);
    }
}
