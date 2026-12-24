//! Pure-Rust SaveMap coordinator (`rt/slam/map_command` <-> `rt/slam/map_event`)
//! and atomic map-commit pipeline using `lingtu_map_core_rs::{pcd, dufo, grids}`.

use std::collections::HashMap;
use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};

use lingtu_map_core_rs::common::LtMapPointXyz;
use lingtu_map_core_rs::dufo::{clean_static_map, CleanStaticOptions};
use lingtu_map_core_rs::grids::{
    compute_esdf_2d, encode_esdf_npz, encode_occupancy_npz, encode_pgm_p5,
    encode_traversability_npz, fuse_traversability_2d, occupancy_to_cost_2d, LtMapGridMeta,
    LtMapTraversabilityParams,
};
use lingtu_map_core_rs::pcd::{
    load_pcd_file, load_pcd_sampled_file, read_pcd_declared_point_count, validate_pcd_file,
    write_binary_xyz_pcd_file,
};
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
use lingtu_map_opt_core::pipeline::{assemble_pose_graph_constraints, pgo};
use lingtu_zenoh_bus::generated::messages as msg;
use serde_json::{json, Value};

use crate::store::{
    atomic_commit_dir, copy_capture_dir_for_work, copy_preserved_annotations, create_staging_dir,
    move_or_copy_dir, move_or_copy_file, verify_staged_map_artifacts, write_text_atomic, MapLock,
    MapStore,
};

pub const PREVIEW_MAX_POINTS: usize = 150_000;
pub const DEFAULT_SNAPSHOT_TIMEOUT_MS: u64 = 300_000;
pub const DEFAULT_SAVE_MAX_XY_M: f32 = 30.0;
pub const DEFAULT_SAVE_Z_BELOW_M: f32 = 4.0;
pub const DEFAULT_SAVE_Z_ABOVE_M: f32 = 10.0;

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
    commit_captured_map_with_cancel_and_semantics(
        &work.store,
        &work.map_id,
        &work.capture_dir,
        &work.src_pcd,
        &work.frame_id,
        work.force_reoptimize,
        Some(work.cancel.as_ref()),
        work.terrain_semantics.as_ref(),
        on_phase,
    )
}

struct PendingCapture {
    job_id: String,
    map_id: String,
    output_path: PathBuf,
    requested_at_ms: u64,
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
            },
        );
        self.outbound_requests.push(req);
    }

    fn apply_snapshot_ack(&mut self, ack: &msg::SlamMapSnapshotAck) -> Option<String> {
        let pending = self.pending_captures.remove(&ack.request_id)?;
        let now = now_unix_ms();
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

    pub fn handle_snapshot_ack(&mut self, ack: &msg::SlamMapSnapshotAck) {
        if let Some(job_id) = self.apply_snapshot_ack(ack) {
            let _ = self.process_job_internal(&job_id);
        }
    }

    pub fn handle_snapshot_ack_async(
        &mut self,
        ack: &msg::SlamMapSnapshotAck,
    ) -> Option<SaveCommitWork> {
        let job_id = self.apply_snapshot_ack(ack)?;
        self.begin_commit_job(&job_id).ok().flatten()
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
                return Err(save_failure(
                    "reoptimize_save_map",
                    "invalid_job_state",
                    "reoptimization job could not start",
                ));
            }
            Err((code, msg)) => return Err(save_failure("reoptimize_save_map", &code, &msg)),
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
        let job = self
            .jobs
            .get_mut(job_id)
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
        let Some((map_id, output_path, has_pcd)) = self.jobs.get(job_id).map(|j| {
            (
                j.map_id.clone(),
                j.output_path.clone(),
                j.output_path.is_file(),
            )
        }) else {
            return save_failure(
                "retry_save_map",
                "job_not_found",
                &format!("save job not found: {job_id}"),
            );
        };
        if has_pcd {
            if let Some(j) = self.jobs.get_mut(job_id) {
                j.state = "QUEUED".into();
                j.phase = "VALIDATE".into();
                j.progress = 0.20;
                j.source_saved = true;
                j.completed_at_ms = 0;
                j.updated_at_ms = now_unix_ms();
            }
            return self.process_save_map_json(job_id);
        }
        if !self.session_allowed() {
            return save_failure(
                "retry_save_map",
                "map_product_required",
                "Capturing a new snapshot requires a mapping-capable session",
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
        json!({
            "action": "retry_save_map",
            "accepted": true,
            "success": true,
            "status": status,
        })
        .to_string()
    }

    /// Retries a save job asynchronously: returns commit work when a cached capture PCD exists.
    pub fn start_retry_save_map_async(&mut self, job_id: &str) -> (String, Option<SaveCommitWork>) {
        let Some((state, map_id, output_path, has_pcd)) = self.jobs.get(job_id).map(|j| {
            (
                j.state.clone(),
                j.map_id.clone(),
                j.output_path.clone(),
                j.output_path.is_file(),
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
        if has_pcd {
            if let Some(j) = self.jobs.get_mut(job_id) {
                j.state = "QUEUED".into();
                j.phase = "VALIDATE".into();
                j.progress = 0.20;
                j.source_saved = true;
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

fn run_pgo_stage(
    source_work: &Path,
    optimized_work: &Path,
    force_reoptimize: bool,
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
            if manifest_path.exists() {
                let m = opt_map::read_patch_bundle_manifest(&manifest_path)
                    .map_err(|c| format!("invalid patch_bundle.manifest: {c}"))?;
                if !m.complete || m.dropped_count != 0 {
                    return Err("online LIO-SAM snapshot patch bundle is incomplete".into());
                }
                if let Some(rep_poses) = rep.get("pose_count").and_then(Value::as_u64) {
                    if rep_poses as usize != m.patch_count {
                        return Err(
                            "online LIO-SAM snapshot pose_count does not match patch_bundle.manifest"
                                .into(),
                        );
                    }
                }
            }
            let pose_count = rep.get("pose_count").and_then(Value::as_u64).unwrap_or(0) as usize;
            let loop_count = rep.get("loop_count").and_then(Value::as_u64).unwrap_or(0) as usize;
            return Ok(PgoOutcome {
                source_dir: source_work.to_path_buf(),
                performed: false,
                code: "online_isam2_preserved".into(),
                pose_count,
                sequential_count: 0,
                loop_count,
            });
        }
        if backend == Some("online_pgo")
            && performed
            && success
            && !force_reoptimize
            && !has_explicit_constraints
        {
            if manifest_path.exists() {
                let m = opt_map::read_patch_bundle_manifest(&manifest_path)
                    .map_err(|c| format!("invalid patch_bundle.manifest: {c}"))?;
                if !m.complete || m.dropped_count != 0 {
                    return Err("online PGO snapshot patch bundle is incomplete".into());
                }
                if let Some(rep_poses) = rep.get("pose_count").and_then(Value::as_u64) {
                    if rep_poses as usize != m.patch_count {
                        return Err(
                            "online PGO snapshot pose_count does not match patch_bundle.manifest"
                                .into(),
                        );
                    }
                }
            }
            let pose_count = rep.get("pose_count").and_then(Value::as_u64).unwrap_or(0) as usize;
            let loop_count = rep.get("loop_count").and_then(Value::as_u64).unwrap_or(0) as usize;
            return Ok(PgoOutcome {
                source_dir: source_work.to_path_buf(),
                performed: true,
                code: "online_graph_snapshot".into(),
                pose_count,
                sequential_count: pose_count.saturating_sub(1),
                loop_count,
            });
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
        let res = pgo(&map_files, constraints);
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
    if !assembly.ready {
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
            });
        }
        return Err(format!(
            "PGO constraint assembly failed ({}): {}",
            assembly.code, assembly.message
        ));
    }

    // `optimize_map` requires `patch_bundle.manifest`; synthesize one only inside the isolated work copy
    // when the capture omitted it (explicitly incomplete manifests were already honored above).
    if !manifest_path.exists() {
        write_synthetic_manifest(source_work, keyframes.len())?;
    }
    let res = pgo(&map_files, assembly.constraints);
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
    })
}

fn copy_saved_aux_artifacts(
    processed_dir: &Path,
    source_work: &Path,
    staging_dir: &Path,
    pgo_performed: bool,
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
        "map.removed.pcd",
    ] {
        let src = processed_dir.join(name);
        if src.is_file() {
            move_or_copy_file(&src, &staging_dir.join(name))?;
        }
    }

    let before_clean = processed_dir.join("map.before_clean.pcd");
    let preclean_fallback = processed_dir.join("map.pcd.preclean");
    if before_clean.is_file() {
        move_or_copy_file(&before_clean, &staging_dir.join("map.before_clean.pcd"))?;
    } else if preclean_fallback.is_file() {
        move_or_copy_file(&preclean_fallback, &staging_dir.join("map.before_clean.pcd"))?;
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

/// Drops points outside the XY/Z envelope around spatially decimated poses.
/// Axes with threshold <= 0.0 are disabled; missing poses or empty results keep input.
pub(crate) fn prune_points_to_trajectory_envelope(
    pts: &[LtMapPointXyz],
    poses_path: &Path,
    max_xy_m: f32,
    z_below_m: f32,
    z_above_m: f32,
) -> (Vec<LtMapPointXyz>, usize) {
    let use_xy = max_xy_m > 0.0 && max_xy_m.is_finite();
    let use_z_lo = z_below_m > 0.0 && z_below_m.is_finite();
    let use_z_hi = z_above_m > 0.0 && z_above_m.is_finite();
    if pts.is_empty() || (!use_xy && !use_z_lo && !use_z_hi) {
        return (pts.to_vec(), 0);
    }
    let Ok(keyframes) = read_poses(poses_path) else {
        return (pts.to_vec(), 0);
    };
    if keyframes.is_empty() {
        return (pts.to_vec(), 0);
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
    let check_chunk = |slice: &[LtMapPointXyz]| -> Vec<LtMapPointXyz> {
        let mut out = Vec::with_capacity(slice.len());
        for pt in slice {
            if !(pt.x.is_finite() && pt.y.is_finite() && pt.z.is_finite()) {
                continue;
            }
            let inside = anchors.iter().any(|pose| {
                if use_xy {
                    let dx = pt.x - pose[0];
                    let dy = pt.y - pose[1];
                    if dx * dx + dy * dy > max_xy_sq {
                        return false;
                    }
                }
                if use_z_lo && pt.z < pose[2] - z_below_m {
                    return false;
                }
                if use_z_hi && pt.z > pose[2] + z_above_m {
                    return false;
                }
                true
            });
            if inside {
                out.push(*pt);
            }
        }
        out
    };
    let kept = if pts.len() >= 100_000 {
        let workers = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(2)
            .clamp(1, 4);
        let chunk_len = pts.len().div_ceil(workers);
        let chunks: Vec<Vec<LtMapPointXyz>> = std::thread::scope(|s| {
            let handles: Vec<_> = pts
                .chunks(chunk_len)
                .map(|c| s.spawn(|| check_chunk(c)))
                .collect();
            handles
                .into_iter()
                .map(|h| h.join().unwrap_or_default())
                .collect()
        });
        let total: usize = chunks.iter().map(Vec::len).sum();
        let mut merged = Vec::with_capacity(total);
        for c in chunks {
            merged.extend(c);
        }
        merged
    } else {
        check_chunk(pts)
    };
    if kept.is_empty() {
        return (pts.to_vec(), 0);
    }
    let removed = pts.len() - kept.len();
    (kept, removed)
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
    let summary =
        commit_captured_map_inner(store, map_id, capture_dir, src_pcd, frame_id, false, |_, _, _| {})?;
    Ok((summary.content_epoch, summary.point_count))
}

fn commit_captured_map_inner<F>(
    store: &MapStore,
    map_id: &str,
    capture_dir: &Path,
    src_pcd: &Path,
    frame_id: &str,
    force_reoptimize: bool,
    on_phase: F,
) -> Result<SaveCommitSummary, String>
where
    F: FnMut(&str, f64, &str),
{
    commit_captured_map_with_cancel(
        store,
        map_id,
        capture_dir,
        src_pcd,
        frame_id,
        force_reoptimize,
        None,
        on_phase,
    )
}

fn commit_captured_map_with_cancel<F>(
    store: &MapStore,
    map_id: &str,
    capture_dir: &Path,
    src_pcd: &Path,
    frame_id: &str,
    force_reoptimize: bool,
    cancel: Option<&AtomicBool>,
    on_phase: F,
) -> Result<SaveCommitSummary, String>
where
    F: FnMut(&str, f64, &str),
{
    commit_captured_map_with_cancel_and_semantics(
        store,
        map_id,
        capture_dir,
        src_pcd,
        frame_id,
        force_reoptimize,
        cancel,
        None,
        on_phase,
    )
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
    let Some(_lock) = MapLock::try_acquire(store.root_dir(), &id, "save-map-commit") else {
        return Err(format!("map write in progress: {id}"));
    };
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
        fs::copy(src_pcd, &work_pcd)
            .map_err(|e| format!("failed to copy captured map.pcd to work dir: {e}"))?;
    }

    if is_cancelled() {
        return Err("cancelled".into());
    }
    // 1. Auto/explicit PGO loop-closure optimization BEFORE DUFO dynamic pruning.
    on_phase("OPTIMIZE_SOURCE", 0.35, "optimizing pose graph");
    let pgo_outcome = run_pgo_stage(&source_work, &optimized_work, force_reoptimize)?;
    let processed_dir = pgo_outcome.source_dir.as_path();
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
    let mut dufo_code = if has_patch_bundle {
        "skipped"
    } else {
        "no_patch_bundle"
    };
    let mut dufo_kept_xyz: Option<Vec<LtMapPointXyz>> = None;
    if has_patch_bundle {
        let mut opts = CleanStaticOptions::default();
        opts.map_dir = processed_dir.to_path_buf();
        opts.apply_to_map = true;
        opts.overwrite = true;
        opts.collect_kept_xyz = true;
        opts.skip_clean_pcd_write = true;
        let clean_res = clean_static_map(&opts);
        if clean_res.stats.success != 0 && clean_res.stats.applied != 0 {
            dufo_applied = true;
            dufo_removed = clean_res.stats.removed_points;
            dufo_kept_xyz = clean_res.kept_points_xyz;
            under_floor_removed = clean_res.under_floor.removed;
            under_floor_evaluated = clean_res.under_floor.evaluated;
            if !clean_res.under_floor.skip_reason.is_empty() {
                eprintln!(
                    "save_coord: under_floor skipped for map '{id}': {} (frames={}, floor_frames={})",
                    clean_res.under_floor.skip_reason,
                    clean_res.under_floor.frames,
                    clean_res.under_floor.floor_frames,
                );
                under_floor_skip_reason = Some(clean_res.under_floor.skip_reason);
            }
            dufo_code = "cleaned";
        } else if clean_res.stats.success == 0 {
            dufo_success = false;
            dufo_code = "dynamic_filter_failed";
            eprintln!(
                "save_coord: dynamic clean failed for map '{id}' ({}): {}",
                clean_res.reason_code, clean_res.message,
            );
        }
    }

    if is_cancelled() {
        return Err("cancelled".into());
    }
    on_phase("BUILD_ARTIFACTS", 0.72, "building navigation maps");
    let raw_pts = match dufo_kept_xyz {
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
    let pts_before_prune = raw_pts.len();
    let (pts, env_removed) = prune_points_to_trajectory_envelope(
        &raw_pts,
        &processed_dir.join("poses.txt"),
        env_max_xy_m,
        env_z_below_m,
        env_z_above_m,
    );
    drop(raw_pts);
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
    let map_pcd_staged = staging_dir.join("map.pcd");
    let (write_res, occ_ok) = std::thread::scope(|s| {
        let io_h = s.spawn(|| -> Result<(), String> {
            write_binary_xyz_pcd_file(&map_pcd_staged, &pts)
                .map_err(|e| format!("failed to write binary map.pcd: {}", e.message))?;
            std::thread::scope(|inner| {
                let chunk_h = inner.spawn(|| {
                    let _ = prewarm_spatial_chunks(&map_pcd_staged, &pts);
                });
                let prev = write_preview_pcd(&staging_dir, &pts);
                let _ = chunk_h.join();
                prev
            })
        });
        let occ = build_2d_artifacts(&staging_dir, &pts).is_ok();
        let io_res = io_h
            .join()
            .unwrap_or_else(|_| Err("map.pcd staging writer panicked".into()));
        (io_res, occ)
    });
    write_res?;
    copy_saved_aux_artifacts(processed_dir, &source_work, &staging_dir, pgo_outcome.performed)?;
    copy_preserved_annotations(&target_dir, &staging_dir)?;
    if let Some(grid) = terrain_semantics {
        if !grid.is_empty() {
            write_terrain_semantics_atomic(&staging_dir.join(TERRAIN_SEMANTICS_FILENAME), grid)?;
        }
    }

    let epoch = store.allocate_content_epoch()?;
    write_text_atomic(&staging_dir.join(".content_epoch"), &format!("{epoch}\n"))?;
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
    let metadata = json!({
        "schema_version": "lingtu.saved_map_artifacts.v1",
        "map_name": id,
        "frame_id": frame,
        "data_source": "mapd_rust",
        "source_profile": "save_map",
        "created_at": now_unix_ms().to_string(),
        "point_count": point_count,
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
        },
        "envelope_prune": envelope_prune.clone(),
        "artifacts": artifacts,
    });
    write_text_atomic(&staging_dir.join("metadata.json"), &metadata.to_string())?;

    // 4. Verify required artifacts exist & are non-empty, then atomically swap into place.
    on_phase("VERIFY", 0.92, "verifying map artifacts");
    verify_staged_map_artifacts(&staging_dir)?;
    if is_cancelled() {
        return Err("cancelled".into());
    }
    on_phase("COMMIT", 0.96, "committing map");
    atomic_commit_dir(store.root_dir(), &id, staging, &target_dir, true)?;

    let source_report = json!({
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
        },
        "envelope_prune": envelope_prune,
    });
    Ok(SaveCommitSummary {
        content_epoch: epoch,
        point_count,
        source_report,
    })
}

/// Builds 2D occupancy (`occupancy.npz`, `map.pgm`, `map.yaml`), `esdf.npz`, and
/// `traversability.npz` from 3D points using `lingtu_map_core_rs::grids`.
pub fn build_2d_artifacts(
    map_dir: &Path,
    pts: &[lingtu_map_core_rs::common::LtMapPointXyz],
) -> Result<LtMapGridMeta, String> {
    if pts.is_empty() {
        return Err("cannot build 2D grids from empty point cloud".into());
    }
    let resolution = 0.1_f64;
    let (min_x, min_y, max_x, max_y) = if pts.len() >= 262_144 {
        let workers = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(2)
            .clamp(2, 8);
        let chunk_sz = pts.len().div_ceil(workers);
        std::thread::scope(|s| {
            let handles: Vec<_> = pts
                .chunks(chunk_sz)
                .map(|chunk| {
                    s.spawn(move || {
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
                    })
                })
                .collect();
            let mut acc = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
            for h in handles {
                let (lx0, ly0, lx1, ly1) = h.join().unwrap();
                acc.0 = acc.0.min(lx0);
                acc.1 = acc.1.min(ly0);
                acc.2 = acc.2.max(lx1);
                acc.3 = acc.3.max(ly1);
            }
            acc
        })
    } else {
        let (mut lx0, mut ly0) = (f64::INFINITY, f64::INFINITY);
        let (mut lx1, mut ly1) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
        for p in pts {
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
    if !min_x.is_finite() {
        return Err("no finite XY points".into());
    }
    let pad = 0.5_f64;
    let origin_x = (min_x - pad).floor();
    let origin_y = (min_y - pad).floor();
    let cols = (((max_x + pad - origin_x) / resolution).ceil() as i32).clamp(1, 4096);
    let rows = (((max_y + pad - origin_y) / resolution).ceil() as i32).clamp(1, 4096);
    let n = (rows as usize) * (cols as usize);
    // Estimate local ground elevation per 1.0 m tile (10x10 cells) so ramps,
    // slopes, and non-zero/multi-floor ground levels classify obstacles relative
    // to local floor height instead of a hardcoded z = 0 plane.
    const TILE_CELLS: i32 = 10;
    let tile_cols = ((cols + TILE_CELLS - 1) / TILE_CELLS).max(1) as usize;
    let tile_rows = ((rows + TILE_CELLS - 1) / TILE_CELLS).max(1) as usize;
    let (tile_min_z, cell_min_z, global_min_z) =
        if pts.len() >= 262_144 && n <= 1_048_576 {
            let workers = std::thread::available_parallelism()
                .map(|n| n.get())
                .unwrap_or(2)
                .clamp(2, 4);
            let chunk_sz = pts.len().div_ceil(workers);
            let parts: Vec<_> = std::thread::scope(|s| {
                let handles: Vec<_> = pts
                    .chunks(chunk_sz)
                    .map(|chunk| {
                        s.spawn(move || {
                            let mut tmin = vec![f32::INFINITY; tile_rows * tile_cols];
                            let mut cmin = vec![f32::INFINITY; n];
                            let mut gmin = f32::INFINITY;
                            for p in chunk {
                                if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
                                    continue;
                                }
                                let col = (((p.x as f64) - origin_x) / resolution).floor() as i32;
                                let row = (((p.y as f64) - origin_y) / resolution).floor() as i32;
                                if col < 0 || col >= cols || row < 0 || row >= rows {
                                    continue;
                                }
                                let idx = (row as usize) * (cols as usize) + (col as usize);
                                if p.z < cmin[idx] {
                                    cmin[idx] = p.z;
                                }
                                let tidx = (row / TILE_CELLS) as usize * tile_cols
                                    + (col / TILE_CELLS) as usize;
                                if p.z < tmin[tidx] {
                                    tmin[tidx] = p.z;
                                }
                                if p.z < gmin {
                                    gmin = p.z;
                                }
                            }
                            (tmin, cmin, gmin)
                        })
                    })
                    .collect();
                handles.into_iter().map(|h| h.join().unwrap()).collect()
            });
            let mut iter = parts.into_iter();
            let (mut tmin, mut cmin, mut gmin) = iter.next().unwrap();
            for (ptmin, pcmin, pgmin) in iter {
                for (a, b) in tmin.iter_mut().zip(ptmin.iter()) {
                    if *b < *a {
                        *a = *b;
                    }
                }
                for (a, b) in cmin.iter_mut().zip(pcmin.iter()) {
                    if *b < *a {
                        *a = *b;
                    }
                }
                if pgmin < gmin {
                    gmin = pgmin;
                }
            }
            (tmin, cmin, gmin)
        } else {
            let mut tmin = vec![f32::INFINITY; tile_rows * tile_cols];
            let mut cmin = vec![f32::INFINITY; n];
            let mut gmin = f32::INFINITY;
            for p in pts {
                if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
                    continue;
                }
                let col = (((p.x as f64) - origin_x) / resolution).floor() as i32;
                let row = (((p.y as f64) - origin_y) / resolution).floor() as i32;
                if col < 0 || col >= cols || row < 0 || row >= rows {
                    continue;
                }
                let idx = (row as usize) * (cols as usize) + (col as usize);
                if p.z < cmin[idx] {
                    cmin[idx] = p.z;
                }
                let tc = (col / TILE_CELLS) as usize;
                let tr = (row / TILE_CELLS) as usize;
                let tidx = tr * tile_cols + tc;
                if p.z < tmin[tidx] {
                    tmin[tidx] = p.z;
                }
                if p.z < gmin {
                    gmin = p.z;
                }
            }
            (tmin, cmin, gmin)
        };

    // Detect obstacle-only tiles (e.g. a flat tabletop occluding the floor): check
    // 4-connected neighbors for a sharp vertical step (0.55..1.80 m) WITHOUT
    // intermediate surface cells bridging the height gap, so continuous stairs and
    // diagonal ramps stay traversable ground while suspended tabletops stay occupied.
    let tile_has_bridge = |nr: usize, nc: usize, z_lo: f32, z_hi: f32| -> bool {
        let r0 = nr * (TILE_CELLS as usize);
        let r1 = (r0 + (TILE_CELLS as usize)).min(rows as usize);
        let c0 = nc * (TILE_CELLS as usize);
        let c1 = (c0 + (TILE_CELLS as usize)).min(cols as usize);
        for r in r0..r1 {
            let base = r * (cols as usize);
            for c in c0..c1 {
                let cz = cell_min_z[base + c];
                if cz.is_finite() && cz > z_lo && cz < z_hi {
                    return true;
                }
            }
        }
        false
    };

    let mut tile_ground_z = tile_min_z.clone();
    let mut tile_has_ground = vec![false; tile_rows * tile_cols];
    for tr in 0..tile_rows {
        for tc in 0..tile_cols {
            let tidx = tr * tile_cols + tc;
            let local_min = tile_min_z[tidx];
            if !local_min.is_finite() {
                continue;
            }
            let mut has_neighbor = false;
            let mut sharp_lower_floor = f32::INFINITY;
            for (dr, dc) in [(-1i32, 0i32), (1, 0), (0, -1), (0, 1)] {
                let nr = tr as i32 + dr;
                let nc = tc as i32 + dc;
                if nr < 0 || nr >= tile_rows as i32 || nc < 0 || nc >= tile_cols as i32 {
                    continue;
                }
                let nz = tile_min_z[(nr as usize) * tile_cols + (nc as usize)];
                if !nz.is_finite() {
                    continue;
                }
                has_neighbor = true;
                let step = local_min - nz;
                if step > 0.55
                    && step < 1.8
                    && !tile_has_bridge(nr as usize, nc as usize, nz + 0.15, local_min - 0.15)
                    && nz < sharp_lower_floor
                {
                    sharp_lower_floor = nz;
                }
            }
            if sharp_lower_floor.is_finite() {
                tile_ground_z[tidx] = sharp_lower_floor;
                tile_has_ground[tidx] = false;
            } else if has_neighbor {
                tile_has_ground[tidx] = true;
            } else {
                // Isolated tile: preserve upper floors (>= 1.8 m) and map-level terrain,
                // only suppressing floating obstacle returns 0.55..1.8 m above the map floor.
                let above_map_floor = local_min - global_min_z;
                tile_has_ground[tidx] = !(above_map_floor > 0.55 && above_map_floor < 1.8);
            }
        }
    }

    // Grow connected ground cells via 4-connected BFS (<= 0.25 m step, matching the
    // 0.25 m occupancy threshold) from floor-level cells in ground-supported tiles.
    // Continuous stairs and ramps propagate smoothly as ground, while sharp obstacle
    // tops (including mid-tile tabletops with floor visible at tile edges) cannot be
    // reached across > 0.25 m vertical drops and fall back to tile_ground_z as occupied.
    let cols_u = cols as usize;
    let rows_u = rows as usize;
    let mut cell_is_ground = vec![false; n];
    let mut bfs = std::collections::VecDeque::new();
    for r in 0..rows_u {
        let tr = r / (TILE_CELLS as usize);
        let rbase = r * cols_u;
        for c in 0..cols_u {
            let idx = rbase + c;
            let cz = cell_min_z[idx];
            if !cz.is_finite() {
                continue;
            }
            let tidx = tr * tile_cols + (c / (TILE_CELLS as usize));
            if tile_has_ground[tidx] && cz <= tile_min_z[tidx] + 0.25 {
                cell_is_ground[idx] = true;
                bfs.push_back((r, c));
            }
        }
    }
    while let Some((r, c)) = bfs.pop_front() {
        let z_cur = cell_min_z[r * cols_u + c];
        for (dr, dc) in [(-1isize, 0isize), (1, 0), (0, -1), (0, 1)] {
            let nr = r as isize + dr;
            let nc = c as isize + dc;
            if nr < 0 || nr >= rows_u as isize || nc < 0 || nc >= cols_u as isize {
                continue;
            }
            let nr_u = nr as usize;
            let nc_u = nc as usize;
            let nidx = nr_u * cols_u + nc_u;
            if cell_is_ground[nidx] {
                continue;
            }
            let nz = cell_min_z[nidx];
            if nz.is_finite() && (nz - z_cur).abs() <= 0.25 {
                cell_is_ground[nidx] = true;
                bfs.push_back((nr_u, nc_u));
            }
        }
    }

    let grid = if pts.len() >= 262_144 && n <= 1_048_576 {
        let workers = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(2)
            .clamp(2, 4);
        let chunk_sz = pts.len().div_ceil(workers);
        let ground_ref = &cell_is_ground;
        let cmin_ref = &cell_min_z;
        let tgz_ref = &tile_ground_z;
        let parts: Vec<Vec<i8>> = std::thread::scope(|s| {
            let handles: Vec<_> = pts
                .chunks(chunk_sz)
                .map(|chunk| {
                    s.spawn(move || {
                        let mut lg = vec![-1i8; n];
                        for p in chunk {
                            if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
                                continue;
                            }
                            let col = (((p.x as f64) - origin_x) / resolution).floor() as i32;
                            let row = (((p.y as f64) - origin_y) / resolution).floor() as i32;
                            if col < 0 || col >= cols || row < 0 || row >= rows {
                                continue;
                            }
                            let tidx = (row / TILE_CELLS) as usize * tile_cols
                                + (col / TILE_CELLS) as usize;
                            let idx = (row as usize) * cols_u + (col as usize);
                            let ground_z = if ground_ref[idx] {
                                cmin_ref[idx]
                            } else {
                                tgz_ref[tidx]
                            };
                            if !ground_z.is_finite() {
                                continue;
                            }
                            let dz = p.z - ground_z;
                            if dz > 0.25 && dz < 1.8 {
                                lg[idx] = 100;
                            } else if ground_ref[idx] && dz <= 0.25 && lg[idx] < 0 {
                                lg[idx] = 0;
                            }
                        }
                        lg
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });
        let mut iter = parts.into_iter();
        let mut merged = iter.next().unwrap();
        for part in iter {
            for (dst, w) in merged.iter_mut().zip(part.iter()) {
                if *w == 100 {
                    *dst = 100;
                } else if *w == 0 && *dst < 0 {
                    *dst = 0;
                }
            }
        }
        merged
    } else {
        let mut lg = vec![-1i8; n];
        for p in pts {
            if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
                continue;
            }
            let col = (((p.x as f64) - origin_x) / resolution).floor() as i32;
            let row = (((p.y as f64) - origin_y) / resolution).floor() as i32;
            if col < 0 || col >= cols || row < 0 || row >= rows {
                continue;
            }
            let tc = (col / TILE_CELLS) as usize;
            let tr = (row / TILE_CELLS) as usize;
            let tidx = tr * tile_cols + tc;
            let idx = (row as usize) * cols_u + (col as usize);
            let ground_z = if cell_is_ground[idx] {
                cell_min_z[idx]
            } else {
                tile_ground_z[tidx]
            };
            if !ground_z.is_finite() {
                continue;
            }
            let dz = p.z - ground_z;
            if dz > 0.25 && dz < 1.8 {
                lg[idx] = 100;
            } else if cell_is_ground[idx] && dz <= 0.25 && lg[idx] < 0 {
                lg[idx] = 0;
            }
        }
        lg
    };
    let meta = LtMapGridMeta {
        rows,
        cols,
        resolution,
        origin_x,
        origin_y,
    };

    let occ_npz = encode_occupancy_npz(&grid, &meta).map_err(|e| e.message)?;
    fs::write(map_dir.join("occupancy.npz"), occ_npz).map_err(|e| e.to_string())?;
    let pgm = encode_pgm_p5(&grid, rows, cols).map_err(|e| e.message)?;
    fs::write(map_dir.join("map.pgm"), pgm).map_err(|e| e.to_string())?;
    let yaml = format!(
        "image: map.pgm\nresolution: {resolution}\norigin: [{origin_x}, {origin_y}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
    );
    write_text_atomic(&map_dir.join("map.yaml"), &yaml)?;

    let cost = occupancy_to_cost_2d(&grid);
    let (dist, gx, gy) = compute_esdf_2d(&cost, rows, cols, resolution, 50.0).map_err(|e| e.message)?;
    let esdf_npz = encode_esdf_npz(&dist, &gx, &gy, &meta).map_err(|e| e.message)?;
    fs::write(map_dir.join("esdf.npz"), esdf_npz).map_err(|e| e.to_string())?;

    let trav = fuse_traversability_2d(
        &cost,
        None,
        Some(&dist),
        None,
        &LtMapTraversabilityParams::default(),
    )
    .map_err(|e| e.message)?;
    let trav_npz = encode_traversability_npz(&trav, &meta).map_err(|e| e.message)?;
    fs::write(map_dir.join("traversability.npz"), trav_npz).map_err(|e| e.to_string())?;
    Ok(meta)
}

fn write_preview_pcd(map_dir: &Path, points: &[LtMapPointXyz]) -> Result<(), String> {
    let preview_path = map_dir.join("preview.pcd");
    if points.len() <= PREVIEW_MAX_POINTS {
        let _ = fs::remove_file(&preview_path);
        return Ok(());
    }
    let total = points.len() as u64;
    let mut preview = Vec::with_capacity(PREVIEW_MAX_POINTS);
    for i in 0..PREVIEW_MAX_POINTS {
        let idx = ((i as u64 * total) / (PREVIEW_MAX_POINTS as u64)) as usize;
        preview.push(points[idx]);
    }
    write_binary_xyz_pcd_file(&preview_path, &preview)
        .map_err(|e| format!("failed to write preview.pcd: {}", e.message))
}

/// Writes `map.pcd` as binary XYZ and maintains `preview.pcd` (uniformly sampled to
/// `PREVIEW_MAX_POINTS` when larger, removed when <= threshold).
pub fn write_map_pcd_with_preview(
    map_dir: &Path,
    points: &[LtMapPointXyz],
) -> Result<(), String> {
    write_binary_xyz_pcd_file(&map_dir.join("map.pcd"), points)
        .map_err(|e| format!("failed to write binary map.pcd: {}", e.message))?;
    write_preview_pcd(map_dir, points)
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
    let tmp_path = map_dir.join("preview.pcd.tmp");
    write_binary_xyz_pcd_file(&tmp_path, &sampled.points)
        .map_err(|e| format!("failed to write preview.pcd.tmp: {}", e.message))?;
    fs::rename(&tmp_path, &preview_path)
        .map_err(|e| format!("failed to rename preview.pcd.tmp: {e}"))?;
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
    if fs::rename(&tmp_path, final_path).is_ok() {
        return Ok(());
    }
    #[cfg(windows)]
    {
        let _ = fs::remove_file(final_path);
        if fs::rename(&tmp_path, final_path).is_ok() {
            return Ok(());
        }
    }
    let _ = fs::remove_file(&tmp_path);
    Err(format!("failed to rename {} -> {}", tmp_path.display(), final_path.display()))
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
    let (chunk_size_m, min_points) = default_chunk_options();
    prewarm_spatial_chunks_with_options(pcd_path, points, chunk_size_m, min_points)
}

/// Pre-warms `.chunks/` (`LTCHNK01` v1) beside `pcd_path` with explicit chunking options.
pub fn prewarm_spatial_chunks_with_options(
    pcd_path: &Path,
    points: &[LtMapPointXyz],
    chunk_size_m: f32,
    min_points_for_chunking: usize,
) -> Result<bool, String> {
    let (pcd_size_bytes, pcd_mtime_ns) = file_stamp(pcd_path)?;
    let plan = build_spatial_chunk_plan(
        points,
        chunk_size_m,
        min_points_for_chunking,
        pcd_size_bytes,
        pcd_mtime_ns,
    );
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

    if plan.tiles.len() >= 4 {
        let workers = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .clamp(1, 8)
            .min(plan.tiles.len());
        let chunk_len = plan.tiles.len().div_ceil(workers);
        let first_err: std::sync::Mutex<Option<String>> = std::sync::Mutex::new(None);
        std::thread::scope(|s| {
            let chunks_ref = &chunks_dir;
            let err_ref = &first_err;
            for slice in plan.tiles.chunks(chunk_len) {
                s.spawn(move || {
                    for tile in slice {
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
            let tile_path = chunks_dir.join(format!("c_{}_{}.bin", tile.cx, tile.cy));
            if let Err(e) = write_bytes_atomic(&tile_path, &tile.payload_bytes) {
                let _ = fs::remove_dir_all(&chunks_dir);
                return Err(e);
            }
        }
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

        // DUFO dynamic cleaning ran after PGO and preserved backup/removed PCDs.
        assert!(map_dir.join("map.before_clean.pcd").is_file());
        assert!(map_dir.join("map.removed.pcd").is_file());
        let preclean_cnt = read_pcd_declared_point_count(&map_dir.join("map.before_clean.pcd")).unwrap();
        assert!(
            committed_pts < preclean_cnt,
            "expected DUFO to remove ghost point: before={preclean_cnt}, after={committed_pts}"
        );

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
            "map.pgm",
            "map.yaml",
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

        let summary = commit_captured_map_inner(
            &store,
            "hall_e2e",
            &capture_dir,
            &capture_dir.join("map.pcd"),
            "map",
            false,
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
        assert_eq!(
            read_pcd_declared_point_count(&map_dir.join("map.removed.pcd")).unwrap(),
            df["removed_points"].as_u64().unwrap()
        );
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

        let summary = commit_captured_map_inner(
            &store,
            "skip_site",
            &capture_dir,
            &capture_dir.join("map.pcd"),
            "map",
            false,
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
        let pgm = fs::read(tmp.join("map.pgm")).unwrap();
        // Skip P5 header ("P5\n<cols> <rows>\n255\n").
        let mut nl = 0;
        let mut hdr_end = 0;
        for (i, &b) in pgm.iter().enumerate() {
            if b == b'\n' {
                nl += 1;
                if nl == 3 {
                    hdr_end = i + 1;
                    break;
                }
            }
        }
        let pixels = &pgm[hdr_end..];
        let pixel_at = |x: f64, y: f64| -> u8 {
            let col = ((x - meta.origin_x) / meta.resolution).floor() as usize;
            let row = ((y - meta.origin_y) / meta.resolution).floor() as usize;
            let pgm_row = (meta.rows as usize - 1) - row;
            pixels[pgm_row * (meta.cols as usize) + col]
        };
        // PGM: 0 = occupied (100), 254 = free (0), 205 = unknown (-1).
        assert_eq!(pixel_at(2.5, 0.5), 0, "tile-aligned tabletop must be occupied");
        assert_eq!(pixel_at(0.5, 0.5), 0, "mid-tile tabletop interior must be occupied");
        assert_eq!(pixel_at(0.05, 0.05), 254, "floor bordering mid-tile tabletop stays free");
        assert_eq!(pixel_at(5.5, 0.5), 254, "stair tread must stay free, not wall");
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
        let pgm = fs::read(tmp.join("map.pgm")).unwrap();
        let mut nl = 0;
        let mut hdr_end = 0;
        for (i, &b) in pgm.iter().enumerate() {
            if b == b'\n' {
                nl += 1;
                if nl == 3 {
                    hdr_end = i + 1;
                    break;
                }
            }
        }
        let pixels = &pgm[hdr_end..];
        let pixel_at = |x: f64, y: f64| -> u8 {
            let col = ((x - meta.origin_x) / meta.resolution).floor() as usize;
            let row = ((y - meta.origin_y) / meta.resolution).floor() as usize;
            let pgm_row = (meta.rows as usize - 1) - row;
            pixels[pgm_row * (meta.cols as usize) + col]
        };
        assert_eq!(pixel_at(0.55, 0.55), 254, "floor cell stays free");
        assert_eq!(pixel_at(1.55, 1.55), 0, "obstacle above floor must be occupied");
        assert_eq!(pixel_at(2.55, 2.55), 0, "tile-aligned tabletop must be occupied");
        let occ_npz = fs::read(tmp.join("occupancy.npz")).unwrap();
        assert!(!occ_npz.is_empty());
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

        let kept = run_pgo_stage(&src_ok, &opt_ok, false).expect("preserve online_pgo snapshot");
        assert_eq!(kept.source_dir, src_ok);
        assert!(kept.performed);
        assert_eq!(kept.code, "online_graph_snapshot");
        assert_eq!(kept.pose_count, 3);
        assert_eq!(kept.sequential_count, 2);
        assert_eq!(kept.loop_count, 2);

        // Incomplete manifest on a performed online_pgo snapshot must fail.
        fs::write(
            src_ok.join("patch_bundle.manifest"),
            "LINGTU_PATCH_BUNDLE_V1\ncomplete 0\ndropped_count 1\nfirst_sequence 0\nlast_sequence 2\npatch_count 3\n",
        )
        .unwrap();
        assert!(run_pgo_stage(&src_ok, &opt_ok, false).is_err());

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

        let fallback = run_pgo_stage(&src_no, &opt_no, false).expect("online_no_loops fallthrough");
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
            // 29.8 m from last pose (2.4, 0, 0), 30.2 m from (2.0, 0, 0): proves last pose kept.
            LtMapPointXyz { x: 32.2, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 50.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 1.0, y: 0.0, z: 12.0 },
            LtMapPointXyz { x: 1.0, y: 0.0, z: -6.0 },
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
        assert!(pruned.iter().any(|p| (p.x - 32.2).abs() < 1e-4));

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

        let far_only = vec![LtMapPointXyz { x: 50.0, y: 50.0, z: 20.0 }];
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
        let summary = commit_captured_map_inner(
            &store,
            "env_meta_site",
            &cap_dir,
            &cap_dir.join("map.pcd"),
            "map",
            false,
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
}
