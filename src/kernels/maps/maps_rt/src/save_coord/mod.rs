//! Pure-Rust SaveMap coordinator (`rt/slam/map_command` <-> `rt/slam/map_event`)
//! and atomic map-commit pipeline using `lingtu_map_core_rs::{pcd, dufo, grids}`.

use std::collections::HashMap;
use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};

use lingtu_zenoh_bus::generated::messages as msg;
use serde_json::{json, Value};

use crate::store::{copy_dir_recursive, MapStore};

mod commit;
mod coordinator;
mod pgo;
#[cfg(test)]
mod tests;

use commit::commit_captured_map_with_cancel;

pub use commit::{
    build_2d_artifacts, commit_captured_map, ensure_preview_pcd, prewarm_spatial_chunks,
    prewarm_spatial_chunks_with_options, write_map_pcd_with_preview,
};

pub const PREVIEW_MAX_POINTS: usize = 150_000;
pub const DEFAULT_SNAPSHOT_TIMEOUT_MS: u64 = 300_000;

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
        if let Err(e) = copy_dir_recursive(source_dir, &work.capture_dir) {
            let _ = fs::remove_dir_all(&work.capture_dir);
            return Err(format!("failed to clone capture dir: {e}"));
        }
        if work.cancel.load(Ordering::SeqCst) {
            let _ = fs::remove_dir_all(&work.capture_dir);
            return Err("cancelled".into());
        }
    }
    commit_captured_map_with_cancel(
        &work.store,
        &work.map_id,
        &work.capture_dir,
        &work.src_pcd,
        &work.frame_id,
        work.force_reoptimize,
        Some(work.cancel.as_ref()),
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
