use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use lingtu_zenoh_bus::generated::messages as msg;
use serde_json::{json, Value};

use crate::store::MapStore;

use super::{
    now_unix_ms, run_commit_work, PendingCapture, SaveCommitSummary, SaveCommitWork,
    SaveCoordinator, SaveCoordinatorConfig, SaveJob, SAVE_JOB_SEQ,
};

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

    pub(super) fn session_allowed(&self) -> bool {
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

    pub(super) fn enqueue_snapshot_request(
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

    pub(super) fn apply_snapshot_ack(&mut self, ack: &msg::SlamMapSnapshotAck) -> Option<String> {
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

    pub(super) fn prepare_reoptimize_job(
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
        match commit_res {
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
        }
    }

    pub(super) fn process_job_internal(&mut self, job_id: &str) -> Result<Value, (String, String)> {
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

pub(super) fn save_failure(action: &str, reason: &str, message: &str) -> String {
    json!({
        "action": action,
        "accepted": false,
        "success": false,
        "reason_code": reason,
        "message": message,
    })
    .to_string()
}
