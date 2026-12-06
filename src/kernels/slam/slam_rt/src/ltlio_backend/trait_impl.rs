use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Instant;

use crate::frames::compose_poses;
use crate::native_relocalizer::{NativeRelocalizer, RelocalizeOutcome, UnavailableGlobalLocalizer};
use crate::profile::read_profile;
use crate::types::{
    new_source_epoch, GnssSample, ImuSample, LidarFrame, MapGeometrySnapshot, OdomSample, Pose3d,
    RelocalizationProgressSnapshot, RelocalizationSearch, SlamBackend, SlamConfig, SlamMode,
    SlamOutputs, SlamState, Status, Transform3d,
};

use super::profile_config::parse_profile_configs;
use super::{
    state_to_body_twist, AsyncLoadMapJob, AsyncRelocalizeJob, AsyncSaveJob, LtlioBackend,
};

impl SlamBackend for LtlioBackend {
    fn configure(&mut self, config: &SlamConfig) -> Status {
        self.wait_load_map_async();
        self.cancel_relocalize_async();
        self.slam_config = config.clone();

        if !config.config_path.is_empty() {
            let doc = match read_profile(Path::new(&config.config_path)) {
                Ok(d) => d,
                Err(err) => return Status::error(format!("profile_load_failed: {err}")),
            };
            let (fe_cfg, om_cfg, mut reloc_cfg, gate_cfg, track_gate_cfg, rt_params) =
                parse_profile_configs(&doc);
            reloc_cfg.chunk_size_m = self.chunk_size_m;
            reloc_cfg.min_points_for_chunking = self.min_points_for_chunking;
            self.frontend.configure(fe_cfg);
            if let Err(err) = self.online_loop.configure(om_cfg) {
                return Status::error(format!("online_mapping_config_failed: {err}"));
            }
            if let Ok(mut reloc) = self.relocalizer.lock() {
                reloc.set_config(reloc_cfg);
            }
            self.reloc_gate_cfg = gate_cfg;
            self.track_gate_cfg = track_gate_cfg;
            self.r_bi = rt_params.r_bi;
            self.t_bi = rt_params.t_bi;
            self.map_bounds_margin_m = rt_params.map_bounds_margin_m;
            self.max_lidar_buffer = rt_params.max_lidar_buffer;
        }
        self.recompute_extrinsics();
        self.frontend_anchor = Pose3d::default();
        self.frontend_anchored = false;
        self.pending_lidar.clear();

        self.configured = true;
        self.outputs.state = SlamState::Initializing;
        self.outputs.alive = true;
        self.outputs.reason = "configured".to_owned();
        self.outputs.source_epoch = new_source_epoch();
        self.outputs.relocalization_min_inliers = self.reloc_gate_cfg.min_inliers;
        self.outputs.relocalization_min_evaluated_points =
            self.reloc_gate_cfg.min_evaluated_points;
        Status::ok("configured")
    }

    fn set_mode(&mut self, mode: SlamMode, map_path: &str) -> Status {
        self.cancel_relocalize_async();
        self.reloc_attempt = 0;
        self.reloc_progress.reset();
        self.mode = mode;
        match mode {
            SlamMode::Mapping => {
                self.odometry_only = false;
                self.localizing_since = None;
                self.mapping_paused = false;
                self.outputs.state = if self.frontend.is_map_ready() {
                    SlamState::Tracking
                } else {
                    SlamState::Initializing
                };
                self.outputs.reason = if self.frontend.is_map_ready() {
                    "tracking".to_owned()
                } else {
                    "mapping".to_owned()
                };
                if self.outputs.map_odom_tf.is_none() {
                    self.outputs.map_odom_tf = Some(Transform3d {
                        frame_id: self.slam_config.map_frame.clone(),
                        child_frame_id: self.slam_config.odom_frame.clone(),
                        pose: Pose3d::default(),
                    });
                }
                Status::ok("mode_mapping")
            }
            SlamMode::Localization => {
                if !map_path.is_empty() {
                    let st = self.load_map(map_path);
                    if !st.ok {
                        return st;
                    }
                }
                self.odometry_only = false;
                self.mapping_paused = true;
                self.localizing_since = Some(Instant::now());
                self.outputs.map_odom_tf = None;
                self.outputs.state = SlamState::Localizing;
                self.outputs.confidence = 0.0;
                self.outputs.reason = "awaiting_relocalization".to_owned();
                Status::ok("mode_localization")
            }
        }
    }

    fn start_odometry(&mut self) -> Status {
        let st = self.reset();
        if !st.ok {
            return st;
        }
        let st = self.set_mode(SlamMode::Mapping, "");
        if !st.ok {
            return st;
        }
        let st = self.pause_mapping(true);
        if st.ok {
            self.odometry_only = true;
            self.outputs.global_map_state = "odometry_only".to_owned();
        }
        st
    }

    fn pause_mapping(&mut self, paused: bool) -> Status {
        self.mapping_paused = paused;
        if !paused {
            self.odometry_only = false;
        }
        self.outputs.global_map_state = if paused {
            if self.odometry_only {
                "odometry_only".to_owned()
            } else {
                "paused".to_owned()
            }
        } else {
            "active".to_owned()
        };
        Status::ok(if paused {
            "mapping_paused"
        } else {
            "mapping_resumed"
        })
    }

    fn restore_mapping(&mut self, map_path: &str) -> Status {
        if map_path.is_empty() {
            return Status::error("missing_map_path");
        }
        self.cancel_relocalize_async();
        let load_st = self.load_map(map_path);
        if !load_st.ok {
            return load_st;
        }
        self.restore_mapping_loaded(map_path)
    }

    fn restore_mapping_loaded(&mut self, map_path: &str) -> Status {
        if map_path.is_empty() {
            return Status::error("missing_map_path");
        }
        let reset_st = self.reset();
        if !reset_st.ok {
            return reset_st;
        }
        let path = Path::new(map_path);
        let map_dir = if path.is_dir() {
            path
        } else {
            path.parent().unwrap_or_else(|| Path::new("."))
        };
        if let Err(err) = self.online_loop.restore_archive(map_dir) {
            return Status::error(format!("restore_archive_failed: {err}"));
        }
        self.mode = SlamMode::Localization;
        self.odometry_only = false;
        self.mapping_paused = true;
        self.localizing_since = Some(Instant::now());
        self.outputs.map_odom_tf = None;
        self.outputs.state = SlamState::Localizing;
        self.outputs.reason = "mapping_restored_relocalization_required".to_owned();
        self.sync_online_loop_outputs(self.outputs.stamp_s);
        Status::ok("mapping_restored_relocalization_required")
    }

    fn set_elevator(&mut self, active: bool) -> Status {
        let st = self.frontend.set_elevator(active);
        self.outputs.elevator = self.frontend.elevator_status().clone();
        st
    }

    fn feed_imu(&mut self, sample: &ImuSample) -> Status {
        if !sample.stamp_s.is_finite() {
            self.outputs.dropped_imu_frames += 1;
            return Status::error("nonfinite_imu_timestamp");
        }
        if self.last_imu_stamp_s.is_finite() && sample.stamp_s < self.last_imu_stamp_s {
            self.outputs.imu_rollback_count += 1;
            return Status::error("imu_timestamp_rollback");
        }
        self.last_imu_stamp_s = sample.stamp_s;
        self.outputs.last_imu_s = sample.stamp_s;
        self.imu_samples_since_lidar += 1;

        if let Some(state) = self.frontend.feed_imu(sample) {
            self.anchor_frontend_output();
            let pose = self.body_pose_from_imu_state(&state);
            let twist = state_to_body_twist(
                &state,
                [sample.gx, sample.gy, sample.gz],
                &self.r_bi,
                self.t_bi,
                &self.frontend_anchor,
                &pose,
            );
            self.outputs.stamp_s = sample.stamp_s;
            self.outputs.alive = true;
            self.outputs.odometry_odom_body = Some(pose);
            self.outputs.odometry_twist_body = Some(twist);
            self.outputs.ltlio_velocity_x = state.v[0];
            self.outputs.ltlio_velocity_y = state.v[1];
            self.outputs.ltlio_velocity_z = state.v[2] + state.vz;
            self.outputs.imu_buffer = self.frontend.imu_process().len() as i32;
            if self.mode == SlamMode::Mapping && self.outputs.map_odom_tf.is_none() {
                self.outputs.map_odom_tf = Some(Transform3d {
                    frame_id: self.slam_config.map_frame.clone(),
                    child_frame_id: self.slam_config.odom_frame.clone(),
                    pose: Pose3d::default(),
                });
            }
        }
        // Drain any buffered LiDAR scans whose scan-end is now covered by IMU.
        if self.frontend.is_imu_initialized() {
            while let Some(front) = self.pending_lidar.front() {
                if self.frame_end_stamp_s(front) <= self.last_imu_stamp_s + 1.0e-6 {
                    let ready = self.pending_lidar.pop_front().unwrap();
                    let _ = self.process_ready_lidar(&ready);
                } else {
                    break;
                }
            }
        }
        Status::ok_default()
    }

    fn feed_lidar(&mut self, frame: &LidarFrame) -> Status {
        if !frame.stamp_s.is_finite() {
            self.outputs.dropped_lidar_frames += 1;
            return Status::error("nonfinite_lidar_timestamp");
        }
        if self.last_lidar_stamp_s.is_finite() && frame.stamp_s < self.last_lidar_stamp_s {
            self.outputs.lidar_rollback_count += 1;
            return Status::error("lidar_timestamp_rollback");
        }
        if self.last_lidar_stamp_s.is_finite()
            && frame.stamp_s - self.last_lidar_stamp_s > 3.0
            && self.frontend.is_imu_initialized()
            && (self.mode == SlamMode::Localization || self.odometry_only)
        {
            eprintln!(
                "ltlio_backend: LiDAR gap {:.2}s exceeded 3.0s; resetting frontend",
                frame.stamp_s - self.last_lidar_stamp_s
            );
            self.reset_frontend_keeping_map();
        }
        self.last_lidar_stamp_s = frame.stamp_s;

        if !self.frontend.is_imu_initialized() {
            self.outputs.sync_wait_count += 1;
            self.outputs.state = SlamState::Initializing;
            self.outputs.reason = "waiting_for_imu_init".to_owned();
            return Status::ok("waiting_for_imu_init");
        }

        // Wait for IMU coverage through the scan end so point deskewing is never
        // truncated; buffer the scan until subsequent IMU samples arrive.
        let scan_end_s = self.frame_end_stamp_s(frame);
        if self.last_imu_stamp_s.is_finite() && scan_end_s > self.last_imu_stamp_s + 1.0e-6 {
            while self.pending_lidar.len() >= self.max_lidar_buffer {
                self.pending_lidar.pop_front();
                self.outputs.dropped_lidar_frames += 1;
            }
            self.pending_lidar.push_back(frame.clone());
            self.outputs.sync_wait_count += 1;
            return Status::ok("waiting_for_imu_coverage");
        }

        while let Some(front) = self.pending_lidar.front() {
            if self.frame_end_stamp_s(front) <= self.last_imu_stamp_s + 1.0e-6 {
                let ready = self.pending_lidar.pop_front().unwrap();
                let _ = self.process_ready_lidar(&ready);
            } else {
                break;
            }
        }
        self.process_ready_lidar(frame)
    }

    fn feed_gnss(&mut self, sample: &GnssSample) -> Status {
        self.outputs.gnss_fusion_health.last_fix_type = sample.fix_type.clone();
        self.outputs.gnss_fusion_health.last_gnss_age_s = 0.0;
        Status::ok_default()
    }

    fn feed_visual_odom(&mut self, sample: &OdomSample) -> Status {
        self.outputs.odom_prior_age_s = if self.outputs.stamp_s > 0.0 {
            (self.outputs.stamp_s - sample.stamp_s).abs()
        } else {
            0.0
        };
        Status::ok_default()
    }

    fn set_initial_pose(&mut self, pose: &Pose3d) -> Status {
        self.relocalize(Some(pose), RelocalizationSearch::Automatic)
    }

    fn relocalize(&mut self, guess: Option<&Pose3d>, search: RelocalizationSearch) -> Status {
        if !self.outputs.map_loaded {
            return Status::error("map_not_loaded");
        }
        let Some(odom_body) = self
            .outputs
            .state_estimation_at_scan
            .or(self.outputs.odometry_odom_body)
        else {
            return Status::error("odometry_unavailable");
        };
        if self.latest_registered_body.is_empty() {
            return Status::error("registered_cloud_unavailable");
        }
        let global_search = search == RelocalizationSearch::Global;
        let mut effective_guess = if global_search { None } else { guess.copied() };
        let mut alignment_update = false;
        if !global_search && effective_guess.is_none() {
            if let Some(current_tf) = self.outputs.map_odom_tf.as_ref() {
                effective_guess = Some(compose_poses(&current_tf.pose, &odom_body));
                alignment_update = true;
            }
        }
        let outcome = {
            let Ok(mut reloc) = self.relocalizer.lock() else {
                return Status::error("relocalizer_lock_poisoned");
            };
            reloc.clear_cancel();
            match effective_guess {
                Some(seed) if !global_search => reloc.relocalize(
                    &self.latest_registered_body,
                    &odom_body,
                    &seed,
                    alignment_update,
                ),
                _ => reloc.global_relocalize(&self.latest_registered_body, &odom_body),
            }
        };
        self.apply_relocalize_outcome(outcome, alignment_update)
    }

    fn start_relocalize_async(
        &mut self,
        guess: Option<&Pose3d>,
        search: RelocalizationSearch,
    ) -> Status {
        if self.relocalize_async_in_flight() {
            return Status::error("async_relocalization_in_progress");
        }
        if !self.outputs.map_loaded {
            return Status::error("map_not_loaded");
        }
        if self.outputs.elevator.active {
            return Status::error("waiting_for_elevator_exit");
        }
        let Some(odom_body) = self
            .outputs
            .state_estimation_at_scan
            .or(self.outputs.odometry_odom_body)
        else {
            return Status::error("odometry_unavailable");
        };
        if self.latest_registered_body.is_empty() {
            return Status::error("registered_cloud_unavailable");
        }

        let global_search = search == RelocalizationSearch::Global;
        let mut effective_guess = if global_search { None } else { guess.copied() };
        let mut alignment_update = false;
        if !global_search && effective_guess.is_none() {
            if let Some(current_tf) = self.outputs.map_odom_tf.as_ref() {
                effective_guess = Some(compose_poses(&current_tf.pose, &odom_body));
                alignment_update = true;
            }
        }

        if let Ok(reloc) = self.relocalizer.lock() {
            reloc.clear_cancel();
        }
        // Reset progress state before spawning so the worker's first phase write is never clobbered.
        if !alignment_update {
            self.reloc_attempt = self.reloc_attempt.saturating_add(1);
            self.reloc_progress.reset();
            if self.localizing_since.is_none() {
                self.localizing_since = Some(Instant::now());
            }
        }
        let scan_clone = self.latest_registered_body.clone();
        let reloc_arc = Arc::clone(&self.relocalizer);
        let done = Arc::new(AtomicBool::new(false));
        let outcome_slot = Arc::new(Mutex::new(None));
        let done_worker = Arc::clone(&done);
        let outcome_worker = Arc::clone(&outcome_slot);
        let started_at = Instant::now();

        let handle = thread::spawn(move || {
            let outcome = match reloc_arc.lock() {
                Ok(mut reloc) => match effective_guess {
                    Some(seed) if !global_search => {
                        reloc.relocalize(&scan_clone, &odom_body, &seed, alignment_update)
                    }
                    _ => reloc.global_relocalize(&scan_clone, &odom_body),
                },
                Err(_) => RelocalizeOutcome {
                    message: "relocalizer_lock_poisoned".to_owned(),
                    ..RelocalizeOutcome::default()
                },
            };
            if let Ok(mut guard) = outcome_worker.lock() {
                *guard = Some(outcome);
            }
            done_worker.store(true, Ordering::Release);
        });

        self.async_relocalize = Some(AsyncRelocalizeJob {
            done,
            outcome: outcome_slot,
            global_cancel: self.global_cancel.clone(),
            handle: Some(handle),
            alignment_update,
            started_at,
        });
        Status::ok("async_relocalization_started")
    }

    fn poll_relocalize_async(&mut self) -> Option<Status> {
        let ready = self
            .async_relocalize
            .as_ref()
            .is_some_and(|job| job.done.load(Ordering::Acquire));
        if !ready {
            return None;
        }
        let mut job = self.async_relocalize.take()?;
        if let Some(handle) = job.handle.take() {
            let _ = handle.join();
        }
        let outcome = job
            .outcome
            .lock()
            .ok()
            .and_then(|mut g| g.take())
            .unwrap_or_else(|| RelocalizeOutcome {
                message: "async_relocalization_empty_result".to_owned(),
                ..RelocalizeOutcome::default()
            });
        Some(self.apply_relocalize_outcome(outcome, job.alignment_update))
    }

    fn relocalize_async_in_flight(&self) -> bool {
        self.async_relocalize.is_some()
    }

    fn cancel_relocalize_async(&mut self) {
        self.map_icp.cancel();
        if let Some(flag) = self.global_cancel.as_ref() {
            flag.store(true, Ordering::Release);
        } else if let Ok(reloc) = self.relocalizer.try_lock() {
            reloc.cancel();
        }
        if let Some(mut job) = self.async_relocalize.take() {
            if let Some(flag) = job.global_cancel.as_ref() {
                flag.store(true, Ordering::Release);
            }
            if let Some(handle) = job.handle.take() {
                let _ = handle.join();
            }
        }
        self.map_icp.clear_cancel();
        if let Some(flag) = self.global_cancel.as_ref() {
            flag.store(false, Ordering::Release);
        }
        if let Ok(reloc) = self.relocalizer.lock() {
            reloc.clear_cancel();
        }
    }

    fn tick(&mut self) -> Status {
        // Clear one-shot jump flag at the start of the next tick so downstream
        // consumers observe each discrete relocalization jump exactly once.
        self.outputs.map_frame_jump = false;
        Status::ok_default()
    }

    fn save_map(&mut self, pcd_path: &str) -> Status {
        let (map_dir, snapshot, fallback_cloud, origin_z, chunk_size, min_pts) =
            match self.prepare_save_inputs(pcd_path) {
                Ok(v) => v,
                Err(err) => return Status::error(err),
            };
        let (status, saved_points) = Self::execute_staged_save(
            &map_dir,
            &snapshot,
            &fallback_cloud,
            origin_z,
            chunk_size,
            min_pts,
        );
        if status.ok {
            self.outputs.saved_map_points = saved_points.min(i32::MAX as usize) as i32;
            self.outputs.saved_map_observation_sequence = self.outputs.observation_sequence;
            self.outputs.saved_map_revision += 1;
        }
        status
    }

    fn start_save_map_async(&mut self, pcd_path: &str) -> Status {
        if self.save_map_async_in_flight() {
            return Status::error("map_snapshot_in_progress");
        }
        let (map_dir, snapshot, fallback_cloud, origin_z, chunk_size, min_pts) =
            match self.prepare_save_inputs(pcd_path) {
                Ok(v) => v,
                Err(err) => return Status::error(err),
            };
        let done = Arc::new(AtomicBool::new(false));
        let res_slot = Arc::new(Mutex::new(None));
        let done_w = Arc::clone(&done);
        let res_w = Arc::clone(&res_slot);
        let handle = thread::spawn(move || {
            let outcome = Self::execute_staged_save(
                &map_dir,
                &snapshot,
                &fallback_cloud,
                origin_z,
                chunk_size,
                min_pts,
            );
            if let Ok(mut guard) = res_w.lock() {
                *guard = Some(outcome);
            }
            done_w.store(true, Ordering::Release);
        });
        self.async_save = Some(AsyncSaveJob {
            done,
            result: res_slot,
            handle: Some(handle),
        });
        Status::ok("async_save_map_started")
    }

    fn save_map_async_in_flight(&self) -> bool {
        self.async_save.is_some()
    }

    fn poll_save_map_async(&mut self) -> Option<Status> {
        let ready = self
            .async_save
            .as_ref()
            .is_some_and(|job| job.done.load(Ordering::Acquire));
        if !ready {
            return None;
        }
        let mut job = self.async_save.take()?;
        if let Some(handle) = job.handle.take() {
            let _ = handle.join();
        }
        let (status, saved_points) = job
            .result
            .lock()
            .ok()
            .and_then(|mut g| g.take())
            .unwrap_or_else(|| (Status::error("async_save_map_empty_result"), 0));
        if status.ok {
            self.outputs.saved_map_points = saved_points.min(i32::MAX as usize) as i32;
            self.outputs.saved_map_observation_sequence = self.outputs.observation_sequence;
            self.outputs.saved_map_revision += 1;
        }
        Some(status)
    }

    fn load_map(&mut self, pcd_path: &str) -> Status {
        if pcd_path.is_empty() {
            return Status::error("empty_map_path");
        }
        self.wait_load_map_async();
        self.cancel_relocalize_async();
        let target = Path::new(pcd_path);
        let load_res = {
            let Ok(mut reloc) = self.relocalizer.lock() else {
                return Status::error("relocalizer_lock_poisoned");
            };
            if self.outputs.map_loaded && reloc.matches_loaded_map(target) {
                reloc.refresh_saved_pose_candidates();
                return Status::ok("map_already_loaded");
            }
            reloc.load_map(target)
        };
        match load_res {
            Ok(_) => {
                self.update_saved_map_outputs();
                Status::ok("map_loaded")
            }
            Err(err) => Status::error(err),
        }
    }

    fn start_load_map_async(&mut self, pcd_path: &str) -> Status {
        if pcd_path.is_empty() {
            return Status::error("empty_map_path");
        }
        if self.load_map_async_in_flight() {
            return Status::error("map_load_in_progress");
        }
        self.cancel_relocalize_async();
        let target = Path::new(pcd_path);
        let (reloc_cfg, global_enabled) = {
            let Ok(mut reloc) = self.relocalizer.lock() else {
                return Status::error("relocalizer_lock_poisoned");
            };
            if self.outputs.map_loaded && reloc.matches_loaded_map(target) {
                reloc.refresh_saved_pose_candidates();
                return Status::ok("map_already_loaded");
            }
            (reloc.config(), reloc.global_localizer_available())
        };
        let path_owned = PathBuf::from(pcd_path);
        let done = Arc::new(AtomicBool::new(false));
        let result = Arc::new(Mutex::new(None));
        let done_w = Arc::clone(&done);
        let result_w = Arc::clone(&result);
        let handle = thread::spawn(move || {
            let mut fresh = if global_enabled {
                NativeRelocalizer::new(reloc_cfg)
            } else {
                NativeRelocalizer::with_global_localizer(
                    reloc_cfg,
                    Box::new(UnavailableGlobalLocalizer),
                )
            };
            let outcome = fresh.load_map(&path_owned).map(|_| fresh);
            if let Ok(mut guard) = result_w.lock() {
                *guard = Some(outcome);
            }
            done_w.store(true, Ordering::Release);
        });
        self.async_load_map = Some(AsyncLoadMapJob {
            done,
            result,
            handle: Some(handle),
            started_at: Instant::now(),
        });
        Status::ok("async_load_map_started")
    }

    fn load_map_async_in_flight(&self) -> bool {
        self.async_load_map.is_some()
    }

    fn poll_load_map_async(&mut self) -> Option<Status> {
        let ready = self
            .async_load_map
            .as_ref()
            .is_some_and(|job| job.done.load(Ordering::Acquire));
        if !ready {
            return None;
        }
        let mut job = self.async_load_map.take()?;
        if let Some(handle) = job.handle.take() {
            let _ = handle.join();
        }
        let outcome = job
            .result
            .lock()
            .ok()
            .and_then(|mut g| g.take())
            .unwrap_or_else(|| Err("async_load_map_empty_result".to_owned()));
        match outcome {
            Ok(fresh) => {
                let Ok(mut guard) = self.relocalizer.lock() else {
                    return Some(Status::error("relocalizer_lock_poisoned"));
                };
                *guard = fresh;
                self.map_icp = Arc::clone(guard.map_icp());
                self.global_cancel = guard.global_cancel_flag();
                self.reloc_progress = guard.progress_handle();
                drop(guard);
                self.update_saved_map_outputs();
                Some(Status::ok("map_loaded"))
            }
            Err(err) => Some(Status::error(err)),
        }
    }

    fn outputs(&self) -> SlamOutputs {
        let mut out = self.outputs.clone();
        out.mode = if self.odometry_only {
            "odometry".to_owned()
        } else {
            self.mode.as_str().to_owned()
        };
        out.relocalization_progress = if let Some(job) = self.async_load_map.as_ref() {
            RelocalizationProgressSnapshot {
                active: true,
                phase: "loading_map".to_owned(),
                progress: 0.05,
                attempt: 1,
                elapsed_s: job.started_at.elapsed().as_secs_f64(),
            }
        } else if let Some(job) = self.async_relocalize.as_ref().filter(|j| !j.alignment_update) {
            let (phase, progress) = self.reloc_progress.snapshot();
            RelocalizationProgressSnapshot {
                active: true,
                phase: phase.to_owned(),
                progress: progress.max(0.08),
                attempt: self.reloc_attempt.max(1),
                elapsed_s: job.started_at.elapsed().as_secs_f64(),
            }
        } else if self.mode == SlamMode::Localization && self.outputs.state == SlamState::Localizing {
            let elapsed_s = self
                .localizing_since
                .map_or(0.0, |t| t.elapsed().as_secs_f64());
            let (phase, progress, attempt) = if self.outputs.map_odom_tf.is_some() {
                ("aligning", 0.98, self.reloc_attempt.max(1))
            } else if self.reloc_attempt > 0 {
                ("retrying", 0.10, self.reloc_attempt.saturating_add(1))
            } else {
                ("waiting_scan", 0.08, 1)
            };
            RelocalizationProgressSnapshot {
                active: true,
                phase: phase.to_owned(),
                progress,
                attempt,
                elapsed_s,
            }
        } else {
            RelocalizationProgressSnapshot::default()
        };
        out
    }

    fn map_geometry_snapshot(&mut self) -> Option<MapGeometrySnapshot> {
        let rev = self.outputs.global_map_revision;
        if rev == 0 || rev == self.last_map_geometry_revision {
            return None;
        }
        let map_body = self
            .outputs
            .map_odom_tf
            .as_ref()
            .zip(self.outputs.odometry_odom_body.as_ref())
            .map(|(tf, odom)| compose_poses(&tf.pose, odom))
            .unwrap_or_default();
        let stamp_ns = if self.outputs.stamp_s.is_finite() && self.outputs.stamp_s > 0.0 {
            (self.outputs.stamp_s * 1.0e9).clamp(0.0, i64::MAX as f64) as i64
        } else {
            0
        };
        Some(MapGeometrySnapshot {
            reset_epoch: self.outputs.source_epoch,
            graph_revision: rev,
            captured_sequence: self.outputs.observation_sequence,
            frame_id: self.slam_config.map_frame.clone(),
            frozen_dir: String::new(),
            keyframe_count: self.outputs.global_map_keyframes as u64,
            captured_stamp_ns: stamp_ns,
            map_body,
            sensor_origin_z_m: self.t_bl[2],
        })
    }

    fn acknowledge_map_geometry(
        &mut self,
        reset_epoch: u64,
        graph_revision: u64,
        applied: bool,
        _message: &str,
    ) {
        if applied && reset_epoch == self.outputs.source_epoch {
            self.last_map_geometry_revision = graph_revision;
        }
    }

    fn reset(&mut self) -> Status {
        self.wait_load_map_async();
        self.cancel_relocalize_async();
        self.reloc_attempt = 0;
        self.reloc_progress.reset();
        self.localizing_since = None;
        self.frontend.reset();
        self.online_loop.reset();
        self.last_imu_stamp_s = f64::NEG_INFINITY;
        self.last_lidar_stamp_s = f64::NEG_INFINITY;
        self.imu_samples_since_lidar = 0;
        self.latest_registered_body.clear();
        self.pending_relocalized_link = false;
        self.last_map_geometry_revision = 0;
        self.frontend_anchor = Pose3d::default();
        self.frontend_anchored = false;
        self.pending_lidar.clear();

        let map_loaded = self.outputs.map_loaded;
        let saved_map_points = self.outputs.saved_map_points;
        let saved_map_cloud_map = self.outputs.saved_map_cloud_map.clone();
        let saved_map_revision = self.outputs.saved_map_revision;
        let global_supported = self.outputs.global_relocalization_supported;

        self.outputs = SlamOutputs::default();
        self.outputs.source_epoch = new_source_epoch();
        self.outputs.state = if self.configured {
            SlamState::Initializing
        } else {
            SlamState::Unconfigured
        };
        self.outputs.alive = self.configured;
        self.outputs.reason = "reset".to_owned();
        self.outputs.map_loaded = map_loaded;
        self.outputs.saved_map_points = saved_map_points;
        self.outputs.saved_map_cloud_map = saved_map_cloud_map;
        self.outputs.saved_map_revision = saved_map_revision;
        self.outputs.relocalization_supported = true;
        self.outputs.saved_map_relocalization_supported = true;
        self.outputs.global_relocalization_supported = global_supported;
        self.outputs.relocalization_state = if map_loaded {
            "ready".to_owned()
        } else {
            "unloaded".to_owned()
        };
        self.outputs.relocalization_min_inliers = self.reloc_gate_cfg.min_inliers;
        self.outputs.relocalization_min_evaluated_points =
            self.reloc_gate_cfg.min_evaluated_points;
        self.outputs.elevator = self.frontend.elevator_status().clone();
        Status::ok("reset")
    }
}
