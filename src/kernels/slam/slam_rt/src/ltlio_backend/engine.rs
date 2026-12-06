use std::collections::VecDeque;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{SystemTime, UNIX_EPOCH};

use lingtu_map_opt_core::se3::LtMapOptPoint;
use lingtu_slam_core::esekf::LtSlamEskfState;
use lingtu_slam_core::math::{add3, mat3_mul, mat3_vec, norm3, quat_wxyz_to_rot, row_major_to_mat3};

use crate::frames::{compose_poses, inverse_pose};
use crate::ltlio_frontend::{localizability_category_name, LtlioFrontend, LtlioFrontendConfig};
use crate::ltlio_geometry_json::ltlio_geometry_json;
use crate::map_chunks::{ChunkPoint, SpatialChunkStore};
use crate::map_icp::MapIcpConfig;
use crate::native_relocalizer::{
    Bbs3dGlobalLocalizer, GlobalLocalizer, NativeRelocalizer, NativeRelocalizerConfig,
    RelocalizeOutcome,
};
use crate::online_loop::{OnlineLoopBackend, OnlineMappingConfig};
use crate::relocalization_gate::{
    evaluate_relocalization_gate, RelocalizationGateConfig, RelocalizationGateInput,
};
use crate::types::{
    new_source_epoch, Cloud, ImuSample, LidarFrame, LoadedMapMetadata, PointXyzit, Pose3d,
    SlamBackend, SlamConfig, SlamMode, SlamOutputs, SlamState, Status, Transform3d,
};

use super::{
    commit_staged_directory, identity_mat3, pose_from_rt, rejected_scan_state, rot_from_pose,
    state_to_pose, LtlioBackend, DEFAULT_MAP_BOUNDS_MARGIN_M, DEFAULT_MAX_LIDAR_BUFFER,
};

impl LtlioBackend {
    pub fn new() -> Self {
        Self::with_global_localizer(Box::new(Bbs3dGlobalLocalizer::default()))
    }

    pub fn with_global_localizer(global_localizer: Box<dyn GlobalLocalizer>) -> Self {
        let reloc_cfg = NativeRelocalizerConfig::default();
        let relocalizer = NativeRelocalizer::with_global_localizer(reloc_cfg, global_localizer);
        let map_icp = Arc::clone(relocalizer.map_icp());
        let global_cancel = relocalizer.global_cancel_flag();
        let reloc_progress = relocalizer.progress_handle();
        let online_loop = OnlineLoopBackend::new(OnlineMappingConfig::default())
            .expect("default online loop backend");
        let mut outputs = SlamOutputs::default();
        outputs.source_epoch = new_source_epoch();
        outputs.relocalization_supported = true;
        outputs.saved_map_relocalization_supported = true;
        outputs.global_relocalization_supported = relocalizer.global_localizer_available();
        outputs.relocalization_state = "unloaded".to_owned();
        let mut backend = Self {
            slam_config: SlamConfig::default(),
            frontend: LtlioFrontend::new(LtlioFrontendConfig::default()),
            online_loop,
            relocalizer: Arc::new(Mutex::new(relocalizer)),
            map_icp,
            global_cancel,
            reloc_progress,
            reloc_attempt: 0,
            localizing_since: None,
            reloc_gate_cfg: RelocalizationGateConfig::default(),
            track_gate_cfg: RelocalizationGateConfig {
                max_alignment_translation_m: 0.60,
                max_alignment_yaw_rad: 8.0_f64.to_radians(),
                max_alignment_tilt_rad: 5.0_f64.to_radians(),
                ..RelocalizationGateConfig::default()
            },
            chunk_size_m: SpatialChunkStore::DEFAULT_CHUNK_SIZE_M,
            min_points_for_chunking: SpatialChunkStore::DEFAULT_MIN_POINTS_FOR_CHUNKING,
            configured: false,
            mode: SlamMode::Mapping,
            odometry_only: false,
            mapping_paused: false,
            pending_relocalized_link: false,
            last_imu_stamp_s: f64::NEG_INFINITY,
            last_lidar_stamp_s: f64::NEG_INFINITY,
            imu_samples_since_lidar: 0,
            latest_registered_body: Vec::new(),
            last_map_geometry_revision: 0,
            r_bi: identity_mat3(),
            t_bi: [0.0; 3],
            imu_from_body: Pose3d::default(),
            r_bl: identity_mat3(),
            t_bl: [0.0; 3],
            frontend_anchor: Pose3d::default(),
            frontend_anchored: false,
            map_bounds_margin_m: DEFAULT_MAP_BOUNDS_MARGIN_M,
            max_lidar_buffer: DEFAULT_MAX_LIDAR_BUFFER,
            pending_lidar: VecDeque::new(),
            outputs,
            async_relocalize: None,
            async_save: None,
            async_load_map: None,
        };
        backend.recompute_extrinsics();
        backend
    }

    pub(super) fn recompute_extrinsics(&mut self) {
        let body_from_imu = pose_from_rt(&self.r_bi, self.t_bi);
        self.imu_from_body = inverse_pose(&body_from_imu);
        let fe_cfg = self.frontend.config();
        let r_il = row_major_to_mat3(&fe_cfg.imu_from_lidar_rotation);
        self.r_bl = mat3_mul(&self.r_bi, &r_il);
        self.t_bl = add3(self.t_bi, mat3_vec(&self.r_bi, fe_cfg.imu_from_lidar_translation));
    }

    pub(super) fn anchor_frontend_output(&mut self) {
        if self.frontend_anchored {
            return;
        }
        let Some(initial) = self.frontend.initial_state() else {
            return;
        };
        let body0 = compose_poses(&state_to_pose(&initial), &self.imu_from_body);
        let r_body0 = rot_from_pose(&body0);
        let yaw0 = r_body0[1][0].atan2(r_body0[0][0]);
        let half = -0.5 * yaw0;
        let qz = half.sin();
        let qw = half.cos();
        let r_anchor = quat_wxyz_to_rot([qw, 0.0, 0.0, qz]).unwrap_or_else(identity_mat3);
        let rotated_t0 = mat3_vec(&r_anchor, [body0.x, body0.y, body0.z]);
        self.frontend_anchor = Pose3d {
            x: -rotated_t0[0],
            y: -rotated_t0[1],
            z: -rotated_t0[2],
            qx: 0.0,
            qy: 0.0,
            qz,
            qw,
        };
        self.frontend_anchored = true;
    }

    pub(super) fn body_pose_from_imu_state(&self, state: &LtSlamEskfState) -> Pose3d {
        let raw_body = compose_poses(&state_to_pose(state), &self.imu_from_body);
        compose_poses(&self.frontend_anchor, &raw_body)
    }

    pub(super) fn transform_lidar_to_body(
        &self,
        pts: &[lingtu_slam_core::deskew::LtSlamPoint],
    ) -> (Vec<PointXyzit>, Vec<ChunkPoint>) {
        let mut cloud_pts = Vec::with_capacity(pts.len());
        let mut chunk_pts = Vec::with_capacity(pts.len());
        let r = &self.r_bl;
        let t = self.t_bl;
        for p in pts {
            let x = (r[0][0] * p.x as f64 + r[0][1] * p.y as f64 + r[0][2] * p.z as f64 + t[0]) as f32;
            let y = (r[1][0] * p.x as f64 + r[1][1] * p.y as f64 + r[1][2] * p.z as f64 + t[1]) as f32;
            let z = (r[2][0] * p.x as f64 + r[2][1] * p.y as f64 + r[2][2] * p.z as f64 + t[2]) as f32;
            cloud_pts.push(PointXyzit {
                x,
                y,
                z,
                intensity: p.intensity,
                offset_time_ns: 0,
                line: 0,
                tag: 0,
            });
            chunk_pts.push(ChunkPoint {
                x,
                y,
                z,
                intensity: p.intensity,
            });
        }
        (cloud_pts, chunk_pts)
    }

    pub(super) fn transform_body_to_map(
        pts: &[ChunkPoint],
        map_body: &Pose3d,
        stamp_s: f64,
        map_frame: &str,
    ) -> Cloud {
        let r = rot_from_pose(map_body);
        let mut out = Vec::with_capacity(pts.len());
        for p in pts {
            let x = (r[0][0] * p.x as f64 + r[0][1] * p.y as f64 + r[0][2] * p.z as f64 + map_body.x) as f32;
            let y = (r[1][0] * p.x as f64 + r[1][1] * p.y as f64 + r[1][2] * p.z as f64 + map_body.y) as f32;
            let z = (r[2][0] * p.x as f64 + r[2][1] * p.y as f64 + r[2][2] * p.z as f64 + map_body.z) as f32;
            out.push(PointXyzit {
                x,
                y,
                z,
                intensity: p.intensity,
                offset_time_ns: 0,
                line: 0,
                tag: 0,
            });
        }
        Cloud {
            stamp_s,
            frame_id: map_frame.to_owned(),
            points: out,
        }
    }

    pub(super) fn frame_end_stamp_s(&self, frame: &LidarFrame) -> f64 {
        let max_off_ns = frame
            .points
            .iter()
            .filter(|p| p.offset_time_ns >= 0)
            .map(|p| p.offset_time_ns)
            .max()
            .unwrap_or(0);
        frame.stamp_s
            + self.frontend.config().time_diff_lidar_to_imu
            + (max_off_ns as f64) * 1.0e-9
    }

    pub fn set_navigation_body_from_imu(&mut self, r_bi: [[f64; 3]; 3], t_bi: [f64; 3]) {
        self.r_bi = r_bi;
        self.t_bi = t_bi;
        self.recompute_extrinsics();
    }

    pub fn set_global_localizer(&mut self, global_localizer: Box<dyn GlobalLocalizer>) {
        if let Ok(mut guard) = self.relocalizer.lock() {
            guard.set_global_localizer(global_localizer);
            self.global_cancel = guard.global_cancel_flag();
            self.outputs.global_relocalization_supported = guard.global_localizer_available();
        }
    }

    pub fn configure_frontend(&mut self, cfg: LtlioFrontendConfig) {
        self.frontend.configure(cfg);
        self.recompute_extrinsics();
    }

    pub fn set_map_icp_config(&mut self, cfg: MapIcpConfig) {
        if let Ok(mut guard) = self.relocalizer.lock() {
            let mut rcfg = NativeRelocalizerConfig::default();
            rcfg.map_icp = cfg;
            rcfg.chunk_size_m = self.chunk_size_m;
            rcfg.min_points_for_chunking = self.min_points_for_chunking;
            guard.set_config(rcfg);
        }
    }

    pub fn set_relocalization_gate_config(&mut self, gate: RelocalizationGateConfig) {
        self.reloc_gate_cfg = gate;
    }

    pub fn set_track_gate_config(&mut self, gate: RelocalizationGateConfig) {
        self.track_gate_cfg = gate;
    }

    pub fn set_chunking_params(&mut self, chunk_size_m: f32, min_points_for_chunking: usize) {
        self.chunk_size_m = chunk_size_m;
        self.min_points_for_chunking = min_points_for_chunking;
        if let Ok(mut guard) = self.relocalizer.lock() {
            let mut rcfg = NativeRelocalizerConfig::default();
            rcfg.map_icp = self.map_icp.config();
            rcfg.chunk_size_m = chunk_size_m;
            rcfg.min_points_for_chunking = min_points_for_chunking;
            guard.set_config(rcfg);
        }
    }

    pub fn frontend(&self) -> &LtlioFrontend {
        &self.frontend
    }

    pub fn frontend_mut(&mut self) -> &mut LtlioFrontend {
        &mut self.frontend
    }

    pub fn online_loop(&self) -> &OnlineLoopBackend {
        &self.online_loop
    }

    pub fn state(&self) -> SlamState {
        self.outputs.state
    }

    pub fn geometry_diagnostics_json(&self) -> String {
        ltlio_geometry_json(&self.outputs)
    }

    pub fn loaded_map_metadata(&self) -> LoadedMapMetadata {
        self.relocalizer
            .lock()
            .map(|r| r.metadata())
            .unwrap_or_default()
    }

    pub fn process_imu(&mut self, sample: &ImuSample) -> Status {
        self.feed_imu(sample)
    }

    pub fn process_lidar(&mut self, frame: &LidarFrame) -> Status {
        self.feed_lidar(frame)
    }

    pub fn resume_mapping(&mut self) -> Status {
        self.pause_mapping(false)
    }

    pub fn start_odometry(&mut self) -> Status {
        <Self as SlamBackend>::start_odometry(self)
    }

    pub fn start_mapping(&mut self) -> Status {
        let st = self.reset();
        if !st.ok {
            return st;
        }
        self.odometry_only = false;
        self.mapping_paused = false;
        self.set_mode(SlamMode::Mapping, "")
    }

    pub fn start_localization(&mut self, map_path: &str) -> Status {
        if map_path.is_empty() {
            return Status::error("missing_map_path");
        }
        self.odometry_only = false;
        self.set_mode(SlamMode::Localization, map_path)
    }

    /// Periodic map-tracking refinement against the loaded map using the current
    /// `map_odom_tf * odom_body` prediction and tight drift-correction gates.
    pub fn track_against_map(&mut self) -> Status {
        if !self.outputs.map_loaded {
            return Status::error("map_not_loaded");
        }
        if self.outputs.elevator.active {
            return Status::ok("elevator_active_skip");
        }
        let Some(current_map_odom) = self.outputs.map_odom_tf.as_ref().map(|t| t.pose) else {
            return Status::error("initial_alignment_required");
        };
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
        let guess_map_body = compose_poses(&current_map_odom, &odom_body);
        self.map_icp.clear_cancel();
        let outcome = {
            let Ok(mut reloc) = self.relocalizer.lock() else {
                return Status::error("relocalizer_lock_poisoned");
            };
            reloc.relocalize(
                &self.latest_registered_body,
                &odom_body,
                &guess_map_body,
                true,
            )
        };
        self.apply_relocalize_outcome(outcome, true)
    }

    pub(super) fn apply_relocalize_outcome(
        &mut self,
        outcome: RelocalizeOutcome,
        alignment_update: bool,
    ) -> Status {
        let icp = &outcome.icp;
        self.outputs.relocalization_engine = outcome.engine.clone();
        self.outputs.relocalization_quality = icp.fitness;
        self.outputs.relocalization_refine_backend = icp.backend.clone();
        self.outputs.relocalization_refine_iterations = icp.iterations;
        self.outputs.relocalization_refine_inliers = icp.inliers;
        self.outputs.relocalization_min_inliers = self.reloc_gate_cfg.min_inliers;
        self.outputs.relocalization_min_evaluated_points = self.reloc_gate_cfg.min_evaluated_points;
        self.outputs.relocalization_refine_input_points = icp.input_points;
        self.outputs.relocalization_refine_evaluated_points = icp.evaluated_points;
        self.outputs.relocalization_refine_support_ratio = icp.support_ratio;
        self.outputs.relocalization_refine_overlap_inlier_ratio = icp.overlap_inlier_ratio;
        self.outputs.relocalization_refine_converged = icp.converged;
        self.outputs.relocalization_refine_pos_cov_trace = icp.pos_cov_trace;

        if outcome.cancelled {
            self.outputs.relocalization_state = "cancelled".to_owned();
            self.outputs.last_relocalization_message = outcome.message.clone();
            return Status::error(outcome.message);
        }
        if !outcome.ok {
            if !alignment_update {
                self.outputs.relocalization_state = if outcome.ambiguous {
                    "ambiguous".to_owned()
                } else {
                    "failed".to_owned()
                };
            }
            self.outputs.last_relocalization_message = outcome.message.clone();
            return Status::error(outcome.message);
        }

        // Map bounds check (only when loaded map metadata provides valid bounds).
        let meta = self.loaded_map_metadata();
        if meta.bounds_valid {
            let b = outcome.map_body;
            let margin = self.map_bounds_margin_m;
            let in_bounds = b.x >= meta.min_x - margin
                && b.x <= meta.max_x + margin
                && b.y >= meta.min_y - margin
                && b.y <= meta.max_y + margin
                && b.z >= meta.min_z - margin
                && b.z <= meta.max_z + margin;
            if !in_bounds {
                let reason = "relocalization_outside_map_bounds";
                self.outputs.last_relocalization_message = reason.to_owned();
                if !alignment_update {
                    self.outputs.relocalization_state = "failed".to_owned();
                }
                return Status::error(reason);
            }
        }

        let current_map_odom = self
            .outputs
            .map_odom_tf
            .as_ref()
            .map(|t| t.pose)
            .unwrap_or_default();
        let gate_cfg = if alignment_update {
            &self.track_gate_cfg
        } else {
            &self.reloc_gate_cfg
        };
        let gate_in = RelocalizationGateInput {
            converged: icp.converged,
            fitness: icp.fitness,
            inliers: icp.inliers,
            evaluated_points: icp.evaluated_points,
            pos_cov_trace: icp.pos_cov_trace,
            alignment_update,
            current_map_odom,
            candidate_map_odom: outcome.map_odom,
        };
        let decision = evaluate_relocalization_gate(gate_cfg, &gate_in);
        if !decision.accepted {
            self.outputs.last_relocalization_message = decision.reason.clone();
            if !alignment_update {
                self.outputs.relocalization_state = "failed".to_owned();
            }
            return Status::error(decision.reason);
        }

        self.outputs.map_odom_tf = Some(Transform3d {
            frame_id: self.slam_config.map_frame.clone(),
            child_frame_id: self.slam_config.odom_frame.clone(),
            pose: outcome.map_odom,
        });
        self.outputs.relocalization_map_body = Some(outcome.map_body);
        self.outputs.relocalization_state = "localized".to_owned();
        self.outputs.last_relocalization_message = outcome.message.clone();
        self.outputs.localization_quality = (1.0 - icp.fitness.max(0.0)).clamp(0.0, 1.0);
        if !self.latest_registered_body.is_empty() {
            let stamp = if self.outputs.scan_end_s > 0.0 {
                self.outputs.scan_end_s
            } else {
                self.outputs.stamp_s
            };
            self.outputs.map_cloud_map = Some(Arc::new(Self::transform_body_to_map(
                &self.latest_registered_body,
                &outcome.map_body,
                stamp,
                &self.slam_config.map_frame,
            )));
        }
        if !alignment_update {
            self.outputs.source_epoch = new_source_epoch();
            self.outputs.map_frame_jump = true;
            self.outputs.map_frame_jump_sequence += 1;
            self.pending_relocalized_link = true;
        }
        if self.mode == SlamMode::Localization {
            self.outputs.state = SlamState::Tracking;
            self.outputs.confidence = self.outputs.localization_quality;
            self.outputs.reason = "tracking".to_owned();
        }
        if !alignment_update {
            self.reloc_attempt = 0;
            self.localizing_since = None;
            self.reloc_progress.reset();
        }
        Status::ok(outcome.message)
    }

    pub(super) fn sync_online_loop_outputs(&mut self, stamp_s: f64) {
        let sum = self.online_loop.summary();
        self.outputs.global_map_revision = sum.revision;
        self.outputs.global_map_keyframes = sum.keyframes;
        self.outputs.global_map_registered_keyframes = sum.registered_keyframes;
        self.outputs.global_map_rejected_keyframes = sum.rejected_keyframes;
        self.outputs.global_map_dropped_frames = sum.dropped_frames;
        self.outputs.global_map_loops = sum.loops;
        self.outputs.global_map_optimizations = sum.optimizations;
        self.outputs.global_map_optimization_failures = sum.optimization_failures;
        self.outputs.global_map_busy = sum.busy;
        self.outputs.global_map_state = if self.odometry_only {
            "odometry_only".to_owned()
        } else if self.mapping_paused {
            "paused".to_owned()
        } else {
            sum.state
        };
        if sum.keyframes > 0 {
            let preview = self
                .online_loop
                .preview_cloud(stamp_s, &self.slam_config.map_frame);
            self.outputs.global_map_cloud = Some(Arc::new(preview));
            if let Some(map_odom) = sum.latest_map_odom {
                if self.mode == SlamMode::Mapping && !self.pending_relocalized_link {
                    self.outputs.map_odom_tf = Some(Transform3d {
                        frame_id: self.slam_config.map_frame.clone(),
                        child_frame_id: self.slam_config.odom_frame.clone(),
                        pose: map_odom,
                    });
                }
            }
        }
    }

    pub(super) fn update_saved_map_outputs(&mut self) {
        let Ok(reloc) = self.relocalizer.lock() else {
            return;
        };
        let meta = reloc.metadata();
        self.outputs.map_loaded = reloc.has_map();
        self.outputs.saved_map_points = meta.point_count.min(i32::MAX as usize) as i32;
        self.outputs.saved_map_revision += 1;
        self.outputs.saved_map_observation_sequence = self.outputs.observation_sequence;
        self.outputs.global_relocalization_supported = reloc.global_localizer_available();
        self.outputs.relocalization_state = if reloc.has_map() {
            "ready".to_owned()
        } else {
            "unloaded".to_owned()
        };
        let cloud_pts: Vec<PointXyzit> = reloc
            .saved_map_cloud()
            .iter()
            .map(|p| PointXyzit {
                x: p.x,
                y: p.y,
                z: p.z,
                intensity: p.intensity,
                offset_time_ns: 0,
                line: 0,
                tag: 0,
            })
            .collect();
        self.outputs.saved_map_cloud_map = if cloud_pts.is_empty() {
            None
        } else {
            Some(Arc::new(Cloud {
                stamp_s: self.outputs.stamp_s,
                frame_id: self.slam_config.map_frame.clone(),
                points: cloud_pts,
            }))
        };
    }

    pub(super) fn prepare_save_inputs(
        &self,
        pcd_path: &str,
    ) -> Result<
        (
            PathBuf,
            crate::online_loop::SaveArchiveSnapshot,
            Vec<LtMapOptPoint>,
            [f64; 3],
            f32,
            usize,
        ),
        String,
    > {
        if pcd_path.is_empty() {
            return Err("empty_map_path".to_owned());
        }
        let target = PathBuf::from(pcd_path);
        let map_dir = if target.extension().and_then(|s| s.to_str()) == Some("pcd") {
            target
                .parent()
                .filter(|p| !p.as_os_str().is_empty())
                .unwrap_or_else(|| Path::new("."))
                .to_path_buf()
        } else {
            target
        };

        let snapshot = self.online_loop.snapshot_for_save();
        // Transform ikd_map points (stored in raw un-anchored IMU odom frame) into map frame.
        let map_from_imu_world = self
            .outputs
            .map_odom_tf
            .as_ref()
            .map(|tf| compose_poses(&tf.pose, &self.frontend_anchor))
            .unwrap_or(self.frontend_anchor);
        let r_mi = rot_from_pose(&map_from_imu_world);
        let fallback_cloud: Vec<LtMapOptPoint> = self
            .frontend
            .snapshot_ikd_map()
            .into_iter()
            .map(|p| {
                let x = (r_mi[0][0] * p.x as f64
                    + r_mi[0][1] * p.y as f64
                    + r_mi[0][2] * p.z as f64
                    + map_from_imu_world.x) as f32;
                let y = (r_mi[1][0] * p.x as f64
                    + r_mi[1][1] * p.y as f64
                    + r_mi[1][2] * p.z as f64
                    + map_from_imu_world.y) as f32;
                let z = (r_mi[2][0] * p.x as f64
                    + r_mi[2][1] * p.y as f64
                    + r_mi[2][2] * p.z as f64
                    + map_from_imu_world.z) as f32;
                LtMapOptPoint {
                    x,
                    y,
                    z,
                    intensity: p.intensity,
                }
            })
            .collect();
        Ok((
            map_dir,
            snapshot,
            fallback_cloud,
            self.t_bl,
            self.chunk_size_m,
            self.min_points_for_chunking,
        ))
    }

    pub(super) fn execute_staged_save(
        map_dir: &Path,
        snapshot: &crate::online_loop::SaveArchiveSnapshot,
        fallback_cloud: &[LtMapOptPoint],
        lidar_origin_in_patch: [f64; 3],
        chunk_size_m: f32,
        min_points_for_chunking: usize,
    ) -> (Status, usize) {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let parent = map_dir
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."));
        let stage_dir = parent.join(format!(".save_stage_{}_{}", std::process::id(), nanos));

        let saved_points = match snapshot.write_to_dir(&stage_dir, fallback_cloud, lidar_origin_in_patch) {
            Ok(n) => n,
            Err(err) => {
                let _ = fs::remove_dir_all(&stage_dir);
                return (Status::error(err), 0);
            }
        };

        // Pre-warm `.chunks/` on the staged `map.pcd` before atomic commit.
        let staged_pcd = stage_dir.join("map.pcd");
        let mut chunk_store = SpatialChunkStore::default();
        let _ = chunk_store.open_or_build(&staged_pcd, chunk_size_m, min_points_for_chunking);

        if let Err(err) = commit_staged_directory(&stage_dir, map_dir) {
            let _ = fs::remove_dir_all(&stage_dir);
            return (Status::error(err), 0);
        }
        (Status::ok(format!("saved_{saved_points}_points")), saved_points)
    }

    pub(super) fn wait_load_map_async(&mut self) {
        if let Some(mut job) = self.async_load_map.take() {
            if let Some(h) = job.handle.take() {
                let _ = h.join();
            }
        }
    }

    pub(super) fn reset_frontend_keeping_map(&mut self) {
        self.cancel_relocalize_async();
        self.frontend.reset();
        self.last_imu_stamp_s = f64::NEG_INFINITY;
        self.last_lidar_stamp_s = f64::NEG_INFINITY;
        self.imu_samples_since_lidar = 0;
        self.latest_registered_body.clear();
        self.pending_relocalized_link = false;
        self.frontend_anchor = Pose3d::default();
        self.frontend_anchored = false;
        self.pending_lidar.clear();
        self.outputs.map_odom_tf = if self.odometry_only {
            Some(Transform3d {
                frame_id: self.slam_config.map_frame.clone(),
                child_frame_id: self.slam_config.odom_frame.clone(),
                pose: Pose3d::default(),
            })
        } else {
            None
        };
        self.outputs.odometry_odom_body = None;
        self.outputs.odometry_twist_body = None;
        self.outputs.state_estimation_at_scan = None;
        self.outputs.registered_cloud_body = None;
        self.outputs.map_cloud_map = None;
        self.outputs.relocalization_map_body = None;
        self.outputs.relocalization_state = if self.outputs.map_loaded {
            "ready".to_owned()
        } else {
            "unloaded".to_owned()
        };
        self.outputs.localization_quality = 0.0;
        self.outputs.relocalization_quality = 0.0;
        self.outputs.last_relocalization_message.clear();
        self.outputs.source_epoch = new_source_epoch();
        self.outputs.state = SlamState::Initializing;
        self.outputs.confidence = 0.0;
        self.outputs.reason = "frontend_runaway_reset".to_owned();
    }

    pub(super) fn process_ready_lidar(&mut self, frame: &LidarFrame) -> Status {
        let scan_out = match self.frontend.process_scan(frame) {
            Ok(out) => out,
            Err(err) => {
                self.outputs.dropped_lidar_frames += 1;
                return Status::error(err);
            }
        };

        self.anchor_frontend_output();
        let scan_body_pose = self.body_pose_from_imu_state(&scan_out.state);
        self.outputs.scan_start_s = scan_out.scan_start_s;
        self.outputs.scan_end_s = scan_out.scan_end_s;
        self.outputs.imu_batch = self.imu_samples_since_lidar;
        self.imu_samples_since_lidar = 0;
        self.outputs.imu_buffer = self.frontend.imu_process().len() as i32;
        self.outputs.alive = true;
        self.outputs.observation_sequence += 1;
        self.outputs.state_estimation_at_scan = Some(scan_body_pose);

        // Keep `outputs.stamp_s` and `odometry_odom_body` monotonic when newer IMU
        // samples have already been propagated beyond `scan_end_s`.
        if self.last_imu_stamp_s.is_finite() && self.last_imu_stamp_s > scan_out.scan_end_s + 1.0e-6
        {
            if let Some(latest) = self.frontend.latest_state() {
                let latest_body = self.body_pose_from_imu_state(&latest);
                self.outputs.odometry_odom_body = Some(latest_body);
                self.outputs.ltlio_velocity_x = latest.v[0];
                self.outputs.ltlio_velocity_y = latest.v[1];
                self.outputs.ltlio_velocity_z = latest.v[2] + latest.vz;
            }
            self.outputs.stamp_s = self.last_imu_stamp_s;
        } else {
            self.outputs.stamp_s = scan_out.scan_end_s;
            self.outputs.odometry_odom_body = Some(scan_body_pose);
            self.outputs.ltlio_velocity_x = scan_out.state.v[0];
            self.outputs.ltlio_velocity_y = scan_out.state.v[1];
            self.outputs.ltlio_velocity_z = scan_out.state.v[2] + scan_out.state.vz;
        }

        self.outputs.ltlio_iter_num = scan_out.iter_num;
        self.outputs.ltlio_converged = scan_out.converged;
        self.outputs.ltlio_effective_ratio = scan_out.effective_ratio;
        self.outputs.ltlio_pos_cov_trace = scan_out.pos_cov_trace;
        self.outputs.ltlio_lidar_update = scan_out.lidar_update_diag.clone();
        self.outputs.elevator = scan_out.elevator.clone();

        // Populate localizability geometry diagnostics.
        let loc = &scan_out.localizability;
        self.outputs.ltlio_geometry_available = loc.available != 0;
        self.outputs.ltlio_degeneracy_detected = loc.detected != 0;
        self.outputs.ltlio_degenerate_dof_count = loc.degenerate_dof_count;
        self.outputs.ltlio_condition_number = loc.condition_number;
        self.outputs.ltlio_min_eigenvalue = loc.min_eigenvalue;
        self.outputs.ltlio_max_eigenvalue = loc.max_eigenvalue;
        self.outputs.ltlio_rotation_scale_m = loc.rotation_scale_m;
        self.outputs.ltlio_geometry_eigenvalues = loc.eigenvalues;
        self.outputs.ltlio_geometry_support_ratios = loc.support_ratios;
        for mode in 0..6 {
            for axis in 0..6 {
                self.outputs.ltlio_principal_directions[mode][axis] =
                    loc.principal_directions[mode * 6 + axis];
            }
            self.outputs.ltlio_geometry_categories[mode] =
                localizability_category_name(loc.categories[mode]).to_owned();
        }
        self.outputs.ltlio_geometry_update_applied = scan_out.update_accepted;
        self.outputs.ltlio_geometry_guidance = if loc.available == 0 {
            "awaiting_lidar_geometry".to_owned()
        } else if loc.detected != 0 {
            "turn_or_retrace_for_features".to_owned()
        } else {
            "none".to_owned()
        };

        // Registered body cloud (`R_bl * p_lidar + t_bl`) and live map cloud.
        let (reg_body_points, reg_chunks) =
            self.transform_lidar_to_body(&scan_out.deskewed_points_lidar);
        self.latest_registered_body = reg_chunks;
        let reg_body_cloud = Arc::new(Cloud {
            stamp_s: scan_out.scan_end_s,
            frame_id: self.slam_config.body_frame.clone(),
            points: reg_body_points,
        });
        self.outputs.registered_cloud_body = Some(Arc::clone(&reg_body_cloud));

        let map_body = self
            .outputs
            .map_odom_tf
            .as_ref()
            .map(|tf| compose_poses(&tf.pose, &scan_body_pose))
            .unwrap_or(scan_body_pose);
        self.outputs.map_cloud_map = Some(Arc::new(Self::transform_body_to_map(
            &self.latest_registered_body,
            &map_body,
            scan_out.scan_end_s,
            &self.slam_config.map_frame,
        )));

        // State projection.
        if !scan_out.map_ready {
            self.outputs.state = SlamState::Initializing;
            self.outputs.confidence = 0.0;
            self.outputs.reason = "accumulating_initial_map".to_owned();
        } else if !scan_out.update_accepted {
            if (self.mode == SlamMode::Localization || self.odometry_only)
                && scan_out.lidar_update_diag.consecutive_rejections >= 20
            {
                eprintln!(
                    "ltlio_backend: resetting diverged frontend after {} consecutive rejections (reason={})",
                    scan_out.lidar_update_diag.consecutive_rejections,
                    scan_out.lidar_update_diag.rejection_reason
                );
                self.reset_frontend_keeping_map();
                return Status::ok("frontend_runaway_reset");
            }
            let next_state = rejected_scan_state(
                self.outputs.state,
                scan_out.lidar_update_diag.consecutive_rejections,
            );
            self.outputs.state = next_state;
            if next_state == SlamState::Tracking {
                self.outputs.confidence = (self.outputs.confidence * 0.75).max(0.3);
                self.outputs.reason = "tracking_imu_bridge".to_owned();
            } else {
                self.outputs.confidence = 0.0;
                self.outputs.reason = scan_out.lidar_update_diag.rejection_reason.clone();
            }
        } else {
            let speed = norm3(scan_out.state.v);
            let _ = speed;
            match self.mode {
                SlamMode::Mapping => {
                    let quality = scan_out.effective_ratio.clamp(0.0, 1.0);
                    self.outputs.state = SlamState::Tracking;
                    self.outputs.localization_quality = quality;
                    self.outputs.confidence = if loc.detected != 0 {
                        quality.min(0.5)
                    } else {
                        quality
                    };
                    self.outputs.reason = if self.odometry_only {
                        "odometry_only".to_owned()
                    } else if self.mapping_paused {
                        "mapping_paused".to_owned()
                    } else {
                        "tracking".to_owned()
                    };
                }
                SlamMode::Localization => {
                    if self.outputs.map_odom_tf.is_some() {
                        self.outputs.state = SlamState::Tracking;
                        self.outputs.confidence = self.outputs.localization_quality.max(0.5);
                        self.outputs.reason = "tracking".to_owned();
                    } else {
                        self.outputs.state = SlamState::Localizing;
                        self.outputs.confidence = 0.0;
                        self.outputs.reason = "awaiting_relocalization".to_owned();
                    }
                }
            }
        }

        // Feed online loop-closure backend when actively mapping. Always pass raw
        // odom-frame `scan_body_pose` so loop-closure corrections are not re-injected
        // as odometry jumps; anchor explicitly at `map_body` on relocalized/first links.
        if scan_out.map_ready
            && scan_out.update_accepted
            && !self.mapping_paused
            && !self.odometry_only
            && self.mode == SlamMode::Mapping
            && !scan_out.elevator.active
        {
            let is_first = self.online_loop.keyframe_count() == 0;
            let force = is_first || self.pending_relocalized_link;
            if self
                .online_loop
                .should_accept_keyframe(scan_out.scan_end_s, &scan_body_pose, force)
            {
                let reloc_link = self.pending_relocalized_link;
                let initial_map_pose = (reloc_link || is_first).then_some(&map_body);
                if self
                    .online_loop
                    .append_keyframe(
                        scan_out.scan_end_s,
                        &scan_body_pose,
                        initial_map_pose,
                        &reg_body_cloud.points,
                        reloc_link,
                    )
                    .is_ok()
                {
                    self.pending_relocalized_link = false;
                    self.sync_online_loop_outputs(scan_out.scan_end_s);
                }
            }
        }

        Status::ok_default()
    }
}
