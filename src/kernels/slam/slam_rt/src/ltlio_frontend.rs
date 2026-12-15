#![forbid(unsafe_code)]

//! Complete LiDAR-Inertial frontend pipeline (`LtlioFrontend`).
//!
//! Orchestrates `ImuProcess`, `lingtu_slam_core::{deskew, voxelizer, ikd_map,
//! correspondence, esekf, elevator}` into a pure safe Rust LTLIO frontend
//! matching `src/localization/ltlio/detail/{LidarPipeline,ESEKF,ElevatorProcess,ElevatorSelfExit}`
//! and `src/localization/ltlio/frontend.cpp`.

use lingtu_slam_core::correspondence::{
    compute_map_point_covariances_aniso, LtSlamLocalizabilityResult, LtSlamMatchParams,
    ScanMatchCache, LT_SLAM_LOCALIZABILITY_OBSERVABLE, LT_SLAM_LOCALIZABILITY_PARTIAL,
    LT_SLAM_LOCALIZABILITY_UNOBSERVABLE,
};
use lingtu_slam_core::deskew::{
    select_timed_points, undistort_scan_points, LtSlamDeskewConfig, LtSlamEndState,
    LtSlamExtrinsic, LtSlamPoint, LtSlamRawTimedPoint,
};
use lingtu_slam_core::elevator::{
    apply_zupt_z, mode_exit, DoorDetector, LtSlamDoorConfig, LtSlamSelfExitConfig,
    LtSlamSelfExitFrame, SelfExitMachine, LT_SLAM_ELEV_PHASE_ACCELERATING,
    LT_SLAM_ELEV_PHASE_CONSTANT_SPEED, LT_SLAM_ELEV_PHASE_DECELERATING, LT_SLAM_ELEV_PHASE_IDLE,
    LT_SLAM_ELEV_PHASE_STOP_CHECK,
};
use lingtu_slam_core::esekf::{
    joseph_update, pose6_finalize_cov, pose6_iter_step, quat_conj, quat_mul, quat_normalize,
    LtSlamEskfState, POSE_DIM, STATE_DIM, STATE_P, STATE_V,
};
use lingtu_slam_core::ikd_map::{IkdMap, LtSlamIkdMapConfig};
use lingtu_slam_core::math::{add3, mat3_vec, norm3, quat_wxyz_to_rot, row_major_to_mat3, sub3};
use lingtu_slam_core::voxel_map::VoxelMapConfig;
use lingtu_slam_core::voxelizer::{
    adaptive_voxel_step, voxel_centroid_filter, LtSlamAdaptiveVoxelConfig, LtSlamScaleVoxelConfig,
    ScaleAwareVoxelizer,
};

use crate::imu_process::{world_linear_acc, ImuConfig, ImuProcess, RawImu};
use crate::types::{
    ElevatorStatus, ImuSample, LidarFrame, LtlioLidarUpdateDiagnostics, Status,
};

const STOP_CHECK_ZUPT_SCANS: i32 = 3;

#[derive(Clone, Debug)]
pub struct LtlioFrontendConfig {
    pub imu: ImuConfig,
    pub time_diff_lidar_to_imu: f64,
    pub imu_from_lidar_rotation: [f64; 9],
    pub imu_from_lidar_translation: [f64; 3],
    pub blind_m: f64,
    pub max_range_m: f64,
    pub body_self_filter_box: Option<[f64; 6]>,
    pub point_filter_num: i32,
    pub skip_first: bool,
    pub check_livox_tag: bool,
    pub use_deskew: bool,
    pub scan_resolution: f64,
    pub scale_aware_sampling_enabled: bool,
    pub scale_voxel: LtSlamScaleVoxelConfig,
    pub adaptive_voxel: LtSlamAdaptiveVoxelConfig,
    pub map_resolution: f64,
    pub ikd_map: LtSlamIkdMapConfig,
    pub init_lidar_accum_frames: usize,
    pub stationary_insert_thresh_m: f64,
    pub det_range_m: f64,
    pub max_iterations: usize,
    pub use_pose6_update: bool,
    pub lidar_prior_scale: f64,
    pub lidar_range_sigma_m: f64,
    pub lidar_angle_sigma_deg: f64,
    pub neighbor_max_dist2: f64,
    pub plane_fit_rmse_threshold: f64,
    pub voxel_map_enabled: bool,
    pub voxel_map_root_size_m: f64,
    pub voxel_map_max_layer: i32,
    pub voxel_map_max_points_per_cell: usize,
    pub ieskf_rematch_every_iter: bool,
    pub knn: i32,
    pub hybrid_enabled: bool,
    pub hybrid_point_weight: f64,
    pub hybrid_point_initial_threshold_m: f64,
    pub correspondence_pruning_enabled: bool,
    pub converge_eps: f64,
    pub max_update_translation_m: f64,
    pub max_update_rotation_rad: f64,
    pub max_update_velocity_mps: f64,
    pub max_update_velocity_delta_mps: f64,
    pub max_pos_cov_trace: f64,
    pub min_effective_points: usize,
    pub zupt_enabled: bool,
    pub zupt_min_static_frames: usize,
    pub zupt_min_static_duration_s: f64,
    pub zupt_max_disp_m: f64,
    pub zupt_max_gyro_rad_s: f64,
    pub zupt_max_acc_dev_mps2: f64,
    pub zupt_vel_sigma_mps: f64,
    pub elevator_mode: String,
    pub door_config: LtSlamDoorConfig,
    pub self_exit_config: LtSlamSelfExitConfig,
}

impl Default for LtlioFrontendConfig {
    fn default() -> Self {
        Self {
            imu: ImuConfig::default(),
            time_diff_lidar_to_imu: 0.0,
            imu_from_lidar_rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            imu_from_lidar_translation: [0.0; 3],
            blind_m: 0.5,
            max_range_m: 100.0,
            body_self_filter_box: None,
            point_filter_num: 1,
            skip_first: true,
            check_livox_tag: true,
            use_deskew: true,
            scan_resolution: 0.25,
            scale_aware_sampling_enabled: false,
            scale_voxel: LtSlamScaleVoxelConfig::default(),
            adaptive_voxel: LtSlamAdaptiveVoxelConfig::default(),
            map_resolution: 0.2,
            ikd_map: LtSlamIkdMapConfig {
                knn: 5,
                default_map_resolution: 0.2,
                ..LtSlamIkdMapConfig::default()
            },
            init_lidar_accum_frames: 5,
            stationary_insert_thresh_m: 0.0,
            det_range_m: 100.0,
            max_iterations: 5,
            use_pose6_update: true,
            lidar_prior_scale: 0.001,
            lidar_range_sigma_m: 0.0,
            lidar_angle_sigma_deg: 0.0,
            neighbor_max_dist2: 5.0,
            plane_fit_rmse_threshold: 0.05,
            voxel_map_enabled: true,
            voxel_map_root_size_m: 1.0,
            voxel_map_max_layer: 3,
            voxel_map_max_points_per_cell: 100,
            ieskf_rematch_every_iter: false,
            knn: 5,
            hybrid_enabled: false,
            hybrid_point_weight: 0.05,
            hybrid_point_initial_threshold_m: 0.5,
            correspondence_pruning_enabled: false,
            converge_eps: 0.001,
            max_update_translation_m: 2.0,
            max_update_rotation_rad: 0.5,
            max_update_velocity_mps: 3.0,
            max_update_velocity_delta_mps: 1.0,
            max_pos_cov_trace: 100.0,
            min_effective_points: 10,
            zupt_enabled: true,
            zupt_min_static_frames: 5,
            zupt_min_static_duration_s: 0.5,
            zupt_max_disp_m: 0.03,
            zupt_max_gyro_rad_s: 0.05,
            zupt_max_acc_dev_mps2: 0.35,
            zupt_vel_sigma_mps: 0.02,
            elevator_mode: "off".to_owned(),
            door_config: LtSlamDoorConfig {
                filter_percent: 0.06,
                dist_threshold: 3.0,
                cooldown_time: 5.0,
                time_threshold: 2.0,
                entry_motion_m: 0.30,
                elevator_enable: 0,
                door_detector_enable: 0,
                _pad: [0; 6],
            },
            self_exit_config: LtSlamSelfExitConfig {
                waiting_zupt_vz_abs_thresh: 0.10,
                waiting_zupt_az_abs_thresh: 0.10,
                waiting_zupt_period_s: 3.0,
                elevator_enable: 0,
                zupt_enable: 1,
                waiting_zupt_enable: 1,
                self_exit_detector: 1,
                _pad: [0; 4],
            },
        }
    }
}

#[derive(Clone, Debug)]
pub struct LtlioScanOutput {
    pub stamp_s: f64,
    pub scan_start_s: f64,
    pub scan_end_s: f64,
    pub state: LtSlamEskfState,
    pub world_from_odom_col_major: [f64; 16],
    pub map_ready: bool,
    pub update_accepted: bool,
    pub iter_num: i32,
    pub converged: bool,
    pub deskewed_points_lidar: Vec<LtSlamPoint>,
    pub registered_points_imu: Vec<LtSlamPoint>,
    pub registered_points_world: Vec<LtSlamPoint>,
    pub localizability: LtSlamLocalizabilityResult,
    pub lidar_update_diag: LtlioLidarUpdateDiagnostics,
    pub effective_ratio: f64,
    pub pos_cov_trace: f64,
    pub elevator: ElevatorStatus,
    pub map_point_count: usize,
}

fn identity_col_major_f64() -> [f64; 16] {
    [
        1.0, 0.0, 0.0, 0.0, //
        0.0, 1.0, 0.0, 0.0, //
        0.0, 0.0, 1.0, 0.0, //
        0.0, 0.0, 0.0, 1.0,
    ]
}

fn quat_angular_distance(q1: [f64; 4], q2: [f64; 4]) -> f64 {
    let q1n = quat_normalize(q1).unwrap_or([1.0, 0.0, 0.0, 0.0]);
    let q2n = quat_normalize(q2).unwrap_or([1.0, 0.0, 0.0, 0.0]);
    let q_rel = quat_mul(quat_conj(q1n), q2n);
    let w = q_rel[0].abs().clamp(0.0, 1.0);
    2.0 * w.acos()
}

fn cov_checks(cov: &[f64; STATE_DIM * STATE_DIM]) -> (bool, bool, f64) {
    let finite = cov.iter().all(|v| v.is_finite());
    let mut pos_diag = finite;
    for i in 0..STATE_DIM {
        let d = cov[i * STATE_DIM + i];
        if !d.is_finite() || d <= 0.0 {
            pos_diag = false;
            break;
        }
    }
    let trace = cov[STATE_P * STATE_DIM + STATE_P]
        + cov[(STATE_P + 1) * STATE_DIM + (STATE_P + 1)]
        + cov[(STATE_P + 2) * STATE_DIM + (STATE_P + 2)];
    (finite, pos_diag, trace)
}

pub fn localizability_category_name(code: u8) -> &'static str {
    match code {
        LT_SLAM_LOCALIZABILITY_OBSERVABLE => "OBSERVABLE",
        LT_SLAM_LOCALIZABILITY_PARTIAL => "PARTIAL",
        LT_SLAM_LOCALIZABILITY_UNOBSERVABLE => "UNOBSERVABLE",
        _ => "UNKNOWN",
    }
}

fn elevator_phase_name(phase: i32) -> &'static str {
    match phase {
        LT_SLAM_ELEV_PHASE_IDLE => "idle",
        LT_SLAM_ELEV_PHASE_ACCELERATING => "accelerating",
        LT_SLAM_ELEV_PHASE_CONSTANT_SPEED => "constant_speed",
        LT_SLAM_ELEV_PHASE_DECELERATING => "decelerating",
        LT_SLAM_ELEV_PHASE_STOP_CHECK => "stop_check",
        _ => "idle",
    }
}

pub struct LtlioFrontend {
    cfg: LtlioFrontendConfig,
    r_bl: [[f64; 3]; 3],
    t_bl: [f64; 3],
    imu: ImuProcess,
    ikd_map: IkdMap,
    match_cache: ScanMatchCache,
    scale_voxelizer: ScaleAwareVoxelizer,
    adaptive_voxel_size: f64,
    door_detector: DoorDetector,
    self_exit: SelfExitMachine,
    init_frames_accumulated: usize,
    map_ready: bool,
    attempt_sequence: u64,
    consecutive_rejections: u64,
    previous_rejection_reason: String,
    last_insert_pos: Option<[f64; 3]>,
    last_insert_q: Option<[f64; 4]>,
    static_frame_count: usize,
    static_start_s: Option<f64>,
    last_scan_pos: Option<[f64; 3]>,
    last_scan_q: Option<[f64; 4]>,
    last_scan_end_s: Option<f64>,
    last_self_exit_imu_s: f64,
    elevator_trigger: bool,
    elevator_exit_requested: bool,
    elevator_entries: u64,
    elevator_exits: u64,
    world_from_odom: [f64; 16],
    last_elevator: ElevatorStatus,
    last_localizability: LtSlamLocalizabilityResult,
    last_lidar_update: LtlioLidarUpdateDiagnostics,
}

impl LtlioFrontend {
    pub fn new(mut cfg: LtlioFrontendConfig) -> Self {
        Self::sync_elevator_flags(&mut cfg);
        let mut ikd_map = IkdMap::new(cfg.ikd_map)
            .unwrap_or_else(|| IkdMap::new(LtSlamIkdMapConfig::default()).expect("default ikd map"));
        let _ = ikd_map.init(cfg.map_resolution);
        if cfg.voxel_map_enabled {
            let _ = ikd_map.enable_voxel_map(VoxelMapConfig {
                root_voxel_size_m: cfg.voxel_map_root_size_m,
                max_layer: cfg.voxel_map_max_layer,
                max_points_per_cell: cfg.voxel_map_max_points_per_cell,
                plane_fit_rmse_threshold: cfg.plane_fit_rmse_threshold,
                hybrid_enabled: cfg.hybrid_enabled,
                ..VoxelMapConfig::default()
            });
        }
        let scale_voxelizer = ScaleAwareVoxelizer::new(cfg.scale_voxel)
            .unwrap_or_else(|| ScaleAwareVoxelizer::new(LtSlamScaleVoxelConfig::default()).expect("default scale voxelizer"));
        let adaptive_voxel_size = if cfg.scan_resolution > 0.0 {
            cfg.scan_resolution
        } else {
            cfg.adaptive_voxel.min_voxel.max(0.1)
        };
        let last_elevator = ElevatorStatus {
            mode: cfg.elevator_mode.clone(),
            ..ElevatorStatus::default()
        };
        let imu = ImuProcess::new(cfg.imu);
        let r_bl = row_major_to_mat3(&cfg.imu_from_lidar_rotation);
        let t_bl = cfg.imu_from_lidar_translation;
        Self {
            cfg,
            r_bl,
            t_bl,
            imu,
            ikd_map,
            match_cache: ScanMatchCache::new(),
            scale_voxelizer,
            adaptive_voxel_size,
            door_detector: DoorDetector::new(),
            self_exit: SelfExitMachine::new(300),
            init_frames_accumulated: 0,
            map_ready: false,
            attempt_sequence: 0,
            consecutive_rejections: 0,
            previous_rejection_reason: "none".to_owned(),
            last_insert_pos: None,
            last_insert_q: None,
            static_frame_count: 0,
            static_start_s: None,
            last_scan_pos: None,
            last_scan_q: None,
            last_scan_end_s: None,
            last_self_exit_imu_s: f64::NEG_INFINITY,
            elevator_trigger: false,
            elevator_exit_requested: false,
            elevator_entries: 0,
            elevator_exits: 0,
            world_from_odom: identity_col_major_f64(),
            last_elevator,
            last_localizability: LtSlamLocalizabilityResult::default(),
            last_lidar_update: LtlioLidarUpdateDiagnostics::default(),
        }
    }

    fn sync_elevator_flags(cfg: &mut LtlioFrontendConfig) {
        let mode = cfg.elevator_mode.as_str();
        let enabled = mode == "manual" || mode == "auto";
        cfg.door_config.elevator_enable = u8::from(enabled);
        cfg.door_config.door_detector_enable = u8::from(mode == "auto");
        cfg.self_exit_config.elevator_enable = u8::from(enabled);
    }

    pub fn configure(&mut self, mut cfg: LtlioFrontendConfig) {
        Self::sync_elevator_flags(&mut cfg);
        self.r_bl = row_major_to_mat3(&cfg.imu_from_lidar_rotation);
        self.t_bl = cfg.imu_from_lidar_translation;
        self.cfg = cfg;
        self.reset();
    }

    pub fn set_body_from_lidar(&mut self, r_bl: [[f64; 3]; 3], t_bl: [f64; 3]) {
        self.r_bl = r_bl;
        self.t_bl = t_bl;
    }

    pub fn reset(&mut self) {
        self.imu.configure(self.cfg.imu);
        self.ikd_map = IkdMap::new(self.cfg.ikd_map)
            .unwrap_or_else(|| IkdMap::new(LtSlamIkdMapConfig::default()).expect("default ikd map"));
        let _ = self.ikd_map.init(self.cfg.map_resolution);
        if self.cfg.voxel_map_enabled {
            let _ = self.ikd_map.enable_voxel_map(VoxelMapConfig {
                root_voxel_size_m: self.cfg.voxel_map_root_size_m,
                max_layer: self.cfg.voxel_map_max_layer,
                max_points_per_cell: self.cfg.voxel_map_max_points_per_cell,
                plane_fit_rmse_threshold: self.cfg.plane_fit_rmse_threshold,
                hybrid_enabled: self.cfg.hybrid_enabled,
                ..VoxelMapConfig::default()
            });
        }
        self.match_cache = ScanMatchCache::new();
        let _ = self.scale_voxelizer.configure(self.cfg.scale_voxel);
        self.scale_voxelizer.reset();
        self.adaptive_voxel_size = if self.cfg.scan_resolution > 0.0 {
            self.cfg.scan_resolution
        } else {
            self.cfg.adaptive_voxel.min_voxel.max(0.1)
        };
        self.door_detector = DoorDetector::new();
        self.self_exit.reset();
        self.init_frames_accumulated = 0;
        self.map_ready = false;
        self.attempt_sequence = 0;
        self.consecutive_rejections = 0;
        self.previous_rejection_reason = "none".to_owned();
        self.last_insert_pos = None;
        self.last_insert_q = None;
        self.static_frame_count = 0;
        self.static_start_s = None;
        self.last_scan_pos = None;
        self.last_scan_q = None;
        self.last_scan_end_s = None;
        self.last_self_exit_imu_s = f64::NEG_INFINITY;
        self.elevator_trigger = false;
        self.elevator_exit_requested = false;
        self.elevator_entries = 0;
        self.elevator_exits = 0;
        self.world_from_odom = identity_col_major_f64();
        self.last_elevator = ElevatorStatus {
            mode: self.cfg.elevator_mode.clone(),
            ..ElevatorStatus::default()
        };
        self.last_localizability = LtSlamLocalizabilityResult::default();
        self.last_lidar_update = LtlioLidarUpdateDiagnostics::default();
    }

    pub fn config(&self) -> &LtlioFrontendConfig {
        &self.cfg
    }

    pub fn imu_process(&self) -> &ImuProcess {
        &self.imu
    }

    pub fn is_imu_initialized(&self) -> bool {
        self.imu.is_initialized()
    }

    pub fn is_map_ready(&self) -> bool {
        self.map_ready
    }

    pub fn latest_state(&self) -> Option<LtSlamEskfState> {
        self.imu.latest_state()
    }

    pub fn initial_state(&self) -> Option<LtSlamEskfState> {
        self.imu.initial_state()
    }

    pub fn ikd_map_point_count(&self) -> usize {
        self.ikd_map.valid_num()
    }

    pub fn snapshot_ikd_map(&self) -> Vec<LtSlamPoint> {
        let valid = self.ikd_map.valid_num();
        if valid == 0 {
            return Vec::new();
        }
        let mut buf = vec![LtSlamPoint::default(); valid];
        let count = self.ikd_map.snapshot_into(&mut buf);
        if count > buf.len() {
            buf.resize(count, LtSlamPoint::default());
            let final_count = self.ikd_map.snapshot_into(&mut buf);
            buf.truncate(final_count);
        } else {
            buf.truncate(count);
        }
        buf
    }

    pub fn elevator_status(&self) -> &ElevatorStatus {
        &self.last_elevator
    }

    pub fn feed_imu(&mut self, sample: &ImuSample) -> Option<LtSlamEskfState> {
        let raw = RawImu {
            stamp_s: sample.stamp_s,
            acc: [sample.ax, sample.ay, sample.az],
            gyr: [sample.gx, sample.gy, sample.gz],
        };
        if self.imu.add_imu_data(raw) {
            self.imu.latest_state()
        } else {
            None
        }
    }

    pub fn set_elevator(&mut self, active: bool) -> Status {
        if self.cfg.elevator_mode == "off" {
            return Status::error("elevator_disabled");
        }
        let in_elev = self
            .imu
            .latest_state()
            .is_some_and(|s| s.in_elevator != 0);
        if active {
            if !in_elev {
                self.elevator_trigger = true;
            }
            self.elevator_exit_requested = false;
            Status::ok("elevator_enter_requested")
        } else {
            self.elevator_trigger = false;
            if in_elev {
                self.elevator_exit_requested = true;
            }
            Status::ok("elevator_exit_requested")
        }
    }

    fn extrinsic(&self) -> LtSlamExtrinsic {
        LtSlamExtrinsic {
            r_il: self.cfg.imu_from_lidar_rotation,
            t_il: self.cfg.imu_from_lidar_translation,
        }
    }

    fn lidar_to_imu_points(&self, pts: &[LtSlamPoint]) -> Vec<LtSlamPoint> {
        let r_il = row_major_to_mat3(&self.cfg.imu_from_lidar_rotation);
        let t_il = self.cfg.imu_from_lidar_translation;
        pts.iter()
            .map(|p| {
                let pi = add3(mat3_vec(&r_il, [p.x as f64, p.y as f64, p.z as f64]), t_il);
                LtSlamPoint {
                    x: pi[0] as f32,
                    y: pi[1] as f32,
                    z: pi[2] as f32,
                    ..*p
                }
            })
            .collect()
    }

    fn transform_imu_points(
        pts_imu: &[LtSlamPoint],
        q_wxyz: [f64; 4],
        origin: [f64; 3],
    ) -> Vec<LtSlamPoint> {
        let r_wb = quat_wxyz_to_rot(q_wxyz).unwrap_or([
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ]);
        pts_imu
            .iter()
            .map(|p| {
                let pw = add3(mat3_vec(&r_wb, [p.x as f64, p.y as f64, p.z as f64]), origin);
                LtSlamPoint {
                    x: pw[0] as f32,
                    y: pw[1] as f32,
                    z: pw[2] as f32,
                    ..*p
                }
            })
            .collect()
    }

    fn should_insert_map(&self, state: &LtSlamEskfState) -> bool {
        let thresh = self.cfg.stationary_insert_thresh_m;
        if !(thresh > 0.0) {
            return true;
        }
        let (Some(last_p), Some(last_q)) = (self.last_insert_pos, self.last_insert_q) else {
            return true;
        };
        let disp = norm3(sub3(state.p, last_p));
        if disp >= thresh {
            return true;
        }
        let ang = quat_angular_distance(last_q, state.q_wxyz);
        ang * self.cfg.det_range_m >= thresh
    }

    fn insert_into_map(&mut self, lidar_pts: &[LtSlamPoint], state: &LtSlamEskfState) {
        if lidar_pts.is_empty() {
            return;
        }
        let ext = self.extrinsic();
        let imu_pts = self.lidar_to_imu_points(lidar_pts);
        // Correspondence lookup compares against `state.p` (cabin frame while riding,
        // building frame after mode_exit).
        let map_pts = Self::transform_imu_points(&imu_pts, state.q_wxyz, state.p);
        let mut covs = vec![0.0_f64; lidar_pts.len() * 9];
        let cov_arg = if compute_map_point_covariances_aniso(
            lidar_pts,
            &ext,
            state,
            self.cfg.lidar_prior_scale,
            self.cfg.lidar_range_sigma_m,
            self.cfg.lidar_angle_sigma_deg,
            &mut covs,
        )
        .is_ok()
        {
            Some(covs.as_slice())
        } else {
            None
        };
        let _ = self.ikd_map.remove_far(state.p);
        let _ = self.ikd_map.add(&map_pts, cov_arg);
        self.last_insert_pos = Some(state.p);
        self.last_insert_q = Some(state.q_wxyz);
    }

    fn observe_ground_zupt(
        &mut self,
        scan_start_s: f64,
        scan_end_s: f64,
        state_t: f64,
        state: &mut LtSlamEskfState,
    ) -> bool {
        if !self.cfg.zupt_enabled || state.in_elevator != 0 {
            self.static_frame_count = 0;
            self.static_start_s = None;
            return false;
        }
        let disp = self
            .last_scan_pos
            .map(|p| norm3(sub3(state.p, p)))
            .unwrap_or(f64::INFINITY);
        let ang_disp = self
            .last_scan_q
            .map(|q| quat_angular_distance(q, state.q_wxyz))
            .unwrap_or(f64::INFINITY);
        let dt_scan = self
            .last_scan_end_s
            .map(|t0| (scan_end_s - t0).max(0.05))
            .unwrap_or(0.1);
        self.last_scan_pos = Some(state.p);
        self.last_scan_q = Some(state.q_wxyz);
        self.last_scan_end_s = Some(scan_end_s);

        let acc_thresh = if self.cfg.imu.static_acc_thresh > 0.0 {
            self.cfg.imu.static_acc_thresh
        } else {
            self.cfg.zupt_max_acc_dev_mps2
        };
        let gyro_thresh = if self.cfg.imu.static_gyro_thresh > 0.0 {
            self.cfg.imu.static_gyro_thresh
        } else {
            self.cfg.zupt_max_gyro_rad_s
        };
        // Allow ZUPT to arrest residual velocity drift up to 0.25 m/s once the 200 Hz IMU
        // window and consecutive scan displacements independently prove the body is stationary.
        let vel_ok = norm3(state.v) <= (3.0 * self.cfg.zupt_vel_sigma_mps).max(0.25);
        let disp_limit = (self.cfg.zupt_vel_sigma_mps * dt_scan).max(self.cfg.zupt_max_disp_m);
        let ang_limit = (gyro_thresh * dt_scan).max(0.005);

        let window = self.imu.entries_in_range(scan_start_s - 0.1, scan_end_s);
        let imu_quiet = !window.is_empty()
            && window.iter().all(|(s, raw)| {
                let gyr_unbiased = sub3(raw.gyr, s.bw);
                let gyr_ok = norm3(gyr_unbiased) <= gyro_thresh;
                let acc_unbiased = sub3(raw.acc, s.ba);
                let g_norm = norm3(s.g).max(1.0e-3);
                let acc_dev = (norm3(acc_unbiased) - g_norm).abs();
                gyr_ok && acc_dev <= acc_thresh
            });

        if vel_ok && disp <= disp_limit && ang_disp <= ang_limit && imu_quiet {
            self.static_frame_count += 1;
            let start = *self.static_start_s.get_or_insert(scan_end_s);
            if self.static_frame_count >= self.cfg.zupt_min_static_frames
                && (scan_end_s - start) >= self.cfg.zupt_min_static_duration_s
            {
                let mut h = [0.0_f64; 3 * STATE_DIM];
                h[STATE_V] = 1.0;
                h[STATE_DIM + STATE_V + 1] = 1.0;
                h[2 * STATE_DIM + STATE_V + 2] = 1.0;
                let r_vec = [-state.v[0], -state.v[1], -state.v[2]];
                let var = self.cfg.zupt_vel_sigma_mps * self.cfg.zupt_vel_sigma_mps;
                let r_cov = [var, 0.0, 0.0, 0.0, var, 0.0, 0.0, 0.0, var];
                if joseph_update(state, 3, &h, &r_vec, &r_cov).is_ok() {
                    let _ = self.imu.set_state_at_t(state_t, *state, false);
                    return true;
                }
            }
        } else {
            self.static_frame_count = 0;
            self.static_start_s = None;
        }
        false
    }

    pub fn process_scan(&mut self, frame: &LidarFrame) -> Result<LtlioScanOutput, String> {
        if !self.imu.is_initialized() {
            return Err("imu_not_initialized".to_owned());
        }
        if frame.points.is_empty() {
            return Err("empty_lidar_frame".to_owned());
        }

        let scan_start_s = frame.stamp_s + self.cfg.time_diff_lidar_to_imu;
        let mut max_offset_ns: u64 = 0;
        let mut raw_points = Vec::with_capacity(frame.points.len());
        for pt in &frame.points {
            if pt.offset_time_ns < 0 {
                continue;
            }
            let offset_ns = pt.offset_time_ns as u64;
            if offset_ns > max_offset_ns {
                max_offset_ns = offset_ns;
            }
            raw_points.push(LtSlamRawTimedPoint {
                x: pt.x,
                y: pt.y,
                z: pt.z,
                intensity: pt.intensity,
                offset_ns,
                line: pt.line,
                tag: pt.tag,
                _pad: [0; 6],
            });
        }
        let scan_end_s = scan_start_s + (max_offset_ns as f64) * 1.0e-9;

        let deskew_cfg = LtSlamDeskewConfig {
            blind_m: self.cfg.blind_m,
            max_range_m: self.cfg.max_range_m,
            stride: self.cfg.point_filter_num.max(1),
            skip_first: u8::from(self.cfg.skip_first),
            check_livox_tag: u8::from(self.cfg.check_livox_tag),
            _pad: [0; 2],
        };
        let mut selected = vec![LtSlamPoint::default(); raw_points.len()];
        let selected_count = select_timed_points(&raw_points, &deskew_cfg, &mut selected)
            .map_err(|e| format!("select_points_failed: {e}"))?;
        selected.truncate(selected_count);
        if let Some([x_min, x_max, y_min, y_max, z_min, z_max]) = self.cfg.body_self_filter_box {
            let r = &self.r_bl;
            let t = self.t_bl;
            // Drop robot chassis/limb returns in instantaneous body frame before deskew
            // so swinging legs never pollute ESKF updates, maps, or registered clouds.
            selected.retain(|p| {
                let px = p.x as f64;
                let py = p.y as f64;
                let pz = p.z as f64;
                let bx = r[0][0] * px + r[0][1] * py + r[0][2] * pz + t[0];
                let by = r[1][0] * px + r[1][1] * py + r[1][2] * pz + t[1];
                let bz = r[2][0] * px + r[2][1] * py + r[2][2] * pz + t[2];
                !(bx >= x_min
                    && bx <= x_max
                    && by >= y_min
                    && by <= y_max
                    && bz >= z_min
                    && bz <= z_max)
            });
        }
        if selected.is_empty() {
            return Err("no_valid_lidar_points".to_owned());
        }

        let mut prior = self
            .imu
            .get_state_at_t(scan_end_s)
            .or_else(|| self.imu.latest_state())
            .ok_or_else(|| "imu_state_unavailable".to_owned())?;
        let state_t = match self.imu.latest_time() {
            Some(last_imu_t) if scan_end_s > last_imu_t + 1.0e-6 => last_imu_t,
            _ => prior.time,
        };

        // Elevator door detector on selected raw points (skip flat-XYZ copy when disabled/inactive).
        let mut exit_from_elevator = false;
        let door_out = if self.cfg.door_config.elevator_enable != 0
            && self.cfg.door_config.door_detector_enable != 0
            && self.map_ready
        {
            let mut raw_xyz_flat = Vec::with_capacity(selected.len() * 3);
            for p in &selected {
                raw_xyz_flat.push(p.x);
                raw_xyz_flat.push(p.y);
                raw_xyz_flat.push(p.z);
            }
            self.door_detector.process(
                &raw_xyz_flat,
                selected.len(),
                scan_end_s,
                prior.p,
                prior.in_elevator != 0,
                self.elevator_trigger,
                self.map_ready,
                &self.cfg.door_config,
            )
        } else {
            self.door_detector.process(
                &[],
                0,
                scan_end_s,
                prior.p,
                prior.in_elevator != 0,
                self.elevator_trigger,
                self.map_ready,
                &self.cfg.door_config,
            )
        };
        if door_out.trigger_enter != 0 {
            self.elevator_trigger = true;
        }
        if self.elevator_trigger && prior.in_elevator == 0 {
            self.door_detector.mode_enter(&mut prior);
            let _ = self.imu.set_state_at_t(state_t, prior, true);
            self.elevator_trigger = false;
            self.elevator_entries += 1;
            self.self_exit.reset();
        }

        // Process causal IMU samples through the elevator self-exit FSM.
        let mut self_exit_out = self.self_exit.snapshot(false, false);
        if self.cfg.self_exit_config.elevator_enable != 0 {
            let mut pending_waiting_zupt = false;
            let imu_entries = self.imu.entries_in_range(self.last_self_exit_imu_s, state_t);
            for (s_i, raw_i) in imu_entries {
                self.last_self_exit_imu_s = s_i.time;
                let world_acc_z = world_linear_acc(&s_i, raw_i.acc)[2];
                let frame_ev = LtSlamSelfExitFrame {
                    timestamp: s_i.time,
                    acc_z: world_acc_z,
                    vel_z: s_i.vz,
                    state_az: s_i.az,
                    in_elevator: s_i.in_elevator,
                    _pad: [0; 7],
                };
                self_exit_out = self.self_exit.process(&frame_ev, &self.cfg.self_exit_config);
                if self_exit_out.apply_waiting_zupt != 0 {
                    pending_waiting_zupt = true;
                }
            }
            if pending_waiting_zupt && prior.in_elevator != 0 {
                let _ = apply_zupt_z(&mut prior, Some(&mut self.world_from_odom));
                let _ = self.imu.set_state_at_t(state_t, prior, false);
            }
        }

        let ext = self.extrinsic();
        let velocity_sane = self.cfg.max_update_velocity_mps <= 0.0
            || norm3(prior.v) <= self.cfg.max_update_velocity_mps;
        if self.cfg.use_deskew
            && prior.in_elevator == 0
            && self.consecutive_rejections == 0
            && velocity_sane
        {
            if let Some(imu_poses) = self.imu.get_imu_poses_for_scan(scan_start_s, scan_end_s) {
                let end_state = LtSlamEndState {
                    q_wxyz: prior.q_wxyz,
                    p: prior.p,
                };
                let _ = undistort_scan_points(&mut selected, &ext, &imu_poses, &end_state);
            }
        }

        // Downsample selected points into mapping and estimation subsets.
        let scale_aware = self.cfg.scale_aware_sampling_enabled;
        let mut mapping_buffer = if scale_aware {
            vec![LtSlamPoint::default(); selected.len()]
        } else {
            Vec::new()
        };
        let mut est_pts = vec![LtSlamPoint::default(); selected.len()];
        let (mapping_pts, sampling_leaf_size_m, sampling_scale_m) = if scale_aware {
            let stats = self
                .scale_voxelizer
                .process_points(
                    &selected,
                    scan_end_s,
                    self.cfg.blind_m,
                    &mut mapping_buffer,
                    &mut est_pts,
                )
                .map_err(|e| format!("scale_voxel_failed: {e}"))?;
            mapping_buffer.truncate(stats.mapping_count);
            est_pts.truncate(stats.estimation_count);
            (
                mapping_buffer.as_slice(),
                stats.leaf_size,
                stats.scale_indicator,
            )
        } else {
            let leaf = if self.cfg.scan_resolution > 0.0 {
                self.cfg.scan_resolution
            } else {
                self.adaptive_voxel_size
            };
            let n_filtered =
                voxel_centroid_filter(&selected, leaf, self.cfg.blind_m, &mut est_pts)
                    .map_err(|e| format!("voxel_filter_failed: {e}"))?;
            est_pts.truncate(n_filtered);
            if self.cfg.scan_resolution <= 0.0 {
                self.adaptive_voxel_size =
                    adaptive_voxel_step(self.adaptive_voxel_size, n_filtered, &self.cfg.adaptive_voxel);
            }
            (est_pts.as_slice(), leaf, 0.0)
        };

        let mut diag = LtlioLidarUpdateDiagnostics {
            downsampled_points: est_pts.len() as u64,
            mapping_points: mapping_pts.len() as u64,
            sampling_leaf_size_m,
            sampling_scale_m,
            max_update_translation_m: self.cfg.max_update_translation_m,
            max_update_rotation_rad: self.cfg.max_update_rotation_rad,
            max_update_velocity_mps: self.cfg.max_update_velocity_mps,
            max_update_velocity_delta_mps: self.cfg.max_update_velocity_delta_mps,
            previous_rejection_reason: self.previous_rejection_reason.clone(),
            ..LtlioLidarUpdateDiagnostics::default()
        };

        let mut final_state = prior;
        let mut update_accepted = true;
        let mut iter_num = 0i32;
        let mut converged = true;
        let mut localizability = LtSlamLocalizabilityResult::default();
        let mut effective_ratio = 0.0_f64;

        if !self.map_ready {
            self.insert_into_map(mapping_pts, &prior);
            self.init_frames_accumulated += 1;
            let min_map_pts = (self.cfg.knn.max(4) as usize).max(10);
            if self.init_frames_accumulated >= self.cfg.init_lidar_accum_frames.max(1)
                && self.ikd_map.valid_num() >= min_map_pts
            {
                self.map_ready = true;
            }
            let (fin, pos_d, _) = cov_checks(&prior.cov);
            diag.posterior_covariance_evaluated = true;
            diag.posterior_covariance_finite = fin;
            diag.posterior_covariance_positive_diagonal = pos_d;
        } else {
            self.attempt_sequence += 1;
            diag.attempted = true;
            diag.attempt_sequence = self.attempt_sequence;

            let max_iters = self.cfg.max_iterations.max(1);
            let mut s_next = prior;
            let mut match_params = LtSlamMatchParams {
                neighbor_max_dist2: self.cfg.neighbor_max_dist2,
                plane_fit_rmse_threshold: self.cfg.plane_fit_rmse_threshold,
                lidar_prior_scale: self.cfg.lidar_prior_scale,
                hybrid_point_weight: self.cfg.hybrid_point_weight,
                hybrid_point_initial_threshold_m: self.cfg.hybrid_point_initial_threshold_m,
                matching_deviation_q_wxyz: [1.0, 0.0, 0.0, 0.0],
                matching_deviation_t: [0.0; 3],
                knn: self.cfg.knn,
                iteration_index: 0,
                hybrid_enabled: u8::from(self.cfg.hybrid_enabled),
                correspondence_pruning_enabled: u8::from(self.cfg.correspondence_pruning_enabled),
                kd_research_en: 1,
                _pad: [0; 5],
            };

            let mut rejection: Option<&'static str> = None;
            let mut last_update_x = [0.0_f64; STATE_DIM];
            let mut last_k_x = [0.0_f64; STATE_DIM * POSE_DIM];
            let mut last_iter_p = s_next.cov;
            let mut last_full_p = s_next.cov;
            let mut converge_count = 0usize;
            let mut ran_any_step = false;

            if self.match_cache.prepare(&est_pts, &ext).is_err()
                || self
                    .match_cache
                    .set_sensor_noise(self.cfg.lidar_range_sigma_m, self.cfg.lidar_angle_sigma_deg)
                    .is_err()
            {
                rejection = Some("match_cache_prepare_failed");
            } else {
                for iter in 0..max_iters {
                    match_params.iteration_index = iter as i32;
                    let eval = match self.match_cache.evaluate_and_accumulate_pose6(
                        &mut self.ikd_map,
                        &s_next,
                        &match_params,
                    ) {
                        Ok(e) => e,
                        Err(_) => {
                            rejection = Some("correspondence_eval_failed");
                            break;
                        }
                    };
                    diag.effective_points = eval.effective_count as u64;
                    diag.plane_matches = eval.plane_match_count as u64;
                    diag.point_matches = eval.point_match_count as u64;
                    if !est_pts.is_empty() {
                        effective_ratio = (eval.effective_count as f64) / (est_pts.len() as f64);
                    }
                    if eval.effective_count < self.cfg.min_effective_points {
                        if eval.linearization_all_coincident != 0 && ran_any_step {
                            break;
                        }
                        rejection = Some("insufficient_correspondences");
                        break;
                    }

                    let step_res = if self.cfg.use_pose6_update {
                        pose6_iter_step(
                            &prior,
                            &mut s_next,
                            &eval.hth_rm,
                            &eval.htr,
                            self.cfg.lidar_prior_scale,
                            &mut last_update_x,
                            &mut last_k_x,
                            &mut last_iter_p,
                        )
                    } else {
                        self.match_cache.full21_iter_step(
                            &prior,
                            &mut s_next,
                            self.cfg.lidar_prior_scale,
                            &mut last_update_x,
                            &mut last_full_p,
                        )
                    };
                    if step_res.is_err() {
                        rejection = Some("iekf_solve_failed");
                        break;
                    }
                    ran_any_step = true;
                    iter_num = (iter + 1) as i32;

                    let max_pose_delta = last_update_x[..POSE_DIM]
                        .iter()
                        .fold(0.0_f64, |acc, v| acc.max(v.abs()));
                    if max_pose_delta < self.cfg.converge_eps {
                        converge_count += 1;
                        if converge_count > 1 || max_iters == 1 {
                            converged = true;
                            break;
                        }
                        match_params.kd_research_en = 1;
                        converged = false;
                    } else {
                        converge_count = 0;
                        converged = false;
                        match_params.kd_research_en =
                            u8::from(self.cfg.ieskf_rematch_every_iter || iter + 2 >= max_iters);
                    }
                }
            }

            if ran_any_step {
                if let Some(r_wb) = quat_wxyz_to_rot(s_next.q_wxyz) {
                    let r_rm = [
                        r_wb[0][0], r_wb[0][1], r_wb[0][2], r_wb[1][0], r_wb[1][1], r_wb[1][2],
                        r_wb[2][0], r_wb[2][1], r_wb[2][2],
                    ];
                    localizability = self.match_cache.analyze_localizability(&r_rm);
                }
            }

            if rejection.is_none() && ran_any_step {
                let mut candidate_cov = last_full_p;
                if self.cfg.use_pose6_update {
                    if pose6_finalize_cov(&last_update_x, &last_iter_p, &last_k_x, &mut candidate_cov)
                        .is_err()
                    {
                        rejection = Some("covariance_finalize_failed");
                    }
                }
                s_next.cov = candidate_cov;

                let (cand_fin, cand_pos_d, cand_trace) = cov_checks(&s_next.cov);
                diag.candidate_covariance_evaluated = true;
                diag.candidate_covariance_finite = cand_fin;
                diag.candidate_covariance_positive_diagonal = cand_pos_d;
                diag.information_ldlt_evaluated = true;
                diag.information_ldlt_decomposition_success = cand_fin;
                diag.information_ldlt_positive = cand_pos_d;

                let p_next = [s_next.p[0], s_next.p[1], s_next.p[2] + s_next.z];
                let p_prior = [prior.p[0], prior.p[1], prior.p[2] + prior.z];
                let v_next = [s_next.v[0], s_next.v[1], s_next.v[2] + s_next.vz];
                let v_prior = [prior.v[0], prior.v[1], prior.v[2] + prior.vz];
                let d_trans = norm3(sub3(p_next, p_prior));
                let d_rot = quat_angular_distance(prior.q_wxyz, s_next.q_wxyz);
                let vel = if s_next.in_elevator != 0 {
                    norm3(s_next.v)
                } else {
                    norm3(v_next)
                };
                let d_vel = norm3(sub3(v_next, v_prior));
                diag.candidate_translation_m = d_trans;
                diag.candidate_rotation_rad = d_rot;
                diag.candidate_velocity_mps = vel;
                diag.candidate_velocity_delta_mps = d_vel;

                if rejection.is_none() {
                    if !cand_fin || !cand_pos_d || !d_trans.is_finite() || !d_rot.is_finite() {
                        rejection = Some("nonfinite_or_indefinite_update");
                    } else if self.cfg.max_update_translation_m > 0.0
                        && d_trans > self.cfg.max_update_translation_m
                    {
                        rejection = Some("translation_jump_rejected");
                    } else if self.cfg.max_update_rotation_rad > 0.0
                        && d_rot > self.cfg.max_update_rotation_rad
                    {
                        rejection = Some("rotation_jump_rejected");
                    } else if self.cfg.max_update_velocity_mps > 0.0
                        && vel > self.cfg.max_update_velocity_mps
                    {
                        rejection = Some("velocity_limit_rejected");
                    } else if self.cfg.max_update_velocity_delta_mps > 0.0
                        && d_vel > self.cfg.max_update_velocity_delta_mps
                    {
                        rejection = Some("velocity_delta_rejected");
                    } else if self.cfg.max_pos_cov_trace > 0.0
                        && cand_trace > self.cfg.max_pos_cov_trace
                    {
                        rejection = Some("covariance_trace_rejected");
                    }
                }
            } else if rejection.is_none() {
                rejection = Some("no_iekf_iteration");
            }

            if let Some(reason) = rejection {
                update_accepted = false;
                final_state = prior;
                self.consecutive_rejections += 1;
                diag.accepted = false;
                diag.rejection_reason = reason.to_owned();
                diag.consecutive_rejections = self.consecutive_rejections;
                self.previous_rejection_reason = reason.to_owned();
                let (fin, pos_d, _) = cov_checks(&final_state.cov);
                diag.posterior_covariance_evaluated = true;
                diag.posterior_covariance_finite = fin;
                diag.posterior_covariance_positive_diagonal = pos_d;
            } else {
                update_accepted = true;
                final_state = s_next;
                self.consecutive_rejections = 0;
                diag.accepted = true;
                diag.rejection_reason = "none".to_owned();
                diag.consecutive_rejections = 0;

                if self.cfg.self_exit_config.elevator_enable != 0 && final_state.in_elevator != 0 {
                    if self.elevator_exit_requested {
                        mode_exit(&mut final_state);
                        self.elevator_exit_requested = false;
                        self.elevator_exits += 1;
                        self_exit_out = self.self_exit.reset();
                        exit_from_elevator = true;
                    } else if self_exit_out.stop_check_confirmed != 0 {
                        if self.cfg.self_exit_config.zupt_enable != 0 {
                            let _ = apply_zupt_z(&mut final_state, Some(&mut self.world_from_odom));
                            let next_count = self_exit_out.stop_check_lidar_zupt_count + 1;
                            self.self_exit.set_stop_check_lidar_zupt_count(next_count);
                            if next_count >= STOP_CHECK_ZUPT_SCANS {
                                mode_exit(&mut final_state);
                                self.elevator_exits += 1;
                                self_exit_out = self.self_exit.reset();
                                exit_from_elevator = true;
                            }
                        } else {
                            mode_exit(&mut final_state);
                            self.elevator_exits += 1;
                            self_exit_out = self.self_exit.reset();
                            exit_from_elevator = true;
                        }
                    }
                }

                let (fin, pos_d, _) = cov_checks(&final_state.cov);
                diag.posterior_covariance_evaluated = true;
                diag.posterior_covariance_finite = fin;
                diag.posterior_covariance_positive_diagonal = pos_d;

                let _ = self.imu.set_state_at_t(state_t, final_state, false);
                let _ = self.observe_ground_zupt(scan_start_s, scan_end_s, state_t, &mut final_state);

                if exit_from_elevator {
                    self.last_insert_pos = None;
                    self.last_insert_q = None;
                    self.insert_into_map(mapping_pts, &final_state);
                } else if final_state.in_elevator == 0
                    && !(localizability.detected != 0 && !converged)
                    && self.should_insert_map(&final_state)
                {
                    self.insert_into_map(mapping_pts, &final_state);
                }
            }
        }

        let (_, _, pos_cov_trace) = cov_checks(&final_state.cov);
        // Dead 20k-pt IMU/world transforms removed (zero callers in workspace); preserve empty fields.
        let registered_points_imu = Vec::new();
        let registered_points_world = Vec::new();

        self.last_elevator = ElevatorStatus {
            mode: self.cfg.elevator_mode.clone(),
            phase: elevator_phase_name(self_exit_out.state).to_owned(),
            active: final_state.in_elevator != 0,
            height_m: final_state.z,
            velocity_mps: final_state.vz,
            acceleration_mps2: final_state.az,
            range_quantile_m: self.door_detector.last_filtered_max_distance(),
            velocity_variance: self_exit_out.debug_std_dev,
            entries: self.elevator_entries,
            exits: self.elevator_exits,
        };
        self.last_localizability = localizability;
        self.last_lidar_update = diag.clone();

        Ok(LtlioScanOutput {
            stamp_s: scan_end_s,
            scan_start_s,
            scan_end_s,
            state: final_state,
            world_from_odom_col_major: self.world_from_odom,
            map_ready: self.map_ready,
            update_accepted,
            iter_num,
            converged,
            deskewed_points_lidar: selected,
            registered_points_imu,
            registered_points_world,
            localizability,
            lidar_update_diag: diag,
            effective_ratio,
            pos_cov_trace,
            elevator: self.last_elevator.clone(),
            map_point_count: self.ikd_map.valid_num(),
        })
    }
}
